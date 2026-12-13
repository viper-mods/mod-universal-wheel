//! Background 4 ms USB HID + `winmm` polling thread so USB I/O never stalls the game's render
//! or physics loop, plus shared thread-safe snapshot & config exchange with the home thread.

#![cfg_attr(not(all(target_os = "windows", target_arch = "x86_64")), allow(dead_code))]

use alloc::vec::Vec;
use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, AtomicUsize, Ordering::*};

use crate::devices::{self, InputDevice};
use crate::mapping::{self, Config, DrivingOutputs};
use crate::{hid, inject, winmm};

const POLL_DRIVING_MS: u32 = 4;
const POLL_IDLE_MS: u32 = 16;

struct TryCell<T> {
    busy: AtomicBool,
    v: UnsafeCell<T>,
}
unsafe impl<T> Sync for TryCell<T> {}

impl<T> TryCell<T> {
    const fn new(v: T) -> Self {
        Self { busy: AtomicBool::new(false), v: UnsafeCell::new(v) }
    }
    fn try_with<R>(&self, f: impl FnOnce(&mut T) -> R) -> Option<R> {
        if self.busy.swap(true, Acquire) {
            return None;
        }
        let r = f(unsafe { &mut *self.v.get() });
        self.busy.store(false, Release);
        Some(r)
    }
    fn with_spin<R>(&self, mut f: impl FnMut(&mut T) -> R) -> Option<R> {
        for _ in 0..512 {
            if let Some(r) = self.try_with(|v| f(v)) {
                return Some(r);
            }
            core::hint::spin_loop();
        }
        None
    }
}

static SHARED_CFG: TryCell<Config> = TryCell::new(Config {
    enabled: false,
    axes: [None; 5],
    buttons: [None; 7],
    steer_lock_deg: 360,
    steer_sens_pct: 100,
    steer_deadzone_pct: 2,
    steer_linearity_tenths: 13,
    steer_invert: false,
    throttle_deadzone_pct: 3,
    throttle_invert: false,
    brake_deadzone_pct: 3,
    brake_invert: false,
    clutch_deadzone_pct: 5,
    clutch_invert: false,
    handbrake_deadzone_pct: 5,
    handbrake_invert: false,
    combined_pedals: false,
    brake_to_reverse: true,
    mt_shift_preset: mapping::ShiftPreset::LbRb,
});
static CFG_GEN: AtomicU32 = AtomicU32::new(0);
static SNAPSHOT: TryCell<Vec<InputDevice>> = TryCell::new(Vec::new());
static HID_RAW: TryCell<Vec<hid::Device>> = TryCell::new(Vec::new());
static LAST_OUT: TryCell<DrivingOutputs> = TryCell::new(DrivingOutputs {
    steer: None,
    throttle: None,
    brake: None,
    clutch: None,
    handbrake: None,
    buttons: 0,
});

/// True while the player is actively driving a land vehicle or boat and no mod menu is open.
static DRIVING_ACTIVE: AtomicBool = AtomicBool::new(false);
static FWD_SPEED_BITS: AtomicU32 = AtomicU32::new(0);
static RESCAN_REQ: AtomicBool = AtomicBool::new(false);
static STOP: AtomicBool = AtomicBool::new(false);
/// 0 = not started, 1 = running, 2 = failed.
static THREAD_STATE: AtomicU8 = AtomicU8::new(0);
static THREAD_HANDLE: AtomicUsize = AtomicUsize::new(0);
static POLL_COUNT: AtomicU32 = AtomicU32::new(0);

#[cfg(feature = "test-hook")]
static SYNTH_DEVS: TryCell<Vec<InputDevice>> = TryCell::new(Vec::new());
#[cfg(feature = "test-hook")]
static USE_SYNTH: AtomicBool = AtomicBool::new(false);

pub fn publish_config(cfg: &Config) {
    SHARED_CFG.with_spin(|c| *c = cfg.clone());
    CFG_GEN.fetch_add(1, AcqRel);
}

pub fn set_driving_state(active: bool, fwd_speed_ms: f32) {
    DRIVING_ACTIVE.store(active, Release);
    FWD_SPEED_BITS.store(fwd_speed_ms.to_bits(), Relaxed);
}

pub fn request_rescan() {
    RESCAN_REQ.store(true, Release);
}

pub fn latest_devices() -> Vec<InputDevice> {
    SNAPSHOT.with_spin(|v| v.clone()).unwrap_or_default()
}

pub fn latest_hid_raw() -> Vec<hid::Device> {
    HID_RAW.with_spin(|v| v.clone()).unwrap_or_default()
}

pub fn latest_outputs() -> DrivingOutputs {
    LAST_OUT.with_spin(|v| *v).unwrap_or_default()
}

static LAST_LOCAL_GEN: AtomicU32 = AtomicU32::new(u32::MAX);
static FALLBACK_CFG: TryCell<Config> = TryCell::new(Config {
    enabled: false,
    axes: [None; 5],
    buttons: [None; 7],
    steer_lock_deg: 360,
    steer_sens_pct: 100,
    steer_deadzone_pct: 2,
    steer_linearity_tenths: 13,
    steer_invert: false,
    throttle_deadzone_pct: 3,
    throttle_invert: false,
    brake_deadzone_pct: 3,
    brake_invert: false,
    clutch_deadzone_pct: 5,
    clutch_invert: false,
    handbrake_deadzone_pct: 5,
    handbrake_invert: false,
    combined_pedals: false,
    brake_to_reverse: true,
    mt_shift_preset: mapping::ShiftPreset::LbRb,
});

pub fn thread_running() -> bool {
    THREAD_STATE.load(Acquire) == 1
}

/// Fallback poll invoked from the mod timer only if the background USB thread couldn't start.
pub fn poll_fallback() {
    let mut lg = LAST_LOCAL_GEN.load(Acquire);
    FALLBACK_CFG.try_with(|c| {
        poll_once(c, &mut lg);
    });
    LAST_LOCAL_GEN.store(lg, Release);
}

#[cfg(feature = "test-hook")]
pub fn poll_count() -> u32 {
    POLL_COUNT.load(Relaxed)
}

#[cfg(feature = "test-hook")]
pub fn set_synthetic_devices(devs: Vec<InputDevice>) {
    SYNTH_DEVS.with_spin(|v| *v = devs.clone());
    USE_SYNTH.store(true, Release);
}

/// Runs one poll+compute cycle (called from background thread on Windows, or directly in tests).
pub fn poll_once(local_cfg: &mut Config, last_gen: &mut u32) {
    let g = CFG_GEN.load(Acquire);
    if g != *last_gen {
        if let Some(c) = SHARED_CFG.try_with(|s| s.clone()) {
            *local_cfg = c;
            *last_gen = g;
        }
    }

    if RESCAN_REQ.swap(false, AcqRel) {
        let _ = winmm::refresh();
        let n = hid::rescan();
        viper::log!("universal-wheel: rescanned USB devices ({n} HID interfaces opened)");
    }

    #[cfg(feature = "test-hook")]
    let merged = if USE_SYNTH.load(Acquire) {
        SYNTH_DEVS.try_with(|v| v.clone()).unwrap_or_default()
    } else {
        let hid_devs = hid::poll();
        let winmm_devs = winmm::read_all();
        let m = devices::merge_devices(&hid_devs, &winmm_devs);
        HID_RAW.try_with(|slot| *slot = hid_devs);
        m
    };

    #[cfg(not(feature = "test-hook"))]
    let merged = {
        let hid_devs = hid::poll();
        let winmm_devs = winmm::read_all();
        let m = devices::merge_devices(&hid_devs, &winmm_devs);
        HID_RAW.try_with(|slot| *slot = hid_devs);
        m
    };

    let out = mapping::compute(local_cfg, &merged);
    SNAPSHOT.try_with(|slot| *slot = merged);
    LAST_OUT.try_with(|slot| *slot = out);
    POLL_COUNT.fetch_add(1, Relaxed);

    if local_cfg.enabled && local_cfg.has_any_binding() && DRIVING_ACTIVE.load(Acquire) {
        let spd = f32::from_bits(FWD_SPEED_BITS.load(Relaxed));
        inject::publish(&out, local_cfg.brake_to_reverse, spd, local_cfg.mt_shift_preset);
    }
}

#[cfg(all(target_os = "windows", target_arch = "x86_64"))]
mod imp {
    use super::*;
    use core::ffi::c_void;
    use viper::host::resolve_proc;

    type CreateThread = unsafe extern "system" fn(
        *mut c_void,
        usize,
        unsafe extern "system" fn(*mut c_void) -> u32,
        *mut c_void,
        u32,
        *mut u32,
    ) -> *mut c_void;
    type SleepFn = unsafe extern "system" fn(u32);
    type WaitSingle = unsafe extern "system" fn(*mut c_void, u32) -> u32;
    type CloseHandle = unsafe extern "system" fn(*mut c_void) -> i32;

    unsafe fn kernel(name: &str) -> Option<*const c_void> {
        resolve_proc("kernelbase.dll", name).or_else(|| resolve_proc("kernel32.dll", name))
    }

    unsafe extern "system" fn thread_main(_param: *mut c_void) -> u32 {
        let sleep_fn: Option<SleepFn> = kernel("Sleep").map(|p| core::mem::transmute(p));
        let mut local_cfg = Config::default();
        let mut last_gen = u32::MAX;
        while !STOP.load(Acquire) {
            poll_once(&mut local_cfg, &mut last_gen);
            if let Some(sl) = sleep_fn {
                let ms = if DRIVING_ACTIVE.load(Relaxed) { POLL_DRIVING_MS } else { POLL_IDLE_MS };
                sl(ms);
            }
        }
        0
    }

    pub fn ensure_started() {
        if THREAD_STATE.load(Acquire) != 0 {
            return;
        }
        // Pre-initialize HID API on home thread before spawning reader thread.
        let _ = hid::available();
        STOP.store(false, Release);
        unsafe {
            let Some(ct_ptr) = kernel("CreateThread") else {
                THREAD_STATE.store(2, Release);
                viper::log!("universal-wheel: CreateThread unavailable");
                return;
            };
            let create: CreateThread = core::mem::transmute(ct_ptr);
            let mut tid = 0u32;
            let h = create(core::ptr::null_mut(), 0, thread_main, core::ptr::null_mut(), 0, &mut tid);
            if h.is_null() {
                THREAD_STATE.store(2, Release);
                viper::log!("universal-wheel: failed to start USB reader thread (using timer fallback)");
            } else {
                THREAD_HANDLE.store(h as usize, Release);
                THREAD_STATE.store(1, Release);
                viper::log!("universal-wheel: background USB reader thread started (tid={tid})");
            }
        }
    }

    pub fn stop() {
        STOP.store(true, Release);
        let h = THREAD_HANDLE.swap(0, AcqRel);
        if h != 0 {
            unsafe {
                if let Some(wait_ptr) = kernel("WaitForSingleObject") {
                    let wait: WaitSingle = core::mem::transmute(wait_ptr);
                    wait(h as *mut c_void, 500);
                }
                if let Some(close_ptr) = kernel("CloseHandle") {
                    let close: CloseHandle = core::mem::transmute(close_ptr);
                    close(h as *mut c_void);
                }
            }
        }
        THREAD_STATE.store(0, Release);
        hid::close_all();
    }
}

#[cfg(not(all(target_os = "windows", target_arch = "x86_64")))]
mod imp {
    pub fn ensure_started() {}
    pub fn stop() {}
}

pub use imp::{ensure_started, stop};
