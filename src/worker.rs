//! Background 4 ms USB HID + `winmm` polling thread so USB I/O never stalls the game's render
//! or physics loop, plus shared thread-safe snapshot & config exchange with the home thread.

#![cfg_attr(not(all(target_os = "windows", target_arch = "x86_64")), allow(dead_code))]

use alloc::vec::Vec;
use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, AtomicUsize, Ordering::*};

use crate::devices::{self, InputDevice};
use crate::ffb::{self, DirectInputFfb, FfbEngine, FfbSettings, Telemetry};
use crate::mapping::{self, AxisRole, ButtonRole, Config, DrivingOutputs};
use crate::{hid, inject, mt_bridge, winmm};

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
    buttons: [None; ButtonRole::COUNT],
    steer_lock_deg: 360,
    steer_sens_pct: 100,
    steer_deadzone_pct: 2,
    steer_linearity_tenths: 13,
    steer_invert: false,
    throttle_deadzone_pct: 3,
    throttle_linearity_pct: 100,
    throttle_invert: false,
    brake_deadzone_pct: 3,
    brake_linearity_pct: 100,
    brake_invert: false,
    clutch_deadzone_pct: 5,
    clutch_linearity_pct: 100,
    clutch_invert: false,
    handbrake_deadzone_pct: 5,
    handbrake_invert: false,
    combined_pedals: false,
    brake_to_reverse: true,
    mt_direct_bridge: true,
    mt_shift_preset: mapping::ShiftPreset::LbRb,
    ffb_enabled: true,
    ffb_strength_pct: 70,
    ffb_centering_pct: 80,
    ffb_center_boost_pct: 0,
    ffb_rumble_pct: 60,
    ffb_impact_pct: 100,
    ffb_engine_pct: 0,
    ffb_rpm_vib_pct: 0,
    ffb_shift_enabled: true,
    ffb_shift_pct: 70,
    ffb_invert: false,
    nitro_strength_pct: 100,
    hf8_udp_enabled: false,
    hf8_udp_ip: [127, 0, 0, 1],
    hf8_udp_port: crate::udp_telemetry::DEFAULT_NLR_HFS_PORT,
    hf8_udp_intensity_pct: 100,
});
static CFG_GEN: AtomicU32 = AtomicU32::new(0);
static SHARED_TELEM: TryCell<Telemetry> = TryCell::new(Telemetry {
    driving: false,
    is_boat: false,
    speed_ms: 0.0,
    fwd_speed_ms: 0.0,
    lat_speed_ms: 0.0,
    vert_speed_ms: 0.0,
    dv_fwd: 0.0,
    dv_lat: 0.0,
    dv_vert: 0.0,
    d_roll: 0.0,
    d_pitch: 0.0,
    collided: false,
    airborne: false,
    engine_running: false,
    rpm_norm: 0.0,
    shift_kind: 0,
    shift_seq: 0,
    seq: 0,
});
static SNAPSHOT: TryCell<Vec<InputDevice>> = TryCell::new(Vec::new());
static HID_RAW: TryCell<Vec<hid::Device>> = TryCell::new(Vec::new());
static LAST_OUT: TryCell<DrivingOutputs> = TryCell::new(DrivingOutputs {
    steer: None,
    steer_physical: None,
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
static PREV_BUTTONS: AtomicU32 = AtomicU32::new(0);
static PENDING_BTN_EDGES: AtomicU32 = AtomicU32::new(0);
static CLUTCH_FILTER: TryCell<ClutchMedianFilter> = TryCell::new(ClutchMedianFilter::new());

/// Pure 3-sample sliding median filter on the analog clutch axis (250 Hz USB polling loop).
///
/// Rejects single-report electrical / Hall-sensor / potentiometer spikes on pedal release or
/// cruise with at most 1 USB poll (4 ms) latency, while preserving smooth analog ramps.
#[derive(Clone, Copy, Debug)]
pub struct ClutchMedianFilter {
    buf: [f32; 3],
    idx: usize,
    primed: bool,
}

impl ClutchMedianFilter {
    pub const fn new() -> Self {
        Self { buf: [0.0; 3], idx: 0, primed: false }
    }

    pub fn reset(&mut self) {
        self.buf = [0.0; 3];
        self.idx = 0;
        self.primed = false;
    }

    pub fn filter(&mut self, raw: Option<f32>) -> Option<f32> {
        let Some(v) = raw else {
            self.reset();
            return None;
        };
        let v = if v.is_finite() { v.clamp(0.0, 1.0) } else { 0.0 };
        if !self.primed {
            self.buf = [v, v, v];
            self.idx = 0;
            self.primed = true;
            return Some(v);
        }
        self.buf[self.idx] = v;
        self.idx = (self.idx + 1) % 3;
        Some(median3(self.buf[0], self.buf[1], self.buf[2]))
    }
}

#[inline]
fn median3(a: f32, b: f32, c: f32) -> f32 {
    if a <= b {
        if b <= c {
            b
        } else if a <= c {
            c
        } else {
            a
        }
    } else if a <= c {
        a
    } else if b <= c {
        c
    } else {
        b
    }
}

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
    if !active {
        SHARED_TELEM.with_spin(|t| {
            t.driving = false;
            t.speed_ms = 0.0;
            t.fwd_speed_ms = 0.0;
            t.lat_speed_ms = 0.0;
            t.vert_speed_ms = 0.0;
            t.dv_fwd = 0.0;
            t.dv_lat = 0.0;
            t.dv_vert = 0.0;
            t.airborne = false;
            t.engine_running = false;
            t.rpm_norm = 0.0;
        });
    }
}

pub fn set_telemetry(telem: Telemetry) {
    DRIVING_ACTIVE.store(telem.driving, Release);
    FWD_SPEED_BITS.store(telem.fwd_speed_ms.to_bits(), Relaxed);
    SHARED_TELEM.with_spin(|t| *t = telem);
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

/// Drains rising edges of all bound USB buttons captured at the 250 Hz USB reader rate.
pub fn take_button_edges() -> u32 {
    PENDING_BTN_EDGES.swap(0, AcqRel)
}

pub fn clear_button_edges() {
    PENDING_BTN_EDGES.store(0, Release);
}

static LAST_LOCAL_GEN: AtomicU32 = AtomicU32::new(u32::MAX);
static FALLBACK_CFG: TryCell<Config> = TryCell::new(Config {
    enabled: false,
    axes: [None; 5],
    buttons: [None; ButtonRole::COUNT],
    steer_lock_deg: 360,
    steer_sens_pct: 100,
    steer_deadzone_pct: 2,
    steer_linearity_tenths: 13,
    steer_invert: false,
    throttle_deadzone_pct: 3,
    throttle_linearity_pct: 100,
    throttle_invert: false,
    brake_deadzone_pct: 3,
    brake_linearity_pct: 100,
    brake_invert: false,
    clutch_deadzone_pct: 5,
    clutch_linearity_pct: 100,
    clutch_invert: false,
    handbrake_deadzone_pct: 5,
    handbrake_invert: false,
    combined_pedals: false,
    brake_to_reverse: true,
    mt_direct_bridge: true,
    mt_shift_preset: mapping::ShiftPreset::LbRb,
    ffb_enabled: true,
    ffb_strength_pct: 70,
    ffb_centering_pct: 80,
    ffb_center_boost_pct: 0,
    ffb_rumble_pct: 60,
    ffb_impact_pct: 100,
    ffb_engine_pct: 0,
    ffb_rpm_vib_pct: 0,
    ffb_shift_enabled: true,
    ffb_shift_pct: 70,
    ffb_invert: false,
    nitro_strength_pct: 100,
    hf8_udp_enabled: false,
    hf8_udp_ip: [127, 0, 0, 1],
    hf8_udp_port: crate::udp_telemetry::DEFAULT_NLR_HFS_PORT,
    hf8_udp_intensity_pct: 100,
});
static FALLBACK_FFB_ENG: TryCell<FfbEngine> = TryCell::new(FfbEngine::new());
static FALLBACK_FFB_DEV: TryCell<Option<DirectInputFfb>> = TryCell::new(None);

pub fn thread_running() -> bool {
    THREAD_STATE.load(Acquire) == 1
}

/// Fallback poll invoked from the mod timer only if the background USB thread couldn't start.
pub fn poll_fallback() {
    let mut lg = LAST_LOCAL_GEN.load(Acquire);
    FALLBACK_CFG.try_with(|c| {
        let out = poll_once(c, &mut lg);
        FALLBACK_FFB_ENG.try_with(|eng| {
            if ffb::take_test_pulse_req() {
                eng.trigger_test_pulse();
            }
            let force_rescan = ffb::take_rescan_req();
            let telem = SHARED_TELEM.with_spin(|t| *t).unwrap_or_default();
            let wheel_pos = out
                .steer_physical
                .map(|p| (p * c.effective_steer_gain()).clamp(-1.0, 1.0))
                .or(out.steer)
                .unwrap_or(0.0);
            let ffb_out = eng.step(FfbSettings::from_config(c), &telem, wheel_pos, 0.08);
            let pref = c.axes[AxisRole::Steering as usize].map(|b| b.dev);
            FALLBACK_FFB_DEV.try_with(|slot| {
                let dev = slot.get_or_insert_with(DirectInputFfb::new);
                dev.apply(&ffb_out, pref, c.ffb_enabled, force_rescan);
            });
        });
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
pub fn poll_once(local_cfg: &mut Config, last_gen: &mut u32) -> DrivingOutputs {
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
        ffb::request_rescan();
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

    let mut out = mapping::compute(local_cfg, &merged);
    if let Some(filtered) = CLUTCH_FILTER.try_with(|f| f.filter(out.clutch)) {
        out.clutch = filtered;
    }
    SNAPSHOT.try_with(|slot| *slot = merged);
    LAST_OUT.try_with(|slot| *slot = out);
    POLL_COUNT.fetch_add(1, Relaxed);

    if local_cfg.enabled && local_cfg.has_any_binding() && DRIVING_ACTIVE.load(Acquire) {
        let prev = PREV_BUTTONS.swap(out.buttons, AcqRel);
        let rising = out.buttons & !prev;
        if rising != 0 {
            PENDING_BTN_EDGES.fetch_or(rising, AcqRel);
        }
        let spd = f32::from_bits(FWD_SPEED_BITS.load(Relaxed));
        inject::publish(
            &out,
            local_cfg.brake_to_reverse,
            spd,
            local_cfg.mt_shift_preset,
            mt_bridge::is_live(),
            mt_bridge::is_mt_enabled(),
        );
    } else {
        PREV_BUTTONS.store(out.buttons, Release);
        PENDING_BTN_EDGES.store(0, Release);
    }
    out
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
        let mut ffb_eng = FfbEngine::new();
        let mut ffb_dev = DirectInputFfb::new();
        let mut last_tick_ms = ffb::now_ms();
        let mut last_telem = Telemetry::default();
        while !STOP.load(Acquire) {
            let out = poll_once(&mut local_cfg, &mut last_gen);
            let now = ffb::now_ms();
            let dt_s = if last_tick_ms != 0 && now > last_tick_ms {
                ((now - last_tick_ms) as f32 / 1000.0).clamp(0.002, 0.1)
            } else {
                POLL_DRIVING_MS as f32 / 1000.0
            };
            last_tick_ms = now;

            if ffb::take_test_pulse_req() {
                ffb_eng.trigger_test_pulse();
            }
            let force_rescan = ffb::take_rescan_req();
            if let Some(t) = SHARED_TELEM.with_spin(|t| *t) {
                last_telem = t;
            }
            let wheel_pos = out
                .steer_physical
                .map(|p| (p * local_cfg.effective_steer_gain()).clamp(-1.0, 1.0))
                .or(out.steer)
                .unwrap_or(0.0);
            let ffb_out = ffb_eng.step(FfbSettings::from_config(&local_cfg), &last_telem, wheel_pos, dt_s);
            let pref_dev = local_cfg.axes[AxisRole::Steering as usize].map(|b| b.dev);
            ffb_dev.apply(&ffb_out, pref_dev, local_cfg.ffb_enabled, force_rescan);

            if let Some(sl) = sleep_fn {
                let active = DRIVING_ACTIVE.load(Relaxed) || ffb_eng.test_pulse_active();
                let ms = if active { POLL_DRIVING_MS } else { POLL_IDLE_MS };
                sl(ms);
            }
        }
        // Ironclad safety zero & COM release before thread exit.
        ffb_dev.close();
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
        FALLBACK_FFB_DEV.with_spin(|slot| {
            if let Some(mut dev) = slot.take() {
                dev.close();
            }
        });
        hid::close_all();
    }
}

#[cfg(not(all(target_os = "windows", target_arch = "x86_64")))]
mod imp {
    pub fn ensure_started() {}
    pub fn stop() {}
}

pub use imp::{ensure_started, stop};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clutch_median_filter_rejects_single_report_release_spike_and_preserves_ramps() {
        let mut f = ClutchMedianFilter::new();
        // Prime at rest, press smoothly, release to 0.0.
        assert_eq!(f.filter(Some(0.0)), Some(0.0));
        assert_eq!(f.filter(Some(0.40)), Some(0.0));
        assert_eq!(f.filter(Some(0.85)), Some(0.40));
        assert_eq!(f.filter(Some(1.0)), Some(0.85));
        assert_eq!(f.filter(Some(1.0)), Some(1.0));
        // Release to 0.0 -> two 0.0 reports settle cleanly at 0.0.
        assert_eq!(f.filter(Some(0.0)), Some(1.0));
        assert_eq!(f.filter(Some(0.0)), Some(0.0));
        assert_eq!(f.filter(Some(0.0)), Some(0.0));
        // Single-report 0.85 electrical/Hall spike right after release is 100% rejected!
        assert_eq!(f.filter(Some(0.85)), Some(0.0));
        assert_eq!(f.filter(Some(0.0)), Some(0.0));
        assert_eq!(f.filter(Some(0.0)), Some(0.0));
        // Unbound / None resets cleanly.
        assert_eq!(f.filter(None), None);
        assert_eq!(f.filter(Some(0.60)), Some(0.60));
    }
}
