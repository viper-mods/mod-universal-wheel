//! Fallback Windows `winmm.dll` joystick reader (`joyGetNumDevs` / `joyGetDevCapsW` /
//! `joyGetPosEx` via dynamic PEB `LoadLibraryW` — zero static Windows imports).
//!
//! Used automatically for any legacy wheel or pedal controller whose raw HID interface cannot be
//! opened for shared read, deduplicated cleanly against open HID devices by `(vid, pid)`.

#![cfg_attr(not(all(target_os = "windows", target_arch = "x86_64")), allow(dead_code))]

use alloc::string::String;
use alloc::vec::Vec;

pub const AXIS_NAMES: [&str; 6] = ["X", "Y", "Z", "R", "U", "V"];
/// Generic Desktop usages matching winmm's 6 axes (`X, Y, Z, Rz, Slider, Dial`).
pub const AXIS_USAGES: [u16; 6] = [0x30, 0x31, 0x32, 0x35, 0x36, 0x37];

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Reading {
    pub index: u32,
    pub name: String,
    pub vid: u16,
    pub pid: u16,
    pub num_axes: u32,
    pub num_buttons: u32,
    pub raw_axes: [u32; 6],
    pub ranges: [(u32, u32); 6],
    pub buttons: u32,
    pub pov: Option<u32>,
}

impl Reading {
    pub fn unmapped(&self) -> bool {
        self.num_axes == 0 && self.num_buttons == 0
    }
}

#[cfg(all(target_os = "windows", target_arch = "x86_64"))]
mod imp {
    use super::*;
    use core::ffi::c_void;
    use core::sync::atomic::{AtomicU8, AtomicUsize, Ordering};
    use viper::host::{find_export, find_module, resolve_proc};

    #[repr(C)]
    #[derive(Default)]
    struct JoyInfoEx {
        size: u32,
        flags: u32,
        x: u32,
        y: u32,
        z: u32,
        r: u32,
        u: u32,
        v: u32,
        buttons: u32,
        button_number: u32,
        pov: u32,
        reserved1: u32,
        reserved2: u32,
    }

    #[repr(C)]
    struct JoyCapsW {
        mid: u16,
        pid: u16,
        name: [u16; 32],
        x_min: u32,
        x_max: u32,
        y_min: u32,
        y_max: u32,
        z_min: u32,
        z_max: u32,
        num_buttons: u32,
        period_min: u32,
        period_max: u32,
        r_min: u32,
        r_max: u32,
        u_min: u32,
        u_max: u32,
        v_min: u32,
        v_max: u32,
        caps: u32,
        max_axes: u32,
        num_axes: u32,
        max_buttons: u32,
        reg_key: [u16; 32],
        oem_vxd: [u16; 260],
    }

    const JOY_RETURNALL: u32 = 0xFF;
    const JOY_RETURNPOVCTS: u32 = 0x200;
    const JOYERR_NOERROR: u32 = 0;
    const POV_CENTERED: u32 = 0xFFFF;

    type NumDevs = unsafe extern "system" fn() -> u32;
    type GetPosEx = unsafe extern "system" fn(u32, *mut JoyInfoEx) -> u32;
    type GetDevCaps = unsafe extern "system" fn(usize, *mut JoyCapsW, u32) -> u32;
    type LoadLibraryW = unsafe extern "system" fn(*const u16) -> *const u8;
    type ConfigChanged = unsafe extern "system" fn(u32) -> u32;

    static STATE: AtomicU8 = AtomicU8::new(0);
    static FNS: [AtomicUsize; 3] = [AtomicUsize::new(0), AtomicUsize::new(0), AtomicUsize::new(0)];
    static CONFIG_CHANGED: AtomicUsize = AtomicUsize::new(0);

    unsafe fn winmm() -> Option<*const u8> {
        if let Some(b) = find_module("winmm.dll") {
            return Some(b);
        }
        let load: LoadLibraryW = core::mem::transmute::<*const c_void, LoadLibraryW>(
            resolve_proc("kernelbase.dll", "LoadLibraryW")
                .or_else(|| resolve_proc("kernel32.dll", "LoadLibraryW"))?,
        );
        let wide: Vec<u16> = "winmm.dll\0".encode_utf16().collect();
        let b = load(wide.as_ptr());
        (!b.is_null()).then_some(b)
    }

    fn fns() -> Option<(NumDevs, GetPosEx, GetDevCaps)> {
        if STATE.load(Ordering::Acquire) == 0 {
            let got = unsafe {
                winmm().and_then(|b| {
                    Some([
                        find_export(b, "joyGetNumDevs")? as usize,
                        find_export(b, "joyGetPosEx")? as usize,
                        find_export(b, "joyGetDevCapsW")? as usize,
                    ])
                })
            };
            match got {
                Some(f) => {
                    for (slot, p) in FNS.iter().zip(f) {
                        slot.store(p, Ordering::Relaxed);
                    }
                    let cc = unsafe { winmm().and_then(|b| find_export(b, "joyConfigChanged")) };
                    CONFIG_CHANGED.store(cc.map_or(0, |p| p as usize), Ordering::Relaxed);
                    STATE.store(1, Ordering::Release);
                    refresh();
                }
                None => {
                    viper::log!("universal-wheel: winmm joystick API unavailable");
                    STATE.store(2, Ordering::Release);
                }
            }
        }
        if STATE.load(Ordering::Acquire) != 1 {
            return None;
        }
        unsafe {
            Some((
                core::mem::transmute::<usize, NumDevs>(FNS[0].load(Ordering::Relaxed)),
                core::mem::transmute::<usize, GetPosEx>(FNS[1].load(Ordering::Relaxed)),
                core::mem::transmute::<usize, GetDevCaps>(FNS[2].load(Ordering::Relaxed)),
            ))
        }
    }

    pub fn refresh() -> bool {
        let p = CONFIG_CHANGED.load(Ordering::Relaxed);
        if p == 0 {
            return false;
        }
        let f = unsafe { core::mem::transmute::<usize, ConfigChanged>(p) };
        unsafe { f(0) == JOYERR_NOERROR }
    }

    fn wide(w: &[u16]) -> String {
        let end = w.iter().position(|&c| c == 0).unwrap_or(w.len());
        String::from_utf16_lossy(&w[..end])
    }

    pub fn read_all() -> Vec<Reading> {
        let Some((num, pos, get_caps)) = fns() else { return Vec::new() };
        let n = unsafe { num() }.min(16);
        let mut out = Vec::new();
        for i in 0..n {
            let mut info = JoyInfoEx {
                size: core::mem::size_of::<JoyInfoEx>() as u32,
                flags: JOY_RETURNALL | JOY_RETURNPOVCTS,
                ..Default::default()
            };
            if unsafe { pos(i, &mut info) } != JOYERR_NOERROR {
                continue;
            }
            let mut caps: JoyCapsW = unsafe { core::mem::zeroed() };
            let ok = unsafe { get_caps(i as usize, &mut caps, core::mem::size_of::<JoyCapsW>() as u32) } == JOYERR_NOERROR;
            if !ok {
                continue;
            }
            let r = Reading {
                index: i,
                name: wide(&caps.name),
                vid: caps.mid,
                pid: caps.pid,
                num_axes: caps.num_axes.min(6),
                num_buttons: caps.num_buttons.min(32),
                raw_axes: [info.x, info.y, info.z, info.r, info.u, info.v],
                ranges: [
                    (caps.x_min, caps.x_max),
                    (caps.y_min, caps.y_max),
                    (caps.z_min, caps.z_max),
                    (caps.r_min, caps.r_max),
                    (caps.u_min, caps.u_max),
                    (caps.v_min, caps.v_max),
                ],
                buttons: info.buttons,
                pov: (info.pov < 36000 && info.pov != POV_CENTERED).then_some(info.pov),
            };
            if !r.unmapped() {
                out.push(r);
            }
        }
        out
    }
}

#[cfg(not(all(target_os = "windows", target_arch = "x86_64")))]
mod imp {
    use super::*;
    pub fn refresh() -> bool { false }
    pub fn read_all() -> Vec<Reading> { Vec::new() }
}

pub use imp::{read_all, refresh};
