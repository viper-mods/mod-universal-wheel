//! Conflict-free GTA VI 1.0.2.1 analog vehicle control & digital button injection.
//!
//! Coexists cleanly with `Keyboard & Mouse` (`kbm`), `default_emulator.dll` (`VIPER_EMU_KBM=1` on
//! Vodka/LARP/Darner/VIctory), `Aircraft Tools` (`remove-flight-ceiling`), and `Manual Transmission`:
//! - **Primary analog & action hook**: redirects the verified `jmp rel32` tail-jump at
//!   `0x04DB_866C -> 0x04DB_86A0` (`ActionState_Value`) plus the 9 direct `call` sites to
//!   `0x04DB_86A0`, forwarding straight into `base + 0x04DB_86A0` (which seamlessly chains into
//!   `Aircraft Tools`'s prologue detour if also installed, and never collides with `kbm`'s
//!   `0x04DB_8656` hook).
//! - **Optional secondary `CPadDevice::Update` (`0x007A_4150`) digital button hook**: injects
//!   gamepad button bits (`RB/LB/B/X/D-Pad/L3/View/R3`) for single-frame edge-triggered actions
//!   and `Manual Transmission` pad polling; if another mod already owns `0x007A_4150`, it degrades
//!   gracefully while the primary action hook still handles all analog & `INPUT_*` actions.
//! - Active **only** while the player is driving a land vehicle or boat (never on foot, never in
//!   aircraft, never while any VIper mod menu is open).

#![cfg_attr(not(all(target_os = "windows", target_arch = "x86_64")), allow(dead_code))]

use alloc::string::String;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering::*};

use crate::mapping::{ButtonRole, DrivingOutputs, ShiftPreset};

// Verified GTA VI 1.0.2.1 control action IDs from ACTION_HASH_TABLE (`0x0619_1240`).
pub const ID_NEXT_CAMERA: u16 = 1;
pub const ID_LOOK_BEHIND: u16 = 55;
pub const ID_VEH_MOVE_LR: u16 = 154;
pub const ID_VEH_MOVE_LEFT_ONLY: u16 = 158;
pub const ID_VEH_MOVE_RIGHT_ONLY: u16 = 159;
pub const ID_VEH_ACCELERATE: u16 = 165;
pub const ID_VEH_BRAKE: u16 = 166;
pub const ID_VEH_HEADLIGHT: u16 = 168;
pub const ID_VEH_HANDBRAKE: u16 = 170;
pub const ID_VEH_HORN: u16 = 177;
pub const ID_VEH_BOAT_TURN_LR: u16 = 274;
pub const ID_VEH_BOAT_ACCELERATE: u16 = 277;
pub const ID_VEH_BOAT_BRAKE: u16 = 280;
// Manual Transmission controller shift, clutch & trigger actions (`INPUT_FRONTEND_*`).
pub const ID_FRONTEND_DOWN: u16 = 380;
pub const ID_FRONTEND_UP: u16 = 381;
pub const ID_FRONTEND_CANCEL: u16 = 397; // B / Circle
pub const ID_FRONTEND_X: u16 = 398;      // X / Square
pub const ID_FRONTEND_LB: u16 = 400;     // LB / L1
pub const ID_FRONTEND_RB: u16 = 401;     // RB / R1
pub const ID_FRONTEND_LT: u16 = 402;     // LT / L2 (MT brake)
pub const ID_FRONTEND_RT: u16 = 403;     // RT / R2 (MT throttle / free-rev)
pub const ID_FRONTEND_LS: u16 = 404;     // L3 (MT clutch preset)

pub const SLOT_IDS: [u16; 22] = [
    ID_VEH_MOVE_LR,         // 0
    ID_VEH_MOVE_LEFT_ONLY,  // 1
    ID_VEH_MOVE_RIGHT_ONLY, // 2
    ID_VEH_ACCELERATE,      // 3
    ID_VEH_BRAKE,           // 4
    ID_VEH_HANDBRAKE,       // 5
    ID_VEH_HORN,            // 6
    ID_VEH_HEADLIGHT,       // 7
    ID_LOOK_BEHIND,         // 8
    ID_NEXT_CAMERA,         // 9
    ID_VEH_BOAT_TURN_LR,    // 10
    ID_VEH_BOAT_ACCELERATE, // 11
    ID_VEH_BOAT_BRAKE,      // 12
    ID_FRONTEND_LB,         // 13
    ID_FRONTEND_RB,         // 14
    ID_FRONTEND_CANCEL,     // 15
    ID_FRONTEND_X,          // 16
    ID_FRONTEND_UP,         // 17
    ID_FRONTEND_DOWN,       // 18
    ID_FRONTEND_LS,         // 19
    ID_FRONTEND_LT,         // 20
    ID_FRONTEND_RT,         // 21
];

/// Dynamic slot index for `INPUT_VEH_RADIO_WHEEL` (resolved by JOAAT hash in `ACTION_HASH_TABLE`).
pub const SLOT_RADIO_WHEEL: usize = SLOT_IDS.len();
const SLOTS: usize = SLOT_IDS.len() + 1;
const NONE: u32 = u32::MAX;

static ACTIVE: AtomicBool = AtomicBool::new(false);
static PAD_ACTIVE: AtomicBool = AtomicBool::new(false);
static STATES: [AtomicUsize; SLOTS] = [const { AtomicUsize::new(0) }; SLOTS];
static VALUES: [AtomicU32; SLOTS] = [const { AtomicU32::new(NONE) }; SLOTS];
static PAD_MASK: AtomicU32 = AtomicU32::new(0);
static PAD_STEER: AtomicU32 = AtomicU32::new(NONE);
static PAD_LT: AtomicU32 = AtomicU32::new(NONE);
static PAD_RT: AtomicU32 = AtomicU32::new(NONE);
static HITS_STEER: AtomicU32 = AtomicU32::new(0);
static HITS_THR: AtomicU32 = AtomicU32::new(0);
static HITS_BRK: AtomicU32 = AtomicU32::new(0);
static HITS_PAD: AtomicU32 = AtomicU32::new(0);

// CPadDevice bit indices (verified in GTA VI 1.0.2.1 `CPadDevice::Update` `0x007A_4150` /
// `WRITE_BUTTON` `0x0439_EEB0`, `PAD_DEVICE_BUTTON_BITS`).
// Only non-conflicting dedicated bits are written to CPadDevice; driving actions, headlights,
// turn signals, and MT shifts never touch D-Pad/shoulder bits so they never trigger unintended
// GTA VI controls or collide with other mods.
pub const PAD_BIT_VIEW: u32 = 1 << 8; // View (Camera switch)

/// Returns `true` for land vehicles & boats (excludes Planes `1`, Helis `5/6`, Blimps `8` so
/// Universal Wheel & Pedals never interferes with Aircraft Tools).
pub fn is_driving_vehicle_type(vtype: u8) -> bool {
    !matches!(vtype, 1 | 5 | 6 | 8)
}

pub fn set_active(axes: bool, pad: bool) {
    ACTIVE.store(axes, Relaxed);
    PAD_ACTIVE.store(pad, Relaxed);
    if !axes {
        for v in &VALUES {
            v.store(NONE, Relaxed);
        }
    }
    if !pad {
        PAD_MASK.store(0, Relaxed);
        PAD_STEER.store(NONE, Relaxed);
        PAD_LT.store(NONE, Relaxed);
        PAD_RT.store(NONE, Relaxed);
    }
}

fn opt_to_bits(v: Option<f32>) -> u32 {
    v.filter(|x| x.is_finite()).map(f32::to_bits).unwrap_or(NONE)
}

fn set_slot(slot: usize, v: Option<f32>) {
    if slot < SLOTS {
        VALUES[slot].store(opt_to_bits(v), Relaxed);
    }
}

pub fn set_state(slot: usize, state: usize) {
    if slot < SLOTS {
        STATES[slot].store(state, Relaxed);
    }
}

pub fn take_hit_counts() -> (u32, u32, u32, u32) {
    (
        HITS_STEER.swap(0, Relaxed),
        HITS_THR.swap(0, Relaxed),
        HITS_BRK.swap(0, Relaxed),
        HITS_PAD.swap(0, Relaxed),
    )
}

/// Complete injection plan: per-action `ActionState_Value` slots + `CPadDevice` analog stick/triggers
/// + non-conflicting digital pad bits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InjectionPlan {
    pub slots: [Option<f32>; SLOTS],
    pub pad_mask: u32,
    pub pad_steer: Option<f32>,
    pub pad_lt: Option<f32>,
    pub pad_rt: Option<f32>,
}

/// Pure function mapping computed wheel/pedal outputs into action slot values, `CPadDevice` analog
/// triggers/stick, and non-conflicting digital pad bits.
///
/// When `mt_direct_bridge` is `true` (`viper-manual-transmission` v0.4.22+ connected via
/// `g.call_export`), all legacy `INPUT_FRONTEND_*` shift/clutch slots (`13..=19`) are suppressed
/// automatically so wheel paddles & clutch NEVER double-shift — even if the user also keeps a
/// controller preset active in Manual Transmission!
pub fn compute_injection_plan(
    out: &DrivingOutputs,
    brake_to_reverse: bool,
    fwd_speed_ms: f32,
    mt_preset: ShiftPreset,
    mt_direct_bridge: bool,
    mt_enabled: bool,
) -> InjectionPlan {
    let mut vals = [None; SLOTS];
    let mut pad = 0u32;
    let mut pad_steer = None;
    let mut pad_lt = None;
    let mut pad_rt = None;

    if let Some(s) = out.steer {
        let s = s.clamp(-1.0, 1.0);
        vals[0] = Some(s);
        vals[1] = Some((-s).max(0.0));
        vals[2] = Some(s.max(0.0));
        vals[10] = Some(s);
        pad_steer = Some(s);
    }

    if let Some(t) = out.throttle {
        let t = t.clamp(0.0, 1.0);
        vals[3] = Some(t);
        vals[11] = Some(t);
        vals[21] = Some(t); // INPUT_FRONTEND_RT (Manual Transmission free-rev & throttle)
        pad_rt = Some(t);   // CPadDevice analog[1] (RT)
    }

    let mut extra_hb: f32 = 0.0;
    if let Some(b) = out.brake {
        let b = b.clamp(0.0, 1.0);
        // When Manual Transmission itself is enabled, it already prevents auto-reverse in 1st gear
        // and needs the true brake pedal at standstill (burnouts, Park lockout, stopping creep).
        if !mt_enabled && !brake_to_reverse && fwd_speed_ms <= 0.45 && b > 0.05 {
            // Hold vehicle stopped via handbrake instead of shifting into GTA auto-reverse.
            vals[4] = Some(0.0);
            vals[12] = Some(0.0);
            vals[20] = Some(0.0);
            pad_lt = Some(0.0);
            extra_hb = b;
        } else {
            vals[4] = Some(b);
            vals[12] = Some(b);
            vals[20] = Some(b); // INPUT_FRONTEND_LT (Manual Transmission brake)
            pad_lt = Some(b);   // CPadDevice analog[0] (LT)
        }
    }

    // Exact per-action injection (NO physical RB/LB/L3/R3/D-Pad bits on CPadDevice!) so mapped
    // wheel buttons NEVER trigger conflicting GTA VI actions (drive-by aim/shoot, handbrake, horn,
    // cinematic cam, phone, weapon wheel) or unwanted Manual Transmission gear shifts!
    let hb = out.handbrake.map(|v| v.clamp(0.0, 1.0)).unwrap_or(0.0).max(extra_hb);
    if out.handbrake.is_some() || extra_hb > 0.0 {
        vals[5] = Some(hb);
    }

    if out.btn(ButtonRole::Horn) {
        vals[6] = Some(1.0);
    }
    // Headlights, Left/Right Turn Signals, and Nitro are handled directly via GTA VI 1.0.2.1
    // native vehicle commands in `lib.rs` (zero D-Pad / CPadDevice bit conflicts!).
    if out.btn(ButtonRole::LookBehind) {
        vals[8] = Some(1.0);
    }
    if out.btn(ButtonRole::Camera) {
        vals[9] = Some(1.0);
        pad |= PAD_BIT_VIEW;
    }
    if out.btn(ButtonRole::Radio) {
        vals[SLOT_RADIO_WHEEL] = Some(1.0);
    }

    // Legacy fallback ONLY when `viper-manual-transmission` direct export bridge is NOT connected.
    // While the Direct MT Bridge is live, shifts & analog clutch go straight via `g.call_export`
    // with zero conflict and zero double-shifting!
    if !mt_direct_bridge && mt_preset != ShiftPreset::Off {
        let up = out.btn(ButtonRole::ShiftUp);
        let dn = out.btn(ButtonRole::ShiftDown);
        match mt_preset {
            ShiftPreset::LbRb => {
                if up {
                    vals[14] = Some(1.0);
                }
                if dn {
                    vals[13] = Some(1.0);
                }
            }
            ShiftPreset::CircleSquare => {
                if up {
                    vals[15] = Some(1.0);
                }
                if dn {
                    vals[16] = Some(1.0);
                }
            }
            ShiftPreset::DpadUpDown => {
                if up {
                    vals[17] = Some(1.0);
                }
                if dn {
                    vals[18] = Some(1.0);
                }
            }
            ShiftPreset::Off => {}
        }

        // Legacy clutch fallback (>35% depressed) for older MT builds.
        if out.clutch.unwrap_or(0.0) > 0.35 {
            vals[19] = Some(1.0);
        }
    }

    InjectionPlan { slots: vals, pad_mask: pad, pad_steer, pad_lt, pad_rt }
}

/// Publishes live driving outputs to the hook atomics.
pub fn publish(
    out: &DrivingOutputs,
    brake_to_reverse: bool,
    fwd_speed_ms: f32,
    mt_preset: ShiftPreset,
    mt_direct_bridge: bool,
    mt_enabled: bool,
) {
    let plan = compute_injection_plan(out, brake_to_reverse, fwd_speed_ms, mt_preset, mt_direct_bridge, mt_enabled);
    for (i, v) in plan.slots.iter().enumerate() {
        set_slot(i, *v);
    }
    PAD_MASK.store(plan.pad_mask, Relaxed);
    PAD_STEER.store(opt_to_bits(plan.pad_steer), Relaxed);
    PAD_LT.store(opt_to_bits(plan.pad_lt), Relaxed);
    PAD_RT.store(opt_to_bits(plan.pad_rt), Relaxed);
}

#[inline]
fn fabs(x: f32) -> f32 {
    if x < 0.0 { -x } else { x }
}

/// Largest-deflection mix: wheel/pedal wins when deflected farther than keyboard/pad.
pub fn mix(game: f32, wheel: Option<f32>) -> (f32, bool) {
    match wheel {
        Some(w) if fabs(w) >= fabs(game) => (w, true),
        _ => (game, false),
    }
}

#[cfg(all(target_os = "windows", target_arch = "x86_64"))]
mod imp {
    use super::*;
    use alloc::format;
    use core::ffi::c_void;
    use viper::hooks::{self, CallSite, HookStatus, TailJumpSite};

    const VALUE_TARGET_RVA: u32 = 0x04DB_86A0;
    const VALUE_TAIL_JUMP_RVA: u32 = 0x04DB_866C;
    const VALUE_CALL_SITES: [u32; 9] = [
        0x004B_7E7F,
        0x00B6_0199,
        0x00B6_01F6,
        0x00B6_02AB,
        0x00B6_0334,
        0x00BE_9CF7,
        0x00BE_9D31,
        0x043A_2539,
        0x043A_2597,
    ];

    const PAD_RVA: u32 = 0x007A_4150;
    const PAD_PROLOGUE: [u8; 19] = [
        0x41, 0x57, 0x41, 0x56, 0x41, 0x55, 0x41, 0x54, 0x56, 0x57, 0x55, 0x53, 0x48, 0x81, 0xec, 0xf8, 0x00, 0x00,
        0x00,
    ];

    const PAD_ONE: usize = 0x0AB7_78D0;
    const CC_ACTIONS: usize = 0x308;
    const CC_SCHEME: usize = 0x2A45;
    const CC_BINDINGS: usize = 0x2A50;
    const RESOLVE_ACTION: usize = 0x0501_BDD0;
    const ACTION_STATE: usize = 0xD0;
    const ACTION_COUNT: usize = 0x35C;
    const ACTION_HASH_TABLE: usize = 0x0619_1240;

    const fn joaat_lower(s: &[u8]) -> u32 {
        let mut h: u32 = 0;
        let mut i = 0;
        while i < s.len() {
            let mut b = s[i];
            if b >= b'A' && b <= b'Z' {
                b += 32;
            }
            h = h.wrapping_add(b as u32);
            h = h.wrapping_add(h << 10);
            h ^= h >> 6;
            i += 1;
        }
        h = h.wrapping_add(h << 3);
        h ^= h >> 11;
        h = h.wrapping_add(h << 15);
        h
    }

    const HASH_VEH_RADIO_WHEEL: u32 = joaat_lower(b"INPUT_VEH_RADIO_WHEEL");

    const PAD_USER: usize = 0x2C;
    const PAD_BUTTONS: usize = 0x30;
    const PAD_PREV_BUTTONS: usize = 0x34;
    const PAD_LS_X: usize = 0x38;
    const PAD_ANALOG: usize = 0x48; // analog[0] = LT (+0x48), analog[1] = RT (+0x4C)
    const PAD_CONNECTED: usize = 0x45C;
    const PAD_RAW_BUTTONS: usize = 0x4A8;

    static GAME_BASE: AtomicUsize = AtomicUsize::new(0);
    static TRAMP_PAD: AtomicUsize = AtomicUsize::new(0);
    static OURS: AtomicU32 = AtomicU32::new(0);
    static LAST_PAD: AtomicU32 = AtomicU32::new(0);

    type ValueFn = unsafe extern "system" fn(*const u8, f32, u32) -> f32;
    type PadFn = unsafe extern "system" fn(*mut u8);

    unsafe extern "system" fn value_hook(state: *const u8, raw: f32, flags: u32) -> f32 {
        let mut v = raw;
        if ACTIVE.load(Relaxed) && !state.is_null() {
            let s = state as usize;
            for i in 0..SLOTS {
                if STATES[i].load(Relaxed) == s {
                    let bits = VALUES[i].load(Relaxed);
                    let (out, swapped) = mix(raw, (bits != NONE).then(|| f32::from_bits(bits)));
                    v = out;
                    if swapped {
                        if i == 0 || i == 10 {
                            HITS_STEER.fetch_add(1, Relaxed);
                        } else if i == 3 || i == 11 || i == 21 {
                            HITS_THR.fetch_add(1, Relaxed);
                        } else if i == 4 || i == 12 || i == 20 {
                            HITS_BRK.fetch_add(1, Relaxed);
                        }
                    }
                    break;
                }
            }
        }
        let target = GAME_BASE.load(Acquire) + VALUE_TARGET_RVA as usize;
        core::mem::transmute::<usize, ValueFn>(target)(state, v, flags)
    }

    unsafe extern "system" fn pad_hook(pad: *mut u8) {
        let t = TRAMP_PAD.load(Acquire);
        core::mem::transmute::<usize, PadFn>(t)(pad);
        if pad.is_null() || pad.add(PAD_USER).cast::<i32>().read_unaligned() != 0 {
            return;
        }
        let analog = pad.add(PAD_ANALOG).cast::<f32>();
        if PAD_ACTIVE.load(Relaxed) {
            let mut touched = false;
            let s_bits = PAD_STEER.load(Relaxed);
            if s_bits != NONE {
                let s = f32::from_bits(s_bits);
                if fabs(s) > 0.001 {
                    let ls_x = pad.add(PAD_LS_X).cast::<f32>();
                    let (out, sw) = mix(ls_x.read_unaligned(), Some(s));
                    if sw {
                        ls_x.write_unaligned(out);
                        touched = true;
                    }
                }
            }
            let lt_bits = PAD_LT.load(Relaxed);
            if lt_bits != NONE {
                let lt = f32::from_bits(lt_bits);
                if lt > 0.001 {
                    let cur = analog.add(0).read();
                    if lt >= cur {
                        analog.add(0).write(lt);
                        touched = true;
                    }
                }
            }
            let rt_bits = PAD_RT.load(Relaxed);
            if rt_bits != NONE {
                let rt = f32::from_bits(rt_bits);
                if rt > 0.001 {
                    let cur = analog.add(1).read();
                    if rt >= cur {
                        analog.add(1).write(rt);
                        touched = true;
                    }
                }
            }
            if touched {
                HITS_PAD.fetch_add(1, Relaxed);
            }
        }
        let mask = if PAD_ACTIVE.load(Relaxed) { PAD_MASK.load(Relaxed) & 0xFFFF } else { 0 };
        let last = LAST_PAD.swap(mask, Relaxed);
        if mask == 0 && last == 0 {
            return;
        }
        let b = pad.add(PAD_BUTTONS).cast::<u32>();
        let prev = pad.add(PAD_PREV_BUTTONS).cast::<u32>();
        let raw = pad.add(PAD_RAW_BUTTONS).cast::<u32>();
        if (last & !3) != 0 {
            prev.write(prev.read() | (last & !3));
        }
        let mut gone = last & !mask;
        if gone != 0 {
            let real_pad = if pad.add(PAD_CONNECTED).read() == 1 {
                raw.read_unaligned()
            } else {
                0
            };
            let clear_bits = (gone & !real_pad) & !3;
            b.write(b.read() & !clear_bits);
            raw.write_unaligned(raw.read_unaligned() & !clear_bits);
            while gone != 0 {
                let i = gone.trailing_zeros() as usize;
                gone &= gone - 1;
                if i < 2 || (real_pad & (1 << i)) == 0 {
                    analog.add(i).write(0.0);
                }
            }
        }
        if mask == 0 {
            return;
        }
        b.write(b.read() | (mask & !3));
        raw.write_unaligned(raw.read_unaligned() | (mask & !3));
        let mut m = mask;
        while m != 0 {
            let i = m.trailing_zeros() as usize;
            m &= m - 1;
            analog.add(i).write(1.0);
        }
    }

    pub fn install() -> String {
        let base = hooks::game_base();
        let size = hooks::game_size();
        if base == 0 {
            return String::from("not linked to game");
        }
        GAME_BASE.store(base, Release);
        let mut out = String::new();

        if OURS.load(Acquire) & 1 == 0 {
            let calls: [CallSite; 9] = VALUE_CALL_SITES.map(|call_rva| CallSite {
                call_rva,
                original_rva: VALUE_TARGET_RVA,
                replacement: value_hook as *const c_void,
            });
            let jumps = [TailJumpSite {
                jump_rva: VALUE_TAIL_JUMP_RVA,
                original_rva: VALUE_TARGET_RVA,
                replacement: value_hook as *const c_void,
            }];
            match unsafe { hooks::redirect_with_tail_jumps(base, size, &calls, &jumps) } {
                Ok(HookStatus::Installed) => {
                    OURS.fetch_or(1, AcqRel);
                    out.push_str("axes/action hook OK");
                }
                Ok(HookStatus::AlreadyPatched) => out.push_str("axes hook skipped (already patched)"),
                Err(e) => out.push_str(&format!("axes hook failed: {e}")),
            }
        } else {
            out.push_str("axes/action hook OK");
        }

        if OURS.load(Acquire) & 2 == 0 {
            match unsafe {
                hooks::detour_prologue(base, size, PAD_RVA, &PAD_PROLOGUE, pad_hook as *const c_void, Some(&TRAMP_PAD))
            } {
                Ok(Some(_)) => {
                    OURS.fetch_or(2, AcqRel);
                    out.push_str(", pad hook OK");
                }
                Ok(None) => out.push_str(", pad hook shared (using action hook)"),
                Err(e) => out.push_str(&format!(", pad hook note: {e}")),
            }
        } else {
            out.push_str(", pad hook OK");
        }
        out
    }

    pub fn installed() -> (bool, bool) {
        let o = OURS.load(Acquire);
        (o & 1 != 0, o & 2 != 0)
    }

    fn orig_branch_bytes(opcode: u8, site_rva: u32, target_rva: u32) -> [u8; 5] {
        let disp = (target_rva as i64 - (site_rva as i64 + 5)) as i32;
        let mut b = [opcode; 5];
        b[1..].copy_from_slice(&disp.to_le_bytes());
        b
    }

    pub fn uninstall() {
        set_active(false, false);
        let base = hooks::game_base();
        if base == 0 {
            return;
        }
        let size = hooks::game_size();
        if OURS.load(Acquire) & 1 != 0 {
            let restore_one = |opcode: u8, site_rva: u32| unsafe {
                let cur_slice = core::slice::from_raw_parts((base + site_rva as usize) as *const u8, 5);
                let mut cur = [0u8; 5];
                cur.copy_from_slice(cur_slice);
                let orig = orig_branch_bytes(opcode, site_rva, VALUE_TARGET_RVA);
                let _ = hooks::patch_bytes(base, size, site_rva, &cur, &orig, true);
            };
            restore_one(0xE9, VALUE_TAIL_JUMP_RVA);
            for site in VALUE_CALL_SITES {
                restore_one(0xE8, site);
            }
            OURS.fetch_and(!1, AcqRel);
        }
        if OURS.load(Acquire) & 2 != 0 {
            unsafe {
                let now = core::slice::from_raw_parts((base + PAD_RVA as usize) as *const u8, 14);
                let mut cur = [0u8; 14];
                cur.copy_from_slice(now);
                let _ = hooks::patch_bytes(base, size, PAD_RVA, &cur, &PAD_PROLOGUE[..14], true);
            }
            OURS.fetch_and(!2, AcqRel);
        }
    }

    pub fn state_of(id: u16) -> usize {
        let base = hooks::game_base();
        if base == 0 || id as usize >= ACTION_COUNT {
            return 0;
        }
        unsafe {
            let pad = (base + PAD_ONE) as *const u8;
            let actions = pad.add(CC_ACTIONS).cast::<usize>().read_unaligned();
            let scheme = pad.add(CC_SCHEME).read();
            let b = pad.add(CC_BINDINGS + 4 * id as usize);
            let index = b.cast::<u16>().read_unaligned();
            let bscheme = b.add(2).read();
            if actions == 0 || index == 0 || bscheme == 0 {
                return 0;
            }
            let resolve: unsafe extern "system" fn(usize, u8, u16, u8) -> usize =
                core::mem::transmute(base + RESOLVE_ACTION);
            let action = resolve(actions, scheme, index, bscheme);
            if action == 0 {
                return 0;
            }
            action + ACTION_STATE
        }
    }

    fn find_action_id_by_hash(target_hash: u32) -> Option<u16> {
        let base = hooks::game_base();
        if base == 0 {
            return None;
        }
        unsafe {
            let table = (base + ACTION_HASH_TABLE) as *const u32;
            for id in 0..ACTION_COUNT {
                if table.add(id).read_unaligned() == target_hash {
                    return Some(id as u16);
                }
            }
        }
        None
    }

    pub fn resolve_all_states() {
        for (i, &id) in SLOT_IDS.iter().enumerate() {
            set_state(i, state_of(id));
        }
        let radio_state = find_action_id_by_hash(HASH_VEH_RADIO_WHEEL)
            .map(state_of)
            .unwrap_or(0);
        set_state(SLOT_RADIO_WHEEL, radio_state);
    }

    /// Reads GTA VI's `CVehicle::m_vehicleType` (`veh + 0xFA`).
    pub fn vehicle_type(addr: usize) -> Option<u8> {
        if addr < 0x10000 {
            return None;
        }
        Some(unsafe { ((addr + 0xFA) as *const u8).read() })
    }
}

#[cfg(not(all(target_os = "windows", target_arch = "x86_64")))]
mod imp {
    use super::*;
    pub fn install() -> String { String::from("host stub") }
    pub fn installed() -> (bool, bool) { (false, false) }
    pub fn uninstall() { set_active(false, false); }
    pub fn resolve_all_states() {}
    pub fn vehicle_type(_addr: usize) -> Option<u8> { None }
}

pub use imp::{install, installed, resolve_all_states, uninstall, vehicle_type};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn driving_vehicle_type_excludes_aircraft_only() {
        assert!(is_driving_vehicle_type(0)); // car/truck
        assert!(is_driving_vehicle_type(2)); // boat/sub
        assert!(is_driving_vehicle_type(4)); // motorcycle
        assert!(!is_driving_vehicle_type(1)); // plane
        assert!(!is_driving_vehicle_type(5)); // heli
        assert!(!is_driving_vehicle_type(6)); // heli variant
        assert!(!is_driving_vehicle_type(8)); // blimp
    }

    #[test]
    fn brake_to_reverse_off_holds_handbrake_at_standstill() {
        let out = DrivingOutputs {
            steer: Some(0.25),
            steer_physical: Some(0.25),
            throttle: Some(0.0),
            brake: Some(0.8),
            clutch: Some(0.5),
            handbrake: None,
            buttons: 1 << (ButtonRole::ShiftUp as u32),
        };
        // Stopped (0.1 m/s) with brake_to_reverse = false, legacy fallback (direct bridge off)
        // -> brake=0, handbrake=0.8; ShiftUp & Clutch emit ONLY INPUT_FRONTEND_* slots.
        let plan = compute_injection_plan(&out, false, 0.1, ShiftPreset::LbRb, false, false);
        assert_eq!(plan.slots[4], Some(0.0));
        assert_eq!(plan.slots[5], Some(0.8));
        assert_eq!(plan.slots[14], Some(1.0)); // INPUT_FRONTEND_RB Shift Up
        assert_eq!(plan.slots[19], Some(1.0)); // INPUT_FRONTEND_LS Clutch
        assert_eq!(plan.slots[21], Some(0.0)); // INPUT_FRONTEND_RT
        assert_eq!(plan.pad_lt, Some(0.0));
        assert_eq!(plan.pad_rt, Some(0.0));
        assert_eq!(plan.pad_steer, Some(0.25));
        assert_eq!(plan.pad_mask, 0, "ShiftUp/Clutch/Handbrake must never set conflicting CPadDevice bits");

        // Direct MT Bridge active -> suppresses ALL legacy INPUT_FRONTEND_* shift & clutch slots
        // (zero double-shifting!) AND preserves real brake pedal at standstill for MT!
        let plan_direct = compute_injection_plan(&out, false, 0.1, ShiftPreset::LbRb, true, true);
        assert_eq!(plan_direct.slots[4], Some(0.8));
        assert_eq!(plan_direct.slots[20], Some(0.8));
        assert_eq!(plan_direct.pad_lt, Some(0.8));
        assert_eq!(plan_direct.slots[13], None);
        assert_eq!(plan_direct.slots[14], None);
        assert_eq!(plan_direct.slots[15], None);
        assert_eq!(plan_direct.slots[16], None);
        assert_eq!(plan_direct.slots[17], None);
        assert_eq!(plan_direct.slots[18], None);
        assert_eq!(plan_direct.slots[19], None);

        // Rolling (12.0 m/s) with brake_to_reverse = false -> normal brake=0.8 on both ActionState and CPadDevice LT
        let plan_fast = compute_injection_plan(&out, false, 12.0, ShiftPreset::CircleSquare, false, false);
        assert_eq!(plan_fast.slots[4], Some(0.8));
        assert_eq!(plan_fast.slots[20], Some(0.8));
        assert_eq!(plan_fast.pad_lt, Some(0.8));
        assert_eq!(plan_fast.slots[15], Some(1.0)); // B/Circle Shift Up
        assert_eq!(plan_fast.pad_mask, 0);

        // ShiftPreset::Off suppresses MT shift & clutch slots cleanly
        let plan_off = compute_injection_plan(&out, true, 0.0, ShiftPreset::Off, false, false);
        assert_eq!(plan_off.slots[13], None);
        assert_eq!(plan_off.slots[14], None);
        assert_eq!(plan_off.slots[19], None);
    }

    #[test]
    fn on_foot_or_disabled_clears_injection_state() {
        set_active(false, false);
        assert_eq!(mix(0.4, None), (0.4, false));
        assert_eq!(mix(0.4, Some(0.8)), (0.8, true));
        assert_eq!(mix(0.9, Some(0.3)), (0.9, false));
    }

    #[test]
    fn headlights_signals_camera_and_radio_have_zero_pad_conflicts() {
        // Headlights, Left/Right Turn Signals, and Nitro use direct GTA VI vehicle natives
        // and MUST NOT emit any CPadDevice bits (never triggers D-Pad/turn-signal collisions!).
        for role in [
            ButtonRole::Headlights,
            ButtonRole::SignalLeft,
            ButtonRole::SignalRight,
            ButtonRole::Nitro,
        ] {
            let out = DrivingOutputs {
                buttons: 1 << (role as u32),
                ..DrivingOutputs::default()
            };
            let plan = compute_injection_plan(&out, true, 15.0, ShiftPreset::Off, true, true);
            assert_eq!(plan.pad_mask, 0, "{role:?} must not set CPadDevice bits");
            assert!(plan.slots.iter().all(|s| s.is_none()), "{role:?} must not set conflicting action slots");
        }

        let out_cam = DrivingOutputs {
            buttons: 1 << (ButtonRole::Camera as u32),
            ..DrivingOutputs::default()
        };
        let plan_cam = compute_injection_plan(&out_cam, true, 10.0, ShiftPreset::Off, true, true);
        assert_eq!(plan_cam.slots[9], Some(1.0));
        assert_eq!(plan_cam.pad_mask, PAD_BIT_VIEW);
        assert_eq!(PAD_BIT_VIEW, 1 << 8);

        // Radio emits ONLY the dedicated `INPUT_VEH_RADIO_WHEEL` action slot (zero CPadDevice conflicts).
        let out_rad = DrivingOutputs {
            buttons: 1 << (ButtonRole::Radio as u32),
            ..DrivingOutputs::default()
        };
        let plan_rad = compute_injection_plan(&out_rad, true, 20.0, ShiftPreset::Off, true, true);
        assert_eq!(plan_rad.slots[SLOT_RADIO_WHEEL], Some(1.0));
        assert_eq!(plan_rad.pad_mask, 0);
    }
}
