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
// Manual Transmission controller shift & clutch actions (`INPUT_FRONTEND_*`).
pub const ID_FRONTEND_DOWN: u16 = 380;
pub const ID_FRONTEND_UP: u16 = 381;
pub const ID_FRONTEND_CANCEL: u16 = 397; // B / Circle
pub const ID_FRONTEND_X: u16 = 398;      // X / Square
pub const ID_FRONTEND_LB: u16 = 400;     // LB / L1
pub const ID_FRONTEND_RB: u16 = 401;     // RB / R1
pub const ID_FRONTEND_LS: u16 = 404;     // L3 (MT clutch preset)

pub const SLOT_IDS: [u16; 20] = [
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
];

const SLOTS: usize = SLOT_IDS.len();
const NONE: u32 = u32::MAX;

static ACTIVE: AtomicBool = AtomicBool::new(false);
static PAD_ACTIVE: AtomicBool = AtomicBool::new(false);
static STATES: [AtomicUsize; SLOTS] = [const { AtomicUsize::new(0) }; SLOTS];
static VALUES: [AtomicU32; SLOTS] = [const { AtomicU32::new(NONE) }; SLOTS];
static PAD_MASK: AtomicU32 = AtomicU32::new(0);
static HITS_STEER: AtomicU32 = AtomicU32::new(0);
static HITS_PEDAL: AtomicU32 = AtomicU32::new(0);

// CPadDevice bit indices (verified in GTA VI 1.0.2.1 `CPadDevice::Update` `0x007A_4150`).
const PAD_BIT_DPAD_UP: u32 = 1 << 6;
const PAD_BIT_DPAD_DOWN: u32 = 1 << 7;
const PAD_BIT_DPAD_RIGHT: u32 = 1 << 9;
const PAD_BIT_VIEW: u32 = 1 << 5;
const PAD_BIT_LB: u32 = 1 << 10;
const PAD_BIT_RB: u32 = 1 << 11;
const PAD_BIT_B: u32 = 1 << 13;
const PAD_BIT_X: u32 = 1 << 14;
const PAD_BIT_L3: u32 = 1 << 2;
const PAD_BIT_R3: u32 = 1 << 3;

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
    }
}

fn set_slot(slot: usize, v: Option<f32>) {
    if slot < SLOTS {
        VALUES[slot].store(v.filter(|x| x.is_finite()).map(f32::to_bits).unwrap_or(NONE), Relaxed);
    }
}

pub fn set_state(slot: usize, state: usize) {
    if slot < SLOTS {
        STATES[slot].store(state, Relaxed);
    }
}

#[cfg(feature = "test-hook")]
pub fn take_hit_counts() -> (u32, u32) {
    (HITS_STEER.swap(0, Relaxed), HITS_PEDAL.swap(0, Relaxed))
}

/// Pure function mapping computed wheel/pedal outputs into action slot values and digital pad bits.
pub fn compute_injection_plan(
    out: &DrivingOutputs,
    brake_to_reverse: bool,
    fwd_speed_ms: f32,
    mt_preset: ShiftPreset,
) -> ([Option<f32>; SLOTS], u32) {
    let mut vals = [None; SLOTS];
    let mut pad = 0u32;

    if let Some(s) = out.steer {
        let s = s.clamp(-1.0, 1.0);
        vals[0] = Some(s);
        vals[1] = Some((-s).max(0.0));
        vals[2] = Some(s.max(0.0));
        vals[10] = Some(s);
    }

    if let Some(t) = out.throttle {
        let t = t.clamp(0.0, 1.0);
        vals[3] = Some(t);
        vals[11] = Some(t);
    }

    let mut extra_hb: f32 = 0.0;
    if let Some(b) = out.brake {
        let b = b.clamp(0.0, 1.0);
        if !brake_to_reverse && fwd_speed_ms <= 0.45 && b > 0.05 {
            // Hold vehicle stopped via handbrake instead of shifting into GTA auto-reverse.
            vals[4] = Some(0.0);
            vals[12] = Some(0.0);
            extra_hb = b;
        } else {
            vals[4] = Some(b);
            vals[12] = Some(b);
        }
    }

    let hb = out.handbrake.map(|v| v.clamp(0.0, 1.0)).unwrap_or(0.0).max(extra_hb);
    if out.handbrake.is_some() || extra_hb > 0.0 {
        vals[5] = Some(hb);
        if hb > 0.5 {
            pad |= PAD_BIT_RB;
        }
    }

    if out.btn(ButtonRole::Horn) {
        vals[6] = Some(1.0);
        pad |= PAD_BIT_L3;
    }
    if out.btn(ButtonRole::Headlights) {
        vals[7] = Some(1.0);
        pad |= PAD_BIT_DPAD_RIGHT;
    }
    if out.btn(ButtonRole::LookBehind) {
        vals[8] = Some(1.0);
        pad |= PAD_BIT_R3;
    }
    if out.btn(ButtonRole::Camera) {
        vals[9] = Some(1.0);
        pad |= PAD_BIT_VIEW;
    }

    // Manual Transmission paddle shift mapping (follows MT's exact controller preset).
    let up = out.btn(ButtonRole::ShiftUp);
    let dn = out.btn(ButtonRole::ShiftDown);
    match mt_preset {
        ShiftPreset::LbRb => {
            if up {
                vals[14] = Some(1.0);
                pad |= PAD_BIT_RB;
            }
            if dn {
                vals[13] = Some(1.0);
                pad |= PAD_BIT_LB;
            }
        }
        ShiftPreset::CircleSquare => {
            if up {
                vals[15] = Some(1.0);
                pad |= PAD_BIT_B;
            }
            if dn {
                vals[16] = Some(1.0);
                pad |= PAD_BIT_X;
            }
        }
        ShiftPreset::DpadUpDown => {
            if up {
                vals[17] = Some(1.0);
                pad |= PAD_BIT_DPAD_UP;
            }
            if dn {
                vals[18] = Some(1.0);
                pad |= PAD_BIT_DPAD_DOWN;
            }
        }
    }

    // Clutch pedal (>35% depressed) drives `INPUT_FRONTEND_LS` + `L3` (Manual Transmission L3 Clutch preset).
    if out.clutch.unwrap_or(0.0) > 0.35 {
        vals[19] = Some(1.0);
        pad |= PAD_BIT_L3;
    }

    (vals, pad)
}

/// Publishes live driving outputs to the hook atomics.
pub fn publish(out: &DrivingOutputs, brake_to_reverse: bool, fwd_speed_ms: f32, mt_preset: ShiftPreset) {
    let (vals, pad) = compute_injection_plan(out, brake_to_reverse, fwd_speed_ms, mt_preset);
    for (i, v) in vals.iter().enumerate() {
        set_slot(i, *v);
    }
    PAD_MASK.store(pad, Relaxed);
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

    const PAD_USER: usize = 0x2C;
    const PAD_BUTTONS: usize = 0x30;
    const PAD_PREV_BUTTONS: usize = 0x34;
    const PAD_ANALOG: usize = 0x48;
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
                        } else if i == 3 || i == 4 || i == 11 || i == 12 {
                            HITS_PEDAL.fetch_add(1, Relaxed);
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
        let mask = if PAD_ACTIVE.load(Relaxed) { PAD_MASK.load(Relaxed) & 0xFFFF } else { 0 };
        let last = LAST_PAD.swap(mask, Relaxed);
        if mask == 0 && last == 0 {
            return;
        }
        let b = pad.add(PAD_BUTTONS).cast::<u32>();
        let prev = pad.add(PAD_PREV_BUTTONS).cast::<u32>();
        let analog = pad.add(PAD_ANALOG).cast::<f32>();
        if (last & !3) != 0 {
            prev.write(prev.read() | (last & !3));
        }
        let mut gone = last & !mask;
        if gone != 0 {
            let real_pad = if pad.add(PAD_CONNECTED).read() == 1 {
                pad.add(PAD_RAW_BUTTONS).cast::<u32>().read_unaligned()
            } else {
                0
            };
            b.write(b.read() & !((gone & !real_pad) & !3));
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

    pub fn resolve_all_states() {
        for (i, &id) in SLOT_IDS.iter().enumerate() {
            set_state(i, state_of(id));
        }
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
            throttle: Some(0.0),
            brake: Some(0.8),
            clutch: Some(0.5),
            handbrake: None,
            buttons: 1 << (ButtonRole::ShiftUp as u32),
        };
        // Stopped (0.1 m/s) with brake_to_reverse = false -> brake=0, handbrake=0.8
        let (vals, pad) = compute_injection_plan(&out, false, 0.1, ShiftPreset::LbRb);
        assert_eq!(vals[4], Some(0.0));
        assert_eq!(vals[5], Some(0.8));
        assert_eq!(vals[14], Some(1.0)); // RB Shift Up
        assert_eq!(vals[19], Some(1.0)); // L3 Clutch
        assert!(pad & PAD_BIT_RB != 0);
        assert!(pad & PAD_BIT_L3 != 0);

        // Rolling (12.0 m/s) with brake_to_reverse = false -> normal brake=0.8
        let (vals_fast, _) = compute_injection_plan(&out, false, 12.0, ShiftPreset::CircleSquare);
        assert_eq!(vals_fast[4], Some(0.8));
        assert_eq!(vals_fast[15], Some(1.0)); // B/Circle Shift Up
    }

    #[test]
    fn on_foot_or_disabled_clears_injection_state() {
        set_active(false, false);
        assert_eq!(mix(0.4, None), (0.4, false));
        assert_eq!(mix(0.4, Some(0.8)), (0.8, true));
        assert_eq!(mix(0.9, Some(0.3)), (0.9, false));
    }
}
