//! Universal Wheel & Pedals (`viper_universal_wheel`) — multi-device USB steering wheel,
//! mixed-brand pedal, shifter, and handbrake support for GTA VI (VIper).

#![no_std]
extern crate alloc;

mod devices;
mod ffb;
mod hid;
mod inject;
mod mapping;
mod menu;
mod mt_bridge;
mod udp_telemetry;
mod winmm;
mod worker;

use alloc::rc::Rc;
use alloc::string::String;
use alloc::vec::Vec;
use core::cell::RefCell;

use viper::{Flow, Game, Mod, Result};

use crate::mapping::Config;
use crate::menu::{WheelMenu, WheelState};

viper::register!(register);

const MOD_VERSION: &str = "0.1.12-beta.1";
const TICK_MS: u64 = 80;
const MT_TICK_MS: u64 = 16;

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
static WAS_DRIVING: AtomicBool = AtomicBool::new(false);
static DRIVE_LOG_COUNT: AtomicU32 = AtomicU32::new(0);
static LAST_DRIVE_LOG_MS: AtomicU64 = AtomicU64::new(0);

/// Pure per-vehicle gear transition detector for Gear Shift FFB.
///
/// Tracks actual engaged vehicle gears (`1..=8`) from either the Direct Manual Transmission Bridge
/// (confirmed `ok=true` shifts) or GTA VI's live `CTransmission::current_gear`, firing a crisp
/// `SHIFT_UP` / `SHIFT_DOWN` event only when a genuine forward gear engages — ignoring initial
/// vehicle entry, Neutral/Reverse spam, failed/ground shifts, and rapid gear-hunting chatter.
#[derive(Clone, Copy, Debug)]
pub struct GearShiftTracker {
    pub veh_addr: usize,
    pub prev_gear: Option<i8>,
    pub last_fwd_gear: Option<i8>,
    pub last_shift_ms: u64,
    pub shift_seq: u32,
    pub shift_kind: u8,
}

impl GearShiftTracker {
    pub const COOLDOWN_MS: u64 = 120;

    pub const fn new() -> Self {
        Self {
            veh_addr: 0,
            prev_gear: None,
            last_fwd_gear: None,
            last_shift_ms: 0,
            shift_seq: 0,
            shift_kind: ffb::SHIFT_NONE,
        }
    }

    pub fn reset(&mut self) {
        self.veh_addr = 0;
        self.prev_gear = None;
        self.last_fwd_gear = None;
        self.last_shift_ms = 0;
        self.shift_kind = ffb::SHIFT_NONE;
    }

    /// Updates gear state for `veh_addr` at `now_ms`. Returns `(shift_seq, shift_kind)`.
    pub fn update(&mut self, veh_addr: usize, now_ms: u64, actual_gear: Option<i8>) -> (u32, u8) {
        if veh_addr == 0 {
            self.reset();
            return (self.shift_seq, ffb::SHIFT_NONE);
        }
        if self.veh_addr != veh_addr {
            self.veh_addr = veh_addr;
            self.prev_gear = actual_gear;
            self.last_fwd_gear = actual_gear.filter(|&g| g >= 1);
            self.last_shift_ms = now_ms;
            self.shift_kind = ffb::SHIFT_NONE;
            return (self.shift_seq, ffb::SHIFT_NONE);
        }
        let Some(g) = actual_gear else {
            return (self.shift_seq, self.shift_kind);
        };
        if self.prev_gear == Some(g) {
            return (self.shift_seq, self.shift_kind);
        }
        if g <= 0 {
            // Neutral (0) or Reverse (-1): remember last forward gear across Neutral (`1 -> N -> 2`)
            // and never spam kicks on neutral/reverse transitions.
            self.prev_gear = Some(g);
            return (self.shift_seq, self.shift_kind);
        }
        // Forward gear `1..=8` engaged!
        let prev = self.prev_gear;
        self.prev_gear = Some(g);
        let prev_fwd = self.last_fwd_gear;
        self.last_fwd_gear = Some(g);

        if prev.is_none() {
            // First gear observation after vehicle entry — seed quietly without kicking.
            return (self.shift_seq, self.shift_kind);
        }
        if now_ms.saturating_sub(self.last_shift_ms) < Self::COOLDOWN_MS {
            return (self.shift_seq, self.shift_kind);
        }
        let kind = match prev_fwd {
            Some(pf) if g > pf => ffb::SHIFT_UP,
            Some(pf) if g < pf => ffb::SHIFT_DOWN,
            Some(_) => ffb::SHIFT_NONE, // Same gear re-engaged after brief Neutral (`2 -> N -> 2`)
            None => ffb::SHIFT_UP,      // First forward gear engaged from Neutral (`N -> 1`)
        };
        if kind != ffb::SHIFT_NONE {
            self.shift_seq = self.shift_seq.wrapping_add(1);
            self.shift_kind = kind;
            self.last_shift_ms = now_ms;
        }
        (self.shift_seq, self.shift_kind)
    }
}

/// Pure per-vehicle headlight & turn-signal stalk state machine driven by rising wheel button edges.
///
/// Uses GTA VI 1.0.2.1's native vehicle light commands directly (`VEHICLE::SET_VEHICLE_LIGHTS`,
/// `VEHICLE::SET_VEHICLE_FULLBEAM`, `VEHICLE::SET_VEHICLE_INDICATOR_LIGHTS`) — zero D-Pad or
/// `CPadDevice` button bits, so headlights NEVER accidentally trigger turn signals or collide with
/// any other mod!
#[derive(Clone, Copy, Debug)]
pub struct VehicleLightsState {
    pub veh_addr: usize,
    /// `0` = Off, `1` = Low Beams, `2` = High Beams.
    pub headlight_stage: u8,
    pub signal_left: bool,
    pub signal_right: bool,
    pub log_count: u8,
}

impl VehicleLightsState {
    pub const fn new() -> Self {
        Self {
            veh_addr: 0,
            headlight_stage: 0,
            signal_left: false,
            signal_right: false,
            log_count: 0,
        }
    }

    pub fn sync_vehicle(&mut self, addr: usize) {
        if self.veh_addr != addr {
            self.veh_addr = addr;
            self.headlight_stage = 0;
            self.signal_left = false;
            self.signal_right = false;
        }
    }

    pub fn reset_driving(&mut self) {
        self.veh_addr = 0;
        self.headlight_stage = 0;
        self.signal_left = false;
        self.signal_right = false;
    }

    /// Cycles `Off (0) -> Low Beams (1) -> High Beams (2) -> Off (0)`.
    /// Returns `(lights_mode, fullbeam)` where `lights_mode` is `1` (OFF) or `2` (ON) for 1.0.2.1.
    pub fn on_headlight_press(&mut self) -> (i32, bool) {
        self.headlight_stage = (self.headlight_stage + 1) % 3;
        match self.headlight_stage {
            1 => (2, false),
            2 => (2, true),
            _ => (1, false),
        }
    }

    /// Toggles Left Turn Signal (turning Left ON automatically cancels Right).
    /// Returns `(left_on, right_on)`.
    pub fn on_signal_left_press(&mut self) -> (bool, bool) {
        self.signal_left = !self.signal_left;
        if self.signal_left {
            self.signal_right = false;
        }
        (self.signal_left, self.signal_right)
    }

    /// Toggles Right Turn Signal (turning Right ON automatically cancels Left).
    /// Returns `(left_on, right_on)`.
    pub fn on_signal_right_press(&mut self) -> (bool, bool) {
        self.signal_right = !self.signal_right;
        if self.signal_right {
            self.signal_left = false;
        }
        (self.signal_left, self.signal_right)
    }
}

#[cfg(all(target_os = "windows", target_arch = "x86_64"))]
mod veh_lights_native {
    use core::sync::atomic::{AtomicU8, Ordering};
    use viper_rt::command::{self, Args, Handle};
    use viper_rt::layout::game as g_layout;
    use viper_rt::sys;

    // Binary-verified GTA VI 1.0.2.1 RVAs (`profiles/natives.1.0.2.1.json`).
    const RVA_SET_VEHICLE_LIGHTS: usize = 0x04A9_3C10;           // (handle, i32 mode: 1=OFF, 2=ON)
    const RVA_SET_VEHICLE_FULLBEAM: usize = 0x04A9_3480;         // (handle, bool on)
    const RVA_SET_VEHICLE_INDICATOR_LIGHTS: usize = 0x04A9_38A0; // (handle, i32 side: 1=Left, 0=Right, bool on)
    const RVA_HAS_ENTITY_COLLIDED_WITH_ANYTHING: usize = 0x03C0_D360; // (handle) -> bool
    const RVA_GET_IS_VEHICLE_ENGINE_RUNNING: usize = 0x04A8_39C0;     // (handle) -> bool

    // VehicleTransmissionComponent (ECS comp 16): embeds `CTransmission` at `+0x10`.
    const GET_TRANS_COMP_RVA: usize = 0x0505_6860;
    const GET_TRANS_COMP_SIG: &[u8] = &[
        0x89, 0xC8, 0x25, 0x00, 0x00, 0x3E, 0x00, 0x3D,
        0x00, 0x00, 0x04, 0x00, 0x75, 0x3A, 0x81, 0xE1,
    ];
    const TRANS_EMBED_OFF: usize = 0x10;
    const TRANS_CURRENT_GEAR_OFF: usize = 0xC4;
    const TRANS_NUM_GEARS_OFF: usize = 0xD4;
    const TRANS_REV_GEAR_IDX_OFF: usize = 0xE4;
    const TRANS_FIRST_FWD_IDX_OFF: usize = 0xE8;
    const TRANS_IS_CVT_OFF: usize = 0xF5;

    fn plausible(p: usize) -> bool {
        p >= 0x1_0000 && p < 0x0000_8000_0000_0000 && (p & 7) == 0
    }

    fn readable(addr: usize, len: usize) -> bool {
        if addr < 0x1_0000 || len == 0 {
            return false;
        }
        let Some(end) = addr.checked_add(len) else {
            return false;
        };
        let Some(r) = sys::query(addr) else {
            return false;
        };
        r.readable() && end <= r.base.saturating_add(r.size)
    }

    fn trans_comp_verified() -> bool {
        static STATE: AtomicU8 = AtomicU8::new(0);
        match STATE.load(Ordering::Relaxed) {
            1 => return true,
            2 => return false,
            _ => {}
        }
        let base = viper::hooks::game_base();
        let addr = base.wrapping_add(GET_TRANS_COMP_RVA);
        let ok = base != 0
            && readable(addr, GET_TRANS_COMP_SIG.len())
            && unsafe { core::slice::from_raw_parts(addr as *const u8, GET_TRANS_COMP_SIG.len()) == GET_TRANS_COMP_SIG };
        STATE.store(if ok { 1 } else { 2 }, Ordering::Relaxed);
        ok
    }

    /// Reads the player's actual engaged vehicle gear (`-1` = R, `0` = N, `1..=8` = forward)
    /// directly from GTA VI's `CTransmission`, returning `None` for CVT/electric or unavailable.
    pub fn read_vehicle_gear(veh_ptr: usize) -> Option<i8> {
        if !trans_comp_verified() || !plausible(veh_ptr) || !readable(veh_ptr + g_layout::entity::ID, 4) {
            return None;
        }
        let base = viper::hooks::game_base();
        unsafe {
            let ecs_id = ((veh_ptr + g_layout::entity::ID) as *const u32).read();
            let get_trans: extern "C" fn(u32) -> usize =
                core::mem::transmute(base + GET_TRANS_COMP_RVA);
            let comp = get_trans(ecs_id);
            if !plausible(comp) {
                return None;
            }
            let trans = comp + TRANS_EMBED_OFF;
            if !readable(trans, 0x100) {
                return None;
            }
            let is_cvt = ((trans + TRANS_IS_CVT_OFF) as *const u8).read() != 0;
            if is_cvt {
                return None;
            }
            let num_gears = ((trans + TRANS_NUM_GEARS_OFF) as *const i32).read();
            if !(2..=16).contains(&num_gears) {
                return None;
            }
            let rev_raw = ((trans + TRANS_REV_GEAR_IDX_OFF) as *const i32).read();
            let first_raw = ((trans + TRANS_FIRST_FWD_IDX_OFF) as *const i32).read();
            let cur = ((trans + TRANS_CURRENT_GEAR_OFF) as *const i32).read();
            let rev_idx = if rev_raw >= 0 && rev_raw < num_gears { rev_raw } else { 0 };
            let first_fwd = if first_raw >= 1 && first_raw < num_gears { first_raw } else { 1 };
            let top = (num_gears - first_fwd).clamp(1, 8);
            if cur >= first_fwd {
                Some(((cur - first_fwd + 1).clamp(1, top)) as i8)
            } else if cur == rev_idx {
                Some(-1)
            } else {
                Some(0)
            }
        }
    }

    pub fn has_collided(h: Handle) -> bool {
        let base = viper::hooks::game_base();
        if base == 0 || h.is_none() {
            return false;
        }
        let mut a = Args::new();
        a.handle(h);
        unsafe { command::invoke(base + RVA_HAS_ENTITY_COLLIDED_WITH_ANYTHING, &a, 1) }.bool()
    }

    pub fn is_engine_running(h: Handle) -> bool {
        let base = viper::hooks::game_base();
        if base == 0 || h.is_none() {
            return false;
        }
        let mut a = Args::new();
        a.handle(h);
        unsafe { command::invoke(base + RVA_GET_IS_VEHICLE_ENGINE_RUNNING, &a, 1) }.bool()
    }

    pub fn apply_headlights(h: Handle, lights_mode: i32, fullbeam: bool) {
        let base = viper::hooks::game_base();
        if base == 0 || h.is_none() {
            return;
        }
        let mut a1 = Args::new();
        a1.handle(h).i32(lights_mode);
        let mut a2 = Args::new();
        a2.handle(h).bool(fullbeam);
        unsafe {
            let _ = command::invoke(base + RVA_SET_VEHICLE_LIGHTS, &a1, 0);
            let _ = command::invoke(base + RVA_SET_VEHICLE_FULLBEAM, &a2, 0);
        }
    }

    pub fn apply_indicators(h: Handle, left_on: bool, right_on: bool) {
        let base = viper::hooks::game_base();
        if base == 0 || h.is_none() {
            return;
        }
        // GTA V / RAGE convention: 1 = Left turn signal, 0 = Right turn signal.
        let mut a_left = Args::new();
        a_left.handle(h).i32(1).bool(left_on);
        let mut a_right = Args::new();
        a_right.handle(h).i32(0).bool(right_on);
        unsafe {
            let _ = command::invoke(base + RVA_SET_VEHICLE_INDICATOR_LIGHTS, &a_left, 0);
            let _ = command::invoke(base + RVA_SET_VEHICLE_INDICATOR_LIGHTS, &a_right, 0);
        }
    }
}

#[cfg(not(all(target_os = "windows", target_arch = "x86_64")))]
mod veh_lights_native {
    use viper_rt::command::Handle;
    pub fn apply_headlights(_h: Handle, _lights_mode: i32, _fullbeam: bool) {}
    pub fn apply_indicators(_h: Handle, _left_on: bool, _right_on: bool) {}
    pub fn has_collided(_h: Handle) -> bool {
        false
    }
    pub fn is_engine_running(_h: Handle) -> bool {
        true
    }
    pub fn read_vehicle_gear(_veh_ptr: usize) -> Option<i8> {
        None
    }
}

/// Race-safe 60 Hz progressive Nitro / Boost tank & acceleration state machine.
///
/// Instead of an abrupt single-frame speed teleport, holding the bound Nitro wheel button
/// integrates smooth forward delta-V (~1.4G at 100% strength) along the vehicle's forward vector
/// with a progressive top-speed taper (`62 -> 82 m/s`, ~295 km/h cap), preserving lateral grip
/// through corners and suppressing upward launch on hills.
#[derive(Clone, Copy, Debug)]
pub struct NitroState {
    /// Tank charge in `0.0..=1.0` (1.0 = full 3.5 s continuous boost).
    pub charge: f32,
    /// When depleted to `0.0`, waits until `charge >= 0.15` before re-engaging.
    pub locked_out: bool,
    /// Brief delay (seconds) after releasing Nitro before auto-recharge begins.
    pub cooldown_s: f32,
    /// True while actively injecting forward boost this tick.
    pub active: bool,
    /// Timestamp of previous 60 Hz step (ms) for accurate `dt`.
    pub last_ms: u64,
    /// Diagnostic log cap per session.
    pub log_count: u32,
}

impl NitroState {
    pub const fn new() -> Self {
        Self {
            charge: 1.0,
            locked_out: false,
            cooldown_s: 0.0,
            active: false,
            last_ms: 0,
            log_count: 0,
        }
    }

    pub fn reset_driving(&mut self) {
        self.active = false;
        self.last_ms = 0;
        self.cooldown_s = 0.0;
    }

    /// Advances the Nitro tank by `dt_s` and returns the forward delta-V (`m/s`) to add this tick.
    pub fn step(
        &mut self,
        pressed: bool,
        driving_grounded: bool,
        fwd_speed_ms: f32,
        strength_pct: u8,
        dt_s: f32,
    ) -> f32 {
        const DRAIN_PER_SEC: f32 = 1.0 / 3.5;    // 3.5 s full burn
        const RECHARGE_PER_SEC: f32 = 1.0 / 6.0; // 6.0 s full recharge
        const RECHARGE_DELAY_S: f32 = 0.65;
        const REARM_CHARGE: f32 = 0.15;
        const BASE_ACCEL_MPS2: f32 = 14.0;       // ~1.4G smooth race surge at 100%
        const SOFT_CAP_MPS: f32 = 62.0;          // ~223 km/h taper start
        const MAX_SPEED_MPS: f32 = 82.0;         // ~295 km/h safe ceiling

        let dt = if dt_s.is_finite() { dt_s.clamp(0.004, 0.1) } else { 0.016 };
        let fwd = if fwd_speed_ms.is_finite() { fwd_speed_ms } else { 0.0 };

        let can_fire = pressed
            && driving_grounded
            && fwd >= -0.5
            && !self.locked_out
            && self.charge > 0.001;

        if can_fire {
            self.charge = (self.charge - DRAIN_PER_SEC * dt).max(0.0);
            if self.charge <= 0.001 {
                self.charge = 0.0;
                self.locked_out = true;
            }
            self.cooldown_s = RECHARGE_DELAY_S;
            self.active = true;

            let taper = if fwd <= SOFT_CAP_MPS {
                1.0
            } else if fwd >= MAX_SPEED_MPS {
                0.0
            } else {
                (MAX_SPEED_MPS - fwd) / (MAX_SPEED_MPS - SOFT_CAP_MPS)
            };
            let gain = (strength_pct as f32 / 100.0).clamp(0.25, 2.0);
            BASE_ACCEL_MPS2 * gain * taper * dt
        } else {
            self.active = false;
            if pressed {
                // Don't recharge while the player is still holding the Nitro button down.
                self.cooldown_s = RECHARGE_DELAY_S;
            } else if self.cooldown_s > 0.0 {
                self.cooldown_s = (self.cooldown_s - dt).max(0.0);
            } else if self.charge < 1.0 {
                self.charge = (self.charge + RECHARGE_PER_SEC * dt).min(1.0);
                if self.locked_out && self.charge >= REARM_CHARGE {
                    self.locked_out = false;
                }
            }
            0.0
        }
    }
}

fn encode_backup_kv(pairs: &[(String, String)]) -> String {
    let mut out = String::from("# Universal Wheel backup store 1\n");
    for (k, v) in pairs {
        if k.contains('\t') || k.contains('\n') || v.contains('\n') {
            continue;
        }
        out.push_str(k);
        out.push('\t');
        out.push_str(v);
        out.push('\n');
    }
    out
}

fn parse_backup_kv(text: &str) -> Vec<(String, String)> {
    let mut out = Vec::new();
    for line in text.lines() {
        let trimmed = line.trim_end_matches('\r');
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        if let Some((k, v)) = trimmed.split_once('\t') {
            if !k.is_empty() {
                out.push((String::from(k), String::from(v)));
            }
        }
    }
    out
}

#[cfg(all(target_os = "windows", target_arch = "x86_64"))]
mod persist_win {
    use super::*;
    use viper::host::resolve_proc;
    use viper_rt::sys::{self, WidePath};

    type GetEnvVarW = unsafe extern "system" fn(*const u16, *mut u16, u32) -> u32;

    /// Ensures `<exe_dir>\mods` exists before `g.store().save()` tries to create
    /// `<exe_dir>\mods\viper-universal-wheel` (prevents `CreateDirectoryW` failure on fresh
    /// Vodka Launcher / `.viper-rt-*` runtime directories).
    pub fn ensure_mods_dir() {
        let dir = sys::exe_dir();
        if !dir.is_empty() {
            let _ = sys::create_dir(&WidePath::join(&[&dir], "mods"));
        }
    }

    fn local_appdata_units() -> Option<Vec<u16>> {
        let proc: GetEnvVarW = unsafe {
            let p = resolve_proc("kernelbase.dll", "GetEnvironmentVariableW")
                .or_else(|| resolve_proc("kernel32.dll", "GetEnvironmentVariableW"))?;
            core::mem::transmute(p)
        };
        let mut name: Vec<u16> = "LOCALAPPDATA".encode_utf16().collect();
        name.push(0);
        let mut buf = [0u16; 520];
        let n = unsafe { proc(name.as_ptr(), buf.as_mut_ptr(), buf.len() as u32) } as usize;
        if n == 0 || n >= buf.len() {
            return None;
        }
        Some(buf[..n].to_vec())
    }

    fn backup_file_path() -> Option<(WidePath, WidePath, WidePath)> {
        let base = local_appdata_units()?;
        let dir1 = WidePath::join(&[&base], "\\VIper");
        let dir2 = WidePath::join(&[&base], "\\VIper\\universal-wheel");
        let file = WidePath::join(&[&base], "\\VIper\\universal-wheel\\store.txt");
        Some((dir1, dir2, file))
    }

    pub fn load_backup() -> Vec<(String, String)> {
        let Some((_, _, file)) = backup_file_path() else {
            return Vec::new();
        };
        let Some(bytes) = sys::read_file(&file, 256 * 1024) else {
            return Vec::new();
        };
        let text = String::from_utf8_lossy(&bytes);
        parse_backup_kv(&text)
    }

    pub fn save_backup(pairs: &[(String, String)]) -> bool {
        let Some((dir1, dir2, file)) = backup_file_path() else {
            return false;
        };
        if !sys::create_dir(&dir1) || !sys::create_dir(&dir2) {
            return false;
        }
        let text = encode_backup_kv(pairs);
        sys::write_file_atomic(&file, text.as_bytes())
    }
}

#[cfg(not(all(target_os = "windows", target_arch = "x86_64")))]
mod persist_win {
    use super::*;
    pub fn ensure_mods_dir() {}
    pub fn load_backup() -> Vec<(String, String)> {
        Vec::new()
    }
    pub fn save_backup(_pairs: &[(String, String)]) -> bool {
        false
    }
}

fn load_config(g: &Game<'_>, m_settings: &[(String, String)]) -> Config {
    let store = g.store();
    // NOTE: `viper::Store::with_prefix("wheel.")` STRIPS the `"wheel."` prefix from every key!
    // Re-attach `"wheel."` so all key lookups and snapshot comparisons match `Config::to_kv()`.
    let mut pairs: Vec<(String, String)> = store
        .with_prefix("wheel.")
        .into_iter()
        .map(|(k, v)| (alloc::format!("wheel.{k}"), v))
        .collect();

    let has_primary_store = pairs
        .iter()
        .any(|(k, _)| k.starts_with("wheel.") && !k.starts_with("wheel.toml."));

    let mut restored_from_backup = false;
    if !has_primary_store {
        let backup = persist_win::load_backup();
        if backup
            .iter()
            .any(|(k, _)| k.starts_with("wheel.") && !k.starts_with("wheel.toml."))
        {
            pairs = backup;
            restored_from_backup = true;
            viper::log!(
                "universal-wheel: restored {} keys from %LOCALAPPDATA%\\VIper\\universal-wheel\\store.txt backup",
                pairs.len()
            );
        }
    }

    let (cfg, snaps) = Config::load_merged(&pairs, m_settings);

    // Persist restored backup or updated Launcher TOML snapshot baseline back to `store.txt`
    // so future launches only apply keys the player actually edits in the Launcher UI.
    let mut dirty = false;
    if restored_from_backup {
        for (k, v) in cfg.to_kv() {
            let _ = store.set(&k, &v);
            dirty = true;
        }
    }
    for (k, v) in &snaps {
        if pairs.iter().find(|(pk, _)| pk == k).map(|(_, pv)| pv.as_str()) != Some(v.as_str()) {
            let _ = store.set(k, v);
            dirty = true;
        }
    }
    if dirty {
        persist_win::ensure_mods_dir();
        if let Err(e) = store.save() {
            viper::log!("universal-wheel: failed to save config snapshot: {e}");
        }
    }
    if has_primary_store && cfg.has_any_binding() {
        let mut mirror = cfg.to_kv();
        mirror.extend(snaps);
        let _ = persist_win::save_backup(&mirror);
    }
    cfg
}

pub(crate) fn save_config(g: &Game<'_>, cfg: &Config) -> bool {
    persist_win::ensure_mods_dir();
    let store = g.store();
    let kv = cfg.to_kv();
    for (k, v) in &kv {
        if let Err(e) = store.set(k, v) {
            viper::log!("universal-wheel: store.set({k}) failed: {e}");
        }
    }
    let primary_ok = match store.save() {
        Ok(()) => true,
        Err(e) => {
            viper::log!("universal-wheel: failed to save bindings/settings to store.txt: {e}");
            false
        }
    };
    let backup_ok = persist_win::save_backup(&kv);
    if !primary_ok && backup_ok {
        viper::log!("universal-wheel: saved bindings/settings to %LOCALAPPDATA% backup fallback");
    }
    primary_ok || backup_ok
}

fn read_mod_toml_settings(m: &Mod) -> Vec<(String, String)> {
    let keys = [
        "enabled",
        "steer_lock_deg",
        "steer_sens_pct",
        "steer_deadzone_pct",
        "steer_linearity_tenths",
        "steer_invert",
        "throttle_deadzone_pct",
        "throttle_linearity_pct",
        "throttle_invert",
        "brake_deadzone_pct",
        "brake_linearity_pct",
        "brake_invert",
        "clutch_deadzone_pct",
        "clutch_linearity_pct",
        "clutch_invert",
        "handbrake_deadzone_pct",
        "handbrake_invert",
        "combined_pedals",
        "brake_to_reverse",
        "mt_direct_bridge",
        "mt_shift_preset",
        "axis_steer",
        "axis_throttle",
        "axis_brake",
        "axis_clutch",
        "axis_handbrake",
        "btn_shift_up",
        "btn_shift_down",
        "btn_handbrake",
        "btn_horn",
        "btn_look_behind",
        "btn_camera",
        "btn_headlights",
        "btn_signal_left",
        "btn_signal_right",
        "btn_radio",
        "btn_nitro",
        "btn_gear_r",
        "btn_gear_1",
        "btn_gear_2",
        "btn_gear_3",
        "btn_gear_4",
        "btn_gear_5",
        "btn_gear_6",
        "btn_gear_7",
        "btn_gear_8",
        "btn_trans_mode",
        "btn_range_toggle",
        "btn_splitter_toggle",
        "ffb_enabled",
        "ffb_strength_pct",
        "ffb_centering_pct",
        "ffb_center_boost_pct",
        "ffb_rumble_pct",
        "ffb_impact_pct",
        "ffb_engine_pct",
        "ffb_rpm_vib_pct",
        "ffb_shift_enabled",
        "ffb_shift_pct",
        "ffb_invert",
        "nitro_strength_pct",
        "hf8_udp_enabled",
        "hf8_udp_ip",
        "hf8_udp_port",
        "hf8_udp_intensity_pct",
    ];
    let mut out = Vec::new();
    for k in keys {
        if let Some(v) = m.setting(k) {
            out.push((String::from(k), String::from(v)));
        }
    }
    out
}

fn mt_bridge_tick(g: &Game<'_>, state: &Rc<RefCell<WheelState>>) {
    let now = g.now_ms();
    let driving = WAS_DRIVING.load(Ordering::Acquire) && !viper_rt::bus::any_menu_blocking(now);
    let (
        enabled,
        has_bind,
        direct_bridge,
        has_clutch,
        has_h,
        nitro_strength_pct,
        hf8_enabled,
        hf8_ip,
        hf8_port,
        hf8_intensity,
    ) = {
        let st = state.borrow();
        (
            st.cfg.enabled,
            st.cfg.has_any_binding(),
            st.cfg.mt_direct_bridge,
            st.cfg.axes[crate::mapping::AxisRole::Clutch as usize].is_some(),
            st.cfg.has_any_h_shifter_binding(),
            st.cfg.nitro_strength_pct,
            st.cfg.hf8_udp_enabled,
            st.cfg.hf8_udp_ip,
            st.cfg.hf8_udp_port,
            st.cfg.hf8_udp_intensity_pct,
        )
    };
    let active = driving && enabled && has_bind;
    let btn_edges = if active {
        worker::take_button_edges()
    } else {
        worker::clear_button_edges();
        0
    };
    let out = if active {
        worker::latest_outputs()
    } else {
        crate::mapping::DrivingOutputs::default()
    };
    let mut st = state.borrow_mut();
    st.mt.tick(g, now, active, direct_bridge, has_clutch, has_h, &out, btn_edges);

    // 60 Hz race-safe progressive Nitro / Boost when bound wheel Nitro button is held.
    let nitro_pressed = active && out.btn(crate::mapping::ButtonRole::Nitro);
    let prev_ms = st.nitro.last_ms;
    st.nitro.last_ms = now;
    let dt_s = if prev_ms != 0 && now > prev_ms {
        ((now - prev_ms) as f32 / 1000.0).clamp(0.004, 0.1)
    } else {
        MT_TICK_MS as f32 / 1000.0
    };
    let dt_ms = (dt_s * 1000.0) as u32;
    if !active {
        let _ = st.nitro.step(false, false, 0.0, nitro_strength_pct, dt_s);
        if udp_telemetry::test_pulse_active() {
            udp_telemetry::tick_test_pulse(hf8_ip, hf8_port, hf8_intensity, now as u32, dt_ms);
        } else if hf8_enabled && st.hf8_was_active {
            st.hf8_was_active = false;
            st.hf8_tracker.reset();
            let stop_pkt = udp_telemetry::encode_fh5_packet(&udp_telemetry::ForzaTelemetryInput {
                is_race_on: false,
                timestamp_ms: now as u32,
                ..udp_telemetry::ForzaTelemetryInput::default()
            });
            udp_telemetry::send_packet(hf8_ip, hf8_port, &stop_pkt);
        }
        return;
    }
    let was_active = st.nitro.active;
    let hl_edge = (btn_edges & (1u32 << (crate::mapping::ButtonRole::Headlights as u32))) != 0;
    let sig_l_edge = (btn_edges & (1u32 << (crate::mapping::ButtonRole::SignalLeft as u32))) != 0;
    let sig_r_edge = (btn_edges & (1u32 << (crate::mapping::ButtonRole::SignalRight as u32))) != 0;

    if let Ok(player) = g.player() {
        if let Ok(Some(veh)) = player.vehicle() {
            let veh_addr = veh.entity().address();
            st.lights.sync_vehicle(veh_addr);

            if hl_edge || sig_l_edge || sig_r_edge {
                if let Ok(h) = veh.entity().handle() {
                    if hl_edge {
                        let (mode, fullbeam) = st.lights.on_headlight_press();
                        veh_lights_native::apply_headlights(h, mode, fullbeam);
                        if st.lights.log_count < 8 {
                            st.lights.log_count += 1;
                            let stage = match st.lights.headlight_stage {
                                1 => "low",
                                2 => "high",
                                _ => "off",
                            };
                            viper::log!("universal-wheel: headlights -> {stage} (mode={mode}, fullbeam={fullbeam})");
                        }
                    }
                    if sig_l_edge {
                        let (l, r) = st.lights.on_signal_left_press();
                        veh_lights_native::apply_indicators(h, l, r);
                        if st.lights.log_count < 8 {
                            st.lights.log_count += 1;
                            viper::log!("universal-wheel: turn signals -> left={l} right={r}");
                        }
                    }
                    if sig_r_edge {
                        let (l, r) = st.lights.on_signal_right_press();
                        veh_lights_native::apply_indicators(h, l, r);
                        if st.lights.log_count < 8 {
                            st.lights.log_count += 1;
                            viper::log!("universal-wheel: turn signals -> left={l} right={r}");
                        }
                    }
                }
            }

            let veh_handle = veh.entity().handle().ok();
            let collided = veh_handle
                .map(veh_lights_native::has_collided)
                .unwrap_or(false);
            let engine_running = veh_handle
                .map(veh_lights_native::is_engine_running)
                .unwrap_or(true);
            if let (Ok(vel), Ok([right, fwd, up])) = (veh.velocity(), veh.basis()) {
                // 60 Hz FFB telemetry sampling (velocity deltas, roll/pitch curb jerk, gear shifts, RPM & collision flag).
                let vtype = st.active_vtype;
                let actual_gear = if mt_bridge::is_mt_enabled() {
                    st.mt.confirmed_gear.or_else(|| veh_lights_native::read_vehicle_gear(veh_addr))
                } else {
                    veh_lights_native::read_vehicle_gear(veh_addr)
                };
                let (telem, d_yaw) = publish_vehicle_telemetry(
                    &mut st,
                    veh_addr,
                    now,
                    vtype,
                    vel,
                    [right, fwd, up],
                    collided,
                    engine_running,
                    out.throttle.unwrap_or(0.0),
                    out.clutch.unwrap_or(0.0),
                    out.active_h_gear(),
                    actual_gear,
                );

                // Opt-in 60 Hz 1:1 wheel-synced NLR HFS / HF8 Pro (Forza Horizon 5 324-byte) UDP telemetry.
                if hf8_enabled {
                    st.hf8_was_active = true;
                    let pos = veh
                        .entity()
                        .position()
                        .map(|p| [p.x, p.y, p.z])
                        .unwrap_or([0.0; 3]);
                    let pkt = st.hf8_tracker.step_and_encode(&udp_telemetry::ForzaTelemetryInput {
                        is_race_on: true,
                        timestamp_ms: now as u32,
                        speed_ms: telem.speed_ms,
                        fwd_speed_ms: telem.fwd_speed_ms,
                        lat_speed_ms: telem.lat_speed_ms,
                        vert_speed_ms: telem.vert_speed_ms,
                        dv_fwd: telem.dv_fwd,
                        dv_lat: telem.dv_lat,
                        dv_vert: telem.dv_vert,
                        d_roll: telem.d_roll,
                        d_pitch: telem.d_pitch,
                        d_yaw,
                        yaw: 0.0,
                        pitch: fwd.z.clamp(-1.0, 1.0),
                        roll: (-right.z).clamp(-1.0, 1.0),
                        pos,
                        collided: telem.collided,
                        airborne: telem.airborne,
                        steer: out.steer.unwrap_or(0.0),
                        throttle: out.throttle.unwrap_or(0.0),
                        brake: out.brake.unwrap_or(0.0),
                        clutch: out.clutch.unwrap_or(0.0),
                        handbrake: out.handbrake.unwrap_or(0.0),
                        gear_hint: out.active_h_gear(),
                        intensity_pct: hf8_intensity,
                        dt_s,
                    });
                    udp_telemetry::send_packet(hf8_ip, hf8_port, &pkt);
                } else if udp_telemetry::test_pulse_active() {
                    udp_telemetry::tick_test_pulse(hf8_ip, hf8_port, hf8_intensity, now as u32, dt_ms);
                }

                let fwd_speed = vel.x * fwd.x + vel.y * fwd.y + vel.z * fwd.z;
                let grounded = up.z >= 0.45 && vel.z.abs() <= 4.0;
                let dv = st.nitro.step(nitro_pressed, grounded, fwd_speed, nitro_strength_pct, dt_s);
                if dv > 0.0001 {
                    let next_vel = viper::Vec3::new(
                        vel.x + fwd.x * dv,
                        vel.y + fwd.y * dv,
                        vel.z + fwd.z * dv * 0.35,
                    );
                    let _ = veh.entity().set_velocity(next_vel);
                    if !was_active && st.nitro.log_count < 5 {
                        st.nitro.log_count += 1;
                        viper::log!(
                            "universal-wheel: nitro boost engaged (strength={nitro_strength_pct}%, charge={:.0}%, fwd={fwd_speed:.1} m/s)",
                            st.nitro.charge * 100.0
                        );
                    }
                }
                return;
            }
        }
    }
    let _ = st.nitro.step(false, false, 0.0, nitro_strength_pct, dt_s);
}

fn publish_vehicle_telemetry(
    st: &mut WheelState,
    veh_addr: usize,
    now_ms: u64,
    vtype: u8,
    vel: viper::Vec3,
    basis: [viper::Vec3; 3],
    collided: bool,
    engine_running: bool,
    throttle: f32,
    clutch: f32,
    gear_hint: Option<i8>,
    actual_gear: Option<i8>,
) -> (ffb::Telemetry, f32) {
    let [right, fwd, up] = basis;
    let fwd_speed = vel.x * fwd.x + vel.y * fwd.y + vel.z * fwd.z;
    let lat_speed = vel.x * right.x + vel.y * right.y + vel.z * right.z;
    let vert_speed = vel.z;
    let s2 = vel.x * vel.x + vel.y * vel.y + vel.z * vel.z;
    let speed_ms = if s2 > 0.0 {
        let mut x = f32::from_bits((s2.to_bits() >> 1) + 0x1fc0_0000);
        for _ in 0..4 {
            x = 0.5 * (x + s2 / x);
        }
        x
    } else {
        0.0
    };
    let same_veh = st.prev_veh_addr == veh_addr && veh_addr != 0;
    let (dv_fwd, dv_lat, dv_vert, d_roll, d_pitch, d_yaw) = if same_veh {
        let dux = up.x - st.prev_up[0];
        let duy = up.y - st.prev_up[1];
        let duz = up.z - st.prev_up[2];
        let d_roll = dux * right.x + duy * right.y + duz * right.z;
        let d_pitch = dux * fwd.x + duy * fwd.y + duz * fwd.z;
        let dfx = fwd.x - st.prev_fwd_vec[0];
        let dfy = fwd.y - st.prev_fwd_vec[1];
        let dfz = fwd.z - st.prev_fwd_vec[2];
        let d_yaw = dfx * right.x + dfy * right.y + dfz * right.z;
        (
            fwd_speed - st.prev_fwd,
            lat_speed - st.prev_lat,
            vert_speed - st.prev_vert,
            d_roll,
            d_pitch,
            d_yaw,
        )
    } else {
        (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    };
    st.prev_veh_addr = veh_addr;
    st.active_vtype = vtype;
    st.prev_fwd = fwd_speed;
    st.prev_lat = lat_speed;
    st.prev_vert = vert_speed;
    st.prev_up = [up.x, up.y, up.z];
    st.prev_fwd_vec = [fwd.x, fwd.y, fwd.z];
    st.telem_seq = st.telem_seq.wrapping_add(1);
    let (est_gear, raw_rpm_norm) = udp_telemetry::estimate_rpm_norm(
        speed_ms,
        fwd_speed,
        throttle,
        clutch,
        gear_hint,
        st.est_gear,
    );
    st.est_gear = est_gear;
    let rpm_norm = if engine_running { raw_rpm_norm } else { 0.0 };
    let (shift_seq, shift_kind) = st.gear_tracker.update(veh_addr, now_ms, actual_gear);
    let telem = ffb::Telemetry {
        driving: true,
        is_boat: matches!(vtype, 2 | 13),
        speed_ms,
        fwd_speed_ms: fwd_speed,
        lat_speed_ms: lat_speed,
        vert_speed_ms: vert_speed,
        dv_fwd,
        dv_lat,
        dv_vert,
        d_roll,
        d_pitch,
        collided,
        airborne: vert_speed.abs() > 3.5 || up.z < 0.35,
        engine_running,
        rpm_norm,
        shift_kind,
        shift_seq,
        seq: st.telem_seq,
    };
    worker::set_telemetry(telem);
    (telem, d_yaw)
}

fn driving_tick(g: &Game<'_>, state: &Rc<RefCell<WheelState>>) {
    if !worker::thread_running() {
        worker::poll_fallback();
    }
    let now = g.now_ms();
    let (enabled, has_bind) = {
        let st = state.borrow();
        (st.cfg.enabled, st.cfg.has_any_binding())
    };
    if !enabled || !has_bind {
        worker::set_driving_state(false, 0.0);
        inject::set_active(false, false);
        return;
    }

    // Pause cleanly whenever ANY VIper mod menu is open (never hijacks menu navigation).
    if viper_rt::bus::any_menu_blocking(now) {
        worker::set_driving_state(false, 0.0);
        inject::set_active(false, false);
        return;
    }

    // Active ONLY when the player is driving (driver seat) a land vehicle or boat (NOT aircraft!).
    let mut active_driving = false;
    let mut fwd_speed = 0.0f32;
    let mut active_vtype = 0u8;
    if let Ok(player) = g.player() {
        if let Ok(Some(veh)) = player.vehicle() {
            let is_driver = veh
                .driver()
                .ok()
                .flatten()
                .map(|d| d.entity().address() == player.entity().address())
                .unwrap_or(false);
            if is_driver {
                let addr = veh.entity().address();
                let vtype = inject::vehicle_type(addr).unwrap_or(0);
                if inject::is_driving_vehicle_type(vtype) {
                    active_driving = true;
                    active_vtype = vtype;
                    let mut st = state.borrow_mut();
                    st.active_vtype = vtype;
                    // Seed telemetry immediately on vehicle entry; 60 Hz `mt_bridge_tick` drives live updates.
                    if st.prev_veh_addr != addr {
                        if let (Ok(vel), Ok(basis)) = (veh.velocity(), veh.basis()) {
                            let veh_handle = veh.entity().handle().ok();
                            let collided = veh_handle
                                .map(veh_lights_native::has_collided)
                                .unwrap_or(false);
                            let engine_running = veh_handle
                                .map(veh_lights_native::is_engine_running)
                                .unwrap_or(true);
                            let actual_gear = veh_lights_native::read_vehicle_gear(addr);
                            fwd_speed = publish_vehicle_telemetry(&mut st, addr, now, vtype, vel, basis, collided, engine_running, 0.0, 0.0, None, actual_gear).0.fwd_speed_ms;
                        }
                    } else {
                        fwd_speed = st.prev_fwd;
                    }
                }
            }
        }
    }

    if active_driving {
        inject::resolve_all_states();
        let (axes_ok, pad_ok) = inject::installed();
        inject::set_active(axes_ok, pad_ok);
        if !WAS_DRIVING.swap(true, Ordering::Relaxed) {
            DRIVE_LOG_COUNT.store(0, Ordering::Relaxed);
            LAST_DRIVE_LOG_MS.store(0, Ordering::Relaxed);
            viper::log!(
                "universal-wheel: driving active (vtype={active_vtype}, hooks=axes:{axes_ok}/pad:{pad_ok})"
            );
        }
        #[cfg(not(feature = "test-hook"))]
        {
            let cnt = DRIVE_LOG_COUNT.load(Ordering::Relaxed);
            let last = LAST_DRIVE_LOG_MS.load(Ordering::Relaxed);
            if cnt < 5 && now.saturating_sub(last) >= 2000 {
                DRIVE_LOG_COUNT.store(cnt + 1, Ordering::Relaxed);
                LAST_DRIVE_LOG_MS.store(now, Ordering::Relaxed);
                let (hs, ht, hb, hp) = inject::take_hit_counts();
                let out = worker::latest_outputs();
                viper::log!(
                    "universal-wheel: drive s={:.2?} t={:.2?} b={:.2?} c={:.2?} hb={:.2?} btns=0x{:02x} | hits(s={hs},t={ht},b={hb},pad={hp}) fwd={:.1}",
                    out.steer,
                    out.throttle,
                    out.brake,
                    out.clutch,
                    out.handbrake,
                    out.buttons,
                    fwd_speed
                );
            }
        }
    } else {
        if WAS_DRIVING.swap(false, Ordering::Relaxed) {
            viper::log!("universal-wheel: driving inactive (yielding controls & zeroing FFB)");
        }
        {
            let mut st = state.borrow_mut();
            st.prev_veh_addr = 0;
            st.nitro.reset_driving();
            st.lights.reset_driving();
            st.gear_tracker.reset();
        }
        worker::set_driving_state(false, 0.0);
        inject::set_active(false, false);
    }
}

fn register(m: &mut Mod) {
    let toml_settings = read_mod_toml_settings(m);
    let state = Rc::new(RefCell::new(WheelState::new(Config::default())));

    // Canonical unbound Mod Menu registration (VIper Key Bindings assigns free F5-F12 automatically).
    m.mod_menu(WheelMenu::new(state.clone()));

    let st_start = state.clone();
    m.on_start(move |g| -> Result<()> {
        let cfg = load_config(g, &toml_settings);
        let hooks_note = inject::install();
        let (ax_n, btn_n, h_n) = cfg.binding_counts();
        viper::log!(
            "universal-wheel: v{MOD_VERSION} started (enabled={}, bindings={} [axes={ax_n}/5, btns={btn_n}, h_gears={h_n}], mt_bridge={}, hooks: {hooks_note})",
            cfg.enabled,
            cfg.has_any_binding(),
            cfg.mt_direct_bridge
        );
        {
            let mut st = st_start.borrow_mut();
            st.cfg = cfg.clone();
            st.hooks_note = hooks_note;
        }
        worker::publish_config(&cfg);
        worker::ensure_started();

        #[cfg(feature = "test-hook")]
        {
            if g.store().get("wheel.test").map(|v| v == "true").unwrap_or(false) {
                test_hook::seed_synthetic(&st_start, g);
            }
        }

        let st_tick = st_start.clone();
        let _ = g.every(TICK_MS, move |g| {
            driving_tick(g, &st_tick);
            #[cfg(feature = "test-hook")]
            test_hook::tick_log(g);
            Ok(Flow::Continue)
        });
        let st_mt = st_start.clone();
        let _ = g.every(MT_TICK_MS, move |g| {
            mt_bridge_tick(g, &st_mt);
            Ok(Flow::Continue)
        });
        Ok(())
    });

    let st_unload = state.clone();
    m.on_unload(move |g| {
        viper::log!("universal-wheel: unloading — stopping USB reader and restoring hooks");
        st_unload.borrow_mut().mt.release_on_unload(g);
        worker::set_driving_state(false, 0.0);
        udp_telemetry::shutdown();
        inject::uninstall();
        worker::stop();
        Ok(())
    });
}

#[cfg(feature = "test-hook")]
mod test_hook {
    use super::*;
    use crate::devices::{AxisSample, Backend, DeviceKey, InputDevice};
    use crate::mapping::{AxisBind, AxisRole, ButtonBind, ButtonRole};

    static LAST_LOG_MS: AtomicU64 = AtomicU64::new(0);
    static DRIVE_START_MS: AtomicU64 = AtomicU64::new(0);

    fn make_devs(steer_raw: i32, gas_raw: i32, brk_raw: i32, btn_pressed: &[u32]) -> Vec<InputDevice> {
        alloc::vec![
            InputDevice {
                key: DeviceKey { vid: 0x346E, pid: 0x0002, occ: 0 },
                name: String::from("MOZA R9 Base"),
                backend: Backend::Hid,
                tag: String::from("vid_346e&pid_0002&mi_02"),
                axes: alloc::vec![AxisSample {
                    page: hid::PAGE_GENERIC,
                    usage: 0x30,
                    name: String::from("X"),
                    raw: steer_raw, // 0..65535 (center 32768)
                    min: 0,
                    max: 65535,
                    seen: true,
                    travel: Some((0, 65535)),
                }],
                button_count: 128,
                pressed: btn_pressed.to_vec(),
                live: true,
                reports: 10,
                note: String::from("synthetic"),
            },
            InputDevice {
                key: DeviceKey { vid: 0x0EB7, pid: 0x183B, occ: 0 },
                name: String::from("ClubSportPedal"),
                backend: Backend::Hid,
                tag: String::from("vid_0eb7&pid_183b"),
                axes: alloc::vec![
                    // Real Fanatec ClubSportPedal 0..4095 (0 = released, 4095 = full press)
                    AxisSample {
                        page: hid::PAGE_GENERIC,
                        usage: 0x30,
                        name: String::from("X"),
                        raw: gas_raw,
                        min: 0,
                        max: 4095,
                        seen: true,
                        travel: Some((0, gas_raw)),
                    },
                    AxisSample {
                        page: hid::PAGE_GENERIC,
                        usage: 0x31,
                        name: String::from("Y"),
                        raw: brk_raw,
                        min: 0,
                        max: 4095,
                        seen: true,
                        travel: Some((0, brk_raw)),
                    },
                ],
                button_count: 0,
                pressed: alloc::vec![],
                live: true,
                reports: 100,
                note: String::from("synthetic"),
            },
        ]
    }

    pub fn seed_synthetic(state: &Rc<RefCell<WheelState>>, g: &Game<'_>) {
        worker::set_synthetic_devices(make_devs(32768, 0, 0, &[]));
        let mut st = state.borrow_mut();
        st.cfg.enabled = true;
        st.cfg.axes[AxisRole::Steering as usize] = Some(AxisBind {
            dev: DeviceKey { vid: 0x346E, pid: 0x0002, occ: 0 },
            page: 0x01,
            usage: 0x30,
            rest: 32768,
            cal_min: 0,
            cal_max: 65535,
            auto_invert: false,
        });
        st.cfg.axes[AxisRole::Throttle as usize] = Some(AxisBind {
            dev: DeviceKey { vid: 0x0EB7, pid: 0x183B, occ: 0 },
            page: 0x01,
            usage: 0x30,
            rest: 0,
            cal_min: 0,
            cal_max: 4095,
            auto_invert: false,
        });
        st.cfg.axes[AxisRole::Brake as usize] = Some(AxisBind {
            dev: DeviceKey { vid: 0x0EB7, pid: 0x183B, occ: 0 },
            page: 0x01,
            usage: 0x31,
            rest: 0,
            cal_min: 0,
            cal_max: 4095,
            auto_invert: false,
        });
        st.cfg.buttons[ButtonRole::ShiftUp as usize] = Some(ButtonBind {
            dev: DeviceKey { vid: 0x346E, pid: 0x0002, occ: 0 },
            button: 1,
        });
        st.cfg.buttons[ButtonRole::Horn as usize] = Some(ButtonBind {
            dev: DeviceKey { vid: 0x346E, pid: 0x0002, occ: 0 },
            button: 2,
        });
        let cfg_copy = st.cfg.clone();
        drop(st);
        worker::publish_config(&cfg_copy);
        let _ = g;
        viper::log!("universal-wheel: test-hook synthetic MOZA R9 (0..65535) + Fanatec CSP (0..4095) active");
    }

    pub fn tick_log(g: &Game<'_>) {
        let now = g.now_ms();
        let in_car = if let Ok(p) = g.player() {
            if let Ok(Some(v)) = p.vehicle() {
                inject::is_driving_vehicle_type(inject::vehicle_type(v.entity().address()).unwrap_or(0))
            } else {
                false
            }
        } else {
            false
        };

        let phase = if in_car {
            let start = DRIVE_START_MS.load(Ordering::Relaxed);
            let start = if start == 0 {
                DRIVE_START_MS.store(now, Ordering::Relaxed);
                now
            } else {
                start
            };
            let elapsed = now.saturating_sub(start);
            if elapsed < 5000 {
                // Phase 1: THROTTLE-ONLY (Steer=0, Fanatec Gas=85%, Brake=0%)
                worker::set_synthetic_devices(make_devs(32768, 3480, 0, &[]));
                "THROTTLE_ONLY"
            } else if elapsed < 11000 {
                // Phase 2: BRAKE/REVERSE-ONLY (Steer=0, Fanatec Gas=0%, Brake=95%)
                worker::set_synthetic_devices(make_devs(32768, 0, 3890, &[]));
                "BRAKE_ONLY"
            } else if elapsed < 16000 {
                // Phase 3: STEER-RIGHT + LIGHT GAS + SHIFT_UP (verify steering & zero conflict!)
                worker::set_synthetic_devices(make_devs(49152, 2400, 0, &[1]));
                "STEER_AND_BTN"
            } else {
                worker::set_synthetic_devices(make_devs(32768, 0, 0, &[]));
                "IDLE"
            }
        } else {
            DRIVE_START_MS.store(0, Ordering::Relaxed);
            worker::set_synthetic_devices(make_devs(32768, 0, 0, &[]));
            "ON_FOOT_OR_AIR"
        };

        let prev = LAST_LOG_MS.load(Ordering::Relaxed);
        if now.saturating_sub(prev) < 1000 {
            return;
        }
        LAST_LOG_MS.store(now, Ordering::Relaxed);
        let (hs, ht, hb, hp) = inject::take_hit_counts();
        let out = worker::latest_outputs();
        let mut fwd_spd = 0.0f32;
        if let Ok(p) = g.player() {
            if let Ok(Some(v)) = p.vehicle() {
                if let (Ok(vel), Ok([_, fwd, _])) = (v.velocity(), v.basis()) {
                    fwd_spd = vel.x * fwd.x + vel.y * fwd.y + vel.z * fwd.z;
                }
            }
        }
        viper::log!(
            "universal-wheel: test phase={phase} polls={} fwd_spd={fwd_spd:.2} hits(s={hs},t={ht},b={hb},pad={hp}) out=(s={:.2?},t={:.2?},b={:.2?},btns=0x{:x}) ffb=(mag={},act={},st=\"{}\")",
            worker::poll_count(),
            out.steer,
            out.throttle,
            out.brake,
            out.buttons,
            ffb::last_magnitude(),
            ffb::last_active(),
            ffb::status_text(),
        );
    }
}

#[cfg(test)]
mod persist_tests {
    use super::*;

    #[test]
    fn backup_kv_round_trips_bindings_and_settings() {
        let mut cfg = Config::default();
        cfg.enabled = true;
        cfg.ffb_center_boost_pct = 120;
        cfg.ffb_engine_pct = 45;
        cfg.nitro_strength_pct = 150;
        let kv = cfg.to_kv();
        let text = encode_backup_kv(&kv);
        let parsed = parse_backup_kv(&text);
        assert_eq!(parsed, kv);
    }

    #[test]
    fn nitro_state_accelerates_smoothly_respects_speed_cap_and_recharges() {
        let mut nos = NitroState::new();
        assert_eq!(nos.charge, 1.0);

        // 1 s of continuous boost at 100% strength adds ~14 m/s and drains ~28.5% charge.
        let mut total_dv = 0.0f32;
        for _ in 0..50 {
            total_dv += nos.step(true, true, 25.0, 100, 0.02);
        }
        assert!(total_dv > 13.5 && total_dv < 14.5, "expected ~14 m/s over 1s, got {total_dv}");
        assert!(nos.charge > 0.65 && nos.charge < 0.78);
        assert!(nos.active);

        // Airborne or reversing must not fire.
        assert_eq!(nos.step(true, false, 25.0, 100, 0.02), 0.0);
        assert_eq!(nos.step(true, true, -2.0, 100, 0.02), 0.0);

        // Speed at or above hard cap (82 m/s) tapers to 0.
        assert_eq!(nos.step(true, true, 82.0, 100, 0.02), 0.0);

        // Burn tank completely dry -> locks out until recharged past 15%.
        for _ in 0..200 {
            let _ = nos.step(true, true, 20.0, 100, 0.02);
        }
        assert_eq!(nos.charge, 0.0);
        assert!(nos.locked_out);
        assert_eq!(nos.step(true, true, 20.0, 100, 0.02), 0.0);

        // Release for 2.0 s -> clears cooldown (0.65 s) and recharges past 15% re-arm threshold.
        for _ in 0..100 {
            let _ = nos.step(false, true, 20.0, 100, 0.02);
        }
        assert!(!nos.locked_out);
        assert!(nos.charge >= 0.15);
        assert!(nos.step(true, true, 20.0, 100, 0.02) > 0.2);
    }

    #[test]
    fn vehicle_lights_and_turn_signals_cycle_and_cancel_cleanly() {
        let mut ls = VehicleLightsState::new();
        ls.sync_vehicle(0x1000);

        // Headlights cycle: Off -> Low (2, false) -> High (2, true) -> Off (1, false).
        assert_eq!(ls.on_headlight_press(), (2, false));
        assert_eq!(ls.on_headlight_press(), (2, true));
        assert_eq!(ls.on_headlight_press(), (1, false));
        assert!(!ls.signal_left && !ls.signal_right, "headlights must never touch turn signals");

        // Turn signals: Left ON cancels Right, Right ON cancels Left, second press cancels self.
        assert_eq!(ls.on_signal_left_press(), (true, false));
        assert_eq!(ls.on_signal_right_press(), (false, true));
        assert_eq!(ls.on_signal_right_press(), (false, false));
        assert_eq!(ls.on_signal_left_press(), (true, false));
        assert_eq!(ls.on_signal_left_press(), (false, false));

        // Switching vehicles resets state cleanly.
        assert_eq!(ls.on_headlight_press(), (2, false));
        assert_eq!(ls.on_signal_left_press(), (true, false));
        ls.sync_vehicle(0x2000);
        assert_eq!(ls.headlight_stage, 0);
        assert!(!ls.signal_left && !ls.signal_right);
    }

    #[test]
    fn gear_shift_tracker_detects_upshift_downshift_and_ignores_entry_neutral_reverse_spam() {
        let mut tr = GearShiftTracker::new();

        // Initial vehicle entry in 1st gear -> seeds quietly, no kick.
        assert_eq!(tr.update(0x1000, 1000, Some(1)), (0, ffb::SHIFT_NONE));

        // 1 -> 2 upshift after cooldown -> seq 1, SHIFT_UP.
        assert_eq!(tr.update(0x1000, 1200, Some(2)), (1, ffb::SHIFT_UP));

        // 2 -> Neutral (0) -> Reverse (-1) -> Neutral (0): no spam kicks!
        assert_eq!(tr.update(0x1000, 1400, Some(0)), (1, ffb::SHIFT_UP));
        assert_eq!(tr.update(0x1000, 1600, Some(-1)), (1, ffb::SHIFT_UP));
        assert_eq!(tr.update(0x1000, 1800, Some(0)), (1, ffb::SHIFT_UP));

        // H-shifter pass through Neutral into 3rd (last_fwd was 2) -> seq 2, SHIFT_UP!
        assert_eq!(tr.update(0x1000, 2000, Some(3)), (2, ffb::SHIFT_UP));

        // Rapid chatter within 120 ms cooldown is suppressed.
        assert_eq!(tr.update(0x1000, 2050, Some(4)), (2, ffb::SHIFT_UP));

        // 4 -> Neutral -> 2nd downshift -> seq 3, SHIFT_DOWN!
        assert_eq!(tr.update(0x1000, 2300, Some(0)), (2, ffb::SHIFT_UP));
        assert_eq!(tr.update(0x1000, 2500, Some(2)), (3, ffb::SHIFT_DOWN));

        // Brief Neutral lift back into same gear (2 -> N -> 2) -> no spurious kick!
        assert_eq!(tr.update(0x1000, 2700, Some(0)), (3, ffb::SHIFT_DOWN));
        assert_eq!(tr.update(0x1000, 2900, Some(2)), (3, ffb::SHIFT_DOWN));

        // Switching to a new vehicle seeds quietly without firing.
        assert_eq!(tr.update(0x2000, 3100, Some(3)), (3, ffb::SHIFT_NONE));
    }
}
