//! Direct cross-mod bridge from Universal Wheel & Pedals (`viper-universal-wheel`) into
//! Manual Transmission (`viper-manual-transmission` v0.4.22+) via VIper's inter-mod export bus.
//!
//! Features:
//! - Direct `shift_up` / `shift_down` from 250 Hz hardware-latched paddle rising edges (never
//!   misses fast taps, works even when Manual Transmission's controller preset is `Off`).
//! - Direct H-pattern shifter (`set_gear` for `R`, `N`, `1..=8`): handles physical gate transitions,
//!   25 ms neutral-out microswitch debounce, and automatic synchromesh retry if a driver pushes the
//!   stick into a gate slightly before pressing the clutch pedal past the bite point.
//! - Direct analog clutch pedal (`set_clutch` 0.0..=1.0): always dispatched *before* shift commands
//!   in the same tick so simultaneous clutch+shift never grinds, with automatic 0.0 reset on exit.
//! - Direct `toggle_mode`, `toggle_range`, and `toggle_splitter` wheel/shifter buttons.
//! - Zero double-shifting: while `is_live()` is `true`, `inject.rs` suppresses legacy
//!   `INPUT_FRONTEND_*` shift/clutch slots automatically.

use alloc::vec::Vec;
use core::sync::atomic::{AtomicBool, Ordering::*};

use viper::events::Args;
use viper::Game;

use crate::mapping::{ButtonRole, DrivingOutputs};

/// Exact Cargo package name registered on VIper's inter-mod bus by `mod-manual-transmission`.
pub const MT_MODULE: &str = "viper-manual-transmission";

/// Microswitch settling delay (ms) before reporting Neutral (`set_gear(0)`) after leaving an
/// H-pattern gate (prevents 4 ms switch bounce flicker while keeping `1 -> N -> 2` snappy).
pub const H_NEUTRAL_DEBOUNCE_MS: u64 = 16;
/// Analog clutch pedal threshold for synchromesh retry (slightly below MT's 0.55 bite threshold so
/// fast clutch-in + shift passes start retrying immediately as the pedal crosses 45%+).
pub const CLUTCH_SHIFT_RETRY_THRESHOLD: f32 = 0.45;
/// Repeat cadence (ms) for level-triggered H-shifter synchromesh retry while the shifter sits in
/// an unengaged gear gate and the clutch pedal is held past `CLUTCH_SHIFT_RETRY_THRESHOLD`.
/// Guarantees that if MT rejected the initial `set_gear` (e.g. brief shift cooldown or clutch was
/// still mid-travel), the gear engages automatically without needing to pump the clutch again!
pub const H_RETRY_INTERVAL_MS: u64 = 40;
/// Heartbeat resend interval (ms) while clutch pedal is held (> 0.0) so MT's 500 ms safety TTL
/// never expires while holding the pedal steady at a stoplight.
pub const CLUTCH_HEARTBEAT_MS: u64 = 80;
/// Release-rebound suppression window (ms) after the clutch pedal returns to rest (`<= 0.02`)
/// following a press (`>= CLUTCH_RELEASE_ARM_THRESHOLD`). Absorbs mechanical spring/end-stop
/// rebounds (15-50 ms, e.g. Fanatec ClubSport degressive cam clutch amplified by low linearity).
pub const CLUTCH_RELEASE_DEBOUNCE_MS: u64 = 65;
/// Minimum clutch depression before releasing arms the release-rebound lockout.
pub const CLUTCH_RELEASE_ARM_THRESHOLD: f32 = 0.25;
/// Re-engagement threshold inside the release-rebound window: rebounds below this are clamped
/// to `0.0`, while spikes at/above this require 2 consecutive ticks to confirm a deliberate press.
pub const CLUTCH_REENGAGE_CONFIRM_THRESHOLD: f32 = 0.45;
/// Probe cadence (ms) when checking whether `viper-manual-transmission` is running.
const PROBE_INTERVAL_MS: u64 = 1_500;

static MT_BRIDGE_LIVE: AtomicBool = AtomicBool::new(false);
static MT_ENABLED: AtomicBool = AtomicBool::new(false);

pub fn is_live() -> bool {
    MT_BRIDGE_LIVE.load(Acquire)
}

pub fn is_mt_enabled() -> bool {
    MT_BRIDGE_LIVE.load(Acquire) && MT_ENABLED.load(Acquire)
}

pub fn status_label(direct_enabled: bool) -> &'static str {
    if !direct_enabled {
        return "Off (Disabled)";
    }
    if is_live() {
        if is_mt_enabled() {
            "Connected (Direct)"
        } else {
            "Connected (MT Off)"
        }
    } else {
        "MT Not Detected"
    }
}

/// Concrete export calls planned for one 60 Hz bridge tick (pure & unit-testable).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MtAction {
    SetClutch(f32),
    ShiftUp,
    ShiftDown,
    SetGear(i8),
    ToggleMode,
    ToggleRange,
    ToggleSplitter,
}

/// Stateful per-session H-pattern, paddle, and analog clutch coordinator.
#[derive(Clone, Debug)]
pub struct MtBridgeState {
    pub bridge_live: bool,
    pub mt_enabled: bool,
    pub last_probe_ms: u64,
    pub was_driving: bool,
    pub last_h_gate: Option<i8>,
    pub neutral_pending_since_ms: u64,
    pub h_gate_engaged: bool,
    pub last_h_send_ms: u64,
    pub prev_clutch_above_shift: bool,
    pub last_sent_clutch: f32,
    pub last_clutch_send_ms: u64,
    pub clutch_armed_for_release: bool,
    pub clutch_released_at_ms: u64,
    pub clutch_reengage_streak: u8,
    pub logged_connect: bool,
    pub shift_log_count: u8,
    /// Last gear confirmed by Manual Transmission (`-1` = R, `0` = N, `1..=8` = forward).
    pub confirmed_gear: Option<i8>,
}

impl Default for MtBridgeState {
    fn default() -> Self {
        Self::new()
    }
}

impl MtBridgeState {
    pub const fn new() -> Self {
        Self {
            bridge_live: false,
            mt_enabled: false,
            last_probe_ms: 0,
            was_driving: false,
            last_h_gate: None,
            neutral_pending_since_ms: 0,
            h_gate_engaged: true,
            last_h_send_ms: 0,
            prev_clutch_above_shift: false,
            last_sent_clutch: 0.0,
            last_clutch_send_ms: 0,
            clutch_armed_for_release: false,
            clutch_released_at_ms: 0,
            clutch_reengage_streak: 0,
            logged_connect: false,
            shift_log_count: 0,
            confirmed_gear: None,
        }
    }

    pub fn set_probe_result(&mut self, live: bool, enabled: bool, now_ms: u64) {
        self.bridge_live = live;
        self.mt_enabled = live && enabled;
        self.last_probe_ms = now_ms;
        MT_BRIDGE_LIVE.store(self.bridge_live, Release);
        MT_ENABLED.store(self.mt_enabled, Release);
    }

    pub fn request_reprobe(&mut self) {
        self.last_probe_ms = 0;
    }

    /// Probes `viper-manual-transmission.get_state` when due (or forced via `force`).
    pub fn probe_if_due(&mut self, g: &Game<'_>, now_ms: u64, force: bool) -> bool {
        if !force && self.last_probe_ms != 0 && now_ms.saturating_sub(self.last_probe_ms) < PROBE_INTERVAL_MS {
            return self.bridge_live;
        }
        match g.call_export(MT_MODULE, "get_state", &Args::new()) {
            Ok(res) => {
                let enabled = res.bool(0).unwrap_or(true);
                let was_live = self.bridge_live;
                self.set_probe_result(true, enabled, now_ms);
                if !was_live && !self.logged_connect {
                    self.logged_connect = true;
                    let mode = res.str(3).unwrap_or("manual");
                    let clutch = res.str(4).unwrap_or("auto");
                    viper::log!(
                        "universal-wheel: Direct MT Bridge connected to {MT_MODULE} (enabled={enabled}, mode={mode}, clutch={clutch})"
                    );
                }
                true
            }
            Err(_) => {
                if self.bridge_live {
                    viper::log!("universal-wheel: Direct MT Bridge disconnected from {MT_MODULE}");
                }
                self.set_probe_result(false, false, now_ms);
                false
            }
        }
    }

    /// Pure planner computing all `MtAction`s to dispatch on this tick.
    ///
    /// Guarantees:
    /// 1. `SetClutch` is ALWAYS emitted first so same-tick clutch + shift never grinds.
    /// 2. Leaving driving / disabling / opening a menu immediately emits `SetClutch(0.0)` once
    ///    if a non-zero clutch was previously sent.
    /// 3. H-pattern transitions debounce Neutral (`H_NEUTRAL_DEBOUNCE_MS`) and auto-retry a ground
    ///    gate as soon as the clutch pedal crosses `CLUTCH_SHIFT_RETRY_THRESHOLD`.
    pub fn plan_step(
        &mut self,
        now_ms: u64,
        active: bool,
        has_clutch_bind: bool,
        has_h_shifter_bind: bool,
        out: &DrivingOutputs,
        btn_edges: u32,
    ) -> Vec<MtAction> {
        let mut actions = Vec::new();

        if !active {
            if self.last_sent_clutch > 0.0 {
                self.last_sent_clutch = 0.0;
                self.last_clutch_send_ms = now_ms;
                actions.push(MtAction::SetClutch(0.0));
            }
            self.was_driving = false;
            self.last_h_gate = None;
            self.neutral_pending_since_ms = 0;
            self.h_gate_engaged = true;
            self.last_h_send_ms = 0;
            self.prev_clutch_above_shift = false;
            self.clutch_armed_for_release = false;
            self.clutch_released_at_ms = 0;
            self.clutch_reengage_streak = 0;
            self.confirmed_gear = None;
            return actions;
        }

        // 1. Compute analog clutch pedal first (we'll guarantee `SetClutch` is always emitted
        //    before any shift/gear action on this tick so MT never sees a stale clutch value).
        //    Apply release-rebound hysteresis so mechanical spring/end-stop bounces right after
        //    releasing the clutch pedal never re-input a brief clutch blip into Manual Transmission.
        let raw_clutch = if has_clutch_bind {
            out.clutch.unwrap_or(0.0).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let clutch_val = if has_clutch_bind {
            self.filter_clutch_release(now_ms, raw_clutch)
        } else {
            self.clutch_armed_for_release = false;
            self.clutch_released_at_ms = 0;
            self.clutch_reengage_streak = 0;
            0.0
        };
        let mut clutch_emitted = false;
        if has_clutch_bind {
            let delta = (clutch_val - self.last_sent_clutch).abs();
            let returned_to_zero = clutch_val == 0.0 && self.last_sent_clutch > 0.0;
            let heartbeat =
                clutch_val > 0.0 && now_ms.saturating_sub(self.last_clutch_send_ms) >= CLUTCH_HEARTBEAT_MS;
            if delta >= 0.01 || returned_to_zero || heartbeat {
                self.last_sent_clutch = clutch_val;
                self.last_clutch_send_ms = now_ms;
                actions.push(MtAction::SetClutch(clutch_val));
                clutch_emitted = true;
            }
        } else if self.last_sent_clutch > 0.0 {
            self.last_sent_clutch = 0.0;
            self.last_clutch_send_ms = now_ms;
            actions.push(MtAction::SetClutch(0.0));
            clutch_emitted = true;
        }

        let clutch_above_shift = clutch_val >= CLUTCH_SHIFT_RETRY_THRESHOLD;
        let clutch_just_crossed_shift = clutch_above_shift && !self.prev_clutch_above_shift;
        self.prev_clutch_above_shift = clutch_above_shift;

        // 2. H-pattern shifter gate state machine (only when at least one H-shifter gate is bound).
        let mut shift_emitted = false;
        let cur_h_gate = if has_h_shifter_bind { out.active_h_gear() } else { None };
        if !self.was_driving {
            self.was_driving = true;
            self.shift_log_count = 0;
            // Sync to physical shifter position on car entry / menu close so we never fire a
            // surprise grind; if already sitting in a gear gate, allow synchromesh retry as soon
            // as the driver presses the clutch pedal.
            self.last_h_gate = cur_h_gate;
            self.neutral_pending_since_ms = 0;
            self.h_gate_engaged = cur_h_gate.is_none();
            self.last_h_send_ms = 0;
        } else if has_h_shifter_bind {
            match (self.last_h_gate, cur_h_gate) {
                (prev, Some(g)) if prev != Some(g) => {
                    self.neutral_pending_since_ms = 0;
                    self.last_h_gate = Some(g);
                    self.h_gate_engaged = false;
                    self.last_h_send_ms = now_ms;
                    actions.push(MtAction::SetGear(g));
                    shift_emitted = true;
                }
                (Some(_), None) => {
                    if self.neutral_pending_since_ms == 0 {
                        self.neutral_pending_since_ms = now_ms.max(1);
                    } else if now_ms.saturating_sub(self.neutral_pending_since_ms) >= H_NEUTRAL_DEBOUNCE_MS {
                        self.neutral_pending_since_ms = 0;
                        self.last_h_gate = None;
                        self.h_gate_engaged = true;
                        self.last_h_send_ms = now_ms;
                        actions.push(MtAction::SetGear(0));
                        shift_emitted = true;
                    }
                }
                (Some(g), Some(cur)) if cur == g => {
                    self.neutral_pending_since_ms = 0;
                    // Level-triggered synchromesh retry: if MT rejected the initial `set_gear(g)`
                    // (e.g. stick entered gate before clutch crossed bite point, or MT was in a
                    // brief post-Neutral shift cooldown while clutch was already floored), retry
                    // immediately when clutch crosses threshold AND every `H_RETRY_INTERVAL_MS`
                    // while the clutch remains pressed until MT confirms the gear is engaged!
                    let retry_due = clutch_just_crossed_shift
                        || (clutch_above_shift
                            && now_ms.saturating_sub(self.last_h_send_ms) >= H_RETRY_INTERVAL_MS);
                    if !self.h_gate_engaged && retry_due {
                        self.last_h_send_ms = now_ms;
                        actions.push(MtAction::SetGear(g));
                        shift_emitted = true;
                    }
                }
                (None, None) => {
                    self.neutral_pending_since_ms = 0;
                }
                _ => {}
            }
        }

        // 3. Sequential paddle shifts (from 250 Hz hardware-latched rising edges).
        let up = (btn_edges & (1u32 << (ButtonRole::ShiftUp as u32))) != 0;
        let dn = (btn_edges & (1u32 << (ButtonRole::ShiftDown as u32))) != 0;
        if up && !dn {
            actions.push(MtAction::ShiftUp);
            shift_emitted = true;
        } else if dn && !up {
            actions.push(MtAction::ShiftDown);
            shift_emitted = true;
        }

        // Guarantee fresh `SetClutch` precedes any shift/gear action on this tick so MT never
        // evaluates a shift against an expired or slightly stale clutch sample.
        if shift_emitted && has_clutch_bind && !clutch_emitted && clutch_val > 0.0 {
            self.last_sent_clutch = clutch_val;
            self.last_clutch_send_ms = now_ms;
            actions.insert(0, MtAction::SetClutch(clutch_val));
        }

        // 4. Mode / Range / Splitter toggle buttons.
        if (btn_edges & (1u32 << (ButtonRole::TransMode as u32))) != 0 {
            actions.push(MtAction::ToggleMode);
        }
        if (btn_edges & (1u32 << (ButtonRole::RangeToggle as u32))) != 0 {
            actions.push(MtAction::ToggleRange);
        }
        if (btn_edges & (1u32 << (ButtonRole::SplitterToggle as u32))) != 0 {
            actions.push(MtAction::ToggleSplitter);
        }

        actions
    }

    /// Pure release-rebound filter for the analog clutch pedal.
    ///
    /// After the pedal has been depressed (`>= CLUTCH_RELEASE_ARM_THRESHOLD`) and returns to rest
    /// (`<= 0.02`), suppresses mechanical end-stop rebounds (`< CLUTCH_REENGAGE_CONFIRM_THRESHOLD`)
    /// for `CLUTCH_RELEASE_DEBOUNCE_MS` (65 ms) and requires 2 consecutive ticks for any large
    /// spike (`>= 0.45`) during that window — blocking 1-frame release glitches 100% while still
    /// allowing deliberate rapid double-clutch presses.
    pub fn filter_clutch_release(&mut self, now_ms: u64, raw: f32) -> f32 {
        let v = if raw.is_finite() { raw.clamp(0.0, 1.0) } else { 0.0 };
        if self.clutch_released_at_ms != 0 {
            let elapsed = now_ms.saturating_sub(self.clutch_released_at_ms);
            if elapsed < CLUTCH_RELEASE_DEBOUNCE_MS {
                if v >= CLUTCH_REENGAGE_CONFIRM_THRESHOLD {
                    self.clutch_reengage_streak = self.clutch_reengage_streak.saturating_add(1);
                    if self.clutch_reengage_streak >= 2 {
                        self.clutch_released_at_ms = 0;
                        self.clutch_reengage_streak = 0;
                        self.clutch_armed_for_release = true;
                        return v;
                    }
                    return 0.0;
                }
                self.clutch_reengage_streak = 0;
                return 0.0;
            }
            self.clutch_released_at_ms = 0;
            self.clutch_reengage_streak = 0;
        }
        if v >= CLUTCH_RELEASE_ARM_THRESHOLD {
            self.clutch_armed_for_release = true;
            v
        } else if v <= 0.02 && self.clutch_armed_for_release {
            self.clutch_armed_for_release = false;
            self.clutch_released_at_ms = now_ms.max(1);
            self.clutch_reengage_streak = 0;
            0.0
        } else {
            v
        }
    }

    /// Executes one full live bridge tick against `viper-manual-transmission`.
    /// Independent of legacy `mt_shift_preset` so users who disabled legacy `INPUT_FRONTEND_*`
    /// presets still get full Direct MT Bridge support out of the box.
    pub fn tick(
        &mut self,
        g: &Game<'_>,
        now_ms: u64,
        driving: bool,
        direct_bridge_enabled: bool,
        has_clutch_bind: bool,
        has_h_shifter_bind: bool,
        out: &DrivingOutputs,
        btn_edges: u32,
    ) {
        if !direct_bridge_enabled {
            if self.last_sent_clutch > 0.0 && self.bridge_live {
                let _ = g.call_export(MT_MODULE, "set_clutch", &Args::new().with(0.0f32));
                self.last_sent_clutch = 0.0;
            }
            self.set_probe_result(false, false, now_ms);
            self.was_driving = false;
            return;
        }

        let live = self.probe_if_due(g, now_ms, false);
        if !live {
            self.was_driving = false;
            self.last_sent_clutch = 0.0;
            return;
        }

        let actions = self.plan_step(now_ms, driving, has_clutch_bind, has_h_shifter_bind, out, btn_edges);
        for act in actions {
            match act {
                MtAction::SetClutch(v) => {
                    if g.call_export(MT_MODULE, "set_clutch", &Args::new().with(v)).is_err() {
                        self.set_probe_result(false, false, now_ms);
                        break;
                    }
                }
                MtAction::ShiftUp => match g.call_export(MT_MODULE, "shift_up", &Args::new()) {
                    Ok(res) => {
                        let actual = res.int(0).unwrap_or(0) as i8;
                        let ok = res.bool(1).unwrap_or(false);
                        if ok {
                            self.confirmed_gear = Some(actual);
                        }
                        if self.shift_log_count < 12 {
                            self.shift_log_count += 1;
                            viper::log!(
                                "universal-wheel: mt bridge shift_up -> gear={actual} ok={ok}"
                            );
                        }
                    }
                    Err(_) => {
                        self.set_probe_result(false, false, now_ms);
                        break;
                    }
                },
                MtAction::ShiftDown => match g.call_export(MT_MODULE, "shift_down", &Args::new()) {
                    Ok(res) => {
                        let actual = res.int(0).unwrap_or(0) as i8;
                        let ok = res.bool(1).unwrap_or(false);
                        if ok {
                            self.confirmed_gear = Some(actual);
                        }
                        if self.shift_log_count < 12 {
                            self.shift_log_count += 1;
                            viper::log!(
                                "universal-wheel: mt bridge shift_down -> gear={actual} ok={ok}"
                            );
                        }
                    }
                    Err(_) => {
                        self.set_probe_result(false, false, now_ms);
                        break;
                    }
                },
                MtAction::SetGear(gear) => match g.call_export(MT_MODULE, "set_gear", &Args::new().with(gear as i64)) {
                    Ok(res) => {
                        let actual = res.int(0).unwrap_or(0) as i8;
                        let ok = res.bool(1).unwrap_or(false);
                        if ok || actual == gear {
                            self.h_gate_engaged = true;
                            self.confirmed_gear = Some(actual);
                        }
                        if self.shift_log_count < 12 {
                            self.shift_log_count += 1;
                            viper::log!(
                                "universal-wheel: mt bridge set_gear({gear}) -> gear={actual} ok={ok}"
                            );
                        }
                    }
                    Err(_) => {
                        self.set_probe_result(false, false, now_ms);
                        break;
                    }
                },
                MtAction::ToggleMode => {
                    if let Ok(res) = g.call_export(MT_MODULE, "toggle_mode", &Args::new()) {
                        if self.shift_log_count < 12 {
                            self.shift_log_count += 1;
                            viper::log!(
                                "universal-wheel: mt bridge toggle_mode -> {}",
                                res.str(0).unwrap_or("?")
                            );
                        }
                    }
                }
                MtAction::ToggleRange => {
                    let _ = g.call_export(MT_MODULE, "toggle_range", &Args::new());
                }
                MtAction::ToggleSplitter => {
                    let _ = g.call_export(MT_MODULE, "toggle_splitter", &Args::new());
                }
            }
        }
    }

    pub fn release_on_unload(&mut self, g: &Game<'_>) {
        if self.last_sent_clutch > 0.0 {
            let _ = g.call_export(MT_MODULE, "set_clutch", &Args::new().with(0.0f32));
            self.last_sent_clutch = 0.0;
        }
        MT_BRIDGE_LIVE.store(false, Release);
        MT_ENABLED.store(false, Release);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn out_with(clutch: Option<f32>, buttons: u32) -> DrivingOutputs {
        DrivingOutputs { steer: None, steer_physical: None, throttle: None, brake: None, clutch, handbrake: None, buttons }
    }

    #[test]
    fn clutch_dispatches_before_paddle_shift_and_zeroes_on_exit() {
        let mut st = MtBridgeState::new();
        let out = out_with(Some(0.82), 1 << (ButtonRole::ShiftUp as u32));
        let acts = st.plan_step(1000, true, true, false, &out, 1 << (ButtonRole::ShiftUp as u32));
        assert_eq!(acts, alloc::vec![MtAction::SetClutch(0.82), MtAction::ShiftUp]);

        // Steady clutch sends heartbeat after 80ms, no duplicate shift without rising edge.
        let acts2 = st.plan_step(1050, true, true, false, &out, 0);
        assert!(acts2.is_empty());
        let acts3 = st.plan_step(1090, true, true, false, &out, 0);
        assert_eq!(acts3, alloc::vec![MtAction::SetClutch(0.82)]);

        // Exiting driving sends SetClutch(0.0) once and resets cleanly.
        let acts4 = st.plan_step(1200, false, true, false, &out, 0);
        assert_eq!(acts4, alloc::vec![MtAction::SetClutch(0.0)]);
        let acts5 = st.plan_step(1250, false, true, false, &out, 0);
        assert!(acts5.is_empty());
    }

    #[test]
    fn h_shifter_transitions_debounce_neutral_and_retry_on_clutch() {
        let mut st = MtBridgeState::new();
        // Enter car in Neutral -> syncs cleanly, emits nothing.
        let neutral = out_with(Some(0.0), 0);
        assert!(st.plan_step(1000, true, true, true, &neutral, 0).is_empty());

        // Move stick into 1st gear WITHOUT clutch -> emits SetGear(1), remains unengaged if MT grinds.
        let g1 = out_with(Some(0.0), 1 << (ButtonRole::Gear1 as u32));
        assert_eq!(st.plan_step(1020, true, true, true, &g1, 0), alloc::vec![MtAction::SetGear(1)]);
        assert!(!st.h_gate_engaged);

        // Press clutch past 55% while stick still in 1st -> SetClutch FIRST, then auto-retry SetGear(1)!
        let g1_clutch = out_with(Some(0.75), 1 << (ButtonRole::Gear1 as u32));
        assert_eq!(
            st.plan_step(1080, true, true, true, &g1_clutch, 0),
            alloc::vec![MtAction::SetClutch(0.75), MtAction::SetGear(1)]
        );
        st.h_gate_engaged = true; // simulated MT ok=true

        // Pull stick out of 1st toward 2nd: brief 10 ms Neutral gap does NOT flicker Neutral,
        // direct entry into 2nd immediately refreshes SetClutch + emits SetGear(2)!
        let mid_neutral = out_with(Some(0.75), 0);
        assert!(st.plan_step(1100, true, true, true, &mid_neutral, 0).is_empty());
        let g2 = out_with(Some(0.75), 1 << (ButtonRole::Gear2 as u32));
        assert_eq!(
            st.plan_step(1110, true, true, true, &g2, 0),
            alloc::vec![MtAction::SetClutch(0.75), MtAction::SetGear(2)]
        );
        st.h_gate_engaged = true;

        // Pull stick to Neutral: at t=1200 (90 ms after last clutch send) clutch heartbeat fires
        // without flickering Neutral yet; leaving it in Neutral >= 16 ms (t=1220) emits SetGear(0)!
        assert_eq!(
            st.plan_step(1200, true, true, true, &mid_neutral, 0),
            alloc::vec![MtAction::SetClutch(0.75)]
        );
        assert_eq!(
            st.plan_step(1220, true, true, true, &mid_neutral, 0),
            alloc::vec![MtAction::SetClutch(0.75), MtAction::SetGear(0)]
        );

        // While H-shifter sits in Neutral, wheel paddles still work normally (with fresh clutch)!
        let pad_up = 1u32 << (ButtonRole::ShiftUp as u32);
        assert_eq!(
            st.plan_step(1260, true, true, true, &mid_neutral, pad_up),
            alloc::vec![MtAction::SetClutch(0.75), MtAction::ShiftUp]
        );
    }

    #[test]
    fn clutch_held_during_mt_cooldown_auto_retries_until_gear_engages() {
        let mut st = MtBridgeState::new();
        let neutral_clutch = out_with(Some(0.95), 0);
        // Enter car with clutch already pressed in Neutral.
        assert_eq!(
            st.plan_step(1000, true, true, true, &neutral_clutch, 0),
            alloc::vec![MtAction::SetClutch(0.95)]
        );

        // Slot into 3rd while clutch is ALREADY floored (> 0.45): initial SetGear(3) fires.
        let g3 = out_with(Some(0.95), 1 << (ButtonRole::Gear3 as u32));
        assert_eq!(
            st.plan_step(1020, true, true, true, &g3, 0),
            alloc::vec![MtAction::SetClutch(0.95), MtAction::SetGear(3)]
        );
        // Simulate MT rejecting the first attempt due to brief shift cooldown (`h_gate_engaged` stays false).
        assert!(!st.h_gate_engaged);

        // 20 ms later: still within 40 ms retry interval -> no spam.
        assert!(st.plan_step(1040, true, true, true, &g3, 0).is_empty());

        // 40 ms after initial attempt: clutch is STILL held steady at 0.95 -> automatically retries
        // SetGear(3) (with fresh SetClutch) without forcing the driver to pump the clutch!
        assert_eq!(
            st.plan_step(1060, true, true, true, &g3, 0),
            alloc::vec![MtAction::SetClutch(0.95), MtAction::SetGear(3)]
        );
        st.h_gate_engaged = true; // MT confirms gear=3 ok=true
        assert!(st.plan_step(1100, true, true, true, &g3, 0).is_empty());
    }

    #[test]
    fn mode_range_splitter_edges_dispatch_cleanly() {
        let mut st = MtBridgeState::new();
        let out = out_with(None, 0);
        let edges = (1u32 << (ButtonRole::TransMode as u32))
            | (1u32 << (ButtonRole::RangeToggle as u32))
            | (1u32 << (ButtonRole::SplitterToggle as u32));
        assert_eq!(
            st.plan_step(1000, true, false, false, &out, edges),
            alloc::vec![MtAction::ToggleMode, MtAction::ToggleRange, MtAction::ToggleSplitter]
        );
    }

    #[test]
    fn moza_r9_high_buttons_113_to_119_and_paddles_13_14_work_even_with_legacy_preset_off() {
        use crate::devices::{Backend, DeviceKey, InputDevice};
        use crate::mapping::{self, ButtonBind, Config, ShiftPreset};
        use alloc::string::String;

        let moza = DeviceKey { vid: 0x346E, pid: 0x0002, occ: 0 };
        let mut cfg = Config::default();
        cfg.enabled = true;
        cfg.mt_shift_preset = ShiftPreset::Off; // Legacy preset Off!
        assert!(cfg.mt_direct_bridge, "Direct MT Bridge must stay On independently of legacy preset");
        cfg.buttons[ButtonRole::ShiftDown as usize] = Some(ButtonBind { dev: moza, button: 13 });
        cfg.buttons[ButtonRole::ShiftUp as usize] = Some(ButtonBind { dev: moza, button: 14 });
        cfg.buttons[ButtonRole::GearReverse as usize] = Some(ButtonBind { dev: moza, button: 113 });
        cfg.buttons[ButtonRole::Gear1 as usize] = Some(ButtonBind { dev: moza, button: 114 });
        cfg.buttons[ButtonRole::Gear2 as usize] = Some(ButtonBind { dev: moza, button: 115 });
        cfg.buttons[ButtonRole::Gear6 as usize] = Some(ButtonBind { dev: moza, button: 119 });

        let dev = |pressed: Vec<u32>| {
            alloc::vec![InputDevice {
                key: moza,
                name: String::from("MOZA R9 Base"),
                backend: Backend::Hid,
                tag: String::from("vid_346e&pid_0002&mi_02"),
                axes: Vec::new(),
                button_count: 128,
                pressed,
                live: true,
                reports: 1,
                note: String::new(),
            }]
        };

        let mut st = MtBridgeState::new();
        // Start driving with H-shifter in Neutral -> then slot into 1st (btn 114) -> 2nd (115) -> R (113) -> paddle up (14)!
        let o0 = mapping::compute(&cfg, &dev(alloc::vec![]));
        assert!(st.plan_step(1000, true, false, true, &o0, 0).is_empty());

        let o1 = mapping::compute(&cfg, &dev(alloc::vec![114]));
        assert_eq!(st.plan_step(1020, true, false, true, &o1, o1.buttons & !o0.buttons), alloc::vec![MtAction::SetGear(1)]);

        let o2 = mapping::compute(&cfg, &dev(alloc::vec![115]));
        assert_eq!(st.plan_step(1040, true, false, true, &o2, o2.buttons & !o1.buttons), alloc::vec![MtAction::SetGear(2)]);

        let o6 = mapping::compute(&cfg, &dev(alloc::vec![119]));
        assert_eq!(st.plan_step(1060, true, false, true, &o6, o6.buttons & !o2.buttons), alloc::vec![MtAction::SetGear(6)]);

        let or = mapping::compute(&cfg, &dev(alloc::vec![113]));
        assert_eq!(st.plan_step(1080, true, false, true, &or, or.buttons & !o6.buttons), alloc::vec![MtAction::SetGear(-1)]);

        // Pull to Neutral + paddle Shift Up (btn 14) & Shift Down (btn 13).
        assert!(st.plan_step(1100, true, false, true, &o0, 0).is_empty());
        assert_eq!(st.plan_step(1130, true, false, true, &o0, 0), alloc::vec![MtAction::SetGear(0)]);

        let o_up = mapping::compute(&cfg, &dev(alloc::vec![14]));
        assert_eq!(st.plan_step(1150, true, false, true, &o_up, o_up.buttons), alloc::vec![MtAction::ShiftUp]);

        let o_dn = mapping::compute(&cfg, &dev(alloc::vec![13]));
        assert_eq!(st.plan_step(1170, true, false, true, &o_dn, o_dn.buttons), alloc::vec![MtAction::ShiftDown]);
    }

    #[test]
    fn clutch_release_suppresses_single_frame_spike_and_mechanical_rebound() {
        let mut st = MtBridgeState::new();
        let cl = |v: f32| DrivingOutputs { clutch: Some(v), ..DrivingOutputs::default() };

        // Floor clutch to shift -> emits SetClutch(1.0).
        assert_eq!(st.plan_step(1000, true, true, false, &cl(1.0), 0), alloc::vec![MtAction::SetClutch(1.0)]);
        // Release pedal to 0.0 -> emits SetClutch(0.0) and arms 65 ms release-rebound lockout.
        assert_eq!(st.plan_step(1050, true, true, false, &cl(0.0), 0), alloc::vec![MtAction::SetClutch(0.0)]);

        // 16 ms later: massive 1-frame 0.85 release spike -> 100% blocked!
        assert!(st.plan_step(1066, true, true, false, &cl(0.85), 0).is_empty());
        assert!(st.plan_step(1082, true, true, false, &cl(0.0), 0).is_empty());

        // Multi-tick mechanical spring-stop rebound (0.28 -> 0.22 -> 0.14) within 65 ms -> blocked!
        assert!(st.plan_step(1090, true, true, false, &cl(0.28), 0).is_empty());
        assert!(st.plan_step(1100, true, true, false, &cl(0.22), 0).is_empty());
        assert!(st.plan_step(1110, true, true, false, &cl(0.14), 0).is_empty());

        // After 65 ms window expires (1050 + 65 = 1115 ms), normal press engages immediately!
        assert_eq!(st.plan_step(1120, true, true, false, &cl(0.60), 0), alloc::vec![MtAction::SetClutch(0.60)]);

        // Release again, then perform a genuine deliberate rapid double-clutch (2 consecutive ticks >= 0.45):
        assert_eq!(st.plan_step(1200, true, true, false, &cl(0.0), 0), alloc::vec![MtAction::SetClutch(0.0)]);
        assert!(st.plan_step(1216, true, true, false, &cl(0.65), 0).is_empty()); // tick 1 held pending
        assert_eq!(st.plan_step(1232, true, true, false, &cl(0.80), 0), alloc::vec![MtAction::SetClutch(0.80)]); // tick 2 confirmed!
    }
}
