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

use crate::mapping::{ButtonRole, DrivingOutputs, ShiftPreset};

/// Exact Cargo package name registered on VIper's inter-mod bus by `mod-manual-transmission`.
pub const MT_MODULE: &str = "viper-manual-transmission";

/// Microswitch settling delay (ms) before reporting Neutral (`set_gear(0)`) after leaving an
/// H-pattern gate (prevents switch chatter flicker while shifting `1 -> N -> 2`).
pub const H_NEUTRAL_DEBOUNCE_MS: u64 = 25;
/// Analog clutch pedal threshold matching MT's `EXT_CLUTCH_SHIFT_THRESHOLD` (for synchromesh retry).
pub const CLUTCH_SHIFT_RETRY_THRESHOLD: f32 = 0.55;
/// Heartbeat resend interval (ms) while clutch pedal is held (> 0.0) so MT's 500 ms safety TTL
/// never expires while holding the pedal steady at a stoplight.
pub const CLUTCH_HEARTBEAT_MS: u64 = 150;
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

pub fn status_label(preset: ShiftPreset) -> &'static str {
    if preset == ShiftPreset::Off {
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
    pub prev_clutch_above_shift: bool,
    pub last_sent_clutch: f32,
    pub last_clutch_send_ms: u64,
    pub logged_connect: bool,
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
            prev_clutch_above_shift: false,
            last_sent_clutch: 0.0,
            last_clutch_send_ms: 0,
            logged_connect: false,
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
            self.prev_clutch_above_shift = false;
            return actions;
        }

        // 1. Analog clutch pedal FIRST so any shift in this tick sees the fresh pedal position.
        let clutch_val = if has_clutch_bind {
            out.clutch.unwrap_or(0.0).clamp(0.0, 1.0)
        } else {
            0.0
        };
        if has_clutch_bind {
            let delta = (clutch_val - self.last_sent_clutch).abs();
            let returned_to_zero = clutch_val == 0.0 && self.last_sent_clutch > 0.0;
            let heartbeat =
                clutch_val > 0.0 && now_ms.saturating_sub(self.last_clutch_send_ms) >= CLUTCH_HEARTBEAT_MS;
            if delta >= 0.01 || returned_to_zero || heartbeat {
                self.last_sent_clutch = clutch_val;
                self.last_clutch_send_ms = now_ms;
                actions.push(MtAction::SetClutch(clutch_val));
            }
        } else if self.last_sent_clutch > 0.0 {
            self.last_sent_clutch = 0.0;
            self.last_clutch_send_ms = now_ms;
            actions.push(MtAction::SetClutch(0.0));
        }

        let clutch_above_shift = clutch_val >= CLUTCH_SHIFT_RETRY_THRESHOLD;
        let clutch_just_crossed_shift = clutch_above_shift && !self.prev_clutch_above_shift;
        self.prev_clutch_above_shift = clutch_above_shift;

        // 2. H-pattern shifter gate state machine (only when at least one H-shifter gate is bound).
        let cur_h_gate = if has_h_shifter_bind { out.active_h_gear() } else { None };
        if !self.was_driving {
            self.was_driving = true;
            // Sync to physical shifter position on car entry so we never fire a surprise grind.
            self.last_h_gate = cur_h_gate;
            self.neutral_pending_since_ms = 0;
            self.h_gate_engaged = true;
        } else if has_h_shifter_bind {
            match (self.last_h_gate, cur_h_gate) {
                (prev, Some(g)) if prev != Some(g) => {
                    self.neutral_pending_since_ms = 0;
                    self.last_h_gate = Some(g);
                    self.h_gate_engaged = false;
                    actions.push(MtAction::SetGear(g));
                }
                (Some(_), None) => {
                    if self.neutral_pending_since_ms == 0 {
                        self.neutral_pending_since_ms = now_ms.max(1);
                    } else if now_ms.saturating_sub(self.neutral_pending_since_ms) >= H_NEUTRAL_DEBOUNCE_MS {
                        self.neutral_pending_since_ms = 0;
                        self.last_h_gate = None;
                        self.h_gate_engaged = true;
                        actions.push(MtAction::SetGear(0));
                    }
                }
                (Some(g), Some(cur)) if cur == g => {
                    self.neutral_pending_since_ms = 0;
                    // Synchromesh retry: stick was pushed into gate slightly before clutch crossed
                    // bite point; engage immediately the instant the clutch pedal goes down!
                    if !self.h_gate_engaged && clutch_just_crossed_shift {
                        actions.push(MtAction::SetGear(g));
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
        } else if dn && !up {
            actions.push(MtAction::ShiftDown);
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

    /// Executes one full live bridge tick against `viper-manual-transmission`.
    pub fn tick(
        &mut self,
        g: &Game<'_>,
        now_ms: u64,
        driving: bool,
        preset: ShiftPreset,
        has_clutch_bind: bool,
        has_h_shifter_bind: bool,
        out: &DrivingOutputs,
        btn_edges: u32,
    ) {
        if preset == ShiftPreset::Off {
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
                MtAction::ShiftUp => {
                    if g.call_export(MT_MODULE, "shift_up", &Args::new()).is_err() {
                        self.set_probe_result(false, false, now_ms);
                        break;
                    }
                }
                MtAction::ShiftDown => {
                    if g.call_export(MT_MODULE, "shift_down", &Args::new()).is_err() {
                        self.set_probe_result(false, false, now_ms);
                        break;
                    }
                }
                MtAction::SetGear(gear) => match g.call_export(MT_MODULE, "set_gear", &Args::new().with(gear as i64)) {
                    Ok(res) => {
                        let actual = res.int(0).unwrap_or(0) as i8;
                        let ok = res.bool(1).unwrap_or(false);
                        if ok || actual == gear {
                            self.h_gate_engaged = true;
                        }
                    }
                    Err(_) => {
                        self.set_probe_result(false, false, now_ms);
                        break;
                    }
                },
                MtAction::ToggleMode => {
                    let _ = g.call_export(MT_MODULE, "toggle_mode", &Args::new());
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
        DrivingOutputs { steer: None, throttle: None, brake: None, clutch, handbrake: None, buttons }
    }

    #[test]
    fn clutch_dispatches_before_paddle_shift_and_zeroes_on_exit() {
        let mut st = MtBridgeState::new();
        let out = out_with(Some(0.82), 1 << (ButtonRole::ShiftUp as u32));
        let acts = st.plan_step(1000, true, true, false, &out, 1 << (ButtonRole::ShiftUp as u32));
        assert_eq!(acts, alloc::vec![MtAction::SetClutch(0.82), MtAction::ShiftUp]);

        // Steady clutch sends heartbeat after 150ms, no duplicate shift without rising edge.
        let acts2 = st.plan_step(1050, true, true, false, &out, 0);
        assert!(acts2.is_empty());
        let acts3 = st.plan_step(1160, true, true, false, &out, 0);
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

        // Pull stick out of 1st toward 2nd: brief 15 ms Neutral gap does NOT flicker Neutral,
        // direct entry into 2nd immediately emits SetGear(2)!
        let mid_neutral = out_with(Some(0.75), 0);
        assert!(st.plan_step(1100, true, true, true, &mid_neutral, 0).is_empty());
        let g2 = out_with(Some(0.75), 1 << (ButtonRole::Gear2 as u32));
        assert_eq!(st.plan_step(1115, true, true, true, &g2, 0), alloc::vec![MtAction::SetGear(2)]);
        st.h_gate_engaged = true;

        // Pull stick to Neutral and leave it there >= 25 ms -> emits SetGear(0) (plus 150ms clutch heartbeat at t=1230)!
        assert!(st.plan_step(1200, true, true, true, &mid_neutral, 0).is_empty());
        assert_eq!(
            st.plan_step(1230, true, true, true, &mid_neutral, 0),
            alloc::vec![MtAction::SetClutch(0.75), MtAction::SetGear(0)]
        );

        // While H-shifter sits in Neutral, wheel paddles still work normally!
        let pad_up = 1u32 << (ButtonRole::ShiftUp as u32);
        assert_eq!(st.plan_step(1260, true, true, true, &mid_neutral, pad_up), alloc::vec![MtAction::ShiftUp]);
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
}
