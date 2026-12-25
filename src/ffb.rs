//! Universal DirectInput8 Force Feedback (`dinput8.dll` dynamically loaded via PEB/`LoadLibraryW`,
//! zero static PE imports) for Moza, Fanatec, Logitech, Thrustmaster, Simagic, and any DirectInput
//! PID force-feedback wheelbase.
//!
//! Architecture:
//! - Pure `no_std` physics-driven FFB force synthesizer (`FfbEngine::step`) combining:
//!   1. Speed-sensitive self-aligning centering torque (soft-saturated pneumatic trail feel).
//!   2. Lateral-velocity / slip drift counter-steer pull (naturally steers into oversteer).
//!   3. Procedural steering-velocity damper (suppresses Direct Drive hands-off oscillation).
//!   4. Road-surface / curb / off-road suspension rumble oscillation.
//!   5. Collision & hard-landing delta-V transient impact jolts.
//!   6. Interactive `Test FFB Pulse` waveform for in-menu verification.
//! - Single continuously updated `GUID_ConstantForce` effect on the device's FFB actuator axis
//!   (`DIJOFS_X` or discovered `DIDOI_FFACTUATOR` axis) — the universally supported DirectInput8
//!   effect across Moza Pit House, Fanatec, Logitech G HUB/LGS, Thrustmaster, and Simagic.
//! - Ironclad safety zeroing: immediately zeros (`lMagnitude = 0`) and calls `Stop()` whenever
//!   not driving, when any menu is open, when FFB is disabled, or on unload.

#![cfg_attr(not(all(target_os = "windows", target_arch = "x86_64")), allow(dead_code))]

use alloc::format;
use alloc::string::String;
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, Ordering::*};

use crate::devices::DeviceKey;
use crate::mapping::Config;

/// Maximum DirectInput8 constant-force magnitude (`DI_FFNOMINALMAX`).
pub const DI_FFNOMINALMAX: i32 = 10_000;
/// Duration of the in-menu `Test FFB Pulse` waveform (milliseconds).
pub const TEST_PULSE_MS: u64 = 900;

/// Gear shift FFB event kind transmitted in [`Telemetry::shift_kind`].
pub const SHIFT_NONE: u8 = 0;
pub const SHIFT_UP: u8 = 1;
pub const SHIFT_DOWN: u8 = 2;

/// Live vehicle telemetry sampled on the game thread and consumed by the background FFB loop.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Telemetry {
    /// True only while driving a land vehicle or boat with no menu open.
    pub driving: bool,
    /// True when driving a boat (lighter water resistance, gentle wave texture).
    pub is_boat: bool,
    /// Total vehicle speed (m/s).
    pub speed_ms: f32,
    /// Signed forward velocity along vehicle forward basis (m/s).
    pub fwd_speed_ms: f32,
    /// Signed lateral velocity along vehicle right basis (m/s; positive = sliding right).
    pub lat_speed_ms: f32,
    /// Signed vertical velocity (m/s).
    pub vert_speed_ms: f32,
    /// Change in forward velocity since previous telemetry sample (m/s).
    pub dv_fwd: f32,
    /// Change in lateral velocity since previous telemetry sample (m/s).
    pub dv_lat: f32,
    /// Change in vertical velocity since previous telemetry sample (m/s).
    pub dv_vert: f32,
    /// Frame-to-frame vehicle roll tilt delta `(up - prev_up) · right` (curb/sidewalk climb cue).
    pub d_roll: f32,
    /// Frame-to-frame vehicle pitch tilt delta `(up - prev_up) · fwd` (bump/curb nose kick cue).
    pub d_pitch: f32,
    /// True when RAGE `ENTITY::HAS_ENTITY_COLLIDED_WITH_ANYTHING` reports contact this tick.
    pub collided: bool,
    /// True when vehicle appears airborne / unloaded off ground.
    pub airborne: bool,
    /// True when the vehicle's engine is actively running (`VEHICLE::GET_IS_VEHICLE_ENGINE_RUNNING`).
    pub engine_running: bool,
    /// Normalized engine RPM (`0.0..=1.0`, `1.0` = redline) for Engine FFB & High-RPM vibration.
    pub rpm_norm: f32,
    /// Latest confirmed gear shift kind (`SHIFT_NONE`, `SHIFT_UP`, `SHIFT_DOWN`).
    pub shift_kind: u8,
    /// Monotonic counter incremented ONLY on genuine confirmed gear transitions.
    pub shift_seq: u32,
    /// Monotonic counter incremented on each fresh game-thread telemetry sample.
    pub seq: u32,
}

/// FFB configuration slice extracted from [`Config`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FfbSettings {
    pub enabled: bool,
    pub strength_pct: u8,
    pub centering_pct: u8,
    pub center_boost_pct: u16,
    pub rumble_pct: u8,
    pub impact_pct: u16,
    pub engine_pct: u8,
    pub rpm_vib_pct: u8,
    pub shift_enabled: bool,
    pub shift_pct: u8,
    pub invert: bool,
}

impl FfbSettings {
    pub fn from_config(cfg: &Config) -> Self {
        Self {
            enabled: cfg.ffb_enabled,
            strength_pct: cfg.ffb_strength_pct.min(100),
            centering_pct: cfg.ffb_centering_pct.min(100),
            center_boost_pct: cfg.ffb_center_boost_pct.min(200),
            rumble_pct: cfg.ffb_rumble_pct.min(100),
            impact_pct: cfg.ffb_impact_pct.min(200),
            engine_pct: cfg.ffb_engine_pct.min(100),
            rpm_vib_pct: cfg.ffb_rpm_vib_pct.min(100),
            shift_enabled: cfg.ffb_shift_enabled,
            shift_pct: cfg.ffb_shift_pct.min(100),
            invert: cfg.ffb_invert,
        }
    }
}

/// Breakdown of one FFB physics step (for diagnostics & unit tests).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FfbOutput {
    /// Final clamped DirectInput magnitude in `[-10_000, +10_000]`.
    pub magnitude: i32,
    /// Normalized force before master gain / clamping.
    pub centering: f32,
    pub counter_steer: f32,
    pub damper: f32,
    pub rumble: f32,
    pub impact: f32,
    pub engine_ffb: f32,
    pub rpm_vib: f32,
    pub shift_ffb: f32,
    /// True if effect should be running; false if effect should be zeroed & stopped.
    pub active: bool,
}

/// Stateful pure-Rust FFB synthesizer (runs on the background worker thread at up to 250 Hz).
pub struct FfbEngine {
    prev_wheel: f32,
    wheel_vel: f32,
    rumble_phase: f32,
    rumble_env: f32,
    engine_phase: f32,
    rpm_phase: f32,
    impact_amp: f32,
    impact_sign: f32,
    impact_elapsed_s: f32,
    impact_decay_rate: f32,
    impact_alt: bool,
    curb_amp: f32,
    curb_sign: f32,
    curb_elapsed_s: f32,
    curb_alt: bool,
    last_shift_seq: u32,
    shift_amp: f32,
    shift_elapsed_s: f32,
    shift_dur_s: f32,
    shift_freq_hz: f32,
    shift_decay_rate: f32,
    shift_sign: f32,
    shift_alt: bool,
    last_telem_seq: u32,
    smoothed_force: f32,
    test_pulse_remaining_s: f32,
    test_pulse_elapsed_s: f32,
}

impl Default for FfbEngine {
    fn default() -> Self {
        Self::new()
    }
}

impl FfbEngine {
    pub const fn new() -> Self {
        Self {
            prev_wheel: 0.0,
            wheel_vel: 0.0,
            rumble_phase: 0.0,
            rumble_env: 0.0,
            engine_phase: 0.0,
            rpm_phase: 0.0,
            impact_amp: 0.0,
            impact_sign: 1.0,
            impact_elapsed_s: 10.0,
            impact_decay_rate: 12.0,
            impact_alt: false,
            curb_amp: 0.0,
            curb_sign: 1.0,
            curb_elapsed_s: 10.0,
            curb_alt: false,
            last_shift_seq: 0,
            shift_amp: 0.0,
            shift_elapsed_s: 10.0,
            shift_dur_s: 0.05,
            shift_freq_hz: 22.0,
            shift_decay_rate: 30.0,
            shift_sign: 1.0,
            shift_alt: false,
            last_telem_seq: 0,
            smoothed_force: 0.0,
            test_pulse_remaining_s: 0.0,
            test_pulse_elapsed_s: 0.0,
        }
    }

    pub fn reset(&mut self) {
        self.wheel_vel = 0.0;
        self.rumble_env = 0.0;
        self.impact_amp = 0.0;
        self.impact_elapsed_s = 10.0;
        self.curb_amp = 0.0;
        self.curb_elapsed_s = 10.0;
        self.shift_amp = 0.0;
        self.shift_elapsed_s = 10.0;
        self.smoothed_force = 0.0;
    }

    pub fn trigger_test_pulse(&mut self) {
        self.test_pulse_remaining_s = TEST_PULSE_MS as f32 / 1000.0;
        self.test_pulse_elapsed_s = 0.0;
    }

    pub fn test_pulse_active(&self) -> bool {
        self.test_pulse_remaining_s > 0.0
    }

    /// Computes one FFB step given current settings, telemetry, physical wheel position
    /// (`-1.0..=+1.0`, `0.0` if unbound), and elapsed step `dt_s` (seconds).
    pub fn step(
        &mut self,
        cfg: FfbSettings,
        telem: &Telemetry,
        wheel_pos: f32,
        dt_s: f32,
    ) -> FfbOutput {
        let dt = if dt_s.is_finite() { dt_s.clamp(0.001, 0.1) } else { 0.016 };
        let wheel = if wheel_pos.is_finite() { wheel_pos.clamp(-1.0, 1.0) } else { 0.0 };

        // Track smoothed steering angular velocity for DD anti-oscillation damping.
        let raw_vel = (wheel - self.prev_wheel) / dt;
        self.prev_wheel = wheel;
        let vel_alpha = (dt * 24.0).clamp(0.05, 0.6);
        self.wheel_vel += (raw_vel.clamp(-12.0, 12.0) - self.wheel_vel) * vel_alpha;

        let master = (cfg.strength_pct as f32 / 100.0).clamp(0.0, 1.0);

        // In-menu Test FFB Pulse runs even when not driving (so users can verify FFB in the menu).
        if self.test_pulse_remaining_s > 0.0 {
            self.test_pulse_elapsed_s += dt;
            self.test_pulse_remaining_s = (self.test_pulse_remaining_s - dt).max(0.0);
            if !cfg.enabled || master <= 0.001 {
                self.test_pulse_remaining_s = 0.0;
                return FfbOutput::default();
            }
            let t = self.test_pulse_elapsed_s;
            let dur = TEST_PULSE_MS as f32 / 1000.0;
            // Clean 1-cycle sine envelope: gentle pull left -> smooth reversal right -> fade to 0.
            let env = sin_f32((t / dur).clamp(0.0, 1.0) * core::f32::consts::PI);
            let wave = sin_f32((t / dur) * 2.0 * core::f32::consts::PI);
            let mut f = wave * env * 0.48 * master.max(0.25);
            if cfg.invert {
                f = -f;
            }
            let mag = force_to_di(f);
            return FfbOutput {
                magnitude: mag,
                centering: f,
                active: self.test_pulse_remaining_s > 0.0 || mag != 0,
                ..FfbOutput::default()
            };
        }

        // Hard safety gate: never output force when disabled, zero strength, or not actively driving.
        if !cfg.enabled || master <= 0.001 || !telem.driving {
            self.last_shift_seq = telem.shift_seq;
            self.reset();
            return FfbOutput::default();
        }

        let speed = if telem.speed_ms.is_finite() { telem.speed_ms.max(0.0) } else { 0.0 };
        let fwd = if telem.fwd_speed_ms.is_finite() { telem.fwd_speed_ms } else { 0.0 };
        let lat = if telem.lat_speed_ms.is_finite() { telem.lat_speed_ms } else { 0.0 };
        let vert = if telem.vert_speed_ms.is_finite() { telem.vert_speed_ms } else { 0.0 };

        // Process fresh game-thread telemetry for impact detection, curb/sidewalk jolts & rumble.
        if telem.seq != self.last_telem_seq {
            self.last_telem_seq = telem.seq;
            let dv_f = if telem.dv_fwd.is_finite() { telem.dv_fwd } else { 0.0 };
            let dv_l = if telem.dv_lat.is_finite() { telem.dv_lat } else { 0.0 };
            let dv_v = if telem.dv_vert.is_finite() { telem.dv_vert } else { 0.0 };
            let d_roll = if telem.d_roll.is_finite() { telem.d_roll } else { 0.0 };
            let d_pitch = if telem.d_pitch.is_finite() { telem.d_pitch } else { 0.0 };

            let horiz_dv = sqrt_f32(dv_f * dv_f + dv_l * dv_l);
            let vert_dv = dv_v.abs();
            let roll_jerk = d_roll.abs();
            let pitch_jerk = d_pitch.abs();

            // Suspension / curb / off-road bump activity (ignoring tiny noise & standstill).
            // Allow hard landing compression (`dv_v > 1.2`) to excite rumble even on a bounce tick.
            if speed > 1.2 || dv_v > 1.2 {
                let bump_energy = ((vert_dv - 0.25).max(0.0) * 0.65
                    + (roll_jerk - 0.012).max(0.0) * 6.0
                    + (vert.abs() - 0.55).max(0.0) * 0.14)
                    .clamp(0.0, 1.0);
                self.rumble_env = self.rumble_env.max(bump_energy);
            }

            // 1. Collision / Crash & Hard Landing Impulse (directional 60-140 ms decaying wheel kick).
            //    Combines sudden horizontal/vertical velocity deltas with RAGE's
            //    `HAS_ENTITY_COLLIDED_WITH_ANYTHING` flag (never false-triggers on standstill).
            let horiz_impact = if horiz_dv > 1.6 {
                ((horiz_dv - 1.35) / 7.5).clamp(0.0, 1.0)
            } else {
                0.0
            };
            // Upward vertical delta-V (`dv_v > 1.6 m/s`) catches jump/drop landings cleanly even
            // if the vehicle rebounds momentarily (`airborne` still true on that tick).
            let landing_impact = if dv_v > 1.6 && (speed > 1.0 || dv_v > 2.2) {
                ((dv_v - 1.35) / 5.5).clamp(0.0, 0.95)
            } else if vert_dv > 3.0 {
                ((vert_dv - 2.8) / 8.5).clamp(0.0, 0.90)
            } else {
                0.0
            };
            let dv_impact = horiz_impact.max(landing_impact);
            let contact_impact = if telem.collided
                && (horiz_dv > 1.2 || (speed > 1.2 && (horiz_dv > 0.70 || vert_dv > 0.55 || speed > 3.0)))
            {
                (0.22 + ((horiz_dv.max(vert_dv) - 0.45).max(0.0) / 5.5)).clamp(0.22, 1.0)
            } else {
                0.0
            };
            let impact_sev = dv_impact.max(contact_impact);
            if impact_sev > 0.02 && (impact_sev >= self.impact_amp * 0.45 || self.impact_elapsed_s > 0.06) {
                self.impact_amp = impact_sev;
                self.impact_elapsed_s = 0.0;
                // Faster decay (~70 ms) on light taps, heavier ring (~135 ms) on major crashes.
                self.impact_decay_rate = 16.5 - 6.5 * impact_sev;
                if dv_l.abs() > 0.35 {
                    self.impact_sign = if dv_l >= 0.0 { 1.0 } else { -1.0 };
                } else if roll_jerk > 0.012 {
                    self.impact_sign = if d_roll >= 0.0 { 1.0 } else { -1.0 };
                } else {
                    self.impact_alt = !self.impact_alt;
                    self.impact_sign = if self.impact_alt { 1.0 } else { -1.0 };
                }
            }

            // 2. Curb / Sidewalk / Off-Road Bump Jolt (crisp 40-80 ms speed-scaled pulse).
            //    Strictly gated on `speed > 1.2 m/s` so standing still NEVER jitters!
            if speed > 1.2 && !telem.airborne && !telem.is_boat {
                let v_sev = ((vert_dv - 0.42) / 2.2).clamp(0.0, 1.0);
                let r_sev = ((roll_jerk - 0.016) / 0.065).clamp(0.0, 0.85);
                let p_sev = ((pitch_jerk - 0.022) / 0.085).clamp(0.0, 0.75);
                let raw_curb = v_sev.max(r_sev).max(p_sev);
                if raw_curb > 0.02 {
                    let spd_scale = ((speed - 1.2) / 4.5).clamp(0.25, 1.0);
                    let curb_sev = (raw_curb * spd_scale).clamp(0.0, 0.85);
                    if curb_sev >= self.curb_amp * 0.45 || self.curb_elapsed_s > 0.045 {
                        self.curb_amp = curb_sev;
                        self.curb_elapsed_s = 0.0;
                        if roll_jerk > 0.008 {
                            self.curb_sign = if d_roll >= 0.0 { 1.0 } else { -1.0 };
                        } else if dv_l.abs() > 0.25 {
                            self.curb_sign = if dv_l >= 0.0 { 1.0 } else { -1.0 };
                        } else {
                            self.curb_alt = !self.curb_alt;
                            self.curb_sign = if self.curb_alt { 1.0 } else { -1.0 };
                        }
                    }
                }
            }
        }

        // 3. Confirmed Gear Shift Tactile Impulse (48 ms sharp upshift / 65 ms softer downshift).
        if telem.shift_seq != self.last_shift_seq {
            self.last_shift_seq = telem.shift_seq;
            if cfg.shift_enabled && cfg.shift_pct > 0 && telem.engine_running && !telem.is_boat {
                match telem.shift_kind {
                    SHIFT_UP => {
                        self.shift_alt = !self.shift_alt;
                        self.shift_sign = if self.shift_alt { 1.0 } else { -1.0 };
                        self.shift_amp = 0.36;
                        self.shift_dur_s = 0.048;
                        self.shift_freq_hz = 22.0;
                        self.shift_decay_rate = 30.0;
                        self.shift_elapsed_s = 0.0;
                    }
                    SHIFT_DOWN => {
                        self.shift_alt = !self.shift_alt;
                        self.shift_sign = if self.shift_alt { 1.0 } else { -1.0 };
                        self.shift_amp = 0.25;
                        self.shift_dur_s = 0.065;
                        self.shift_freq_hz = 16.0;
                        self.shift_decay_rate = 22.0;
                        self.shift_elapsed_s = 0.0;
                    }
                    _ => {}
                }
            }
        }

        let center_gain = cfg.centering_pct as f32 / 100.0;
        let center_boost = (cfg.center_boost_pct as f32 / 100.0).clamp(0.0, 2.0);
        let rumble_gain = cfg.rumble_pct as f32 / 100.0;
        let impact_gain = (cfg.impact_pct as f32 / 100.0).clamp(0.0, 2.0);
        let air_scale = if telem.airborne { 0.08 } else { 1.0 };
        let boat_scale = if telem.is_boat { 0.55 } else { 1.0 };

        // 1. Speed-sensitive Self-Aligning & Centering Torque (+ optional FFB Center Boost).
        //    Pulls opposite `wheel` (`-wheel`) with soft pneumatic-trail saturation.
        //    When `center_boost == 0.0`, this reduces identically to the baseline centering curve.
        let trail_slope = 1.45 + center_boost * 1.1;
        let boost_gain = 1.0 + center_boost * 0.75;
        let centering = if center_gain <= 0.001 {
            0.0
        } else if speed < 0.6 {
            if center_boost > 0.0 {
                let trail = soft_sat(wheel * trail_slope);
                (-trail * (0.12 * center_boost) * center_gain * air_scale * boat_scale)
                    .clamp(-0.95, 0.95)
            } else {
                0.0
            }
        } else {
            let speed_ramp = if fwd >= 0.0 {
                // Smooth rise up to 14 m/s (~50 km/h), mild highway weight growth up to 1.22x.
                let base = (fwd / 14.0).clamp(0.0, 1.0);
                let hi = ((fwd - 14.0).max(0.0) / 36.0).clamp(0.0, 0.22);
                base + hi
            } else {
                // Gentle reverse centering so backing up doesn't snap.
                ((-fwd) / 10.0).clamp(0.0, 1.0) * 0.35
            };
            let eff_ramp = if center_boost > 0.0 {
                speed_ramp + (0.28 * center_boost) * (1.0 - speed_ramp.min(1.0))
            } else {
                speed_ramp
            };
            let trail = soft_sat(wheel * trail_slope);
            (-trail * eff_ramp * 0.62 * boost_gain * center_gain * air_scale * boat_scale)
                .clamp(-0.95, 0.95)
        };

        // 2. Lateral G / Drift Counter-Steer Pull.
        //    When the car slides laterally (`lat > 0` sliding right), aligning torque pulls the
        //    front wheels toward the velocity vector (counter-steer into the slide).
        let counter_steer = if speed > 3.0 && !telem.airborne && !telem.is_boat {
            let slip = (lat / speed.max(5.0)).clamp(-1.0, 1.0);
            let spd_w = ((speed - 3.0) / 12.0).clamp(0.0, 1.0);
            (soft_sat(slip * 1.8) * spd_w * 0.50 * center_gain).clamp(-0.55, 0.55)
        } else {
            0.0
        };

        // 3. Procedural Steering Velocity Damper (prevents DD oscillation, gives light static tire feel).
        //    Scales gently with `center_boost` so high recentering boost stays rock-steady on DD bases.
        let damp_k = (if speed < 0.8 { 0.05 } else { 0.10 + (speed / 30.0).clamp(0.0, 0.08) })
            + 0.045 * center_boost;
        let damp_lim = if center_boost > 0.0 { 0.32 } else { 0.25 };
        let damper = (-self.wheel_vel * damp_k * (0.4 + 0.6 * center_gain)).clamp(-damp_lim, damp_lim);

        // 4. Road Surface / Off-Road / Curb Rumble.
        //    Includes subtle loaded-tire scrub texture under cornering load so road grain stays
        //    tactile even while holding steady self-aligning torque in a turn.
        let base_steering_torque = (centering + counter_steer).abs();
        self.rumble_env *= exp_neg_f32(dt * 6.5);
        let rumble = if speed > 1.0 && !telem.airborne && rumble_gain > 0.0 {
            let freq_hz = if telem.is_boat {
                6.0 + (speed * 0.25).min(8.0)
            } else {
                12.0 + (speed * 0.65).min(24.0)
            };
            self.rumble_phase += dt * freq_hz * 2.0 * core::f32::consts::PI;
            if self.rumble_phase > 628.3185 {
                self.rumble_phase -= 628.3185;
            }
            let wave = sin_f32(self.rumble_phase) * 0.68 + sin_f32(self.rumble_phase * 2.31) * 0.32;
            let spd_tex = (speed / 25.0).clamp(0.0, 1.0) * 0.045;
            let load_tex = if telem.is_boat {
                0.0
            } else {
                base_steering_torque.min(0.8) * (speed / 20.0).clamp(0.0, 1.0) * 0.045
            };
            let bump_tex = self.rumble_env * 0.34;
            let amp = (spd_tex + load_tex + bump_tex).min(0.42) * rumble_gain;
            wave * amp
        } else {
            0.0
        };

        // 5. Collision & Curb / Sidewalk Impact Jolts (scaled by `Impact / Curb FFB` 0%..200%).
        let crash_force = if self.impact_amp > 0.005 && impact_gain > 0.0 {
            let t = self.impact_elapsed_s;
            self.impact_elapsed_s += dt;
            let decay = exp_neg_f32(t * self.impact_decay_rate);
            if decay < 0.02 || t > 0.22 {
                self.impact_amp = 0.0;
                0.0
            } else {
                // 11 Hz damped mechanical wheel kick starting right at peak (`cos(0) = 1.0`).
                let osc = cos_f32(t * 11.0 * 2.0 * core::f32::consts::PI);
                self.impact_sign * self.impact_amp * decay * osc * 0.78 * impact_gain
            }
        } else {
            0.0
        };
        let curb_force = if self.curb_amp > 0.005 && impact_gain > 0.0 && speed > 1.0 {
            let t = self.curb_elapsed_s;
            self.curb_elapsed_s += dt;
            let decay = exp_neg_f32(t * 28.0);
            if decay < 0.03 || t > 0.12 {
                self.curb_amp = 0.0;
                0.0
            } else {
                // Crisp 40-80 ms 18 Hz sidewalk/curb tug pulse.
                let osc = cos_f32(t * 18.0 * 2.0 * core::f32::consts::PI);
                self.curb_sign * self.curb_amp * decay * osc * 0.46 * impact_gain
            }
        } else {
            if speed <= 1.0 {
                self.curb_amp = 0.0;
            }
            0.0
        };
        let impact = (crash_force + curb_force).clamp(-0.95, 0.95);

        // 6. Opt-in Full-Range Engine RPM Harmonic FFB (GTA V MT / sim-racing pattern).
        //    Synthesizes a subtle fundamental + 2nd-harmonic firing oscillation whose frequency
        //    scales smoothly from idle (~15 Hz) up to redline (~52 Hz), gated strictly to
        //    in-vehicle + engine running, and gently damped under high steering torque so it
        //    never fights self-aligning centering or drift counter-steer.
        let engine_gain = (cfg.engine_pct as f32 / 100.0).clamp(0.0, 1.0);
        let rpm_n = if telem.rpm_norm.is_finite() { telem.rpm_norm.clamp(0.0, 1.0) } else { 0.0 };
        let engine_ffb = if engine_gain > 0.0 && telem.engine_running && rpm_n > 0.01 {
            let rpm_span = ((rpm_n - 0.10) / 0.90).clamp(0.0, 1.0);
            let freq_hz = 15.0 + rpm_span * 37.0; // ~15 Hz idle -> ~52 Hz redline
            self.engine_phase += dt * freq_hz * 2.0 * core::f32::consts::PI;
            if self.engine_phase > 628.3185 {
                self.engine_phase -= 628.3185;
            }
            let wave = sin_f32(self.engine_phase) * 0.72 + sin_f32(self.engine_phase * 2.0) * 0.28;
            let torque_duck = 1.0 - (base_steering_torque * 0.65).clamp(0.0, 0.55);
            let amp = (0.28 + 0.72 * rpm_span) * 0.14 * engine_gain * torque_duck;
            (wave * amp).clamp(-0.16, 0.16)
        } else {
            0.0
        };

        // 7. Opt-in High-RPM / Redline Engine Harmonic Vibration (silent when parked, engine off, or <= 78% RPM).
        let rpm_gain = (cfg.rpm_vib_pct as f32 / 100.0).clamp(0.0, 1.0);
        let rpm_vib = if rpm_gain > 0.0 && telem.engine_running && speed > 1.0 && rpm_n > 0.78 {
            let over = ((rpm_n - 0.78) / 0.22).clamp(0.0, 1.0);
            let freq_hz = 32.0 + over * 20.0; // 32 Hz -> 52 Hz crisp redline buzz
            self.rpm_phase += dt * freq_hz * 2.0 * core::f32::consts::PI;
            if self.rpm_phase > 628.3185 {
                self.rpm_phase -= 628.3185;
            }
            let wave = sin_f32(self.rpm_phase) * 0.75 + sin_f32(self.rpm_phase * 2.0) * 0.25;
            // Progressive ramp (smooth entry at 78%, crisp redline warning at 100%).
            let amp = (0.25 * over + 0.75 * over * over) * 0.18 * rpm_gain;
            (wave * amp).clamp(-0.20, 0.20)
        } else {
            0.0
        };

        // 8. Gear Shift FFB Tactile Impulse (crisp zero-bias biphasic kick that layers cleanly
        //    on top of driving FFB without pulling steering off-line).
        let shift_gain = if cfg.shift_enabled {
            (cfg.shift_pct as f32 / 100.0).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let shift_ffb = if self.shift_amp > 0.005 && shift_gain > 0.0 && telem.engine_running && !telem.is_boat {
            let t = self.shift_elapsed_s + dt * 0.5;
            self.shift_elapsed_s += dt;
            if self.shift_elapsed_s > self.shift_dur_s + 0.008 {
                self.shift_amp = 0.0;
                0.0
            } else {
                let decay = exp_neg_f32(t * self.shift_decay_rate);
                let wave = sin_f32(t * self.shift_freq_hz * 2.0 * core::f32::consts::PI);
                (self.shift_sign * self.shift_amp * decay * wave * shift_gain).clamp(-0.45, 0.45)
            }
        } else {
            if !cfg.shift_enabled || shift_gain <= 0.0 {
                self.shift_amp = 0.0;
            }
            0.0
        };

        // Sim-racing headroom-preserving FFB mixer:
        // 1. Smooth steady-state base steering torque (`centering + counter_steer + damper`), then
        //    soft-knee compress it into `[-0.62, +0.62]` (100% linear below 0.36). This guarantees
        //    at least 38% unclipped motor headroom even at full lock, high speed, drift, and 200%
        //    Center Boost so road texture, curbs, landings, and crashes NEVER get clipped flat.
        // 2. Momentarily yield steady base torque (up to 45%) when strong dynamic transients hit
        //    (simulating real front-tire unload on curbs/landings/crashes and preventing DD
        //    perceptual masking or same-direction saturation).
        // 3. Apply a final soft-knee output limiter (`0.82..1.00`) before master scaling so even
        //    extreme simultaneous full-lock + crash events retain crisp modulation.
        let base = centering + counter_steer + damper;
        let smooth_alpha = (dt * 35.0).clamp(0.12, 0.75);
        self.smoothed_force += (base - self.smoothed_force) * smooth_alpha;

        let base_limited = soft_knee_limit(self.smoothed_force, 0.36, 0.62);
        let transient_priority = (impact.abs() + rumble.abs() * 0.65).clamp(0.0, 1.0);
        let base_yield = 1.0 - (transient_priority * 0.45).clamp(0.0, 0.45);
        let effective_base = base_limited * base_yield;

        let dynamic_effects = rumble + impact + engine_ffb + rpm_vib + shift_ffb;
        let mixed = effective_base + dynamic_effects;
        let mut total = soft_knee_limit(mixed, 0.82, 1.0) * master;
        if !total.is_finite() {
            total = 0.0;
        }
        if cfg.invert {
            total = -total;
        }
        let mag = force_to_di(total);

        FfbOutput {
            magnitude: mag,
            centering,
            counter_steer,
            damper,
            rumble,
            impact,
            engine_ffb,
            rpm_vib,
            shift_ffb,
            active: true,
        }
    }
}

/// Converts normalized force (`-1.0..=+1.0`) into DirectInput `DICONSTANTFORCE::lMagnitude`
/// strictly clamped to `[-10_000, +10_000]` (NaN/Inf -> `0`).
pub fn force_to_di(force: f32) -> i32 {
    if !force.is_finite() {
        return 0;
    }
    let scaled = (force.clamp(-1.0, 1.0) * DI_FFNOMINALMAX as f32) as i32;
    scaled.clamp(-DI_FFNOMINALMAX, DI_FFNOMINALMAX)
}

/// Soft saturation curve `x / sqrt(1 + x^2)` in `(-1, +1)` (no `std` required).
fn soft_sat(x: f32) -> f32 {
    if !x.is_finite() {
        return 0.0;
    }
    x / sqrt_f32(1.0 + x * x)
}

/// C1-continuous odd soft-knee limiter: 1:1 linear for `|x| <= knee`, then smoothly compresses
/// toward `±ceiling` without a brick-wall clip.
fn soft_knee_limit(x: f32, knee: f32, ceiling: f32) -> f32 {
    if !x.is_finite() {
        return 0.0;
    }
    let ax = x.abs();
    if ax <= knee {
        return x;
    }
    let span = (ceiling - knee).max(0.001);
    let excess = (ax - knee) / span;
    let compressed = knee + span * soft_sat(excess);
    if x < 0.0 {
        -compressed
    } else {
        compressed
    }
}

fn sqrt_f32(x: f32) -> f32 {
    if !(x > 0.0) {
        return 0.0;
    }
    let mut g = f32::from_bits((x.to_bits() >> 1) + 0x1fc0_0000);
    for _ in 0..4 {
        g = 0.5 * (g + x / g);
    }
    g
}

fn exp_neg_f32(x: f32) -> f32 {
    if !x.is_finite() || x <= 0.0 {
        return 1.0;
    }
    if x >= 20.0 {
        return 0.0;
    }
    // Padé / range-reduced `e^-x = (e^(-x/16))^16` for high accuracy across `0..20`.
    let y = -x / 16.0;
    let p = 1.0 + y * (1.0 + y * (0.5 + y * (0.166_666_67 + y * 0.041_666_668)));
    let p2 = p * p;
    let p4 = p2 * p2;
    let p8 = p4 * p4;
    (p8 * p8).clamp(0.0, 1.0)
}

fn sin_f32(mut x: f32) -> f32 {
    if !x.is_finite() {
        return 0.0;
    }
    const PI: f32 = core::f32::consts::PI;
    const TWO_PI: f32 = 2.0 * PI;
    let k = (x / TWO_PI) as i32;
    x -= (k as f32) * TWO_PI;
    if x > PI {
        x -= TWO_PI;
    } else if x < -PI {
        x += TWO_PI;
    }
    // Bhaskara/cubic-quintic approximation accurate to <0.001 across [-pi, pi].
    let sign = if x < 0.0 { -1.0 } else { 1.0 };
    let ax = if x < 0.0 { -x } else { x };
    let ax = if ax > PI * 0.5 { PI - ax } else { ax };
    let x2 = ax * ax;
    let s = ax * (1.0 - x2 * (0.166_666_67 - x2 * (0.008_333_334 - x2 * 0.000_198_412_7)));
    sign * s
}

fn cos_f32(x: f32) -> f32 {
    sin_f32(x + core::f32::consts::FRAC_PI_2)
}

// ---------------------------------------------------------------------------
// Thread-safe bridge between game thread (telemetry/menu) and worker thread (DirectInput8)
// ---------------------------------------------------------------------------

static TEST_PULSE_REQ: AtomicBool = AtomicBool::new(false);
static FFB_RESCAN_REQ: AtomicBool = AtomicBool::new(false);
static LAST_MAG: AtomicI32 = AtomicI32::new(0);
static LAST_ACTIVE: AtomicBool = AtomicBool::new(false);
static UPDATE_COUNT: AtomicU32 = AtomicU32::new(0);
static LAST_STATUS_LEN: AtomicU32 = AtomicU32::new(0);
static LAST_STATUS_LOCK: AtomicBool = AtomicBool::new(false);
static mut LAST_STATUS_BUF: [u8; 96] = [0u8; 96];

/// Requests a safe 0.9 s FFB test pulse on the background worker thread.
pub fn request_test_pulse() {
    TEST_PULSE_REQ.store(true, Release);
}

/// Requests DirectInput8 FFB device re-enumeration on the background worker thread.
pub fn request_rescan() {
    FFB_RESCAN_REQ.store(true, Release);
}

pub fn take_test_pulse_req() -> bool {
    TEST_PULSE_REQ.swap(false, AcqRel)
}

pub fn take_rescan_req() -> bool {
    FFB_RESCAN_REQ.swap(false, AcqRel)
}

#[allow(dead_code)]
pub fn last_magnitude() -> i32 {
    LAST_MAG.load(Relaxed)
}

#[allow(dead_code)]
pub fn last_active() -> bool {
    LAST_ACTIVE.load(Relaxed)
}

#[allow(dead_code)]
pub fn update_count() -> u32 {
    UPDATE_COUNT.load(Relaxed)
}

fn set_status_text(s: &str) {
    for _ in 0..64 {
        if !LAST_STATUS_LOCK.swap(true, Acquire) {
            let bytes = s.as_bytes();
            let n = bytes.len().min(96);
            unsafe {
                LAST_STATUS_BUF[..n].copy_from_slice(&bytes[..n]);
            }
            LAST_STATUS_LEN.store(n as u32, Release);
            LAST_STATUS_LOCK.store(false, Release);
            return;
        }
        core::hint::spin_loop();
    }
}

pub fn status_text() -> String {
    for _ in 0..64 {
        if !LAST_STATUS_LOCK.swap(true, Acquire) {
            let n = (LAST_STATUS_LEN.load(Acquire) as usize).min(96);
            let s = unsafe {
                core::str::from_utf8(&LAST_STATUS_BUF[..n])
                    .unwrap_or("Standby")
                    .into()
            };
            LAST_STATUS_LOCK.store(false, Release);
            return s;
        }
        core::hint::spin_loop();
    }
    String::from("Standby")
}

/// Concise status string for the in-game menu & diagnostic log.
pub fn status_summary() -> String {
    let base = status_text();
    let mag = LAST_MAG.load(Relaxed);
    let pct = (mag as f32 / DI_FFNOMINALMAX as f32 * 100.0) as i32;
    if base.is_empty() {
        String::from("Standby")
    } else if LAST_ACTIVE.load(Relaxed) {
        format!("{base} ({pct:+}%)")
    } else {
        base
    }
}

/// Formats a diagnostic line for `Log Full Device & Axis Snapshot`.
pub fn diagnostic_line(cfg: &Config) -> String {
    format!(
        "universal-wheel: ffb status=\"{}\" enabled={} str={}% ctr={}% boost={}% rmb={}% imp={}% eng={}% rpm={}% shift={}/{}% inv={} mag={} updates={}",
        status_text(),
        cfg.ffb_enabled,
        cfg.ffb_strength_pct,
        cfg.ffb_centering_pct,
        cfg.ffb_center_boost_pct,
        cfg.ffb_rumble_pct,
        cfg.ffb_impact_pct,
        cfg.ffb_engine_pct,
        cfg.ffb_rpm_vib_pct,
        cfg.ffb_shift_enabled,
        cfg.ffb_shift_pct,
        cfg.ffb_invert,
        LAST_MAG.load(Relaxed),
        UPDATE_COUNT.load(Relaxed),
    )
}

// ---------------------------------------------------------------------------
// DirectInput8 FFB Backend (Windows x86_64, zero static imports via PEB/LoadLibraryW)
// ---------------------------------------------------------------------------

#[cfg(all(target_os = "windows", target_arch = "x86_64"))]
mod dinput {
    use super::*;
    use alloc::vec::Vec;
    use core::ffi::c_void;
    use core::mem::size_of;
    use core::ptr;
    use viper::host::{find_export, find_module, resolve_proc};

    #[repr(C)]
    #[derive(Clone, Copy, PartialEq, Eq)]
    struct Guid {
        data1: u32,
        data2: u16,
        data3: u16,
        data4: [u8; 8],
    }

    // Verified against Windows SDK `dinput.h` / `winapi-0.3.9/src/um/dinput.rs`.
    const IID_IDIRECTINPUT8W: Guid = Guid {
        data1: 0xBF79_8031,
        data2: 0x483A,
        data3: 0x4DA2,
        data4: [0xAA, 0x99, 0x5D, 0x64, 0xED, 0x36, 0x97, 0x00],
    };
    const GUID_CONSTANT_FORCE: Guid = Guid {
        data1: 0x1354_1C20,
        data2: 0x8E33,
        data3: 0x11D0,
        data4: [0x9A, 0xD0, 0x00, 0xA0, 0xC9, 0xA0, 0x6E, 0x35],
    };
    static GUID_X_AXIS: Guid = Guid {
        data1: 0xA36D_02E0,
        data2: 0xC9F3,
        data3: 0x11CF,
        data4: [0xBF, 0xC7, 0x44, 0x45, 0x53, 0x54, 0x00, 0x00],
    };
    static GUID_Y_AXIS: Guid = Guid {
        data1: 0xA36D_02E1,
        data2: 0xC9F3,
        data3: 0x11CF,
        data4: [0xBF, 0xC7, 0x44, 0x45, 0x53, 0x54, 0x00, 0x00],
    };
    static GUID_Z_AXIS: Guid = Guid {
        data1: 0xA36D_02E2,
        data2: 0xC9F3,
        data3: 0x11CF,
        data4: [0xBF, 0xC7, 0x44, 0x45, 0x53, 0x54, 0x00, 0x00],
    };
    static GUID_RX_AXIS: Guid = Guid {
        data1: 0xA36D_02F4,
        data2: 0xC9F3,
        data3: 0x11CF,
        data4: [0xBF, 0xC7, 0x44, 0x45, 0x53, 0x54, 0x00, 0x00],
    };
    static GUID_RY_AXIS: Guid = Guid {
        data1: 0xA36D_02F5,
        data2: 0xC9F3,
        data3: 0x11CF,
        data4: [0xBF, 0xC7, 0x44, 0x45, 0x53, 0x54, 0x00, 0x00],
    };
    static GUID_RZ_AXIS: Guid = Guid {
        data1: 0xA36D_02E3,
        data2: 0xC9F3,
        data3: 0x11CF,
        data4: [0xBF, 0xC7, 0x44, 0x45, 0x53, 0x54, 0x00, 0x00],
    };
    static GUID_SLIDER: Guid = Guid {
        data1: 0xA36D_02E4,
        data2: 0xC9F3,
        data3: 0x11CF,
        data4: [0xBF, 0xC7, 0x44, 0x45, 0x53, 0x54, 0x00, 0x00],
    };

    const DIRECTINPUT_VERSION: u32 = 0x0800;
    const DI8DEVCLASS_GAMECTRL: u32 = 4;
    const DIEDFL_ATTACHEDONLY: u32 = 0x0000_0001;
    const DIEDFL_FORCEFEEDBACK: u32 = 0x0000_0100;
    const DIENUM_CONTINUE: i32 = 1;

    const DISCL_EXCLUSIVE: u32 = 0x0000_0001;
    const DISCL_NONEXCLUSIVE: u32 = 0x0000_0002;
    const DISCL_FOREGROUND: u32 = 0x0000_0004;
    const DISCL_BACKGROUND: u32 = 0x0000_0008;

    const DIDF_ABSAXIS: u32 = 0x0000_0001;
    const DIDFT_AXIS: u32 = 0x0000_0003;
    const DIDFT_ANYINSTANCE: u32 = 0x00FF_FF00;
    const DIDFT_FFACTUATOR: u32 = 0x0100_0000;
    const DIDFT_OPTIONAL: u32 = 0x8000_0000;
    const DIDOI_FFACTUATOR: u32 = 0x0000_0001;

    const DIPH_DEVICE: u32 = 0;
    const DIPROP_FFGAIN: *const c_void = 7usize as *const c_void;
    const DIPROP_AUTOCENTER: *const c_void = 9usize as *const c_void;
    const DIPROPAUTOCENTER_OFF: u32 = 0;

    const DISFFC_RESET: u32 = 0x0000_0001;
    const DISFFC_STOPALL: u32 = 0x0000_0002;
    const DISFFC_SETACTUATORSON: u32 = 0x0000_0010;

    const DIEFF_OBJECTOFFSETS: u32 = 0x0000_0002;
    const DIEFF_CARTESIAN: u32 = 0x0000_0010;
    const DIEB_NOTRIGGER: u32 = 0xFFFF_FFFF;
    const INFINITE: u32 = 0xFFFF_FFFF;
    const DIEP_TYPESPECIFICPARAMS: u32 = 0x0000_0100;
    const DIEP_NORESTART: u32 = 0x4000_0000;

    const DIERR_INPUTLOST: i32 = 0x8007_001Eu32 as i32;
    const DIERR_NOTACQUIRED: i32 = 0x8007_000Cu32 as i32;

    #[repr(C)]
    struct DiDeviceInstanceW {
        dw_size: u32,
        guid_instance: Guid,
        guid_product: Guid,
        dw_dev_type: u32,
        tsz_instance_name: [u16; 260],
        tsz_product_name: [u16; 260],
        guid_ff_driver: Guid,
        w_usage_page: u16,
        w_usage: u16,
    }

    #[repr(C)]
    struct DiDeviceObjectInstanceW {
        dw_size: u32,
        guid_type: Guid,
        dw_ofs: u32,
        dw_type: u32,
        dw_flags: u32,
        tsz_name: [u16; 260],
        dw_ff_max_force: u32,
        dw_ff_force_resolution: u32,
        w_collection_number: u16,
        w_designator_index: u16,
        w_usage_page: u16,
        w_usage: u16,
        dw_dimension: u32,
        w_exponent: u16,
        w_report_id: u16,
    }

    #[repr(C)]
    struct DiObjectDataFormat {
        pguid: *const Guid,
        dw_ofs: u32,
        dw_type: u32,
        dw_flags: u32,
    }
    unsafe impl Sync for DiObjectDataFormat {}

    #[repr(C)]
    struct DiDataFormat {
        dw_size: u32,
        dw_obj_size: u32,
        dw_flags: u32,
        dw_data_size: u32,
        dw_num_objs: u32,
        rgodf: *const DiObjectDataFormat,
    }
    unsafe impl Sync for DiDataFormat {}

    #[repr(C)]
    struct DiPropHeader {
        dw_size: u32,
        dw_header_size: u32,
        dw_obj: u32,
        dw_how: u32,
    }

    #[repr(C)]
    struct DiPropDword {
        diph: DiPropHeader,
        dw_data: u32,
    }

    #[repr(C)]
    struct DiConstantForce {
        l_magnitude: i32,
    }

    #[repr(C)]
    struct DiEffect {
        dw_size: u32,
        dw_flags: u32,
        dw_duration: u32,
        dw_sample_period: u32,
        dw_gain: u32,
        dw_trigger_button: u32,
        dw_trigger_repeat_interval: u32,
        c_axes: u32,
        rgdw_axes: *mut u32,
        rgl_direction: *mut i32,
        lp_envelope: *mut c_void,
        cb_type_specific_params: u32,
        lpv_type_specific_params: *mut c_void,
        dw_start_delay: u32,
    }

    const OPT_AXIS: u32 = DIDFT_OPTIONAL | DIDFT_AXIS | DIDFT_ANYINSTANCE;

    // Minimal `DIJOYSTATE`-compatible data format (`dwDataSize = 80`, `DIJOFS_X = 0`) so any
    // DirectInput8 wheelbase accepts `SetDataFormat` without linking `dinput8.lib`.
    static JOY_OBJS: [DiObjectDataFormat; 8] = [
        DiObjectDataFormat { pguid: &GUID_X_AXIS, dw_ofs: 0, dw_type: OPT_AXIS, dw_flags: 0 },
        DiObjectDataFormat { pguid: &GUID_Y_AXIS, dw_ofs: 4, dw_type: OPT_AXIS, dw_flags: 0 },
        DiObjectDataFormat { pguid: &GUID_Z_AXIS, dw_ofs: 8, dw_type: OPT_AXIS, dw_flags: 0 },
        DiObjectDataFormat { pguid: &GUID_RX_AXIS, dw_ofs: 12, dw_type: OPT_AXIS, dw_flags: 0 },
        DiObjectDataFormat { pguid: &GUID_RY_AXIS, dw_ofs: 16, dw_type: OPT_AXIS, dw_flags: 0 },
        DiObjectDataFormat { pguid: &GUID_RZ_AXIS, dw_ofs: 20, dw_type: OPT_AXIS, dw_flags: 0 },
        DiObjectDataFormat { pguid: &GUID_SLIDER, dw_ofs: 24, dw_type: OPT_AXIS, dw_flags: 0 },
        DiObjectDataFormat { pguid: &GUID_SLIDER, dw_ofs: 28, dw_type: OPT_AXIS, dw_flags: 0 },
    ];

    static JOY_FORMAT: DiDataFormat = DiDataFormat {
        dw_size: size_of::<DiDataFormat>() as u32,
        dw_obj_size: size_of::<DiObjectDataFormat>() as u32,
        dw_flags: DIDF_ABSAXIS,
        dw_data_size: 80, // sizeof(DIJOYSTATE)
        dw_num_objs: JOY_OBJS.len() as u32,
        rgodf: JOY_OBJS.as_ptr(),
    };

    type LoadLibraryW = unsafe extern "system" fn(*const u16) -> *const u8;
    type GetModuleHandleW = unsafe extern "system" fn(*const u16) -> *mut c_void;
    type GetCurrentProcessId = unsafe extern "system" fn() -> u32;
    type GetForegroundWindow = unsafe extern "system" fn() -> *mut c_void;
    type GetDesktopWindow = unsafe extern "system" fn() -> *mut c_void;
    type GetWindowThreadProcessId = unsafe extern "system" fn(*mut c_void, *mut u32) -> u32;
    type IsWindowVisible = unsafe extern "system" fn(*mut c_void) -> i32;
    type EnumWindowsProc = unsafe extern "system" fn(*mut c_void, isize) -> i32;
    type EnumWindows = unsafe extern "system" fn(EnumWindowsProc, isize) -> i32;
    type GetTickCount64 = unsafe extern "system" fn() -> u64;

    type DirectInput8CreateFn = unsafe extern "system" fn(
        *mut c_void,
        u32,
        *const Guid,
        *mut *mut c_void,
        *mut c_void,
    ) -> i32;

    type EnumDevicesCb = unsafe extern "system" fn(*const DiDeviceInstanceW, *mut c_void) -> i32;
    type EnumObjectsCb =
        unsafe extern "system" fn(*const DiDeviceObjectInstanceW, *mut c_void) -> i32;

    // COM vtable helpers (indices verified directly against Microsoft SDK `dinput.h`).
    unsafe fn vtbl_fn(obj: *mut c_void, index: usize) -> *const c_void {
        let vtbl = *(obj as *const *const *const c_void);
        *vtbl.add(index)
    }

    unsafe fn com_release(obj: *mut c_void) {
        if !obj.is_null() {
            let f: unsafe extern "system" fn(*mut c_void) -> u32 =
                core::mem::transmute(vtbl_fn(obj, 2));
            f(obj);
        }
    }

    unsafe fn di8_create_device(
        di: *mut c_void,
        guid: *const Guid,
        out: *mut *mut c_void,
    ) -> i32 {
        let f: unsafe extern "system" fn(
            *mut c_void,
            *const Guid,
            *mut *mut c_void,
            *mut c_void,
        ) -> i32 = core::mem::transmute(vtbl_fn(di, 3));
        f(di, guid, out, ptr::null_mut())
    }

    unsafe fn di8_enum_devices(
        di: *mut c_void,
        dev_type: u32,
        cb: EnumDevicesCb,
        ctx: *mut c_void,
        flags: u32,
    ) -> i32 {
        let f: unsafe extern "system" fn(
            *mut c_void,
            u32,
            EnumDevicesCb,
            *mut c_void,
            u32,
        ) -> i32 = core::mem::transmute(vtbl_fn(di, 4));
        f(di, dev_type, cb, ctx, flags)
    }

    unsafe fn dev_enum_objects(
        dev: *mut c_void,
        cb: EnumObjectsCb,
        ctx: *mut c_void,
        flags: u32,
    ) -> i32 {
        let f: unsafe extern "system" fn(
            *mut c_void,
            EnumObjectsCb,
            *mut c_void,
            u32,
        ) -> i32 = core::mem::transmute(vtbl_fn(dev, 4));
        f(dev, cb, ctx, flags)
    }

    unsafe fn dev_set_property(
        dev: *mut c_void,
        prop: *const c_void,
        hdr: *const DiPropHeader,
    ) -> i32 {
        let f: unsafe extern "system" fn(*mut c_void, *const c_void, *const DiPropHeader) -> i32 =
            core::mem::transmute(vtbl_fn(dev, 6));
        f(dev, prop, hdr)
    }

    unsafe fn dev_acquire(dev: *mut c_void) -> i32 {
        let f: unsafe extern "system" fn(*mut c_void) -> i32 =
            core::mem::transmute(vtbl_fn(dev, 7));
        f(dev)
    }

    unsafe fn dev_unacquire(dev: *mut c_void) -> i32 {
        let f: unsafe extern "system" fn(*mut c_void) -> i32 =
            core::mem::transmute(vtbl_fn(dev, 8));
        f(dev)
    }

    unsafe fn dev_set_data_format(dev: *mut c_void, fmt: *const DiDataFormat) -> i32 {
        let f: unsafe extern "system" fn(*mut c_void, *const DiDataFormat) -> i32 =
            core::mem::transmute(vtbl_fn(dev, 11));
        f(dev, fmt)
    }

    unsafe fn dev_set_coop_level(dev: *mut c_void, hwnd: *mut c_void, flags: u32) -> i32 {
        let f: unsafe extern "system" fn(*mut c_void, *mut c_void, u32) -> i32 =
            core::mem::transmute(vtbl_fn(dev, 13));
        f(dev, hwnd, flags)
    }

    unsafe fn dev_create_effect(
        dev: *mut c_void,
        guid: *const Guid,
        eff: *const DiEffect,
        out: *mut *mut c_void,
    ) -> i32 {
        let f: unsafe extern "system" fn(
            *mut c_void,
            *const Guid,
            *const DiEffect,
            *mut *mut c_void,
            *mut c_void,
        ) -> i32 = core::mem::transmute(vtbl_fn(dev, 18));
        f(dev, guid, eff, out, ptr::null_mut())
    }

    unsafe fn dev_send_ff_cmd(dev: *mut c_void, flags: u32) -> i32 {
        let f: unsafe extern "system" fn(*mut c_void, u32) -> i32 =
            core::mem::transmute(vtbl_fn(dev, 22));
        f(dev, flags)
    }

    unsafe fn eff_set_params(eff: *mut c_void, params: *const DiEffect, flags: u32) -> i32 {
        let f: unsafe extern "system" fn(*mut c_void, *const DiEffect, u32) -> i32 =
            core::mem::transmute(vtbl_fn(eff, 6));
        f(eff, params, flags)
    }

    unsafe fn eff_start(eff: *mut c_void, iterations: u32, flags: u32) -> i32 {
        let f: unsafe extern "system" fn(*mut c_void, u32, u32) -> i32 =
            core::mem::transmute(vtbl_fn(eff, 7));
        f(eff, iterations, flags)
    }

    unsafe fn eff_stop(eff: *mut c_void) -> i32 {
        let f: unsafe extern "system" fn(*mut c_void) -> i32 =
            core::mem::transmute(vtbl_fn(eff, 8));
        f(eff)
    }

    fn utf16_to_ascii(buf: &[u16]) -> String {
        let end = buf.iter().position(|&c| c == 0).unwrap_or(buf.len());
        let mut s = String::new();
        for &ch in &buf[..end] {
            if (0x20..=0x7E).contains(&ch) {
                s.push(ch as u8 as char);
            }
        }
        let trimmed = s.trim();
        if trimmed.is_empty() {
            String::from("FFB Wheel")
        } else {
            String::from(trimmed)
        }
    }

    struct EnumCandidate {
        guid_instance: Guid,
        vid: u16,
        pid: u16,
        name: String,
    }

    unsafe extern "system" fn enum_devices_cb(
        inst: *const DiDeviceInstanceW,
        ctx: *mut c_void,
    ) -> i32 {
        if inst.is_null() || ctx.is_null() {
            return DIENUM_CONTINUE;
        }
        let list = &mut *(ctx as *mut Vec<EnumCandidate>);
        let di = &*inst;
        let vid = (di.guid_product.data1 & 0xFFFF) as u16;
        let pid = ((di.guid_product.data1 >> 16) & 0xFFFF) as u16;
        list.push(EnumCandidate {
            guid_instance: di.guid_instance,
            vid,
            pid,
            name: utf16_to_ascii(&di.tsz_product_name),
        });
        DIENUM_CONTINUE
    }

    struct AxisSearch {
        found_any: bool,
        best_ofs: u32,
    }

    unsafe extern "system" fn enum_objects_cb(
        obj: *const DiDeviceObjectInstanceW,
        ctx: *mut c_void,
    ) -> i32 {
        if obj.is_null() || ctx.is_null() {
            return DIENUM_CONTINUE;
        }
        let st = &mut *(ctx as *mut AxisSearch);
        let o = &*obj;
        let is_ff = (o.dw_flags & DIDOI_FFACTUATOR) != 0 || (o.dw_type & DIDFT_FFACTUATOR) != 0;
        if is_ff && (!st.found_any || o.dw_ofs == 0) {
            st.found_any = true;
            st.best_ofs = o.dw_ofs;
        }
        DIENUM_CONTINUE
    }

    unsafe fn kernel(name: &str) -> Option<*const c_void> {
        resolve_proc("kernelbase.dll", name).or_else(|| resolve_proc("kernel32.dll", name))
    }

    unsafe fn load_dll(name: &str) -> Option<*const u8> {
        if let Some(m) = find_module(name) {
            return Some(m);
        }
        let load: LoadLibraryW = core::mem::transmute(kernel("LoadLibraryW")?);
        let mut wide: Vec<u16> = name.encode_utf16().collect();
        wide.push(0);
        let m = load(wide.as_ptr());
        (!m.is_null()).then_some(m)
    }

    struct FindHwndCtx {
        pid: u32,
        is_visible: Option<IsWindowVisible>,
        get_pid: GetWindowThreadProcessId,
        found: *mut c_void,
    }

    unsafe extern "system" fn enum_windows_cb(hwnd: *mut c_void, lparam: isize) -> i32 {
        let ctx = &mut *(lparam as *mut FindHwndCtx);
        let mut wpid = 0u32;
        (ctx.get_pid)(hwnd, &mut wpid);
        if wpid == ctx.pid {
            let vis = ctx.is_visible.map(|f| f(hwnd) != 0).unwrap_or(true);
            if vis {
                ctx.found = hwnd;
                return 0; // stop
            }
        }
        1 // continue
    }

    unsafe fn find_game_hwnd() -> *mut c_void {
        let Some(u32_mod) = load_dll("user32.dll") else {
            return ptr::null_mut();
        };
        let pid = kernel("GetCurrentProcessId")
            .map(|p| {
                let f: GetCurrentProcessId = core::mem::transmute(p);
                f()
            })
            .unwrap_or(0);
        let get_pid: Option<GetWindowThreadProcessId> =
            find_export(u32_mod, "GetWindowThreadProcessId").map(|p| core::mem::transmute(p));

        if let (Some(fg_ptr), Some(gp)) = (find_export(u32_mod, "GetForegroundWindow"), get_pid) {
            let get_fg: GetForegroundWindow = core::mem::transmute(fg_ptr);
            let fg = get_fg();
            if !fg.is_null() {
                let mut fpid = 0u32;
                gp(fg, &mut fpid);
                if fpid == pid {
                    return fg;
                }
            }
        }

        if let (Some(ew_ptr), Some(gp)) = (find_export(u32_mod, "EnumWindows"), get_pid) {
            let enum_win: EnumWindows = core::mem::transmute(ew_ptr);
            let is_vis: Option<IsWindowVisible> =
                find_export(u32_mod, "IsWindowVisible").map(|p| core::mem::transmute(p));
            let mut ctx = FindHwndCtx { pid, is_visible: is_vis, get_pid: gp, found: ptr::null_mut() };
            enum_win(enum_windows_cb, &mut ctx as *mut _ as isize);
            if !ctx.found.is_null() {
                return ctx.found;
            }
        }

        if let Some(desk_ptr) = find_export(u32_mod, "GetDesktopWindow") {
            let desk: GetDesktopWindow = core::mem::transmute(desk_ptr);
            return desk();
        }
        ptr::null_mut()
    }

    pub fn now_ms() -> u64 {
        unsafe {
            kernel("GetTickCount64")
                .map(|p| {
                    let f: GetTickCount64 = core::mem::transmute(p);
                    f()
                })
                .unwrap_or(0)
        }
    }

    pub struct DirectInputFfb {
        di: *mut c_void,
        dev: *mut c_void,
        eff: *mut c_void,
        axis_ofs: u32,
        target_vid_pid: Option<(u16, u16)>,
        effect_running: bool,
        last_sent_mag: i32,
        last_send_ms: u64,
        last_probe_ms: u64,
        init_logged: bool,
        name: String,
    }

    impl DirectInputFfb {
        pub fn new() -> Self {
            set_status_text("Standby");
            Self {
                di: ptr::null_mut(),
                dev: ptr::null_mut(),
                eff: ptr::null_mut(),
                axis_ofs: 0,
                target_vid_pid: None,
                effect_running: false,
                last_sent_mag: 0,
                last_send_ms: 0,
                last_probe_ms: 0,
                init_logged: false,
                name: String::new(),
            }
        }

        pub fn close(&mut self) {
            unsafe {
                if !self.eff.is_null() {
                    let _ = self.write_constant_force_raw(0);
                    let _ = eff_stop(self.eff);
                    com_release(self.eff);
                    self.eff = ptr::null_mut();
                }
                if !self.dev.is_null() {
                    let _ = dev_send_ff_cmd(self.dev, DISFFC_STOPALL);
                    let _ = dev_unacquire(self.dev);
                    com_release(self.dev);
                    self.dev = ptr::null_mut();
                }
                if !self.di.is_null() {
                    com_release(self.di);
                    self.di = ptr::null_mut();
                }
            }
            self.effect_running = false;
            self.last_sent_mag = 0;
            LAST_MAG.store(0, Relaxed);
            LAST_ACTIVE.store(false, Relaxed);
        }

        fn ensure_opened(&mut self, preferred: Option<(u16, u16)>, force_rescan: bool) {
            if !force_rescan && !self.eff.is_null() && self.target_vid_pid == preferred {
                return;
            }
            let now = now_ms();
            if !force_rescan
                && self.eff.is_null()
                && self.init_logged
                && now.saturating_sub(self.last_probe_ms) < 3000
            {
                return;
            }
            self.last_probe_ms = now;
            self.close();
            self.target_vid_pid = preferred;

            unsafe {
                let Some(di_mod) = load_dll("dinput8.dll") else {
                    set_status_text("dinput8 unavailable");
                    if !self.init_logged {
                        self.init_logged = true;
                        viper::log!("universal-wheel: ffb dinput8.dll not available");
                    }
                    return;
                };
                let Some(create_ptr) = find_export(di_mod, "DirectInput8Create") else {
                    set_status_text("dinput8 export missing");
                    return;
                };
                let create_di: DirectInput8CreateFn = core::mem::transmute(create_ptr);
                let hinst = kernel("GetModuleHandleW")
                    .map(|p| {
                        let f: GetModuleHandleW = core::mem::transmute(p);
                        f(ptr::null())
                    })
                    .unwrap_or(ptr::null_mut());

                let mut di: *mut c_void = ptr::null_mut();
                let hr = create_di(hinst, DIRECTINPUT_VERSION, &IID_IDIRECTINPUT8W, &mut di, ptr::null_mut());
                if hr < 0 || di.is_null() {
                    set_status_text("DirectInput8 init failed");
                    if !self.init_logged {
                        self.init_logged = true;
                        viper::log!("universal-wheel: ffb DirectInput8Create failed hr=0x{:08x}", hr as u32);
                    }
                    return;
                }
                self.di = di;

                let mut cands: Vec<EnumCandidate> = Vec::new();
                let _ = di8_enum_devices(
                    di,
                    DI8DEVCLASS_GAMECTRL,
                    enum_devices_cb,
                    &mut cands as *mut _ as *mut c_void,
                    DIEDFL_ATTACHEDONLY | DIEDFL_FORCEFEEDBACK,
                );
                if cands.is_empty() {
                    set_status_text("No FFB wheel found");
                    if !self.init_logged || force_rescan {
                        self.init_logged = true;
                        viper::log!("universal-wheel: ffb no DirectInput8 force-feedback wheel detected");
                    }
                    self.close();
                    return;
                }

                // Prefer the device matching the bound steering axis VID/PID; else first FFB wheel.
                let chosen = preferred
                    .and_then(|(v, p)| cands.iter().find(|c| c.vid == v && c.pid == p))
                    .unwrap_or(&cands[0]);

                let mut dev: *mut c_void = ptr::null_mut();
                let hr = di8_create_device(di, &chosen.guid_instance, &mut dev);
                if hr < 0 || dev.is_null() {
                    set_status_text("FFB open failed");
                    viper::log!(
                        "universal-wheel: ffb CreateDevice failed for {} ({:04x}:{:04x}) hr=0x{:08x}",
                        chosen.name,
                        chosen.vid,
                        chosen.pid,
                        hr as u32
                    );
                    self.close();
                    return;
                }
                self.dev = dev;

                let hr_fmt = dev_set_data_format(dev, &JOY_FORMAT);
                if hr_fmt < 0 {
                    set_status_text("FFB format failed");
                    viper::log!("universal-wheel: ffb SetDataFormat failed hr=0x{:08x}", hr_fmt as u32);
                    self.close();
                    return;
                }

                let hwnd = find_game_hwnd();
                let (coop_ok, coop_tag) = if !hwnd.is_null()
                    && dev_set_coop_level(dev, hwnd, DISCL_EXCLUSIVE | DISCL_BACKGROUND) >= 0
                {
                    (true, "Excl/Bg")
                } else if !hwnd.is_null()
                    && dev_set_coop_level(dev, hwnd, DISCL_EXCLUSIVE | DISCL_FOREGROUND) >= 0
                {
                    (true, "Excl/Fg")
                } else if dev_set_coop_level(dev, hwnd, DISCL_NONEXCLUSIVE | DISCL_BACKGROUND) >= 0
                {
                    (true, "NonExcl")
                } else {
                    (false, "Fail")
                };
                if !coop_ok {
                    set_status_text("FFB coop failed");
                    viper::log!("universal-wheel: ffb SetCooperativeLevel failed (hwnd={:p})", hwnd);
                    self.close();
                    return;
                }

                // Disable driver auto-center spring & set full hardware gain.
                let ac = DiPropDword {
                    diph: DiPropHeader {
                        dw_size: size_of::<DiPropDword>() as u32,
                        dw_header_size: size_of::<DiPropHeader>() as u32,
                        dw_obj: 0,
                        dw_how: DIPH_DEVICE,
                    },
                    dw_data: DIPROPAUTOCENTER_OFF,
                };
                let _ = dev_set_property(dev, DIPROP_AUTOCENTER, &ac.diph);

                let gn = DiPropDword {
                    diph: DiPropHeader {
                        dw_size: size_of::<DiPropDword>() as u32,
                        dw_header_size: size_of::<DiPropHeader>() as u32,
                        dw_obj: 0,
                        dw_how: DIPH_DEVICE,
                    },
                    dw_data: DI_FFNOMINALMAX as u32,
                };
                let _ = dev_set_property(dev, DIPROP_FFGAIN, &gn.diph);

                // Discover the FFB actuator axis offset (typically `DIJOFS_X = 0`).
                let mut search = AxisSearch { found_any: false, best_ofs: 0 };
                let _ = dev_enum_objects(
                    dev,
                    enum_objects_cb,
                    &mut search as *mut _ as *mut c_void,
                    DIDFT_AXIS,
                );
                self.axis_ofs = search.best_ofs;

                let _ = dev_acquire(dev);
                let _ = dev_send_ff_cmd(dev, DISFFC_RESET);
                let _ = dev_send_ff_cmd(dev, DISFFC_SETACTUATORSON);

                let mut axis = self.axis_ofs;
                let mut dir: i32 = 0;
                let mut cf = DiConstantForce { l_magnitude: 0 };
                let eff_desc = DiEffect {
                    dw_size: size_of::<DiEffect>() as u32,
                    dw_flags: DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS,
                    dw_duration: INFINITE,
                    dw_sample_period: 0,
                    dw_gain: DI_FFNOMINALMAX as u32,
                    dw_trigger_button: DIEB_NOTRIGGER,
                    dw_trigger_repeat_interval: 0,
                    c_axes: 1,
                    rgdw_axes: &mut axis,
                    rgl_direction: &mut dir,
                    lp_envelope: ptr::null_mut(),
                    cb_type_specific_params: size_of::<DiConstantForce>() as u32,
                    lpv_type_specific_params: &mut cf as *mut _ as *mut c_void,
                    dw_start_delay: 0,
                };

                let mut eff: *mut c_void = ptr::null_mut();
                let hr_eff = dev_create_effect(dev, &GUID_CONSTANT_FORCE, &eff_desc, &mut eff);
                if hr_eff < 0 || eff.is_null() {
                    set_status_text("FFB effect failed");
                    viper::log!(
                        "universal-wheel: ffb CreateEffect(ConstantForce) failed for {} (coop={coop_tag}, axis={}) hr=0x{:08x}",
                        chosen.name,
                        self.axis_ofs,
                        hr_eff as u32
                    );
                    self.close();
                    return;
                }

                self.eff = eff;
                self.name = chosen.name.clone();
                self.init_logged = true;
                let short = if self.name.len() > 22 { &self.name[..22] } else { &self.name };
                set_status_text(&format!("{short} [{coop_tag}]"));
                viper::log!(
                    "universal-wheel: ffb ready on \"{}\" ({:04x}:{:04x}) coop={coop_tag} axis_ofs={} ({} FFB dev(s))",
                    self.name,
                    chosen.vid,
                    chosen.pid,
                    self.axis_ofs,
                    cands.len()
                );
            }
        }

        unsafe fn write_constant_force_raw(&self, mag: i32) -> i32 {
            if self.eff.is_null() {
                return -1;
            }
            let mut axis = self.axis_ofs;
            let mut dir: i32 = 0;
            let mut cf = DiConstantForce {
                l_magnitude: mag.clamp(-DI_FFNOMINALMAX, DI_FFNOMINALMAX),
            };
            let eff_desc = DiEffect {
                dw_size: size_of::<DiEffect>() as u32,
                dw_flags: DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS,
                dw_duration: INFINITE,
                dw_sample_period: 0,
                dw_gain: DI_FFNOMINALMAX as u32,
                dw_trigger_button: DIEB_NOTRIGGER,
                dw_trigger_repeat_interval: 0,
                c_axes: 1,
                rgdw_axes: &mut axis,
                rgl_direction: &mut dir,
                lp_envelope: ptr::null_mut(),
                cb_type_specific_params: size_of::<DiConstantForce>() as u32,
                lpv_type_specific_params: &mut cf as *mut _ as *mut c_void,
                dw_start_delay: 0,
            };
            eff_set_params(self.eff, &eff_desc, DIEP_TYPESPECIFICPARAMS | DIEP_NORESTART)
        }

        pub fn apply(
            &mut self,
            out: &FfbOutput,
            preferred: Option<DeviceKey>,
            ffb_enabled: bool,
            force_rescan: bool,
        ) {
            LAST_MAG.store(out.magnitude, Relaxed);
            LAST_ACTIVE.store(out.active, Relaxed);

            if !ffb_enabled && !out.active {
                if self.effect_running {
                    unsafe {
                        let _ = self.write_constant_force_raw(0);
                        if !self.eff.is_null() {
                            let _ = eff_stop(self.eff);
                        }
                    }
                    self.effect_running = false;
                    self.last_sent_mag = 0;
                }
                if force_rescan {
                    self.close();
                    set_status_text("FFB Off");
                }
                return;
            }

            let pref = preferred.map(|k| (k.vid, k.pid));
            self.ensure_opened(pref, force_rescan);
            if self.eff.is_null() {
                return;
            }

            if !out.active {
                if self.effect_running || self.last_sent_mag != 0 {
                    unsafe {
                        let _ = self.write_constant_force_raw(0);
                        let _ = eff_stop(self.eff);
                    }
                    self.effect_running = false;
                    self.last_sent_mag = 0;
                }
                return;
            }

            let now = now_ms();
            let delta = (out.magnitude - self.last_sent_mag).abs();
            // Rate-limit USB FFB updates to ~125 Hz (8 ms) when driving steadily so belt/gear
            // wheels (Logitech G29/G920, Thrustmaster) never choke, while letting zeroing & big
            // jolts land immediately.
            let should_send = !self.effect_running
                || (out.magnitude == 0 && self.last_sent_mag != 0)
                || (now.saturating_sub(self.last_send_ms) >= 8 && delta >= 15)
                || delta >= 400;
            if !should_send {
                return;
            }

            unsafe {
                let mut hr = self.write_constant_force_raw(out.magnitude);
                if hr == DIERR_INPUTLOST || hr == DIERR_NOTACQUIRED {
                    if dev_acquire(self.dev) >= 0 {
                        let _ = dev_send_ff_cmd(self.dev, DISFFC_SETACTUATORSON);
                        hr = self.write_constant_force_raw(out.magnitude);
                        if hr >= 0 {
                            let _ = eff_start(self.eff, 1, 0);
                            self.effect_running = true;
                        }
                    }
                } else if hr >= 0 && !self.effect_running {
                    let hr_start = eff_start(self.eff, 1, 0);
                    if hr_start == DIERR_INPUTLOST || hr_start == DIERR_NOTACQUIRED {
                        if dev_acquire(self.dev) >= 0 {
                            let _ = dev_send_ff_cmd(self.dev, DISFFC_SETACTUATORSON);
                            if eff_start(self.eff, 1, 0) >= 0 {
                                self.effect_running = true;
                            }
                        }
                    } else if hr_start >= 0 {
                        self.effect_running = true;
                    }
                }
                if hr >= 0 {
                    self.last_sent_mag = out.magnitude;
                    self.last_send_ms = now;
                    UPDATE_COUNT.fetch_add(1, Relaxed);
                }
            }
        }
    }
}

#[cfg(not(all(target_os = "windows", target_arch = "x86_64")))]
mod dinput {
    use super::*;

    pub fn now_ms() -> u64 {
        0
    }

    pub struct DirectInputFfb;
    impl DirectInputFfb {
        pub fn new() -> Self {
            set_status_text("Standby (non-Windows)");
            Self
        }
        pub fn close(&mut self) {
            LAST_MAG.store(0, Relaxed);
            LAST_ACTIVE.store(false, Relaxed);
        }
        pub fn apply(
            &mut self,
            out: &FfbOutput,
            _preferred: Option<DeviceKey>,
            _ffb_enabled: bool,
            _force_rescan: bool,
        ) {
            LAST_MAG.store(out.magnitude, Relaxed);
            LAST_ACTIVE.store(out.active, Relaxed);
            if out.active {
                UPDATE_COUNT.fetch_add(1, Relaxed);
            }
        }
    }
}

#[allow(unused_imports)]
pub use dinput::{now_ms, DirectInputFfb};

#[cfg(test)]
mod tests {
    use super::*;

    fn default_ffb() -> FfbSettings {
        FfbSettings {
            enabled: true,
            strength_pct: 100,
            centering_pct: 100,
            center_boost_pct: 0,
            rumble_pct: 100,
            impact_pct: 100,
            engine_pct: 0,
            rpm_vib_pct: 0,
            shift_enabled: true,
            shift_pct: 70,
            invert: false,
        }
    }

    fn road_telem(speed: f32, lat: f32, seq: u32) -> Telemetry {
        Telemetry {
            driving: true,
            is_boat: false,
            speed_ms: speed,
            fwd_speed_ms: speed,
            lat_speed_ms: lat,
            vert_speed_ms: 0.0,
            dv_fwd: 0.0,
            dv_lat: 0.0,
            dv_vert: 0.0,
            d_roll: 0.0,
            d_pitch: 0.0,
            collided: false,
            airborne: false,
            engine_running: true,
            rpm_norm: 0.0,
            shift_kind: SHIFT_NONE,
            shift_seq: 0,
            seq,
        }
    }

    #[test]
    fn zero_force_when_disabled_or_not_driving_or_zero_strength() {
        let mut eng = FfbEngine::new();
        let t = road_telem(25.0, 4.0, 1);

        // Disabled -> exact 0 and inactive.
        let mut cfg = default_ffb();
        cfg.enabled = false;
        let out = eng.step(cfg, &t, 0.7, 0.016);
        assert_eq!(out.magnitude, 0);
        assert!(!out.active);

        // Zero master strength -> exact 0 and inactive.
        let mut cfg = default_ffb();
        cfg.strength_pct = 0;
        let out = eng.step(cfg, &t, 0.7, 0.016);
        assert_eq!(out.magnitude, 0);
        assert!(!out.active);

        // Active while driving -> non-zero, then exiting vehicle zeros immediately.
        let cfg = default_ffb();
        let active_out = eng.step(cfg, &t, 0.7, 0.016);
        assert!(active_out.active);
        assert_ne!(active_out.magnitude, 0);

        let mut exited = t;
        exited.driving = false;
        let stop_out = eng.step(cfg, &exited, 0.7, 0.016);
        assert_eq!(stop_out.magnitude, 0);
        assert!(!stop_out.active);
    }

    #[test]
    fn speed_sensitive_self_aligning_centering_torque() {
        let mut eng_slow = FfbEngine::new();
        let mut eng_fast = FfbEngine::new();
        let mut cfg = default_ffb();
        cfg.rumble_pct = 0;
        cfg.impact_pct = 0;

        // Turning right (+0.6) while driving straight -> centering pulls left (negative).
        let mut slow_mag = 0;
        let mut fast_mag = 0;
        for i in 1..=20 {
            slow_mag = eng_slow.step(cfg, &road_telem(3.0, 0.0, i), 0.6, 0.016).magnitude;
            fast_mag = eng_fast.step(cfg, &road_telem(25.0, 0.0, i), 0.6, 0.016).magnitude;
        }
        assert!(slow_mag < 0, "turning right should pull left: {slow_mag}");
        assert!(fast_mag < slow_mag, "higher speed should build stronger centering: fast={fast_mag}, slow={slow_mag}");

        // Parked (0 m/s) -> no spring fighting the driver.
        let mut eng_parked = FfbEngine::new();
        let parked = eng_parked.step(cfg, &road_telem(0.0, 0.0, 1), 0.8, 0.016);
        assert_eq!(parked.centering, 0.0);
    }

    #[test]
    fn drift_counter_steer_pulls_into_slide_and_invert_flips_sign() {
        let mut eng = FfbEngine::new();
        let mut cfg = default_ffb();
        cfg.rumble_pct = 0;
        cfg.impact_pct = 0;

        // Wheel centered (0.0), car sliding right (lat = +6 m/s at 18 m/s) -> counter-steer right (+).
        let mut drift_out = FfbOutput::default();
        for i in 1..=15 {
            drift_out = eng.step(cfg, &road_telem(18.0, 6.0, i), 0.0, 0.016);
        }
        assert!(drift_out.counter_steer > 0.1, "expected positive counter-steer: {:?}", drift_out);
        assert!(drift_out.magnitude > 500, "expected positive DI magnitude: {}", drift_out.magnitude);

        // Inverted FFB flips sign cleanly.
        let mut eng_inv = FfbEngine::new();
        cfg.invert = true;
        let mut inv_out = FfbOutput::default();
        for i in 1..=15 {
            inv_out = eng_inv.step(cfg, &road_telem(18.0, 6.0, i), 0.0, 0.016);
        }
        assert_eq!(inv_out.magnitude, -drift_out.magnitude);
    }

    #[test]
    fn collision_jolt_fires_and_decays_and_clamps_safely() {
        let mut eng = FfbEngine::new();
        let mut cfg = default_ffb();
        cfg.centering_pct = 0;
        cfg.rumble_pct = 0;

        // Baseline cruise -> 0 impact.
        let steady = eng.step(cfg, &road_telem(20.0, 0.0, 1), 0.0, 0.016);
        assert_eq!(steady.impact, 0.0);

        // Hard wall hit (dv_fwd = -16 m/s, dv_lat = +5 m/s) -> strong jolt clamped within DI bounds.
        let mut crash = road_telem(4.0, 0.0, 2);
        crash.dv_fwd = -16.0;
        crash.dv_lat = 5.0;
        let hit = eng.step(cfg, &crash, 0.0, 0.016);
        assert!(hit.impact.abs() > 0.3, "expected strong collision jolt: {:?}", hit);
        assert!(hit.magnitude.abs() <= DI_FFNOMINALMAX);

        // After ~0.8 s without further hits, jolt decays back to 0.
        let mut last = hit;
        for i in 3..=60 {
            last = eng.step(cfg, &road_telem(4.0, 0.0, i), 0.0, 0.016);
        }
        assert!(last.impact.abs() < 0.02, "collision jolt should decay cleanly: {:?}", last);
    }

    #[test]
    fn airborne_unloads_steering_and_nan_inputs_clamp_to_zero() {
        let mut eng = FfbEngine::new();
        let mut cfg = default_ffb();
        cfg.rumble_pct = 0;
        cfg.impact_pct = 0;

        let mut air = road_telem(30.0, 5.0, 1);
        air.airborne = true;
        let air_out = eng.step(cfg, &air, 0.8, 0.016);
        assert_eq!(air_out.counter_steer, 0.0);
        assert!(air_out.centering.abs() < 0.1, "airborne steering should be light: {:?}", air_out);

        // Non-finite inputs must never panic or produce out-of-range forces.
        let nan_telem = Telemetry {
            driving: true,
            is_boat: false,
            speed_ms: f32::NAN,
            fwd_speed_ms: f32::INFINITY,
            lat_speed_ms: f32::NEG_INFINITY,
            vert_speed_ms: f32::NAN,
            dv_fwd: f32::NAN,
            dv_lat: f32::NAN,
            dv_vert: f32::NAN,
            d_roll: f32::NAN,
            d_pitch: f32::NAN,
            collided: true,
            airborne: false,
            engine_running: true,
            rpm_norm: f32::NAN,
            shift_kind: SHIFT_NONE,
            shift_seq: 0,
            seq: 2,
        };
        let safe = eng.step(cfg, &nan_telem, f32::NAN, f32::NAN);
        assert!(safe.magnitude.abs() <= DI_FFNOMINALMAX);
        assert_eq!(force_to_di(f32::NAN), 0);
        assert_eq!(force_to_di(f32::INFINITY), 0);
        assert_eq!(force_to_di(5.0), DI_FFNOMINALMAX);
        assert_eq!(force_to_di(-5.0), -DI_FFNOMINALMAX);
    }

    #[test]
    fn test_pulse_runs_while_parked_and_stops_cleanly() {
        let mut eng = FfbEngine::new();
        let cfg = default_ffb();
        let parked = Telemetry::default(); // driving = false

        eng.trigger_test_pulse();
        let mut saw_pos = false;
        let mut saw_neg = false;
        let mut last = FfbOutput::default();
        for _ in 0..80 {
            last = eng.step(cfg, &parked, 0.0, 0.016);
            if last.magnitude > 500 {
                saw_pos = true;
            }
            if last.magnitude < -500 {
                saw_neg = true;
            }
        }
        assert!(saw_pos && saw_neg, "test pulse should tug both directions cleanly");
        assert!(!eng.test_pulse_active());
        assert_eq!(last.magnitude, 0);
        assert!(!last.active);
    }

    #[test]
    fn center_boost_strengthens_low_speed_and_near_center_recentering_safely() {
        let mut eng_base = FfbEngine::new();
        let mut eng_boost = FfbEngine::new();
        let mut cfg_base = default_ffb();
        cfg_base.rumble_pct = 0;
        cfg_base.impact_pct = 0;
        cfg_base.center_boost_pct = 0;

        let mut cfg_boost = cfg_base;
        cfg_boost.center_boost_pct = 100;

        // Low-speed city turn (4 m/s, 25% right turn): boosted centering should pull noticeably stronger left.
        let mut base_out = FfbOutput::default();
        let mut boost_out = FfbOutput::default();
        for i in 1..=20 {
            base_out = eng_base.step(cfg_base, &road_telem(4.0, 0.0, i), 0.25, 0.016);
            boost_out = eng_boost.step(cfg_boost, &road_telem(4.0, 0.0, i), 0.25, 0.016);
        }
        assert!(base_out.centering < 0.0);
        assert!(
            boost_out.centering < base_out.centering * 2.0,
            "100% center boost should strongly increase low-speed near-center pull: base={}, boost={}",
            base_out.centering,
            boost_out.centering
        );
        assert!(boost_out.magnitude.abs() <= DI_FFNOMINALMAX);

        // Max boost (200%) at highway speed and full lock stays safely within DirectInput bounds.
        let mut cfg_max = cfg_boost;
        cfg_max.center_boost_pct = 200;
        let mut eng_max = FfbEngine::new();
        let max_out = eng_max.step(cfg_max, &road_telem(35.0, 0.0, 1), 1.0, 0.016);
        assert!(max_out.centering.abs() <= 0.9501);
        assert!(max_out.magnitude.abs() <= DI_FFNOMINALMAX);

        // Centering = 0% disables centering even when center_boost > 0%.
        let mut cfg_zero = cfg_max;
        cfg_zero.centering_pct = 0;
        let zero_out = eng_max.step(cfg_zero, &road_telem(15.0, 0.0, 2), 0.6, 0.016);
        assert_eq!(zero_out.centering, 0.0);
    }

    #[test]
    fn crash_impulse_is_directional_decays_cleanly_and_scales_0_to_200_pct() {
        let mut cfg = default_ffb();
        cfg.centering_pct = 0;
        cfg.rumble_pct = 0;

        // Rightward lateral shock -> positive kick; leftward lateral shock -> negative kick.
        let mut eng_r = FfbEngine::new();
        let mut eng_l = FfbEngine::new();
        let mut hit_r = road_telem(12.0, 0.0, 1);
        hit_r.dv_fwd = -4.0;
        hit_r.dv_lat = 3.5;
        let mut hit_l = road_telem(12.0, 0.0, 1);
        hit_l.dv_fwd = -4.0;
        hit_l.dv_lat = -3.5;

        let out_r = eng_r.step(cfg, &hit_r, 0.0, 0.016);
        let out_l = eng_l.step(cfg, &hit_l, 0.0, 0.016);
        assert!(out_r.impact > 0.25, "expected positive right-side kick: {:?}", out_r);
        assert!(out_l.impact < -0.25, "expected negative left-side kick: {:?}", out_l);
        assert!((out_r.impact + out_l.impact).abs() < 0.01);

        // 0% Impact / Curb FFB disables jolts; 200% amplifies and stays clamped within DI bounds.
        let mut eng_0 = FfbEngine::new();
        let mut cfg_0 = cfg;
        cfg_0.impact_pct = 0;
        assert_eq!(eng_0.step(cfg_0, &hit_r, 0.0, 0.016).impact, 0.0);

        let mut eng_200 = FfbEngine::new();
        let mut cfg_200 = cfg;
        cfg_200.impact_pct = 200;
        let out_200 = eng_200.step(cfg_200, &hit_r, 0.0, 0.016);
        assert!(out_200.impact > out_r.impact, "200% should amplify impact: {} vs {}", out_200.impact, out_r.impact);
        assert!(out_200.impact.abs() <= 0.9501);
        assert!(out_200.magnitude.abs() <= DI_FFNOMINALMAX);

        // RAGE `collided` flag catches grazing side-swipe even with moderate dv.
        let mut eng_c = FfbEngine::new();
        let mut graze = road_telem(10.0, 0.0, 1);
        graze.collided = true;
        graze.dv_lat = 0.9;
        let out_c = eng_c.step(cfg, &graze, 0.0, 0.016);
        assert!(out_c.impact > 0.15, "collided flag should trigger tactile jolt: {:?}", out_c);
    }

    #[test]
    fn curb_sidewalk_bump_triggers_when_moving_and_is_silent_at_standstill() {
        let mut cfg = default_ffb();
        cfg.centering_pct = 0;
        cfg.rumble_pct = 0;
        cfg.impact_pct = 100;

        // Standstill safety: vertical jitter or collided=true with zero speed/dv NEVER jolts.
        let mut eng_still = FfbEngine::new();
        let mut still = road_telem(0.0, 0.0, 1);
        still.dv_vert = 1.4;
        still.d_roll = 0.04;
        still.collided = true;
        let out_still = eng_still.step(cfg, &still, 0.0, 0.016);
        assert_eq!(out_still.impact, 0.0, "standstill must never jitter on curb/bump noise: {:?}", out_still);

        // Climbing a sidewalk curb at 10 m/s (`dv_vert = 1.3 m/s`, right wheel up -> `d_roll < 0`).
        let mut eng = FfbEngine::new();
        let mut curb = road_telem(10.0, 0.0, 1);
        curb.dv_vert = 1.3;
        curb.d_roll = -0.03;
        let hit = eng.step(cfg, &curb, 0.0, 0.016);
        assert!(hit.impact < -0.10, "expected crisp negative curb jolt: {:?}", hit);
        assert!(hit.magnitude.abs() <= DI_FFNOMINALMAX);

        // Crisp 40-80 ms curb pulse decays cleanly within ~120 ms.
        let mut last = hit;
        for i in 2..=10 {
            last = eng.step(cfg, &road_telem(10.0, 0.0, i), 0.0, 0.016);
        }
        assert!(last.impact.abs() < 0.03, "curb bump jolt should decay crisply: {:?}", last);
    }

    #[test]
    fn high_rpm_redline_vibration_ramps_above_78_pct_and_is_silent_when_parked_or_low_rpm() {
        let mut eng = FfbEngine::new();
        let mut cfg = default_ffb();
        cfg.centering_pct = 0;
        cfg.rumble_pct = 0;
        cfg.impact_pct = 0;
        cfg.rpm_vib_pct = 100;

        // Parked (speed = 0) at 95% RPM -> completely silent.
        let mut parked_rev = road_telem(0.0, 0.0, 1);
        parked_rev.rpm_norm = 0.95;
        assert_eq!(eng.step(cfg, &parked_rev, 0.0, 0.016).rpm_vib, 0.0);

        // Moving at low/mid RPM (<= 78%) -> completely silent.
        let mut low_rpm = road_telem(18.0, 0.0, 2);
        low_rpm.rpm_norm = 0.72;
        assert_eq!(eng.step(cfg, &low_rpm, 0.0, 0.016).rpm_vib, 0.0);

        // Opt-in 0% setting at redline -> completely silent.
        let mut cfg_off = cfg;
        cfg_off.rpm_vib_pct = 0;
        let mut redline = road_telem(25.0, 0.0, 3);
        redline.rpm_norm = 0.98;
        assert_eq!(eng.step(cfg_off, &redline, 0.0, 0.016).rpm_vib, 0.0);

        // Moving at redline with rpm_vib_pct = 100% -> crisp periodic buzz safely bounded.
        let mut peak = 0.0f32;
        for i in 4..=20 {
            let mut t = road_telem(25.0, 0.0, i);
            t.rpm_norm = 0.98;
            let out = eng.step(cfg, &t, 0.0, 0.008);
            peak = peak.max(out.rpm_vib.abs());
            assert!(out.rpm_vib.abs() <= 0.2001);
            assert!(out.magnitude.abs() <= DI_FFNOMINALMAX);
        }
        assert!(peak > 0.08, "expected tactile high-RPM buzz near redline: peak={peak}");
    }

    #[test]
    fn engine_ffb_scales_frequency_and_amplitude_with_rpm_and_zeros_when_engine_off() {
        let mut cfg = default_ffb();
        cfg.centering_pct = 0;
        cfg.rumble_pct = 0;
        cfg.impact_pct = 0;
        cfg.engine_pct = 100;

        // 1. Engine off -> strictly 0.0 even with non-zero rpm_norm and 100% engine_pct.
        let mut eng_off = FfbEngine::new();
        let mut off_t = road_telem(12.0, 0.0, 1);
        off_t.engine_running = false;
        off_t.rpm_norm = 0.75;
        let out_off = eng_off.step(cfg, &off_t, 0.0, 0.004);
        assert_eq!(out_off.engine_ffb, 0.0, "engine_ffb must be 0.0 when engine is off");

        // 2. Engine FFB gain = 0% -> strictly 0.0.
        let mut cfg_zero = cfg;
        cfg_zero.engine_pct = 0;
        let mut running_t = road_telem(0.0, 0.0, 2);
        running_t.rpm_norm = 0.50;
        assert_eq!(eng_off.step(cfg_zero, &running_t, 0.0, 0.004).engine_ffb, 0.0);

        // 3. Not driving -> strictly 0.0.
        let mut not_driving = running_t;
        not_driving.driving = false;
        assert_eq!(eng_off.step(cfg, &not_driving, 0.0, 0.004).engine_ffb, 0.0);

        // 4. Idle (rpm_norm = 0.12, parked) vs Redline (rpm_norm = 0.98) over 0.5 s at 250 Hz:
        //    - Both produce bounded periodic harmonic oscillation.
        //    - Redline has higher frequency (more zero crossings) and higher peak amplitude than idle.
        let sample_run = |rpm_norm: f32, engine_pct: u8, centering_pct: u8, speed: f32, wheel: f32| -> (f32, u32) {
            let mut eng = FfbEngine::new();
            let mut c = cfg;
            c.engine_pct = engine_pct;
            c.centering_pct = centering_pct;
            let mut peak = 0.0f32;
            let mut prev = 0.0f32;
            let mut crossings = 0u32;
            for i in 1..=125 {
                let mut t = road_telem(speed, 0.0, i);
                t.rpm_norm = rpm_norm;
                let out = eng.step(c, &t, wheel, 0.004);
                assert!(out.engine_ffb.abs() <= 0.1601);
                assert!(out.magnitude.abs() <= DI_FFNOMINALMAX);
                peak = peak.max(out.engine_ffb.abs());
                if i > 1 && ((prev < 0.0 && out.engine_ffb >= 0.0) || (prev > 0.0 && out.engine_ffb <= 0.0)) {
                    crossings += 1;
                }
                prev = out.engine_ffb;
            }
            (peak, crossings)
        };

        let (idle_peak, idle_crossings) = sample_run(0.12, 100, 0, 0.0, 0.0);
        let (mid_peak, mid_crossings) = sample_run(0.55, 100, 0, 15.0, 0.0);
        let (red_peak, red_crossings) = sample_run(0.98, 100, 0, 28.0, 0.0);
        let (half_peak, _) = sample_run(0.98, 50, 0, 28.0, 0.0);

        assert!(idle_peak > 0.02 && idle_peak < 0.07, "expected subtle idle thrum: {idle_peak}");
        assert!(mid_peak > idle_peak && red_peak > mid_peak, "amplitude should rise with RPM: {idle_peak} < {mid_peak} < {red_peak}");
        assert!(mid_crossings > idle_crossings && red_crossings > mid_crossings, "frequency should rise with RPM: {idle_crossings} < {mid_crossings} < {red_crossings}");
        assert!((half_peak - red_peak * 0.5).abs() < 0.005, "gain should scale linearly: half={half_peak}, full={red_peak}");

        // 5. High steering torque gently damps Engine FFB so it never fights centering/counter-steer.
        let (straight_peak, _) = sample_run(0.85, 100, 100, 25.0, 0.0);
        let (corner_peak, _) = sample_run(0.85, 100, 100, 25.0, 0.9);
        assert!(
            corner_peak < straight_peak * 0.80,
            "high steering torque should duck engine FFB: corner={corner_peak}, straight={straight_peak}"
        );
    }

    #[test]
    fn gear_shift_ffb_impulse_upshift_vs_downshift_decays_crisply_and_respects_toggle() {
        let mut cfg = default_ffb();
        cfg.centering_pct = 0;
        cfg.rumble_pct = 0;
        cfg.impact_pct = 0;
        cfg.shift_enabled = true;
        cfg.shift_pct = 100;

        let run_shift = |shift_kind: u8, c: FfbSettings, engine_on: bool, is_boat: bool| -> (f32, f32, f32) {
            let mut eng = FfbEngine::new();
            let mut peak = 0.0f32;
            let mut first = 0.0f32;
            let mut after_80ms = 0.0f32;
            for i in 1..=25 {
                let mut t = road_telem(20.0, 0.0, i);
                t.engine_running = engine_on;
                t.is_boat = is_boat;
                t.shift_seq = 1;
                t.shift_kind = shift_kind;
                let out = eng.step(c, &t, 0.0, 0.004);
                assert!(out.shift_ffb.abs() <= 0.4501);
                assert!(out.magnitude.abs() <= DI_FFNOMINALMAX);
                if i == 1 {
                    first = out.shift_ffb;
                }
                peak = peak.max(out.shift_ffb.abs());
                if i == 22 {
                    after_80ms = out.shift_ffb;
                }
            }
            (first, peak, after_80ms)
        };

        let (up_first, up_peak, up_tail) = run_shift(SHIFT_UP, cfg, true, false);
        let (_dn_first, dn_peak, dn_tail) = run_shift(SHIFT_DOWN, cfg, true, false);
        assert!(up_first.abs() > 0.05, "upshift should fire immediately on first 4 ms tick: {up_first}");
        assert!(up_peak > dn_peak, "upshift kick should be sharper than downshift pulse: up={up_peak}, dn={dn_peak}");
        assert!(dn_peak > 0.10, "downshift should still be crisply tactile: {dn_peak}");
        assert_eq!(up_tail, 0.0, "upshift pulse (~48 ms) must decay completely by 88 ms: {up_tail}");
        assert_eq!(dn_tail, 0.0, "downshift pulse (~65 ms) must decay completely by 88 ms: {dn_tail}");

        // Toggle off, 0% strength, engine off, or boat -> strictly 0.0.
        let mut cfg_off = cfg;
        cfg_off.shift_enabled = false;
        assert_eq!(run_shift(SHIFT_UP, cfg_off, true, false).1, 0.0);
        let mut cfg_zero = cfg;
        cfg_zero.shift_pct = 0;
        assert_eq!(run_shift(SHIFT_UP, cfg_zero, true, false).1, 0.0);
        assert_eq!(run_shift(SHIFT_UP, cfg, false, false).1, 0.0);
        assert_eq!(run_shift(SHIFT_UP, cfg, true, true).1, 0.0);

        // Consecutive shifts alternate initial sign so steering is never biased left or right.
        let mut eng = FfbEngine::new();
        let mut t1 = road_telem(20.0, 0.0, 1);
        t1.shift_seq = 1;
        t1.shift_kind = SHIFT_UP;
        let s1 = eng.step(cfg, &t1, 0.0, 0.008).shift_ffb;
        let mut t2 = road_telem(25.0, 0.0, 2);
        t2.shift_seq = 2;
        t2.shift_kind = SHIFT_UP;
        let s2 = eng.step(cfg, &t2, 0.0, 0.008).shift_ffb;
        assert!(s1 * s2 < 0.0, "consecutive shifts must alternate sign: s1={s1}, s2={s2}");
    }

    #[test]
    fn road_curb_crash_and_landing_remain_unclipped_at_full_steering_lock() {
        // Test both max-load settings (100% strength, 100% centering, 150% boost) AND raemile's
        // exact MOZA R9 settings (str=80%, ctr=85%, boost=20%, rmb=90%, imp=125%).
        let configs = [
            FfbSettings {
                enabled: true,
                strength_pct: 100,
                centering_pct: 100,
                center_boost_pct: 150,
                rumble_pct: 100,
                impact_pct: 150,
                engine_pct: 30,
                rpm_vib_pct: 15,
                shift_enabled: false,
                shift_pct: 10,
                invert: false,
            },
            FfbSettings {
                enabled: true,
                strength_pct: 80,
                centering_pct: 85,
                center_boost_pct: 20,
                rumble_pct: 90,
                impact_pct: 125,
                engine_pct: 30,
                rpm_vib_pct: 15,
                shift_enabled: false,
                shift_pct: 10,
                invert: false,
            },
        ];

        for cfg in configs {
            // 1. Settle steady full-lock highway cornering with same-sign lateral load (worst case:
            //    centering < 0 and counter_steer < 0 pushing hard toward negative rail).
            let mut eng = FfbEngine::new();
            let mut steady_cfg = cfg;
            steady_cfg.rumble_pct = 0;
            steady_cfg.impact_pct = 0;
            steady_cfg.engine_pct = 0;
            steady_cfg.rpm_vib_pct = 0;
            let mut base_mag = 0;
            for i in 1..=30 {
                let t = road_telem(28.0, -5.0, i);
                base_mag = eng.step(steady_cfg, &t, 1.0, 0.008).magnitude;
            }
            let max_expected_base = (DI_FFNOMINALMAX as f32 * 0.63 * (cfg.strength_pct as f32 / 100.0)) as i32;
            assert!(
                base_mag < -2000 && base_mag.abs() <= max_expected_base + 50,
                "steady full-lock base torque must stay well-loaded yet leave >=38% headroom: base_mag={base_mag}, max={max_expected_base}"
            );

            // 2. Road texture & off-road bumps while turned at full lock must produce clear bipolar swing.
            let mut eng_road = FfbEngine::new();
            let mut road_cfg = cfg;
            road_cfg.impact_pct = 0;
            road_cfg.engine_pct = 0;
            road_cfg.rpm_vib_pct = 0;
            for i in 1..=30 {
                eng_road.step(road_cfg, &road_telem(28.0, -5.0, i), 1.0, 0.008);
            }
            let mut min_m = i32::MAX;
            let mut max_m = i32::MIN;
            for i in 31..=70 {
                let mut t = road_telem(28.0, -5.0, i);
                if i % 4 == 0 {
                    t.dv_vert = 0.85;
                    t.d_roll = 0.025;
                }
                let m = eng_road.step(road_cfg, &t, 1.0, 0.008).magnitude;
                min_m = min_m.min(m);
                max_m = max_m.max(m);
            }
            let road_swing = max_m - min_m;
            assert!(
                road_swing >= 1800,
                "road/bump rumble at full lock must stay crisply felt (swing >= 1800): min={min_m}, max={max_m}, swing={road_swing}"
            );

            // 3. Same-direction curb hit at full lock (impact < 0 on top of base < 0) must punch
            //    clearly beyond base_mag without flat-clipping.
            let mut eng_curb = FfbEngine::new();
            let mut curb_cfg = cfg;
            curb_cfg.rumble_pct = 0;
            curb_cfg.engine_pct = 0;
            curb_cfg.rpm_vib_pct = 0;
            for i in 1..=30 {
                eng_curb.step(curb_cfg, &road_telem(28.0, -5.0, i), 1.0, 0.008);
            }
            let mut curb = road_telem(28.0, -5.0, 31);
            curb.dv_vert = 1.4;
            curb.d_roll = -0.04; // negative curb sign -> same direction as base_mag!
            let curb_out = eng_curb.step(curb_cfg, &curb, 1.0, 0.008);
            let curb_delta = (curb_out.magnitude - base_mag).abs();
            assert!(
                curb_delta >= 1200,
                "same-direction curb at full lock must punch clearly (delta >= 1200): base={base_mag}, curb={}, delta={curb_delta}",
                curb_out.magnitude
            );

            // 4. Same-direction crash at full lock must deliver a huge unmistakable jolt.
            let mut eng_crash = FfbEngine::new();
            for i in 1..=30 {
                eng_crash.step(curb_cfg, &road_telem(28.0, -5.0, i), 1.0, 0.008);
            }
            let mut crash = road_telem(12.0, -5.0, 31);
            crash.dv_fwd = -12.0;
            crash.dv_lat = -4.0; // negative crash sign -> same direction as base_mag!
            crash.collided = true;
            let crash_out = eng_crash.step(curb_cfg, &crash, 1.0, 0.008);
            let crash_delta = (crash_out.magnitude - base_mag).abs();
            assert!(
                crash_delta >= 2000 && crash_out.magnitude.abs() <= DI_FFNOMINALMAX,
                "same-direction crash at full lock must punch hard (delta >= 2000): base={base_mag}, crash={}, delta={crash_delta}",
                crash_out.magnitude
            );

            // 5. Jump landing while turned at full lock (even with rebound vertical speed) must punch cleanly.
            let mut eng_land = FfbEngine::new();
            for i in 1..=30 {
                eng_land.step(curb_cfg, &road_telem(24.0, -4.0, i), 1.0, 0.008);
            }
            let mut land = road_telem(24.0, -4.0, 31);
            land.dv_vert = 3.2; // upward delta-V on touchdown compression
            land.d_roll = -0.02;
            let land_out = eng_land.step(curb_cfg, &land, 1.0, 0.008);
            let land_delta = (land_out.magnitude - base_mag).abs();
            assert!(
                land_delta >= 1000 && land_out.impact.abs() > 0.20,
                "landing at full lock must punch cleanly (delta >= 1000): base={base_mag}, land={}, impact={}",
                land_out.magnitude,
                land_out.impact
            );
        }
    }
}
