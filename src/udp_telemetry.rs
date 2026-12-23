//! Opt-in 60 Hz Forza Horizon 5 "Data Out" (324-byte Dash) UDP telemetry broadcaster
//! for Next Level Racing HF8 Pro (NLR HFS), SimHub ShakeIt Motors, dashboards & bass shakers.
//!
//! - Uses `ws2_32.dll` dynamically resolved via PEB / `kernel32!LoadLibraryW` so strict VIper PE
//!   invariants remain 100% zero static imports (`imports=0`).
//! - Default target: `127.0.0.1:5300` (Next Level Racing HFS Forza Horizon 5 UDP port).
//! - Stateful [`Hf8CueTracker`] shares the exact same thresholds, left/right directionality, and
//!   decay envelopes as [`crate::ffb::FfbEngine`] so the HF8 Pro seat kicks in 1:1 lockstep with
//!   the steering wheel on curbs, bumps, lateral cornering G-forces, and wall/crash impacts, while
//!   staying quiet on smooth asphalt and at standstill.
//! - Off by default (`hf8_udp_enabled = false`); zero network activity unless explicitly enabled.

#![cfg_attr(not(all(target_os = "windows", target_arch = "x86_64")), allow(dead_code))]

use alloc::format;
use alloc::string::String;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering::*};

/// Exact Forza Horizon 4/5 "Data Out" Dash UDP packet size (232-byte Sled + 12-byte Horizon + 80-byte Dash).
pub const FH5_PACKET_LEN: usize = 324;
/// Default Next Level Racing HFS UDP port for Forza Horizon 5 (confirmed on NLR HFS).
pub const DEFAULT_NLR_HFS_PORT: u16 = 5300;
/// Common UDP presets cycled in the in-game menu.
pub const UDP_PORT_PRESETS: [u16; 4] = [5300, 4123, 5301, 5555];
/// Duration of the in-menu Test HF8 Pulse sweep (seconds).
pub const TEST_PULSE_SECS: f32 = 1.2;

/// Parses a dotted IPv4 string (`"127.0.0.1"`) in pure `#![no_std]`.
pub fn parse_ipv4(s: &str) -> Option<[u8; 4]> {
    let mut out = [0u8; 4];
    let mut idx = 0usize;
    for part in s.trim().split('.') {
        if idx >= 4 {
            return None;
        }
        out[idx] = part.trim().parse::<u8>().ok()?;
        idx += 1;
    }
    (idx == 4).then_some(out)
}

/// Formats an IPv4 address as `"a.b.c.d"`.
pub fn format_ipv4(ip: [u8; 4]) -> String {
    format!("{}.{}.{}.{}", ip[0], ip[1], ip[2], ip[3])
}

/// Live 60 Hz vehicle state snapshot encoded into a Forza Horizon 5 324-byte UDP packet.
#[derive(Clone, Copy, Debug, Default)]
pub struct ForzaTelemetryInput {
    pub is_race_on: bool,
    pub timestamp_ms: u32,
    pub speed_ms: f32,
    pub fwd_speed_ms: f32,
    pub lat_speed_ms: f32,
    pub vert_speed_ms: f32,
    pub dv_fwd: f32,
    pub dv_lat: f32,
    pub dv_vert: f32,
    /// Frame-to-frame roll tilt delta `(up - prev_up) · right` (`< 0` = right wheel up, `> 0` = left wheel up).
    pub d_roll: f32,
    /// Frame-to-frame pitch tilt delta `(up - prev_up) · fwd`.
    pub d_pitch: f32,
    /// Frame-to-frame yaw heading delta `(fwd - prev_fwd) · right` (`> 0` = turning right, `< 0` = turning left).
    pub d_yaw: f32,
    pub yaw: f32,
    pub pitch: f32,
    pub roll: f32,
    pub pos: [f32; 3],
    pub collided: bool,
    pub airborne: bool,
    /// Normalized steering (`-1.0` full left .. `+1.0` full right).
    pub steer: f32,
    /// Normalized pedals (`0.0..=1.0`).
    pub throttle: f32,
    pub brake: f32,
    pub clutch: f32,
    pub handbrake: f32,
    /// Optional gear hint (`-1` = Reverse, `0` = Neutral, `1..=8` = forward).
    pub gear_hint: Option<i8>,
    /// Telemetry / road-rumble intensity scale (`25..=200%`, default `100`).
    pub intensity_pct: u16,
    /// Sample period in seconds (typically `0.016` at 60 Hz).
    pub dt_s: f32,
}

/// Stateful 60 Hz cue tracker that keeps HF8 Pro seat haptics 1:1 aligned with [`crate::ffb::FfbEngine`]:
/// - Low-pass filters steady G-forces (eliminates 16 ms physics-substep aliasing jitter on smooth roads).
/// - Computes true centripetal lateral G-force (`-v_fwd * yaw_rate`) in Forza's exact coordinate convention
///   (`+X` = right / turning left, `-X` = left / turning right, `+Y` = up, `+Z` = forward).
/// - Holds wheel-synced **60–140 ms crash impulses** and **55–80 ms directional curb/sidewalk pulses**
///   long enough for HF8 Pro's physical ERM vibration motors to spin up in lockstep with the wheel.
/// - Applies gear hysteresis when `gear_hint` is `None` so NLR HFS never fires phantom gear-shift kicks.
#[derive(Clone, Copy, Debug)]
pub struct Hf8CueTracker {
    smooth_acc_x: f32,
    smooth_acc_y: f32,
    smooth_acc_z: f32,
    crash_amp: f32,
    crash_dir_x: f32,
    crash_dir_z: f32,
    crash_elapsed_s: f32,
    crash_decay_rate: f32,
    curb_amp: f32,
    /// `-1.0` = left curb, `+1.0` = right curb, `0.0` = both sides.
    curb_side: f32,
    curb_elapsed_s: f32,
    last_gear: u8,
}

impl Default for Hf8CueTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl Hf8CueTracker {
    pub const fn new() -> Self {
        Self {
            smooth_acc_x: 0.0,
            smooth_acc_y: 0.0,
            smooth_acc_z: 0.0,
            crash_amp: 0.0,
            crash_dir_x: 0.0,
            crash_dir_z: -1.0,
            crash_elapsed_s: 10.0,
            crash_decay_rate: 12.0,
            curb_amp: 0.0,
            curb_side: 0.0,
            curb_elapsed_s: 10.0,
            last_gear: 1,
        }
    }

    pub fn reset(&mut self) {
        self.smooth_acc_x = 0.0;
        self.smooth_acc_y = 0.0;
        self.smooth_acc_z = 0.0;
        self.crash_amp = 0.0;
        self.crash_elapsed_s = 10.0;
        self.curb_amp = 0.0;
        self.curb_elapsed_s = 10.0;
        self.last_gear = 1;
    }

    /// Steps the 1:1 wheel-synced cue envelopes and encodes a 324-byte Forza Horizon 5 UDP packet.
    pub fn step_and_encode(&mut self, inp: &ForzaTelemetryInput) -> [u8; FH5_PACKET_LEN] {
        let mut buf = [0u8; FH5_PACKET_LEN];
        put_i32(&mut buf, 0, if inp.is_race_on { 1 } else { 0 });
        put_u32(&mut buf, 4, inp.timestamp_ms);
        put_f32(&mut buf, 8, 7500.0);
        put_f32(&mut buf, 12, 850.0);

        if !inp.is_race_on {
            self.reset();
            return buf;
        }

        let dt = clean(inp.dt_s).clamp(0.005, 0.1);
        let scale = (inp.intensity_pct.clamp(25, 200) as f32) / 100.0;
        let spd = clean(inp.speed_ms).max(0.0);
        let fwd = clean(inp.fwd_speed_ms);
        let lat = clean(inp.lat_speed_ms);
        let vert = clean(inp.vert_speed_ms);
        let dv_f = clean(inp.dv_fwd);
        let dv_l = clean(inp.dv_lat);
        let dv_v = clean(inp.dv_vert);
        let d_roll = clean(inp.d_roll);
        let d_pitch = clean(inp.d_pitch);
        let d_yaw = clean(inp.d_yaw);
        let thr = clean(inp.throttle).clamp(0.0, 1.0);
        let brk = clean(inp.brake).clamp(0.0, 1.0);
        let clu = clean(inp.clutch).clamp(0.0, 1.0);
        let hb = clean(inp.handbrake).clamp(0.0, 1.0);
        let steer = clean(inp.steer).clamp(-1.0, 1.0);

        let horiz_dv = sqrt_f32(dv_f * dv_f + dv_l * dv_l);
        let vert_dv = dv_v.abs();
        let roll_jerk = d_roll.abs();
        let pitch_jerk = d_pitch.abs();

        // 1. 1:1 Wheel-Synced Crash / Wall Impact Detection (exact same thresholds as `FfbEngine::step`).
        let dv_impact = if horiz_dv > 1.6 {
            ((horiz_dv - 1.35) / 7.5).clamp(0.0, 1.0)
        } else if vert_dv > 3.0 {
            ((vert_dv - 2.8) / 8.5).clamp(0.0, 0.90)
        } else {
            0.0
        };
        let contact_impact = if inp.collided
            && (horiz_dv > 1.2 || (spd > 1.2 && (horiz_dv > 0.70 || vert_dv > 0.55 || spd > 3.0)))
        {
            (0.22 + ((horiz_dv.max(vert_dv) - 0.45).max(0.0) / 5.5)).clamp(0.22, 1.0)
        } else {
            0.0
        };
        let impact_sev = dv_impact.max(contact_impact);
        if impact_sev > 0.02 && (impact_sev >= self.crash_amp * 0.45 || self.crash_elapsed_s > 0.06) {
            self.crash_amp = impact_sev;
            self.crash_elapsed_s = 0.0;
            self.crash_decay_rate = 16.5 - 6.5 * impact_sev;
            if horiz_dv > 0.4 {
                self.crash_dir_x = (dv_l / horiz_dv).clamp(-1.0, 1.0);
                self.crash_dir_z = (dv_f / horiz_dv).clamp(-1.0, 1.0);
            } else {
                self.crash_dir_x = if d_roll.abs() > 0.012 {
                    if d_roll >= 0.0 { 0.6 } else { -0.6 }
                } else {
                    0.0
                };
                self.crash_dir_z = -1.0;
            }
        }

        // 2. 1:1 Wheel-Synced Curb / Sidewalk Bump Detection (exact same thresholds as `FfbEngine::step`).
        if spd > 1.2 && !inp.airborne {
            let v_sev = ((vert_dv - 0.42) / 2.2).clamp(0.0, 1.0);
            let r_sev = ((roll_jerk - 0.016) / 0.065).clamp(0.0, 0.85);
            let p_sev = ((pitch_jerk - 0.022) / 0.085).clamp(0.0, 0.75);
            let raw_curb = v_sev.max(r_sev).max(p_sev);
            if raw_curb > 0.02 {
                let spd_scale = ((spd - 1.2) / 4.5).clamp(0.25, 1.0);
                let curb_sev = (raw_curb * spd_scale).clamp(0.0, 0.90);
                if curb_sev >= self.curb_amp * 0.45 || self.curb_elapsed_s > 0.045 {
                    self.curb_amp = curb_sev;
                    self.curb_elapsed_s = 0.0;
                    // `d_roll < 0` => right wheel lifted up => right curb (`+1.0`).
                    // `d_roll > 0` => left wheel lifted up => left curb (`-1.0`).
                    self.curb_side = if d_roll < -0.008 {
                        1.0
                    } else if d_roll > 0.008 {
                        -1.0
                    } else {
                        0.0
                    };
                }
            }
        } else if spd <= 1.2 {
            self.curb_amp = 0.0;
        }

        // Evaluate active crash (60-140 ms) & curb (55-80 ms) envelopes.
        let crash_env = if self.crash_amp > 0.005 {
            let t = self.crash_elapsed_s;
            self.crash_elapsed_s += dt;
            let d = exp_neg_f32(t * self.crash_decay_rate);
            if d < 0.03 || t > 0.20 {
                self.crash_amp = 0.0;
                0.0
            } else {
                self.crash_amp * d
            }
        } else {
            0.0
        };

        let curb_env = if self.curb_amp > 0.005 && spd > 1.0 {
            let t = self.curb_elapsed_s;
            self.curb_elapsed_s += dt;
            // 55-80 ms smooth hold so HF8 Pro ERM motors spin up crisply in lockstep with the wheel.
            let d = exp_neg_f32(t * 20.0);
            if d < 0.04 || t > 0.14 {
                self.curb_amp = 0.0;
                0.0
            } else {
                self.curb_amp * d
            }
        } else {
            0.0
        };

        // 3. Smooth Low-Pass Filtered Base G-Forces (zero 62.5x substep jitter, true centripetal lateral G!).
        //    Forza convention: +X = right (turning left), -X = left (turning right), +Y = up, +Z = forward.
        let yaw_rate = (d_yaw / dt).clamp(-4.0, 4.0);
        let (raw_ax, raw_ay, raw_az) = if spd <= 1.2 && crash_env <= 0.01 {
            (0.0, 0.0, 0.0)
        } else {
            let centripetal_x = -fwd * yaw_rate;
            let slip_ax = (dv_l / dt).clamp(-15.0, 15.0) * 0.35;
            let ax = (centripetal_x + slip_ax).clamp(-25.0, 25.0);
            let ay = (dv_v / dt).clamp(-18.0, 18.0) * 0.35;
            let az = (dv_f / dt).clamp(-22.0, 22.0);
            (ax, ay, az)
        };
        let lp = (dt * 12.0).clamp(0.10, 0.35);
        self.smooth_acc_x += (raw_ax - self.smooth_acc_x) * lp;
        self.smooth_acc_y += (raw_ay - self.smooth_acc_y) * lp;
        self.smooth_acc_z += (raw_az - self.smooth_acc_z) * lp;
        if spd <= 0.5 && crash_env <= 0.01 {
            self.smooth_acc_x *= 0.5;
            self.smooth_acc_y *= 0.5;
            self.smooth_acc_z *= 0.5;
            if self.smooth_acc_x.abs() < 0.05 { self.smooth_acc_x = 0.0; }
            if self.smooth_acc_y.abs() < 0.05 { self.smooth_acc_y = 0.0; }
            if self.smooth_acc_z.abs() < 0.05 { self.smooth_acc_z = 0.0; }
        }

        // Inject wheel-synced crash & curb acceleration kicks cleanly on top of smooth base G-forces.
        let crash_g = crash_env * 38.0;
        let curb_y = curb_env * 16.0;
        let acc_x = ((self.smooth_acc_x + self.crash_dir_x * crash_g) * scale).clamp(-65.0, 65.0);
        let acc_y = ((self.smooth_acc_y + curb_y + crash_env * 12.0) * scale).clamp(-65.0, 65.0);
        let acc_z = ((self.smooth_acc_z + self.crash_dir_z * crash_g) * scale).clamp(-65.0, 65.0);

        let (gear, rpm) = derive_gear_and_rpm(inp, self.last_gear);
        self.last_gear = gear;
        put_f32(&mut buf, 16, rpm);

        // Local accelerations (m/s^2): X = right, Y = up, Z = forward.
        put_f32(&mut buf, 20, acc_x);
        put_f32(&mut buf, 24, acc_y);
        put_f32(&mut buf, 28, acc_z);

        // Local velocity (m/s): X = right, Y = up, Z = forward.
        put_f32(&mut buf, 32, lat);
        put_f32(&mut buf, 36, vert);
        put_f32(&mut buf, 40, fwd);

        // Angular velocity (rad/s): X = pitch, Y = yaw, Z = roll.
        put_f32(&mut buf, 44, (d_pitch / dt).clamp(-12.0, 12.0));
        put_f32(&mut buf, 48, yaw_rate);
        put_f32(&mut buf, 52, (d_roll / dt).clamp(-12.0, 12.0));

        // Orientation (rad): Yaw (56), Pitch (60), Roll (64).
        put_f32(&mut buf, 56, clean(inp.yaw));
        put_f32(&mut buf, 60, clean(inp.pitch));
        put_f32(&mut buf, 64, clean(inp.roll));

        // NormalizedSuspensionTravel (68..84): 0.0 (extended/airborne) .. 1.0 (compressed).
        // Left curb (`curb_side < 0`) compresses FL/RL; right curb (`curb_side > 0`) compresses FR/RR.
        let base_susp = if inp.airborne { 0.0 } else { 0.5 };
        let curb_l = if self.curb_side <= 0.0 { curb_env } else { curb_env * 0.2 };
        let curb_r = if self.curb_side >= 0.0 { curb_env } else { curb_env * 0.2 };
        let lat_transfer = (self.smooth_acc_x / 20.0).clamp(-0.22, 0.22);
        let pitch_transfer = (self.smooth_acc_z / 24.0).clamp(-0.20, 0.20);
        let susp = [
            (base_susp + curb_l * 0.45 * scale + crash_env * 0.35 - lat_transfer - pitch_transfer).clamp(0.0, 1.0), // FL
            (base_susp + curb_r * 0.45 * scale + crash_env * 0.35 + lat_transfer - pitch_transfer).clamp(0.0, 1.0), // FR
            (base_susp + curb_l * 0.38 * scale + crash_env * 0.30 - lat_transfer + pitch_transfer).clamp(0.0, 1.0), // RL
            (base_susp + curb_r * 0.38 * scale + crash_env * 0.30 + lat_transfer + pitch_transfer).clamp(0.0, 1.0), // RR
        ];
        put_f32x4(&mut buf, 68, susp);

        // TireSlipRatio (84..100): lateral slip + brake lockup + handbrake rear slip.
        let lat_slip = if spd > 3.0 && !inp.airborne {
            ((lat.abs() / spd.max(5.0) - 0.08).max(0.0) * 2.0 * scale).clamp(0.0, 2.5)
        } else {
            0.0
        };
        let brk_slip = if spd > 4.0 && brk > 0.78 { (brk - 0.78) * 3.2 } else { 0.0 };
        let rear_hb = if spd > 2.0 && hb > 0.5 { 1.4 } else { 0.0 };
        let slip = [
            (lat_slip + brk_slip).clamp(0.0, 2.5),
            (lat_slip + brk_slip).clamp(0.0, 2.5),
            (lat_slip + rear_hb).clamp(0.0, 2.5),
            (lat_slip + rear_hb).clamp(0.0, 2.5),
        ];
        put_f32x4(&mut buf, 84, slip);

        // WheelRotationSpeed (100..116, rad/s assuming ~0.34 m tire radius).
        let w_rad = fwd / 0.34;
        let rear_w = if hb > 0.5 { 0.0 } else { w_rad };
        put_f32x4(&mut buf, 100, [w_rad, w_rad, rear_w, rear_w]);

        // SurfaceRumble (148..164) & WheelOnRumbleStrip (116..132):
        // Subtle 0.025 texture on smooth asphalt so real curb/bump/crash kicks POP cleanly!
        let road_tex = if spd > 2.0 && !inp.airborne {
            (spd / 45.0).clamp(0.0, 1.0) * 0.025
        } else {
            0.0
        };
        let crash_l = if self.crash_dir_x > 0.35 {
            crash_env * 0.95
        } else if self.crash_dir_x < -0.35 {
            crash_env * 0.45
        } else {
            crash_env * 0.90
        };
        let crash_r = if self.crash_dir_x < -0.35 {
            crash_env * 0.95
        } else if self.crash_dir_x > 0.35 {
            crash_env * 0.45
        } else {
            crash_env * 0.90
        };
        let rmb_l = ((road_tex + curb_l * 0.85 + crash_l) * scale).clamp(0.0, 1.0);
        let rmb_r = ((road_tex + curb_r * 0.85 + crash_r) * scale).clamp(0.0, 1.0);

        let on_l = if curb_l > 0.12 || crash_l > 0.25 { 1 } else { 0 };
        let on_r = if curb_r > 0.12 || crash_r > 0.25 { 1 } else { 0 };
        put_i32x4(&mut buf, 116, [on_l, on_r, on_l, on_r]);
        put_f32x4(&mut buf, 148, [rmb_l, rmb_r, rmb_l * 0.9, rmb_r * 0.9]);

        // TireSlipAngle (164..180) & TireCombinedSlip (180..196).
        put_f32x4(&mut buf, 164, [lat_slip, lat_slip, lat_slip, lat_slip]);
        put_f32x4(&mut buf, 180, slip);

        // SuspensionTravelMeters (196..212): 0.0..0.18 m.
        put_f32x4(&mut buf, 196, [susp[0] * 0.18, susp[1] * 0.18, susp[2] * 0.18, susp[3] * 0.18]);

        // Vehicle metadata (212..232).
        put_i32(&mut buf, 212, 1);   // CarOrdinal
        put_i32(&mut buf, 216, 4);   // CarClass (S1)
        put_i32(&mut buf, 220, 700); // CarPerformanceIndex
        put_i32(&mut buf, 224, 1);   // DrivetrainType (RWD)
        put_i32(&mut buf, 228, 8);   // NumCylinders

        // 232..244: 12-byte Forza Horizon extension block (zeroed).

        // Dash block starting at offset 244:
        // PositionX (244), PositionY (248, vertical), PositionZ (252).
        put_f32(&mut buf, 244, clean(inp.pos[0]));
        put_f32(&mut buf, 248, clean(inp.pos[2]));
        put_f32(&mut buf, 252, clean(inp.pos[1]));

        // Speed (256), Power (260), Torque (264).
        put_f32(&mut buf, 256, spd);
        put_f32(&mut buf, 260, thr * (rpm / 7500.0) * 320_000.0);
        put_f32(&mut buf, 264, thr * 480.0);

        // TireTemp (268..284).
        put_f32x4(&mut buf, 268, [85.0, 85.0, 88.0, 88.0]);

        // Boost (284), Fuel (288).
        put_f32(&mut buf, 284, thr * 12.0);
        put_f32(&mut buf, 288, 1.0);

        // Tail input block (315..321):
        buf[315] = (thr * 255.0 + 0.5) as u8;
        buf[316] = (brk * 255.0 + 0.5) as u8;
        buf[317] = (clu * 255.0 + 0.5) as u8;
        buf[318] = (hb * 255.0 + 0.5) as u8;
        buf[319] = gear;
        buf[320] = (steer * 127.0) as i8 as u8;

        buf
    }
}

#[inline]
fn put_i32(buf: &mut [u8; FH5_PACKET_LEN], off: usize, v: i32) {
    buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
}

#[inline]
fn put_u32(buf: &mut [u8; FH5_PACKET_LEN], off: usize, v: u32) {
    buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
}

#[inline]
fn put_f32(buf: &mut [u8; FH5_PACKET_LEN], off: usize, v: f32) {
    let clean = if v.is_finite() { v } else { 0.0 };
    buf[off..off + 4].copy_from_slice(&clean.to_le_bytes());
}

#[inline]
fn put_f32x4(buf: &mut [u8; FH5_PACKET_LEN], off: usize, v: [f32; 4]) {
    put_f32(buf, off, v[0]);
    put_f32(buf, off + 4, v[1]);
    put_f32(buf, off + 8, v[2]);
    put_f32(buf, off + 12, v[3]);
}

#[inline]
fn put_i32x4(buf: &mut [u8; FH5_PACKET_LEN], off: usize, v: [i32; 4]) {
    put_i32(buf, off, v[0]);
    put_i32(buf, off + 4, v[1]);
    put_i32(buf, off + 8, v[2]);
    put_i32(buf, off + 12, v[3]);
}

#[inline]
fn clean(v: f32) -> f32 {
    if v.is_finite() { v } else { 0.0 }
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
    let y = -x / 16.0;
    let p = 1.0 + y * (1.0 + y * (0.5 + y * (0.166_666_67 + y * 0.041_666_668)));
    let p2 = p * p;
    let p4 = p2 * p2;
    let p8 = p4 * p4;
    (p8 * p8).clamp(0.0, 1.0)
}

/// Derives Forza Horizon 5 gear (`0 = R`, `1..=6` forward) with hysteresis so NLR HFS never fires
/// phantom gear-shift kicks near shift thresholds, plus smooth engine RPM (`850..7400`).
fn derive_gear_and_rpm(inp: &ForzaTelemetryInput, prev_gear: u8) -> (u8, f32) {
    const IDLE_RPM: f32 = 850.0;
    const MAX_RPM: f32 = 7500.0;
    const GEAR_TOP_MS: [f32; 6] = [14.0, 24.0, 35.0, 48.0, 62.0, 82.0];

    let fwd = clean(inp.fwd_speed_ms);
    let spd = clean(inp.speed_ms).max(0.0);
    let thr = clean(inp.throttle).clamp(0.0, 1.0);
    let clu = clean(inp.clutch).clamp(0.0, 1.0);

    let gear: u8 = match inp.gear_hint {
        Some(g) if g < 0 => 0,
        Some(g) if g > 0 => (g as u8).min(8),
        _ => {
            if fwd < -0.6 {
                0
            } else {
                let mut g = prev_gear.clamp(1, 6);
                // Upshift at threshold, downshift 2.5 m/s below to prevent oscillation.
                while (g as usize) < GEAR_TOP_MS.len() && spd > GEAR_TOP_MS[(g as usize) - 1] {
                    g += 1;
                }
                while g > 1 && spd < GEAR_TOP_MS[(g as usize) - 2] - 2.5 {
                    g -= 1;
                }
                g
            }
        }
    };

    // Free-revving when stopped or clutch disengaged.
    if clu > 0.65 || (spd < 0.8 && thr > 0.05) {
        let rev = IDLE_RPM + thr * (MAX_RPM - IDLE_RPM - 350.0);
        return (gear, rev.clamp(IDLE_RPM, MAX_RPM));
    }

    let rpm = if gear == 0 {
        let frac = (spd / 16.0).clamp(0.0, 1.0);
        IDLE_RPM + (0.15 * thr + 0.85 * frac) * (5800.0 - IDLE_RPM)
    } else {
        let idx = ((gear as usize).saturating_sub(1)).min(GEAR_TOP_MS.len() - 1);
        let lo = if idx == 0 { 0.0 } else { GEAR_TOP_MS[idx - 1] * 0.62 };
        let hi = GEAR_TOP_MS[idx];
        let frac = ((spd - lo) / (hi - lo).max(1.0)).clamp(0.0, 1.0);
        let base = if idx == 0 { IDLE_RPM } else { 2400.0 };
        base + frac * (7150.0 - base) + thr * 280.0
    };
    (gear, rpm.clamp(IDLE_RPM, MAX_RPM))
}

/// Estimates normalized engine RPM (`0.0..=1.0`, `1.0` = redline) from speed, throttle, clutch & gear
/// using the exact same curve as the HF8 Pro UDP telemetry stream so wheel FFB & HF8 stay 1:1 synced.
pub fn estimate_rpm_norm(
    speed_ms: f32,
    fwd_speed_ms: f32,
    throttle: f32,
    clutch: f32,
    gear_hint: Option<i8>,
    prev_gear: u8,
) -> (u8, f32) {
    let inp = ForzaTelemetryInput {
        speed_ms,
        fwd_speed_ms,
        throttle,
        clutch,
        gear_hint,
        ..ForzaTelemetryInput::default()
    };
    let (g, rpm) = derive_gear_and_rpm(&inp, prev_gear);
    (g, (rpm / 7500.0).clamp(0.0, 1.0))
}

/// Stateless one-shot encoder (convenience wrapper over [`Hf8CueTracker::new`]).
pub fn encode_fh5_packet(inp: &ForzaTelemetryInput) -> [u8; FH5_PACKET_LEN] {
    let mut trk = Hf8CueTracker::new();
    trk.step_and_encode(inp)
}

/// Builds a synthetic Test HF8 Pulse packet at elapsed time `t_s in [0.0, TEST_PULSE_SECS]`
/// so players can verify all 8 HF8 Pro zones right from the menu while parked.
pub fn build_test_pulse_packet(t_s: f32, timestamp_ms: u32, intensity_pct: u16) -> [u8; FH5_PACKET_LEN] {
    let frac = (t_s / TEST_PULSE_SECS).clamp(0.0, 1.0);
    let left_phase = frac < 0.5;
    let inp = ForzaTelemetryInput {
        is_race_on: true,
        timestamp_ms,
        speed_ms: 10.0 + frac * 28.0,
        fwd_speed_ms: 10.0 + frac * 28.0,
        lat_speed_ms: if left_phase { 4.5 } else { -4.5 },
        vert_speed_ms: 0.0,
        dv_fwd: if (frac - 0.5).abs() < 0.12 { -3.2 } else { 0.4 },
        dv_lat: if left_phase { 1.4 } else { -1.4 },
        dv_vert: 1.4,
        d_roll: if left_phase { 0.04 } else { -0.04 },
        d_pitch: 0.02,
        d_yaw: if left_phase { -0.02 } else { 0.02 },
        yaw: 0.0,
        pitch: 0.0,
        roll: 0.0,
        pos: [0.0; 3],
        collided: (frac - 0.5).abs() < 0.10,
        airborne: false,
        steer: if left_phase { -0.45 } else { 0.45 },
        throttle: 0.85,
        brake: 0.0,
        clutch: 0.0,
        handbrake: 0.0,
        gear_hint: Some(if frac < 0.5 { 2 } else { 3 }),
        intensity_pct,
        dt_s: 0.016,
    };
    encode_fh5_packet(&inp)
}

// ---------------------------------------------------------------------------
// Global status & Test HF8 Pulse trigger (called from menu & 60 Hz tick)
// ---------------------------------------------------------------------------

static PACKETS_SENT: AtomicU32 = AtomicU32::new(0);
static SEND_ERRORS: AtomicU32 = AtomicU32::new(0);
static TEST_PULSE_REMAINING_MS: AtomicU32 = AtomicU32::new(0);
static SOCKET_READY: AtomicBool = AtomicBool::new(false);

pub fn request_test_pulse() {
    TEST_PULSE_REMAINING_MS.store((TEST_PULSE_SECS * 1000.0) as u32, Release);
}

pub fn test_pulse_active() -> bool {
    TEST_PULSE_REMAINING_MS.load(Acquire) > 0
}

pub fn status_summary(enabled: bool, ip: [u8; 4], port: u16) -> String {
    if !enabled {
        return String::from("Off");
    }
    let pkts = PACKETS_SENT.load(Relaxed);
    let errs = SEND_ERRORS.load(Relaxed);
    let ip_s = format_ipv4(ip);
    if SOCKET_READY.load(Relaxed) {
        if errs > 0 && pkts == 0 {
            format!("Err -> {ip_s}:{port}")
        } else {
            format!("{ip_s}:{port} ({pkts} pkts)")
        }
    } else {
        format!("Ready {ip_s}:{port}")
    }
}

/// Sends one Forza Horizon 5 UDP packet if enabled (or during Test HF8 Pulse).
pub fn send_packet(ip: [u8; 4], port: u16, pkt: &[u8; FH5_PACKET_LEN]) -> bool {
    winsock::send(ip, port, pkt)
}

/// Advances the optional Test HF8 Pulse sweep by `dt_ms` and sends a synthetic packet if active.
/// Returns `true` if a test-pulse packet was sent this tick.
pub fn tick_test_pulse(ip: [u8; 4], port: u16, intensity_pct: u16, now_ms: u32, dt_ms: u32) -> bool {
    let rem = TEST_PULSE_REMAINING_MS.load(Acquire);
    if rem == 0 {
        return false;
    }
    let next = rem.saturating_sub(dt_ms.max(1));
    TEST_PULSE_REMAINING_MS.store(next, Release);
    let total_ms = (TEST_PULSE_SECS * 1000.0) as u32;
    let elapsed_s = (total_ms.saturating_sub(rem)) as f32 / 1000.0;
    let pkt = if next == 0 {
        encode_fh5_packet(&ForzaTelemetryInput {
            is_race_on: false,
            timestamp_ms: now_ms,
            ..ForzaTelemetryInput::default()
        })
    } else {
        build_test_pulse_packet(elapsed_s, now_ms, intensity_pct)
    };
    send_packet(ip, port, &pkt)
}

pub fn shutdown() {
    TEST_PULSE_REMAINING_MS.store(0, Release);
    winsock::close();
}

// ---------------------------------------------------------------------------
// Dynamic Winsock2 UDP Backend (`ws2_32.dll` via PEB / LoadLibraryW, imports=0)
// ---------------------------------------------------------------------------

#[cfg(all(target_os = "windows", target_arch = "x86_64"))]
mod winsock {
    use super::*;
    use alloc::vec::Vec;
    use core::sync::atomic::AtomicUsize;
    use viper::host::{find_export, find_module, resolve_proc};

    const AF_INET: i32 = 2;
    const SOCK_DGRAM: i32 = 2;
    const IPPROTO_UDP: i32 = 17;
    const INVALID_SOCKET: usize = !0usize;

    #[repr(C)]
    struct WsaData {
        _raw: [u8; 408],
    }

    #[repr(C)]
    struct SockAddrIn {
        sin_family: u16,
        sin_port: u16,
        sin_addr: [u8; 4],
        sin_zero: [u8; 8],
    }

    type LoadLibraryW = unsafe extern "system" fn(*const u16) -> *const u8;
    type WsaStartupFn = unsafe extern "system" fn(u16, *mut WsaData) -> i32;
    type SocketFn = unsafe extern "system" fn(i32, i32, i32) -> usize;
    type SendToFn = unsafe extern "system" fn(usize, *const u8, i32, i32, *const SockAddrIn, i32) -> i32;
    type CloseSocketFn = unsafe extern "system" fn(usize) -> i32;

    static SOCK: AtomicUsize = AtomicUsize::new(INVALID_SOCKET);
    static SENDTO_PTR: AtomicUsize = AtomicUsize::new(0);
    static CLOSESOCK_PTR: AtomicUsize = AtomicUsize::new(0);
    static INIT_FAILED: AtomicBool = AtomicBool::new(false);

    unsafe fn load_ws2_32() -> Option<*const u8> {
        if let Some(m) = find_module("ws2_32.dll") {
            return Some(m);
        }
        let load_ptr = resolve_proc("kernel32.dll", "LoadLibraryW")?;
        let load: LoadLibraryW = core::mem::transmute(load_ptr);
        let mut wide: Vec<u16> = "ws2_32.dll".encode_utf16().collect();
        wide.push(0);
        let m = load(wide.as_ptr());
        (!m.is_null()).then_some(m)
    }

    fn ensure_socket() -> Option<(usize, SendToFn)> {
        let existing = SOCK.load(Acquire);
        let sendto_addr = SENDTO_PTR.load(Acquire);
        if existing != INVALID_SOCKET && sendto_addr != 0 {
            let f: SendToFn = unsafe { core::mem::transmute(sendto_addr) };
            return Some((existing, f));
        }
        if INIT_FAILED.load(Acquire) {
            return None;
        }
        unsafe {
            let Some(ws2) = load_ws2_32() else {
                INIT_FAILED.store(true, Release);
                return None;
            };
            let Some(wsa_startup_p) = find_export(ws2, "WSAStartup") else {
                INIT_FAILED.store(true, Release);
                return None;
            };
            let Some(socket_p) = find_export(ws2, "socket") else {
                INIT_FAILED.store(true, Release);
                return None;
            };
            let Some(sendto_p) = find_export(ws2, "sendto") else {
                INIT_FAILED.store(true, Release);
                return None;
            };
            let closesock_p = find_export(ws2, "closesocket").map(|p| p as usize).unwrap_or(0);

            let wsa_startup: WsaStartupFn = core::mem::transmute(wsa_startup_p);
            let socket_fn: SocketFn = core::mem::transmute(socket_p);

            let mut wsa = WsaData { _raw: [0u8; 408] };
            let _ = wsa_startup(0x0202, &mut wsa);
            let s = socket_fn(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
            if s == INVALID_SOCKET {
                SEND_ERRORS.fetch_add(1, Relaxed);
                return None;
            }
            SOCK.store(s, Release);
            SENDTO_PTR.store(sendto_p as usize, Release);
            CLOSESOCK_PTR.store(closesock_p, Release);
            SOCKET_READY.store(true, Release);
            let sendto: SendToFn = core::mem::transmute(sendto_p);
            Some((s, sendto))
        }
    }

    pub fn send(ip: [u8; 4], port: u16, pkt: &[u8; FH5_PACKET_LEN]) -> bool {
        let Some((s, sendto)) = ensure_socket() else {
            return false;
        };
        let addr = SockAddrIn {
            sin_family: AF_INET as u16,
            sin_port: port.to_be(),
            sin_addr: ip,
            sin_zero: [0u8; 8],
        };
        let sent = unsafe {
            sendto(
                s,
                pkt.as_ptr(),
                pkt.len() as i32,
                0,
                &addr,
                core::mem::size_of::<SockAddrIn>() as i32,
            )
        };
        if sent == pkt.len() as i32 {
            PACKETS_SENT.fetch_add(1, Relaxed);
            true
        } else {
            SEND_ERRORS.fetch_add(1, Relaxed);
            false
        }
    }

    pub fn close() {
        let s = SOCK.swap(INVALID_SOCKET, AcqRel);
        SOCKET_READY.store(false, Release);
        if s != INVALID_SOCKET {
            let p = CLOSESOCK_PTR.load(Acquire);
            if p != 0 {
                unsafe {
                    let close_fn: CloseSocketFn = core::mem::transmute(p);
                    let _ = close_fn(s);
                }
            }
        }
    }
}

#[cfg(not(all(target_os = "windows", target_arch = "x86_64")))]
mod winsock {
    use super::*;
    pub fn send(_ip: [u8; 4], _port: u16, _pkt: &[u8; FH5_PACKET_LEN]) -> bool {
        SOCKET_READY.store(true, Release);
        PACKETS_SENT.fetch_add(1, Relaxed);
        true
    }
    pub fn close() {
        SOCKET_READY.store(false, Release);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ffb::{FfbEngine, FfbSettings, Telemetry};

    fn read_i32(b: &[u8; FH5_PACKET_LEN], off: usize) -> i32 {
        i32::from_le_bytes(b[off..off + 4].try_into().unwrap())
    }
    fn read_u32(b: &[u8; FH5_PACKET_LEN], off: usize) -> u32 {
        u32::from_le_bytes(b[off..off + 4].try_into().unwrap())
    }
    fn read_f32(b: &[u8; FH5_PACKET_LEN], off: usize) -> f32 {
        f32::from_le_bytes(b[off..off + 4].try_into().unwrap())
    }

    #[test]
    fn fh5_packet_size_and_all_key_offsets_match_spec() {
        let inp = ForzaTelemetryInput {
            is_race_on: true,
            timestamp_ms: 0x1234_5678,
            speed_ms: 30.0,
            fwd_speed_ms: 29.5,
            lat_speed_ms: 2.5,
            vert_speed_ms: 0.2,
            dv_fwd: -0.4,
            dv_lat: 0.32,
            dv_vert: 0.8,
            d_roll: 0.03,
            d_pitch: -0.01,
            d_yaw: -0.015,
            yaw: 0.5,
            pitch: 0.1,
            roll: -0.05,
            pos: [100.0, 200.0, 15.0],
            collided: false,
            airborne: false,
            steer: -0.5,
            throttle: 1.0,
            brake: 0.2,
            clutch: 0.0,
            handbrake: 0.0,
            gear_hint: Some(3),
            intensity_pct: 100,
            dt_s: 0.016,
        };
        let pkt = encode_fh5_packet(&inp);
        assert_eq!(pkt.len(), 324);

        // Sled header offsets
        assert_eq!(read_i32(&pkt, 0), 1); // IsRaceOn
        assert_eq!(read_u32(&pkt, 4), 0x1234_5678); // TimestampMS
        assert_eq!(read_f32(&pkt, 8), 7500.0); // EngineMaxRpm
        assert_eq!(read_f32(&pkt, 12), 850.0); // EngineIdleRpm
        let rpm = read_f32(&pkt, 16); // CurrentEngineRpm
        assert!(rpm > 2400.0 && rpm <= 7500.0, "unexpected rpm: {rpm}");

        // VelocityX/Y/Z (32, 36, 40)
        assert_eq!(read_f32(&pkt, 32), 2.5);
        assert_eq!(read_f32(&pkt, 36), 0.2);
        assert_eq!(read_f32(&pkt, 40), 29.5);

        // Orientation Yaw/Pitch/Roll (56, 60, 64)
        assert_eq!(read_f32(&pkt, 56), 0.5);
        assert_eq!(read_f32(&pkt, 60), 0.1);
        assert_eq!(read_f32(&pkt, 64), -0.05);

        // WheelRotationSpeed (100..116)
        assert!((read_f32(&pkt, 100) - (29.5 / 0.34)).abs() < 0.01);

        // Directional curb rumble: positive d_roll (left wheel up) -> left rumble > right rumble
        let rmb_fl = read_f32(&pkt, 148);
        let rmb_fr = read_f32(&pkt, 152);
        assert!(rmb_fl > rmb_fr, "expected left curb rumble > right: fl={rmb_fl} fr={rmb_fr}");
        assert_eq!(read_i32(&pkt, 116), 1); // WheelOnRumbleStrip FL

        // Dash block after 12-byte Horizon gap (232..244)
        assert_eq!(read_f32(&pkt, 244), 100.0); // PositionX
        assert_eq!(read_f32(&pkt, 248), 15.0);  // PositionY (vertical)
        assert_eq!(read_f32(&pkt, 252), 200.0); // PositionZ
        assert_eq!(read_f32(&pkt, 256), 30.0);  // Speed (m/s)

        // Tail controls block (315..321)
        assert_eq!(pkt[315], 255); // Accel
        assert_eq!(pkt[316], 51);  // Brake (~0.2 * 255)
        assert_eq!(pkt[317], 0);   // Clutch
        assert_eq!(pkt[318], 0);   // HandBrake
        assert_eq!(pkt[319], 3);   // Gear
        let steer_i8 = pkt[320] as i8;
        assert!((-64..=-63).contains(&steer_i8), "unexpected steer byte: {steer_i8}");
    }

    #[test]
    fn paused_or_on_foot_sends_is_race_on_zero_and_ipv4_round_trips() {
        let pkt = encode_fh5_packet(&ForzaTelemetryInput {
            is_race_on: false,
            timestamp_ms: 999,
            speed_ms: 40.0,
            ..ForzaTelemetryInput::default()
        });
        assert_eq!(read_i32(&pkt, 0), 0);
        assert_eq!(read_u32(&pkt, 4), 999);
        assert_eq!(read_f32(&pkt, 256), 0.0);

        assert_eq!(parse_ipv4("127.0.0.1"), Some([127, 0, 0, 1]));
        assert_eq!(parse_ipv4("192.168.1.42"), Some([192, 168, 1, 42]));
        assert_eq!(parse_ipv4("999.0.0.1"), None);
        assert_eq!(parse_ipv4("127.0.1"), None);
        assert_eq!(format_ipv4([127, 0, 0, 1]), "127.0.0.1");

        let pulse = build_test_pulse_packet(0.3, 1234, 150);
        assert_eq!(read_i32(&pulse, 0), 1);
        assert!(read_f32(&pulse, 16) > 2000.0);
        assert!(read_f32(&pulse, 148) > 0.3);
    }

    #[test]
    fn hf8_tracker_aligns_1_to_1_with_wheel_ffb_on_curbs_crashes_cornering_and_standstill() {
        let mut trk = Hf8CueTracker::new();
        let mut ffb_eng = FfbEngine::new();
        let ffb_cfg = FfbSettings {
            enabled: true,
            strength_pct: 100,
            centering_pct: 0,
            center_boost_pct: 0,
            rumble_pct: 0,
            impact_pct: 100,
            engine_pct: 0,
            rpm_vib_pct: 0,
            shift_enabled: true,
            shift_pct: 70,
            invert: false,
        };

        // 1. Standstill must be completely silent (no phantom vibration or rumble).
        let still = ForzaTelemetryInput {
            is_race_on: true,
            timestamp_ms: 16,
            speed_ms: 0.0,
            dv_vert: 0.9,
            d_roll: 0.03,
            collided: true,
            intensity_pct: 100,
            dt_s: 0.016,
            ..ForzaTelemetryInput::default()
        };
        let still_pkt = trk.step_and_encode(&still);
        assert_eq!(read_f32(&still_pkt, 20), 0.0);
        assert_eq!(read_f32(&still_pkt, 24), 0.0);
        assert_eq!(read_f32(&still_pkt, 28), 0.0);
        assert_eq!(read_f32(&still_pkt, 148), 0.0);
        assert_eq!(read_i32(&still_pkt, 116), 0);

        // 2. Smooth cruise stays quiet (< 0.05 surface rumble, no rumble strip).
        let smooth = ForzaTelemetryInput {
            is_race_on: true,
            timestamp_ms: 32,
            speed_ms: 20.0,
            fwd_speed_ms: 20.0,
            intensity_pct: 100,
            dt_s: 0.016,
            ..ForzaTelemetryInput::default()
        };
        let smooth_pkt = trk.step_and_encode(&smooth);
        assert!(read_f32(&smooth_pkt, 148) < 0.04);
        assert_eq!(read_i32(&smooth_pkt, 116), 0);
        assert_eq!(read_i32(&smooth_pkt, 120), 0);

        // 3. Right-side curb hit (`d_roll < 0`, `dv_vert = 1.3`) triggers BOTH wheel FFB and HF8 right zone,
        //    and holds for >= 48 ms so ERM motors spin up crisply before decaying.
        let right_curb = ForzaTelemetryInput {
            is_race_on: true,
            timestamp_ms: 48,
            speed_ms: 12.0,
            fwd_speed_ms: 12.0,
            dv_vert: 1.3,
            d_roll: -0.035,
            intensity_pct: 100,
            dt_s: 0.016,
            ..ForzaTelemetryInput::default()
        };
        let ffb_curb = ffb_eng.step(
            ffb_cfg,
            &Telemetry {
                driving: true,
                speed_ms: 12.0,
                fwd_speed_ms: 12.0,
                dv_vert: 1.3,
                d_roll: -0.035,
                seq: 1,
                ..Telemetry::default()
            },
            0.0,
            0.016,
        );
        let curb_pkt = trk.step_and_encode(&right_curb);
        assert!(ffb_curb.impact < -0.10, "wheel FFB should kick on right curb");
        let rmb_fl = read_f32(&curb_pkt, 148);
        let rmb_fr = read_f32(&curb_pkt, 152);
        assert!(rmb_fr > rmb_fl && rmb_fr > 0.25, "HF8 right curb rumble must lead left: fl={rmb_fl} fr={rmb_fr}");
        assert_eq!(read_i32(&curb_pkt, 120), 1); // FR WheelOnRumbleStrip
        assert!(read_f32(&curb_pkt, 72) > read_f32(&curb_pkt, 68), "FR suspension must compress more than FL");

        // 3 frames later (~48 ms): curb envelope is still active for ERM motor spin-up!
        let mut later_pkt = curb_pkt;
        for step in 1..=3 {
            later_pkt = trk.step_and_encode(&ForzaTelemetryInput {
                timestamp_ms: 48 + step * 16,
                ..smooth
            });
        }
        assert!(read_f32(&later_pkt, 152) > 0.08, "curb pulse should hold across >=48 ms for HF8 ERM motors");

        // 4. Forza cornering G-force sign convention:
        //    Turning LEFT (`d_yaw < 0`) -> positive AccelerationX (pushes driver right).
        //    Turning RIGHT (`d_yaw > 0`) -> negative AccelerationX (pushes driver left).
        let mut trk_l = Hf8CueTracker::new();
        let mut trk_r = Hf8CueTracker::new();
        let mut pkt_l = [0u8; FH5_PACKET_LEN];
        let mut pkt_r = [0u8; FH5_PACKET_LEN];
        for i in 1..=10 {
            pkt_l = trk_l.step_and_encode(&ForzaTelemetryInput {
                is_race_on: true,
                timestamp_ms: i * 16,
                speed_ms: 20.0,
                fwd_speed_ms: 20.0,
                d_yaw: -0.01,
                intensity_pct: 100,
                dt_s: 0.016,
                ..ForzaTelemetryInput::default()
            });
            pkt_r = trk_r.step_and_encode(&ForzaTelemetryInput {
                is_race_on: true,
                timestamp_ms: i * 16,
                speed_ms: 20.0,
                fwd_speed_ms: 20.0,
                d_yaw: 0.01,
                intensity_pct: 100,
                dt_s: 0.016,
                ..ForzaTelemetryInput::default()
            });
        }
        assert!(read_f32(&pkt_l, 20) > 5.0, "left turn must produce positive AccelerationX");
        assert!(read_f32(&pkt_r, 20) < -5.0, "right turn must produce negative AccelerationX");

        // 5. Wall/crash impact triggers strong longitudinal deceleration & rumble in lockstep with wheel FFB.
        let mut trk_c = Hf8CueTracker::new();
        let crash_pkt = trk_c.step_and_encode(&ForzaTelemetryInput {
            is_race_on: true,
            timestamp_ms: 500,
            speed_ms: 8.0,
            fwd_speed_ms: 8.0,
            dv_fwd: -7.5,
            dv_lat: 2.0,
            collided: true,
            intensity_pct: 100,
            dt_s: 0.016,
            ..ForzaTelemetryInput::default()
        });
        assert!(read_f32(&crash_pkt, 28) < -20.0, "crash must produce sharp negative AccelerationZ");
        assert!(read_f32(&crash_pkt, 148) > 0.5, "crash must fire strong HF8 rumble");
    }
}
