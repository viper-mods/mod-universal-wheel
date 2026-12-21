//! Opt-in 60 Hz Forza Horizon 5 "Data Out" (324-byte Dash) UDP telemetry broadcaster
//! for Next Level Racing HF8 Pro (NLR HFS), SimHub ShakeIt Motors, dashboards & bass shakers.
//!
//! - Uses `ws2_32.dll` dynamically resolved via PEB / `kernel32!LoadLibraryW` so strict VIper PE
//!   invariants remain 100% zero static imports (`imports=0`).
//! - Default target: `127.0.0.1:4123` (Next Level Racing HFS default Forza Horizon 5 UDP port).
//! - Off by default (`hf8_udp_enabled = false`); zero network activity unless explicitly enabled.

#![cfg_attr(not(all(target_os = "windows", target_arch = "x86_64")), allow(dead_code))]

use alloc::format;
use alloc::string::String;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering::*};

/// Exact Forza Horizon 4/5 "Data Out" Dash UDP packet size (232-byte Sled + 12-byte Horizon + 80-byte Dash).
pub const FH5_PACKET_LEN: usize = 324;
/// Default Next Level Racing HFS UDP port for Forza Horizon 5.
pub const DEFAULT_NLR_HFS_PORT: u16 = 4123;
/// Common UDP presets cycled in the in-game menu.
pub const UDP_PORT_PRESETS: [u16; 4] = [4123, 5300, 5301, 5555];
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
    pub d_roll: f32,
    pub d_pitch: f32,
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

/// Derives Forza Horizon 5 gear (`0 = R`, `1..=6` forward) and smooth engine RPM (`850..7400`).
fn derive_gear_and_rpm(inp: &ForzaTelemetryInput) -> (u8, f32) {
    const IDLE_RPM: f32 = 850.0;
    const MAX_RPM: f32 = 7500.0;
    // Speed thresholds (m/s) for 6-speed street/sports car shift curve.
    const GEAR_TOP_MS: [f32; 6] = [14.0, 24.0, 35.0, 48.0, 62.0, 82.0];

    let fwd = clean(inp.fwd_speed_ms);
    let spd = clean(inp.speed_ms).max(0.0);
    let thr = clean(inp.throttle).clamp(0.0, 1.0);
    let clu = clean(inp.clutch).clamp(0.0, 1.0);

    let gear: u8 = match inp.gear_hint {
        Some(g) if g < 0 => 0,
        Some(g) if g > 0 => (g as u8).min(8),
        _ => {
            if fwd < -0.5 {
                0
            } else if spd < GEAR_TOP_MS[0] {
                1
            } else if spd < GEAR_TOP_MS[1] {
                2
            } else if spd < GEAR_TOP_MS[2] {
                3
            } else if spd < GEAR_TOP_MS[3] {
                4
            } else if spd < GEAR_TOP_MS[4] {
                5
            } else {
                6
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

/// Encodes [`ForzaTelemetryInput`] into a little-endian 324-byte Forza Horizon 5 "Data Out" packet.
pub fn encode_fh5_packet(inp: &ForzaTelemetryInput) -> [u8; FH5_PACKET_LEN] {
    let mut buf = [0u8; FH5_PACKET_LEN];

    // Sled header: IsRaceOn (0), TimestampMS (4), EngineMaxRpm (8), EngineIdleRpm (12), CurrentEngineRpm (16).
    put_i32(&mut buf, 0, if inp.is_race_on { 1 } else { 0 });
    put_u32(&mut buf, 4, inp.timestamp_ms);
    put_f32(&mut buf, 8, 7500.0);
    put_f32(&mut buf, 12, 850.0);

    if !inp.is_race_on {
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
    let thr = clean(inp.throttle).clamp(0.0, 1.0);
    let brk = clean(inp.brake).clamp(0.0, 1.0);
    let clu = clean(inp.clutch).clamp(0.0, 1.0);
    let hb = clean(inp.handbrake).clamp(0.0, 1.0);
    let steer = clean(inp.steer).clamp(-1.0, 1.0);

    let (gear, rpm) = derive_gear_and_rpm(inp);
    put_f32(&mut buf, 16, rpm);

    // Local accelerations (m/s^2): X = right, Y = up, Z = forward.
    // Amplify crash/collision impulses cleanly for crisp seat impact feedback.
    let crash_boost = if inp.collided { 1.45 } else { 1.0 };
    let acc_x = ((dv_l / dt) * scale * crash_boost).clamp(-65.0, 65.0);
    let acc_y = ((dv_v / dt) * scale * crash_boost).clamp(-65.0, 65.0);
    let acc_z = ((dv_f / dt) * scale * crash_boost).clamp(-65.0, 65.0);
    put_f32(&mut buf, 20, acc_x);
    put_f32(&mut buf, 24, acc_y);
    put_f32(&mut buf, 28, acc_z);

    // Local velocity (m/s): X = right, Y = up, Z = forward.
    put_f32(&mut buf, 32, lat);
    put_f32(&mut buf, 36, vert);
    put_f32(&mut buf, 40, fwd);

    // Angular velocity (rad/s): X = pitch, Y = yaw, Z = roll.
    let yaw_rate = if spd > 1.5 { (lat / spd).clamp(-3.0, 3.0) } else { 0.0 };
    put_f32(&mut buf, 44, (d_pitch / dt).clamp(-12.0, 12.0));
    put_f32(&mut buf, 48, yaw_rate);
    put_f32(&mut buf, 52, (d_roll / dt).clamp(-12.0, 12.0));

    // Orientation (rad): Yaw (56), Pitch (60), Roll (64).
    put_f32(&mut buf, 56, clean(inp.yaw));
    put_f32(&mut buf, 60, clean(inp.pitch));
    put_f32(&mut buf, 64, clean(inp.roll));

    // NormalizedSuspensionTravel (68..84): 0.0 (airborne/extended) .. 1.0 (compressed).
    let base_susp = if inp.airborne { 0.0 } else { 0.5 };
    let v_comp = (dv_v * 0.25 * scale).clamp(-0.45, 0.45);
    let roll_comp = (d_roll * 4.5 * scale).clamp(-0.35, 0.35);
    let pitch_comp = (d_pitch * 4.5 * scale).clamp(-0.35, 0.35);
    let susp = [
        (base_susp + v_comp + roll_comp - pitch_comp).clamp(0.0, 1.0), // FL
        (base_susp + v_comp - roll_comp - pitch_comp).clamp(0.0, 1.0), // FR
        (base_susp + v_comp + roll_comp + pitch_comp).clamp(0.0, 1.0), // RL
        (base_susp + v_comp - roll_comp + pitch_comp).clamp(0.0, 1.0), // RR
    ];
    put_f32x4(&mut buf, 68, susp);

    // TireSlipRatio (84..100): lateral slip + brake lockup + handbrake rear slip.
    let lat_slip = if spd > 2.5 && !inp.airborne {
        (lat.abs() / spd.max(4.0) * 1.8 * scale).clamp(0.0, 2.5)
    } else {
        0.0
    };
    let brk_slip = if spd > 4.0 && brk > 0.75 { (brk - 0.75) * 3.0 } else { 0.0 };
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

    // Curb / bump / collision surface rumble (left vs right directional via `d_roll`).
    let curb_vert = if spd > 1.2 && !inp.airborne {
        ((dv_v.abs() - 0.35).max(0.0) * 0.75).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let curb_roll = if spd > 1.2 && !inp.airborne {
        ((d_roll.abs() - 0.014).max(0.0) * 14.0).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let crash_rmb = if inp.collided && (spd > 1.2 || dv_f.abs() > 1.0 || dv_l.abs() > 1.0) {
        0.9
    } else {
        0.0
    };
    let road_tex = if spd > 1.5 && !inp.airborne {
        (spd / 45.0).clamp(0.0, 1.0) * 0.14
    } else {
        0.0
    };
    let left_bias = if d_roll > 0.008 { 1.0 } else if d_roll < -0.008 { 0.25 } else { 1.0 };
    let right_bias = if d_roll < -0.008 { 1.0 } else if d_roll > 0.008 { 0.25 } else { 1.0 };
    let bump_l = (curb_vert.max(curb_roll) * left_bias).max(crash_rmb);
    let bump_r = (curb_vert.max(curb_roll) * right_bias).max(crash_rmb);
    let rmb_l = ((road_tex + bump_l) * scale).clamp(0.0, 1.5);
    let rmb_r = ((road_tex + bump_r) * scale).clamp(0.0, 1.5);

    // WheelOnRumbleStrip (116..132, i32 0 or 1).
    let on_l = if bump_l > 0.18 { 1 } else { 0 };
    let on_r = if bump_r > 0.18 { 1 } else { 0 };
    put_i32x4(&mut buf, 116, [on_l, on_r, on_l, on_r]);

    // WheelInPuddleDepth (132..148) stays 0.0.
    // SurfaceRumble (148..164, f32 FL/FR/RL/RR).
    put_f32x4(&mut buf, 148, [rmb_l, rmb_r, rmb_l * 0.9, rmb_r * 0.9]);

    // TireSlipAngle (164..180) & TireCombinedSlip (180..196).
    put_f32x4(&mut buf, 164, [lat_slip, lat_slip, lat_slip, lat_slip]);
    put_f32x4(&mut buf, 180, slip);

    // SuspensionTravelMeters (196..212): 0.0..0.20 m.
    put_f32x4(&mut buf, 196, [susp[0] * 0.18, susp[1] * 0.18, susp[2] * 0.18, susp[3] * 0.18]);

    // Vehicle metadata (212..232).
    put_i32(&mut buf, 212, 1);   // CarOrdinal
    put_i32(&mut buf, 216, 4);   // CarClass (S1)
    put_i32(&mut buf, 220, 700); // CarPerformanceIndex
    put_i32(&mut buf, 224, 1);   // DrivetrainType (RWD)
    put_i32(&mut buf, 228, 8);   // NumCylinders

    // 232..244: 12-byte Forza Horizon extension block (zeroed).

    // Dash block starting at offset 244:
    // PositionX (244), PositionY (248), PositionZ (252).
    put_f32(&mut buf, 244, clean(inp.pos[0]));
    put_f32(&mut buf, 248, clean(inp.pos[2])); // Y = vertical in Forza
    put_f32(&mut buf, 252, clean(inp.pos[1]));

    // Speed (256), Power (260), Torque (264).
    put_f32(&mut buf, 256, spd);
    put_f32(&mut buf, 260, thr * (rpm / 7500.0) * 320_000.0);
    put_f32(&mut buf, 264, thr * 480.0);

    // TireTemp (268..284, Fahrenheit-ish/Celsius nominal 85.0).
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

pub fn packets_sent() -> u32 {
    PACKETS_SENT.load(Relaxed)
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
        // Send final IsRaceOn=0 packet so HF8 Pro cleanly stops vibrating.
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

        // AccelerationX/Y/Z (20, 24, 28)
        assert!((read_f32(&pkt, 20) - 20.0).abs() < 0.1);
        assert!((read_f32(&pkt, 24) - 50.0).abs() < 0.1);
        assert!((read_f32(&pkt, 28) - (-25.0)).abs() < 0.1);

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

        // Directional curb rumble: positive d_roll -> left rumble > right rumble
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

        // Test HF8 Pulse produces active multi-zone telemetry
        let pulse = build_test_pulse_packet(0.3, 1234, 150);
        assert_eq!(read_i32(&pulse, 0), 1);
        assert!(read_f32(&pulse, 16) > 2000.0);
        assert!(read_f32(&pulse, 148) > 0.3);
    }
}
