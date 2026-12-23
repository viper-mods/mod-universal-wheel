//! Wheel & pedal axis math, auto-calibration, live Move-to-Bind / Press-to-Bind learning,
//! Manual Transmission paddle presets, and persistent configuration (`store.txt` + `viper.toml`).

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;

use crate::devices::{self, DeviceKey, InputDevice};
use crate::hid;

/// The 5 analog driving axes supported by Universal Wheel & Pedals.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum AxisRole {
    Steering = 0,
    Throttle = 1,
    Brake = 2,
    Clutch = 3,
    Handbrake = 4,
}

impl AxisRole {
    pub const ALL: [AxisRole; 5] = [
        AxisRole::Steering,
        AxisRole::Throttle,
        AxisRole::Brake,
        AxisRole::Clutch,
        AxisRole::Handbrake,
    ];

    pub fn key(self) -> &'static str {
        match self {
            AxisRole::Steering => "steer",
            AxisRole::Throttle => "throttle",
            AxisRole::Brake => "brake",
            AxisRole::Clutch => "clutch",
            AxisRole::Handbrake => "handbrake",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            AxisRole::Steering => "Steering",
            AxisRole::Throttle => "Throttle Pedal",
            AxisRole::Brake => "Brake Pedal",
            AxisRole::Clutch => "Clutch Pedal",
            AxisRole::Handbrake => "Handbrake Axis",
        }
    }

    pub fn prompt(self) -> &'static str {
        match self {
            AxisRole::Steering => "Turn wheel left/right...",
            AxisRole::Throttle => "Press gas pedal fully...",
            AxisRole::Brake => "Press brake pedal fully...",
            AxisRole::Clutch => "Press clutch pedal fully...",
            AxisRole::Handbrake => "Pull handbrake...",
        }
    }

    pub fn is_bidirectional(self) -> bool {
        matches!(self, AxisRole::Steering)
    }
}

/// The 23 bindable wheel/shifter/button-box digital actions (11 driving + 9 H-pattern gears + 3 MT toggles).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum ButtonRole {
    ShiftUp = 0,
    ShiftDown = 1,
    Handbrake = 2,
    Horn = 3,
    LookBehind = 4,
    Camera = 5,
    Headlights = 6,
    GearReverse = 7,
    Gear1 = 8,
    Gear2 = 9,
    Gear3 = 10,
    Gear4 = 11,
    Gear5 = 12,
    Gear6 = 13,
    Gear7 = 14,
    Gear8 = 15,
    TransMode = 16,
    RangeToggle = 17,
    SplitterToggle = 18,
    Nitro = 19,
    Radio = 20,
    SignalLeft = 21,
    SignalRight = 22,
}

impl ButtonRole {
    pub const COUNT: usize = 23;

    pub const ALL: [ButtonRole; 23] = [
        ButtonRole::ShiftUp,
        ButtonRole::ShiftDown,
        ButtonRole::Handbrake,
        ButtonRole::Horn,
        ButtonRole::LookBehind,
        ButtonRole::Camera,
        ButtonRole::Headlights,
        ButtonRole::SignalLeft,
        ButtonRole::SignalRight,
        ButtonRole::Radio,
        ButtonRole::Nitro,
        ButtonRole::GearReverse,
        ButtonRole::Gear1,
        ButtonRole::Gear2,
        ButtonRole::Gear3,
        ButtonRole::Gear4,
        ButtonRole::Gear5,
        ButtonRole::Gear6,
        ButtonRole::Gear7,
        ButtonRole::Gear8,
        ButtonRole::TransMode,
        ButtonRole::RangeToggle,
        ButtonRole::SplitterToggle,
    ];

    /// General wheel/button-box actions shown in the `Bind Buttons` submenu.
    pub const GENERAL: [ButtonRole; 14] = [
        ButtonRole::ShiftUp,
        ButtonRole::ShiftDown,
        ButtonRole::Handbrake,
        ButtonRole::Horn,
        ButtonRole::LookBehind,
        ButtonRole::Camera,
        ButtonRole::Headlights,
        ButtonRole::SignalLeft,
        ButtonRole::SignalRight,
        ButtonRole::Radio,
        ButtonRole::Nitro,
        ButtonRole::TransMode,
        ButtonRole::RangeToggle,
        ButtonRole::SplitterToggle,
    ];

    /// Direct H-pattern shifter gate buttons (`R`, `1..=8`) shown in the `H-Pattern Shifter` submenu.
    pub const SHIFTER: [ButtonRole; 9] = [
        ButtonRole::GearReverse,
        ButtonRole::Gear1,
        ButtonRole::Gear2,
        ButtonRole::Gear3,
        ButtonRole::Gear4,
        ButtonRole::Gear5,
        ButtonRole::Gear6,
        ButtonRole::Gear7,
        ButtonRole::Gear8,
    ];

    pub fn h_gear(self) -> Option<i8> {
        match self {
            ButtonRole::GearReverse => Some(-1),
            ButtonRole::Gear1 => Some(1),
            ButtonRole::Gear2 => Some(2),
            ButtonRole::Gear3 => Some(3),
            ButtonRole::Gear4 => Some(4),
            ButtonRole::Gear5 => Some(5),
            ButtonRole::Gear6 => Some(6),
            ButtonRole::Gear7 => Some(7),
            ButtonRole::Gear8 => Some(8),
            _ => None,
        }
    }

    pub fn is_mt_role(self) -> bool {
        matches!(
            self,
            ButtonRole::ShiftUp
                | ButtonRole::ShiftDown
                | ButtonRole::GearReverse
                | ButtonRole::Gear1
                | ButtonRole::Gear2
                | ButtonRole::Gear3
                | ButtonRole::Gear4
                | ButtonRole::Gear5
                | ButtonRole::Gear6
                | ButtonRole::Gear7
                | ButtonRole::Gear8
                | ButtonRole::TransMode
                | ButtonRole::RangeToggle
                | ButtonRole::SplitterToggle
        )
    }

    pub fn key(self) -> &'static str {
        match self {
            ButtonRole::ShiftUp => "shift_up",
            ButtonRole::ShiftDown => "shift_down",
            ButtonRole::Handbrake => "handbrake",
            ButtonRole::Horn => "horn",
            ButtonRole::LookBehind => "look_behind",
            ButtonRole::Camera => "camera",
            ButtonRole::Headlights => "headlights",
            ButtonRole::SignalLeft => "signal_left",
            ButtonRole::SignalRight => "signal_right",
            ButtonRole::Radio => "radio",
            ButtonRole::Nitro => "nitro",
            ButtonRole::GearReverse => "gear_r",
            ButtonRole::Gear1 => "gear_1",
            ButtonRole::Gear2 => "gear_2",
            ButtonRole::Gear3 => "gear_3",
            ButtonRole::Gear4 => "gear_4",
            ButtonRole::Gear5 => "gear_5",
            ButtonRole::Gear6 => "gear_6",
            ButtonRole::Gear7 => "gear_7",
            ButtonRole::Gear8 => "gear_8",
            ButtonRole::TransMode => "trans_mode",
            ButtonRole::RangeToggle => "range_toggle",
            ButtonRole::SplitterToggle => "splitter_toggle",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            ButtonRole::ShiftUp => "Shift Up (Paddle +)",
            ButtonRole::ShiftDown => "Shift Down (Paddle -)",
            ButtonRole::Handbrake => "Handbrake Button",
            ButtonRole::Horn => "Horn",
            ButtonRole::LookBehind => "Look Behind",
            ButtonRole::Camera => "Camera Switch",
            ButtonRole::Headlights => "Headlights",
            ButtonRole::SignalLeft => "Left Turn Signal",
            ButtonRole::SignalRight => "Right Turn Signal",
            ButtonRole::Radio => "Radio (Tap/Wheel)",
            ButtonRole::Nitro => "Nitro / Boost",
            ButtonRole::GearReverse => "Reverse (R)",
            ButtonRole::Gear1 => "1st Gear",
            ButtonRole::Gear2 => "2nd Gear",
            ButtonRole::Gear3 => "3rd Gear",
            ButtonRole::Gear4 => "4th Gear",
            ButtonRole::Gear5 => "5th Gear",
            ButtonRole::Gear6 => "6th Gear",
            ButtonRole::Gear7 => "7th Gear",
            ButtonRole::Gear8 => "8th Gear",
            ButtonRole::TransMode => "MT Auto / Manual Mode",
            ButtonRole::RangeToggle => "MT Range Box (Hi/Lo)",
            ButtonRole::SplitterToggle => "MT Splitter (Hi/Lo)",
        }
    }
}

/// Controls how wheel paddles, H-shifter gates, and analog clutch bridge to `Manual Transmission`.
/// When `viper-manual-transmission` v0.4.22+ is detected, any non-`Off` setting automatically uses
/// the Direct Cross-Mod Bridge (`g.call_export`) and suppresses legacy `INPUT_FRONTEND_*` slots so
/// wheel buttons work even when MT's controller preset is `Off` — with zero double-shifting.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ShiftPreset {
    /// Direct MT Bridge when MT v0.4.22+ is live; falls back to LB / RB on older MT builds.
    #[default]
    LbRb = 0,
    /// Direct MT Bridge when MT v0.4.22+ is live; falls back to B / X on older MT builds.
    CircleSquare = 1,
    /// Direct MT Bridge when MT v0.4.22+ is live; falls back to D-Pad Up / Down on older MT builds.
    DpadUpDown = 2,
    /// Disabled (do not call Manual Transmission exports or emit `INPUT_FRONTEND_*` shift slots).
    Off = 3,
}

impl ShiftPreset {
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::CircleSquare,
            2 => Self::DpadUpDown,
            3 => Self::Off,
            _ => Self::LbRb,
        }
    }

    pub fn next(self) -> Self {
        match self {
            Self::LbRb => Self::CircleSquare,
            Self::CircleSquare => Self::DpadUpDown,
            Self::DpadUpDown => Self::Off,
            Self::Off => Self::LbRb,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::LbRb => "LB / RB (Fallback)",
            Self::CircleSquare => "B / X (Fallback)",
            Self::DpadUpDown => "D-Pad (Fallback)",
            Self::Off => "Off",
        }
    }
}

/// One bound analog axis on a specific USB device, with calibrated endpoints.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AxisBind {
    pub dev: DeviceKey,
    pub page: u16,
    pub usage: u16,
    /// Calibrated resting raw value (center for steering, released for pedals).
    pub rest: i32,
    /// Calibrated minimum raw value observed (or logical min).
    pub cal_min: i32,
    /// Calibrated maximum raw value observed (or logical max).
    pub cal_max: i32,
    /// Auto-detected or user-toggled inversion (common on Fanatec pedals!).
    pub auto_invert: bool,
}

impl AxisBind {
    pub fn encode(&self) -> String {
        format!(
            "{}:{:x}:{:x}:{}:{}:{}:{}",
            self.dev.encode(),
            self.page,
            self.usage,
            self.rest,
            self.cal_min,
            self.cal_max,
            u8::from(self.auto_invert),
        )
    }

    pub fn parse(s: &str) -> Option<Self> {
        let parts: Vec<&str> = s.trim().split(':').collect();
        if parts.len() < 5 {
            return None;
        }
        let dev = DeviceKey {
            vid: u16::from_str_radix(parts[0], 16).ok()?,
            pid: u16::from_str_radix(parts[1], 16).ok()?,
            occ: parts[2].parse().ok()?,
        };
        let page = u16::from_str_radix(parts[3], 16).ok()?;
        let usage = u16::from_str_radix(parts[4], 16).ok()?;
        let rest = parts.get(5).and_then(|v| v.parse().ok()).unwrap_or(0);
        let cal_min = parts.get(6).and_then(|v| v.parse().ok()).unwrap_or(0);
        let cal_max = parts.get(7).and_then(|v| v.parse().ok()).unwrap_or(65535);
        let auto_invert = parts.get(8).map(|v| *v == "1" || *v == "true").unwrap_or(false);
        Some(Self { dev, page, usage, rest, cal_min, cal_max, auto_invert })
    }

    pub fn short_label(&self) -> String {
        let brand = hid::vendor_hint(self.dev.vid).unwrap_or("USB");
        format!("{brand} {:04x}:{:04x} {}", self.dev.vid, self.dev.pid, hid::axis_name(self.page, self.usage))
    }
}

/// One bound button on a specific USB device (1-based button number).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ButtonBind {
    pub dev: DeviceKey,
    pub button: u32,
}

impl ButtonBind {
    pub fn encode(&self) -> String {
        format!("{}:{}", self.dev.encode(), self.button)
    }

    pub fn parse(s: &str) -> Option<Self> {
        let parts: Vec<&str> = s.trim().split(':').collect();
        if parts.len() < 4 {
            return None;
        }
        let dev = DeviceKey {
            vid: u16::from_str_radix(parts[0], 16).ok()?,
            pid: u16::from_str_radix(parts[1], 16).ok()?,
            occ: parts[2].parse().ok()?,
        };
        let button = parts[3].parse().ok()?;
        (button > 0).then_some(Self { dev, button })
    }

    pub fn short_label(&self) -> String {
        let brand = hid::vendor_hint(self.dev.vid).unwrap_or("USB");
        format!("{brand} {:04x}:{:04x} Btn {}", self.dev.vid, self.dev.pid, self.button)
    }
}

pub const STEER_LOCK_OPTIONS: [u16; 6] = [180, 270, 360, 540, 720, 900];

/// Complete persistent configuration for Universal Wheel & Pedals.
#[derive(Clone, Debug, PartialEq)]
pub struct Config {
    pub enabled: bool,
    pub axes: [Option<AxisBind>; 5],
    pub buttons: [Option<ButtonBind>; ButtonRole::COUNT],
    /// Physical wheel rotation angle mapped to full GTA steering lock (`180..=900`, default `360`).
    /// Effective gain is `(900 / steer_lock_deg) * (steer_sens_pct / 100)`, so a 900° Moza base
    /// set to `360°` hits full GTA lock at ±180° turn without needing 2.5 rotations.
    pub steer_lock_deg: u16,
    /// Extra steering multiplier in percent (`50..=400`, default `100`).
    pub steer_sens_pct: u16,
    pub steer_deadzone_pct: u8,
    /// Steering center linearity curve in tenths (`10..=25` = `1.0..=2.5`, default `13` = `1.3`).
    pub steer_linearity_tenths: u8,
    pub steer_invert: bool,
    pub throttle_deadzone_pct: u8,
    /// Throttle pedal power-curve linearity in percent (`50..=250`, default `100` = linear).
    pub throttle_linearity_pct: u16,
    pub throttle_invert: bool,
    pub brake_deadzone_pct: u8,
    /// Brake pedal power-curve linearity in percent (`50..=250`, default `100` = linear).
    pub brake_linearity_pct: u16,
    pub brake_invert: bool,
    pub clutch_deadzone_pct: u8,
    /// Clutch pedal power-curve linearity in percent (`50..=250`, default `100` = linear).
    pub clutch_linearity_pct: u16,
    pub clutch_invert: bool,
    pub handbrake_deadzone_pct: u8,
    pub handbrake_invert: bool,
    pub combined_pedals: bool,
    pub brake_to_reverse: bool,
    /// v0.1.4: Direct Cross-Mod Bridge to `viper-manual-transmission` v0.4.22+ (default `true`).
    /// Independent of legacy `mt_shift_preset` so users upgrading from v0.1.1-v0.1.3 with
    /// `mt_shift_preset = Off` get Direct MT paddles, H-shifter & analog clutch out of the box!
    pub mt_direct_bridge: bool,
    /// Legacy `INPUT_FRONTEND_*` fallback preset used ONLY if paired with older MT (< v0.4.22).
    pub mt_shift_preset: ShiftPreset,
    /// v0.1.2: Universal DirectInput8 Force Feedback settings.
    pub ffb_enabled: bool,
    /// Overall FFB master gain (`0..=100%`, default `70`).
    pub ffb_strength_pct: u8,
    /// Speed-sensitive self-aligning centering & drift counter-steer (`0..=100%`, default `80`).
    pub ffb_centering_pct: u8,
    /// Extra recentering spring boost (`0..=200%`, default `0` = normal; `100` = +100% boost).
    /// Strengthens near-center and low-speed self-aligning return torque with matched DD damping.
    pub ffb_center_boost_pct: u16,
    /// Road-surface, curb & off-road suspension rumble (`0..=100%`, default `60`).
    pub ffb_rumble_pct: u8,
    /// Collision, crash & curb/sidewalk FFB jolt strength (`0..=200%`, default `100`).
    pub ffb_impact_pct: u16,
    /// Opt-in full-range Engine RPM harmonic FFB vibration (`0..=100%`, default `0` = off).
    pub ffb_engine_pct: u8,
    /// Opt-in High-RPM / redline wheel FFB vibration (`0..=100%`, default `0` = off).
    pub ffb_rpm_vib_pct: u8,
    /// Tactile Gear Shift FFB impulse on confirmed upshifts & downshifts (default `true`).
    pub ffb_shift_enabled: bool,
    /// Gear Shift FFB impulse strength (`0..=100%`, default `70`).
    pub ffb_shift_pct: u8,
    /// Invert FFB torque direction if a wheelbase reverses X-axis force polarity.
    pub ffb_invert: bool,
    /// v0.1.5-beta.2: Nitro / Boost forward acceleration strength (`25..=200%`, default `100`).
    pub nitro_strength_pct: u8,
    /// v0.1.8: Opt-in Next Level Racing HF8 Pro / NLR HFS (Forza Horizon 5 324-byte UDP) telemetry.
    pub hf8_udp_enabled: bool,
    /// Target IPv4 address for UDP telemetry (default `127.0.0.1`).
    pub hf8_udp_ip: [u8; 4],
    /// Target UDP port (default `4123`, NLR HFS Forza Horizon 5 default).
    pub hf8_udp_port: u16,
    /// Telemetry acceleration & road/curb rumble intensity (`25..=200%`, default `100`).
    pub hf8_udp_intensity_pct: u16,
}

impl Default for Config {
    fn default() -> Self {
        Self {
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
            mt_shift_preset: ShiftPreset::LbRb,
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
        }
    }
}

impl Config {
    pub fn has_any_binding(&self) -> bool {
        self.axes.iter().any(Option::is_some) || self.buttons.iter().any(Option::is_some)
    }

    pub fn has_any_h_shifter_binding(&self) -> bool {
        ButtonRole::SHIFTER.iter().any(|&r| self.buttons[r as usize].is_some())
    }

    /// Returns `(bound_axes, bound_general_buttons, bound_h_shifter_gears)`.
    pub fn binding_counts(&self) -> (usize, usize, usize) {
        let ax = self.axes.iter().filter(|a| a.is_some()).count();
        let gen = ButtonRole::GENERAL.iter().filter(|&&r| self.buttons[r as usize].is_some()).count();
        let h = ButtonRole::SHIFTER.iter().filter(|&&r| self.buttons[r as usize].is_some()).count();
        (ax, gen, h)
    }

    pub fn effective_steer_gain(&self) -> f32 {
        let lock = (self.steer_lock_deg as f32).clamp(180.0, 900.0);
        let sens = (self.steer_sens_pct as f32 / 100.0).clamp(0.5, 4.0);
        ((900.0 / lock) * sens).clamp(0.5, 6.0)
    }

    pub fn next_steer_lock(&mut self) {
        let idx = STEER_LOCK_OPTIONS
            .iter()
            .position(|&d| d == self.steer_lock_deg)
            .map(|i| (i + 1) % STEER_LOCK_OPTIONS.len())
            .unwrap_or(2);
        self.steer_lock_deg = STEER_LOCK_OPTIONS[idx];
    }

    #[allow(dead_code)]
    pub fn prev_steer_lock(&mut self) {
        let idx = STEER_LOCK_OPTIONS
            .iter()
            .position(|&d| d == self.steer_lock_deg)
            .map(|i| (i + STEER_LOCK_OPTIONS.len() - 1) % STEER_LOCK_OPTIONS.len())
            .unwrap_or(2);
        self.steer_lock_deg = STEER_LOCK_OPTIONS[idx];
    }

    /// Serializes config as key-value pairs for `g.store()` (`store.txt`).
    pub fn to_kv(&self) -> Vec<(String, String)> {
        let mut kv = Vec::new();
        let b = |v: bool| String::from(if v { "true" } else { "false" });
        kv.push((String::from("wheel.enabled"), b(self.enabled)));
        kv.push((String::from("wheel.steer_lock"), format!("{}", self.steer_lock_deg)));
        kv.push((String::from("wheel.steer_sens"), format!("{}", self.steer_sens_pct)));
        kv.push((String::from("wheel.steer_dz"), format!("{}", self.steer_deadzone_pct)));
        kv.push((String::from("wheel.steer_lin"), format!("{}", self.steer_linearity_tenths)));
        kv.push((String::from("wheel.steer_inv"), b(self.steer_invert)));
        kv.push((String::from("wheel.thr_dz"), format!("{}", self.throttle_deadzone_pct)));
        kv.push((String::from("wheel.thr_lin"), format!("{}", self.throttle_linearity_pct)));
        kv.push((String::from("wheel.thr_inv"), b(self.throttle_invert)));
        kv.push((String::from("wheel.brk_dz"), format!("{}", self.brake_deadzone_pct)));
        kv.push((String::from("wheel.brk_lin"), format!("{}", self.brake_linearity_pct)));
        kv.push((String::from("wheel.brk_inv"), b(self.brake_invert)));
        kv.push((String::from("wheel.clu_dz"), format!("{}", self.clutch_deadzone_pct)));
        kv.push((String::from("wheel.clu_lin"), format!("{}", self.clutch_linearity_pct)));
        kv.push((String::from("wheel.clu_inv"), b(self.clutch_invert)));
        kv.push((String::from("wheel.hb_dz"), format!("{}", self.handbrake_deadzone_pct)));
        kv.push((String::from("wheel.hb_inv"), b(self.handbrake_invert)));
        kv.push((String::from("wheel.combined"), b(self.combined_pedals)));
        kv.push((String::from("wheel.brake_rev"), b(self.brake_to_reverse)));
        kv.push((String::from("wheel.mt_direct_bridge"), b(self.mt_direct_bridge)));
        kv.push((String::from("wheel.mt_preset"), format!("{}", self.mt_shift_preset as u8)));
        kv.push((String::from("wheel.ffb_enabled"), b(self.ffb_enabled)));
        kv.push((String::from("wheel.ffb_strength"), format!("{}", self.ffb_strength_pct)));
        kv.push((String::from("wheel.ffb_centering"), format!("{}", self.ffb_centering_pct)));
        kv.push((String::from("wheel.ffb_center_boost"), format!("{}", self.ffb_center_boost_pct)));
        kv.push((String::from("wheel.ffb_rumble"), format!("{}", self.ffb_rumble_pct)));
        kv.push((String::from("wheel.ffb_impact"), format!("{}", self.ffb_impact_pct)));
        kv.push((String::from("wheel.ffb_engine"), format!("{}", self.ffb_engine_pct)));
        kv.push((String::from("wheel.ffb_rpm_vib"), format!("{}", self.ffb_rpm_vib_pct)));
        kv.push((String::from("wheel.ffb_shift_enabled"), b(self.ffb_shift_enabled)));
        kv.push((String::from("wheel.ffb_shift"), format!("{}", self.ffb_shift_pct)));
        kv.push((String::from("wheel.ffb_invert"), b(self.ffb_invert)));
        kv.push((String::from("wheel.nitro_strength"), format!("{}", self.nitro_strength_pct)));
        kv.push((String::from("wheel.hf8_enabled"), b(self.hf8_udp_enabled)));
        kv.push((String::from("wheel.hf8_ip"), crate::udp_telemetry::format_ipv4(self.hf8_udp_ip)));
        kv.push((String::from("wheel.hf8_port"), format!("{}", self.hf8_udp_port)));
        kv.push((String::from("wheel.hf8_intensity"), format!("{}", self.hf8_udp_intensity_pct)));
        for role in AxisRole::ALL {
            let val = self.axes[role as usize]
                .as_ref()
                .map(AxisBind::encode)
                .unwrap_or_default();
            kv.push((format!("wheel.axis.{}", role.key()), val));
        }
        for role in ButtonRole::ALL {
            let val = self.buttons[role as usize]
                .as_ref()
                .map(ButtonBind::encode)
                .unwrap_or_default();
            kv.push((format!("wheel.btn.{}", role.key()), val));
        }
        kv
    }

    /// Loads config from key-value lookup (works for both `store.txt` and `[mod]` TOML overrides).
    pub fn apply_kv<'a>(&mut self, get: impl Fn(&str) -> Option<&'a str>) {
        self.apply_kv_opts(get, true);
    }

    /// Loads config from key-value lookup. When `allow_empty_unbind` is `false` (used for Launcher
    /// TOML overrides), an empty string `""` for `axis_*` / `btn_*` is treated as "not set in UI"
    /// rather than clearing an existing in-game binding (explicit `"none"` still clears).
    pub fn apply_kv_opts<'a>(&mut self, get: impl Fn(&str) -> Option<&'a str>, allow_empty_unbind: bool) {
        let parse_bool = |s: &str| match s.trim().to_ascii_lowercase().as_str() {
            "true" | "1" | "yes" | "on" => Some(true),
            "false" | "0" | "no" | "off" => Some(false),
            _ => None,
        };
        if let Some(v) = get("wheel.enabled").or_else(|| get("enabled")).and_then(parse_bool) {
            self.enabled = v;
        }
        if let Some(v) = get("wheel.steer_lock").or_else(|| get("steer_lock_deg")).and_then(|s| s.trim().parse::<u16>().ok()) {
            self.steer_lock_deg = v.clamp(180, 900);
        }
        if let Some(v) = get("wheel.steer_sens").or_else(|| get("steer_sens_pct")).and_then(|s| s.trim().parse::<u16>().ok()) {
            self.steer_sens_pct = v.clamp(50, 400);
        }
        if let Some(v) = get("wheel.steer_dz").or_else(|| get("steer_deadzone_pct")).and_then(|s| s.trim().parse::<u8>().ok()) {
            self.steer_deadzone_pct = v.clamp(0, 15);
        }
        if let Some(v) = get("wheel.steer_lin").or_else(|| get("steer_linearity_tenths")).and_then(|s| s.trim().parse::<u8>().ok()) {
            self.steer_linearity_tenths = v.clamp(10, 25);
        }
        if let Some(v) = get("wheel.steer_inv").or_else(|| get("steer_invert")).and_then(parse_bool) {
            self.steer_invert = v;
        }
        if let Some(v) = get("wheel.thr_dz").or_else(|| get("throttle_deadzone_pct")).and_then(|s| s.trim().parse::<u8>().ok()) {
            self.throttle_deadzone_pct = v.clamp(0, 20);
        }
        if let Some(v) = get("wheel.thr_lin").or_else(|| get("throttle_linearity_pct")).and_then(|s| s.trim().parse::<u16>().ok()) {
            self.throttle_linearity_pct = v.clamp(50, 250);
        }
        if let Some(v) = get("wheel.thr_inv").or_else(|| get("throttle_invert")).and_then(parse_bool) {
            self.throttle_invert = v;
        }
        if let Some(v) = get("wheel.brk_dz").or_else(|| get("brake_deadzone_pct")).and_then(|s| s.trim().parse::<u8>().ok()) {
            self.brake_deadzone_pct = v.clamp(0, 20);
        }
        if let Some(v) = get("wheel.brk_lin").or_else(|| get("brake_linearity_pct")).and_then(|s| s.trim().parse::<u16>().ok()) {
            self.brake_linearity_pct = v.clamp(50, 250);
        }
        if let Some(v) = get("wheel.brk_inv").or_else(|| get("brake_invert")).and_then(parse_bool) {
            self.brake_invert = v;
        }
        if let Some(v) = get("wheel.clu_dz").or_else(|| get("clutch_deadzone_pct")).and_then(|s| s.trim().parse::<u8>().ok()) {
            self.clutch_deadzone_pct = v.clamp(0, 20);
        }
        if let Some(v) = get("wheel.clu_lin").or_else(|| get("clutch_linearity_pct")).and_then(|s| s.trim().parse::<u16>().ok()) {
            self.clutch_linearity_pct = v.clamp(50, 250);
        }
        if let Some(v) = get("wheel.clu_inv").or_else(|| get("clutch_invert")).and_then(parse_bool) {
            self.clutch_invert = v;
        }
        if let Some(v) = get("wheel.hb_dz").or_else(|| get("handbrake_deadzone_pct")).and_then(|s| s.trim().parse::<u8>().ok()) {
            self.handbrake_deadzone_pct = v.clamp(0, 20);
        }
        if let Some(v) = get("wheel.hb_inv").or_else(|| get("handbrake_invert")).and_then(parse_bool) {
            self.handbrake_invert = v;
        }
        if let Some(v) = get("wheel.combined").or_else(|| get("combined_pedals")).and_then(parse_bool) {
            self.combined_pedals = v;
        }
        if let Some(v) = get("wheel.brake_rev").or_else(|| get("brake_to_reverse")).and_then(parse_bool) {
            self.brake_to_reverse = v;
        }
        if let Some(v) = get("wheel.mt_direct_bridge").or_else(|| get("mt_direct_bridge")).and_then(parse_bool) {
            self.mt_direct_bridge = v;
        }
        if let Some(v) = get("wheel.mt_preset").or_else(|| get("mt_shift_preset")).and_then(|s| s.trim().parse::<u8>().ok()) {
            self.mt_shift_preset = ShiftPreset::from_u8(v);
        }
        if let Some(v) = get("wheel.ffb_enabled").or_else(|| get("ffb_enabled")).and_then(parse_bool) {
            self.ffb_enabled = v;
        }
        if let Some(v) = get("wheel.ffb_strength").or_else(|| get("ffb_strength_pct")).and_then(|s| s.trim().parse::<u8>().ok()) {
            self.ffb_strength_pct = v.min(100);
        }
        if let Some(v) = get("wheel.ffb_centering").or_else(|| get("ffb_centering_pct")).and_then(|s| s.trim().parse::<u8>().ok()) {
            self.ffb_centering_pct = v.min(100);
        }
        if let Some(v) = get("wheel.ffb_center_boost")
            .or_else(|| get("ffb_center_boost_pct"))
            .or_else(|| get("ffb_center_boost"))
            .and_then(|s| s.trim().parse::<u16>().ok())
        {
            self.ffb_center_boost_pct = v.min(200);
        }
        if let Some(v) = get("wheel.ffb_rumble").or_else(|| get("ffb_rumble_pct")).and_then(|s| s.trim().parse::<u8>().ok()) {
            self.ffb_rumble_pct = v.min(100);
        }
        if let Some(v) = get("wheel.ffb_impact")
            .or_else(|| get("ffb_impact_pct"))
            .or_else(|| get("impact_curb_ffb_pct"))
            .and_then(|s| s.trim().parse::<u16>().ok())
        {
            self.ffb_impact_pct = v.min(200);
        }
        if let Some(v) = get("wheel.ffb_engine")
            .or_else(|| get("ffb_engine_pct"))
            .or_else(|| get("engine_ffb_pct"))
            .and_then(|s| s.trim().parse::<u8>().ok())
        {
            self.ffb_engine_pct = v.min(100);
        }
        if let Some(v) = get("wheel.ffb_rpm_vib")
            .or_else(|| get("ffb_rpm_vib_pct"))
            .and_then(|s| s.trim().parse::<u8>().ok())
        {
            self.ffb_rpm_vib_pct = v.min(100);
        }
        if let Some(v) = get("wheel.ffb_shift_enabled")
            .or_else(|| get("ffb_shift_enabled"))
            .and_then(parse_bool)
        {
            self.ffb_shift_enabled = v;
        }
        if let Some(v) = get("wheel.ffb_shift")
            .or_else(|| get("ffb_shift_pct"))
            .and_then(|s| s.trim().parse::<u8>().ok())
        {
            self.ffb_shift_pct = v.min(100);
        }
        if let Some(v) = get("wheel.ffb_invert").or_else(|| get("ffb_invert")).and_then(parse_bool) {
            self.ffb_invert = v;
        }
        if let Some(v) = get("wheel.nitro_strength")
            .or_else(|| get("nitro_strength_pct"))
            .or_else(|| get("nitro_strength"))
            .and_then(|s| s.trim().parse::<u8>().ok())
        {
            self.nitro_strength_pct = v.clamp(25, 200);
        }
        if let Some(v) = get("wheel.hf8_enabled").or_else(|| get("hf8_udp_enabled")).and_then(parse_bool) {
            self.hf8_udp_enabled = v;
        }
        if let Some(ip) = get("wheel.hf8_ip")
            .or_else(|| get("hf8_udp_ip"))
            .and_then(crate::udp_telemetry::parse_ipv4)
        {
            self.hf8_udp_ip = ip;
        }
        if let Some(v) = get("wheel.hf8_port")
            .or_else(|| get("hf8_udp_port"))
            .and_then(|s| s.trim().parse::<u16>().ok())
        {
            if v >= 1024 {
                self.hf8_udp_port = v;
            }
        }
        if let Some(v) = get("wheel.hf8_intensity")
            .or_else(|| get("hf8_udp_intensity_pct"))
            .and_then(|s| s.trim().parse::<u16>().ok())
        {
            self.hf8_udp_intensity_pct = v.clamp(25, 200);
        }
        for role in AxisRole::ALL {
            let k1 = format!("wheel.axis.{}", role.key());
            let k2 = format!("axis_{}", role.key());
            if let Some(raw) = get(&k1).or_else(|| get(&k2)) {
                let t = raw.trim();
                if t.eq_ignore_ascii_case("none") || (allow_empty_unbind && t.is_empty()) {
                    self.axes[role as usize] = None;
                } else if !t.is_empty() {
                    if let Some(b) = AxisBind::parse(t) {
                        self.axes[role as usize] = Some(b);
                    }
                }
            }
        }
        for role in ButtonRole::ALL {
            let k1 = format!("wheel.btn.{}", role.key());
            let k2 = format!("btn_{}", role.key());
            if let Some(raw) = get(&k1).or_else(|| get(&k2)) {
                let t = raw.trim();
                if t.eq_ignore_ascii_case("none") || (allow_empty_unbind && t.is_empty()) {
                    self.buttons[role as usize] = None;
                } else if !t.is_empty() {
                    if let Some(b) = ButtonBind::parse(t) {
                        self.buttons[role as usize] = Some(b);
                    }
                }
            }
        }
    }

    /// Bulletproof startup merge of persistent in-game `store.txt` (`wheel.*`) and Launcher UI
    /// `[mod]` TOML overrides (`mods/viper_universal_wheel.toml`).
    ///
    /// - On first launch (no `wheel.*` keys in `store.txt` yet), applies all Launcher TOML values.
    /// - Once `store.txt` exists, restores **all** in-game axis/button/H-shifter bindings and
    ///   settings first, and ONLY applies individual Launcher TOML keys whose value actually
    ///   changed since the last recorded `wheel.toml.<key>` snapshot — and NEVER lets empty `""`
    ///   TOML placeholders wipe saved in-game bindings!
    /// - Returns `(merged_config, updated_toml_snapshot_pairs)` to persist back to `store.txt`.
    pub fn load_merged(
        store_pairs: &[(String, String)],
        toml_pairs: &[(String, String)],
    ) -> (Self, Vec<(String, String)>) {
        let mut cfg = Self::default();
        // Normalize store keys so both full `"wheel.<k>"` keys (from `to_kv()` / backup)
        // and prefix-stripped `"<k>"` keys (from `viper::Store::with_prefix("wheel.")`) work identically.
        let norm_store: Vec<(String, String)> = store_pairs
            .iter()
            .map(|(k, v)| {
                let full = if k.starts_with("wheel.") {
                    k.clone()
                } else {
                    format!("wheel.{k}")
                };
                (full, v.clone())
            })
            .collect();
        let has_store = norm_store
            .iter()
            .any(|(k, _)| k.starts_with("wheel.") && !k.starts_with("wheel.toml."));

        let mut new_snaps = Vec::new();
        for (k, v) in toml_pairs {
            new_snaps.push((format!("wheel.toml.{k}"), v.clone()));
        }

        if !has_store {
            cfg.apply_kv_opts(
                |k| toml_pairs.iter().find(|(pk, _)| pk == k).map(|(_, v)| v.as_str()),
                false,
            );
            return (cfg, new_snaps);
        }

        // 1. Restore saved in-game store (axes, buttons, H-shifter, FFB, tuning, enabled).
        cfg.apply_kv(|k| norm_store.iter().find(|(pk, _)| pk == k).map(|(_, v)| v.as_str()));

        // 2. Apply ONLY Launcher TOML keys that explicitly changed since the last launch snapshot.
        let mut changed_toml: Vec<(&str, &str)> = Vec::new();
        for (k, v) in toml_pairs {
            let snap_key = format!("wheel.toml.{k}");
            let prev = norm_store.iter().find(|(pk, _)| *pk == snap_key).map(|(_, pv)| pv.as_str());
            match prev {
                Some(old_v) if old_v != v.as_str() => {
                    changed_toml.push((k.as_str(), v.as_str()));
                }
                None => {
                    // First upgrade from v0.1.0-v0.1.3 (no snapshot yet): `store.txt` already holds
                    // the user's latest in-game values. Only adopt a non-empty TOML axis/button
                    // binding if that slot is currently unbound in `store.txt`, never wipe anything!
                    if (k.starts_with("axis_") || k.starts_with("btn_")) && !v.trim().is_empty() && !v.trim().eq_ignore_ascii_case("none") {
                        let already_bound = if let Some(ax_k) = k.strip_prefix("axis_") {
                            AxisRole::ALL
                                .iter()
                                .find(|r| r.key() == ax_k)
                                .map(|&r| cfg.axes[r as usize].is_some())
                                .unwrap_or(true)
                        } else if let Some(btn_k) = k.strip_prefix("btn_") {
                            ButtonRole::ALL
                                .iter()
                                .find(|r| r.key() == btn_k)
                                .map(|&r| cfg.buttons[r as usize].is_some())
                                .unwrap_or(true)
                        } else {
                            true
                        };
                        if !already_bound {
                            changed_toml.push((k.as_str(), v.as_str()));
                        }
                    }
                }
                _ => {}
            }
        }
        if !changed_toml.is_empty() {
            cfg.apply_kv_opts(
                |k| changed_toml.iter().find(|(pk, _)| *pk == k).map(|(_, v)| *v),
                false,
            );
        }

        (cfg, new_snaps)
    }

    /// Re-samples the current raw value of every bound axis as its neutral resting center/floor,
    /// and re-detects pedal auto-inversion based on whether rest sits in the lower or upper half.
    pub fn recalibrate_resting_centers(&mut self, devs: &[InputDevice]) -> usize {
        let mut updated = 0;
        for role in AxisRole::ALL {
            if let Some(bind) = self.axes[role as usize].as_mut() {
                if let Some(dev) = devices::find_device(devs, bind.dev) {
                    if let Some(ax) = dev.axis(bind.page, bind.usage) {
                        if ax.seen {
                            let lo = if bind.cal_min < bind.cal_max { bind.cal_min.min(ax.min) } else { ax.min };
                            let hi = if bind.cal_min < bind.cal_max { bind.cal_max.max(ax.max) } else { ax.max };
                            bind.cal_min = lo;
                            bind.cal_max = hi;
                            if role.is_bidirectional() {
                                // Steering wheels always center on their hardware logical midpoint
                                // (never capture an unpowered DD rim resting slightly off-center).
                                bind.rest = axis_midpoint(lo, hi);
                            } else {
                                bind.rest = ax.raw;
                                if hi > lo {
                                    let mid = lo as i64 + (hi as i64 - lo as i64) / 2;
                                    bind.auto_invert = (ax.raw as i64) > mid;
                                }
                            }
                            updated += 1;
                        }
                    }
                }
            }
        }
        updated
    }

    /// Formats active bindings and key settings for diagnostic logging.
    pub fn diagnostic_lines(&self) -> Vec<String> {
        let mut lines = Vec::new();
        lines.push(format!(
            "  cfg: enabled={} lock={}deg sens={}% dz(s={},t={},b={},c={}) lin(s={}.{},t={}%,b={}%,c={}%) inv(s={},t={},b={},c={}) combined={} brake_rev={} mt_bridge={} mt_fallback={}",
            self.enabled,
            self.steer_lock_deg,
            self.steer_sens_pct,
            self.steer_deadzone_pct,
            self.throttle_deadzone_pct,
            self.brake_deadzone_pct,
            self.clutch_deadzone_pct,
            self.steer_linearity_tenths / 10,
            self.steer_linearity_tenths % 10,
            self.throttle_linearity_pct,
            self.brake_linearity_pct,
            self.clutch_linearity_pct,
            self.steer_invert,
            self.throttle_invert,
            self.brake_invert,
            self.clutch_invert,
            self.combined_pedals,
            self.brake_to_reverse,
            self.mt_direct_bridge,
            self.mt_shift_preset.label(),
        ));
        lines.push(format!(
            "  ffb: enabled={} str={}% ctr={}% boost={}% rmb={}% imp={}% eng={}% rpm_vib={}% shift={}/{}% inv={} | nitro={}% | hf8_udp={} {}:{} ({}%)",
            self.ffb_enabled,
            self.ffb_strength_pct,
            self.ffb_centering_pct,
            self.ffb_center_boost_pct,
            self.ffb_rumble_pct,
            self.ffb_impact_pct,
            self.ffb_engine_pct,
            self.ffb_rpm_vib_pct,
            self.ffb_shift_enabled,
            self.ffb_shift_pct,
            self.ffb_invert,
            self.nitro_strength_pct,
            self.hf8_udp_enabled,
            crate::udp_telemetry::format_ipv4(self.hf8_udp_ip),
            self.hf8_udp_port,
            self.hf8_udp_intensity_pct,
        ));
        for role in AxisRole::ALL {
            if let Some(b) = &self.axes[role as usize] {
                lines.push(format!(
                    "  bind axis {:9}: {} {:02x}:{:02x} ({}) rest={} range={}..{} auto_inv={}",
                    role.key(),
                    b.dev.encode(),
                    b.page,
                    b.usage,
                    hid::axis_name(b.page, b.usage),
                    b.rest,
                    b.cal_min,
                    b.cal_max,
                    b.auto_invert,
                ));
            }
        }
        for role in ButtonRole::ALL {
            if let Some(b) = &self.buttons[role as usize] {
                lines.push(format!("  bind btn  {:11}: {} btn={}", role.key(), b.dev.encode(), b.button));
            }
        }
        lines
    }
}

/// Real-time computed driving controls ready to feed into GTA VI.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DrivingOutputs {
    /// `-1.0` (full left) to `+1.0` (full right); `None` if steering unbound.
    pub steer: Option<f32>,
    /// Linear, deadzone-free physical wheel position (`-1.0..=+1.0`) centered strictly on the
    /// hardware logical midpoint `(lo + hi) / 2` for symmetric FFB self-centering.
    pub steer_physical: Option<f32>,
    /// `0.0..=1.0`; `None` if throttle unbound.
    pub throttle: Option<f32>,
    /// `0.0..=1.0`; `None` if brake unbound.
    pub brake: Option<f32>,
    /// `0.0..=1.0`; `None` if clutch unbound.
    pub clutch: Option<f32>,
    /// `0.0..=1.0`; `None` if neither handbrake axis nor button is bound.
    pub handbrake: Option<f32>,
    /// Bitmask indexed by `ButtonRole as u32`.
    pub buttons: u32,
}

impl DrivingOutputs {
    pub fn btn(&self, role: ButtonRole) -> bool {
        (self.buttons & (1u32 << (role as u32))) != 0
    }

    /// Returns the currently engaged H-pattern shifter gate (`-1` = Reverse, `1..=8` = forward),
    /// or `None` when all bound H-shifter gates are released (Neutral).
    pub fn active_h_gear(&self) -> Option<i8> {
        for role in ButtonRole::SHIFTER {
            if self.btn(role) {
                return role.h_gear();
            }
        }
        None
    }
}

/// Pure `no_std` power approximation `x^exp` for `x in [0.0, 1.0]` and `exp in [1.0, 2.5]`.
/// Uses smooth polynomial interpolation between `x^1`, `x^1.5`, `x^2`, `x^2.5` (exact at integer
/// and half-integer points, strictly monotonic, zero libm dependency!).
pub fn curve_pow(x: f32, exp: f32) -> f32 {
    let x = x.clamp(0.0, 1.0);
    if x <= 0.0 {
        return 0.0;
    }
    if x >= 1.0 {
        return 1.0;
    }
    let e = exp.clamp(1.0, 2.5);
    if (e - 1.0).abs() < 0.01 {
        return x;
    }
    // Newton-Raphson sqrt(x) (6 iterations -> exact to f32 precision on [0,1]).
    let mut sx = x;
    let mut i = 0;
    while i < 6 {
        sx = 0.5 * (sx + x / sx);
        i += 1;
    }
    let x1 = x;
    let x15 = x * sx;
    let x2 = x * x;
    let x25 = x2 * sx;
    if e <= 1.5 {
        let t = (e - 1.0) * 2.0;
        x1 + (x15 - x1) * t
    } else if e <= 2.0 {
        let t = (e - 1.5) * 2.0;
        x15 + (x2 - x15) * t
    } else {
        let t = (e - 2.0) * 2.0;
        x2 + (x25 - x2) * t
    }
}

/// Pure `no_std` exact power curve `x^gamma` for normalized pedal inputs `x in [0.0, 1.0]`
/// and `gamma in [0.5, 2.5]` (`50%..=250%`).
///
/// Guarantees exact endpoints (`0.0 -> 0.0`, `1.0 -> 1.0`), exact identity at `gamma == 1.0`,
/// strict monotonicity, and `< 1e-6` accuracy against IEEE `f32::powf` with zero CRT/libm imports.
pub fn pedal_curve_pow(x: f32, gamma: f32) -> f32 {
    if !x.is_finite() || x <= 0.0 {
        return 0.0;
    }
    if x >= 1.0 {
        return 1.0;
    }
    let g = if gamma.is_finite() { gamma.clamp(0.5, 2.5) } else { 1.0 };
    if (g - 1.0).abs() < 1e-4 {
        return x;
    }
    // Compute ln(x) in f64 via IEEE-754 mantissa/exponent split: x = m * 2^e, m in [1, 2).
    let bits = (x as f64).to_bits();
    let e = ((bits >> 52) as i32) - 1023;
    let m = f64::from_bits((bits & 0x000F_FFFF_FFFF_FFFF) | 0x3FF0_0000_0000_0000);
    // u = (m - 1) / (m + 1) in [0, 1/3); ln(m) = 2 * u * sum_{k=0..5} u^(2k) / (2k + 1).
    let u = (m - 1.0) / (m + 1.0);
    let u2 = u * u;
    let ln_m = 2.0 * u * (1.0 + u2 * (1.0 / 3.0 + u2 * (1.0 / 5.0 + u2 * (1.0 / 7.0 + u2 * (1.0 / 9.0 + u2 / 11.0)))));
    let y = (g as f64) * (ln_m + (e as f64) * core::f64::consts::LN_2);
    // Compute exp(y) for y <= 0 via range reduction y = k * ln(2) + r, |r| <= ln(2)/2.
    let k = (y * core::f64::consts::LOG2_E - 0.5) as i32;
    if k < -1022 {
        return 0.0;
    }
    let r = y - (k as f64) * core::f64::consts::LN_2;
    let exp_r = 1.0
        + r * (1.0
            + r * (0.5
                + r * (1.0 / 6.0
                    + r * (1.0 / 24.0
                        + r * (1.0 / 120.0 + r * (1.0 / 720.0 + r / 5040.0))))));
    let scale = f64::from_bits(((k + 1023) as u64) << 52);
    (exp_r * scale).clamp(0.0, 1.0) as f32
}

/// Applies a pedal linearity percentage (`50..=250%`, default `100%`) using `x.powf(pct / 100.0)`.
pub fn apply_pedal_linearity(x: f32, linearity_pct: u16) -> f32 {
    let pct = linearity_pct.clamp(50, 250);
    if pct == 100 {
        return if !x.is_finite() { 0.0 } else { x.clamp(0.0, 1.0) };
    }
    pedal_curve_pow(x, pct as f32 / 100.0)
}

/// Exact integer hardware logical midpoint for a bidirectional steering axis
/// (`0..65535 -> 32768`, `-32768..32767 -> 0`).
pub fn axis_midpoint(lo: i32, hi: i32) -> i32 {
    ((lo as i64 + hi as i64 + 1) / 2) as i32
}

/// Maps raw steering axis linearly to `-1.0..=+1.0` around the exact hardware logical midpoint
/// `(lo + hi) * 0.5` with zero deadzone and zero `bind.rest` offset bias (used for symmetric FFB).
pub fn map_steering_physical(
    raw: i32,
    bind: &AxisBind,
    axis_min: i32,
    axis_max: i32,
    user_invert: bool,
) -> f32 {
    let lo = if bind.cal_min < bind.cal_max { bind.cal_min } else { axis_min };
    let hi = if bind.cal_min < bind.cal_max { bind.cal_max } else { axis_max };
    if hi <= lo {
        return 0.0;
    }
    let center = (lo as f64 + hi as f64) * 0.5;
    let half = ((hi as f64 - lo as f64) * 0.5).max(1.0);
    let mut v = ((raw as f64 - center) / half).clamp(-1.0, 1.0) as f32;
    if v.abs() < 1e-4 {
        v = 0.0;
    }
    if bind.auto_invert ^ user_invert {
        v = -v;
    }
    v
}

/// Maps raw steering axis to `-1.0..=1.0` with hardware logical midpoint centering, deadzone,
/// linearity, lock gain & invert.
pub fn map_steering(
    raw: i32,
    bind: &AxisBind,
    axis_min: i32,
    axis_max: i32,
    lock_gain: f32,
    deadzone_pct: u8,
    linearity_tenths: u8,
    user_invert: bool,
) -> f32 {
    let v = map_steering_physical(raw, bind, axis_min, axis_max, user_invert);
    let dz = (deadzone_pct as f32 / 100.0).clamp(0.0, 0.25);
    let av = if v < 0.0 { -v } else { v };
    if av <= dz {
        return 0.0;
    }
    let scaled = ((av - dz) / (1.0 - dz)).clamp(0.0, 1.0);
    let shaped = curve_pow(scaled, (linearity_tenths as f32 / 10.0).clamp(1.0, 2.5));
    let out = (shaped * lock_gain).clamp(0.0, 1.0);
    if v < 0.0 { -out } else { out }
}

/// Maps raw pedal axis to `0.0..=1.0` with calibrated resting floor, auto-invert (for Fanatec
/// inverted pedals!), user invert, and deadzone.
pub fn map_pedal(
    raw: i32,
    bind: &AxisBind,
    axis_min: i32,
    axis_max: i32,
    deadzone_pct: u8,
    user_invert: bool,
) -> f32 {
    let lo = if bind.cal_min < bind.cal_max { bind.cal_min } else { axis_min };
    let hi = if bind.cal_min < bind.cal_max { bind.cal_max } else { axis_max };
    if hi <= lo {
        return 0.0;
    }
    let eff_invert = bind.auto_invert ^ user_invert;
    // Use calibrated rest endpoint when valid so load-cell brake resting offset never triggers drag!
    let t = if eff_invert {
        // Resting high (near `rest` or `hi`), pressed goes DOWN toward `lo`.
        let top = if bind.rest > lo && bind.rest <= hi { bind.rest as f64 } else { hi as f64 };
        let span = (top - lo as f64).max(1.0);
        ((top - raw as f64) / span).clamp(0.0, 1.0) as f32
    } else {
        // Resting low (near `rest` or `lo`), pressed goes UP toward `hi`.
        let bot = if bind.rest >= lo && bind.rest < hi { bind.rest as f64 } else { lo as f64 };
        let span = (hi as f64 - bot).max(1.0);
        ((raw as f64 - bot) / span).clamp(0.0, 1.0) as f32
    };
    let dz = (deadzone_pct as f32 / 100.0).clamp(0.0, 0.30);
    if t <= dz {
        0.0
    } else {
        ((t - dz) / (1.0 - dz)).clamp(0.0, 1.0)
    }
}

/// Splits a center-resting combined pedal axis into `(throttle, brake)`.
pub fn map_combined_pedals(
    raw: i32,
    bind: &AxisBind,
    axis_min: i32,
    axis_max: i32,
    thr_dz: u8,
    brk_dz: u8,
    invert: bool,
) -> (f32, f32) {
    let signed = map_steering(raw, bind, axis_min, axis_max, 1.0, 0, 10, invert);
    let apply_dz = |v: f32, dz_pct: u8| {
        let dz = (dz_pct as f32 / 100.0).clamp(0.0, 0.30);
        if v <= dz { 0.0 } else { ((v - dz) / (1.0 - dz)).clamp(0.0, 1.0) }
    };
    if signed >= 0.0 {
        (apply_dz(signed, thr_dz), 0.0)
    } else {
        (0.0, apply_dz(-signed, brk_dz))
    }
}

/// Computes live driving outputs from the current multi-device snapshot and config.
pub fn compute(cfg: &Config, devs: &[InputDevice]) -> DrivingOutputs {
    let mut out = DrivingOutputs::default();
    let sample_of = |bind: &AxisBind| -> Option<(i32, i32, i32)> {
        let d = devices::find_device(devs, bind.dev)?;
        let ax = d.axis(bind.page, bind.usage)?;
        ax.seen.then_some((ax.raw, ax.min, ax.max))
    };

    if let Some(bind) = &cfg.axes[AxisRole::Steering as usize] {
        if let Some((raw, lo, hi)) = sample_of(bind) {
            out.steer_physical = Some(map_steering_physical(raw, bind, lo, hi, cfg.steer_invert));
            out.steer = Some(map_steering(
                raw,
                bind,
                lo,
                hi,
                cfg.effective_steer_gain(),
                cfg.steer_deadzone_pct,
                cfg.steer_linearity_tenths,
                cfg.steer_invert,
            ));
        }
    }

    if cfg.combined_pedals {
        if let Some(bind) = &cfg.axes[AxisRole::Throttle as usize] {
            if let Some((raw, lo, hi)) = sample_of(bind) {
                let (thr, brk) = map_combined_pedals(
                    raw,
                    bind,
                    lo,
                    hi,
                    cfg.throttle_deadzone_pct,
                    cfg.brake_deadzone_pct,
                    cfg.throttle_invert,
                );
                out.throttle = Some(apply_pedal_linearity(thr, cfg.throttle_linearity_pct));
                out.brake = Some(apply_pedal_linearity(brk, cfg.brake_linearity_pct));
            }
        }
    } else {
        if let Some(bind) = &cfg.axes[AxisRole::Throttle as usize] {
            if let Some((raw, lo, hi)) = sample_of(bind) {
                let thr = map_pedal(raw, bind, lo, hi, cfg.throttle_deadzone_pct, cfg.throttle_invert);
                out.throttle = Some(apply_pedal_linearity(thr, cfg.throttle_linearity_pct));
            }
        }
        if let Some(bind) = &cfg.axes[AxisRole::Brake as usize] {
            if let Some((raw, lo, hi)) = sample_of(bind) {
                let brk = map_pedal(raw, bind, lo, hi, cfg.brake_deadzone_pct, cfg.brake_invert);
                out.brake = Some(apply_pedal_linearity(brk, cfg.brake_linearity_pct));
            }
        }
    }

    if let Some(bind) = &cfg.axes[AxisRole::Clutch as usize] {
        if let Some((raw, lo, hi)) = sample_of(bind) {
            let clu = map_pedal(raw, bind, lo, hi, cfg.clutch_deadzone_pct, cfg.clutch_invert);
            out.clutch = Some(apply_pedal_linearity(clu, cfg.clutch_linearity_pct));
        }
    }

    let mut hb: Option<f32> = None;
    if let Some(bind) = &cfg.axes[AxisRole::Handbrake as usize] {
        if let Some((raw, lo, hi)) = sample_of(bind) {
            hb = Some(map_pedal(raw, bind, lo, hi, cfg.handbrake_deadzone_pct, cfg.handbrake_invert));
        }
    }

    for role in ButtonRole::ALL {
        if let Some(bind) = &cfg.buttons[role as usize] {
            if let Some(d) = devices::find_device(devs, bind.dev) {
                if d.button_down(bind.button) {
                    out.buttons |= 1u32 << (role as u32);
                }
            }
        }
    }
    if out.btn(ButtonRole::Handbrake) {
        hb = Some(1.0);
    } else if cfg.buttons[ButtonRole::Handbrake as usize].is_some() && hb.is_none() {
        hb = Some(0.0);
    }
    out.handbrake = hb;

    out
}

// --- Live Move-to-Bind & Press-to-Bind Learner ---------------------------------------------------

#[derive(Clone, Debug)]
pub struct AxisBaseline {
    dev: DeviceKey,
    page: u16,
    usage: u16,
    rest: i32,
    min: i32,
    max: i32,
    peak_raw: i32,
    peak_frac: f32,
}

#[derive(Clone, Debug)]
pub enum LearnKind {
    Axis {
        role: AxisRole,
        baselines: Vec<AxisBaseline>,
        /// Once an axis crosses the detection threshold, keep sampling peak travel for ~400 ms
        /// (so pedals calibrate their true resting & pressed endpoints + auto-invert!).
        locked_idx: Option<usize>,
        locked_at_ms: u64,
    },
    Button {
        role: ButtonRole,
        initial_down: Vec<(DeviceKey, u32)>,
    },
}

#[derive(Clone, Debug)]
pub struct LearnSession {
    pub kind: LearnKind,
    pub started_ms: u64,
}

#[derive(Clone, Debug, PartialEq)]
pub enum LearnResult {
    Pending,
    BoundAxis(AxisRole, AxisBind),
    BoundButton(ButtonRole, ButtonBind),
    TimedOut,
}

const LEARN_TIMEOUT_MS: u64 = 10_000;
const AXIS_DETECT_THRESHOLD: f32 = 0.12;
const PEDAL_LOCK_SETTLE_MS: u64 = 450;

impl LearnSession {
    pub fn start_axis(role: AxisRole, devs: &[InputDevice], now_ms: u64) -> Self {
        let mut baselines = Vec::new();
        for d in devs {
            for a in &d.axes {
                if a.seen && a.max > a.min {
                    baselines.push(AxisBaseline {
                        dev: d.key,
                        page: a.page,
                        usage: a.usage,
                        rest: a.raw,
                        min: a.min,
                        max: a.max,
                        peak_raw: a.raw,
                        peak_frac: 0.0,
                    });
                }
            }
        }
        Self {
            kind: LearnKind::Axis { role, baselines, locked_idx: None, locked_at_ms: 0 },
            started_ms: now_ms,
        }
    }

    pub fn start_button(role: ButtonRole, devs: &[InputDevice], now_ms: u64) -> Self {
        let mut initial_down = Vec::new();
        for d in devs {
            for &b in &d.pressed {
                initial_down.push((d.key, b));
            }
        }
        Self {
            kind: LearnKind::Button { role, initial_down },
            started_ms: now_ms,
        }
    }

    pub fn step(&mut self, devs: &[InputDevice], now_ms: u64) -> LearnResult {
        if now_ms.saturating_sub(self.started_ms) >= LEARN_TIMEOUT_MS {
            return LearnResult::TimedOut;
        }
        match &mut self.kind {
            LearnKind::Axis { role, baselines, locked_idx, locked_at_ms } => {
                // Capture any axis that became seen after start.
                for d in devs {
                    for a in &d.axes {
                        if !a.seen || a.max <= a.min {
                            continue;
                        }
                        if !baselines.iter().any(|b| b.dev == d.key && b.page == a.page && b.usage == a.usage) {
                            baselines.push(AxisBaseline {
                                dev: d.key,
                                page: a.page,
                                usage: a.usage,
                                rest: a.raw,
                                min: a.min,
                                max: a.max,
                                peak_raw: a.raw,
                                peak_frac: 0.0,
                            });
                        }
                    }
                }
                let mut best: Option<(usize, f32)> = None;
                for (i, bl) in baselines.iter_mut().enumerate() {
                    let Some(d) = devices::find_device(devs, bl.dev) else { continue };
                    let Some(ax) = d.axis(bl.page, bl.usage) else { continue };
                    if !ax.seen || bl.max <= bl.min {
                        continue;
                    }
                    let span = (bl.max as f64 - bl.min as f64).max(1.0);
                    let delta = ((ax.raw as f64 - bl.rest as f64).abs() / span) as f32;
                    if delta > bl.peak_frac {
                        bl.peak_frac = delta;
                        bl.peak_raw = ax.raw;
                    }
                    if delta >= AXIS_DETECT_THRESHOLD {
                        if best.map(|(_, bf)| delta > bf).unwrap_or(true) {
                            best = Some((i, delta));
                        }
                    }
                }

                if let Some(idx) = *locked_idx {
                    if role.is_bidirectional() || now_ms.saturating_sub(*locked_at_ms) >= PEDAL_LOCK_SETTLE_MS {
                        let bl = &baselines[idx];
                        let auto_invert = !role.is_bidirectional() && bl.peak_raw < bl.rest;
                        let (cal_min, cal_max) = if role.is_bidirectional() {
                            (bl.min, bl.max)
                        } else if auto_invert {
                            // Pedal rested high (`bl.rest`) and moved down to `bl.peak_raw` (use full lower range
                            // if peak reached near bottom, else calibrate directly to observed floor).
                            let lo = bl.peak_raw.min(bl.min);
                            (lo, bl.rest.max(lo + 1))
                        } else {
                            let hi = bl.peak_raw.max(bl.max);
                            (bl.rest.min(hi - 1), hi)
                        };
                        return LearnResult::BoundAxis(
                            *role,
                            AxisBind {
                                dev: bl.dev,
                                page: bl.page,
                                usage: bl.usage,
                                rest: if role.is_bidirectional() {
                                    axis_midpoint(cal_min, cal_max)
                                } else {
                                    bl.rest
                                },
                                cal_min,
                                cal_max,
                                auto_invert,
                            },
                        );
                    }
                } else if let Some((idx, _)) = best {
                    if role.is_bidirectional() {
                        let bl = &baselines[idx];
                        return LearnResult::BoundAxis(
                            *role,
                            AxisBind {
                                dev: bl.dev,
                                page: bl.page,
                                usage: bl.usage,
                                rest: axis_midpoint(bl.min, bl.max),
                                cal_min: bl.min,
                                cal_max: bl.max,
                                auto_invert: false,
                            },
                        );
                    } else {
                        *locked_idx = Some(idx);
                        *locked_at_ms = now_ms;
                    }
                }
                LearnResult::Pending
            }
            LearnKind::Button { role, initial_down } => {
                // Drop buttons from `initial_down` once released so re-engaging an initially held
                // shifter gate or button binds cleanly without restarting the learn session.
                initial_down.retain(|&(dk, btn)| {
                    devices::find_device(devs, dk).map(|d| d.button_down(btn)).unwrap_or(false)
                });
                for d in devs {
                    for &b in &d.pressed {
                        if !initial_down.contains(&(d.key, b)) {
                            return LearnResult::BoundButton(*role, ButtonBind { dev: d.key, button: b });
                        }
                    }
                }
                LearnResult::Pending
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::devices::{AxisSample, Backend};

    fn make_moza_and_fanatec(steer_raw: i32, gas_raw: i32, brake_raw: i32, clutch_raw: i32, paddle_up: bool) -> Vec<InputDevice> {
        alloc::vec![
            InputDevice {
                key: DeviceKey { vid: 0x346E, pid: 0x0004, occ: 0 },
                name: String::from("MOZA R9 Base"),
                backend: Backend::Hid,
                tag: String::from("vid_346e&pid_0004"),
                axes: alloc::vec![AxisSample {
                    page: hid::PAGE_GENERIC,
                    usage: 0x30,
                    name: String::from("X"),
                    raw: steer_raw,
                    min: -32768,
                    max: 32767,
                    seen: true,
                    travel: None,
                }],
                button_count: 16,
                pressed: if paddle_up { alloc::vec![2] } else { Vec::new() },
                live: true,
                reports: 10,
                note: String::new(),
            },
            InputDevice {
                key: DeviceKey { vid: 0x0EB7, pid: 0x183B, occ: 0 },
                name: String::from("Fanatec ClubSport Pedals V3"),
                backend: Backend::Hid,
                tag: String::from("vid_0eb7&pid_183b"),
                axes: alloc::vec![
                    // Inverted gas pedal (rests at 65535, pressed = 0)
                    AxisSample {
                        page: hid::PAGE_GENERIC,
                        usage: 0x31,
                        name: String::from("Y"),
                        raw: gas_raw,
                        min: 0,
                        max: 65535,
                        seen: true,
                        travel: None,
                    },
                    // Load-cell brake with resting offset at 4200, pressed = 65535
                    AxisSample {
                        page: hid::PAGE_GENERIC,
                        usage: 0x32,
                        name: String::from("Z"),
                        raw: brake_raw,
                        min: 0,
                        max: 65535,
                        seen: true,
                        travel: None,
                    },
                    AxisSample {
                        page: hid::PAGE_SIMULATION,
                        usage: hid::USAGE_SIM_CLUTCH,
                        name: String::from("Clutch"),
                        raw: clutch_raw,
                        min: 0,
                        max: 65535,
                        seen: true,
                        travel: None,
                    },
                ],
                button_count: 0,
                pressed: Vec::new(),
                live: true,
                reports: 10,
                note: String::new(),
            },
        ]
    }

    #[test]
    fn move_to_bind_auto_detects_moza_steer_and_fanatec_inverted_gas_and_loadcell_brake() {
        let rest_devs = make_moza_and_fanatec(0, 65535, 4200, 0, false);

        // 1. Bind Moza Steering
        let mut learn = LearnSession::start_axis(AxisRole::Steering, &rest_devs, 1000);
        let turned = make_moza_and_fanatec(12000, 65535, 4200, 0, false);
        let res = learn.step(&turned, 1100);
        let steer_bind = match res {
            LearnResult::BoundAxis(AxisRole::Steering, b) => b,
            other => panic!("expected BoundAxis Steering, got {other:?}"),
        };
        assert_eq!(steer_bind.dev.vid, 0x346E);
        assert!(!steer_bind.auto_invert);

        // 2. Bind Fanatec inverted Gas pedal (rest=65535 -> pressed=5000)
        let mut learn_gas = LearnSession::start_axis(AxisRole::Throttle, &rest_devs, 2000);
        let pressed_gas = make_moza_and_fanatec(0, 5000, 4200, 0, false);
        assert_eq!(learn_gas.step(&pressed_gas, 2100), LearnResult::Pending);
        let gas_bind = match learn_gas.step(&pressed_gas, 2600) {
            LearnResult::BoundAxis(AxisRole::Throttle, b) => b,
            other => panic!("expected BoundAxis Throttle, got {other:?}"),
        };
        assert_eq!(gas_bind.dev.vid, 0x0EB7);
        assert!(gas_bind.auto_invert, "Fanatec inverted gas pedal must auto-detect invert!");
        assert_eq!(gas_bind.rest, 65535);

        // 3. Bind Fanatec load-cell Brake pedal (rest=4200 -> pressed=65535)
        let mut learn_brk = LearnSession::start_axis(AxisRole::Brake, &rest_devs, 3000);
        let pressed_brk = make_moza_and_fanatec(0, 65535, 65535, 0, false);
        assert_eq!(learn_brk.step(&pressed_brk, 3100), LearnResult::Pending);
        let brk_bind = match learn_brk.step(&pressed_brk, 3600) {
            LearnResult::BoundAxis(AxisRole::Brake, b) => b,
            other => panic!("expected BoundAxis Brake, got {other:?}"),
        };
        assert!(!brk_bind.auto_invert);
        assert_eq!(brk_bind.rest, 4200);

        // 4. Verify live outputs at rest = 0 (no load-cell drag, no inverted gas stuck at 1.0!)
        let mut cfg = Config::default();
        cfg.enabled = true;
        cfg.axes[AxisRole::Steering as usize] = Some(steer_bind);
        cfg.axes[AxisRole::Throttle as usize] = Some(gas_bind);
        cfg.axes[AxisRole::Brake as usize] = Some(brk_bind);
        let at_rest = compute(&cfg, &rest_devs);
        assert_eq!(at_rest.steer, Some(0.0));
        assert_eq!(at_rest.throttle, Some(0.0));
        assert_eq!(at_rest.brake, Some(0.0));

        // 5. Half-pressed inverted Fanatec gas & half-pressed load-cell brake
        let active = make_moza_and_fanatec(8192, 32768, 34868, 0, true);
        let out = compute(&cfg, &active);
        assert!(out.steer.unwrap() > 0.35, "360° lock on 900° wheel amplifies 25% turn cleanly");
        assert!((out.throttle.unwrap() - 0.485).abs() < 0.05);
        assert!((out.brake.unwrap() - 0.485).abs() < 0.05);
    }

    #[test]
    fn steering_lock_deadzone_linearity_and_invert() {
        let bind = AxisBind {
            dev: DeviceKey { vid: 0x346E, pid: 0x0004, occ: 0 },
            page: 0x01,
            usage: 0x30,
            rest: 0,
            cal_min: -32768,
            cal_max: 32767,
            auto_invert: false,
        };
        // Inside 5% deadzone -> 0
        assert_eq!(map_steering(1000, &bind, -32768, 32767, 2.5, 5, 13, false), 0.0);
        // Linearity 2.0 softens small center movements vs 1.0
        let lin1 = map_steering(10000, &bind, -32768, 32767, 1.0, 0, 10, false);
        let lin2 = map_steering(10000, &bind, -32768, 32767, 1.0, 0, 20, false);
        assert!(lin2 < lin1 && lin2 > 0.0);
        // Invert flips sign
        let inv = map_steering(10000, &bind, -32768, 32767, 1.0, 0, 10, true);
        assert!((inv + lin1).abs() < 1e-4);
    }

    #[test]
    fn combined_pedals_split_center_axis() {
        let bind = AxisBind {
            dev: DeviceKey { vid: 0x046D, pid: 0xC24F, occ: 0 },
            page: 0x01,
            usage: 0x31,
            rest: 32768,
            cal_min: 0,
            cal_max: 65535,
            auto_invert: false,
        };
        let (t0, b0) = map_combined_pedals(32768, &bind, 0, 65535, 3, 3, false);
        assert_eq!((t0, b0), (0.0, 0.0));
        let (t1, b1) = map_combined_pedals(65535, &bind, 0, 65535, 3, 3, false);
        assert!((t1 - 1.0).abs() < 1e-4 && b1 == 0.0);
        let (t2, b2) = map_combined_pedals(0, &bind, 0, 65535, 3, 3, false);
        assert!(t2 == 0.0 && (b2 - 1.0).abs() < 1e-4);
    }

    #[test]
    fn config_kv_round_trips_multi_device_bindings() {
        let mut cfg = Config::default();
        cfg.enabled = true;
        cfg.steer_lock_deg = 540;
        cfg.steer_sens_pct = 125;
        cfg.steer_deadzone_pct = 4;
        cfg.steer_linearity_tenths = 16;
        cfg.brake_to_reverse = false;
        cfg.mt_shift_preset = ShiftPreset::CircleSquare;
        cfg.axes[AxisRole::Steering as usize] = Some(AxisBind {
            dev: DeviceKey { vid: 0x346E, pid: 0x0004, occ: 0 },
            page: 0x01,
            usage: 0x30,
            rest: 0,
            cal_min: -32768,
            cal_max: 32767,
            auto_invert: false,
        });
        cfg.axes[AxisRole::Brake as usize] = Some(AxisBind {
            dev: DeviceKey { vid: 0x0EB7, pid: 0x183B, occ: 0 },
            page: 0x02,
            usage: 0xC5,
            rest: 4200,
            cal_min: 4200,
            cal_max: 65535,
            auto_invert: true,
        });
        cfg.buttons[ButtonRole::ShiftUp as usize] = Some(ButtonBind {
            dev: DeviceKey { vid: 0x346E, pid: 0x0004, occ: 0 },
            button: 12,
        });

        let pairs = cfg.to_kv();
        let mut parsed = Config::default();
        parsed.apply_kv(|k| pairs.iter().find(|(pk, _)| pk == k).map(|(_, v)| v.as_str()));
        assert_eq!(parsed, cfg);
    }

    #[test]
    fn press_to_bind_ignores_already_held_buttons() {
        let held = make_moza_and_fanatec(0, 65535, 4200, 0, true);
        let mut learn = LearnSession::start_button(ButtonRole::ShiftUp, &held, 100);
        // Button 2 was already held -> stays Pending
        assert_eq!(learn.step(&held, 200), LearnResult::Pending);
        let mut next = held.clone();
        next[0].pressed.push(5);
        assert_eq!(
            learn.step(&next, 300),
            LearnResult::BoundButton(
                ButtonRole::ShiftUp,
                ButtonBind { dev: DeviceKey { vid: 0x346E, pid: 0x0004, occ: 0 }, button: 5 }
            )
        );
    }

    #[test]
    fn recalibrate_resting_centers_updates_load_cell_offset() {
        let mut cfg = Config::default();
        cfg.axes[AxisRole::Brake as usize] = Some(AxisBind {
            dev: DeviceKey { vid: 0x0EB7, pid: 0x183B, occ: 0 },
            page: 0x01,
            usage: 0x32,
            rest: 0,
            cal_min: 0,
            cal_max: 65535,
            auto_invert: false,
        });
        let devs = make_moza_and_fanatec(0, 65535, 6100, 0, false);
        assert_eq!(cfg.recalibrate_resting_centers(&devs), 1);
        assert_eq!(cfg.axes[AxisRole::Brake as usize].unwrap().rest, 6100);
        let out = compute(&cfg, &devs);
        assert_eq!(out.brake, Some(0.0));
    }

    #[test]
    fn curve_pow_is_monotonic_and_lock_cycles_cleanly() {
        let mut prev = 0.0f32;
        for step in 1..=20 {
            let x = step as f32 / 20.0;
            let y = curve_pow(x, 1.8);
            assert!(y > prev && y <= 1.0001);
            prev = y;
        }
        let mut cfg = Config::default();
        assert_eq!(cfg.steer_lock_deg, 360);
        cfg.next_steer_lock();
        assert_eq!(cfg.steer_lock_deg, 540);
        cfg.prev_steer_lock();
        assert_eq!(cfg.steer_lock_deg, 360);
    }

    #[test]
    fn fanatec_clubsport_0_4095_pedals_bind_and_recalibrate_clears_stale_auto_invert() {
        let csp = |x: i32, y: i32| {
            alloc::vec![InputDevice {
                key: DeviceKey { vid: 0x0EB7, pid: 0x183B, occ: 0 },
                name: String::from("ClubSportPedal"),
                backend: Backend::Hid,
                tag: String::from("vid_0eb7&pid_183b"),
                axes: alloc::vec![
                    AxisSample { page: 0x01, usage: 0x30, name: String::from("X"), raw: x, min: 0, max: 4095, seen: true, travel: Some((0, x)) },
                    AxisSample { page: 0x01, usage: 0x31, name: String::from("Y"), raw: y, min: 0, max: 4095, seen: true, travel: Some((0, y)) },
                ],
                button_count: 0,
                pressed: Vec::new(),
                live: true,
                reports: 100,
                note: String::new(),
            }]
        };

        // Bind throttle on 0..4095 non-inverted Fanatec CSP (rest=0 -> press=4095)
        let mut learn = LearnSession::start_axis(AxisRole::Throttle, &csp(0, 0), 1000);
        assert_eq!(learn.step(&csp(2048, 0), 1100), LearnResult::Pending);
        let thr_bind = match learn.step(&csp(4095, 0), 1600) {
            LearnResult::BoundAxis(AxisRole::Throttle, b) => b,
            other => panic!("expected Throttle bind, got {other:?}"),
        };
        assert!(!thr_bind.auto_invert);
        assert_eq!((thr_bind.rest, thr_bind.cal_min, thr_bind.cal_max), (0, 0, 4095));

        // Bind stiff load-cell brake reaching 15% (615/4095 > 12% threshold)
        let mut learn_b = LearnSession::start_axis(AxisRole::Brake, &csp(0, 0), 2000);
        assert_eq!(learn_b.step(&csp(0, 615), 2100), LearnResult::Pending);
        let brk_bind = match learn_b.step(&csp(0, 2048), 2600) {
            LearnResult::BoundAxis(AxisRole::Brake, b) => b,
            other => panic!("expected Brake bind, got {other:?}"),
        };
        assert!(!brk_bind.auto_invert);

        // If a pedal accidentally had stale auto_invert=true, recalibrating at rest=0 clears auto_invert!
        let mut cfg = Config::default();
        cfg.enabled = true;
        cfg.axes[AxisRole::Throttle as usize] = Some(AxisBind { auto_invert: true, ..thr_bind });
        cfg.axes[AxisRole::Brake as usize] = Some(brk_bind);
        assert_eq!(cfg.recalibrate_resting_centers(&csp(0, 0)), 2);
        assert!(!cfg.axes[AxisRole::Throttle as usize].unwrap().auto_invert);
        let out_rest = compute(&cfg, &csp(0, 0));
        assert_eq!(out_rest.throttle, Some(0.0));
        assert_eq!(out_rest.brake, Some(0.0));

        let out_half = compute(&cfg, &csp(2048, 4095));
        assert!((out_half.throttle.unwrap() - 0.485).abs() < 0.03);
        assert!((out_half.brake.unwrap() - 1.0).abs() < 0.01);
        assert_eq!(ShiftPreset::from_u8(3), ShiftPreset::Off);
    }

    #[test]
    fn ffb_config_round_trip_and_clamping() {
        let mut cfg = Config::default();
        assert!(cfg.ffb_enabled);
        assert_eq!(cfg.ffb_strength_pct, 70);
        assert_eq!(cfg.ffb_centering_pct, 80);
        assert_eq!(cfg.ffb_center_boost_pct, 0);
        assert_eq!(cfg.ffb_rumble_pct, 60);
        assert_eq!(cfg.ffb_impact_pct, 100);
        assert!(!cfg.ffb_invert);

        cfg.ffb_enabled = false;
        cfg.ffb_strength_pct = 55;
        cfg.ffb_centering_pct = 90;
        cfg.ffb_center_boost_pct = 120;
        cfg.ffb_rumble_pct = 35;
        cfg.ffb_impact_pct = 180;
        cfg.ffb_invert = true;

        let kv = cfg.to_kv();
        let mut reloaded = Config::default();
        reloaded.apply_kv(|k| kv.iter().find(|(pk, _)| pk == k).map(|(_, v)| v.as_str()));
        assert_eq!(reloaded, cfg);

        // Launcher TOML keys also apply and clamp cleanly above max (100 / 200).
        let toml = [
            ("ffb_enabled", "true"),
            ("ffb_strength_pct", "150"),
            ("ffb_centering_pct", "40"),
            ("ffb_center_boost_pct", "350"),
            ("ffb_rumble_pct", "20"),
            ("ffb_impact_pct", "250"),
            ("ffb_invert", "false"),
        ];
        reloaded.apply_kv(|k| toml.iter().find(|(pk, _)| *pk == k).map(|(_, v)| *v));
        assert!(reloaded.ffb_enabled);
        assert_eq!(reloaded.ffb_strength_pct, 100);
        assert_eq!(reloaded.ffb_centering_pct, 40);
        assert_eq!(reloaded.ffb_center_boost_pct, 200);
        assert_eq!(reloaded.ffb_rumble_pct, 20);
        assert_eq!(reloaded.ffb_impact_pct, 200);
        assert!(!reloaded.ffb_invert);
    }

    #[test]
    fn h_shifter_and_mt_button_bindings_round_trip_and_resolve_active_gear() {
        let mut cfg = Config::default();
        assert!(!cfg.has_any_h_shifter_binding());
        let shifter = DeviceKey { vid: 0x046D, pid: 0xC24F, occ: 0 };
        cfg.buttons[ButtonRole::GearReverse as usize] = Some(ButtonBind { dev: shifter, button: 18 });
        cfg.buttons[ButtonRole::Gear1 as usize] = Some(ButtonBind { dev: shifter, button: 12 });
        cfg.buttons[ButtonRole::Gear6 as usize] = Some(ButtonBind { dev: shifter, button: 17 });
        cfg.buttons[ButtonRole::TransMode as usize] = Some(ButtonBind { dev: shifter, button: 4 });
        cfg.buttons[ButtonRole::RangeToggle as usize] = Some(ButtonBind { dev: shifter, button: 5 });
        cfg.buttons[ButtonRole::SplitterToggle as usize] = Some(ButtonBind { dev: shifter, button: 6 });
        assert!(cfg.has_any_h_shifter_binding());

        let kv = cfg.to_kv();
        let mut reloaded = Config::default();
        reloaded.apply_kv(|k| kv.iter().find(|(pk, _)| pk == k).map(|(_, v)| v.as_str()));
        assert_eq!(reloaded, cfg);

        let dev_with = |pressed: Vec<u32>| {
            alloc::vec![InputDevice {
                key: shifter,
                name: String::from("Logitech Shifter"),
                backend: Backend::Hid,
                tag: String::from("vid_046d&pid_c24f"),
                axes: Vec::new(),
                button_count: 24,
                pressed,
                live: true,
                reports: 1,
                note: String::new(),
            }]
        };
        assert_eq!(compute(&reloaded, &dev_with(alloc::vec![])).active_h_gear(), None);
        assert_eq!(compute(&reloaded, &dev_with(alloc::vec![18])).active_h_gear(), Some(-1));
        assert_eq!(compute(&reloaded, &dev_with(alloc::vec![12])).active_h_gear(), Some(1));
        assert_eq!(compute(&reloaded, &dev_with(alloc::vec![17])).active_h_gear(), Some(6));

        // Re-engaging a button that was initially held down binds cleanly after release!
        let mut learn = LearnSession::start_button(ButtonRole::Gear1, &dev_with(alloc::vec![12]), 1000);
        assert_eq!(learn.step(&dev_with(alloc::vec![12]), 1050), LearnResult::Pending);
        assert_eq!(learn.step(&dev_with(alloc::vec![]), 1100), LearnResult::Pending);
        assert_eq!(
            learn.step(&dev_with(alloc::vec![12]), 1150),
            LearnResult::BoundButton(ButtonRole::Gear1, ButtonBind { dev: shifter, button: 12 })
        );
    }

    #[test]
    fn load_merged_preserves_in_game_bindings_against_empty_launcher_toml_and_applies_changed_sliders() {
        // Reproduce HUC Tonton's exact bug: user bound MOZA R9 + Fanatec pedals + H-shifter in-game
        // (`store.txt`) while `mods/viper_universal_wheel.toml` (from Launcher UI) had `enabled=false`,
        // `mt_shift_preset=3` (Off), and empty `axis_*=""` / `btn_*=""` placeholders!
        let moza = DeviceKey { vid: 0x346E, pid: 0x0002, occ: 0 };
        let fanatec = DeviceKey { vid: 0x0EB7, pid: 0x183B, occ: 0 };
        let mut saved = Config::default();
        saved.enabled = true;
        saved.steer_lock_deg = 900;
        saved.steer_sens_pct = 90;
        saved.mt_shift_preset = ShiftPreset::Off; // Legacy Off from v0.1.1-v0.1.3
        saved.axes[AxisRole::Steering as usize] = Some(AxisBind {
            dev: moza, page: 0x01, usage: 0x30, rest: 32736, cal_min: 0, cal_max: 65535, auto_invert: false,
        });
        saved.axes[AxisRole::Clutch as usize] = Some(AxisBind {
            dev: fanatec, page: 0x01, usage: 0x32, rest: 0, cal_min: 0, cal_max: 4095, auto_invert: false,
        });
        saved.buttons[ButtonRole::ShiftUp as usize] = Some(ButtonBind { dev: moza, button: 14 });
        saved.buttons[ButtonRole::ShiftDown as usize] = Some(ButtonBind { dev: moza, button: 13 });
        saved.buttons[ButtonRole::GearReverse as usize] = Some(ButtonBind { dev: moza, button: 113 });
        saved.buttons[ButtonRole::Gear1 as usize] = Some(ButtonBind { dev: moza, button: 114 });
        saved.buttons[ButtonRole::Gear6 as usize] = Some(ButtonBind { dev: moza, button: 119 });

        let mut store_pairs = saved.to_kv();
        // Simulate upgrading from v0.1.3 where `wheel.mt_direct_bridge` wasn't saved yet.
        store_pairs.retain(|(k, _)| k != "wheel.mt_direct_bridge");

        let launcher_toml: Vec<(String, String)> = [
            ("enabled", "false"),
            ("steer_lock_deg", "900"),
            ("ffb_strength_pct", "100"),
            ("mt_shift_preset", "3"),
            ("axis_steer", ""),
            ("axis_clutch", ""),
            ("btn_shift_up", ""),
            ("btn_shift_down", ""),
            ("btn_gear_r", ""),
            ("btn_gear_1", ""),
            ("btn_gear_6", ""),
        ]
        .iter()
        .map(|(k, v)| (String::from(*k), String::from(*v)))
        .collect();

        // 1st boot on v0.1.4: ALL in-game bindings & enabled=true MUST survive, AND mt_direct_bridge=true!
        let (cfg1, snaps1) = Config::load_merged(&store_pairs, &launcher_toml);
        assert!(cfg1.enabled, "stale enabled=false in Launcher TOML must never disable wheel");
        assert!(cfg1.mt_direct_bridge, "Direct MT Bridge must default true even when legacy preset is Off");
        assert_eq!(cfg1.axes[AxisRole::Steering as usize], saved.axes[AxisRole::Steering as usize]);
        assert_eq!(cfg1.axes[AxisRole::Clutch as usize], saved.axes[AxisRole::Clutch as usize]);
        assert_eq!(cfg1.buttons[ButtonRole::ShiftUp as usize], Some(ButtonBind { dev: moza, button: 14 }));
        assert_eq!(cfg1.buttons[ButtonRole::GearReverse as usize], Some(ButtonBind { dev: moza, button: 113 }));
        assert_eq!(cfg1.buttons[ButtonRole::Gear1 as usize], Some(ButtonBind { dev: moza, button: 114 }));
        assert_eq!(cfg1.buttons[ButtonRole::Gear6 as usize], Some(ButtonBind { dev: moza, button: 119 }));

        // Persist updated store + snapshots, then edit ONLY `steer_lock_deg` in Launcher UI (900 -> 540).
        let mut store2 = cfg1.to_kv();
        store2.extend(snaps1);
        let mut launcher_toml2 = launcher_toml.clone();
        launcher_toml2.iter_mut().find(|(k, _)| k == "steer_lock_deg").unwrap().1 = String::from("540");

        let (cfg2, _snaps2) = Config::load_merged(&store2, &launcher_toml2);
        assert_eq!(cfg2.steer_lock_deg, 540, "changed Launcher UI slider must apply cleanly");
        assert!(cfg2.enabled, "unchanged enabled=false in Launcher TOML must still not override store.txt");
        assert_eq!(cfg2.buttons[ButtonRole::Gear1 as usize], Some(ButtonBind { dev: moza, button: 114 }));
        assert_eq!(cfg2.buttons[ButtonRole::ShiftUp as usize], Some(ButtonBind { dev: moza, button: 14 }));

        // Explicit `"none"` (user clicked Clear in Launcher UI) MUST unbind that specific button.
        let mut launcher_toml3 = launcher_toml2.clone();
        launcher_toml3.iter_mut().find(|(k, _)| k == "btn_gear_6").unwrap().1 = String::from("none");
        let (cfg3, _) = Config::load_merged(&store2, &launcher_toml3);
        assert_eq!(cfg3.buttons[ButtonRole::Gear6 as usize], None);
        assert_eq!(cfg3.buttons[ButtonRole::Gear1 as usize], Some(ButtonBind { dev: moza, button: 114 }));
    }

    #[test]
    fn load_merged_handles_prefix_stripped_store_with_prefix_output() {
        // Regression test for v0.1.4 root cause: `viper::Store::with_prefix("wheel.")` strips
        // `"wheel."` from every key! Passing stripped keys MUST still restore every axis, button,
        // H-shifter gear, FFB center boost, and snapshot cleanly.
        let moza = DeviceKey { vid: 0x346E, pid: 0x0002, occ: 0 };
        let mut saved = Config::default();
        saved.enabled = true;
        saved.steer_lock_deg = 540;
        saved.ffb_center_boost_pct = 140;
        saved.axes[AxisRole::Steering as usize] = Some(AxisBind {
            dev: moza, page: 0x01, usage: 0x30, rest: 32768, cal_min: 0, cal_max: 65535, auto_invert: false,
        });
        saved.buttons[ButtonRole::ShiftUp as usize] = Some(ButtonBind { dev: moza, button: 14 });
        saved.buttons[ButtonRole::Gear1 as usize] = Some(ButtonBind { dev: moza, button: 114 });

        let stripped_store: Vec<(String, String)> = saved
            .to_kv()
            .into_iter()
            .map(|(k, v)| (String::from(k.strip_prefix("wheel.").unwrap_or(&k)), v))
            .collect();

        let toml = alloc::vec![
            (String::from("enabled"), String::from("false")),
            (String::from("steer_lock_deg"), String::from("360")),
        ];

        let (cfg, snaps) = Config::load_merged(&stripped_store, &toml);
        assert!(cfg.enabled);
        assert_eq!(cfg.steer_lock_deg, 540);
        assert_eq!(cfg.ffb_center_boost_pct, 140);
        assert_eq!(cfg.axes[AxisRole::Steering as usize], saved.axes[AxisRole::Steering as usize]);
        assert_eq!(cfg.buttons[ButtonRole::ShiftUp as usize], Some(ButtonBind { dev: moza, button: 14 }));
        assert_eq!(cfg.buttons[ButtonRole::Gear1 as usize], Some(ButtonBind { dev: moza, button: 114 }));
        assert!(snaps.iter().any(|(k, v)| k == "wheel.toml.steer_lock_deg" && v == "360"));
    }

    #[test]
    fn pedal_linearity_endpoints_identity_and_monotonicity() {
        for pct in [50u16, 75, 100, 125, 150, 200, 250] {
            // Exact endpoints for every curve.
            assert_eq!(apply_pedal_linearity(0.0, pct), 0.0);
            assert_eq!(apply_pedal_linearity(-0.25, pct), 0.0);
            assert_eq!(apply_pedal_linearity(f32::NAN, pct), 0.0);
            assert_eq!(apply_pedal_linearity(1.0, pct), 1.0);
            assert_eq!(apply_pedal_linearity(1.5, pct), 1.0);

            // Strict monotonicity across (0, 1) and accuracy vs exact x.powf(gamma).
            let gamma = pct as f32 / 100.0;
            let mut prev = 0.0f32;
            for step in 1..=100 {
                let x = step as f32 / 100.0;
                let y = apply_pedal_linearity(x, pct);
                assert!(y > prev, "not strictly monotonic at pct={pct} x={x}: {y} <= {prev}");
                assert!(y <= 1.0);
                let expected = x.powf(gamma);
                assert!(
                    (y - expected).abs() < 1e-5,
                    "curve mismatch at pct={pct} x={x}: got {y}, expected {expected}"
                );
                prev = y;
            }
        }

        // Exact identity at 100%.
        for step in 0..=50 {
            let x = step as f32 / 50.0;
            assert_eq!(apply_pedal_linearity(x, 100), x);
        }

        // Clamping outside [50, 250].
        assert_eq!(apply_pedal_linearity(0.25, 10), apply_pedal_linearity(0.25, 50));
        assert_eq!(apply_pedal_linearity(0.25, 400), apply_pedal_linearity(0.25, 250));
        // Gamma < 1 boosts mid-travel; gamma > 1 softens mid-travel.
        assert!(apply_pedal_linearity(0.5, 50) > 0.5);
        assert!(apply_pedal_linearity(0.5, 200) < 0.5);
    }

    #[test]
    fn pedal_linearity_persists_and_shapes_compute_outputs() {
        let mut cfg = Config::default();
        assert_eq!(cfg.throttle_linearity_pct, 100);
        assert_eq!(cfg.brake_linearity_pct, 100);
        assert_eq!(cfg.clutch_linearity_pct, 100);

        cfg.throttle_linearity_pct = 150;
        cfg.brake_linearity_pct = 200;
        cfg.clutch_linearity_pct = 75;
        cfg.throttle_deadzone_pct = 0;
        cfg.brake_deadzone_pct = 0;
        cfg.clutch_deadzone_pct = 0;

        let kv = cfg.to_kv();
        let mut restored = Config::default();
        restored.apply_kv(|k| kv.iter().find(|(pk, _)| pk == k).map(|(_, v)| v.as_str()));
        assert_eq!(restored.throttle_linearity_pct, 150);
        assert_eq!(restored.brake_linearity_pct, 200);
        assert_eq!(restored.clutch_linearity_pct, 75);

        // Also verify TOML key parsing & clamping.
        let toml = alloc::vec![
            (String::from("throttle_linearity_pct"), String::from("30")),
            (String::from("brake_linearity_pct"), String::from("300")),
            (String::from("clutch_linearity_pct"), String::from("120")),
        ];
        let (from_toml, _) = Config::load_merged(&[], &toml);
        assert_eq!(from_toml.throttle_linearity_pct, 50);
        assert_eq!(from_toml.brake_linearity_pct, 250);
        assert_eq!(from_toml.clutch_linearity_pct, 120);

        // Verify compute() applies each pedal's own linearity curve after normalization.
        let fanatec = DeviceKey { vid: 0x0EB7, pid: 0x183B, occ: 0 };
        cfg.axes[AxisRole::Throttle as usize] = Some(AxisBind {
            dev: fanatec, page: 0x01, usage: 0x30, rest: 0, cal_min: 0, cal_max: 1000, auto_invert: false,
        });
        cfg.axes[AxisRole::Brake as usize] = Some(AxisBind {
            dev: fanatec, page: 0x01, usage: 0x31, rest: 0, cal_min: 0, cal_max: 1000, auto_invert: false,
        });
        cfg.axes[AxisRole::Clutch as usize] = Some(AxisBind {
            dev: fanatec, page: 0x01, usage: 0x32, rest: 0, cal_min: 0, cal_max: 1000, auto_invert: false,
        });
        let devs = alloc::vec![InputDevice {
            key: fanatec,
            name: String::from("ClubSportPedal"),
            backend: Backend::Hid,
            tag: String::from("vid_0eb7&pid_183b"),
            axes: alloc::vec![
                AxisSample { page: 0x01, usage: 0x30, name: String::from("X"), raw: 500, min: 0, max: 1000, seen: true, travel: Some((0, 1000)) },
                AxisSample { page: 0x01, usage: 0x31, name: String::from("Y"), raw: 500, min: 0, max: 1000, seen: true, travel: Some((0, 1000)) },
                AxisSample { page: 0x01, usage: 0x32, name: String::from("Z"), raw: 500, min: 0, max: 1000, seen: true, travel: Some((0, 1000)) },
            ],
            button_count: 0,
            pressed: Vec::new(),
            live: true,
            reports: 100,
            note: String::new(),
        }];
        let out = compute(&cfg, &devs);
        assert!((out.throttle.unwrap() - 0.5f32.powf(1.5)).abs() < 1e-4);
        assert!((out.brake.unwrap() - 0.5f32.powf(2.0)).abs() < 1e-4);
        assert!((out.clutch.unwrap() - 0.5f32.powf(0.75)).abs() < 1e-4);
    }

    #[test]
    fn steering_always_centers_on_hardware_midpoint_ignoring_offcenter_saved_rest() {
        // Reproduces HUC Tonton's exact MOZA R9 Base log (`range=0..65535`, stale saved `rest=31844`).
        let moza = DeviceKey { vid: 0x346E, pid: 0x0002, occ: 0 };
        let stale_bind = AxisBind {
            dev: moza,
            page: 0x01,
            usage: 0x30,
            rest: 31844, // ~13 deg left of true center 32768!
            cal_min: 0,
            cal_max: 65535,
            auto_invert: false,
        };

        // At true hardware center (32768), BOTH game steering and physical FFB wheel position MUST be 0.0!
        assert_eq!(map_steering_physical(32768, &stale_bind, 0, 65535, false), 0.0);
        assert_eq!(map_steering(32768, &stale_bind, 0, 65535, 1.5, 0, 13, false), 0.0);

        // Full left (0) and full right (65535) must be strictly symmetric (-1.0 / +1.0).
        assert!((map_steering_physical(0, &stale_bind, 0, 65535, false) + 1.0).abs() < 1e-4);
        assert!((map_steering_physical(65535, &stale_bind, 0, 65535, false) - 1.0).abs() < 1e-4);

        // Symmetric deflection around hardware center (32768 ± 4096) produces equal & opposite forces.
        let left = map_steering_physical(32768 - 4096, &stale_bind, 0, 65535, false);
        let right = map_steering_physical(32768 + 4096, &stale_bind, 0, 65535, false);
        assert!((left + right).abs() < 1e-4 && right > 0.12);

        // Signed -32768..32767 wheelbase also centers cleanly at 0.
        let signed_bind = AxisBind { rest: -1500, cal_min: -32768, cal_max: 32767, ..stale_bind };
        assert_eq!(map_steering_physical(0, &signed_bind, -32768, 32767, false), 0.0);
        assert_eq!(map_steering(0, &signed_bind, -32768, 32767, 1.0, 0, 10, false), 0.0);

        // Move-to-Bind starting with an unpowered DD wheel slumped at 31844 MUST store hardware midpoint 32768.
        let make_moza = |raw: i32| {
            alloc::vec![InputDevice {
                key: moza,
                name: String::from("MOZA R9 Base"),
                backend: Backend::Hid,
                tag: String::from("vid_346e&pid_0002&mi_02"),
                axes: alloc::vec![AxisSample {
                    page: 0x01,
                    usage: 0x30,
                    name: String::from("X"),
                    raw,
                    min: 0,
                    max: 65535,
                    seen: true,
                    travel: Some((0, 65535)),
                }],
                button_count: 128,
                pressed: Vec::new(),
                live: true,
                reports: 50,
                note: String::new(),
            }]
        };
        let mut learn = LearnSession::start_axis(AxisRole::Steering, &make_moza(31844), 1000);
        let bound = match learn.step(&make_moza(48000), 1100) {
            LearnResult::BoundAxis(AxisRole::Steering, b) => b,
            other => panic!("expected BoundAxis Steering, got {other:?}"),
        };
        assert_eq!(bound.rest, 32768, "steering bind must store hardware midpoint 32768, not slumped rim 31844");

        // Recalibrating resting centers while wheel sits off-center at 31844 resets steering rest to 32768.
        let mut cfg = Config::default();
        cfg.axes[AxisRole::Steering as usize] = Some(stale_bind);
        assert_eq!(cfg.recalibrate_resting_centers(&make_moza(31844)), 1);
        assert_eq!(cfg.axes[AxisRole::Steering as usize].unwrap().rest, 32768);

        // Deadzone on game steering does NOT create a deadzone hole on physical FFB steering.
        cfg.steer_deadzone_pct = 10;
        let out_near_center = compute(&cfg, &make_moza(32768 + 1500));
        assert_eq!(out_near_center.steer, Some(0.0));
        assert!(out_near_center.steer_physical.unwrap() > 0.04);
    }

    #[test]
    fn gear_shift_ffb_config_round_trips_store_and_toml() {
        let mut cfg = Config::default();
        assert!(cfg.ffb_shift_enabled);
        assert_eq!(cfg.ffb_shift_pct, 70);

        cfg.ffb_shift_enabled = false;
        cfg.ffb_shift_pct = 85;
        let kv = cfg.to_kv();
        let mut restored = Config::default();
        restored.apply_kv(|k| kv.iter().find(|(pk, _)| pk == k).map(|(_, v)| v.as_str()));
        assert!(!restored.ffb_shift_enabled);
        assert_eq!(restored.ffb_shift_pct, 85);

        let toml = [
            ("ffb_shift_enabled", "true"),
            ("ffb_shift_pct", "140"),
        ];
        restored.apply_kv(|k| toml.iter().find(|(pk, _)| *pk == k).map(|(_, v)| *v));
        assert!(restored.ffb_shift_enabled);
        assert_eq!(restored.ffb_shift_pct, 100);
    }
}
