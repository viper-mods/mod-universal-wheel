//! Multi-device read-only USB HID reader (`hid.dll` + `setupapi.dll` + `kernel32.dll` via dynamic
//! PEB resolution — zero static Windows imports).
//!
//! Designed for sim-racing hardware including mixed-brand multi-USB setups (e.g. Moza wheelbase +
//! separate Fanatec USB pedals + USB handbrake/shifter):
//! - Accepts Generic Desktop (`0x01`) Joystick/Gamepad/Multi-axis, Simulation Controls (`0x02`)
//!   Automobile/Driving devices, and non-keyboard/non-mouse collections with >= 1 axis or >= 4
//!   buttons (covers standalone USB pedals, 1-axis load-cell handbrakes, and button-only shifters).
//! - Parses both Generic Desktop (`0x01`, usages `0x30..=0x38` + `0x39` Hat) and Simulation
//!   Controls (`0x02`: `0xC8` Steering, `0xC4` Accelerator, `0xC5` Brake, `0xC6` Clutch, `0xC7`
//!   Shifter, `0xBB` Throttle, `0xBA` Rudder) with full 16-bit signed/unsigned precision.
//! - Uses shared read/write access and non-blocking overlapped `ReadFile` (with `HidD_GetInputReport`
//!   seeding & fallback) so USB I/O never stalls the game's render or physics threads.

#![cfg_attr(not(all(target_os = "windows", target_arch = "x86_64")), allow(dead_code))]

use alloc::format;
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;

pub const PAGE_GENERIC: u16 = 0x01;
pub const PAGE_SIMULATION: u16 = 0x02;
pub const PAGE_BUTTON: u16 = 0x09;

pub const USAGE_JOYSTICK: u16 = 0x04;
pub const USAGE_GAMEPAD: u16 = 0x05;
pub const USAGE_MULTI_AXIS: u16 = 0x08;
pub const USAGE_HAT: u16 = 0x39;

// Simulation Controls (Usage Page 0x02) top-level & axis usages common on wheels/pedals.
pub const USAGE_SIM_AUTOMOBILE: u16 = 0x02;
pub const USAGE_SIM_DRIVING: u16 = 0x08;
pub const USAGE_SIM_RUDDER: u16 = 0xBA;
pub const USAGE_SIM_THROTTLE: u16 = 0xBB;
pub const USAGE_SIM_ACCELERATOR: u16 = 0xC4;
pub const USAGE_SIM_BRAKE: u16 = 0xC5;
pub const USAGE_SIM_CLUTCH: u16 = 0xC6;
pub const USAGE_SIM_SHIFTER: u16 = 0xC7;
pub const USAGE_SIM_STEERING: u16 = 0xC8;

pub const HIDP_STATUS_SUCCESS: u32 = 0x0011_0000;
#[allow(dead_code)]
pub const HIDP_STATUS_USAGE_NOT_FOUND: u32 = 0xC011_0004;
pub const HIDP_STATUS_INCOMPATIBLE_REPORT_ID: u32 = 0xC011_000A;

/// Top-level collections that explicitly declare themselves as game/driving controllers.
pub fn is_game_controller(usage_page: u16, usage: u16) -> bool {
    (usage_page == PAGE_GENERIC && matches!(usage, USAGE_JOYSTICK | USAGE_GAMEPAD | USAGE_MULTI_AXIS))
        || (usage_page == PAGE_SIMULATION && matches!(usage, 0x01..=0x0C))
}

/// Collections that must NEVER be opened for reading (keyboards, mice, media keys, touchscreens).
pub fn never_read(usage_page: u16, usage: u16) -> Option<&'static str> {
    match (usage_page, usage) {
        (PAGE_GENERIC, 0x01) => Some("pointer"),
        (PAGE_GENERIC, 0x02) => Some("mouse"),
        (PAGE_GENERIC, 0x06) => Some("keyboard"),
        (PAGE_GENERIC, 0x07) => Some("keypad"),
        (PAGE_GENERIC, 0x80) => Some("system control"),
        (0x0C, _) => Some("consumer control"),
        (0x0D, _) => Some("digitizer"),
        _ => None,
    }
}

/// Counts distinct analog axes across Generic Desktop (`0x30..=0x38`) and Simulation (`0x02`).
pub fn axis_count(c: &DeviceCaps) -> usize {
    let mut seen: Vec<(u16, u16)> = Vec::new();
    for v in &c.values {
        for u in v.usage_min..=v.usage_max.max(v.usage_min) {
            let axis = (v.page == PAGE_GENERIC && (0x30..=0x38).contains(&u)) || v.page == PAGE_SIMULATION;
            if axis && !seen.contains(&(v.page, u)) {
                seen.push((v.page, u));
            }
        }
    }
    seen.len()
}

/// Counts total declared buttons on Usage Page `0x09` (Button) only.
/// Ignores PID/FFB status flags (Usage Page `0x0F`, e.g. Moza R9 actuator status bits) that stay
/// permanently asserted and are not user-pressable buttons.
pub fn cap_button_count(c: &DeviceCaps) -> usize {
    c.buttons
        .iter()
        .filter(|b| b.page == PAGE_BUTTON)
        .map(|b| (b.usage_max.max(b.usage_min) - b.usage_min) as usize + 1)
        .sum()
}

/// Whether a HID collection should be opened for wheel/pedal/shifter reading.
///
/// Accepts standard game/driving controllers, plus any non-excluded vendor collection that exposes
/// at least 1 analog axis (standalone USB pedals, load-cell handbrakes) or >= 4 buttons (H-pattern
/// shifters / button boxes).
pub fn accept(c: &DeviceCaps) -> Result<&'static str, String> {
    if let Some(kind) = never_read(c.usage_page, c.usage) {
        return Err(format!("skipped: {kind}"));
    }
    if is_game_controller(c.usage_page, c.usage) {
        return Ok("game/driving controller");
    }
    let axes = axis_count(c);
    let btns = cap_button_count(c);
    if axes >= 1 {
        Ok("sim device (axes, non-standard usage)")
    } else if btns >= 4 {
        Ok("sim button box / shifter")
    } else {
        Err(format!("skipped: {axes} axes, {btns} buttons"))
    }
}

/// Parses `vid_XXXX` and `pid_XXXX` from a Windows HID device path.
pub fn vid_pid_from_path(path: &str) -> (u16, u16) {
    let low = path.to_ascii_lowercase();
    let hex4 = |key: &str| {
        low.find(key)
            .and_then(|i| low.get(i + key.len()..i + key.len() + 4))
            .and_then(|h| u16::from_str_radix(h, 16).ok())
            .unwrap_or(0)
    };
    (hex4("vid_"), hex4("pid_"))
}

/// Stable interface/collection tag (`vid_346e&pid_0004&mi_00&col01`) without the instance suffix.
pub fn path_tag(path: &str) -> String {
    let low = path.to_ascii_lowercase();
    let start = low.find("vid_").unwrap_or(0);
    let rest = &low[start..];
    let end = rest.find('#').unwrap_or(rest.len());
    String::from(&rest[..end])
}

/// Friendly brand hint from known sim-racing USB Vendor IDs (used when product string is generic).
pub fn vendor_hint(vid: u16) -> Option<&'static str> {
    match vid {
        0x346E => Some("Moza"),
        0x0EB7 => Some("Fanatec"),
        0x046D => Some("Logitech"),
        0x044F => Some("Thrustmaster"),
        0x0483 | 0x16D0 => Some("Simagic/Sim"),
        0x30B7 => Some("Heusinkveld"),
        0x1DD2 => Some("LeoBodnar"),
        0x1209 => Some("OpenSim"),
        0x054C => Some("Sony"),
        0x045E => Some("Xbox"),
        _ => None,
    }
}

pub fn collection_name(usage_page: u16, usage: u16) -> &'static str {
    match (usage_page, usage) {
        (PAGE_GENERIC, USAGE_JOYSTICK) => "Joystick",
        (PAGE_GENERIC, USAGE_GAMEPAD) => "Gamepad",
        (PAGE_GENERIC, USAGE_MULTI_AXIS) => "Multi-axis",
        (PAGE_SIMULATION, USAGE_SIM_AUTOMOBILE) => "Automobile Sim",
        (PAGE_SIMULATION, USAGE_SIM_DRIVING) => "Driving Sim",
        (PAGE_SIMULATION, _) => "Simulation",
        _ => "Other",
    }
}

/// Human-readable axis name for Generic Desktop (`0x01`) and Simulation Controls (`0x02`).
pub fn axis_name(page: u16, usage: u16) -> String {
    let n = match (page, usage) {
        (PAGE_GENERIC, 0x30) => "X",
        (PAGE_GENERIC, 0x31) => "Y",
        (PAGE_GENERIC, 0x32) => "Z",
        (PAGE_GENERIC, 0x33) => "Rx",
        (PAGE_GENERIC, 0x34) => "Ry",
        (PAGE_GENERIC, 0x35) => "Rz",
        (PAGE_GENERIC, 0x36) => "Slider",
        (PAGE_GENERIC, 0x37) => "Dial",
        (PAGE_GENERIC, 0x38) => "Wheel",
        (PAGE_GENERIC, USAGE_HAT) => "Hat",
        (PAGE_SIMULATION, USAGE_SIM_RUDDER) => "Rudder",
        (PAGE_SIMULATION, USAGE_SIM_THROTTLE) => "Throttle",
        (PAGE_SIMULATION, USAGE_SIM_ACCELERATOR) => "Accel",
        (PAGE_SIMULATION, USAGE_SIM_BRAKE) => "Brake",
        (PAGE_SIMULATION, USAGE_SIM_CLUTCH) => "Clutch",
        (PAGE_SIMULATION, USAGE_SIM_SHIFTER) => "Shifter",
        (PAGE_SIMULATION, USAGE_SIM_STEERING) => "Steering",
        _ => return format!("{page:02x}:{usage:02x}"),
    };
    String::from(n)
}

// --- Capabilities --------------------------------------------------------------------------------

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Iface {
    pub tag: String,
    pub vid: u16,
    pub pid: u16,
    pub caps: Option<DeviceCaps>,
    pub accepted: bool,
    pub verdict: String,
}

impl Iface {
    pub fn line(&self) -> String {
        let caps = match &self.caps {
            Some(c) => format!(
                "col {:02x}:{:02x} ({}) in {}b, {} val caps ({} axes), {} btn caps ({} btns)",
                c.usage_page,
                c.usage,
                collection_name(c.usage_page, c.usage),
                c.input_len,
                c.values.len(),
                axis_count(c),
                c.buttons.len(),
                cap_button_count(c),
            ),
            None => String::from("no caps"),
        };
        format!("{:04x}:{:04x} {} {}: {}", self.vid, self.pid, self.tag, caps, self.verdict)
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ValueCap {
    pub page: u16,
    pub report_id: u8,
    pub link: u16,
    pub is_range: bool,
    pub usage_min: u16,
    pub usage_max: u16,
    pub bit_size: u16,
    pub report_count: u16,
    pub logical_min: i32,
    pub logical_max: i32,
    pub physical_min: i32,
    pub physical_max: i32,
    pub has_null: bool,
    pub absolute: bool,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ButtonCap {
    pub page: u16,
    pub report_id: u8,
    pub link: u16,
    pub is_range: bool,
    pub usage_min: u16,
    pub usage_max: u16,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct DeviceCaps {
    pub usage_page: u16,
    pub usage: u16,
    pub input_len: u16,
    pub output_len: u16,
    pub feature_len: u16,
    pub link_nodes: u16,
    pub values: Vec<ValueCap>,
    pub buttons: Vec<ButtonCap>,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct RawCaps {
    pub usage: u16,
    pub usage_page: u16,
    pub input_len: u16,
    pub output_len: u16,
    pub feature_len: u16,
    pub reserved: [u16; 17],
    pub link_nodes: u16,
    pub input_button_caps: u16,
    pub input_value_caps: u16,
    pub input_data_indices: u16,
    pub output_button_caps: u16,
    pub output_value_caps: u16,
    pub output_data_indices: u16,
    pub feature_button_caps: u16,
    pub feature_value_caps: u16,
    pub feature_data_indices: u16,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct RawValueCaps {
    pub usage_page: u16,
    pub report_id: u8,
    pub is_alias: u8,
    pub bit_field: u16,
    pub link_collection: u16,
    pub link_usage: u16,
    pub link_usage_page: u16,
    pub is_range: u8,
    pub is_string_range: u8,
    pub is_designator_range: u8,
    pub is_absolute: u8,
    pub has_null: u8,
    pub reserved: u8,
    pub bit_size: u16,
    pub report_count: u16,
    pub reserved2: [u16; 5],
    pub units_exp: u32,
    pub units: u32,
    pub logical_min: i32,
    pub logical_max: i32,
    pub physical_min: i32,
    pub physical_max: i32,
    pub u: [u16; 8],
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct RawButtonCaps {
    pub usage_page: u16,
    pub report_id: u8,
    pub is_alias: u8,
    pub bit_field: u16,
    pub link_collection: u16,
    pub link_usage: u16,
    pub link_usage_page: u16,
    pub is_range: u8,
    pub is_string_range: u8,
    pub is_designator_range: u8,
    pub is_absolute: u8,
    pub report_count: u16,
    pub reserved2: u16,
    pub reserved: [u32; 9],
    pub u: [u16; 8],
}

impl From<&RawValueCaps> for ValueCap {
    fn from(r: &RawValueCaps) -> Self {
        let range = r.is_range != 0;
        ValueCap {
            page: r.usage_page,
            report_id: r.report_id,
            link: r.link_collection,
            is_range: range,
            usage_min: r.u[0],
            usage_max: if range { r.u[1] } else { r.u[0] },
            bit_size: r.bit_size,
            report_count: r.report_count,
            logical_min: r.logical_min,
            logical_max: r.logical_max,
            physical_min: r.physical_min,
            physical_max: r.physical_max,
            has_null: r.has_null != 0,
            absolute: r.is_absolute != 0,
        }
    }
}

impl From<&RawButtonCaps> for ButtonCap {
    fn from(r: &RawButtonCaps) -> Self {
        let range = r.is_range != 0;
        ButtonCap {
            page: r.usage_page,
            report_id: r.report_id,
            link: r.link_collection,
            is_range: range,
            usage_min: r.u[0],
            usage_max: if range { r.u[1] } else { r.u[0] },
        }
    }
}

impl DeviceCaps {
    pub fn from_raw(c: &RawCaps, values: &[RawValueCaps], buttons: &[RawButtonCaps]) -> Self {
        DeviceCaps {
            usage_page: c.usage_page,
            usage: c.usage,
            input_len: c.input_len,
            output_len: c.output_len,
            feature_len: c.feature_len,
            link_nodes: c.link_nodes,
            values: values.iter().map(ValueCap::from).collect(),
            buttons: buttons.iter().map(ButtonCap::from).collect(),
        }
    }

    pub fn report_ids(&self) -> Vec<u8> {
        let mut ids: Vec<u8> = self
            .values
            .iter()
            .map(|v| v.report_id)
            .chain(self.buttons.iter().map(|b| b.report_id))
            .collect();
        ids.sort_unstable();
        ids.dedup();
        if ids.is_empty() {
            ids.push(0);
        }
        ids
    }
}

fn shows_value(v: &ValueCap) -> bool {
    matches!(v.page, PAGE_GENERIC | PAGE_SIMULATION) && (v.is_range || v.report_count <= 1)
}

/// Resolves unsigned 16-bit/12-bit HID ranges whose `logical_max` was sign-extended to `-1`.
pub fn effective_range(v: &ValueCap) -> (i32, i32) {
    let (lo, hi) = (v.logical_min, v.logical_max);
    if lo >= 0 && hi < lo && v.bit_size > 0 && v.bit_size < 32 {
        let mask = (1u32 << v.bit_size) - 1;
        return (lo, (hi as u32 & mask) as i32);
    }
    if lo == 0 && hi == 0 && v.bit_size > 0 && v.bit_size < 32 {
        return (0, ((1u32 << v.bit_size) - 1) as i32);
    }
    (lo, hi)
}

/// Converts raw `HidP_GetUsageValue` bits into the signed/unsigned logical value.
pub fn raw_to_value(raw: u32, v: &ValueCap) -> i32 {
    let (lo, _) = effective_range(v);
    let bits = v.bit_size as u32;
    if lo < 0 && bits > 0 && bits < 32 {
        let shift = 32 - bits;
        ((raw << shift) as i32) >> shift
    } else {
        raw as i32
    }
}

/// Normalizes `value` within `lo..=hi` to `-1000..=1000`.
pub fn norm(value: i32, lo: i32, hi: i32) -> i32 {
    if hi <= lo {
        return 0;
    }
    let v = value.clamp(lo, hi) as i64;
    let span = hi as i64 - lo as i64;
    (((v - lo as i64) * 2000 + span / 2) / span - 1000) as i32
}

/// Normalizes `value` within `lo..=hi` to `0.0..=1.0` with full 16-bit precision.
pub fn unit_f32(value: i32, lo: i32, hi: i32) -> f32 {
    if hi <= lo {
        return 0.0;
    }
    let v = value.clamp(lo, hi) as i64;
    let span = (hi as i64 - lo as i64) as f64;
    ((v - lo as i64) as f64 / span).clamp(0.0, 1.0) as f32
}

pub fn hat_degrees(value: i32, lo: i32, hi: i32) -> Option<u16> {
    if hi < lo || value < lo || value > hi {
        return None;
    }
    let positions = (hi - lo + 1) as i64;
    Some((((value - lo) as i64 * 360) / positions) as u16)
}

// --- Live decoded state --------------------------------------------------------------------------

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Axis {
    pub page: u16,
    pub usage: u16,
    pub report_id: u8,
    pub link: u16,
    pub min: i32,
    pub max: i32,
    pub bit_size: u16,
    pub value: i32,
    pub seen: bool,
    pub travel: Option<(i32, i32)>,
}

#[allow(dead_code)]
impl Axis {
    pub fn name(&self) -> String {
        axis_name(self.page, self.usage)
    }
    pub fn norm(&self) -> i32 {
        norm(self.value, self.min, self.max)
    }
    pub fn unit(&self) -> f32 {
        unit_f32(self.value, self.min, self.max)
    }
    pub fn percent(&self) -> i32 {
        let n = self.norm();
        (n + if n >= 0 { 5 } else { -5 }) / 10
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Hat {
    pub report_id: u8,
    pub link: u16,
    pub min: i32,
    pub max: i32,
    pub bit_size: u16,
    pub degrees: Option<u16>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Buttons {
    pub page: u16,
    pub report_id: u8,
    pub usage_min: u16,
    pub usage_max: u16,
    pub pressed: Vec<u16>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct State {
    pub axes: Vec<Axis>,
    pub hats: Vec<Hat>,
    pub buttons: Vec<Buttons>,
    pub reports: u32,
    pub last_error: Option<u32>,
}

impl State {
    pub fn new(caps: &DeviceCaps) -> Self {
        let mut s = State::default();
        for v in caps.values.iter().filter(|v| shows_value(v)) {
            let (min, max) = effective_range(v);
            for usage in v.usage_min..=v.usage_max.max(v.usage_min) {
                if v.page == PAGE_GENERIC && usage == USAGE_HAT {
                    s.hats.push(Hat {
                        report_id: v.report_id,
                        link: v.link,
                        min,
                        max,
                        bit_size: v.bit_size,
                        degrees: None,
                    });
                } else {
                    s.axes.push(Axis {
                        page: v.page,
                        usage,
                        report_id: v.report_id,
                        link: v.link,
                        min,
                        max,
                        bit_size: v.bit_size,
                        value: 0,
                        seen: false,
                        travel: None,
                    });
                }
            }
        }
        // Only expose real user buttons on Usage Page 0x09 (Button). Ignore PID/FFB status pages
        // such as 0x0F (Moza R9 actuator flags), which otherwise appear permanently stuck pressed.
        for b in caps.buttons.iter().filter(|b| b.page == PAGE_BUTTON) {
            s.buttons.push(Buttons {
                page: b.page,
                report_id: b.report_id,
                usage_min: b.usage_min,
                usage_max: b.usage_max.max(b.usage_min),
                pressed: Vec::new(),
            });
        }
        s
    }

    pub fn button_count(&self) -> u32 {
        self.buttons.iter().map(|b| (b.usage_max - b.usage_min) as u32 + 1).sum()
    }

    pub fn pressed(&self) -> Vec<u32> {
        let mut out = Vec::new();
        let mut base = 0u32;
        for b in &self.buttons {
            for &u in &b.pressed {
                if b.page == PAGE_BUTTON && base == 0 {
                    out.push(u as u32);
                } else {
                    out.push(base + (u - b.usage_min) as u32 + 1);
                }
            }
            base += (b.usage_max - b.usage_min) as u32 + 1;
        }
        out.sort_unstable();
        out.dedup();
        out
    }
}

pub trait Parser {
    fn usage_value(&self, page: u16, link: u16, usage: u16, report: &[u8]) -> Result<u32, u32>;
    fn scaled_usage_value(&self, _page: u16, _link: u16, _usage: u16, _report: &[u8]) -> Option<i32> {
        None
    }
    fn usages(&self, page: u16, report: &[u8]) -> Result<Vec<u16>, u32>;
}

pub fn decode(state: &mut State, parser: &impl Parser, report: &[u8]) {
    let Some(&id) = report.first() else { return };
    state.reports = state.reports.wrapping_add(1);
    for a in state.axes.iter_mut().filter(|a| a.report_id == id) {
        let cap = ValueCap {
            logical_min: a.min,
            logical_max: a.max,
            bit_size: a.bit_size,
            ..Default::default()
        };
        let decoded = if a.min < 0 {
            if let Some(sv) = parser.scaled_usage_value(a.page, a.link, a.usage, report) {
                Ok(sv)
            } else {
                parser.usage_value(a.page, a.link, a.usage, report).map(|r| raw_to_value(r, &cap))
            }
        } else {
            parser.usage_value(a.page, a.link, a.usage, report).map(|r| raw_to_value(r, &cap))
        };
        match decoded {
            Ok(val) => {
                a.value = val;
                a.seen = true;
                a.travel = Some(match a.travel {
                    Some((lo, hi)) => (lo.min(a.value), hi.max(a.value)),
                    None => (a.value, a.value),
                });
            }
            Err(HIDP_STATUS_INCOMPATIBLE_REPORT_ID) => {}
            Err(e) => state.last_error = Some(e),
        }
    }
    for h in state.hats.iter_mut().filter(|h| h.report_id == id) {
        let cap = ValueCap {
            logical_min: h.min,
            logical_max: h.max,
            bit_size: h.bit_size,
            ..Default::default()
        };
        match parser.usage_value(PAGE_GENERIC, h.link, USAGE_HAT, report) {
            Ok(raw) => h.degrees = hat_degrees(raw_to_value(raw, &cap), h.min, h.max),
            Err(HIDP_STATUS_INCOMPATIBLE_REPORT_ID) => {}
            Err(e) => state.last_error = Some(e),
        }
    }
    let mut pages: Vec<u16> = state.buttons.iter().filter(|b| b.report_id == id).map(|b| b.page).collect();
    pages.sort_unstable();
    pages.dedup();
    for page in pages {
        match parser.usages(page, report) {
            Ok(down) => {
                for b in state.buttons.iter_mut().filter(|b| b.page == page && b.report_id == id) {
                    b.pressed = down
                        .iter()
                        .copied()
                        .filter(|u| (b.usage_min..=b.usage_max).contains(u))
                        .collect();
                    b.pressed.sort_unstable();
                    b.pressed.dedup();
                }
            }
            Err(HIDP_STATUS_INCOMPATIBLE_REPORT_ID) => {}
            Err(e) => state.last_error = Some(e),
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ReadMode {
    #[default]
    Reports,
    Polled,
    CapsOnly,
    Gone,
}

impl ReadMode {
    pub fn name(self) -> &'static str {
        match self {
            ReadMode::Reports => "HID reports",
            ReadMode::Polled => "HID polled",
            ReadMode::CapsOnly => "caps only",
            ReadMode::Gone => "unplugged",
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Device {
    pub name: String,
    pub maker: String,
    pub tag: String,
    pub vid: u16,
    pub pid: u16,
    pub version: u16,
    pub caps: DeviceCaps,
    pub state: State,
    pub mode: ReadMode,
    pub note: String,
    pub last_report: Vec<u8>,
}

impl Device {
    pub fn live(&self) -> bool {
        matches!(self.mode, ReadMode::Reports | ReadMode::Polled) && self.state.reports > 0
    }

    pub fn label(&self) -> String {
        let n = self.name.trim();
        if !n.is_empty() {
            String::from(n)
        } else if let Some(brand) = vendor_hint(self.vid) {
            format!("{brand} {:04x}:{:04x}", self.vid, self.pid)
        } else {
            format!("HID {:04x}:{:04x}", self.vid, self.pid)
        }
    }
}

pub fn caps_lines(c: &DeviceCaps) -> Vec<String> {
    let mut out = vec![format!(
        "col {:02x}:{:02x} ({}) in {}b, report ids {:?}, {} val caps, {} btn caps",
        c.usage_page,
        c.usage,
        collection_name(c.usage_page, c.usage),
        c.input_len,
        c.report_ids(),
        c.values.len(),
        c.buttons.len()
    )];
    for v in &c.values {
        let names = if v.is_range {
            format!("{}..{}", axis_name(v.page, v.usage_min), axis_name(v.page, v.usage_max))
        } else {
            axis_name(v.page, v.usage_min)
        };
        let (lo, hi) = effective_range(v);
        out.push(format!(
            "  val {:02x}:{:02x} {} id={} link={} {}b logical {}..{} (eff {}..{}){}",
            v.page,
            v.usage_min,
            names,
            v.report_id,
            v.link,
            v.bit_size,
            v.logical_min,
            v.logical_max,
            lo,
            hi,
            if shows_value(v) { "" } else { " [hidden]" }
        ));
    }
    for b in &c.buttons {
        out.push(format!(
            "  btn {:02x}:{:02x}-{:02x} id={} ({} btns){}",
            b.page,
            b.usage_min,
            b.usage_max,
            b.report_id,
            (b.usage_max.max(b.usage_min) - b.usage_min) as u32 + 1,
            if b.page == PAGE_BUTTON { "" } else { " [ignored]" }
        ));
    }
    out
}

pub fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect::<Vec<_>>().join(" ")
}

// --- Windows x86_64 dynamic HID implementation ---------------------------------------------------

#[cfg(all(target_os = "windows", target_arch = "x86_64"))]
mod imp {
    use super::*;
    use alloc::boxed::Box;
    use core::cell::UnsafeCell;
    use core::ffi::c_void;
    use core::sync::atomic::{AtomicBool, AtomicU8, AtomicUsize, Ordering};
    use viper::host::{find_export, find_module, resolve_proc};

    type Handle = *mut c_void;
    const INVALID: Handle = usize::MAX as Handle;

    #[repr(C)]
    struct Overlapped {
        internal: usize,
        internal_high: usize,
        offset: u32,
        offset_high: u32,
        event: Handle,
    }

    #[repr(C)]
    struct DevIfData {
        size: u32,
        class: [u8; 16],
        flags: u32,
        reserved: usize,
    }

    #[repr(C)]
    #[derive(Default)]
    struct Attributes {
        size: u32,
        vid: u16,
        pid: u16,
        version: u16,
    }

    const GENERIC_READ: u32 = 0x8000_0000;
    const FILE_SHARE_READ_WRITE: u32 = 0x1 | 0x2;
    const OPEN_EXISTING: u32 = 3;
    const FILE_FLAG_OVERLAPPED: u32 = 0x4000_0000;
    const DIGCF_PRESENT: u32 = 0x2;
    const DIGCF_DEVICEINTERFACE: u32 = 0x10;
    const ERROR_IO_INCOMPLETE: u32 = 996;
    const ERROR_IO_PENDING: u32 = 997;
    const ERROR_NO_MORE_ITEMS: u32 = 259;
    const HIDP_INPUT: u32 = 0;
    const MAX_DRAIN: usize = 128;
    const MAX_POLL_FAILS: u32 = 3;

    type LoadLibraryW = unsafe extern "system" fn(*const u16) -> *const u8;
    type CreateFileW = unsafe extern "system" fn(*const u16, u32, u32, *mut c_void, u32, u32, Handle) -> Handle;
    type ReadFile = unsafe extern "system" fn(Handle, *mut u8, u32, *mut u32, *mut Overlapped) -> i32;
    type GetOverlappedResult = unsafe extern "system" fn(Handle, *mut Overlapped, *mut u32, i32) -> i32;
    type CancelIoEx = unsafe extern "system" fn(Handle, *mut Overlapped) -> i32;
    type CloseHandle = unsafe extern "system" fn(Handle) -> i32;
    type CreateEventW = unsafe extern "system" fn(*mut c_void, i32, i32, *const u16) -> Handle;
    type GetLastError = unsafe extern "system" fn() -> u32;

    type GetClassDevsW = unsafe extern "system" fn(*const [u8; 16], *const u16, Handle, u32) -> Handle;
    type EnumDeviceInterfaces = unsafe extern "system" fn(Handle, *mut c_void, *const [u8; 16], u32, *mut DevIfData) -> i32;
    type GetDeviceInterfaceDetailW = unsafe extern "system" fn(Handle, *mut DevIfData, *mut u8, u32, *mut u32, *mut c_void) -> i32;
    type DestroyDeviceInfoList = unsafe extern "system" fn(Handle) -> i32;

    type GetHidGuid = unsafe extern "system" fn(*mut [u8; 16]);
    type GetAttributes = unsafe extern "system" fn(Handle, *mut Attributes) -> u8;
    type GetPreparsedData = unsafe extern "system" fn(Handle, *mut *mut c_void) -> u8;
    type FreePreparsedData = unsafe extern "system" fn(*mut c_void) -> u8;
    type GetString = unsafe extern "system" fn(Handle, *mut u16, u32) -> u8;
    type GetInputReport = unsafe extern "system" fn(Handle, *mut u8, u32) -> u8;
    type GetCaps = unsafe extern "system" fn(*mut c_void, *mut RawCaps) -> u32;
    type GetValueCaps = unsafe extern "system" fn(u32, *mut RawValueCaps, *mut u16, *mut c_void) -> u32;
    type GetButtonCaps = unsafe extern "system" fn(u32, *mut RawButtonCaps, *mut u16, *mut c_void) -> u32;
    type GetUsageValue = unsafe extern "system" fn(u32, u16, u16, u16, *mut u32, *mut c_void, *mut u8, u32) -> u32;
    type GetScaledUsageValue = unsafe extern "system" fn(u32, u16, u16, u16, *mut i32, *mut c_void, *mut u8, u32) -> u32;
    type GetUsages = unsafe extern "system" fn(u32, u16, u16, *mut u16, *mut u32, *mut c_void, *mut u8, u32) -> u32;
    type MaxUsageListLength = unsafe extern "system" fn(u32, u16, *mut c_void) -> u32;

    struct Api {
        create_file: CreateFileW,
        read_file: ReadFile,
        overlapped_result: GetOverlappedResult,
        cancel_io: CancelIoEx,
        close: CloseHandle,
        create_event: CreateEventW,
        last_error: GetLastError,
        class_devs: GetClassDevsW,
        enum_ifaces: EnumDeviceInterfaces,
        iface_detail: GetDeviceInterfaceDetailW,
        destroy_list: DestroyDeviceInfoList,
        hid_guid: GetHidGuid,
        attributes: GetAttributes,
        preparsed: GetPreparsedData,
        free_preparsed: FreePreparsedData,
        product: GetString,
        maker: GetString,
        input_report: GetInputReport,
        caps: GetCaps,
        value_caps: GetValueCaps,
        button_caps: GetButtonCaps,
        usage_value: GetUsageValue,
        scaled_usage_value: Option<GetScaledUsageValue>,
        usages: GetUsages,
        max_usages: MaxUsageListLength,
    }

    static API_STATE: AtomicU8 = AtomicU8::new(0);
    static API: AtomicUsize = AtomicUsize::new(0);

    unsafe fn kernel(name: &str) -> Option<*const c_void> {
        resolve_proc("kernelbase.dll", name).or_else(|| resolve_proc("kernel32.dll", name))
    }

    unsafe fn module(name: &str) -> Option<*const u8> {
        if let Some(b) = find_module(name) {
            return Some(b);
        }
        let load: LoadLibraryW = core::mem::transmute::<*const c_void, LoadLibraryW>(kernel("LoadLibraryW")?);
        let wide: Vec<u16> = name.encode_utf16().chain(Some(0)).collect();
        let b = load(wide.as_ptr());
        (!b.is_null()).then_some(b)
    }

    #[allow(clippy::missing_transmute_annotations)]
    unsafe fn load_api() -> Option<Api> {
        let hid = module("hid.dll")?;
        let setup = module("setupapi.dll")?;
        macro_rules! k {
            ($n:literal) => {
                core::mem::transmute::<*const c_void, _>(kernel($n)?)
            };
        }
        macro_rules! h {
            ($n:literal) => {
                core::mem::transmute::<*const c_void, _>(find_export(hid, $n)?)
            };
        }
        macro_rules! s {
            ($n:literal) => {
                core::mem::transmute::<*const c_void, _>(find_export(setup, $n)?)
            };
        }
        let scaled_usage_value = find_export(hid, "HidP_GetScaledUsageValue")
            .map(|p| core::mem::transmute::<*const c_void, GetScaledUsageValue>(p));
        Some(Api {
            create_file: k!("CreateFileW"),
            read_file: k!("ReadFile"),
            overlapped_result: k!("GetOverlappedResult"),
            cancel_io: k!("CancelIoEx"),
            close: k!("CloseHandle"),
            create_event: k!("CreateEventW"),
            last_error: k!("GetLastError"),
            class_devs: s!("SetupDiGetClassDevsW"),
            enum_ifaces: s!("SetupDiEnumDeviceInterfaces"),
            iface_detail: s!("SetupDiGetDeviceInterfaceDetailW"),
            destroy_list: s!("SetupDiDestroyDeviceInfoList"),
            hid_guid: h!("HidD_GetHidGuid"),
            attributes: h!("HidD_GetAttributes"),
            preparsed: h!("HidD_GetPreparsedData"),
            free_preparsed: h!("HidD_FreePreparsedData"),
            product: h!("HidD_GetProductString"),
            maker: h!("HidD_GetManufacturerString"),
            input_report: h!("HidD_GetInputReport"),
            caps: h!("HidP_GetCaps"),
            value_caps: h!("HidP_GetValueCaps"),
            button_caps: h!("HidP_GetButtonCaps"),
            usage_value: h!("HidP_GetUsageValue"),
            scaled_usage_value,
            usages: h!("HidP_GetUsages"),
            max_usages: h!("HidP_MaxUsageListLength"),
        })
    }

    fn api() -> Option<&'static Api> {
        if API_STATE.load(Ordering::Acquire) == 0 {
            match unsafe { load_api() } {
                Some(a) => {
                    API.store(Box::into_raw(Box::new(a)) as usize, Ordering::Relaxed);
                    API_STATE.store(1, Ordering::Release);
                }
                None => {
                    viper::log!("universal-wheel: HID API (hid.dll/setupapi.dll) unavailable");
                    API_STATE.store(2, Ordering::Release);
                }
            }
        }
        if API_STATE.load(Ordering::Acquire) != 1 {
            return None;
        }
        Some(unsafe { &*(API.load(Ordering::Relaxed) as *const Api) })
    }

    pub fn available() -> bool {
        api().is_some()
    }

    struct Pending {
        ov: Overlapped,
        buf: Vec<u8>,
        in_flight: bool,
    }

    struct Open {
        handle: Handle,
        event: Handle,
        sync: Handle,
        path: Vec<u16>,
        preparsed: *mut c_void,
        pending: Box<Pending>,
        poll_fails: u32,
        seeded: bool,
        dev: Device,
    }

    struct HidParser<'a> {
        api: &'a Api,
        preparsed: *mut c_void,
    }

    impl Parser for HidParser<'_> {
        fn usage_value(&self, page: u16, link: u16, usage: u16, report: &[u8]) -> Result<u32, u32> {
            let mut v = 0u32;
            let st = unsafe {
                (self.api.usage_value)(
                    HIDP_INPUT,
                    page,
                    link,
                    usage,
                    &mut v,
                    self.preparsed,
                    report.as_ptr() as *mut u8,
                    report.len() as u32,
                )
            };
            if st == HIDP_STATUS_SUCCESS { Ok(v) } else { Err(st) }
        }

        fn scaled_usage_value(&self, page: u16, link: u16, usage: u16, report: &[u8]) -> Option<i32> {
            let f = self.api.scaled_usage_value?;
            let mut v = 0i32;
            let st = unsafe {
                f(
                    HIDP_INPUT,
                    page,
                    link,
                    usage,
                    &mut v,
                    self.preparsed,
                    report.as_ptr() as *mut u8,
                    report.len() as u32,
                )
            };
            (st == HIDP_STATUS_SUCCESS).then_some(v)
        }

        fn usages(&self, page: u16, report: &[u8]) -> Result<Vec<u16>, u32> {
            let max = unsafe { (self.api.max_usages)(HIDP_INPUT, page, self.preparsed) }.max(1);
            let mut list = vec![0u16; max as usize];
            let mut n = max;
            let st = unsafe {
                (self.api.usages)(
                    HIDP_INPUT,
                    page,
                    0,
                    list.as_mut_ptr(),
                    &mut n,
                    self.preparsed,
                    report.as_ptr() as *mut u8,
                    report.len() as u32,
                )
            };
            if st == HIDP_STATUS_SUCCESS {
                list.truncate(n as usize);
                Ok(list)
            } else {
                Err(st)
            }
        }
    }

    struct SpinCell<T> {
        busy: AtomicBool,
        v: UnsafeCell<T>,
    }
    unsafe impl<T> Sync for SpinCell<T> {}
    static OPEN: SpinCell<Option<Vec<Open>>> = SpinCell { busy: AtomicBool::new(false), v: UnsafeCell::new(None) };
    static SCAN: SpinCell<Vec<Iface>> = SpinCell { busy: AtomicBool::new(false), v: UnsafeCell::new(Vec::new()) };

    fn use_cell<T, R>(cell: &SpinCell<T>, f: impl FnOnce(&mut T) -> R) -> Option<R> {
        if cell.busy.swap(true, Ordering::Acquire) {
            return None;
        }
        let r = f(unsafe { &mut *cell.v.get() });
        cell.busy.store(false, Ordering::Release);
        Some(r)
    }

    pub fn scan() -> Vec<Iface> {
        use_cell(&SCAN, |v| v.clone()).unwrap_or_default()
    }

    fn wide(w: &[u16]) -> String {
        let end = w.iter().position(|&c| c == 0).unwrap_or(w.len());
        String::from_utf16_lossy(&w[..end])
    }

    unsafe fn paths(a: &Api) -> Vec<Vec<u16>> {
        let mut guid = [0u8; 16];
        (a.hid_guid)(&mut guid);
        let set = (a.class_devs)(&guid, core::ptr::null(), core::ptr::null_mut(), DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
        if set == INVALID || set.is_null() {
            return Vec::new();
        }
        let mut out = Vec::new();
        for i in 0..256u32 {
            let mut ifd = DevIfData {
                size: core::mem::size_of::<DevIfData>() as u32,
                class: [0; 16],
                flags: 0,
                reserved: 0,
            };
            if (a.enum_ifaces)(set, core::ptr::null_mut(), &guid, i, &mut ifd) == 0 {
                if (a.last_error)() != ERROR_NO_MORE_ITEMS {
                    viper::log!("universal-wheel: HID enumeration stopped at {i}");
                }
                break;
            }
            let mut need = 0u32;
            (a.iface_detail)(set, &mut ifd, core::ptr::null_mut(), 0, &mut need, core::ptr::null_mut());
            if !(8..=4096).contains(&need) {
                continue;
            }
            let mut buf = vec![0u64; (need as usize).div_ceil(8)];
            let p = buf.as_mut_ptr() as *mut u8;
            *(p as *mut u32) = 8;
            if (a.iface_detail)(set, &mut ifd, p, need, core::ptr::null_mut(), core::ptr::null_mut()) == 0 {
                continue;
            }
            let chars = (need as usize - 4) / 2;
            let s = core::slice::from_raw_parts(p.add(4) as *const u16, chars);
            let end = s.iter().position(|&c| c == 0).unwrap_or(s.len());
            let mut path: Vec<u16> = s[..end].to_vec();
            path.push(0);
            out.push(path);
        }
        (a.destroy_list)(set);
        out
    }

    unsafe fn caps_of(a: &Api, pp: *mut c_void) -> Option<DeviceCaps> {
        let mut c = RawCaps::default();
        if (a.caps)(pp, &mut c) != HIDP_STATUS_SUCCESS {
            return None;
        }
        let mut values = vec![RawValueCaps::default(); c.input_value_caps as usize];
        let mut n = c.input_value_caps;
        if n > 0 && (a.value_caps)(HIDP_INPUT, values.as_mut_ptr(), &mut n, pp) == HIDP_STATUS_SUCCESS {
            values.truncate(n as usize);
        } else {
            values.clear();
        }
        let mut buttons = vec![RawButtonCaps::default(); c.input_button_caps as usize];
        let mut n = c.input_button_caps;
        if n > 0 && (a.button_caps)(HIDP_INPUT, buttons.as_mut_ptr(), &mut n, pp) == HIDP_STATUS_SUCCESS {
            buttons.truncate(n as usize);
        } else {
            buttons.clear();
        }
        Some(DeviceCaps::from_raw(&c, &values, &buttons))
    }

    unsafe fn open_one(a: &Api, path: &[u16], info: &mut Iface) -> Option<Open> {
        let null = core::ptr::null_mut();
        let text = wide(path);
        (info.vid, info.pid) = vid_pid_from_path(&text);
        info.tag = path_tag(&text);
        let probe = (a.create_file)(path.as_ptr(), 0, FILE_SHARE_READ_WRITE, null, OPEN_EXISTING, 0, null);
        if probe == INVALID {
            info.verdict = format!("probe open failed (err {})", (a.last_error)());
            return None;
        }
        let mut at = Attributes {
            size: core::mem::size_of::<Attributes>() as u32,
            ..Default::default()
        };
        if (a.attributes)(probe, &mut at) != 0 {
            (info.vid, info.pid) = (at.vid, at.pid);
        }
        let mut pp: *mut c_void = null;
        if (a.preparsed)(probe, &mut pp) == 0 || pp.is_null() {
            info.verdict = format!("no preparsed data (err {})", (a.last_error)());
            (a.close)(probe);
            return None;
        }
        let Some(caps) = caps_of(a, pp) else {
            info.verdict = String::from("HidP_GetCaps failed");
            (a.free_preparsed)(pp);
            (a.close)(probe);
            return None;
        };
        info.caps = Some(caps.clone());
        match accept(&caps) {
            Ok(why) => info.verdict = String::from(why),
            Err(why) => {
                info.verdict = why;
                (a.free_preparsed)(pp);
                (a.close)(probe);
                return None;
            }
        }
        info.accepted = true;
        let mut name = [0u16; 128];
        let mut maker = [0u16; 128];
        if (a.product)(probe, name.as_mut_ptr(), 256) == 0 {
            name[0] = 0;
        }
        if (a.maker)(probe, maker.as_mut_ptr(), 256) == 0 {
            maker[0] = 0;
        }
        let h = (a.create_file)(path.as_ptr(), GENERIC_READ, FILE_SHARE_READ_WRITE, null, OPEN_EXISTING, FILE_FLAG_OVERLAPPED, null);
        let (handle, event, mode, note) = if h == INVALID {
            let e = (a.last_error)();
            info.verdict = format!("{}; read open failed (err {e})", info.verdict);
            (probe, null, ReadMode::CapsOnly, format!("no read access (err {e})"))
        } else {
            (a.close)(probe);
            let event = (a.create_event)(null, 1, 0, core::ptr::null());
            if event.is_null() {
                (h, null, ReadMode::CapsOnly, String::from("CreateEventW failed"))
            } else {
                (h, event, ReadMode::Reports, String::new())
            }
        };
        let len = (caps.input_len as usize).max(1);
        Some(Open {
            handle,
            event,
            sync: INVALID,
            path: path.to_vec(),
            preparsed: pp,
            pending: Box::new(Pending {
                ov: Overlapped { internal: 0, internal_high: 0, offset: 0, offset_high: 0, event },
                buf: vec![0u8; len],
                in_flight: false,
            }),
            poll_fails: 0,
            seeded: false,
            dev: Device {
                name: wide(&name),
                maker: wide(&maker),
                tag: info.tag.clone(),
                vid: info.vid,
                pid: info.pid,
                version: at.version,
                state: State::new(&caps),
                caps,
                mode,
                note,
                last_report: Vec::new(),
            },
        })
    }

    unsafe fn close_one(a: &Api, o: &mut Open) {
        if o.pending.in_flight {
            (a.cancel_io)(o.handle, &mut o.pending.ov);
            let mut n = 0u32;
            (a.overlapped_result)(o.handle, &mut o.pending.ov, &mut n, 1);
            o.pending.in_flight = false;
        }
        if !o.preparsed.is_null() {
            (a.free_preparsed)(o.preparsed);
            o.preparsed = core::ptr::null_mut();
        }
        if !o.event.is_null() {
            (a.close)(o.event);
            o.event = core::ptr::null_mut();
        }
        if o.handle != INVALID {
            (a.close)(o.handle);
            o.handle = INVALID;
        }
        if o.sync != INVALID {
            (a.close)(o.sync);
            o.sync = INVALID;
        }
    }

    fn take_report(a: &Api, o: &mut Open, len: usize) {
        let report: Vec<u8> = o.pending.buf[..len.min(o.pending.buf.len())].to_vec();
        let parser = HidParser { api: a, preparsed: o.preparsed };
        decode(&mut o.dev.state, &parser, &report);
        o.dev.last_report = report.iter().copied().take(64).collect();
    }

    unsafe fn poll_reports(a: &Api, o: &mut Open) {
        for _ in 0..MAX_DRAIN {
            let mut n = 0u32;
            if o.pending.in_flight {
                if (a.overlapped_result)(o.handle, &mut o.pending.ov, &mut n, 0) == 0 {
                    let e = (a.last_error)();
                    if e == ERROR_IO_INCOMPLETE {
                        return;
                    }
                    o.pending.in_flight = false;
                    fail(o, e);
                    return;
                }
                o.pending.in_flight = false;
                take_report(a, o, n as usize);
            }
            let p = &mut *o.pending;
            p.ov.internal = 0;
            p.ov.internal_high = 0;
            p.ov.offset = 0;
            p.ov.offset_high = 0;
            let len = p.buf.len() as u32;
            let buf = p.buf.as_mut_ptr();
            if (a.read_file)(o.handle, buf, len, core::ptr::null_mut(), &mut p.ov) != 0 {
                p.in_flight = true;
                continue;
            }
            let e = (a.last_error)();
            if e == ERROR_IO_PENDING {
                p.in_flight = true;
                return;
            }
            fail(o, e);
            return;
        }
    }

    fn fail(o: &mut Open, e: u32) {
        if e == 995 {
            o.dev.note = String::from("overlapped read aborted (995), retrying");
            return;
        }
        if e == 1167 || e == 2 {
            o.dev.mode = ReadMode::Gone;
            o.dev.note = String::from("unplugged");
            viper::log!(
                "universal-wheel: HID {:04x}:{:04x} ({}) disconnected (err {e})",
                o.dev.vid,
                o.dev.pid,
                o.dev.label()
            );
        } else {
            o.dev.mode = ReadMode::Polled;
            o.dev.note = format!("ReadFile err {e}, polling via GetInputReport");
            viper::log!(
                "universal-wheel: HID {:04x}:{:04x} ({}) ReadFile err {e}, fallback to GetInputReport",
                o.dev.vid,
                o.dev.pid,
                o.dev.label()
            );
        }
    }

    unsafe fn poll_get_report(a: &Api, o: &mut Open) {
        if o.sync == INVALID {
            let null = core::ptr::null_mut();
            o.sync = (a.create_file)(o.path.as_ptr(), GENERIC_READ, FILE_SHARE_READ_WRITE, null, OPEN_EXISTING, 0, null);
            if o.sync == INVALID {
                o.dev.mode = ReadMode::CapsOnly;
                o.dev.note = format!("sync reopen failed (err {})", (a.last_error)());
                return;
            }
        }
        let mut ok = false;
        for id in o.dev.caps.report_ids() {
            let p = &mut *o.pending;
            p.buf.iter_mut().for_each(|b| *b = 0);
            p.buf[0] = id;
            if (a.input_report)(o.sync, p.buf.as_mut_ptr(), p.buf.len() as u32) != 0 {
                ok = true;
                let len = p.buf.len();
                take_report(a, o, len);
            }
        }
        if ok {
            o.poll_fails = 0;
        } else {
            o.poll_fails += 1;
            if o.poll_fails >= MAX_POLL_FAILS {
                o.dev.mode = ReadMode::CapsOnly;
                let err = (a.last_error)();
                o.dev.note = format!("GetInputReport failed (err {err})");
            }
        }
    }

    unsafe fn seed(a: &Api, o: &mut Open) {
        o.seeded = true;
        if o.sync == INVALID {
            let null = core::ptr::null_mut();
            o.sync = (a.create_file)(o.path.as_ptr(), GENERIC_READ, FILE_SHARE_READ_WRITE, null, OPEN_EXISTING, 0, null);
            if o.sync == INVALID {
                return;
            }
        }
        let mut buf = vec![0u8; o.pending.buf.len()];
        for id in o.dev.caps.report_ids() {
            buf.iter_mut().for_each(|b| *b = 0);
            buf[0] = id;
            if (a.input_report)(o.sync, buf.as_mut_ptr(), buf.len() as u32) != 0 {
                let parser = HidParser { api: a, preparsed: o.preparsed };
                decode(&mut o.dev.state, &parser, &buf);
                o.dev.last_report = buf.iter().copied().take(64).collect();
            }
        }
    }

    pub fn rescan() -> usize {
        let Some(a) = api() else { return 0 };
        use_cell(&OPEN, |slot| {
            if let Some(list) = slot.as_mut() {
                for o in list.iter_mut() {
                    unsafe { close_one(a, o) };
                }
            }
            let mut seen = Vec::new();
            let mut list = Vec::new();
            for p in unsafe { paths(a) } {
                let mut info = Iface::default();
                if let Some(o) = unsafe { open_one(a, &p, &mut info) } {
                    list.push(o);
                }
                seen.push(info);
            }
            use_cell(&SCAN, |v| *v = seen);
            let n = list.len();
            *slot = Some(list);
            n
        })
        .unwrap_or(0)
    }

    pub fn ensure_open() {
        let Some(a) = api() else { return };
        use_cell(&OPEN, |slot| {
            if slot.is_some() {
                return;
            }
            let mut seen = Vec::new();
            let mut list = Vec::new();
            for p in unsafe { paths(a) } {
                let mut info = Iface::default();
                if let Some(o) = unsafe { open_one(a, &p, &mut info) } {
                    list.push(o);
                }
                seen.push(info);
            }
            use_cell(&SCAN, |v| *v = seen);
            *slot = Some(list);
        });
    }

    pub fn poll() -> Vec<Device> {
        let Some(a) = api() else { return Vec::new() };
        ensure_open();
        use_cell(&OPEN, |slot| {
            let Some(list) = slot.as_mut() else { return Vec::new() };
            for o in list.iter_mut() {
                unsafe {
                    match o.dev.mode {
                        ReadMode::Reports => {
                            if !o.seeded {
                                seed(a, o);
                            }
                            poll_reports(a, o);
                        }
                        ReadMode::Polled => poll_get_report(a, o),
                        ReadMode::CapsOnly | ReadMode::Gone => {}
                    }
                }
            }
            list.iter().map(|o| o.dev.clone()).collect()
        })
        .unwrap_or_default()
    }

    pub fn close_all() {
        let Some(a) = api() else { return };
        for _ in 0..64 {
            if use_cell(&OPEN, |slot| {
                if let Some(mut list) = slot.take() {
                    for o in list.iter_mut() {
                        unsafe { close_one(a, o) };
                    }
                }
            })
            .is_some()
            {
                return;
            }
            core::hint::spin_loop();
        }
    }
}

#[cfg(not(all(target_os = "windows", target_arch = "x86_64")))]
mod imp {
    use super::*;
    pub fn available() -> bool { false }
    pub fn scan() -> Vec<Iface> { Vec::new() }
    pub fn rescan() -> usize { 0 }
    pub fn ensure_open() {}
    pub fn poll() -> Vec<Device> { Vec::new() }
    pub fn close_all() {}
}

#[allow(unused_imports)]
pub use imp::{available, close_all, ensure_open, poll, rescan, scan};

#[cfg(test)]
mod tests {
    use super::*;

    struct FakeParser {
        vals: Vec<(u16, u16, u32)>,
        scaled: Vec<(u16, u16, i32)>,
        btns: Vec<(u16, Vec<u16>)>,
    }

    impl Parser for FakeParser {
        fn usage_value(&self, page: u16, _link: u16, usage: u16, _report: &[u8]) -> Result<u32, u32> {
            self.vals
                .iter()
                .find(|(p, u, _)| *p == page && *u == usage)
                .map(|(_, _, v)| *v)
                .ok_or(HIDP_STATUS_USAGE_NOT_FOUND)
        }
        fn scaled_usage_value(&self, page: u16, _link: u16, usage: u16, _report: &[u8]) -> Option<i32> {
            self.scaled
                .iter()
                .find(|(p, u, _)| *p == page && *u == usage)
                .map(|(_, _, v)| *v)
        }
        fn usages(&self, page: u16, _report: &[u8]) -> Result<Vec<u16>, u32> {
            Ok(self
                .btns
                .iter()
                .find(|(p, _)| *p == page)
                .map(|(_, v)| v.clone())
                .unwrap_or_default())
        }
    }

    #[test]
    fn accepts_moza_wheel_fanatec_pedals_and_single_axis_handbrake_rejects_kb_mouse() {
        let kb = DeviceCaps { usage_page: PAGE_GENERIC, usage: 0x06, ..Default::default() };
        assert!(accept(&kb).is_err());
        let mouse = DeviceCaps { usage_page: PAGE_GENERIC, usage: 0x02, ..Default::default() };
        assert!(accept(&mouse).is_err());

        // Moza wheelbase (Simulation Automobile / Driving)
        let moza = DeviceCaps { usage_page: PAGE_SIMULATION, usage: USAGE_SIM_AUTOMOBILE, ..Default::default() };
        assert!(accept(&moza).is_ok());

        // Standalone 1-axis USB handbrake on vendor collection
        let handbrake = DeviceCaps {
            usage_page: 0xFF00,
            usage: 0x01,
            values: vec![ValueCap {
                page: PAGE_GENERIC,
                usage_min: 0x30,
                usage_max: 0x30,
                bit_size: 16,
                report_count: 1,
                logical_min: 0,
                logical_max: 65535,
                ..Default::default()
            }],
            ..Default::default()
        };
        assert!(accept(&handbrake).is_ok());

        // Button-only H-pattern shifter (8 buttons, 0 axes)
        let shifter = DeviceCaps {
            usage_page: 0xFF00,
            usage: 0x01,
            buttons: vec![ButtonCap { page: PAGE_BUTTON, usage_min: 1, usage_max: 8, ..Default::default() }],
            ..Default::default()
        };
        assert!(accept(&shifter).is_ok());
    }

    #[test]
    fn decodes_usage_page_01_and_02_16bit_signed_and_unsigned() {
        // Mixed UsagePage 0x01 (X signed -32768..32767) + UsagePage 0x02 (Steering 0..65535, Brake 0..-1 wrap)
        let caps = DeviceCaps {
            usage_page: PAGE_SIMULATION,
            usage: USAGE_SIM_DRIVING,
            input_len: 12,
            values: vec![
                ValueCap {
                    page: PAGE_GENERIC,
                    report_id: 1,
                    usage_min: 0x30,
                    usage_max: 0x30,
                    bit_size: 16,
                    report_count: 1,
                    logical_min: -32768,
                    logical_max: 32767,
                    ..Default::default()
                },
                ValueCap {
                    page: PAGE_SIMULATION,
                    report_id: 1,
                    usage_min: USAGE_SIM_STEERING,
                    usage_max: USAGE_SIM_STEERING,
                    bit_size: 16,
                    report_count: 1,
                    logical_min: 0,
                    logical_max: -1, // 0..65535 unsigned wrap bug in descriptors
                    ..Default::default()
                },
                ValueCap {
                    page: PAGE_SIMULATION,
                    report_id: 1,
                    usage_min: USAGE_SIM_BRAKE,
                    usage_max: USAGE_SIM_BRAKE,
                    bit_size: 16,
                    report_count: 1,
                    logical_min: 0,
                    logical_max: 65535,
                    ..Default::default()
                },
                ValueCap {
                    page: PAGE_SIMULATION,
                    report_id: 1,
                    usage_min: USAGE_SIM_CLUTCH,
                    usage_max: USAGE_SIM_CLUTCH,
                    bit_size: 16,
                    report_count: 1,
                    logical_min: 0,
                    logical_max: 65535,
                    ..Default::default()
                },
            ],
            buttons: vec![ButtonCap { page: PAGE_BUTTON, report_id: 1, usage_min: 1, usage_max: 16, ..Default::default() }],
            ..Default::default()
        };
        assert_eq!(axis_count(&caps), 4);
        let mut st = State::new(&caps);
        let parser = FakeParser {
            vals: vec![
                (PAGE_GENERIC, 0x30, 0xC000), // -16384 when sign-extended
                (PAGE_SIMULATION, USAGE_SIM_STEERING, 49152),
                (PAGE_SIMULATION, USAGE_SIM_BRAKE, 65535),
                (PAGE_SIMULATION, USAGE_SIM_CLUTCH, 32768),
            ],
            scaled: vec![(PAGE_GENERIC, 0x30, -16384)],
            btns: vec![(PAGE_BUTTON, vec![1, 2])],
        };
        decode(&mut st, &parser, &[1, 0, 0, 0]);
        assert_eq!(st.axes[0].value, -16384);
        assert_eq!(st.axes[0].norm(), -500);
        assert_eq!(st.axes[1].max, 65535);
        assert_eq!(st.axes[1].norm(), 500);
        assert_eq!(st.axes[2].name(), "Brake");
        assert!((st.axes[2].unit() - 1.0).abs() < 1e-4);
        assert_eq!(st.axes[3].name(), "Clutch");
        assert!((st.axes[3].unit() - 0.5).abs() < 1e-3);
        assert_eq!(st.pressed(), vec![1, 2]);
    }

    #[test]
    fn ignores_pid_ffb_status_buttons_on_page_0f_and_decodes_fanatec_0_4095() {
        // Real MOZA R9 Base (346e:0002) descriptor: 128 real buttons on page 0x09 + 5 FFB PID flags on page 0x0F.
        let moza_caps = DeviceCaps {
            usage_page: PAGE_GENERIC,
            usage: USAGE_JOYSTICK,
            input_len: 42,
            values: vec![ValueCap {
                page: PAGE_GENERIC,
                report_id: 1,
                usage_min: 0x30,
                usage_max: 0x30,
                bit_size: 16,
                report_count: 1,
                logical_min: 0,
                logical_max: 65535,
                ..Default::default()
            }],
            buttons: vec![
                ButtonCap { page: PAGE_BUTTON, report_id: 1, is_range: true, usage_min: 1, usage_max: 128, ..Default::default() },
                ButtonCap { page: 0x0F, report_id: 2, is_range: false, usage_min: 0x94, usage_max: 0x94, ..Default::default() },
                ButtonCap { page: 0x0F, report_id: 2, is_range: false, usage_min: 0xA6, usage_max: 0xA6, ..Default::default() },
                ButtonCap { page: 0x0F, report_id: 2, is_range: false, usage_min: 0xA0, usage_max: 0xA0, ..Default::default() },
            ],
            ..Default::default()
        };
        assert_eq!(cap_button_count(&moza_caps), 128);
        let mut st = State::new(&moza_caps);
        assert_eq!(st.button_count(), 128);
        let parser = FakeParser {
            vals: vec![(PAGE_GENERIC, 0x30, 32768)],
            scaled: vec![],
            btns: vec![(PAGE_BUTTON, vec![4]), (0x0F, vec![0xA6, 0xA0])],
        };
        decode(&mut st, &parser, &[1, 0, 0, 0]);
        decode(&mut st, &parser, &[2, 0, 0, 0]);
        // Only real page 0x09 button 4 is pressed; 0x0F ghost buttons [130, 132] are ignored!
        assert_eq!(st.pressed(), vec![4]);

        // Real Fanatec ClubSportPedal (0eb7:183b): 12-bit 0..4095 in 16-bit LE fields, report ID 0.
        let csp_caps = DeviceCaps {
            usage_page: PAGE_GENERIC,
            usage: USAGE_JOYSTICK,
            input_len: 13,
            values: vec![
                ValueCap { page: PAGE_GENERIC, report_id: 0, usage_min: 0x30, usage_max: 0x30, bit_size: 16, report_count: 1, logical_min: 0, logical_max: 4095, ..Default::default() },
                ValueCap { page: PAGE_GENERIC, report_id: 0, usage_min: 0x31, usage_max: 0x31, bit_size: 16, report_count: 1, logical_min: 0, logical_max: 4095, ..Default::default() },
            ],
            ..Default::default()
        };
        let mut csp = State::new(&csp_caps);
        let csp_parser = FakeParser {
            vals: vec![(PAGE_GENERIC, 0x30, 3072), (PAGE_GENERIC, 0x31, 1024)],
            scaled: vec![],
            btns: vec![],
        };
        decode(&mut csp, &csp_parser, &[0; 13]);
        assert_eq!(csp.axes[0].value, 3072);
        assert!((csp.axes[0].unit() - 0.75).abs() < 0.01);
        assert_eq!(csp.axes[1].value, 1024);
        assert!((csp.axes[1].unit() - 0.25).abs() < 0.01);
    }
}
