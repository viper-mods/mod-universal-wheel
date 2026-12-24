//! Interactive in-game menu (`m.mod_menu(handler)`) for Universal Wheel & Pedals.
//!
//! All titles and labels are kept concise and ASCII-safe so they fit cleanly in GTA VI's Scaleform
//! menu without clipping or wrapping.

use alloc::format;
use alloc::rc::Rc;
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;
use core::cell::RefCell;

use viper::menu::{Event, Menu, MenuHandler, Page, Row};
use viper::{Game, Result};

use crate::devices::{self, InputDevice};
use crate::mapping::{
    AxisRole, ButtonRole, Config, LearnKind, LearnResult, LearnSession, STEER_LOCK_OPTIONS,
};
use crate::mt_bridge::{self, MtBridgeState};
use crate::{ffb, hid, save_config, udp_telemetry, worker, NitroState, VehicleLightsState};

const PAGE_MAIN: u32 = 1;
const PAGE_AXES: u32 = 2;
const PAGE_BUTTONS: u32 = 3;
const PAGE_SHIFTER: u32 = 7;
const PAGE_TUNING: u32 = 4;
const PAGE_DEVICES: u32 = 5;
const PAGE_FFB: u32 = 6;
const PAGE_HF8: u32 = 8;

pub struct WheelState {
    pub cfg: Config,
    pub learn: Option<LearnSession>,
    pub mt: MtBridgeState,
    pub nitro: NitroState,
    pub lights: VehicleLightsState,
    pub last_refresh_ms: u64,
    pub hooks_note: String,
    pub prev_veh_addr: usize,
    pub active_vtype: u8,
    pub prev_fwd: f32,
    pub prev_lat: f32,
    pub prev_vert: f32,
    pub prev_up: [f32; 3],
    pub prev_fwd_vec: [f32; 3],
    pub telem_seq: u32,
    pub hf8_was_active: bool,
    pub hf8_tracker: udp_telemetry::Hf8CueTracker,
    pub gear_tracker: crate::GearShiftTracker,
    pub est_gear: u8,
}

impl WheelState {
    pub fn new(cfg: Config) -> Self {
        Self {
            cfg,
            learn: None,
            mt: MtBridgeState::new(),
            nitro: NitroState::new(),
            lights: VehicleLightsState::new(),
            last_refresh_ms: 0,
            hooks_note: String::from("standby"),
            prev_veh_addr: 0,
            active_vtype: 0,
            prev_fwd: 0.0,
            prev_lat: 0.0,
            prev_vert: 0.0,
            prev_up: [0.0, 0.0, 1.0],
            prev_fwd_vec: [0.0, 1.0, 0.0],
            telem_seq: 0,
            hf8_was_active: false,
            hf8_tracker: udp_telemetry::Hf8CueTracker::new(),
            gear_tracker: crate::GearShiftTracker::new(),
            est_gear: 1,
        }
    }
}

pub struct WheelMenu {
    state: Rc<RefCell<WheelState>>,
}

impl WheelMenu {
    pub fn new(state: Rc<RefCell<WheelState>>) -> Self {
        Self { state }
    }

    fn main_rows(st: &WheelState, devs: &[InputDevice]) -> Vec<Row> {
        let dev_summary = devices::summary_line(devs);
        let (bound_axes, bound_gen, bound_h) = st.cfg.binding_counts();
        let mt_status = mt_bridge::status_label(st.cfg.mt_direct_bridge);
        let enabled_desc = if st.cfg.enabled && !st.cfg.has_any_binding() {
            "On, but no axes bound yet. Open Bind Axes to map your wheel & pedals."
        } else if st.cfg.enabled {
            "Active while driving land vehicles & boats. Yields on foot, in aircraft & in menus."
        } else {
            "Off. Turn on (or bind Steering) to drive with USB wheels & pedals."
        };
        vec![
            Row::toggle("Wheel & Pedals", st.cfg.enabled).description(enabled_desc),
            Row::action("Active Devices").detail(dev_summary).description(format!(
                "Bound: {bound_axes}/5 axes, {bound_gen} btns, {bound_h} H-gears | MT: {mt_status} | Enter: rescan"
            )),
            Row::submenu("Bind Axes (Move to Bind)")
                .description("Map Steering, Throttle, Brake, Analog Clutch & Handbrake across any USB device"),
            Row::submenu("Bind Buttons (Press to Bind)")
                .description("Map paddles, Handbrake, Horn, Camera, Headlights, Turn Signals, Radio, Nitro & MT"),
            Row::submenu("H-Pattern Shifter (R / 1-8)")
                .detail(if bound_h > 0 { format!("{bound_h} bound") } else { String::from(mt_status) })
                .description("Direct Manual Transmission bridge: bind R & 1st-8th H-shifter gates (all released = Neutral)"),
            Row::submenu("Tuning & Calibration")
                .description("Steering lock, sensitivity, deadzones, linearity, invert, Clutch & Direct MT Bridge"),
            Row::submenu("Force Feedback (FFB)")
                .detail(if st.cfg.ffb_enabled { format!("{}%", st.cfg.ffb_strength_pct) } else { String::from("Off") })
                .description("DirectInput8 FFB: strength, centering/drift, road rumble, impacts, invert & test pulse"),
            Row::submenu("HF8 Pro / HFS Telemetry")
                .detail(if st.cfg.hf8_udp_enabled { format!(":{}", st.cfg.hf8_udp_port) } else { String::from("Off") })
                .description("Opt-in 60 Hz Forza Horizon 5 UDP telemetry for Next Level Racing HF8 Pro (NLR HFS) & SimHub"),
            Row::submenu("Detected Devices & Live Axes")
                .description("Inspect all connected USB wheels/pedals, live values & dump diagnostic log"),
            Row::action("Save Bindings & Settings")
                .detail(format!("{bound_axes}ax/{}btn", bound_gen + bound_h))
                .description("Bindings auto-save on every bind; press Enter anytime to force-save to store.txt"),
        ]
    }

    fn axes_rows(st: &WheelState) -> Vec<Row> {
        let mut rows = Vec::new();
        for role in AxisRole::ALL {
            let learning_this = matches!(
                &st.learn,
                Some(LearnSession { kind: LearnKind::Axis { role: r, .. }, .. }) if *r == role
            );
            let val = if learning_this {
                String::from(role.prompt())
            } else if let Some(b) = &st.cfg.axes[role as usize] {
                let inv = if b.auto_invert { " [inv]" } else { "" };
                format!("{}{inv}", b.short_label())
            } else {
                String::from("Unbound")
            };
            let desc = if learning_this {
                String::from("Move the wheel or press the pedal fully now (Press Enter again to cancel)")
            } else {
                format!(
                    "Enter: move axis on any USB device to bind {} (auto-calibrates pedals & invert)",
                    role.label()
                )
            };
            rows.push(Row::action(role.label()).detail(val).description(desc));
        }
        rows.push(
            Row::action("Clear All Axis Bindings")
                .description("Unbind Steering, Throttle, Brake, Clutch and Handbrake axes"),
        );
        rows
    }

    fn buttons_rows(st: &WheelState) -> Vec<Row> {
        let mut rows = Vec::new();
        for role in ButtonRole::GENERAL {
            let learning_this = matches!(
                &st.learn,
                Some(LearnSession { kind: LearnKind::Button { role: r, .. }, .. }) if *r == role
            );
            let val = if learning_this {
                String::from("Press any wheel button...")
            } else if let Some(b) = &st.cfg.buttons[role as usize] {
                b.short_label()
            } else {
                String::from("Unbound")
            };
            let desc = if learning_this {
                String::from("Press any button or paddle on any connected USB device (Enter to cancel)")
            } else {
                format!("Enter: press any USB button to bind {}", role.label())
            };
            rows.push(Row::action(role.label()).detail(val).description(desc));
        }
        rows.push(
            Row::action("Save Bindings Now")
                .description("Bindings auto-save on every bind; press Enter to confirm save to store.txt"),
        );
        rows.push(
            Row::action("Clear Wheel Button Bindings")
                .description("Unbind paddles, Handbrake, Horn, Camera, Headlights, Signals, Radio, Nitro & MT"),
        );
        rows
    }

    fn shifter_rows(st: &WheelState) -> Vec<Row> {
        let mt_status = mt_bridge::status_label(st.cfg.mt_direct_bridge);
        let status_desc = if !st.cfg.mt_direct_bridge {
            "Direct MT Bridge is Off. Turn it On above to shift Manual Transmission with paddles & H-shifter."
        } else if mt_bridge::is_live() && !mt_bridge::is_mt_enabled() {
            "Connected, but Manual Transmission is currently Off! Enable Manual Transmission in its menu."
        } else if mt_bridge::is_live() {
            "Direct link active: wheel paddles, H-shifter & analog clutch control Manual Transmission directly."
        } else {
            "Manual Transmission v0.4.22+ not detected on bus yet. Enter to re-check."
        };
        let mut rows = vec![
            Row::toggle("Direct MT Bridge", st.cfg.mt_direct_bridge)
                .description("On (Recommended): send paddles, H-shifter & analog clutch directly to Manual Transmission"),
            Row::action("MT Bridge Status")
                .detail(mt_status)
                .description(status_desc),
        ];
        for role in ButtonRole::SHIFTER {
            let learning_this = matches!(
                &st.learn,
                Some(LearnSession { kind: LearnKind::Button { role: r, .. }, .. }) if *r == role
            );
            let val = if learning_this {
                String::from("Shift into gear gate...")
            } else if let Some(b) = &st.cfg.buttons[role as usize] {
                b.short_label()
            } else {
                String::from("Unbound")
            };
            let desc = if learning_this {
                String::from("Move H-shifter into this gear gate now (Enter to cancel; Neutral = all gates released)")
            } else {
                format!("Enter: move H-pattern shifter into {} to bind (Neutral = released)", role.label())
            };
            rows.push(Row::action(role.label()).detail(val).description(desc));
        }
        rows.push(
            Row::action("Save Bindings Now")
                .description("Bindings auto-save on every bind; press Enter to confirm save to store.txt"),
        );
        rows.push(
            Row::action("Clear H-Shifter Bindings")
                .description("Unbind all H-pattern shifter gates (Reverse and 1st-8th gears)"),
        );
        rows
    }

    fn tuning_rows(cfg: &Config) -> Vec<Row> {
        let lin_whole = cfg.steer_linearity_tenths / 10;
        let lin_frac = cfg.steer_linearity_tenths % 10;
        vec![
            Row::action("Steering Lock")
                .detail(format!("{} deg", cfg.steer_lock_deg))
                .description("Enter: cycle 180/270/360/540/720/900 deg (360 deg feels great on 900 deg Moza)"),
            Row::action("Steer Sensitivity")
                .detail(format!("{}%", cfg.steer_sens_pct))
                .description("Enter: cycle 50%..400% fine steering gain multiplier (100% default)"),
            Row::action("Steering Deadzone")
                .detail(format!("{}%", cfg.steer_deadzone_pct))
                .description("Enter: cycle 0%..15% center deadzone on steering axis"),
            Row::action("Steering Linearity")
                .detail(format!("{lin_whole}.{lin_frac}"))
                .description("Enter: cycle 1.0 (linear) to 2.5 (soft center; 1.3 recommended)"),
            Row::toggle("Steering Invert", cfg.steer_invert)
                .description("Flip left/right steering direction"),
            Row::toggle("Throttle Invert", cfg.throttle_invert)
                .description("Flip gas pedal direction (extra toggle on top of auto-detected invert)"),
            Row::action("Throttle Deadzone")
                .detail(format!("{}%", cfg.throttle_deadzone_pct))
                .description("Enter: cycle 0%..20% resting deadzone for gas pedal"),
            Row::action("Throttle Linearity")
                .detail(format!("{}%", cfg.throttle_linearity_pct))
                .description("Enter: cycle 50%..250% throttle curve (100% linear, >100% softer start)"),
            Row::toggle("Brake Invert", cfg.brake_invert)
                .description("Flip brake pedal direction (extra toggle on top of auto-detected invert)"),
            Row::action("Brake Deadzone")
                .detail(format!("{}%", cfg.brake_deadzone_pct))
                .description("Enter: cycle 0%..20% resting deadzone / load-cell pre-load for brake"),
            Row::action("Brake Linearity")
                .detail(format!("{}%", cfg.brake_linearity_pct))
                .description("Enter: cycle 50%..250% brake curve (100% linear, >100% finer trail-braking)"),
            Row::toggle("Clutch Invert", cfg.clutch_invert)
                .description("Flip analog clutch pedal direction (extra toggle on top of auto-detected invert)"),
            Row::action("Clutch Deadzone")
                .detail(format!("{}%", cfg.clutch_deadzone_pct))
                .description("Enter: cycle 0%..20% resting deadzone for analog clutch pedal"),
            Row::action("Clutch Linearity")
                .detail(format!("{}%", cfg.clutch_linearity_pct))
                .description("Enter: cycle 50%..250% clutch curve (100% linear, >100% softer bite point)"),
            Row::toggle("Combined Pedals", cfg.combined_pedals)
                .description("For older single-axis wheels where Gas (+) and Brake (-) share one axis"),
            Row::toggle("Brake-to-Reverse", cfg.brake_to_reverse)
                .description("On: normal GTA brake-then-reverse. Off: brake stops without auto-reverse"),
            Row::toggle("Direct MT Bridge", cfg.mt_direct_bridge)
                .description("On (Recommended): direct Manual Transmission link for paddles, H-shifter & clutch"),
            Row::action("Legacy MT Fallback")
                .detail(cfg.mt_shift_preset.label())
                .description("Only used for older Manual Transmission (< v0.4.22); ignored when Direct Bridge is live"),
            Row::action("Nitro / Boost Strength")
                .detail(format!("{}%", cfg.nitro_strength_pct))
                .description("Enter: cycle 25%..200% smooth forward Nitro boost acceleration (100% default)"),
            Row::action("Impact / Curb FFB")
                .detail(format!("{}%", cfg.ffb_impact_pct))
                .description("Enter: cycle 0%..200% crash, collision & sidewalk/curb FFB jolt strength (100% default)"),
            Row::action("Re-Calibrate Resting Centers")
                .description("Take feet off pedals, center wheel & press Enter to capture neutral resting values"),
        ]
    }

    fn ffb_rows(cfg: &Config) -> Vec<Row> {
        vec![
            Row::toggle("Force Feedback (FFB)", cfg.ffb_enabled)
                .description("Universal DirectInput8 FFB for Moza, Fanatec, Logitech, Thrustmaster & Simagic"),
            Row::action("FFB Status")
                .detail(ffb::status_summary())
                .description("Live DirectInput8 FFB device status & output torque (Enter: rescan FFB devices)"),
            Row::action("Overall Strength")
                .detail(format!("{}%", cfg.ffb_strength_pct))
                .description("Enter: cycle 0%..100% master FFB gain (70% default; safe on direct-drive bases)"),
            Row::action("Centering / Aligning")
                .detail(format!("{}%", cfg.ffb_centering_pct))
                .description("Enter: cycle 0%..100% speed-sensitive self-aligning torque & drift counter-steer"),
            Row::action("FFB Center Boost")
                .detail(format!("{}%", cfg.ffb_center_boost_pct))
                .description("Enter: cycle 0%..200% extra recentering spring boost (0% = normal, 100% = +100%)"),
            Row::action("Road / Off-Road Rumble")
                .detail(format!("{}%", cfg.ffb_rumble_pct))
                .description("Enter: cycle 0%..100% road surface texture, curb & off-road suspension vibration"),
            Row::action("Impact / Curb FFB")
                .detail(format!("{}%", cfg.ffb_impact_pct))
                .description("Enter: cycle 0%..200% crash, collision & sidewalk/curb FFB jolt strength (100% default)"),
            Row::action("Engine FFB")
                .detail(format!("{}%", cfg.ffb_engine_pct))
                .description("Enter: cycle 0%..100% live engine RPM vibration (15-52 Hz idle to redline; off when engine off)"),
            Row::action("High-RPM Vibration")
                .detail(format!("{}%", cfg.ffb_rpm_vib_pct))
                .description("Enter: cycle 0%..100% subtle wheel buzz above 78% RPM to redline (0% default; silent parked)"),
            Row::toggle("Gear Shift FFB", cfg.ffb_shift_enabled)
                .description("Crisp tactile FFB kick when a gear shift engages (distinct upshift & downshift feel)"),
            Row::action("Gear Shift FFB Strength")
                .detail(format!("{}%", cfg.ffb_shift_pct))
                .description("Enter: cycle 0%..100% gear shift kick intensity (70% default)"),
            Row::toggle("Invert FFB Direction", cfg.ffb_invert)
                .description("Flip FFB torque polarity if your wheel pulls away from center instead of centering"),
            Row::action("Test FFB Pulse")
                .description("Send a safe 0.9 s left/right test tug to verify your wheelbase responds"),
        ]
    }

    fn hf8_rows(cfg: &Config) -> Vec<Row> {
        let ip = udp_telemetry::format_ipv4(cfg.hf8_udp_ip);
        vec![
            Row::toggle("HF8 Pro / NLR HFS (UDP)", cfg.hf8_udp_enabled)
                .description("Stream 60 Hz Forza Horizon 5 (324B) UDP telemetry to NLR HFS / SimHub (off by default)"),
            Row::action("UDP Telemetry Status")
                .detail(udp_telemetry::status_summary(cfg.hf8_udp_enabled, cfg.hf8_udp_ip, cfg.hf8_udp_port))
                .description(format!("Target: {ip}:{} | In NLR HFS select Forza Horizon 5 profile on port 5300", cfg.hf8_udp_port)),
            Row::action("Target UDP Port")
                .detail(format!("{}", cfg.hf8_udp_port))
                .description("Enter: cycle 5300 (NLR HFS default) / 4123 / 5301 / 5555 (custom IP/port in Launcher UI)"),
            Row::action("Telemetry Intensity")
                .detail(format!("{}%", cfg.hf8_udp_intensity_pct))
                .description("Enter: cycle 25%..200% acceleration, curb & road rumble scale (100% default)"),
            Row::action("Test HF8 Pulse")
                .detail(if udp_telemetry::test_pulse_active() { "Sending..." } else { "Enter" })
                .description("Send a 1.2 s multi-zone RPM/G-force/curb test burst to HF8 Pro even while parked"),
        ]
    }

    fn devices_rows(devs: &[InputDevice]) -> Vec<Row> {
        let out = worker::latest_outputs();
        let fmt_opt = |v: Option<f32>| match v {
            Some(x) => format!("{:.0}%", x * 100.0),
            None => String::from("--"),
        };
        let mut rows = vec![
            Row::action("Live Driving Out")
                .detail(format!(
                    "S:{} T:{} B:{} C:{}",
                    fmt_opt(out.steer),
                    fmt_opt(out.throttle),
                    fmt_opt(out.brake),
                    fmt_opt(out.clutch),
                ))
                .description("Live normalized Steering (-100..+100%), Throttle, Brake & Clutch outputs"),
            Row::action("FFB Diagnostics")
                .detail(ffb::status_summary())
                .description("Live DirectInput8 Force Feedback wheel status & current torque output"),
        ];

        if devs.is_empty() {
            rows.push(
                Row::action("No USB Controllers Found")
                    .description("Plug in your wheel/pedals and select Rescan USB Devices below"),
            );
        } else {
            for d in devs {
                rows.push(
                    Row::action(format!("{} [{}]", d.short_name(), d.backend.tag()))
                        .detail(format!("{} ({}ax/{}btn)", d.key.vid_pid_hex(), d.axes.len(), d.button_count))
                        .description(format!("{} | reports={} | pressed={:?}", d.name, d.reports, d.pressed)),
                );
                let ax_line: Vec<String> = d
                    .axes
                    .iter()
                    .take(6)
                    .map(|a| {
                        if a.seen {
                            format!("{}{:+}", a.name, a.percent())
                        } else {
                            format!("{}--", a.name)
                        }
                    })
                    .collect();
                rows.push(
                    Row::action(format!("  Axes ({})", d.key.vid_pid_hex()))
                        .detail(if ax_line.is_empty() { String::from("none") } else { ax_line.join(" ") })
                        .description("Live raw axis percentages (-100..+100%) on this USB device"),
                );
            }
        }

        rows.push(
            Row::action("Rescan USB Devices")
                .description("Refresh HID & winmm device lists after plugging in wheels or pedals"),
        );
        rows.push(
            Row::action("Log Full Device & Axis Snapshot")
                .description("Write VID/PID, HID usage pages & raw min/max/values to viper_universal_wheel.log"),
        );
        rows
    }

    fn refresh_current_page(&self, menu: &mut Menu) {
        let devs = worker::latest_devices();
        let st = self.state.borrow();
        let Some(page) = menu.page_mut() else { return };
        match page.id {
            PAGE_MAIN => page.set_rows(Self::main_rows(&st, &devs)),
            PAGE_AXES => page.set_rows(Self::axes_rows(&st)),
            PAGE_BUTTONS => page.set_rows(Self::buttons_rows(&st)),
            PAGE_SHIFTER => page.set_rows(Self::shifter_rows(&st)),
            PAGE_TUNING => page.set_rows(Self::tuning_rows(&st.cfg)),
            PAGE_FFB => page.set_rows(Self::ffb_rows(&st.cfg)),
            PAGE_HF8 => page.set_rows(Self::hf8_rows(&st.cfg)),
            PAGE_DEVICES => page.set_rows(Self::devices_rows(&devs)),
            _ => {}
        }
    }
}

impl MenuHandler for WheelMenu {
    fn open(&mut self, _g: &Game<'_>) -> Result<Page> {
        worker::ensure_started();
        let devs = worker::latest_devices();
        let st = self.state.borrow();
        Ok(Page::new(PAGE_MAIN, "Universal Wheel", Self::main_rows(&st, &devs)))
    }

    fn closed(&mut self, _g: &Game<'_>) {
        self.state.borrow_mut().learn = None;
    }

    fn tick(&mut self, g: &Game<'_>, menu: &mut Menu) {
        let now = g.now_ms();
        let devs = worker::latest_devices();

        let result = {
            let mut st = self.state.borrow_mut();
            st.learn.as_mut().map(|l| l.step(&devs, now))
        };
        if let Some(res) = result {
            match res {
                LearnResult::Pending => {}
                LearnResult::BoundAxis(role, bind) => {
                    let mut st = self.state.borrow_mut();
                    st.learn = None;
                    st.cfg.axes[role as usize] = Some(bind);
                    if role == AxisRole::Steering && !st.cfg.enabled {
                        st.cfg.enabled = true;
                    }
                    let cfg_copy = st.cfg.clone();
                    drop(st);
                    save_config(g, &cfg_copy);
                    worker::publish_config(&cfg_copy);
                    viper::log!(
                        "universal-wheel: bound axis {} -> {} {:02x}:{:02x} ({}) rest={} range={}..{} auto_inv={}",
                        role.key(),
                        bind.dev.encode(),
                        bind.page,
                        bind.usage,
                        hid::axis_name(bind.page, bind.usage),
                        bind.rest,
                        bind.cal_min,
                        bind.cal_max,
                        bind.auto_invert
                    );
                    let inv_note = if bind.auto_invert { " (auto-inverted)" } else { "" };
                    let _ = g.notify(&format!("Bound {}: {}{inv_note}", role.label(), bind.short_label()));
                    self.refresh_current_page(menu);
                    return;
                }
                LearnResult::BoundButton(role, bind) => {
                    let mut st = self.state.borrow_mut();
                    st.learn = None;
                    st.cfg.buttons[role as usize] = Some(bind);
                    if role.is_mt_role() {
                        st.cfg.mt_direct_bridge = true;
                        if !st.cfg.enabled {
                            st.cfg.enabled = true;
                        }
                    }
                    let cfg_copy = st.cfg.clone();
                    drop(st);
                    let saved = save_config(g, &cfg_copy);
                    worker::publish_config(&cfg_copy);
                    viper::log!(
                        "universal-wheel: bound btn {} -> {} btn={} (saved={saved})",
                        role.key(),
                        bind.dev.encode(),
                        bind.button
                    );
                    let _ = g.notify(&format!("Bound & saved {}: {}", role.label(), bind.short_label()));
                    self.refresh_current_page(menu);
                    return;
                }
                LearnResult::TimedOut => {
                    self.state.borrow_mut().learn = None;
                    let _ = g.notify("Binding timed out (no input detected).");
                    self.refresh_current_page(menu);
                    return;
                }
            }
        }

        let should_refresh = {
            let mut st = self.state.borrow_mut();
            if now.saturating_sub(st.last_refresh_ms) >= 150 {
                st.last_refresh_ms = now;
                true
            } else {
                false
            }
        };
        if should_refresh {
            let pid = menu.page().map(|p| p.id).unwrap_or(0);
            if matches!(pid, PAGE_MAIN | PAGE_AXES | PAGE_BUTTONS | PAGE_SHIFTER | PAGE_FFB | PAGE_HF8 | PAGE_DEVICES) {
                self.refresh_current_page(menu);
            }
        }
    }

    fn event(&mut self, g: &Game<'_>, menu: &mut Menu, event: Event) -> Result<()> {
        let now = g.now_ms();
        match event {
            Event::Selected { page, row } => match (page, row) {
                (PAGE_MAIN, 1) => {
                    worker::request_rescan();
                    let _ = g.notify("Rescanning USB wheels & pedals...");
                    self.refresh_current_page(menu);
                }
                (PAGE_MAIN, 2) => {
                    let st = self.state.borrow();
                    menu.push(Page::new(PAGE_AXES, "Bind Axes", Self::axes_rows(&st)));
                }
                (PAGE_MAIN, 3) => {
                    let st = self.state.borrow();
                    menu.push(Page::new(PAGE_BUTTONS, "Bind Buttons", Self::buttons_rows(&st)));
                }
                (PAGE_MAIN, 4) => {
                    {
                        let mut st = self.state.borrow_mut();
                        st.mt.probe_if_due(g, now, true);
                    }
                    let st = self.state.borrow();
                    menu.push(Page::new(PAGE_SHIFTER, "H-Pattern Shifter", Self::shifter_rows(&st)));
                }
                (PAGE_MAIN, 5) => {
                    let st = self.state.borrow();
                    menu.push(Page::new(PAGE_TUNING, "Tuning & Calib", Self::tuning_rows(&st.cfg)));
                }
                (PAGE_MAIN, 6) => {
                    let st = self.state.borrow();
                    menu.push(Page::new(PAGE_FFB, "Force Feedback", Self::ffb_rows(&st.cfg)));
                }
                (PAGE_MAIN, 7) => {
                    let st = self.state.borrow();
                    menu.push(Page::new(PAGE_HF8, "HF8 Pro / HFS", Self::hf8_rows(&st.cfg)));
                }
                (PAGE_MAIN, 8) => {
                    let devs = worker::latest_devices();
                    menu.push(Page::new(PAGE_DEVICES, "USB Devices", Self::devices_rows(&devs)));
                }
                (PAGE_MAIN, 9) => {
                    let cfg_copy = self.state.borrow().cfg.clone();
                    let (ax, gen, h) = cfg_copy.binding_counts();
                    let ok = save_config(g, &cfg_copy);
                    let msg = if ok {
                        format!("Saved {ax} axes, {gen} buttons & {h} H-gears!")
                    } else {
                        String::from("Save failed — check viper_universal_wheel.log")
                    };
                    let _ = g.notify(&msg);
                    self.refresh_current_page(menu);
                }
                (PAGE_AXES, r) if r < AxisRole::ALL.len() => {
                    let role = AxisRole::ALL[r];
                    let devs = worker::latest_devices();
                    let mut st = self.state.borrow_mut();
                    let already = matches!(
                        &st.learn,
                        Some(LearnSession { kind: LearnKind::Axis { role: cur, .. }, .. }) if *cur == role
                    );
                    if already {
                        st.learn = None;
                        drop(st);
                        let _ = g.notify("Axis binding cancelled.");
                    } else {
                        st.learn = Some(LearnSession::start_axis(role, &devs, now));
                        drop(st);
                        let _ = g.notify(role.prompt());
                    }
                    self.refresh_current_page(menu);
                }
                (PAGE_AXES, r) if r == AxisRole::ALL.len() => {
                    let cfg_copy = {
                        let mut st = self.state.borrow_mut();
                        st.learn = None;
                        st.cfg.axes = [None; 5];
                        st.cfg.clone()
                    };
                    save_config(g, &cfg_copy);
                    worker::publish_config(&cfg_copy);
                    let _ = g.notify("Cleared all axis bindings.");
                    self.refresh_current_page(menu);
                }
                (PAGE_BUTTONS, r) if r < ButtonRole::GENERAL.len() => {
                    let role = ButtonRole::GENERAL[r];
                    let devs = worker::latest_devices();
                    let mut st = self.state.borrow_mut();
                    let already = matches!(
                        &st.learn,
                        Some(LearnSession { kind: LearnKind::Button { role: cur, .. }, .. }) if *cur == role
                    );
                    if already {
                        st.learn = None;
                        drop(st);
                        let _ = g.notify("Button binding cancelled.");
                    } else {
                        st.learn = Some(LearnSession::start_button(role, &devs, now));
                        drop(st);
                        let _ = g.notify(&format!("Press a button for {}...", role.label()));
                    }
                    self.refresh_current_page(menu);
                }
                (PAGE_BUTTONS, r) if r == ButtonRole::GENERAL.len() => {
                    let cfg_copy = self.state.borrow().cfg.clone();
                    let (ax, gen, h) = cfg_copy.binding_counts();
                    let ok = save_config(g, &cfg_copy);
                    let msg = if ok {
                        format!("Saved {ax} axes, {gen} buttons & {h} H-gears!")
                    } else {
                        String::from("Save failed — check viper_universal_wheel.log")
                    };
                    let _ = g.notify(&msg);
                }
                (PAGE_BUTTONS, r) if r == ButtonRole::GENERAL.len() + 1 => {
                    let cfg_copy = {
                        let mut st = self.state.borrow_mut();
                        st.learn = None;
                        for role in ButtonRole::GENERAL {
                            st.cfg.buttons[role as usize] = None;
                        }
                        st.cfg.clone()
                    };
                    save_config(g, &cfg_copy);
                    worker::publish_config(&cfg_copy);
                    let _ = g.notify("Cleared wheel button bindings.");
                    self.refresh_current_page(menu);
                }
                (PAGE_SHIFTER, 1) => {
                    let status = {
                        let mut st = self.state.borrow_mut();
                        if st.cfg.mt_direct_bridge {
                            st.mt.probe_if_due(g, now, true);
                        }
                        mt_bridge::status_label(st.cfg.mt_direct_bridge)
                    };
                    let _ = g.notify(&format!("Manual Transmission Bridge: {status}"));
                    self.refresh_current_page(menu);
                }
                (PAGE_SHIFTER, r) if r >= 2 && r < 2 + ButtonRole::SHIFTER.len() => {
                    let role = ButtonRole::SHIFTER[r - 2];
                    let devs = worker::latest_devices();
                    let mut st = self.state.borrow_mut();
                    let already = matches!(
                        &st.learn,
                        Some(LearnSession { kind: LearnKind::Button { role: cur, .. }, .. }) if *cur == role
                    );
                    if already {
                        st.learn = None;
                        drop(st);
                        let _ = g.notify("H-shifter binding cancelled.");
                    } else {
                        st.learn = Some(LearnSession::start_button(role, &devs, now));
                        drop(st);
                        let _ = g.notify(&format!("Shift into {} gate now...", role.label()));
                    }
                    self.refresh_current_page(menu);
                }
                (PAGE_SHIFTER, r) if r == 2 + ButtonRole::SHIFTER.len() => {
                    let cfg_copy = self.state.borrow().cfg.clone();
                    let (ax, gen, h) = cfg_copy.binding_counts();
                    let ok = save_config(g, &cfg_copy);
                    let msg = if ok {
                        format!("Saved {ax} axes, {gen} buttons & {h} H-gears!")
                    } else {
                        String::from("Save failed — check viper_universal_wheel.log")
                    };
                    let _ = g.notify(&msg);
                }
                (PAGE_SHIFTER, r) if r == 3 + ButtonRole::SHIFTER.len() => {
                    let cfg_copy = {
                        let mut st = self.state.borrow_mut();
                        st.learn = None;
                        for role in ButtonRole::SHIFTER {
                            st.cfg.buttons[role as usize] = None;
                        }
                        st.cfg.clone()
                    };
                    save_config(g, &cfg_copy);
                    worker::publish_config(&cfg_copy);
                    let _ = g.notify("Cleared all H-shifter bindings.");
                    self.refresh_current_page(menu);
                }
                (PAGE_TUNING, r) => {
                    let mut note: Option<String> = None;
                    let cfg_copy = {
                        let mut st = self.state.borrow_mut();
                        match r {
                            0 => {
                                st.cfg.next_steer_lock();
                                let _ = STEER_LOCK_OPTIONS;
                            }
                            1 => {
                                st.cfg.steer_sens_pct = if st.cfg.steer_sens_pct >= 400 {
                                    50
                                } else {
                                    (st.cfg.steer_sens_pct + 25).min(400)
                                };
                            }
                            2 => {
                                st.cfg.steer_deadzone_pct = (st.cfg.steer_deadzone_pct + 1) % 16;
                            }
                            3 => {
                                st.cfg.steer_linearity_tenths = if st.cfg.steer_linearity_tenths >= 25 {
                                    10
                                } else {
                                    st.cfg.steer_linearity_tenths + 1
                                };
                            }
                            6 => {
                                st.cfg.throttle_deadzone_pct = (st.cfg.throttle_deadzone_pct + 2) % 22;
                                if st.cfg.throttle_deadzone_pct > 20 {
                                    st.cfg.throttle_deadzone_pct = 0;
                                }
                            }
                            7 => {
                                st.cfg.throttle_linearity_pct = if st.cfg.throttle_linearity_pct >= 250 {
                                    50
                                } else {
                                    (st.cfg.throttle_linearity_pct + 10).min(250)
                                };
                            }
                            9 => {
                                st.cfg.brake_deadzone_pct = (st.cfg.brake_deadzone_pct + 2) % 22;
                                if st.cfg.brake_deadzone_pct > 20 {
                                    st.cfg.brake_deadzone_pct = 0;
                                }
                            }
                            10 => {
                                st.cfg.brake_linearity_pct = if st.cfg.brake_linearity_pct >= 250 {
                                    50
                                } else {
                                    (st.cfg.brake_linearity_pct + 10).min(250)
                                };
                            }
                            12 => {
                                st.cfg.clutch_deadzone_pct = (st.cfg.clutch_deadzone_pct + 2) % 22;
                                if st.cfg.clutch_deadzone_pct > 20 {
                                    st.cfg.clutch_deadzone_pct = 0;
                                }
                            }
                            13 => {
                                st.cfg.clutch_linearity_pct = if st.cfg.clutch_linearity_pct >= 250 {
                                    50
                                } else {
                                    (st.cfg.clutch_linearity_pct + 10).min(250)
                                };
                            }
                            17 => {
                                st.cfg.mt_shift_preset = st.cfg.mt_shift_preset.next();
                            }
                            18 => {
                                st.cfg.nitro_strength_pct = if st.cfg.nitro_strength_pct >= 200 {
                                    25
                                } else {
                                    (st.cfg.nitro_strength_pct + 25).min(200)
                                };
                            }
                            19 => {
                                st.cfg.ffb_impact_pct = if st.cfg.ffb_impact_pct >= 200 {
                                    0
                                } else {
                                    (st.cfg.ffb_impact_pct + 20).min(200)
                                };
                            }
                            20 => {
                                let devs = worker::latest_devices();
                                let n = st.cfg.recalibrate_resting_centers(&devs);
                                for line in st.cfg.diagnostic_lines() {
                                    viper::log!("{line}");
                                }
                                note = Some(format!("Recalibrated {n} resting axis center(s)."));
                            }
                            _ => {}
                        }
                        st.cfg.clone()
                    };
                    save_config(g, &cfg_copy);
                    worker::publish_config(&cfg_copy);
                    if let Some(msg) = note {
                        let _ = g.notify(&msg);
                    }
                    self.refresh_current_page(menu);
                }
                (PAGE_FFB, r) => {
                    let mut note: Option<String> = None;
                    let mut should_save = false;
                    let cfg_copy = {
                        let mut st = self.state.borrow_mut();
                        let step10 = |v: u8| if v >= 100 { 0 } else { (v + 10).min(100) };
                        let step20_boost = |v: u16| if v >= 200 { 0 } else { (v + 20).min(200) };
                        match r {
                            1 => {
                                ffb::request_rescan();
                                note = Some(String::from("Rescanning DirectInput8 FFB devices..."));
                            }
                            2 => {
                                st.cfg.ffb_strength_pct = step10(st.cfg.ffb_strength_pct);
                                should_save = true;
                            }
                            3 => {
                                st.cfg.ffb_centering_pct = step10(st.cfg.ffb_centering_pct);
                                should_save = true;
                            }
                            4 => {
                                st.cfg.ffb_center_boost_pct = step20_boost(st.cfg.ffb_center_boost_pct);
                                should_save = true;
                            }
                            5 => {
                                st.cfg.ffb_rumble_pct = step10(st.cfg.ffb_rumble_pct);
                                should_save = true;
                            }
                            6 => {
                                st.cfg.ffb_impact_pct = step20_boost(st.cfg.ffb_impact_pct);
                                should_save = true;
                            }
                            7 => {
                                st.cfg.ffb_engine_pct = step10(st.cfg.ffb_engine_pct);
                                should_save = true;
                            }
                            8 => {
                                st.cfg.ffb_rpm_vib_pct = step10(st.cfg.ffb_rpm_vib_pct);
                                should_save = true;
                            }
                            10 => {
                                st.cfg.ffb_shift_pct = step10(st.cfg.ffb_shift_pct);
                                should_save = true;
                            }
                            12 => {
                                if !st.cfg.ffb_enabled {
                                    note = Some(String::from("Enable Force Feedback first to run Test FFB Pulse."));
                                } else {
                                    ffb::request_test_pulse();
                                    note = Some(format!("Sending FFB test pulse ({})", ffb::status_text()));
                                }
                            }
                            _ => {}
                        }
                        st.cfg.clone()
                    };
                    if should_save {
                        save_config(g, &cfg_copy);
                        worker::publish_config(&cfg_copy);
                    }
                    if let Some(msg) = note {
                        let _ = g.notify(&msg);
                    }
                    self.refresh_current_page(menu);
                }
                (PAGE_HF8, r) => {
                    let mut note: Option<String> = None;
                    let mut should_save = false;
                    let cfg_copy = {
                        let mut st = self.state.borrow_mut();
                        match r {
                            1 => {
                                note = Some(format!(
                                    "HF8 UDP: {}",
                                    udp_telemetry::status_summary(
                                        st.cfg.hf8_udp_enabled,
                                        st.cfg.hf8_udp_ip,
                                        st.cfg.hf8_udp_port,
                                    )
                                ));
                            }
                            2 => {
                                let presets = udp_telemetry::UDP_PORT_PRESETS;
                                let idx = presets
                                    .iter()
                                    .position(|&p| p == st.cfg.hf8_udp_port)
                                    .map(|i| (i + 1) % presets.len())
                                    .unwrap_or(0);
                                st.cfg.hf8_udp_port = presets[idx];
                                should_save = true;
                            }
                            3 => {
                                st.cfg.hf8_udp_intensity_pct = if st.cfg.hf8_udp_intensity_pct >= 200 {
                                    25
                                } else {
                                    (st.cfg.hf8_udp_intensity_pct + 25).min(200)
                                };
                                should_save = true;
                            }
                            4 => {
                                udp_telemetry::request_test_pulse();
                                note = Some(format!(
                                    "Sending 1.2 s HF8 Pro test telemetry burst to {}:{}...",
                                    udp_telemetry::format_ipv4(st.cfg.hf8_udp_ip),
                                    st.cfg.hf8_udp_port
                                ));
                            }
                            _ => {}
                        }
                        st.cfg.clone()
                    };
                    if should_save {
                        save_config(g, &cfg_copy);
                        worker::publish_config(&cfg_copy);
                    }
                    if let Some(msg) = note {
                        let _ = g.notify(&msg);
                    }
                    self.refresh_current_page(menu);
                }
                (PAGE_DEVICES, r) => {
                    let total = menu.page().map(|p| p.rows.len()).unwrap_or(0);
                    if total >= 2 && r == total - 2 {
                        worker::request_rescan();
                        let _ = g.notify("Rescanning USB wheels & pedals...");
                        self.refresh_current_page(menu);
                    } else if total >= 1 && r == total - 1 {
                        let devs = worker::latest_devices();
                        let hid_raw = worker::latest_hid_raw();
                        let scan = hid::scan();
                        let (cfg_lines, ffb_line) = {
                            let st = self.state.borrow();
                            (st.cfg.diagnostic_lines(), ffb::diagnostic_line(&st.cfg))
                        };
                        for line in devices::format_diagnostic_snapshot(&devs, &hid_raw, &scan) {
                            viper::log!("{line}");
                        }
                        for line in cfg_lines {
                            viper::log!("{line}");
                        }
                        viper::log!("{ffb_line}");
                        let _ = g.notify(&format!("Logged {} USB device(s) to viper_universal_wheel.log", devs.len()));
                    }
                }
                _ => {}
            },
            Event::Toggled { page, row, on } => {
                let cfg_copy = {
                    let mut st = self.state.borrow_mut();
                    match (page, row) {
                        (PAGE_MAIN, 0) => st.cfg.enabled = on,
                        (PAGE_SHIFTER, 0) => {
                            st.cfg.mt_direct_bridge = on;
                            st.mt.request_reprobe();
                        }
                        (PAGE_TUNING, 4) => st.cfg.steer_invert = on,
                        (PAGE_TUNING, 5) => st.cfg.throttle_invert = on,
                        (PAGE_TUNING, 8) => st.cfg.brake_invert = on,
                        (PAGE_TUNING, 11) => st.cfg.clutch_invert = on,
                        (PAGE_TUNING, 14) => st.cfg.combined_pedals = on,
                        (PAGE_TUNING, 15) => st.cfg.brake_to_reverse = on,
                        (PAGE_TUNING, 16) => {
                            st.cfg.mt_direct_bridge = on;
                            st.mt.request_reprobe();
                        }
                        (PAGE_FFB, 0) => st.cfg.ffb_enabled = on,
                        (PAGE_FFB, 9) => st.cfg.ffb_shift_enabled = on,
                        (PAGE_FFB, 11) => st.cfg.ffb_invert = on,
                        (PAGE_HF8, 0) => {
                            st.cfg.hf8_udp_enabled = on;
                            if !on {
                                udp_telemetry::shutdown();
                            }
                        }
                        _ => {}
                    }
                    st.cfg.clone()
                };
                save_config(g, &cfg_copy);
                worker::publish_config(&cfg_copy);
                self.refresh_current_page(menu);
            }
            _ => {}
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn menu_titles_and_rows_are_ascii_and_fit_cleanly() {
        let titles = [
            "Universal Wheel",
            "Bind Axes",
            "Bind Buttons",
            "H-Pattern Shifter",
            "Tuning & Calib",
            "Force Feedback",
            "HF8 Pro / HFS",
            "USB Devices",
        ];
        for t in titles {
            assert!(t.is_ascii(), "title must be ASCII: {t}");
            assert!(t.len() <= 24, "title too long for Scaleform box: {t}");
        }
        let st = WheelState::new(Config::default());
        for rows in [
            WheelMenu::main_rows(&st, &[]),
            WheelMenu::axes_rows(&st),
            WheelMenu::buttons_rows(&st),
            WheelMenu::shifter_rows(&st),
            WheelMenu::tuning_rows(&st.cfg),
            WheelMenu::ffb_rows(&st.cfg),
            WheelMenu::hf8_rows(&st.cfg),
            WheelMenu::devices_rows(&[]),
        ] {
            assert!(!rows.is_empty());
            for row in rows {
                assert!(row.label.is_ascii(), "non-ASCII row label: {}", row.label);
                assert!(row.label.len() <= 34, "row label too long: {}", row.label);
            }
        }
    }
}
