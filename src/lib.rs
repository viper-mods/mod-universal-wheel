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

const MOD_VERSION: &str = "0.1.4";
const TICK_MS: u64 = 80;
const MT_TICK_MS: u64 = 16;

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
static WAS_DRIVING: AtomicBool = AtomicBool::new(false);
static DRIVE_LOG_COUNT: AtomicU32 = AtomicU32::new(0);
static LAST_DRIVE_LOG_MS: AtomicU64 = AtomicU64::new(0);

fn load_config(g: &Game<'_>, m_settings: &[(String, String)]) -> Config {
    let store = g.store();
    let pairs = store.with_prefix("wheel.");
    let (cfg, snaps) = Config::load_merged(&pairs, m_settings);
    // Persist updated Launcher TOML snapshot baseline (and any migrated config) so future launches
    // only apply keys the player actually edits in the Launcher UI — never wiping in-game bindings!
    let mut dirty = false;
    for (k, v) in snaps {
        if pairs.iter().find(|(pk, _)| *pk == k).map(|(_, pv)| pv.as_str()) != Some(v.as_str()) {
            let _ = store.set(&k, &v);
            dirty = true;
        }
    }
    if dirty {
        if let Err(e) = store.save() {
            viper::log!("universal-wheel: failed to save config snapshot: {e}");
        }
    }
    cfg
}

pub(crate) fn save_config(g: &Game<'_>, cfg: &Config) -> bool {
    let store = g.store();
    for (k, v) in cfg.to_kv() {
        if let Err(e) = store.set(&k, &v) {
            viper::log!("universal-wheel: store.set({k}) failed: {e}");
        }
    }
    match store.save() {
        Ok(()) => true,
        Err(e) => {
            viper::log!("universal-wheel: failed to save bindings/settings to store.txt: {e}");
            false
        }
    }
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
        "throttle_invert",
        "brake_deadzone_pct",
        "brake_invert",
        "clutch_deadzone_pct",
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
        "ffb_rumble_pct",
        "ffb_impact_pct",
        "ffb_invert",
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
    let (enabled, has_bind, direct_bridge, has_clutch, has_h) = {
        let st = state.borrow();
        (
            st.cfg.enabled,
            st.cfg.has_any_binding(),
            st.cfg.mt_direct_bridge,
            st.cfg.axes[crate::mapping::AxisRole::Clutch as usize].is_some(),
            st.cfg.has_any_h_shifter_binding(),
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
    let mut lat_speed = 0.0f32;
    let mut vert_speed = 0.0f32;
    let mut speed_ms = 0.0f32;
    let mut active_vtype = 0u8;
    let mut active_veh_addr = 0usize;
    let mut up_z = 1.0f32;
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
                    active_veh_addr = addr;
                    if let (Ok(vel), Ok([right, fwd, up])) = (veh.velocity(), veh.basis()) {
                        fwd_speed = vel.x * fwd.x + vel.y * fwd.y + vel.z * fwd.z;
                        lat_speed = vel.x * right.x + vel.y * right.y + vel.z * right.z;
                        vert_speed = vel.z;
                        up_z = up.z;
                        let s2 = vel.x * vel.x + vel.y * vel.y + vel.z * vel.z;
                        speed_ms = if s2 > 0.0 {
                            let mut x = f32::from_bits((s2.to_bits() >> 1) + 0x1fc0_0000);
                            for _ in 0..4 {
                                x = 0.5 * (x + s2 / x);
                            }
                            x
                        } else {
                            0.0
                        };
                    }
                }
            }
        }
    }

    if active_driving {
        inject::resolve_all_states();
        let (axes_ok, pad_ok) = inject::installed();
        let telem = {
            let mut st = state.borrow_mut();
            let same_veh = st.prev_veh_addr == active_veh_addr && active_veh_addr != 0;
            let (dv_fwd, dv_lat, dv_vert) = if same_veh {
                (fwd_speed - st.prev_fwd, lat_speed - st.prev_lat, vert_speed - st.prev_vert)
            } else {
                (0.0, 0.0, 0.0)
            };
            st.prev_veh_addr = active_veh_addr;
            st.prev_fwd = fwd_speed;
            st.prev_lat = lat_speed;
            st.prev_vert = vert_speed;
            st.telem_seq = st.telem_seq.wrapping_add(1);
            ffb::Telemetry {
                driving: true,
                is_boat: matches!(active_vtype, 2 | 13),
                speed_ms,
                fwd_speed_ms: fwd_speed,
                lat_speed_ms: lat_speed,
                vert_speed_ms: vert_speed,
                dv_fwd,
                dv_lat,
                dv_vert,
                airborne: vert_speed.abs() > 3.5 || up_z < 0.35,
                seq: st.telem_seq,
            }
        };
        worker::set_telemetry(telem);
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
        state.borrow_mut().prev_veh_addr = 0;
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
