//! Universal Wheel & Pedals (`viper_universal_wheel`) — multi-device USB steering wheel,
//! mixed-brand pedal, shifter, and handbrake support for GTA VI (VIper).

#![no_std]
extern crate alloc;

mod devices;
mod hid;
mod inject;
mod mapping;
mod menu;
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

const MOD_VERSION: &str = "0.1.0";
const TICK_MS: u64 = 80;

fn load_config(g: &Game<'_>, m_settings: &[(String, String)]) -> Config {
    let mut cfg = Config::default();
    let pairs = g.store().with_prefix("wheel.");
    cfg.apply_kv(|k| pairs.iter().find(|(pk, _)| pk == k).map(|(_, v)| v.as_str()));
    // Apply `[mod]` TOML overrides from the VIper Launcher HTML settings UI (`mods/viper_universal_wheel.toml`).
    cfg.apply_kv(|k| m_settings.iter().find(|(pk, _)| pk == k).map(|(_, v)| v.as_str()));
    cfg
}

pub(crate) fn save_config(g: &Game<'_>, cfg: &Config) {
    let store = g.store();
    for (k, v) in cfg.to_kv() {
        let _ = store.set(&k, &v);
    }
    let _ = store.save();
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
    ];
    let mut out = Vec::new();
    for k in keys {
        if let Some(v) = m.setting(k) {
            out.push((String::from(k), String::from(v)));
        }
    }
    out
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
                    if let (Ok(vel), Ok([_, fwd, _])) = (veh.velocity(), veh.basis()) {
                        fwd_speed = vel.x * fwd.x + vel.y * fwd.y + vel.z * fwd.z;
                    }
                }
            }
        }
    }

    if active_driving {
        inject::resolve_all_states();
        let (axes_ok, pad_ok) = inject::installed();
        worker::set_driving_state(true, fwd_speed);
        inject::set_active(axes_ok, pad_ok);
    } else {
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
        viper::log!(
            "universal-wheel: v{MOD_VERSION} started (enabled={}, bindings={}, hooks: {hooks_note})",
            cfg.enabled,
            cfg.has_any_binding()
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
        Ok(())
    });

    m.on_unload(|_g| {
        viper::log!("universal-wheel: unloading — stopping USB reader and restoring hooks");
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
    use core::sync::atomic::{AtomicU64, Ordering};

    static LAST_LOG_MS: AtomicU64 = AtomicU64::new(0);

    pub fn seed_synthetic(state: &Rc<RefCell<WheelState>>, g: &Game<'_>) {
        let devs = alloc::vec![
            InputDevice {
                key: DeviceKey { vid: 0x346E, pid: 0x0004, occ: 0 },
                name: String::from("MOZA R9 Base"),
                backend: Backend::Hid,
                tag: String::from("vid_346e&pid_0004"),
                axes: alloc::vec![AxisSample {
                    page: hid::PAGE_GENERIC,
                    usage: 0x30,
                    name: String::from("X"),
                    raw: 16384, // Right turn
                    min: -32768,
                    max: 32767,
                    seen: true,
                }],
                button_count: 16,
                pressed: alloc::vec![],
                live: true,
                reports: 1,
                note: String::from("synthetic"),
            },
            InputDevice {
                key: DeviceKey { vid: 0x0EB7, pid: 0x183B, occ: 0 },
                name: String::from("Fanatec ClubSport Pedals V3"),
                backend: Backend::Hid,
                tag: String::from("vid_0eb7&pid_183b"),
                axes: alloc::vec![
                    // Inverted gas pedal pressed ~80%
                    AxisSample {
                        page: hid::PAGE_GENERIC,
                        usage: 0x31,
                        name: String::from("Y"),
                        raw: 13107,
                        min: 0,
                        max: 65535,
                        seen: true,
                    },
                    // Brake at rest
                    AxisSample {
                        page: hid::PAGE_GENERIC,
                        usage: 0x32,
                        name: String::from("Z"),
                        raw: 4200,
                        min: 0,
                        max: 65535,
                        seen: true,
                    },
                ],
                button_count: 0,
                pressed: alloc::vec![],
                live: true,
                reports: 1,
                note: String::from("synthetic"),
            },
        ];
        worker::set_synthetic_devices(devs);
        let mut st = state.borrow_mut();
        st.cfg.enabled = true;
        st.cfg.axes[AxisRole::Steering as usize] = Some(AxisBind {
            dev: DeviceKey { vid: 0x346E, pid: 0x0004, occ: 0 },
            page: 0x01,
            usage: 0x30,
            rest: 0,
            cal_min: -32768,
            cal_max: 32767,
            auto_invert: false,
        });
        st.cfg.axes[AxisRole::Throttle as usize] = Some(AxisBind {
            dev: DeviceKey { vid: 0x0EB7, pid: 0x183B, occ: 0 },
            page: 0x01,
            usage: 0x31,
            rest: 65535,
            cal_min: 0,
            cal_max: 65535,
            auto_invert: true,
        });
        st.cfg.axes[AxisRole::Brake as usize] = Some(AxisBind {
            dev: DeviceKey { vid: 0x0EB7, pid: 0x183B, occ: 0 },
            page: 0x01,
            usage: 0x32,
            rest: 4200,
            cal_min: 4200,
            cal_max: 65535,
            auto_invert: false,
        });
        st.cfg.buttons[ButtonRole::Horn as usize] = Some(ButtonBind {
            dev: DeviceKey { vid: 0x346E, pid: 0x0004, occ: 0 },
            button: 1,
        });
        let cfg_copy = st.cfg.clone();
        drop(st);
        worker::publish_config(&cfg_copy);
        let _ = g;
        viper::log!("universal-wheel: test-hook synthetic Moza + Fanatec active");
    }

    pub fn tick_log(g: &Game<'_>) {
        let now = g.now_ms();
        let prev = LAST_LOG_MS.load(Ordering::Relaxed);
        if now.saturating_sub(prev) < 1000 {
            return;
        }
        LAST_LOG_MS.store(now, Ordering::Relaxed);
        let (hs, hp) = inject::take_hit_counts();
        let out = worker::latest_outputs();
        viper::log!(
            "universal-wheel: test diag polls={} hits(steer={},pedal={}) out=(s={:?},t={:?},b={:?})",
            worker::poll_count(),
            hs,
            hp,
            out.steer,
            out.throttle,
            out.brake
        );
    }
}
