//! Unified multi-device USB input snapshot combining raw HID (`hid.dll`) and fallback `winmm`
//! (`joyGetPosEx`) simultaneously, deduplicated by `(vid, pid)` so mixed-brand setups (e.g.
//! Moza wheelbase + Fanatec USB pedals + USB handbrake/shifter) each get a clean, stable ID.

#![cfg_attr(not(test), allow(dead_code))]

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;

use crate::{hid, winmm};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Backend {
    Hid,
    Winmm,
}

impl Backend {
    pub fn tag(self) -> &'static str {
        match self {
            Backend::Hid => "HID",
            Backend::Winmm => "winmm",
        }
    }
}

/// Stable persistent identifier for one connected USB device (`vid:pid:occ`, e.g. `346e:0004:0`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct DeviceKey {
    pub vid: u16,
    pub pid: u16,
    /// Occurrence index (0, 1, ...) among devices sharing the same `vid:pid`.
    pub occ: u8,
}

impl DeviceKey {
    pub fn encode(self) -> String {
        format!("{:04x}:{:04x}:{}", self.vid, self.pid, self.occ)
    }

    pub fn parse(s: &str) -> Option<Self> {
        let mut it = s.trim().split(':');
        let vid = u16::from_str_radix(it.next()?, 16).ok()?;
        let pid = u16::from_str_radix(it.next()?, 16).ok()?;
        let occ = it.next().and_then(|v| v.parse::<u8>().ok()).unwrap_or(0);
        Some(Self { vid, pid, occ })
    }

    pub fn vid_pid_hex(self) -> String {
        format!("{:04x}:{:04x}", self.vid, self.pid)
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct AxisSample {
    pub page: u16,
    pub usage: u16,
    pub name: String,
    pub raw: i32,
    pub min: i32,
    pub max: i32,
    pub seen: bool,
    pub travel: Option<(i32, i32)>,
}

impl AxisSample {
    /// Normalized `0.0..=1.0` across `min..=max`.
    pub fn unit(&self) -> f32 {
        hid::unit_f32(self.raw, self.min, self.max)
    }

    pub fn percent(&self) -> i32 {
        hid::norm(self.raw, self.min, self.max) / 10
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct InputDevice {
    pub key: DeviceKey,
    pub name: String,
    pub backend: Backend,
    pub tag: String,
    pub axes: Vec<AxisSample>,
    pub button_count: u32,
    /// Pressed buttons (1-based).
    pub pressed: Vec<u32>,
    pub live: bool,
    pub reports: u32,
    pub note: String,
}

impl InputDevice {
    pub fn short_name(&self) -> String {
        let trimmed = self.name.trim();
        let base = if !trimmed.is_empty() && !trimmed.eq_ignore_ascii_case("Microsoft PC-joystick driver") {
            trimmed
        } else if let Some(brand) = hid::vendor_hint(self.key.vid) {
            brand
        } else {
            return format!("USB {:04x}:{:04x}", self.key.vid, self.key.pid);
        };
        let mut s = String::new();
        for ch in base.chars().take(18) {
            s.push(ch);
        }
        s
    }

    pub fn axis(&self, page: u16, usage: u16) -> Option<&AxisSample> {
        self.axes.iter().find(|a| a.page == page && a.usage == usage)
    }

    pub fn button_down(&self, btn: u32) -> bool {
        btn > 0 && self.pressed.contains(&btn)
    }
}

/// Merges open HID devices and `winmm` readings into one deduplicated multi-device list.
///
/// HID is preferred whenever a device is open & readable via HID (full 16-bit + UsagePage 0x02 +
/// >6 axes + >32 buttons). Any `winmm` device whose `(vid, pid)` is NOT already live via HID is
/// appended automatically as a fallback.
pub fn merge_devices(hid_devs: &[hid::Device], winmm_devs: &[winmm::Reading]) -> Vec<InputDevice> {
    let mut out = Vec::new();
    let mut counts: Vec<((u16, u16), u8)> = Vec::new();
    let mut next_occ = |vid: u16, pid: u16| -> u8 {
        if let Some(entry) = counts.iter_mut().find(|(vp, _)| *vp == (vid, pid)) {
            let v = entry.1;
            entry.1 = entry.1.saturating_add(1);
            v
        } else {
            counts.push(((vid, pid), 1));
            0
        }
    };

    let mut hid_live_vp: Vec<(u16, u16)> = Vec::new();
    for d in hid_devs {
        if matches!(d.mode, hid::ReadMode::Gone) {
            continue;
        }
        // Keep readable HID devices (Reports / Polled) — skip pure CapsOnly if winmm can read it.
        let hid_readable = matches!(d.mode, hid::ReadMode::Reports | hid::ReadMode::Polled);
        if !hid_readable {
            continue;
        }
        if (d.vid, d.pid) != (0, 0) {
            hid_live_vp.push((d.vid, d.pid));
        }
        let occ = next_occ(d.vid, d.pid);
        let axes = d
            .state
            .axes
            .iter()
            .map(|a| AxisSample {
                page: a.page,
                usage: a.usage,
                name: a.name(),
                raw: a.value,
                min: a.min,
                max: a.max,
                seen: a.seen,
                travel: a.travel,
            })
            .collect();
        out.push(InputDevice {
            key: DeviceKey { vid: d.vid, pid: d.pid, occ },
            name: d.label(),
            backend: Backend::Hid,
            tag: d.tag.clone(),
            axes,
            button_count: d.state.button_count(),
            pressed: d.state.pressed(),
            live: d.live(),
            reports: d.state.reports,
            note: d.note.clone(),
        });
    }

    for w in winmm_devs {
        if w.unmapped() {
            continue;
        }
        if (w.vid, w.pid) != (0, 0) && hid_live_vp.contains(&(w.vid, w.pid)) {
            continue;
        }
        let occ = next_occ(w.vid, w.pid);
        let n = (w.num_axes as usize).min(6);
        let mut axes = Vec::with_capacity(n);
        for i in 0..n {
            let (lo, hi) = w.ranges[i];
            axes.push(AxisSample {
                page: hid::PAGE_GENERIC,
                usage: winmm::AXIS_USAGES[i],
                name: String::from(winmm::AXIS_NAMES[i]),
                raw: w.raw_axes[i] as i32,
                min: lo as i32,
                max: hi as i32,
                seen: true,
                travel: None,
            });
        }
        let pressed: Vec<u32> = (0..32)
            .filter(|b| w.buttons & (1u32 << b) != 0)
            .map(|b| b + 1)
            .collect();
        let name = if !w.name.trim().is_empty() && !w.name.trim().eq_ignore_ascii_case("Microsoft PC-joystick driver") {
            String::from(w.name.trim())
        } else if let Some(brand) = hid::vendor_hint(w.vid) {
            format!("{brand} {:04x}:{:04x}", w.vid, w.pid)
        } else {
            format!("Joystick {} ({:04x}:{:04x})", w.index, w.vid, w.pid)
        };
        out.push(InputDevice {
            key: DeviceKey { vid: w.vid, pid: w.pid, occ },
            name,
            backend: Backend::Winmm,
            tag: format!("winmm:{}", w.index),
            axes,
            button_count: w.num_buttons,
            pressed,
            live: true,
            reports: 1,
            note: String::from("winmm fallback"),
        });
    }

    out
}

/// Finds a device by exact `DeviceKey`, falling back to same `(vid, pid)` if USB enumeration order
/// shifted across restarts.
pub fn find_device<'a>(devs: &'a [InputDevice], key: DeviceKey) -> Option<&'a InputDevice> {
    devs.iter()
        .find(|d| d.key == key)
        .or_else(|| {
            if (key.vid, key.pid) != (0, 0) {
                devs.iter().find(|d| d.key.vid == key.vid && d.key.pid == key.pid)
            } else {
                None
            }
        })
}

/// Concise status summary for the main menu row, e.g. `"2 USB (Moza + Fanatec)"`.
pub fn summary_line(devs: &[InputDevice]) -> String {
    if devs.is_empty() {
        return String::from("None detected");
    }
    let names: Vec<String> = devs.iter().take(2).map(InputDevice::short_name).collect();
    if devs.len() == 1 {
        format!("1 USB ({})", names[0])
    } else if devs.len() == 2 {
        format!("2 USB ({} + {})", names[0], names[1])
    } else {
        format!("{} USB ({} + {} +..)", devs.len(), names[0], names[1])
    }
}

/// Formats a complete diagnostic snapshot of every detected HID interface, open device, and raw
/// axis value for `viper_universal_wheel.log`.
pub fn format_diagnostic_snapshot(devs: &[InputDevice], hid_raw: &[hid::Device], scan: &[hid::Iface]) -> Vec<String> {
    let mut lines = Vec::new();
    lines.push(format!(
        "=== Universal Wheel & Pedals Device Snapshot: {} active device(s), {} HID interfaces scanned ===",
        devs.len(),
        scan.len()
    ));
    for (idx, d) in devs.iter().enumerate() {
        lines.push(format!(
            "  [{idx}] {} | key={} | backend={} | tag={} | axes={} btns={} reports={} live={} | pressed={:?}",
            d.name,
            d.key.encode(),
            d.backend.tag(),
            d.tag,
            d.axes.len(),
            d.button_count,
            d.reports,
            d.live,
            d.pressed
        ));
        for a in &d.axes {
            let tr = match a.travel {
                Some((lo, hi)) => format!(" travel={lo}..{hi}"),
                None => String::new(),
            };
            lines.push(format!(
                "      axis {:02x}:{:02x} ({}) raw={} range={}..{} unit={:.3} seen={}{tr}",
                a.page,
                a.usage,
                a.name,
                a.raw,
                a.min,
                a.max,
                a.unit(),
                a.seen
            ));
        }
    }
    for d in hid_raw {
        let err_s = match d.state.last_error {
            Some(e) => format!(" err=0x{e:08x}"),
            None => String::new(),
        };
        lines.push(format!(
            "  HID raw {:04x}:{:04x} '{}' mode={} reports={}{err_s} last=[{}]",
            d.vid,
            d.pid,
            d.label(),
            d.mode.name(),
            d.state.reports,
            hid::hex(&d.last_report)
        ));
        for c in hid::caps_lines(&d.caps) {
            lines.push(format!("    {c}"));
        }
    }
    for iface in scan {
        lines.push(format!("  scan: {}", iface.line()));
    }
    lines
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn merges_moza_hid_and_fanatec_hid_and_dedups_winmm() {
        let mut moza = hid::Device {
            name: String::from("MOZA R9 Base"),
            vid: 0x346E,
            pid: 0x0004,
            mode: hid::ReadMode::Reports,
            ..Default::default()
        };
        moza.state.reports = 5;
        moza.state.axes.push(hid::Axis {
            page: hid::PAGE_GENERIC,
            usage: 0x30,
            min: -32768,
            max: 32767,
            value: 0,
            seen: true,
            ..Default::default()
        });

        let mut fanatec = hid::Device {
            name: String::from("ClubSport Pedals V3"),
            vid: 0x0EB7,
            pid: 0x183B,
            mode: hid::ReadMode::Reports,
            ..Default::default()
        };
        fanatec.state.reports = 3;
        fanatec.state.axes.push(hid::Axis {
            page: hid::PAGE_GENERIC,
            usage: 0x30,
            min: 0,
            max: 65535,
            value: 65535,
            seen: true,
            ..Default::default()
        });

        // Duplicate winmm entry for Moza + unique legacy winmm handbrake
        let winmm_list = alloc::vec![
            winmm::Reading {
                index: 0,
                name: String::from("MOZA R9 Base"),
                vid: 0x346E,
                pid: 0x0004,
                num_axes: 1,
                num_buttons: 16,
                ..Default::default()
            },
            winmm::Reading {
                index: 1,
                name: String::from("USB Handbrake"),
                vid: 0x1209,
                pid: 0x9999,
                num_axes: 1,
                num_buttons: 0,
                raw_axes: [32768, 0, 0, 0, 0, 0],
                ranges: [(0, 65535); 6],
                ..Default::default()
            },
        ];

        let merged = merge_devices(&[moza, fanatec], &winmm_list);
        assert_eq!(merged.len(), 3);
        assert_eq!(merged[0].key.encode(), "346e:0004:0");
        assert_eq!(merged[0].backend, Backend::Hid);
        assert_eq!(merged[1].key.encode(), "0eb7:183b:0");
        assert_eq!(merged[1].backend, Backend::Hid);
        assert_eq!(merged[2].key.encode(), "1209:9999:0");
        assert_eq!(merged[2].backend, Backend::Winmm);
        assert!(summary_line(&merged).contains("3 USB"));
    }

    #[test]
    fn device_key_round_trips_and_falls_back_on_vid_pid() {
        let k = DeviceKey::parse("346e:0004:1").unwrap();
        assert_eq!(k, DeviceKey { vid: 0x346E, pid: 0x0004, occ: 1 });
        assert_eq!(k.encode(), "346e:0004:1");
        let dev = InputDevice {
            key: DeviceKey { vid: 0x346E, pid: 0x0004, occ: 0 },
            name: String::from("MOZA"),
            backend: Backend::Hid,
            tag: String::new(),
            axes: Vec::new(),
            button_count: 0,
            pressed: Vec::new(),
            live: true,
            reports: 1,
            note: String::new(),
        };
        assert!(find_device(&[dev], k).is_some());
    }

    #[test]
    fn diagnostic_snapshot_formats_vid_pid_and_raw_ranges() {
        let dev = InputDevice {
            key: DeviceKey { vid: 0x346E, pid: 0x0004, occ: 0 },
            name: String::from("MOZA R9 Base"),
            backend: Backend::Hid,
            tag: String::from("vid_346e&pid_0004"),
            axes: alloc::vec![AxisSample {
                page: hid::PAGE_SIMULATION,
                usage: hid::USAGE_SIM_STEERING,
                name: String::from("Steering"),
                raw: 1024,
                min: -32768,
                max: 32767,
                seen: true,
                travel: Some((-1024, 1024)),
            }],
            button_count: 16,
            pressed: alloc::vec![2],
            live: true,
            reports: 7,
            note: String::new(),
        };
        let lines = format_diagnostic_snapshot(&[dev], &[], &[]);
        let joined = lines.join("\n");
        assert!(joined.contains("346e:0004:0"));
        assert!(joined.contains("Steering"));
        assert!(joined.contains("raw=1024"));
    }
}
