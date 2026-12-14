# Universal Wheel & Pedals

Universal USB steering wheel, mixed-brand separate pedal, shifter, and handbrake support for GTA VI ([VIper](https://github.com/viper-community/viper)).

Designed for both single-USB wheels and mixed-brand multi-USB sim racing rigs — such as a **Moza wheelbase** paired with **Fanatec USB pedals** (CSL / ClubSport V3 / Elite), plus Logitech, Thrustmaster, Simagic, Heusinkveld, Simucube, and any HID or `winmm` controller — across **Vodka**, **LARP**, **Darner**, and **VIctory**.

## Features

- **Multi-Device Simultaneous USB Input**: Reads all connected USB HID (`hid.dll` + `setupapi.dll`) and fallback `winmm` (`joyGetPosEx`) game controllers, wheelbases, separate pedal sets, shifters, and handbrakes simultaneously on a background thread so USB I/O never stalls the game.
- **Full Sim-Racing HID Precision**: Supports both Generic Desktop (`0x01`) and Simulation Controls (`0x02`: `Steering`, `Accelerator`, `Brake`, `Clutch`, `Shifter`) with 16-bit signed/unsigned raw axis decoding and resting-floor calibration.
- **Smart Driving-Only Injection**: Smooth analog Steering, Throttle, Brake/Reverse, Clutch, and Handbrake injection active only while driving land vehicles or boats. Automatically pauses on foot, in aircraft (coexists cleanly with Aircraft Tools), and while any VIper mod menu is open.
- **Universal DirectInput8 Force Feedback (FFB)**: Dynamically loads `dinput8.dll` (zero PE imports) and drives real-time constant-force FFB across Moza, Fanatec, Logitech, Thrustmaster, Simagic, and any DirectInput PID wheelbase — speed-sensitive self-aligning centering, lateral-G / drift counter-steer pull, procedural DD anti-oscillation damping, road/off-road/curb rumble, collision jolts, **Test FFB Pulse**, and automatic safety zeroing whenever not driving or in menus.
- **Interactive In-Game Menu**: Open via the Mod Menu hotkey assigned in VIper's **Key Bindings** tab:
  - **Bind Axes (Move to Bind)**: Turn your wheel or press any pedal on any USB device — automatically detects the moving device & axis, calibrates resting vs pressed endpoints, and auto-detects inverted pedals.
  - **Bind Buttons (Press to Bind)**: Map Shift Up / Shift Down paddles (works with **Manual Transmission**), Handbrake, Horn, Look Behind, Camera, and Headlights.
  - **Tuning & Calibration**: Steering Lock (`180°`–`900°`), Sensitivity, Deadzone, Linearity, Invert, Combined Pedals, Brake-to-Reverse toggle, Manual Transmission paddle preset, and 1-click Re-Calibrate Resting Centers.
  - **Detected Devices & Live Axes**: Live per-device readout + **Log Full Device & Axis Snapshot** for easy hardware diagnostics.
- **Custom VIper Launcher Settings UI**: Edit tuning, toggles, and view bound devices directly from the VIper Launcher's **Installed Mods** tab (`viper_universal_wheel.ui.html`).

## Building

```sh
rustup target add x86_64-pc-windows-msvc
cargo build --release --locked
```

The DLL is `target/x86_64-pc-windows-msvc/release/viper_universal_wheel.dll`.

## License

GPL-3.0-or-later. See `LICENSE`.

## Credits

- **HUC Tonton** (`@raemile`, [Discord](https://discord.com/users/386237165224329220)) — original multi-device wheel & pedals request
