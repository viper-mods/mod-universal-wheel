# Changelog

## v0.1.2

- **New: Universal DirectInput8 Force Feedback (FFB) for all PID wheelbases:**
  - Dynamically loads `dinput8.dll` via PEB / `LoadLibraryW` (zero static PE imports), enumerates attached `DIEDFL_FORCEFEEDBACK` devices (preferring the bound Steering wheelbase VID:PID on mixed-brand rigs like Moza + Fanatec), disables driver auto-centering (`DIPROP_AUTOCENTER = OFF`), and drives a continuously updated `GUID_ConstantForce` effect on the device's FFB actuator axis (`DIJOFS_X`) — compatible across Moza, Fanatec, Logitech, Thrustmaster, Simagic, and any DirectInput PID wheelbase.
  - Real-time GTA VI telemetry physics synthesis:
    - **Speed-sensitive self-aligning centering torque** with soft pneumatic-trail saturation (light at parking speed, progressive weight with speed, unloads while airborne).
    - **Lateral-G / drift counter-steer pull** that naturally steers into oversteer slides.
    - **Procedural steering-velocity damper** to keep direct-drive wheelbases smooth and oscillation-free.
    - **Road surface, curb & off-road suspension rumble** driven by vehicle speed and vertical suspension activity.
    - **Collision & hard-landing impact jolts** driven by sudden horizontal/vertical delta-V.
  - **Safety zeroing**: immediately writes `0` torque and calls `Stop()` whenever exiting a vehicle, opening any mod menu, disabling FFB, or unloading.
- **New: Force Feedback settings in both the in-game menu & VIper Launcher UI (`viper_universal_wheel.ui.html`):**
  - Added **Universal Wheel -> Force Feedback (FFB)** submenu and matching Launcher UI card: **FFB Enabled** (default On), **Overall Strength** (0–100%, default 70%), **Centering / Aligning** (0–100%, default 80%), **Road / Off-Road Rumble** (0–100%, default 60%), **Collision Impacts** (0–100%, default 80%), **Invert FFB Direction**, **Test FFB Pulse** (safe 0.9 s left/right test tug right from the menu), and live FFB device status in **Detected Devices & Live Axes** and diagnostic snapshots.
- Preserves all v0.1.1 Fanatec dual-path pedal injection and MOZA ghost-button filtering unchanged.

## v0.1.1

- **Dual-Path Analog Pedals (`ActionState_Value` + `CPadDevice` `RT`/`LT`/`LS_X` + `INPUT_FRONTEND_RT`/`LT`):**
  - Injects Throttle and Brake simultaneously into GTA VI's `ActionState_Value` slots (`INPUT_VEH_ACCELERATE`/`BRAKE`, `INPUT_VEH_BOAT_ACCELERATE`/`BRAKE`, `INPUT_FRONTEND_RT`/`LT`) and `CPadDevice::Update` analog triggers (`analog[1]` RT / `analog[0]` LT) + steering (`LS_X`) — fixing pedal compatibility on Vodka and when running alongside Manual Transmission (which disables `INPUT_VEH_ACCELERATE` while reading `INPUT_FRONTEND_RT` / `RT`).
- **Fixed MOZA R9 Ghost Buttons & Wheel Button Conflicts:**
  - Filtered HID button enumeration strictly to Usage Page `0x09` (Button), eliminating MOZA R9 Base's permanently-asserted Usage Page `0x0F` FFB/PID status flags (`[130, 132]`).
  - Removed physical `CPadDevice` `RB`/`LB`/`B`/`X`/`D-Pad`/`L3`/`R3` writes from Shift Up/Down, Clutch, Handbrake, Horn, Headlights, and Look Behind — each button now injects only its exact dedicated GTA VI / `INPUT_FRONTEND_*` action slot so wheel paddles & buttons never trigger unintended handbrake, drive-by shoot, horn, phone, or camera actions.
  - Added **Off (No MT)** option to the Manual Transmission Paddle Preset selector (both in-game menu and Launcher UI).
- **Improved Fanatec / Load-Cell Pedal Calibration & Diagnostics:**
  - Lowered Move-to-Bind axis detection threshold to `12%` (better load-cell brake detection), bumped HID overlapped report drain cap to `128` per poll, fixed **Re-Calibrate Resting Centers** to also re-detect pedal auto-inversion, and added per-binding logs, observed axis `travel=lo..hi`, HID `last_error`, and live driving telemetry to `viper_universal_wheel.log`.

## v0.1.0

- **Initial release of Universal Wheel & Pedals (`viper_universal_wheel.dll`).**
- **Multi-Device Simultaneous USB HID + `winmm` Reader:**
  - Reads all connected USB steering wheels, separate USB pedal sets, handbrakes, and shifters simultaneously on a dedicated background thread (zero main-thread USB blocking; dynamic PEB `LoadLibraryW` for `hid.dll`, `setupapi.dll`, `winmm.dll`, `kernel32.dll` with zero static Windows imports).
  - Parses both Generic Desktop (`0x01`: `X`, `Y`, `Z`, `Rx`, `Ry`, `Rz`, `Slider`, `Dial`, `Wheel`, `Hat`) and Simulation Controls (`0x02`: `Steering`, `Accelerator`, `Brake`, `Clutch`, `Shifter`, `Throttle`, `Rudder`) with full 16-bit signed/unsigned range handling, plus automatic `winmm` fallback and VID:PID deduplication.
  - Supports mixed-brand multi-USB rigs out of the box (e.g., Moza wheelbase + separate Fanatec USB pedals + USB handbrake/shifter), persisting bindings stably by `VID:PID:index`.
- **Conflict-Free Analog Vehicle Control Injection (Vodka, LARP, Darner & VIctory compatible):**
  - Injects smooth analog **Steering**, **Throttle**, **Brake / Reverse**, **Clutch**, and **Handbrake**, plus bindable **Shift Up / Shift Down** paddles (compatible with Manual Transmission's `LB/RB`, `B/X`, and `D-Pad Up/Down` presets), **Handbrake**, **Horn**, **Look Behind**, **Camera**, and **Headlights** buttons.
  - Active only while driving land vehicles or boats; automatically yields on foot, in aircraft (zero conflict with Aircraft Tools), and whenever any VIper mod menu is open.
- **Interactive In-Game Menu (`m.mod_menu`) & Auto-Calibration:**
  - Live **Move-to-Bind** axis binding across all connected USB devices with automatic pedal resting/pressed endpoint calibration and auto-invert detection (ideal for Fanatec inverted/load-cell pedals).
  - Live **Press-to-Bind** button binding, **Steering Lock** (`180°`–`900°`), **Sensitivity**, **Deadzone**, **Linearity**, **Invert**, **Combined Pedals**, **Brake-to-Reverse** toggle, 1-click **Re-Calibrate Resting Centers**, live device/axis monitor, and **Log Full Device & Axis Snapshot**.
- **Custom VIper Launcher Settings UI (`viper_universal_wheel.ui.html`):**
  - Dark-transparent settings panel for toggling Wheel & Pedals, adjusting steering lock/sensitivity/deadzones/linearity/invert/Manual Transmission preset, viewing saved device/axis bindings, and inspecting live USB inputs.
