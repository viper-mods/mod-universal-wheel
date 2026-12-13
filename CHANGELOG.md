# Changelog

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
