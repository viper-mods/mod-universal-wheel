# Changelog

## v0.1.10-beta.1

- **New: Opt-In Full-Range Engine FFB (`ffb_engine_pct`, `0%`–`100%`, default `0%`)**:
  - Synthesizes a subtle, realistic engine harmonic oscillation (fundamental + 2nd harmonic) on the DirectInput8 wheelbase whose frequency scales smoothly with live vehicle RPM from idle (~15 Hz) up to redline (~52 Hz), pairing naturally with HF8 Pro seat haptics.
  - Gated strictly to in-vehicle + engine running via GTA VI 1.0.2.1's native `VEHICLE::GET_IS_VEHICLE_ENGINE_RUNNING` (outputs `0.0` when the engine is off or when not driving), and gently damped under high steering/counter-steer torque so it never fights self-aligning torque or drift counter-steer.
  - Configurable as **Engine FFB** (`0%`–`100%`) in **Force Feedback (FFB)** in-game and **Engine FFB (Live RPM Vibration)** in `viper_universal_wheel.ui.html`, persisted in `store.txt`, `%LOCALAPPDATA%` backup, and `mods/viper_universal_wheel.toml`.

## v0.1.9

- **Fixed: Clutch-release micro-spike / mechanical pedal end-stop rebound (`worker.rs` + `mt_bridge.rs`)**:
  - Added a 250 Hz 3-sample median spike filter on the analog clutch axis to suppress 1-sample electrical/potentiometer glitches on fast clutch release.
  - Added a 65 ms release-rebound lockout in the Direct MT Bridge so mechanical pedal end-stop bounce after releasing the clutch never re-triggers slip or brief clutch disengagement.

## v0.1.8

- **New: Opt-In Next Level Racing HF8 Pro / NLR HFS & SimHub UDP Telemetry (Forza Horizon 5 "Data Out" 324-byte, 60 Hz)**:
  - Broadcasts full 324-byte Forza Horizon 5 "Data Out" UDP packets at 60 Hz (`ws2_32.dll` dynamically loaded via PEB/`LoadLibraryW`, zero static PE imports) to `127.0.0.1:5300` (NLR HFS default Forza Horizon 5 port; IP & port configurable).
  - Stateful **1:1 wheel-synced `Hf8CueTracker`** sharing the exact same thresholds, left/right directionality, and decay envelopes as the wheel's `FfbEngine`: true centripetal lateral G-force (`-v_fwd * yaw_rate` in Forza's exact coordinate convention), 60–140 ms crash impulses, 55–80 ms directional curb/sidewalk pulses (`SurfaceRumble`, `WheelOnRumbleStrip`, `NormalizedSuspensionTravel`), smooth RPM/gear curve with hysteresis, and zero standstill jitter.
  - Added **HF8 Pro / HFS Telemetry** submenu in-game (including **Test HF8 Pulse** to verify all 8 zones while parked!) and a dedicated **HF8 Pro / NLR HFS Telemetry (UDP)** card in `viper_universal_wheel.ui.html` (off by default, persisted in `store.txt`, `%LOCALAPPDATA%` backup, and `mods/viper_universal_wheel.toml`).
- **New: Opt-In High-RPM / Redline Wheel FFB Vibration (`ffb_rpm_vib_pct`, `0%`–`100%`, default `0%`)**:
  - Adds a subtle, progressive high-frequency engine harmonic buzz (32–52 Hz) above ~78% RPM ramping smoothly toward redline — completely silent when parked or at low RPM.
  - Configurable in **Force Feedback (FFB)** in-game (`0%`–`100%`) and `viper_universal_wheel.ui.html`, persisted in `store.txt`, `%LOCALAPPDATA%` backup, and `mods/viper_universal_wheel.toml`.
- **Fixed: Wheel FFB telemetry lock-contention race (`worker.rs`)**:
  - Replaced `SHARED_TELEM.try_with(...).unwrap_or_default()` with `with_spin` + `last_telem` retention so the 250 Hz DirectInput8 FFB worker never resets active wheel envelopes or stops the effect during 60 Hz game-thread telemetry updates, keeping wheel FFB and HF8 Pro 100% locked together.

## v0.1.7

- **New: Refined Collision, Crash & Sidewalk/Curb FFB Jolts (`Impact / Curb FFB` `0%`–`200%`)**:
  - Upgraded FFB vehicle telemetry sampling from 12.5 Hz (80 ms) to **60 Hz (16 ms)** and integrated GTA VI 1.0.2.1's native `ENTITY::HAS_ENTITY_COLLIDED_WITH_ANYTHING` plus frame-to-frame vehicle-local velocity deltas (`dv_fwd`, `dv_lat`, `dv_vert`) and roll/pitch basis jerk.
  - **Directional Crash / Collision Impulse (60–140 ms)**: side impacts kick the wheel in the impact direction, head-on crashes deliver a crisp damped jolt, and light barrier/traffic contacts trigger cleanly without false-triggering on hard braking.
  - **Sidewalk / Curb / Off-Road Bump Jolt (40–80 ms)**: climbing curbs or hitting bumps triggers a quick, speed-scaled directional jolt (using roll jerk to distinguish left vs. right curb strikes) with zero standstill jitter.
  - Upgraded **Impact / Curb FFB** (`ffb_impact_pct`) to `0%`–`200%` (default `100%`) in both **Tuning & Calibration**, **Force Feedback (FFB)**, and `viper_universal_wheel.ui.html`, persisted in `store.txt`, `%LOCALAPPDATA%` backup, and `mods/viper_universal_wheel.toml`.

## v0.1.6

- **New: Configurable Pedal Linearity Curves (`50%`–`250%`, default `100%`)**:
  - Added independent **Throttle Linearity** (`throttle_linearity_pct`), **Brake Linearity** (`brake_linearity_pct`), and **Clutch Linearity** (`clutch_linearity_pct`) power curves (`x^gamma`, `gamma = pct / 100.0`), applied after deadzone/range normalization and before Direct MT Bridge & game injection.
  - Lower values (`< 100%`) sharpen initial pedal bite; higher values (`> 100%`) soften initial travel for finer throttle feathering, load-cell brake trail-braking, and clutch bite-point modulation; `100%` is exact linear identity.
  - Exposed all three in **Tuning & Calibration** in-game (`50%`–`250%` in `10%` steps), persisted in `store.txt`, `%LOCALAPPDATA%` backup, and `mods/viper_universal_wheel.toml`, with matching sliders in `viper_universal_wheel.ui.html`.

## v0.1.5

- **Fixed: In-game wheel, pedal & H-shifter bindings not persisting across restarts and Vodka Launcher updates:**
  - Fixed a prefix-stripping mismatch in `load_config()` where `viper::Store::with_prefix("wheel.")` stripped `"wheel."` from every key returned from `mods/viper-universal-wheel/store.txt`, causing `Config::load_merged()` to treat `store.txt` as empty on every restart.
  - Added automatic `<exe_dir>\mods` parent-directory creation before `store.save()` plus an automatic `%LOCALAPPDATA%\VIper\universal-wheel\store.txt` mirror/fallback backup so bindings survive Vodka Launcher updates and runtime switches.
- **New: FFB Center Boost (`0%`–`200%`)**:
  - Added **FFB Center Boost** to **Force Feedback (FFB)** in-game (`0%`–`200%` in `20%` steps), `mods/viper_universal_wheel.toml` (`ffb_center_boost_pct`), and `viper_universal_wheel.ui.html`, strengthening near-center & low-speed recentering torque with matched direct-drive damping.
- **Fixed: Headlights & Camera Switch bindings + New Left / Right Turn Signal bindings**:
  - Switched **Headlights** directly to GTA VI 1.0.2.1's native `VEHICLE::SET_VEHICLE_LIGHTS` + `VEHICLE::SET_VEHICLE_FULLBEAM` (cycles **Off → Low Beams → High Beams → Off** with zero D-Pad / turn-signal collisions) and corrected `Camera Switch` (`PAD_BIT_VIEW = 1 << 8`).
  - Added **Left Turn Signal** (`btn_signal_left`) and **Right Turn Signal** (`btn_signal_right`) bindings powered by `VEHICLE::SET_VEHICLE_INDICATOR_LIGHTS` with authentic blinker-stalk cancel logic.
- **New: Radio (`btn_radio`) & Race-Safe Progressive Nitro / Boost (`btn_nitro`)**:
  - Added **Radio (Tap/Wheel)** (`INPUT_VEH_RADIO_WHEEL` resolved via `ACTION_HASH_TABLE`, zero pad conflicts).
  - Added **Nitro / Boost** button binding + configurable **Nitro / Boost Strength** (`25%`–`200%`) with 60 Hz progressive forward acceleration, 3.5 s tank / 6 s auto-recharge, and safe top-speed taper.
- **Fixed: Occasional clutch-to-gear delay / missed H-shifter gear pass with Manual Transmission**:
  - Upgraded Direct MT Bridge to level-triggered continuous synchromesh retry (`40 ms` cadence whenever clutch is past `45%` and gate is unengaged), same-tick `SetClutch` freshness before every shift, `16 ms` Neutral debounce, and `80 ms` clutch heartbeat.

## v0.1.4

- **Fixed: Direct Manual Transmission Bridge disabled by old `MT Paddle Preset = Off` configs:**
  - Separated **Direct MT Bridge** (`mt_direct_bridge`, **On** by default) from the legacy `INPUT_FRONTEND_*` fallback preset (`mt_shift_preset`). Players upgrading from v0.1.1–v0.1.3 who previously turned off the legacy paddle preset now get working wheel paddles, H-pattern shifter (`R / 1–8`, including high button indices like MOZA R9 buttons `113–119`), analog clutch, and Mode/Range/Splitter buttons immediately on launch — with zero double-shifting.
  - Binding any paddle, H-shifter gate, or MT button automatically enables **Direct MT Bridge** (and **Wheel & Pedals** if off), and closing the menu with an H-shifter already resting in a gear gate now cleanly engages the instant the clutch pedal is pressed (without any surprise grind on entry).
  - Added live diagnostic logging for the first 12 bridge shifts per driving session in `viper-universal-wheel.log`.
- **Fixed: In-game axis, button & H-shifter bindings wiped on restart when Launcher UI settings existed:**
  - Previously, saving any slider in the VIper Launcher UI (`viper_universal_wheel.ui.html`) wrote empty `axis_* = ""` / `btn_* = ""` placeholders and `enabled = false` to `mods/viper_universal_wheel.toml`, which overwrote `mods/viper-universal-wheel/store.txt` on every startup and cleared all in-game bindings.
  - Replaced startup loading with snapshot-diff merging (`Config::load_merged`): all saved in-game axis, button, and H-shifter bindings in `store.txt` now persist across every restart, empty TOML placeholders never clear bindings, and editing a slider in the Launcher UI only applies the specific slider(s) you changed.
  - Updated `viper_universal_wheel.ui.html` to stop writing empty `axis_*` / `btn_*` placeholders and added an explicit **Save Bindings & Settings** button (with axis/button/H-gear confirmation toast) in the in-game menu alongside automatic save-on-bind.

## v0.1.3

- **New: Direct Cross-Mod Bridge to Manual Transmission (`viper-manual-transmission` v0.4.22+):**
  - Wheel shift paddles, H-pattern shifters, and analog clutch pedals now talk **directly** to **Manual Transmission** over VIper's inter-mod export bus (`g.call_export`) — working out of the box even when Manual Transmission's Controller Preset is left `Off`, and automatically suppressing legacy `INPUT_FRONTEND_*` shift/clutch slots so wheel buttons **never double-shift** even if you also use a controller preset!
  - **250 Hz hardware button edge capture + 60 Hz bridge dispatch**: fast paddle flicks are latched on the 4 ms USB reader thread and dispatched every 16 ms so quick taps are never dropped.
  - **Full H-Pattern Shifter support (`Universal Wheel -> H-Pattern Shifter (R / 1-8)`)**: bind Reverse (`R`) and `1st`–`8th` gear gates via Press-to-Bind on any USB shifter (Logitech Driving Force Shifter, Thrustmaster TH8A/TH8S, Moza HGP, Fanatec SQ, generic USB shifters). Leaving all gates released smoothly shifts to Neutral (with 25 ms switch-bounce debounce), and pushing into a gate slightly before pressing the clutch automatically engages the instant the clutch crosses the bite point. Hybrid setups with both an H-shifter and wheel paddles work side by side!
  - **True Analog Clutch Pedal**: feeds your USB clutch pedal (`0.0–1.0`) directly into Manual Transmission's `set_clutch` export with progressive bite-point slip, stall relief while feathering, full disengagement/free-revving, and guaranteed same-tick clutch-before-shift ordering (plus new **Clutch Invert** and **Clutch Deadzone** options in-game under **Tuning & Calibration**).
  - **Extra Manual Transmission wheel/button-box bindings**: added Press-to-Bind support for **MT Auto / Manual Mode**, **MT Range Box (Hi/Lo)**, and **MT Splitter (Hi/Lo)** in **Bind Buttons** and the Launcher UI (`viper_universal_wheel.ui.html`).
  - Preserves automatic legacy `INPUT_FRONTEND_*` fallback if paired with an older Manual Transmission build (< v0.4.22).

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
