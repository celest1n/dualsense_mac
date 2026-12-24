# dualsense_mac — DualSense support for Godot 4 (macOS GDExtension)

A self-contained Godot 4 GDExtension that exposes the Sony DualSense (and
DualSense Edge) controller to any Godot project on **macOS**: adaptive
triggers via Apple's GameController framework, CoreHaptics vibration
motors, motion sensors, touchpad decoding, light bar, battery, and built-in
speaker routing — over USB and Bluetooth transparently.

## Feature status

| Feature | Status | Notes |
|---|---|---|
| Adaptive triggers (resistance / weapon / vibration) | ✅ Works | Via `GCDualSenseAdaptiveTrigger`; latched until reset; requires app frontmost |
| Vibration motors (continuous rumble + one-shot transients) | ✅ Works | Per-handle `CHHapticEngine`; sharpness control; survives transport switches |
| Motion sensors (gyro, accelerometer, attitude quaternion) | ✅ Works | Polled via `update_motion()`; ~30 Hz polling recommended |
| Touchpad (two-finger touch + click) | ✅ Works | Decoded from raw 77-byte BT/USB input reports via private IOHID tap (input-only, never claims the device) |
| Light bar RGB | ✅ Works | `set_lightbar(r, g, b)` / `reset_lightbar()` |
| Battery level + charge state | ✅ Works | Via `GCDeviceBattery` |
| USB + Bluetooth auto-(re)attach | ✅ Works | Handles connect/disconnect, transport switches, sleep/wake |
| Mic mute button *detection* (reading the HID state) | ✅ Works | Raw HID consumer usage `0x00CD`; `get_mic_button()` reports the state |
| Mic mute button *toggling* the hardware mute | ❌ **Does not work** | The extension cannot control the pad's hardware mute LED/mute state |
| Speaker audio (USB-C audio class) | ⚠️ **Limited** | Works **only as an exclusive audio source** — the pad becomes the *system default output device* (macOS has no per-process routing). It does **not** work as a normal per-app audio destination |
| Web export | ❌ Not supported | GDExtension dylibs cannot run in the browser |
| Windows / Linux | ❌ Not supported | GameController / CoreHaptics are Apple-only |
| Intel Macs (x86_64) | ⚠️ Rebuild needed | Prebuilt dylibs are arm64; Intel users must build from source (below) |

## Requirements

| What            | Version                                                        |
|-----------------|----------------------------------------------------------------|
| Godot           | 4.3+ (built & verified on 4.6.1)                               |
| macOS           | 13+ (GameController/CoreHaptics; verified on macOS 26 / M1 Max)|
| Architecture    | Apple Silicon (arm64) — Intel builds need a rebuild (below)    |
| To rebuild      | Python 3, SCons (`pip3 install scons`), Xcode Command Line Tools |

## Repository layout

```
dualsense_mac/
├── README.md                 ← you are here
├── API.md                    ← full GDScript API reference
├── CHANGELOG.md
├── SETUP.md
├── addons/dualsense_triggers/
│   ├── dualsense_triggers.gdextension   ← library-path contract
│   ├── SConstruct            ← build script (run from this folder)
│   ├── bin/                  ← prebuilt dylibs (debug + release, arm64)
│   └── src/
│       ├── dualsense_triggers.h    ← public C++ header
│       ├── dualsense_triggers.mm   ← ObjC++ implementation
│       └── register_types.cpp/.h   ← GDExtension entry point
└── (godot-cpp/ placed inside the addon folder when building — NOT included)
```

Everything the extension needs at *runtime* is in `addons/dualsense_triggers/`
— the prebuilt dylibs in `bin/` are ready to use as-is.

## Installing into a Godot project

1. **Copy the addon folder** into your project:

   ```bash
   cp -R dualsense_mac/addons/dualsense_triggers <your-project>/addons/
   ```

2. **Open the project in the Godot editor once** — it auto-detects
   `dualsense_triggers.gdextension`, registers the extension, and adds it
   to `Project Settings → Plugins` (checkbox ticked by default). Verify
   there that *dualsense_triggers* shows as **Active**.

   > If you copy the folder while the editor is already open, focus the
   > editor window once (it rescan-triggers the filesystem) or restart it.
   > Command-line/CI note: GDExtensions are only registered by the editor's
   > filesystem scan — a fresh project must be opened in the editor (even
   > headless: `godot --headless --path . --editor --quit`) before running.

3. **Use it from GDScript** (it registers the `DualSenseTriggers` class):

   ```gdscript
   var ds := ClassDB.instantiate("DualSenseTriggers")
   ds.name = "DualSenseTriggers"
   add_child(ds)                    # it is a Node; _process is driven by Godot
   ds.set_startup_check(false)      # optional: skip the attach self-test/ping
   ds.set_verbose_startup(false)    # optional: stay quiet when no pad is found
   ds.connect_dualsense()           # arm auto-attach; attaches when a pad appears
   ```

   Full API with examples: see **[API.md](API.md)**.

### Do I need godot-cpp / SCons?

**No** — if the prebuilt `bin/*.dylib` matches your setup (macOS arm64,
Godot 4.3+), just copying the folder is enough. You only need to build from
source if you:

- use an **Intel Mac** (x86_64), or
- modify the C++ sources, or
- want a template-release-only distribution.

## Building from source (optional)

1. **Get godot-cpp** matching your Godot version (4.3 → 4.3-stable tag,
   4.5 → 4.5-stable tag...). The sources here were developed against
   `godot-4.5-stable`:

   ```bash
   git clone --branch godot-4.5-stable --depth 1 https://github.com/godotengine/godot-cpp
   # place it INSIDE the addon folder:
   mv godot-cpp dualsense_triggers/godot-cpp
   ```

2. **Build** (from inside `addons/dualsense_triggers/`):

   ```bash
   scons platform=macos arch=arm64 target=template_debug
   scons platform=macos arch=arm64 target=template_release
   # Intel instead of Apple Silicon:
   scons platform=macos arch=x86_64 target=template_release
   ```

   The `SConstruct` writes
   `bin/libdualsense_triggers.macos.<debug|release>.<arch>.dylib`, which is
   exactly the naming contract the `.gdextension` file expects — no
   manifest edits needed. (Only the 7 pre-existing `IOMasterPort`
   deprecation warnings from IOKit are expected during a build.)

3. The editor picks the right dylib automatically based on your build
   type (debug/editor run → `debug`, exported/release → `release`).

## Uninstalling

Delete `addons/dualsense_triggers/` and the `DualSenseTriggers` node(s)
your scripts create. Nothing is written outside your project except:
`user://skin_*` (only if you copy the reference visualizer's skin code).

## Notes & known behaviours

- **Foreground requirement:** macOS drops haptics/trigger output from
  background apps. Keep the app frontmost for effects (the extension can
  bring itself forward via `set_startup_check(true)`, the default).
- **USB vibration:** transport switches (BT → USB) automatically invalidate
  and rebuild the CoreHaptics engines; you will see a
  `haptics engines invalidated (transport changed to USB)` log line.
- **Disconnects are safe:** all CoreHaptics teardown is exception-guarded;
  unplugging the pad or letting BT drop mid-effect never crashes (verified
  against the `CHHapticEngine checkEngineRunning` ObjC-exception crash).
- **Mute button & touchpad** use private IOHID input taps; they read but
  never claim the device, so Godot's standard gamepad input keeps working.
  Note: the mute *state* can be read, but the hardware mute button itself
  cannot be toggled by the extension.
- **Speaker** routing changes the *system default output device* while
  enabled (macOS has no per-process routing) — the pad acts as an exclusive
  audio source, not a normal per-app output. Remember to
  `speaker_disable()` when done.
