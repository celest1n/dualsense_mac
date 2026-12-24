# Changelog

## Unreleased (extraction snapshot — 2026-12-16)

First standalone extraction from the `adaptive-trigger-test` project
(Godot 4.6.1, macOS 26, Apple Silicon). State of the code as of this
snapshot:

- Adaptive triggers: resistance / weapon / vibration modes (0..9 zones,
  0..255 force), latched effects, `reset_triggers()`.
- Vibration: per-handle `CHHapticEngine` (CoreHaptics), continuous rumble
  with re-arming, per-handle sharpness, one-shot transients.
- **USB vibration fix:** haptics engines are stamped with a generation
  counter; transport changes (BT ↔ USB) or disconnects invalidate them so
  they rebuild lazily against the new session (fixes CoreAudioKit -4210).
- **Disconnect crash fix:** all CoreHaptics teardown/start calls are
  `@try/@catch`-guarded (GameController tears the session down before the
  disconnect notification arrives; unguarded `stopAtTime:` used to raise
  `com.apple.CoreHaptics ... checkEngineRunning` ObjC exceptions).
- One-shot warning when no pad exposes haptics (no per-call log floods).
- `set_verbose_startup(false)`: silent auto-attach when no pad is present.
- Touchpad: real BT 77-byte input stream, two points + click.
- Mute button via raw HID usage 0x00CD (input-only tap).
- Motion sensors (gyro/accel/attitude), light bar RGB, battery
  (`GCDeviceBattery`), USB-C speaker routing + HID volume.
- Auto-(re)attach on connect/disconnect/transport-change/wake; effects
  re-sent when the same pad re-attaches.
- Prebuilt `bin/` dylibs: `template_debug` + `template_release`, arm64.

Built against godot-cpp `godot-4.5-stable`; `compatibility_minimum` 4.3.