# dualsense_mac — GDScript API Reference

The extension registers one Godot class: **`DualSenseTriggers`** (a
`Node`). Instantiate it, add it to the scene tree, and call its methods.

## Setup

```gdscript
extends Node

var ds: DualSenseTriggers  # untyped in practice: ClassDB.instantiate

func _ready() -> void:
    ds = ClassDB.instantiate("DualSenseTriggers")
    ds.name = "DualSenseTriggers"
    add_child(ds)
    ds.set_startup_check(false)     # skip self-test + startup vibration ping
    ds.set_verbose_startup(false)   # no warning when no pad is connected
    ds.connect_dualsense()          # attach now, or arm auto-attach
```

`connect_dualsense()` returns `true` if a pad was found and attached
synchronously. Even when it returns `false`, **auto-attach stays armed**:
notification observers + a background scan attach the pad the moment it
appears (pairing, USB plug-in, wake from sleep) — no restart needed.

Call order matters at startup: set `set_startup_check()` /
`set_verbose_startup()` **before** `connect_dualsense()`, because attach
can happen synchronously inside that call.

## Connection state

| Method | Returns |
|---|---|
| `connect_dualsense()` | `bool` — true when a pad attached immediately |
| `get_transport() -> String` | `"USB"`, `"Bluetooth"` or `"Disconnected"` |

Connect/disconnect is observed automatically
(`GCControllerDidConnect/Disconnect`); re-plugging or re-pairing the same
pad re-sends your currently commanded effects.

## Adaptive triggers

Zone = `0..9` (0 = fully released position, 9 = fully pressed).
Force/amplitude/frequency = `0..255` (normalized internally).

```gdscript
# Resistance: constant tension starting at start_zone
ds.set_right_trigger_resistance(4, 200)
ds.set_left_trigger_resistance(4, 200)

# Weapon: trigger pulls from start_zone to end_zone with force resistance
ds.set_right_trigger_weapon(0, 7, 255)

# Trigger vibration: the trigger buzzes in start_zone
ds.set_right_trigger_vibration(0, 180, 120)  # zone, amplitude, frequency

ds.reset_triggers()  # both triggers -> setModeOff (free movement)
```

Left/right variants exist for every method. Commands are latched: the pad
keeps the effect until you send a new one or `reset_triggers()`.

> **Frontmost app:** macOS silently drops trigger output when your app is
> not frontmost. Bring your window forward.

## Vibration motors (CoreHaptics)

`right` = strong (low-frequency) motor, `left` = weak (high-frequency)
motor — matching the extension's convention; amplitudes `0.0..1.0`.

```gdscript
ds.set_vibration(0.8, 0.3)                  # continuous rumble
ds.set_vibration_sharp(0.8, 0.3, 0.7, 0.2)  # per-handle sharpness 0..1
                                            # (sharp = crisp, soft = deep)
ds.play_transient(1.0, 0.0, 0.6)            # one-shot on both handles
ds.stop_vibration()
```

- Continuous rumble is re-armed automatically and survives pad focus loss.
- Transients end in hardware (~80 ms) and never disturb a running rumble.
- Engines are rebuilt automatically on transport change (BT ↔ USB) and
  after disconnects — all teardown is exception-guarded.
- With no pad attached, calls are cheap no-ops (a single one-shot warning
  is logged, never a flood).

## Motion sensors (gyro / accelerometer)

Pull samples periodically from `_process` (~30 Hz is plenty):

```gdscript
func _process(delta):
    ds.update_motion()
    if ds.has_motion_rotation_rate():
        var gyro: Array = ds.get_motion_rotation_rate()  # rad/s, [x, y, z]
```

| Method | Returns |
|---|---|
| `update_motion()` | request a fresh `GCMotion` sample (call periodically) |
| `get_motion_rotation_rate() -> Array` | gyro, rad/s `[x, y, z]` |
| `get_motion_user_acceleration() -> Array` | accel minus gravity, g |
| `get_motion_gravity() -> Array` | gravity vector, g |
| `get_motion_acceleration() -> Array` | raw accel, g |
| `get_motion_attitude() -> Array` | quaternion `[x, y, z, w]` |
| `has_motion_rotation_rate() -> bool` | false until first sample |

## Touchpad

```gdscript
var t: Array = ds.get_touch_state()
# [0] p0 active, [1] p0 x (0..1920), [2] p0 y (0..1080),
# [3] p1 active, [4] p1 x, [5] p1 y, [6] click, [7] ever-received
if t[7] and t[0]:
    var u := t[1] / 1920.0
    var v := t[2] / 1080.0
```

Real Bluetooth 77-byte input reports are used when available (no
prediction smoothing needed). `has_touchpad() -> bool` tells you whether a
DualSense report layout was ever seen.

## Mute button

```gdscript
if ds.has_mic_button():
    var muted: bool = ds.get_mic_button() > 0.5   # -1.0 = unknown element
```

Read from the pad's raw HID input collection (usage `0x00CD`) —
GameController does not expose it. Poll after connect.

## Light bar

```gdscript
ds.set_lightbar(1.0, 0.0, 0.0)  # red, RGB 0..1; call while active
ds.reset_lightbar()             # restore default
```

## Battery

```gdscript
var level := ds.get_battery_level()  # 0.0..1.0; -1.0 = unknown
var state := ds.get_battery_state()  # 0 unknown, 1 discharging, 2 charging, 3 full
```

## Built-in speaker (USB-C audio)

Enabling makes the pad the **system default output device** (macOS has no
per-process audio routing); disabling restores the previous default.

```gdscript
ds.set_speaker_enabled(true)    # HID: power the DAC + unmute path
ds.set_speaker_volume(80)       # 0..255 (pad accepts 61..100)
if ds.speaker_enable():         # route system audio to the pad
    ds.speaker_play_test()      # 440 Hz test tone
ds.is_speaker_routed()          # bool
ds.speaker_disable()            # restore previous default output
ds.speaker_list_devices()       # logs found Sony audio devices (diagnostics)
```

## Startup behaviour toggles

| Method | Default | Effect |
|---|---|---|
| `set_startup_check(bool)` | `true` | On attach: run trigger self-test, 1 % vibration ping, bring app forward. Set `false` to skip all of that. |
| `set_verbose_startup(bool)` | `true` | Warn when `connect_dualsense()` finds no pad. Set `false` to stay silent (auto-attach still works). |

## Minimal working example

```gdscript
extends Node

var ds

func _ready() -> void:
    ds = ClassDB.instantiate("DualSenseTriggers")
    add_child(ds)
    ds.set_startup_check(false)
    ds.set_verbose_startup(false)
    ds.connect_dualsense()

func _unhandled_input(event: InputEvent) -> void:
    if event is InputEventKey and event.pressed and event.keycode == KEY_SPACE:
        ds.set_right_trigger_weapon(0, 9, 255)   # pull!
        ds.play_transient(1.0, 0.5, 0.8)
    elif event is InputEventKey and not event.pressed and event.keycode == KEY_SPACE:
        ds.reset_triggers()
        ds.stop_vibration()
```

A larger real-world reference (visualizer + trigger editor UI) lives in the
project this extension was extracted from (`adaptive_view.gd`,
`haptics_cue.gd`).