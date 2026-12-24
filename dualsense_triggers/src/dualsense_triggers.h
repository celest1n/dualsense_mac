#pragma once

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/core/class_db.hpp>

namespace godot {

	// DualSenseTriggers exposes the DualSense adaptive-trigger effects to
	// GDScript through Apple's GameController framework (GCDualSenseGamepad
	// / GCDualSenseAdaptiveTrigger) plus CoreHaptics (GCDeviceHaptics +
	// CHHapticEngine). GameController handles both USB and Bluetooth
	// transparently and — unlike raw IOHID — never competes with Godot's
	// own input system for device ownership.
	//
	// (The previous raw-IOHID implementation is kept in the file's git
	// history: BT 0x31 output reports via IOHIDDeviceSetReport silently
	// failed to actuate on macOS 27.x, and hidapi seized Godot's input.)
	class DualSenseTriggers : public Node {
		GDCLASS(DualSenseTriggers, Node)

	public:
		DualSenseTriggers();
		~DualSenseTriggers();

		// Discover/connect a DualSense (or DualSense Edge) via
		// [GCController controllers]; GameController keeps the connection
		// observed afterwards through GCControllerDidConnect/Disconnect
		// notifications. Returns true on success.
		bool connect_dualsense();

		// --- Adaptive trigger effects ---------------------------------------
		// start_zone / end_zone / force use the same 0..9 zone and 0..255
		// force ranges as the old HID reports; they are normalized to the
		// 0..1 floats GCDualSenseAdaptiveTrigger expects.
		//
		// Resistance mode: setModeFeedbackWithStartPosition:resistiveStrength:
		void set_right_trigger_resistance(int start_zone, int force);
		void set_left_trigger_resistance(int start_zone, int force);

		// Weapon mode: setModeWeaponWithStartPosition:endPosition:resistiveStrength:
		void set_right_trigger_weapon(int start_zone, int end_zone, int force);
		void set_left_trigger_weapon(int start_zone, int end_zone, int force);

		// Trigger vibration mode: setModeVibrationWithStartPosition:amplitude:frequency:
		// amplitude and frequency are 0..255.
		void set_right_trigger_vibration(int start_zone, int amplitude, int frequency);
		void set_left_trigger_vibration(int start_zone, int amplitude, int frequency);

		// Reset both triggers to default (setModeOff).
		void reset_triggers();

		// --- Motion sensors (gyroscope / accelerometer) ---------------------
		// Latest GCMotion sample from the attached pad. The DualSense IMU is
		// only streamed while the extension requests it (sensorsActive);
		// call update_motion() periodically (e.g. from _process at ~30 Hz)
		// to keep samples fresh, then read them here.
		// Gyroscope: rad/s per axis; accelerometer: g per axis; attitude:
		// quaternion (x, y, z, w) when the pad reports one.
		void update_motion();
		Array get_motion_rotation_rate() const;
		Array get_motion_user_acceleration() const;
		Array get_motion_gravity() const;
		Array get_motion_acceleration() const;
		Array get_motion_attitude() const;
		bool has_motion_rotation_rate() const;

		// --- Microphone button (HID consumer usage 0x00CD) ------------------
		// The DualSense mute button is NOT exposed by GameController's
		// gamepad profile, so it is read from the pad's raw HID input
		// collection through a private IOHIDManager (input only — never
		// claims the device from GameController/Godot). Poll after connect.
		// Returns -1.0 when no HID element carrying usage 0x00CD exists.
		float get_mic_button() const;
		// True once a 0x00CD element was found (even if the value reads 0).
		bool has_mic_button() const;

		// --- Touchpad (raw HID input reports) --------------------------------
		// GameController has no touchpad property; touch points are decoded
		// from the pad's raw input reports (hid-playstation.c layout:
		// 1920x1080, two points, click = buttons[2] bit1). get_touch_state()
		// returns an 8-element Array:
		//   [0] point0 active (0/1)   [1] point0 x (0..1920)
		//   [2] point0 y (0..1080)    [3] point1 active (0/1)
		//   [4] point1 x              [5] point1 y
		//   [6] touchpad click (0/1)  [7] ever received a report (0/1)
		Array get_touch_state() const;
		// True once at least one plausible DualSense input report arrived.
		bool has_touchpad() const;

		// --- Built-in speaker (USB-C audio route) -----------------------------
		// The DualSense enumerates as a CoreAudio output device over USB-C.
		// macOS has no per-process routing, so "audio to the pad" means
		// making it the system default output device. speaker_enable() does
		// that (remembering the previous default), speaker_disable() restores
		// it, and speaker_play_test() plays a short 440 Hz tone through the
		// pad. speaker_list_devices() logs the Sony audio devices it finds.
		bool speaker_enable();
		void speaker_disable();
		void speaker_play_test();
		void speaker_list_devices();
		// True while audio is routed to the pad.
		bool is_speaker_routed() const;

		// HID-level speaker routing (hid-playstation.c byte layout, USB
		// report 0x02): enables/unmutes the internal speaker path and sets
		// its hardware volume (0..255, the pad accepts 61..100). Needed
		// because the pad's DAC stays powered down until audio_control
		// routes a channel to the speaker — CoreAudio routing alone is
		// silent without these flags.
		bool set_speaker_enabled(bool enabled);
		void set_speaker_volume(int volume);

		// --- Battery ---------------------------------------------------------
		// Live battery level (0.0..1.0) and charge state from GCController's
		// GCDeviceBattery (Discharging / Charging / Full / Unknown).
		float get_battery_level() const;
		int get_battery_state() const; // 0 unknown, 1 discharging, 2 charging, 3 full

		// --- Haptic vibration motors ----------------------------------------
		// right = strong (lowest frequency) motor, left = weak (high
		// frequency) motor, both 0.0..1.0. Played through per-locality
		// CHHapticEngine instances (GCHapticsLocalityRightHandle /
		// GCHapticsLocalityLeftHandle) with continuous event intensity
		// updates.
		void set_vibration(double right, double left);

		// Same as set_vibration(), but with an explicit sharpness (0.0..1.0)
		// latched into the continuous event. Sharpness biases the motor
		// toward crisp (high-frequency) or deep (low-frequency) textures.
		// sharpness_left is optional: when omitted it mirrors `sharpness`
		// (both handles share one texture); pass it explicitly for
		// per-handle textures. set_vibration() is the sharpness = 0.5
		// shorthand.
		void set_vibration_sharp(double right, double left, double sharpness,
				double sharpness_left = -1.0);

		// Fire a self-terminating transient (one-shot) haptic on both
		// handles: right = strong motor, left = weak motor, sharpness
		// 0.0..1.0. Transient events end in hardware after ~80ms and never
		// disturb the continuous players or their re-arm timer.
		void play_transient(double right, double left, double sharpness);

		// Stop both motors immediately.
		void stop_vibration();

		// --- Light bar (controller RGB) --------------------------------------
		// Sets the DualSense light bar colour through GCController.light
		// (GCColor is RGB 0..1). Called every frame while a colour is active.
		void set_lightbar(double r, double g, double b);

		// Restore the light bar to its default state.
		void reset_lightbar();

		// --- Startup self-check ----------------------------------------------
		// When enabled (default), attach() runs the adaptive-trigger
		// self-test, fires the 1% vibration startup ping, and brings the
		// app to the foreground (macOS drops trigger output from
		// non-frontmost apps). Calling set_startup_check(false) skips all
		// of that — no self-test, no ping, no foreground grabbing.
		void set_startup_check(bool enabled);

		// When false (default off for the visualizer), connect_dualsense()
		// does NOT warn when no pad is found — auto-attach is armed anyway
		// and the pad connects silently later.
		void set_verbose_startup(bool enabled);

		// Transport of the connected controller: "Bluetooth", "USB" or
		// "Disconnected" when nothing is connected.
		String get_transport() const;

	protected:
		static void _bind_methods();

	public:
		// Drives the post-attach adaptive-trigger self-test timer. Public
		// because godot-cpp's virtual-binding lambda needs access.
		void _process(double p_delta) override;

	protected:
		// Opaque, ref-counted ObjC++ bridge. Keeps Foundation/GameController/
		// CoreHaptics symbols out of this public header.
		struct Impl;
		Impl *impl = nullptr;
	};

} // namespace godot