// DualSenseTriggers — macOS GameController + CoreHaptics backend.
//
// Objective-C++ implementation. The class API exposed to GDScript is
// unchanged (see dualsense_triggers.h): connect_dualsense(), the
// set_*_trigger_resistance / set_*_trigger_weapon effect setters,
// reset_triggers(), set_vibration()/stop_vibration() and get_transport().
//
// Why GameController instead of raw IOHID:
//   - Over Bluetooth on macOS 27.x, raw IOHIDDeviceSetReport() output
//     (0x31) returned success but never actuated the triggers/motors, and
//     hidapi's hid_open() bound the same IOHIDDevice Godot's joypad layer
//     uses (exclusive access, 0xE00002C5, killed Godot input).
//   - GameController is the system-sanctioned consumer: it owns the BT
//     link itself, exposes GCDualSenseGamepad with per-side adaptive
//     triggers, and GCDeviceHaptics exposes per-handle CHHapticEngine
//     instances — without touching IOHIDDevice ownership at all.

#import "dualsense_triggers.h"

#import <GameController/GameController.h>
#import <CoreHaptics/CoreHaptics.h>
#import <IOKit/IOKitLib.h>
#import <IOKit/hid/IOHIDManager.h>
#import <AudioToolbox/AudioToolbox.h>

#import <CoreFoundation/CoreFoundation.h>
#import <AppKit/AppKit.h>

#import <godot_cpp/core/class_db.hpp>
#import <godot_cpp/variant/utility_functions.hpp>

#include <unistd.h>
#include <cstdio>

#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>

namespace godot {

	// -----------------------------------------------------------------------
	// Impl — the ObjC-side state, hidden from the public header.
	// -----------------------------------------------------------------------
	struct DualSenseTriggers::Impl {
		GCController *controller = nil;
		GCDualSenseGamepad *gamepad = nil;
		NSString *transport = nil; // "Bluetooth" / "USB"

		// Haptics engines: one per handle locality so the strong (right)
		// and weak (left) motors can be driven independently.
		CHHapticEngine *engine_right = nil;
		CHHapticEngine *engine_left = nil;

		// Per-engine "did I actually start this one?" state. macOS can stop
		// engines asynchronously (resetHandler / app backgrounding); a single
		// shared flag would make start_engine() return true for a stopped
		// engine and every player start would then fail with -4805.
		bool right_started = false;
		bool left_started = false;

		// Continuous vibration players per engine (nil when idle). Each
		// plays an infinite-duration CHHapticContinuousEvent whose intensity
		// is modulated live via sendParameters:.
		id<CHHapticPatternPlayer> __strong player_right = nil;
		id<CHHapticPatternPlayer> __strong player_left = nil;

		// Last commanded intensities, to avoid redundant restarts.
		float intensity_right = 0.0f;
		float intensity_left = 0.0f;
		// Last commanded sharpness (0..1) per side, latched into the
		// continuous event alongside the intensity. Defaults to 0.5
		// (CoreHaptics neutral) until set_vibration_sharp() overrides it.
		float sharpness_right = 0.5f;
		float sharpness_left = 0.5f;
		bool engines_running = false;

		// Generation counter bumped whenever a transport change (USB plug /
		// unplug, BT reconnect) invalidates the haptic engines. Over USB,
		// macOS tears the GCDeviceHaptics engines down when the transport
		// changes; engines created against the OLD generation keep failing
		// to start (CoreAudioKit error -4210). Stamping each engine with its
		// generation lets ensure_engines() recreate them lazily.
		int haptics_generation = 0;
		int engine_gen_right = -1;
		int engine_gen_left = -1;

		// One-shot adaptive-trigger self-test: armed on attach. Commands max
		// feedback on both triggers (the user should FEEL them lock), waits
		// for the pad to answer, logs the reported mode/status, then resets.
		// Distinguishes framework-level failure from app-path failure. Driven
		// by DualSenseTriggers::_process().
		int selftest_phase = 0; // 0 idle, 1 holding effect, 2 waiting for report
		int selftest_timer = 0; // ticks remaining in current phase (~60/sec)
		int verify_timer = 0;       // one-shot: ticks until post-attach verify re-send
		int verify_report_timer = 0; // one-shot: ticks until verify mode report
		int haptics_rearm_timer = 0; // ticks until the next haptic re-arm
		bool haptics_pinged = false; // startup ping already fired?
		int haptics_ping_timer = 0;  // ticks until the startup ping releases
		bool selftest_log_only = false; // true: skip the final release
		bool startup_check = true; // run self-test/ping at attach?
		bool verbose_startup = true; // warn when no pad is found at connect time?
		bool no_haptics_warned = false; // one-shot guard for the no-haptics warning

		// Active trigger effects per side, re-applied every frame while a
		// controller is held.
		//
		// WHY: macOS silently drops GCDualSenseAdaptiveTrigger effect
		// commands in some states (the pad answers mode=Off / status=
		// FeedbackNoLoad), and a single setMode... call is not sticky —
		// proven-working third-party Mac software (re4-dualsense) re-applies
		// its effect from a 60 Hz timer every frame. We mirror that: store
		// the last commanded effect and re-apply on every _process tick.
		enum TriggerEffectKind { EffectOff = 0, EffectFeedback, EffectWeapon, EffectVibration };
		struct TriggerEffect {
			int kind = EffectOff;
			float a = 0.0f, b = 0.0f, c = 0.0f;
			bool active = false;
		};
		TriggerEffect effect_left;
		TriggerEffect effect_right;

		// Latest GCMotion sample (gyro rad/s, user accel in g, attitude
		// quaternion). Updated by update_motion() when GDScript polls.
		bool motion_valid = false;
		float motion_gyro[3] = {0, 0, 0};
		float motion_accel[3] = {0, 0, 0};
		float motion_grav[3] = {0, 0, 0};
		float motion_attitude[4] = {0, 0, 0, 1};

		// --- Mic-button HID sniffing --------------------------------------
		// GameController's gamepad profile has no property for the DualSense
		// mute button, so the button state is sniffed from the pad's raw HID
		// input collection with a PRIVATE IOHIDManager. This is input-only:
		// the device is never opened for output and the manager is never
		// scheduled for device-claiming (unlike hidapi's hid_open, which
		// seized the device from Godot). Usage page 0x000C, usage 0x00CD
		// (Consumer: "Mute"/mic-mute toggle).
		IOHIDManagerRef mic_hid_manager = nullptr;
		// Cached element whose usage == 0x00CD (found lazily on first poll).
		IOHIDElementRef mic_element = nullptr;
		// Last integer value reported for that element; -1 = unknown.
		int mic_value = -1;
		// Diagnostic counter: consumer-page values on non-cached elements.
		int mic_other_hits = 0;
		// Frames since the last census retry; drives the ~1 Hz re-scan until
		// the 0x00CD element appears.
		int mic_census_timer = 0;
		// Frames until the next CoreAudio probe for a DualSense audio device.
		int mic_audio_timer = 0;
		// macOS routes the pad's mic-mute state through the audio stack: the
		// BT "Headset" HID interface never streams the 0x00CD value and the
		// pad firmware does not even toggle its orange LED on press — the
		// system consumes the toggle on its own audio input device. Poll that
		// device's mute property instead of (or in addition to) HID.
		// Over BT macOS registers the pad as MULTIPLE audio devices (a
		// mic-side and a headset-side "DualSense Wireless Controller").
		// Poll BOTH; whichever flips on button press carries the state.
		AudioObjectID mic_audio_id = kAudioObjectUnknown;
		AudioObjectID mic_audio_id_alt = kAudioObjectUnknown;
		// One-shot diagnostic throttles.
		int mic_audio_probe_hits = 0;
		int mic_audio_dump_done = 0;
		// Last polled raw mute value per (device, scope) pair — for the diag
		// line showing which object actually changes on press.
		int mic_audio_last_raw[4] = {-2, -2, -2, -2};

		// --- Touchpad (raw HID input reports) --------------------------------
		// GameController's gamepad profile has no touchpad property, so the
		// touch data is parsed from the pad's raw input reports through a
		// PRIVATE input-only IOHIDManager (same pattern as the mic watcher).
		// macOS hands us the flattened BT report (77 bytes) with the common
		// payload starting at byte 0 (kernel dualsense_input_report layout):
		//   [0..5] sticks  [6] seq  [7..10] buttons  [11..14] reserved
		//   [15..20] gyro  [21..26] accel  [27..30] timestamp  [31] reserved
		//   [32..39] touch points[2]  [40..51] reserved  [52..54] status
		//   [55..62] reserved  [..] CRC32-LE (seed 0xA1)
		// Touch point layout (hid-playstation.c dualsense_touch_point):
		//   contact: bit7 = inactive
		//   x = b1 | ((b2 & 0x0F) << 8),  y = (b2 >> 4) | (b3 << 4)
		//   resolution 1920 x 1080
		// Touchpad click = buttons[2] (byte 9) bit1.
		IOHIDManagerRef touch_hid_manager = nullptr;
		bool touch_seen = false;      // got at least one real BT report
		bool touch_valid = false;     // latest sample parsed + decoded
		// Per-point state: active flag + decoded x/y in pad coordinates.
		bool touch_active[2] = {false, false};
		int touch_x[2] = {0, 0};
		int touch_y[2] = {0, 0};
		bool touch_click = false;     // touchpad button state
		// Diagnostics: reports seen/rejected.
		int touch_reports = 0;
		int touch_rejects = 0;
		// Manager matching the REAL pad (VID 0x054C / PID 0x0CE6). Its
		// input reports are the genuine BT 0x31 frames (id, seq, 63-byte
		// common block, crc32) and DO carry both touch points and the
		// touchpad click bit — verified with a live capture. The old
		// 52-byte locationID-1 stream was a GameController-flattened
		// virtual device whose bytes 33..40 were noise; it is not used.
		// Feature report 0x21 does NOT exist on this pad (the live
		// report descriptor has no 0x21/0x2E feature; reads return
		// kIOReturnUnsupported), so no feature polling.

		// --- Built-in speaker ------------------------------------------------
		// Two layers, matching the Linux kernel hid-playstation.c driver:
		//  1) HID routing flags in the 0x02 (USB) / 0x31 (BT) output report —
		//     the pad's DAC/speaker amp stays powered down until
		//     audio_control routes the right channel to the speaker and the
		//     speaker path is un-muted (this is why macOS CoreAudio routing
		//     alone was silent).
		//  2) CoreAudio playback: the pad enumerates as a 4ch/48 kHz USB
		//     audio device; we set it as the default output and play a tone.
		AudioObjectID speaker_device_id = kAudioObjectUnknown;
		AudioObjectID saved_default_output = kAudioObjectUnknown;
		// HID routing state (hid-playstation.c, dualsense_enable_spkjack /
		// dualsense_mute_spkjack):
		bool speaker_hid_enabled = false;
		int speaker_hid_volume = 100;   // accepted range [0x3d..0x64] per kernel
		// Private IOHIDManager used ONLY for output reports to the pad (the
		// mic watcher owns its own manager). Never claims exclusive access —
		// GameController keeps ownership of input.
		IOHIDManagerRef spk_hid_manager = nullptr;

		struct TestToneBuf {
			float *p = nullptr;
			~TestToneBuf() { delete[] p; }
		} _test_tone;
		float *&test_samples = _test_tone.p;  // pre-baked 440 Hz test tone
		UInt32 test_samples_bytes = 0;
		std::atomic<int> test_cb_hits{0};      // render callbacks fired (diag)
		// Diagnostic throttle for route changes.
		int speaker_route_hits = 0;

		// macOS drops single setModeOff commands far more often than it drops
		// effect commands (the pad happily stays in Feedback/Weapon mode).
		// When a side is commanded OFF, re-push setModeOff for a short burst
		// of frames so the release reliably lands. Countdown in ticks (~60/s).
		int off_hold_left = 0;
		int off_hold_right = 0;

		// Serial queue: GCController notification callbacks arrive on the
		// main thread; GDScript method calls arrive on Godot's main thread
		// too, but CHHapticEngine callbacks are not — guard all haptics
		// state with this mutex.
		std::mutex haptics_mutex;

		// Notification observer tokens (removed in the destructor).
		NSMutableArray *observers = nil;
		bool auto_attach_armed = false;
		std::thread *scan_thread = nullptr;
		std::atomic<bool> stop_scan{false};

		// Liveness flag for the mic HID input-value callback (which the IOKit
		// HID run-loop source can still invoke briefly after teardown). Like
		// alive_flag it lives in a leaked heap cell so a late callback can
		// check it safely.
		std::atomic<bool> *mic_alive = new std::atomic<bool>(true);

		// Same liveness pattern for the touchpad HID input-value callback.
		std::atomic<bool> *touch_alive = new std::atomic<bool>(true);

		// Liveness flag for blocks the scan thread queues on the main queue.
		// Allocated in a SEPARATE heap cell (deliberately leaked) so a block
		// that runs after Impl was deleted can still check it safely. The
		// destructor sets it false before joining the scan thread.
		std::atomic<bool> *alive_flag = new std::atomic<bool>(true);

		// Idempotent: register the connect/disconnect notification observers
		// and start a low-rate background scan thread. Called from
		// connect_dualsense() even when no pad was found, so a controller
		// that appears LATER (re-pairing, USB plug-in, wake from sleep)
		// attaches itself without any Godot restart.
		void arm_auto_attach() {
			if (auto_attach_armed) {
				return;
			}
			auto_attach_armed = true;
			alive_flag->store(true, std::memory_order_relaxed);

			// Block-based observers. Impl* is captured by value; the
			// destructor removes these observers (and joins the scan thread)
			// before Impl is deleted, so the raw pointer can never outlive
			// the object it points to.
			DualSenseTriggers::Impl *raw_impl = this;
			observers = [NSMutableArray array];
			id connect_obs =
				[[NSNotificationCenter defaultCenter]
					 addObserverForName:GCControllerDidConnectNotification
								 object:nil
								  queue:[NSOperationQueue mainQueue]
							 usingBlock:^(NSNotification *note) {
								 DualSenseTriggers::Impl *s = raw_impl;
								 GCController *c = note.object;
								 // Only react to DualSense-class pads.
								 if (!is_dualsense_controller(c)) {
									 return;
								 }
								 // ALWAYS attach the freshly-notified instance:
								 // in embedded-editor runs macOS can hand out
								 // multiple GCController objects for the same
								 // physical pad, and the one in the connect
								 // notification is the LIVE one that actually
								 // delivers output. attach() is idempotent for
								 // the same object and re-sends effects when
								 // the object changes.
								 s->attach(c);
								 UtilityFunctions::print("DualSenseTriggers: controller connected (auto-attach, attached=" +
									 String::num(c.attachedToDevice ? 1 : 0) + ")");
							 }];
			// GameController delivers haptic/output entitlements through the
			// CURRENT controller per app. If another app (e.g. the Godot
			// editor, which also reads the pad via GCController) owns the
			// pad's current-controller slot, our setMode commands are
			// silently dropped — the pad then reports mode=Off. React to
			// "we became current" by claiming the pad explicitly.
			id current_obs =
				[[NSNotificationCenter defaultCenter]
					 addObserverForName:GCControllerDidBecomeCurrentNotification
								 object:nil
								  queue:[NSOperationQueue mainQueue]
							 usingBlock:^(NSNotification *note) {
								 DualSenseTriggers::Impl *s = raw_impl;
								 GCController *c = note.object;
								 if (s->find_dualsense() != c) {
									 return;
								 }
								 // NOTE: do NOT touch playerIndex here — toggling
								 // it tears down the GameController session and
								 // makes macOS re-present the pad as a new
								 // GCController object, which invalidates the
								 // effects we already commanded (pad then
								 // reports mode=Off). Just re-attach if needed.
								 if (s->controller != c) {
									 s->attach(c);
								 }
								 UtilityFunctions::print("DualSenseTriggers: became current controller");
							 }];
			if (current_obs) {
				[observers addObject:current_obs];
			}
			id disconnect_obs =
				[[NSNotificationCenter defaultCenter]
					 addObserverForName:GCControllerDidDisconnectNotification
								 object:nil
								  queue:[NSOperationQueue mainQueue]
							 usingBlock:^(NSNotification *note) {
								 DualSenseTriggers::Impl *s = raw_impl;
								 GCController *c = note.object;
								 if (s->controller != c) {
									 return;
								 }
								 s->stop_all();
								 s->invalidate_haptics("controller disconnected");
								 s->detach();
								 UtilityFunctions::print("DualSenseTriggers: controller disconnected");
							 }];
			if (connect_obs) {
				[observers addObject:connect_obs];
			}
			if (disconnect_obs) {
				[observers addObject:disconnect_obs];
			}

			// Background safety net: GCControllerDidConnectNotification is
			// reliable, but a pad that was already connected before the
			// observers were armed (or one the notification service missed)
			// is picked up by this 1-second poll. The scan only reads
			// GCController.controllers and never mutates state directly;
			// attaching is marshalled onto the main queue.
			stop_scan = false;
			scan_thread = new std::thread([raw_impl]() {
				while (!raw_impl->stop_scan.load(std::memory_order_relaxed)) {
					std::this_thread::sleep_for(std::chrono::milliseconds(1000));
					if (raw_impl->stop_scan.load(std::memory_order_relaxed)) {
						break;
					}
					if (raw_impl->connected()) {
						continue;
					}
					GCController *found = nil;
					@autoreleasepool {
						found = raw_impl->find_dualsense();
					}
					if (found == nil) {
						continue;
					}
					GCController *controller_copy = found;
					// The liveness flag lives in a separate heap cell that
					// the destructor sets false but never frees, so blocks
					// already queued on the main queue can check it safely
					// even after Impl itself has been deleted. Capture the
					// pointer by value explicitly (the thread lambda must not
					// capture `this`).
					std::atomic<bool> *alive = raw_impl->alive_flag;
					dispatch_async(dispatch_get_main_queue(), ^{
						if (!alive->load(std::memory_order_relaxed)) {
							return; // node destroyed before this ran
						}
						if (raw_impl->connected()) {
							return;
						}
						bool same = (raw_impl->find_dualsense() == controller_copy);
						if (!same) {
							return; // pad vanished mid-flight
						}
						raw_impl->attach(controller_copy);
						UtilityFunctions::print("DualSenseTriggers: controller connected (background scan)");
					});
				}
			});
		}

		// Connected = we hold a controller reference. NOTE: do NOT gate on
		// controller.attachedToDevice — it is frequently false even for a
		// healthy USB/BT connection on macOS 27.x, while adaptive trigger
		// and haptics calls work fine.
		bool connected() const {
			return controller != nil;
		}

		// --- controller lifecycle -------------------------------------------

		// Scan [GCController controllers] for a DualSense-class pad.
		// Returns the controller or nil.
		static bool is_dualsense_controller(GCController *c) {
			// extendedGamepad is non-nil for any gamepad-profile pad.
			GCExtendedGamepad *pad = c.extendedGamepad;
			if (pad == nil) {
				return false;
			}
			// A DualSense presents itself as a GCDualSenseGamepad when
			// the system supports adaptive triggers for it. Fall back to
			// the product category string for Edge / unusual profiles.
			if ([pad isKindOfClass:[GCDualSenseGamepad class]]) {
				return true;
			}
			NSString *cat = c.productCategory;
			if (cat != nil &&
				([cat isEqualToString:GCProductCategoryDualSense] ||
					[cat localizedCaseInsensitiveContainsString:@"dualsense"])) {
				return true;
			}
			return false;
		}

		GCController *find_dualsense() {
			// Prefer an ATTACHED controller instance. In embedded-editor
			// runs macOS can present MULTIPLE GCController objects for the
			// same physical pad; only the attached/current one delivers
			// output — commands to a shadow instance are silently dropped
			// (pad reports mode=Off). Scan twice: attached first.
			for (GCController *c in GCController.controllers) {
				if (c.attachedToDevice && is_dualsense_controller(c)) {
					return c;
				}
			}
			for (GCController *c in GCController.controllers) {
				if (is_dualsense_controller(c)) {
					return c;
				}
			}
			return nil;
		}

		void attach(GCController *c) {
			// Idempotent: the initial scan, the connect notification, and the
			// background poll can all race for the SAME pad. Re-attaching an
			// already-attached controller re-ran the self-test, whose final
			// setModeOff clobbered live trigger effects. No-op when this is
			// the controller we already serve.
			if (controller == c) {
				return;
			}
			bool was_attached = (controller != nil);
			NSString *old_transport = transport;
			controller = c;
			GCExtendedGamepad *pad = c.extendedGamepad;
			if ([pad isKindOfClass:[GCDualSenseGamepad class]]) {
				gamepad = (GCDualSenseGamepad *)pad;
			} else {
				gamepad = nil;
			}
			transport = detect_transport(true);
			UtilityFunctions::print("DualSenseTriggers: GameController attached to '" +
				String::utf8(c.vendorName ? c.vendorName.UTF8String : "?") + "' " +
				(gamepad ? String("with GCDualSenseGamepad adaptive triggers") : String("(no adaptive trigger profile)")) +
				(transport ? (" transport=" + String::utf8(transport.UTF8String)) : String()));
			// A transport change (e.g. switched from BT to USB, or the pad
			// re-enumerated on the new link) invalidates the CHHapticEngines:
			// they belong to the old session and keep failing to start
			// (CoreAudioKit error -4210 = vibration dead after plugging in
			// USB). Rebuild them lazily on the next vibration command.
			if (was_attached && old_transport != nil &&
					(transport == nil || old_transport == nil ||
					 ![old_transport isEqualToString:transport])) {
				const char *tr = (transport != nil) ? [transport UTF8String] : "unknown";
				std::string reason = std::string("transport changed to ") + tr;
				invalidate_haptics(reason.c_str());
			}
			// Arm the mic-button HID sniff (GameController has no mic-button
			// property; the raw consumer-audio usage 0x00CD lives on the
			// pad's HID input collection). Always armed — independent of the
			// startup self-check settings below.
			open_mic_hid();
			mic_census_timer = 30; // first census shortly after attach
			// Arm the touchpad watcher (raw input reports; GameController has
			// no touchpad property). Independent of the startup self-check.
			open_touch_hid();
			if (!startup_check) {
				// Startup check disabled by the user: no self-test and no
				// vibration ping. Re-attaching the same pad still re-sends
				// the currently commanded effects so they survive the swap.
				if (was_attached) {
					UtilityFunctions::print("DualSenseTriggers: re-attached new controller object for same pad — re-sending effects");
					selftest_phase = 0;
					selftest_timer = 0;
					set_effect(true, effect_right);
					set_effect(false, effect_left);
				}
				return;
			}
			if (was_attached) {
				// RE-ATTACH of the same physical pad. In embedded-editor
				// runs the initial GCController can be a DETACHED shadow
				// (attachedToDevice=0): macOS silently drops our output
				// commands on it (pad reports mode=Off). A later connect
				// notification delivers the live instance — re-send all
				// current effects to it and restart the self-test.
				UtilityFunctions::print("DualSenseTriggers: re-attached new controller object for same pad — re-sending effects");
				selftest_phase = 0;
				selftest_timer = 0;
				set_effect(true, effect_right);
				set_effect(false, effect_left);
				start_selftest();
			} else {
				// Kick off the adaptive-trigger self-test so the user
				// immediately sees (and feels) whether it actuates.
				start_selftest();
			}
			// NOTE: no foreground grabbing on attach (removed at the user's
			// request — the window used to force itself on top). macOS can
			// still drop trigger commands while the app is not frontmost;
			// the per-frame re-apply keeps effects alive once focus returns.
			// Arm the one-shot post-attach verification (~2.5s from now):
			// re-send the effect and report the pad's actual mode, so we
			// can tell whether commands land on THIS controller instance.
			verify_timer = 150;
			verify_report_timer = 0;
			// Fire the vibration startup ping immediately at attach, next
			// to the adaptive-trigger self-test: a barely-there pulse that
			// also warms up the haptic handles.
			fire_haptics_ping();
		}

		void detach() {
			controller = nil;
			gamepad = nil;
			transport = nil;
			close_mic_hid();
			close_touch_hid();
		}

		// Transport changed (USB plug/unplug, BT reconnect): the existing
		// CHHapticEngines belong to the OLD transport/session and will keep
		// failing to start (CoreAudioKit error -4210). Stop everything, drop
		// the engines, and bump the generation so ensure_engines() rebuilds
		// them against the new session on the next vibration command.
		void invalidate_haptics(const char *reason) {
			{
				std::lock_guard<std::mutex> lock(haptics_mutex);
				safe_stop_player(player_right);
				safe_stop_player(player_left);
				safe_stop_engine(engine_right);
				if (engine_left != engine_right) {
					safe_stop_engine(engine_left);
				}
				engine_right = nil;
				engine_left = nil;
				player_right = nil;
				player_left = nil;
				right_started = false;
				left_started = false;
				engines_running = false;
				intensity_right = 0.0f;
				intensity_left = 0.0f;
				haptics_generation++;
			}
			UtilityFunctions::print(String("DualSenseTriggers: haptics engines invalidated (") +
				String::utf8(reason) + String(") - will rebuild on next vibration"));
		}

		// -------------------------------------------------------------------
		// Mic-button HID sniffing (private input-only IOHIDManager).
		// -------------------------------------------------------------------

		// Input-value callback: stash the value whenever a value arrives for
		// the cached 0x00CD element. Runs on the main run loop (the manager
		// is scheduled there).
		static void mic_hid_value_callback(void *context, IOReturn result,
				void *sender, IOHIDValueRef value) {
			(void)result;
			(void)sender;
			DualSenseTriggers::Impl *s = (DualSenseTriggers::Impl *)context;
			if (s == nullptr || !s->mic_alive->load(std::memory_order_relaxed)) {
				return;
			}
			IOHIDElementRef element = IOHIDValueGetElement(value);
			int64_t v = (int64_t)IOHIDValueGetIntegerValue(value);
			if (element == s->mic_element) {
				if (s->mic_value != (int)v) {
					s->mic_value = (int)v;
					// One-shot diagnostic: did the press actually arrive?
					UtilityFunctions::print(String("DualSenseTriggers diag: mic button HID value changed -> ") +
						String::num((int64_t)v));
				}
			} else {
				// Diagnostic: log consumer-page activity on OTHER elements so
				// a button reported under a different usage is visible.
				uint32_t page = IOHIDElementGetUsagePage(element);
				if (page == 0x000C) {
					s->mic_other_hits++;
					if (s->mic_other_hits <= 10) {
						UtilityFunctions::print(String("DualSenseTriggers diag: other consumer usage 0x") +
							String::num_uint64(IOHIDElementGetUsage(element), 16) +
							String(" value=") + String::num((int64_t)v));
					}
				}
			}
		}

		// Lazily find the input element with consumer-page usage 0x00CD
		// (mic mute) among the attached DualSense HID devices and arm the
		// private input-only manager. Safe to call repeatedly.
		void open_mic_hid() {
			if (mic_hid_manager != nullptr) {
				return;
			}
			mic_hid_manager = IOHIDManagerCreate(kCFAllocatorDefault, kIOHIDManagerOptionNone);
			if (mic_hid_manager == nullptr) {
				return;
			}
			// Match only Sony DualSense-class pads. Input-only: the manager
			// is NOT opened with any claim/transaction and the device is
			// never opened for output, so GameController/Godot keep full
			// control of the pad.
			// Match ALL devices (no dictionary). Over Bluetooth, macOS
			// registers the pad as a single generic "Gamepad" IOHIDDevice
			// that carries NO VendorID/ProductID top-level properties (the
			// ids only exist inside its report descriptor / child nodes), so
			// VID/PID matching never matched anything. The element scan
			// below filters for the mic-mute usage (0x00CD) instead, which
			// is specific enough on its own. Passing nullptr enumerates all
			// devices (the open result is logged below regardless — on this
			// SDK IOHIDManagerOpen still reports kIOReturnNotOpen while the
			// manager functions: device matching + value callbacks work).
			IOHIDManagerSetDeviceMatching(mic_hid_manager, nullptr);

			IOHIDManagerRegisterInputValueCallback(mic_hid_manager,
				mic_hid_value_callback, this);
			// Explicitly match ALL element values: without this the default
			// matcher filtered the consumer-page (0x000C) element values out
			// before they reached the callback (the mic-button presses never
			// arrived).
			IOHIDManagerSetInputValueMatching(mic_hid_manager, nullptr);
			IOHIDManagerScheduleWithRunLoop(mic_hid_manager,
				CFRunLoopGetMain(), kCFRunLoopCommonModes);
			IOHIDManagerOpen(mic_hid_manager, kIOHIDManagerOptionNone);
			mic_value = -1;
			mic_element = nullptr;
			// The census runs lazily from tick() since device matching can
			// complete asynchronously.
			mic_census_timer = 60;
		}

		// Scan the manager's devices for a 0x00CD element (one shot per
		// manager generation). Logs what it finds so the mapping can be
		// confirmed against the physical mute button.
		void mic_hid_census() {
			if (mic_hid_manager == nullptr) {
				return;
			}
			CFSetRef devices = IOHIDManagerCopyDevices(mic_hid_manager);
			if (devices == nullptr || CFSetGetCount(devices) == 0) {
				if (devices) {
					CFRelease(devices);
				}
				return; // devices not enumerated yet; retry next census
			}
			int found = 0;
			String out;
			CFIndex count = CFSetGetCount(devices);
			IOHIDDeviceRef refs[16];
			if (count > 16) {
				count = 16;
			}
			CFSetGetValues(devices, (const void **)refs);
			for (CFIndex i = 0; i < count; i++) {
				IOHIDDeviceRef dev = refs[i];
				// Diagnostic: identify each matched device by its HID product
				// name so we can see which interface carries the audio usages.
				CFStringRef prod = (CFStringRef)IOHIDDeviceGetProperty(dev, CFSTR(kIOHIDProductKey));
				char pbuf[96] = {0};
				String dev_name = "?";
				if (prod && CFStringGetCString(prod, pbuf, sizeof(pbuf), kCFStringEncodingUTF8)) {
					dev_name = String::utf8(pbuf);
				}
				CFArrayRef elements = IOHIDDeviceCopyMatchingElements(
					dev, nullptr, kIOHIDOptionsTypeNone);
				if (elements == nullptr) {
					UtilityFunctions::print(String("DualSenseTriggers diag: census dev '") + dev_name + String("' — no elements"));
					continue;
				}
				CFIndex n = CFArrayGetCount(elements);
				String consumer;
				int total = 0;
				for (CFIndex j = 0; j < n; j++) {
					IOHIDElementRef el = (IOHIDElementRef)CFArrayGetValueAtIndex(elements, j);
					uint32_t page = IOHIDElementGetUsagePage(el);
					uint32_t usage = IOHIDElementGetUsage(el);
					total++;
					if (page == 0x000C) {
						if (!consumer.is_empty()) {
							consumer += ", ";
						}
						consumer += String::num_uint64(usage, 16);
						if (usage == 0x00CD && mic_element == nullptr) {
							mic_element = (IOHIDElementRef)CFRetain(el);
							found++;
						}
					}
				}
				CFRelease(elements);
				UtilityFunctions::print(String("DualSenseTriggers diag: census dev '") + dev_name +
					String("' elements=") + String::num(total) +
					(consumer.is_empty() ? String(" consumer=[]") : String(" consumer=[") + consumer + "]"));
			}
			CFRelease(devices);
			if (mic_element != nullptr) {
				UtilityFunctions::print("DualSenseTriggers diag: mic-button ready — 0x00CD element cached");
			}
		}

		// -------------------------------------------------------------------
		// Touchpad parsing (raw HID input reports, private input-only manager).
		// -------------------------------------------------------------------

		// Parse one raw input report from the REAL pad and update the touch
		// state. The VID/PID-matched manager delivers the genuine Bluetooth
		// 0x31 frames: [id=0x31, seq, common block (63 bytes), crc32 (4)]
		// = 77 bytes total. This was verified against a live capture
		// (/tmp/realcap_touch.log, 719 reports): with the pad untouched the
		// touch-point bytes are static (point0 = 8d 79 06 00, point1 =
		// 84 8d 01 00, both contact bytes have bit7 set = inactive) and
		// buttons2 bit1 (touchpad click) stays 0 across every report.
		//
		// Common-block layout (matches hid-playstation.c
		// dualsense_input_report, offsets relative to the common block):
		//   [8]  buttons[2]: bit1 = touchpad button (click)
		//   [31..34] touch point 0: contact, x_lo, x_hi:y_lo, y_hi
		//   [35..38] touch point 1: same layout
		// Touch point: contact bit7 = inactive; x = x_lo | ((y_lo & 0x0F)
		// << 8); y = (x_hi) | (y_hi << 4). Resolution 1920 x 1080.
		// (b2 = x_hi:4 | y_lo:4, b3 = y_hi:8 — i.e. x = b1 | ((b2 & 0x0F)
		// << 8), y = (b2 >> 4) | (b3 << 4).)
		void touch_parse_report(const unsigned char *b, CFIndex len) {
			// Real BT frame: id + seq + 63-byte common + crc32.
			if (len != 77) {
				++touch_rejects;
				return;
			}
			const unsigned char *c = b + 2; // skip report id + seq number
			if (!touch_seen) {
				touch_seen = true;
				UtilityFunctions::print(
					"DualSenseTriggers touch: real BT input stream armed (77-byte reports)");
			}
			++touch_reports;
			// Touchpad click: buttons[2] bit1.
			bool click = (c[8] & 0x02) != 0;
			if (click != touch_click) {
				touch_click = click;
				UtilityFunctions::print(String("DualSenseTriggers touch: click ") +
					(click ? "DOWN" : "UP"));
			}
			// Touch points.
			bool any_active = false;
			for (int p = 0; p < 2; p++) {
				const unsigned char *pt = c + 31 + p * 4;
				bool active = (pt[0] & 0x80) == 0;
				if (active) {
					int x = (int)pt[1] | (((int)pt[2] & 0x0F) << 8);
					int y = ((pt[2] >> 4) & 0x0F) | ((int)pt[3] << 4);
					if (x > 1920) x = 1920;
					if (y > 1080) y = 1080;
					touch_active[p] = true;
					touch_x[p] = x;
					touch_y[p] = y;
					any_active = true;
				} else {
					touch_active[p] = false;
				}
			}
			touch_valid = true;
			(void)any_active; // no edge logging: the 3D view consumes the
			                  // state at 30 Hz; console spam is not wanted
		}

		static void touch_hid_value_callback(void *context, IOReturn result,
				void *sender, IOHIDValueRef value) {
			(void)result; (void)sender;
			DualSenseTriggers::Impl *s = (DualSenseTriggers::Impl *)context;
			if (s == nullptr || !s->touch_alive->load(std::memory_order_relaxed)) {
				return;
			}
			CFIndex len = IOHIDValueGetLength(value);
			const unsigned char *b = IOHIDValueGetBytePtr(value);
			if (b == nullptr || len == 0) {
				++s->touch_rejects;
				return;
			}
			// The VID/PID-matched manager only delivers the pad's own
			// reports; the length check in the parser gates the rest.
			s->touch_parse_report(b, len);
		}

		// Arm the private input-only touch manager, matched to the REAL
		// pad (VID 0x054C / PID 0x0CE6). Its reports are the genuine BT
		// 0x31 input frames carrying touch points and the touchpad click
		// bit. Input-only: the manager is never opened for output and
		// devices are never claimed, so GameController keeps full control.
		void open_touch_hid() {
			if (touch_hid_manager != nullptr) {
				return;
			}
			touch_hid_manager = IOHIDManagerCreate(kCFAllocatorDefault,
				kIOHIDManagerOptionNone);
			if (touch_hid_manager == nullptr) {
				return;
			}
			CFMutableDictionaryRef match = CFDictionaryCreateMutable(
				kCFAllocatorDefault, 2, &kCFTypeDictionaryKeyCallBacks,
				&kCFTypeDictionaryValueCallBacks);
			int32_t vid = 0x054C, pid = 0x0CE6;
			CFDictionarySetValue(match, CFSTR("VendorID"),
				CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &vid));
			CFDictionarySetValue(match, CFSTR("ProductID"),
				CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &pid));
			IOHIDManagerSetDeviceMatching(touch_hid_manager, match);
			CFRelease(match);
			IOHIDManagerRegisterInputValueCallback(touch_hid_manager,
				touch_hid_value_callback, this);
			IOHIDManagerSetInputValueMatching(touch_hid_manager, nullptr);
			IOHIDManagerScheduleWithRunLoop(touch_hid_manager,
				CFRunLoopGetMain(), kCFRunLoopCommonModes);
			IOReturn r = IOHIDManagerOpen(touch_hid_manager,
				kIOHIDManagerOptionNone);
			if (r != kIOReturnSuccess) {
				// Known SDK quirk: open can report kIOReturnNotOpen on this
				// macOS build while matching + value callbacks still work
				// (same as the mic manager). Log once and continue.
				UtilityFunctions::print(String("DualSenseTriggers: touch HID manager open ") +
					String::num((int64_t)r) + " (callbacks may still fire)");
			}
			UtilityFunctions::print("DualSenseTriggers: touchpad HID watcher armed");
		}

		void close_touch_hid() {
			if (touch_hid_manager != nullptr) {
				IOHIDManagerUnscheduleFromRunLoop(touch_hid_manager,
					CFRunLoopGetMain(), kCFRunLoopCommonModes);
				IOHIDManagerClose(touch_hid_manager, kIOHIDManagerOptionNone);
				CFRelease(touch_hid_manager);
				touch_hid_manager = nullptr;
			}
			touch_click = false;
			touch_active[0] = touch_active[1] = false;
		}

		// -------------------------------------------------------------------
		// CoreAudio mic-mute probe. Over Bluetooth macOS registers the pad
		// as an audio device ("Headset"/"DualSense Wireless Controller"
		// input) and CONSUMES the mic-mute button in the audio stack: the
		// BT HID interfaces never report the 0x00CD value change and the pad
		// firmware doesn't even light the orange LED on press. The system
		// flips the audio device's mute control instead, so we poll that
		// control (~4 Hz) and feed its state into mic_value.
		// -------------------------------------------------------------------
		static bool audio_matches_pad(CFStringRef name) {
			if (name == nullptr) {
				return false;
			}
			char buf[128] = {0};
			if (!CFStringGetCString(name, buf, sizeof(buf), kCFStringEncodingUTF8)) {
				return false;
			}
			String s = String::utf8(buf).to_lower();
			return s.contains("dualsense") || s.contains("wireless controller") ||
				s == "headset";
		}

		// One discovery pass: enumerate ALL audio devices and log their
		// names/manufacturer plus whether an input mute property exists, so
		// we can see exactly which object carries the pad's mic state.
		void audio_discovery_dump() {
			AudioObjectPropertyAddress devices_addr;
			devices_addr.mSelector = kAudioHardwarePropertyDevices;
			devices_addr.mScope = kAudioObjectPropertyScopeGlobal;
			devices_addr.mElement = kAudioObjectPropertyElementMain;
			UInt32 sz = 0;
			if (AudioObjectGetPropertyDataSize(kAudioObjectSystemObject,
					&devices_addr, 0, nullptr, &sz) != noErr || sz == 0) {
				return;
			}
			AudioObjectID ids[sz / sizeof(AudioObjectID)];
			if (AudioObjectGetPropertyData(kAudioObjectSystemObject,
					&devices_addr, 0, nullptr, &sz, ids) != noErr) {
				return;
			}
			AudioObjectPropertyAddress naddr, maddr2;
			naddr.mSelector = kAudioObjectPropertyName;
			naddr.mScope = kAudioObjectPropertyScopeGlobal;
			naddr.mElement = kAudioObjectPropertyElementMain;
			maddr2.mSelector = kAudioObjectPropertyManufacturer;
			maddr2.mScope = kAudioObjectPropertyScopeGlobal;
			maddr2.mElement = kAudioObjectPropertyElementMain;
			for (size_t i = 0; i < sz / sizeof(AudioObjectID); i++) {
				CFStringRef name = nullptr, man = nullptr;
				UInt32 nsz = sizeof(name);
				AudioObjectGetPropertyData(ids[i], &naddr,
					0, nullptr, &nsz, &name);
				AudioObjectGetPropertyData(ids[i], &maddr2,
					0, nullptr, &nsz, &man);
				char nbuf[128] = {0}, mbf[128] = {0};
				String n = "?", m = "?";
				if (name && CFStringGetCString(name, nbuf, sizeof(nbuf),
							kCFStringEncodingUTF8)) n = String::utf8(nbuf);
				if (man && CFStringGetCString(man, mbf, sizeof(mbf),
							kCFStringEncodingUTF8)) m = String::utf8(mbf);
				if (name) CFRelease(name);
				if (man) CFRelease(man);
				// Does this device expose an input mute property?
				AudioObjectPropertyAddress maddr;
				maddr.mSelector = kAudioDevicePropertyMute;
				maddr.mScope = kAudioObjectPropertyScopeInput;
				maddr.mElement = kAudioObjectPropertyElementMain;
				UInt32 msz = 0;
				kern_return_t kr = AudioObjectGetPropertyDataSize(ids[i],
					&maddr, 0, nullptr, &msz);
				bool has_in_mute = (kr == kAudioHardwareNoError && msz > 0);
				// Stream/format counts for context.
				UtilityFunctions::print(String("DualSenseTriggers diag: audio dev '") + n +
					String("' man='") + m + "' id=" + String::num((int64_t)ids[i]) +
					String(" input_mute=") + String::num(has_in_mute));
			}
		}

		void probe_audio_mute() {
			if (mic_audio_id == kAudioObjectUnknown) {
				// Look for the pad among ALL audio devices. Do NOT skip the
				// default output device: over BT macOS names the pad "Headset"
				// and it usually IS the default output once paired.
				AudioObjectPropertyAddress devices_addr;
				devices_addr.mSelector = kAudioHardwarePropertyDevices;
				devices_addr.mScope = kAudioObjectPropertyScopeGlobal;
				devices_addr.mElement = kAudioObjectPropertyElementMain;
				UInt32 sz = 0;
				if (AudioObjectGetPropertyDataSize(kAudioObjectSystemObject,
						&devices_addr, 0, nullptr, &sz) != noErr || sz == 0) {
					return;
				}
				AudioObjectID ids[sz / sizeof(AudioObjectID)];
				if (AudioObjectGetPropertyData(kAudioObjectSystemObject,
						&devices_addr, 0, nullptr, &sz, ids) != noErr) {
					return;
				}
				AudioObjectPropertyAddress naddr, maddr2;
				naddr.mSelector = kAudioObjectPropertyName;
				naddr.mScope = kAudioObjectPropertyScopeGlobal;
				naddr.mElement = kAudioObjectPropertyElementMain;
				maddr2.mSelector = kAudioObjectPropertyManufacturer;
				maddr2.mScope = kAudioObjectPropertyScopeGlobal;
				maddr2.mElement = kAudioObjectPropertyElementMain;
				for (size_t i = 0; i < sz / sizeof(AudioObjectID); i++) {
					CFStringRef name = nullptr, man = nullptr;
					UInt32 nsz = sizeof(name);
					AudioObjectGetPropertyData(ids[i], &naddr,
						0, nullptr, &nsz, &name);
					AudioObjectGetPropertyData(ids[i], &maddr2,
						0, nullptr, &nsz, &man);
					bool match = audio_matches_pad(man) || audio_matches_pad(name);
					if (name) CFRelease(name);
					if (man) CFRelease(man);
					if (!match) {
						continue;
					}
					// Keep both matching devices; poll each one's mute
					// property below — whichever flips on button press is
					// the one carrying the state.
					if (mic_audio_id == kAudioObjectUnknown) {
						mic_audio_id = ids[i];
					} else if (mic_audio_id_alt == kAudioObjectUnknown) {
						mic_audio_id_alt = ids[i];
					}
				}
				if (mic_audio_id == kAudioObjectUnknown) {
					return;
				}
				UtilityFunctions::print(String("DualSenseTriggers diag: pad audio devices id=") +
					String::num((int64_t)mic_audio_id) +
					(mic_audio_id_alt != kAudioObjectUnknown
						? String(", alt=") + String::num((int64_t)mic_audio_id_alt)
						: String()));
			}
			// Poll the mute property (input scope first, then output scope)
			// on every matching pad device. Any read that CHANGES since the
			// last poll drives mic_value and prints a diag line (this is the
			// "button bytes" dump for the CoreAudio path — it shows exactly
			// which device/scope flips when MIC is pressed).
			int changed = 0;
			for (int d = 0; d < 2; d++) {
				AudioObjectID dev_id = (d == 0) ? mic_audio_id : mic_audio_id_alt;
				if (dev_id == kAudioObjectUnknown) {
					continue;
				}
				for (int scope_out = 0; scope_out < 2; scope_out++) {
					int slot = d * 2 + scope_out;
					AudioObjectPropertyAddress maddr;
					maddr.mSelector = kAudioDevicePropertyMute;
					maddr.mScope = scope_out == 0
						? kAudioObjectPropertyScopeInput
						: kAudioObjectPropertyScopeOutput;
					maddr.mElement = kAudioObjectPropertyElementMain;
					UInt32 msz = sizeof(UInt32);
					UInt32 muted = 0;
					if (AudioObjectGetPropertyData(dev_id, &maddr, 0,
								nullptr, &msz, &muted) != kAudioHardwareNoError) {
						mic_audio_last_raw[slot] = -1; // property absent
						continue;
					}
					int iv = muted ? 1 : 0;
					if (mic_audio_last_raw[slot] != iv) {
						mic_audio_last_raw[slot] = iv;
						UtilityFunctions::print(String(
							"DualSenseTriggers diag: mute dev=") +
							String::num((int64_t)dev_id) +
							String(scope_out == 0 ? " scope=in" : " scope=out") +
							String(" val=") + String::num(iv));
					}
					// The mic-mute button mutes the INPUT mic: track the
					// input-scope readings as the button state.
					if (scope_out == 0 && iv != mic_value) {
						mic_value = iv;
						changed++;
					}
				}
			}
			if (changed) {
				UtilityFunctions::print(String("DualSenseTriggers: mic button -> ") +
					String::num(mic_value));
			}
		}

		// -------------------------------------------------------------------
		// Built-in speaker routing. The DualSense shows up as a CoreAudio
		// OUTPUT device ("DualSense Wireless Controller" / "Headset", Sony)
		// when connected over USB-C. macOS has no per-process output
		// routing, so "play through the pad" = make it the system default
		// output device, then play the test sound with AudioServices (which
		// follows the default output). restore_default_output() puts the
		// user's previous device back.
		// -------------------------------------------------------------------
		// CoreAudio's private "device is running" selector ('rnng').
		static constexpr AudioObjectPropertySelector kDevRunning = 'rnng';

		// Read a CoreAudio device's UID (kAudioDevicePropertyDeviceUID).
		// AudioQueue channel assignments reference devices by this UID.
		static bool audio_device_uid(AudioObjectID dev_id, String &out_uid) {
			AudioObjectPropertyAddress uaddr;
			uaddr.mSelector = kAudioDevicePropertyDeviceUID;
			uaddr.mScope = kAudioObjectPropertyScopeGlobal;
			uaddr.mElement = kAudioObjectPropertyElementMain;
			CFStringRef uid = nullptr;
			UInt32 sz = sizeof(uid);
			OSStatus st = AudioObjectGetPropertyData(dev_id, &uaddr, 0,
				nullptr, &sz, &uid);
			if (st == noErr && uid != nullptr) {
				const char *cstr = CFStringGetCStringPtr(uid,
					kCFStringEncodingUTF8);
				out_uid = cstr != nullptr ? String::utf8(cstr) : String();
				if (cstr == nullptr) {
					// Slow path: copy into a buffer.
					char buf[256];
					if (CFStringGetCString(uid, buf, sizeof(buf),
							kCFStringEncodingUTF8)) {
						out_uid = String::utf8(buf);
					}
				}
				CFRelease(uid);
				return out_uid.length() > 0;
			}
			return false;
		}

		static bool is_sony_audio_device(AudioObjectID dev_id) {
			AudioObjectPropertyAddress naddr, maddr;
			naddr.mSelector = kAudioObjectPropertyName;
			naddr.mScope = kAudioObjectPropertyScopeGlobal;
			naddr.mElement = kAudioObjectPropertyElementMain;
			maddr.mSelector = kAudioObjectPropertyManufacturer;
			maddr.mScope = kAudioObjectPropertyScopeGlobal;
			maddr.mElement = kAudioObjectPropertyElementMain;
			CFStringRef name = nullptr, man = nullptr;
			UInt32 nsz = sizeof(name);
			AudioObjectGetPropertyData(dev_id, &naddr, 0, nullptr, &nsz, &name);
			AudioObjectGetPropertyData(dev_id, &maddr, 0, nullptr, &nsz, &man);
			bool match = audio_matches_pad(man) || audio_matches_pad(name);
			if (name) CFRelease(name);
			if (man) CFRelease(man);
			return match;
		}

		// Read (and optionally clear) a device's mute flag + master volume.
		// Returns -1 when the property is unavailable.
		static double read_device_mute_volume(AudioObjectID dev_id) {
			AudioObjectPropertyAddress maddr, vaddr;
			maddr.mSelector = kAudioDevicePropertyMute;
			maddr.mScope = kAudioObjectPropertyScopeOutput;
			maddr.mElement = kAudioObjectPropertyElementMain;
			vaddr.mSelector = kAudioDevicePropertyVolumeScalar;
			vaddr.mScope = kAudioObjectPropertyScopeOutput;
			vaddr.mElement = kAudioObjectPropertyElementMain;
			UInt32 mute = 0;
			UInt32 msz = sizeof(mute);
			AudioObjectGetPropertyData(dev_id, &maddr, 0, nullptr, &msz, &mute);
			float vol = -1.0f;
			UInt32 vsz = sizeof(vol);
			AudioObjectGetPropertyData(dev_id, &vaddr, 0, nullptr, &vsz, &vol);
			if (mute == 0 && vol < 0.0f) {
				return -1.0;  // neither property present
			}
			return (double)mute * 1000.0 + (vol < 0.0f ? 0.0 : vol);
		}

		// Enumerate output-capable audio devices matching the pad; log each
		// with its channel count / sample rate so USB routing can be tested.
		void speaker_list_devices() {
			AudioObjectPropertyAddress devices_addr;
			devices_addr.mSelector = kAudioHardwarePropertyDevices;
			devices_addr.mScope = kAudioObjectPropertyScopeGlobal;
			devices_addr.mElement = kAudioObjectPropertyElementMain;
			UInt32 sz = 0;
			if (AudioObjectGetPropertyDataSize(kAudioObjectSystemObject,
					&devices_addr, 0, nullptr, &sz) != noErr || sz == 0) {
				UtilityFunctions::print("DualSenseTriggers diag: speaker list — no audio devices at all");
				return;
			}
			AudioObjectID ids[sz / sizeof(AudioObjectID)];
			if (AudioObjectGetPropertyData(kAudioObjectSystemObject,
					&devices_addr, 0, nullptr, &sz, ids) != noErr) {
				return;
			}
			for (size_t i = 0; i < sz / sizeof(AudioObjectID); i++) {
				if (!is_sony_audio_device(ids[i])) {
					continue;
				}
				// Output streams?
				AudioObjectPropertyAddress saddr;
				saddr.mSelector = kAudioDevicePropertyStreams;
				saddr.mScope = kAudioObjectPropertyScopeOutput;
				saddr.mElement = kAudioObjectPropertyElementMain;
				UInt32 ssz = 0;
				AudioObjectGetPropertyDataSize(ids[i], &saddr, 0, nullptr, &ssz);
				int n_streams = (int)(ssz / sizeof(AudioObjectID));
				// Name for the log line.
				AudioObjectPropertyAddress naddr;
				naddr.mSelector = kAudioObjectPropertyName;
				naddr.mScope = kAudioObjectPropertyScopeGlobal;
				naddr.mElement = kAudioObjectPropertyElementMain;
				CFStringRef name = nullptr;
				UInt32 nsz = sizeof(name);
				AudioObjectGetPropertyData(ids[i], &naddr, 0, nullptr, &nsz, &name);
				char nbuf[128] = {0};
				String nm = "?";
				if (name && CFStringGetCString(name, nbuf, sizeof(nbuf),
							kCFStringEncodingUTF8)) nm = String::utf8(nbuf);
				if (name) CFRelease(name);
				UtilityFunctions::print(String("DualSenseTriggers diag: speaker candidate '") + nm +
					String("' id=") + String::num((int64_t)ids[i]) +
					String(" out_streams=") + String::num(n_streams));
			}
		}

		// Find the pad's CoreAudio OUTPUT device (has output streams).
		static AudioObjectID find_sony_output_device() {
			AudioObjectPropertyAddress devices_addr;
			devices_addr.mSelector = kAudioHardwarePropertyDevices;
			devices_addr.mScope = kAudioObjectPropertyScopeGlobal;
			devices_addr.mElement = kAudioObjectPropertyElementMain;
			UInt32 sz = 0;
			if (AudioObjectGetPropertyDataSize(kAudioObjectSystemObject,
					&devices_addr, 0, nullptr, &sz) != noErr || sz == 0) {
				return kAudioObjectUnknown;
			}
			AudioObjectID ids[sz / sizeof(AudioObjectID)];
			if (AudioObjectGetPropertyData(kAudioObjectSystemObject,
					&devices_addr, 0, nullptr, &sz, ids) != noErr) {
				return kAudioObjectUnknown;
			}
			for (size_t i = 0; i < sz / sizeof(AudioObjectID); i++) {
				if (!is_sony_audio_device(ids[i])) {
					continue;
				}
				AudioObjectPropertyAddress saddr;
				saddr.mSelector = kAudioDevicePropertyStreams;
				saddr.mScope = kAudioObjectPropertyScopeOutput;
				saddr.mElement = kAudioObjectPropertyElementMain;
				UInt32 ssz = 0;
				AudioObjectGetPropertyDataSize(ids[i], &saddr, 0, nullptr, &ssz);
				if (ssz > 0) {
					return ids[i];
				}
			}
			return kAudioObjectUnknown;
		}

		static CFStringRef audio_device_uid_ref(AudioObjectID dev_id) {
			AudioObjectPropertyAddress uaddr;
			uaddr.mSelector = kAudioDevicePropertyDeviceUID;
			uaddr.mScope = kAudioObjectPropertyScopeGlobal;
			uaddr.mElement = kAudioObjectPropertyElementMain;
			CFStringRef uid = nullptr;
			UInt32 sz = sizeof(uid);
			if (AudioObjectGetPropertyData(dev_id, &uaddr, 0, nullptr,
					&sz, &uid) != noErr) {
				return nullptr;
			}
			return uid; // caller releases
		}

		// Route macOS audio to the pad: set it as the default output device.
		// Returns true when a Sony device was found and selected.
		bool speaker_enable() {
			AudioObjectPropertyAddress devices_addr;
			devices_addr.mSelector = kAudioHardwarePropertyDevices;
			devices_addr.mScope = kAudioObjectPropertyScopeGlobal;
			devices_addr.mElement = kAudioObjectPropertyElementMain;
			UInt32 sz = 0;
			if (AudioObjectGetPropertyDataSize(kAudioObjectSystemObject,
					&devices_addr, 0, nullptr, &sz) != noErr || sz == 0) {
				return false;
			}
			AudioObjectID ids[sz / sizeof(AudioObjectID)];
			if (AudioObjectGetPropertyData(kAudioObjectSystemObject,
					&devices_addr, 0, nullptr, &sz, ids) != noErr) {
				return false;
			}
			// Prefer a device WITH output streams (a bare HID mic-only
			// entry has none).
			AudioObjectID fallback = kAudioObjectUnknown;
			for (size_t i = 0; i < sz / sizeof(AudioObjectID); i++) {
				if (!is_sony_audio_device(ids[i])) {
					continue;
				}
				AudioObjectPropertyAddress saddr;
				saddr.mSelector = kAudioDevicePropertyStreams;
				saddr.mScope = kAudioObjectPropertyScopeOutput;
				saddr.mElement = kAudioObjectPropertyElementMain;
				UInt32 ssz = 0;
				AudioObjectGetPropertyDataSize(ids[i], &saddr, 0, nullptr, &ssz);
				if (ssz > 0) {
					fallback = ids[i];
					break;
				}
				if (fallback == kAudioObjectUnknown) {
					fallback = ids[i];
				}
			}
			if (fallback == kAudioObjectUnknown) {
				UtilityFunctions::print("DualSenseTriggers: speaker — no DualSense audio device found (plug in over USB-C?)");
				return false;
			}
			// Remember what was playing so we can restore it.
			AudioObjectPropertyAddress daddr;
			daddr.mSelector = kAudioHardwarePropertyDefaultOutputDevice;
			daddr.mScope = kAudioObjectPropertyScopeGlobal;
			daddr.mElement = kAudioObjectPropertyElementMain;
			UInt32 dsz = sizeof(saved_default_output);
			saved_default_output = kAudioObjectUnknown;
			AudioObjectGetPropertyData(kAudioObjectSystemObject, &daddr,
				0, nullptr, &dsz, &saved_default_output);
			AudioObjectPropertyAddress saddr;
			saddr.mSelector = kAudioHardwarePropertyDefaultOutputDevice;
			saddr.mScope = kAudioObjectPropertyScopeGlobal;
			saddr.mElement = kAudioObjectPropertyElementMain;
			kern_return_t kr = AudioObjectSetPropertyData(kAudioObjectSystemObject,
				&saddr, 0, nullptr, sizeof(fallback), &fallback);
			if (kr != kAudioHardwareNoError) {
				UtilityFunctions::print(String("DualSenseTriggers: speaker — failed to set default output (err ") +
					String::num((int64_t)kr) + ")");
				return false;
			}
			speaker_device_id = fallback;
			speaker_route_hits = 0;
			UtilityFunctions::print(String("DualSenseTriggers: speaker routed — pad audio id=") +
				String::num((int64_t)fallback) +
				" is now the default output (previous=" +
				String::num((int64_t)saved_default_output) + ")");
			return true;
		}

		// -------------------------------------------------------------------
		// HID speaker routing flags (byte layout verified against the Linux
		// kernel hid-playstation.c driver: struct dualsense_output_report_
		// common + dualsense_enable_spkjack). USB report 0x02 = 63 bytes:
		//   [0]  report id 0x02
		//   [1]  valid_flag0 — bit5 SPEAKER_VOLUME_ENABLE, bit7 AUDIO_CONTROL_ENABLE
		//   [2]  valid_flag1 — bit7 AUDIO_CONTROL2_ENABLE
		//   [3]  motor_right, [4] motor_left (unused here)
		//   [5]  headphone_volume, [6] speaker_volume (0x00..0x7F / 0x00..0xFF;
		//        kernel accepts 0x3d..0x64 for the speaker)
		//   [7]  mic_volume, [8] audio_control (bits5:4 OUTPUT_PATH_SEL, 3 =
		//        "mute HP + route R channel to speaker"), [9] mute_button_led
		//   [10..36] reserved2[27]
		//   [37+2]=39 audio_control2 (bits2:0 SP_PREAMP_GAIN; kernel uses 2)
		// Kernel routing values: audio_control=0x30, speaker_volume=0x64,
		// audio_control2=0x02. Sending only the audio-flag fields with all
		// other valid_flag0/1 bits clear leaves triggers/motors untouched
		// (macOS GameController owns their reports).
		// -------------------------------------------------------------------
		// Open a private (shared, non-exclusive) IOHIDManager for the pad and
		// cache the matched devices for SetReport. USB pads are matched by
		// VID/PID (0x054C:0x0CE6). speaker_send_routing_report() re-reads
		// IOHIDManagerCopyDevices() on every send, so no device cache is
		// needed here.
		bool speaker_open_hid() {
			if (spk_hid_manager != nullptr) {
				return true;
			}
			spk_hid_manager = IOHIDManagerCreate(kCFAllocatorDefault,
				kIOHIDManagerOptionNone);
			if (spk_hid_manager == nullptr) {
				return false;
			}
			CFMutableDictionaryRef match = CFDictionaryCreateMutable(
				kCFAllocatorDefault, 2, &kCFTypeDictionaryKeyCallBacks,
				&kCFTypeDictionaryValueCallBacks);
			int32_t vid = 0x054C, pid = 0x0CE6;
			CFDictionarySetValue(match, CFSTR("VendorID"),
				CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &vid));
			CFDictionarySetValue(match, CFSTR("ProductID"),
				CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &pid));
			IOHIDManagerSetDeviceMatching(spk_hid_manager, match);
			CFRelease(match);
			IOHIDManagerScheduleWithRunLoop(spk_hid_manager,
				CFRunLoopGetMain(), kCFRunLoopCommonModes);
			IOReturn r = IOHIDManagerOpen(spk_hid_manager, kIOHIDManagerOptionNone);
			if (r != kIOReturnSuccess) {
				UtilityFunctions::print(String("DualSenseTriggers: speaker HID manager open failed (") +
					String::num((int64_t)r) + ")");
				speaker_close_hid();
				return false;
			}
			return true;
		}

		void speaker_close_hid() {
			if (spk_hid_manager != nullptr) {
				IOHIDManagerUnscheduleFromRunLoop(spk_hid_manager,
					CFRunLoopGetMain(), kCFRunLoopCommonModes);
				IOHIDManagerClose(spk_hid_manager, kIOHIDManagerOptionNone);
				CFRelease(spk_hid_manager);
				spk_hid_manager = nullptr;
			}
		}

		// CRC32 as used by the DualSense BT output reports (Linux kernel
		// hid-playstation.c ps_check_crc32 / dualsense_send_output_report):
		//   crc = ~crc32_le(0xFFFFFFFF, seed_byte); then over the payload;
		//   i.e. crc32_le seeded with 0xFFFFFFFF over (seed ^ payload).
		static uint32_t ds_crc32(const unsigned char *seed,
				const unsigned char *data, size_t len) {
			uint32_t crc = 0xFFFFFFFFu;
			crc ^= *seed;
			for (size_t i = 0; i < len; i++) {
				crc ^= data[i];
				for (int b = 0; b < 8; b++) {
					crc = (crc >> 1) ^ (0xEDB88320u & -(int32_t)(crc & 1u));
				}
			}
			return ~crc;
		}

		// BT output sequence number (kernel: output_seq increments every
		// report, wraps at 16, goes in the HIGH nibble of seq_tag).
		int bt_output_seq = 0;

		// Send an output report to every pad HID device the manager matched.
		// USB pads get the raw 63-byte 0x02 report; BT pads (matched by
		// product name, since top-level VID/PID props are absent over BT)
		// get the 78-byte 0x31 report: id, seq_tag (seq<<4), tag=0x10,
		// common[47], reserved[24], CRC32-LE (seed 0xA2, ~crc32_le).
		// Returns devices the report was accepted on, or -1 if none matched.
		int speaker_set_report(const unsigned char *rep) {
			if (spk_hid_manager == nullptr) {
				return -1;
			}
			CFSetRef devs = IOHIDManagerCopyDevices(spk_hid_manager);
			if (devs == nullptr) {
				return -1;
			}
			CFIndex count = CFSetGetCount(devs);
			IOHIDDeviceRef refs[8];
			if (count > 8) count = 8;
			CFSetGetValues(devs, (const void **)refs);
			int sent = 0;
			for (CFIndex i = 0; i < count; i++) {
				IOHIDDeviceRef dev = refs[i];
				// Detect transport: USB pads expose VendorID/ProductID.
				bool is_usb = false;
				CFTypeRef vid = IOHIDDeviceGetProperty(dev, CFSTR("VendorID"));
				if (vid != nullptr && CFGetTypeID(vid) == CFNumberGetTypeID()) {
					is_usb = true;
				}
				unsigned char buf[78];
				int report_id = 0x02;
				size_t len = 63;
				if (!is_usb) {
					// Build the 0x31 BT report from the common block.
					memset(buf, 0, sizeof(buf));
					buf[0] = 0x31;
					buf[1] = (unsigned char)((bt_output_seq & 0x0F) << 4);
					buf[2] = 0x10; // DS_OUTPUT_TAG
					memcpy(buf + 3, rep + 1, 47); // common starts at rep[1]
					uint32_t crc = ds_crc32((const unsigned char *)"\xA2",
						buf, 3 + 47 + 24);
					buf[74] = (unsigned char)(crc & 0xFF);
					buf[75] = (unsigned char)((crc >> 8) & 0xFF);
					buf[76] = (unsigned char)((crc >> 16) & 0xFF);
					buf[77] = (unsigned char)((crc >> 24) & 0xFF);
					if (++bt_output_seq == 16) {
						bt_output_seq = 0;
					}
					report_id = 0x31;
					len = 78;
				} else {
					memcpy(buf, rep, 63);
				}
				IOReturn r = IOHIDDeviceOpen(dev, kIOHIDOptionsTypeNone);
				if (r != kIOReturnSuccess) {
					continue;
				}
				IOReturn s = IOHIDDeviceSetReport(dev,
					kIOHIDReportTypeOutput, report_id, buf, len);
				if (s == kIOReturnSuccess) {
					sent++;
				} else {
					UtilityFunctions::print(String("DualSenseTriggers: speaker HID SetReport failed (") +
						String::num((int64_t)s) + ")");
				}
				IOHIDDeviceClose(dev, kIOHIDOptionsTypeNone);
			}
			CFRelease(devs);
			return sent;
		}

		// Build + send the 63-byte 0x02 USB report with the audio-routing
		// fields per hid-playstation.c dualsense_enable_spkjack. Volume is
		// clamped to the kernel's accepted range [0x3d..0x64] (61..100).
		void speaker_send_routing_report() {
			if (!speaker_hid_enabled || spk_hid_manager == nullptr) {
				return;
			}
			unsigned char rep[63];
			memset(rep, 0, sizeof(rep));
			int vol = speaker_hid_volume;
			if (vol < 0x3d) vol = 0x3d;
			if (vol > 0x64) vol = 0x64;
			rep[0] = 0x02;
			// valid_flag0: AUDIO_CONTROL_ENABLE (bit7) + SPEAKER_VOLUME(bit5)
			rep[1] = (1 << 7) | (1 << 5);
			// valid_flag1: AUDIO_CONTROL2_ENABLE (bit7)
			rep[2] = (1 << 7);
			rep[5] = 0x00;               // headphone_volume untouched
			rep[6] = (unsigned char)vol; // speaker_volume
			rep[7] = 0x00;               // mic_volume untouched
			rep[8] = 0x30;               // audio_control: path sel 3 = R -> SP
			rep[39] = 0x02;              // audio_control2 @ common+38: +6 dB
			int sent = speaker_set_report(rep);
			if (sent < 0) {
				UtilityFunctions::print("DualSenseTriggers: speaker HID — no DualSense HID device matched (USB-C connected?)");
				return;
			}
			UtilityFunctions::print(String("DualSenseTriggers: speaker HID routing report — sent on ") +
				String::num(sent) + " device(s), volume=" + String::num(speaker_hid_volume));
		}

		// Enable/disable the pad's internal speaker + headphone jack routing
		// at the HID level. Mirrors hid-playstation.c dualsense_enable_spkjack:
		// audio_control = 0x3 (route R to speaker, mute HP), speaker path
		// un-muted with +6 dB preamp gain. disable() sends the mute variant
		// (audio_control = 0x0: HP unmuted, speaker off — the kernel's
		// dualsense_mute_spkjack state is speaker-off; we keep flags valid).
		bool set_speaker_enabled(bool enabled) {
			speaker_open_hid();
			if (!enabled) {
				// Mirror hid-playstation.c dualsense_mute_spkjack: turn the
				// speaker path off (audio_control 0 = no routing; only the
				// AUDIO_CONTROL flag stays valid).
				unsigned char rep[63];
				memset(rep, 0, sizeof(rep));
				rep[0] = 0x02;
				rep[1] = (1 << 7); // valid_flag0: AUDIO_CONTROL_ENABLE only
				int sent = speaker_set_report(rep);
				speaker_hid_enabled = false;
				UtilityFunctions::print(String("DualSenseTriggers: speaker HID disabled (") +
					(sent < 0 ? String("no device matched") : String::num(sent) + " device(s)") + ")");
				return true;
			}
			speaker_hid_enabled = true;
			speaker_send_routing_report();
			return true;
		}

		// Set the speaker volume (0..255; the pad/kernel accepts 0x3d..0x64,
		// values outside are clamped). Sends the routing report immediately.
		void set_speaker_volume(int volume) {
			speaker_hid_volume = volume;
			speaker_open_hid();
			speaker_send_routing_report();
		}

		// Put the user's previous default output device back.
		void speaker_disable() {
			if (agg_device != kAudioObjectUnknown) {
				AudioHardwareDestroyAggregateDevice(agg_device);
				agg_device = kAudioObjectUnknown;
			}
			if (saved_default_output != kAudioObjectUnknown) {
				AudioObjectPropertyAddress daddr;
				daddr.mSelector = kAudioHardwarePropertyDefaultOutputDevice;
				daddr.mScope = kAudioObjectPropertyScopeGlobal;
				daddr.mElement = kAudioObjectPropertyElementMain;
				AudioObjectSetPropertyData(kAudioObjectSystemObject, &daddr,
					0, nullptr, sizeof(saved_default_output), &saved_default_output);
				UtilityFunctions::print(String("DualSenseTriggers: speaker unrouted — restored default output id=") +
					String::num((int64_t)saved_default_output));
				saved_default_output = kAudioObjectUnknown;
			}
			speaker_device_id = kAudioObjectUnknown;
		}

		// -------------------------------------------------------------------
		// Dual output: an AGGREGATE device stacking the previous default
		// output (e.g. the Scarlett) with the DualSense speaker, so ALL
		// system audio plays through both at once. The aggregate is NOT
		// made the system default (macOS 27 refuses programmatic default
		// switches to aggregates); instead it is tapped via
		// kAudioAggregateDeviceTapListKey so system playback is mirrored
		// into it, and our own AudioDeviceIOProcID drives the tone test
		// through both devices.
		// -------------------------------------------------------------------
		AudioObjectID agg_device = kAudioObjectUnknown;

		// Build (but do not activate) the aggregate: subdevices = current
		// default output + pad, master = the current default (its clock
		// leads). Returns the aggregate id or kAudioObjectUnknown.
		AudioObjectID speaker_create_aggregate(AudioObjectID pad_id) {
			if (agg_device != kAudioObjectUnknown) {
				return agg_device;
			}
			AudioObjectPropertyAddress daddr;
			daddr.mSelector = kAudioHardwarePropertyDefaultOutputDevice;
			daddr.mScope = kAudioObjectPropertyScopeGlobal;
			daddr.mElement = kAudioObjectPropertyElementMain;
			AudioObjectID cur = kAudioObjectUnknown;
			UInt32 dsz = sizeof(cur);
			AudioObjectGetPropertyData(kAudioObjectSystemObject, &daddr,
				0, nullptr, &dsz, &cur);
			if (cur == kAudioObjectUnknown || cur == pad_id) {
				return kAudioObjectUnknown;
			}
			CFStringRef cur_uid = audio_device_uid_ref(cur);
			CFStringRef pad_uid = audio_device_uid_ref(pad_id);
			if (cur_uid == nullptr || pad_uid == nullptr) {
				if (cur_uid) CFRelease(cur_uid);
				if (pad_uid) CFRelease(pad_uid);
				return kAudioObjectUnknown;
			}
			CFMutableArrayRef subs = CFArrayCreateMutable(nullptr, 0,
				&kCFTypeArrayCallBacks);
			CFArrayAppendValue(subs, cur_uid);
			CFArrayAppendValue(subs, pad_uid);
			CFMutableDictionaryRef desc = CFDictionaryCreateMutable(nullptr,
				0, &kCFTypeDictionaryKeyCallBacks,
				&kCFTypeDictionaryValueCallBacks);
			CFDictionarySetValue(desc, CFSTR("name"),
				CFSTR("DualSense Dual Output"));
			CFDictionarySetValue(desc, CFSTR("uid"),
				CFSTR("godot.dualsense.dualoutput"));
			CFDictionarySetValue(desc, CFSTR("subdevices"), subs);
			CFDictionarySetValue(desc, CFSTR("master"), cur_uid);
			CFRelease(cur_uid);
			CFRelease(pad_uid);
			AudioObjectID agg = kAudioObjectUnknown;
			OSStatus r = AudioHardwareCreateAggregateDevice(desc, &agg);
			CFRelease(desc);
			if (r != noErr || agg == kAudioObjectUnknown) {
				UtilityFunctions::print(String("DualSenseTriggers: speaker — aggregate create failed (") +
					String::num((int64_t)r) + ")");
				return kAudioObjectUnknown;
			}
			agg_device = agg;
			return agg;
		}

		// AudioQueue render callback: loop a pre-baked 440 Hz tone.
		static void speaker_test_cb(void *userData, AudioQueueRef inAQ,
				AudioQueueBufferRef inQB) {
			Impl *self = (Impl *)userData;
			if (self->test_samples == nullptr) {
				return;
			}
			self->test_cb_hits++;
			memcpy(inQB->mAudioData, self->test_samples, self->test_samples_bytes);
			inQB->mAudioDataByteSize = self->test_samples_bytes;
			AudioQueueEnqueueBuffer(inAQ, inQB, 0, nullptr);
		}

		// Play a short test tone through the default output (the pad, once
		// speaker_enable() routed it there). 440 Hz sine, ~0.9 s, faded.
		// NOTE: AudioQueueNewOutput requires a non-null render callback —
		// passing nullptr fails with -50 (paramError).
		void speaker_play_test() {
			if (speaker_device_id == kAudioObjectUnknown) {
				UtilityFunctions::print("DualSenseTriggers: speaker test — not routed (call speaker_enable first)");
				return;
			}
			// Diag: is the routed device muted / at zero volume?
			double mv = read_device_mute_volume(speaker_device_id);
			if (mv >= 0.0) {
				UInt32 mute = (UInt32)(mv / 1000.0);
				float vol = (float)(mv - mute * 1000.0);
				UtilityFunctions::print(String("DualSenseTriggers: speaker test diag — device ") +
					String::num((int64_t)speaker_device_id) +
					" mute=" + String::num((int64_t)mute) +
					" volume=" + String::num(vol));
				if (mute != 0) {
					UtilityFunctions::print("DualSenseTriggers: speaker test — device is MUTED; unmuting now");
					AudioObjectPropertyAddress muaddr;
					muaddr.mSelector = kAudioDevicePropertyMute;
					muaddr.mScope = kAudioObjectPropertyScopeOutput;
					muaddr.mElement = kAudioObjectPropertyElementMain;
					UInt32 zero = 0;
					AudioObjectSetPropertyData(speaker_device_id, &muaddr, 0,
						nullptr, sizeof(zero), &zero);
				}
				if (vol == 0.0f) {
					UtilityFunctions::print("DualSenseTriggers: speaker test — volume is 0; setting to 0.5");
					AudioObjectPropertyAddress vaddr;
					vaddr.mSelector = kAudioDevicePropertyVolumeScalar;
					vaddr.mScope = kAudioObjectPropertyScopeOutput;
					vaddr.mElement = kAudioObjectPropertyElementMain;
					float half = 0.5f;
					AudioObjectSetPropertyData(speaker_device_id, &vaddr, 0,
						nullptr, sizeof(half), &half);
				}
			} else {
				UtilityFunctions::print(String("DualSenseTriggers: speaker test diag — device ") +
					String::num((int64_t)speaker_device_id) +
					" exposes no mute/volume properties");
			}
			const double kRate = 48000.0;
			const int kSamples = (int)(kRate * 0.9);
			// Build a float32 PCM buffer the callback can re-enqueue.
			if (test_samples == nullptr || test_samples_bytes != (UInt32)(sizeof(float) * kSamples)) {
				delete[] test_samples;
				test_samples = new float[kSamples];
				for (int i = 0; i < kSamples; i++) {
					double t = (double)i / kRate;
					double env = 1.0;
					if (t < 0.02) env = t / 0.02;                // fade in
					if (t > 0.7) env = (0.9 - t) / 0.2;           // fade out
					test_samples[i] = (float)(0.5 * env * sin(2.0 * M_PI * 440.0 * t));
				}
				test_samples_bytes = (UInt32)(sizeof(float) * kSamples);
			}
			AudioStreamBasicDescription fmt;
			fmt.mSampleRate = kRate;
			fmt.mFormatID = kAudioFormatLinearPCM;
			fmt.mFormatFlags = kLinearPCMFormatFlagIsFloat |
				kAudioFormatFlagIsPacked;
			fmt.mFramesPerPacket = 1;
			fmt.mChannelsPerFrame = 1;
			fmt.mBitsPerChannel = 32;
			fmt.mBytesPerFrame = 4;
			fmt.mBytesPerPacket = 4;
			AudioQueueRef queue = nullptr;
			OSStatus qst = AudioQueueNewOutput(&fmt, speaker_test_cb, this,
				nullptr, nullptr, 0, &queue);
			if (qst != noErr || queue == nullptr) {
				UtilityFunctions::print(String("DualSenseTriggers: speaker test — AudioQueueNewOutput failed (") +
					String::num((int64_t)qst) + ")");
				return;
			}
			for (int b = 0; b < 2; b++) {
				AudioQueueBufferRef qb = nullptr;
				AudioQueueAllocateBuffer(queue, test_samples_bytes, &qb);
				if (qb == nullptr) {
					continue;
				}
				memcpy(qb->mAudioData, test_samples, test_samples_bytes);
				qb->mAudioDataByteSize = test_samples_bytes;
				AudioQueueEnqueueBuffer(queue, qb, 0, nullptr);
			}
			test_cb_hits.store(0, std::memory_order_relaxed);
			qst = AudioQueueStart(queue, nullptr);
			if (qst != noErr) {
				UtilityFunctions::print(String("DualSenseTriggers: speaker test — AudioQueueStart failed (") +
					String::num((int64_t)qst) + ")");
				AudioQueueDispose(queue, true);
				return;
			}
			// Let the queue drain (~0.9 s of audio + render-ahead margin),
			// then stop and dispose (simple synchronous test).
			usleep(1400 * 1000);
			int cb_hits = test_cb_hits.load(std::memory_order_relaxed);
			AudioQueueStop(queue, true);
			AudioQueueDispose(queue, true);
			UtilityFunctions::print(String("DualSenseTriggers: speaker test — played 440 Hz tone (") +
				String::num((int64_t)cb_hits) + " render callbacks fired)");
		}

		void close_mic_hid() {
			mic_alive->store(false, std::memory_order_relaxed);
			mic_audio_id = kAudioObjectUnknown;
			mic_audio_id_alt = kAudioObjectUnknown;
			mic_audio_probe_hits = 0;
			mic_audio_last_raw[0] = mic_audio_last_raw[1] =
				mic_audio_last_raw[2] = mic_audio_last_raw[3] = -2;
			speaker_disable();
			if (mic_hid_manager != nullptr) {
				IOHIDManagerUnscheduleFromRunLoop(mic_hid_manager,
					CFRunLoopGetMain(), kCFRunLoopCommonModes);
				IOHIDManagerClose(mic_hid_manager, kIOHIDManagerOptionNone);
				CFRelease(mic_hid_manager);
				mic_hid_manager = nullptr;
			}
			if (mic_element != nullptr) {
				CFRelease(mic_element);
				mic_element = nullptr;
			}
			mic_value = -1;
		}

		// NOTE: ensure_app_active() (which called
		// [NSApp activateIgnoringOtherApps:YES] to force the window to the
		// front) was removed at the user's request. macOS can still drop
		// adaptive-trigger commands while the app is not frontmost; the
		// per-frame effect re-apply makes them land again once focus returns.

		// IOKit registry helpers (read-only, non-exclusive: these never open
		// the device, so they cannot conflict with Godot's joypad layer).

		// Read a 16-bit product/vendor id property (may be stored as a
		// number or as a 2-byte big-endian CFData blob depending on the
		// transport path).
		static bool iokit_get_id(io_object_t service, CFStringRef prop, uint16_t &out) {
			CFTypeRef match = IORegistryEntryCreateCFProperty(service, prop, kCFAllocatorDefault, 0);
			bool ok = false;
			if (match) {
				if (CFGetTypeID(match) == CFNumberGetTypeID()) {
					int32_t v = 0;
					if (CFNumberGetValue((CFNumberRef)match, kCFNumberSInt32Type, &v)) {
						out = (uint16_t)v;
						ok = true;
					}
				} else if (CFGetTypeID(match) == CFDataGetTypeID()) {
					const UInt8 *bytes = (const UInt8 *)CFDataGetBytePtr((CFDataRef)match);
					if (bytes && CFDataGetLength((CFDataRef)match) >= 2) {
						out = (uint16_t)((bytes[0] << 8) | bytes[1]);
						ok = true;
					}
				}
				CFRelease(match);
			}
			return ok;
		}

		// Walk the IOService tree looking for IOUSBHostDevice entries matching
		// the DualSense USB product id (0x0ce6). On Apple Silicon the USB stack
		// uses IOUSBHostDevice rather than the legacy IOUSBDevice class.
		static bool dualsense_via_usb(uint16_t vid, uint16_t pid) {
			mach_port_t master = MACH_PORT_NULL;
			IOMasterPort(MACH_PORT_NULL, &master); // deprecated but universally present
			bool found = false;
			io_iterator_t services = IO_OBJECT_NULL;
			if (IORegistryCreateIterator(master, kIOServicePlane,
					kIORegistryIterateParents | kIORegistryIterateRecursively,
					&services) == KERN_SUCCESS) {
				io_object_t service = IO_OBJECT_NULL;
				while (!found && (service = IOIteratorNext(services)) != IO_OBJECT_NULL) {
					uint16_t spu = 0, spv = 0;
					bool has_pid = iokit_get_id(service, CFSTR("idProduct"), spu);
					bool has_vid = iokit_get_id(service, CFSTR("idVendor"), spv);
					if (has_pid && has_vid && spu == pid && (vid == 0 || spv == vid)) {
						// Confirm this is a USB host device entry.
						CFMutableDictionaryRef props = nullptr;
						if (IORegistryEntryCreateCFProperties(service, &props,
								kCFAllocatorDefault, 0) == KERN_SUCCESS && props) {
							CFTypeRef io_class = NULL;
							if (CFDictionaryGetValueIfPresent(props, CFSTR("IOClass"), &io_class)) {
								CFStringRef cls = (CFStringRef)io_class;
								found = (CFStringCompare(cls, CFSTR("IOUSBHostDevice"), 0) == kCFCompareEqualTo) ||
									(CFStringCompare(cls, CFSTR("IOUSBDevice"), 0) == kCFCompareEqualTo);
							}
							CFRelease(props);
						}
					}
					IOObjectRelease(service);
				}
				IOObjectRelease(services);
			}
			if (master != MACH_PORT_NULL) {
				mach_port_deallocate(mach_task_self_, master);
			}
			return found;
		}

		// Read the transport of the connected pad from the IOKit registry
		// WITHOUT opening it (read-only property access; cannot conflict with
		// Godot's joypad layer).
		//
		// A DualSense over Bluetooth does NOT create a USB-class device entry
		// (BT HID arrives through the AppleBluetoothHIDGamepad / L2CAP path),
		// so: USB-class entry with the DualSense product id present => USB;
		// otherwise, if we hold a controller, it must be Bluetooth.
		static NSString *detect_transport(bool connected) {
			const uint16_t sony_vid = 0x054c;
			const uint16_t dualsense_pid = 0x0ce6;
			if (dualsense_via_usb(sony_vid, dualsense_pid)) {
				return @"USB";
			}
			if (connected) {
				return @"Bluetooth";
			}
			return @"USB";
		}

		// --- adaptive trigger helpers ---------------------------------------

		// Normalize a 0..9 zone index to 0..1.
		static float zone_to_float(int zone) {
			float z = (float)zone / 9.0f;
			if (z < 0.0f) z = 0.0f;
			if (z > 1.0f) z = 1.0f;
			return z;
		}
		// Normalize a 0..255 strength to 0..1.
		static float force_to_float(int force) {
			float f = (float)force / 255.0f;
			if (f < 0.0f) f = 0.0f;
			if (f > 1.0f) f = 1.0f;
			return f;
		}

		// Apply a trigger effect block directly to the live trigger object.
		void apply_trigger(bool right_side, void (^apply)(GCDualSenseAdaptiveTrigger *)) {
			GCDualSenseAdaptiveTrigger *trigger = nil;
			if (gamepad != nil) {
				trigger = right_side ? gamepad.rightTrigger : gamepad.leftTrigger;
			}
			if (trigger == nil) {
				UtilityFunctions::push_warning("DualSenseTriggers: no adaptive trigger available; effect dropped");
				return;
			}
			apply(trigger);
		}

		// Store the effect for a side and re-apply it immediately. Effects are
		// ALSO re-applied EVERY frame from _process for as long as they are
		// active: macOS drops single setMode... commands (more so when the
		// app is not frontmost), and working third-party Mac software
		// re-applies from a 60 Hz timer instead. A countdown was too short —
		// the effect died a few seconds after the last slider move.
		void set_effect(bool right_side, TriggerEffect eff) {
			TriggerEffect &slot = right_side ? effect_right : effect_left;
			slot = eff;
			if (eff.kind != EffectOff) {
				// A fresh effect cancels any pending off-burst on this side.
				if (right_side) { off_hold_right = 0; } else { off_hold_left = 0; }
				apply_effect(right_side, slot);
			} else {
				apply_trigger(right_side, ^(GCDualSenseAdaptiveTrigger *t) {
					[t setModeOff];
				});
				// Re-push the off command for ~0.5s (see off_hold_* notes).
				if (right_side) { off_hold_right = 30; } else { off_hold_left = 30; }
			}
			// Log every commanded effect so the console shows exactly what
			// the game process asks for (and whether the trigger object
			// exists on this pad).
			// Throttle: log only genuine CHANGES. Per-frame re-application
			// (and the scene's keep-alive re-send) repeats the same effect,
			// so time-based logging only drowned real commands in noise.
			static int last_log_kind[2] = {-1, -1};
			static float last_log_a[2] = {0.0f, 0.0f};
			static float last_log_b[2] = {0.0f, 0.0f};
			static float last_log_c[2] = {0.0f, 0.0f};
			int side_idx = right_side ? 1 : 0;
			bool changed = last_log_kind[side_idx] != (int)eff.kind
				|| last_log_a[side_idx] != eff.a
				|| last_log_b[side_idx] != eff.b
				|| last_log_c[side_idx] != eff.c;
			if (changed) {
				last_log_kind[side_idx] = (int)eff.kind;
				last_log_a[side_idx] = eff.a;
				last_log_b[side_idx] = eff.b;
				last_log_c[side_idx] = eff.c;
				UtilityFunctions::print(String("DualSenseTriggers diag: set_effect ") +
					(right_side ? "R" : "L") + " kind=" + String::num_int64(eff.kind) +
					" a=" + String::num(eff.a) + " b=" + String::num(eff.b) +
					" c=" + String::num(eff.c) +
					" trigger=" + String::utf8(
						(right_side ? (gamepad.rightTrigger ? @"present" : @"NIL")
								: (gamepad.leftTrigger ? @"present" : @"NIL"))
							.UTF8String));
			}
		}

		bool any_effect_active() const {
			return effect_left.kind != EffectOff || effect_right.kind != EffectOff;
		}

		void apply_effect(bool right_side, const TriggerEffect &eff) {
			switch (eff.kind) {
				case EffectFeedback:
					apply_trigger(right_side, ^(GCDualSenseAdaptiveTrigger *t) {
						[t setModeFeedbackWithStartPosition:eff.a resistiveStrength:eff.c];
					});
					break;
				case EffectWeapon:
					apply_trigger(right_side, ^(GCDualSenseAdaptiveTrigger *t) {
						[t setModeWeaponWithStartPosition:eff.a endPosition:eff.b resistiveStrength:eff.c];
					});
					break;
				case EffectVibration:
					apply_trigger(right_side, ^(GCDualSenseAdaptiveTrigger *t) {
						[t setModeVibrationWithStartPosition:eff.a amplitude:eff.b frequency:eff.c];
					});
					break;
				default:
					apply_trigger(right_side, ^(GCDualSenseAdaptiveTrigger *t) {
						[t setModeOff];
					});
					break;
			}
		}

		static const char *mode_name(int mode) {
			switch (mode) {
				case GCDualSenseAdaptiveTriggerModeOff: return "Off";
				case GCDualSenseAdaptiveTriggerModeFeedback: return "Feedback";
				case GCDualSenseAdaptiveTriggerModeWeapon: return "Weapon";
				case GCDualSenseAdaptiveTriggerModeVibration: return "Vibration";
				case GCDualSenseAdaptiveTriggerModeSlopeFeedback: return "SlopeFeedback";
				default: return "?";
			}
		}
		static const char *status_name(int status) {
			switch (status) {
				case GCDualSenseAdaptiveTriggerStatusUnknown: return "Unknown";
				case GCDualSenseAdaptiveTriggerStatusFeedbackNoLoad: return "FeedbackNoLoad";
				case GCDualSenseAdaptiveTriggerStatusFeedbackLoadApplied: return "FeedbackLoadApplied";
				case GCDualSenseAdaptiveTriggerStatusWeaponReady: return "WeaponReady";
				case GCDualSenseAdaptiveTriggerStatusWeaponFiring: return "WeaponFiring";
				case GCDualSenseAdaptiveTriggerStatusWeaponFired: return "WeaponFired";
				case GCDualSenseAdaptiveTriggerStatusVibrationNotVibrating: return "VibrationNotVibrating";
				case GCDualSenseAdaptiveTriggerStatusVibrationIsVibrating: return "VibrationIsVibrating";
				case GCDualSenseAdaptiveTriggerStatusSlopeFeedbackReady: return "SlopeReady";
				case GCDualSenseAdaptiveTriggerStatusSlopeFeedbackApplyingLoad: return "SlopeApplyingLoad";
				case GCDualSenseAdaptiveTriggerStatusSlopeFeedbackFinished: return "SlopeFinished";
				default: return "?";
			}
		}

		// Log what the pad ACTUALLY reports back about the trigger modes. The
		// mode/status properties require a round-trip to the pad, so they
		// update some time after the setter is called.
		// Diagnostic: enumerate IOHIDDevice nodes matching the DualSense and
		// report their transport + registry path. Read-only; never opens
		// anything. If this shows TWO device nodes (or a node owned by
		// another process), that explains dropped output reports.
		void log_hid_client_census() {
			mach_port_t master = MACH_PORT_NULL;
			IOMasterPort(MACH_PORT_NULL, &master); // deprecated but universally present
			if (master == MACH_PORT_NULL) {
				return;
			}
			int devices_seen = 0;
			String out;
			io_iterator_t services = IO_OBJECT_NULL;
			if (IORegistryCreateIterator(master, kIOServicePlane,
					kIORegistryIterateParents | kIORegistryIterateRecursively,
					&services) == KERN_SUCCESS) {
				io_object_t service = IO_OBJECT_NULL;
				while ((service = IOIteratorNext(services)) != IO_OBJECT_NULL) {
					uint16_t spu = 0, spv = 0;
					bool ok_v = iokit_get_id(service, CFSTR("VendorID"), spv) ||
								iokit_get_id(service, CFSTR("idVendor"), spv);
					bool ok_p = iokit_get_id(service, CFSTR("ProductID"), spu) ||
								iokit_get_id(service, CFSTR("idProduct"), spu);
					if (ok_v && ok_p && spv == 0x054C && spu == 0x0CE6) {
						CFMutableDictionaryRef props = nullptr;
						if (IORegistryEntryCreateCFProperties(service, &props,
								kCFAllocatorDefault, 0) == KERN_SUCCESS && props) {
							CFTypeRef v = nullptr;
							CFStringRef cls = nullptr, transport = nullptr;
							char cls_buf[64] = {0}, tr_buf[64] = {0};
							if (CFDictionaryGetValueIfPresent(props, CFSTR("IOClass"), &v)) {
								cls = (CFStringRef)v;
							}
							if (CFDictionaryGetValueIfPresent(props, CFSTR("Transport"), &v)) {
								transport = (CFStringRef)v;
							}
							if (!out.is_empty()) {
								out += ", ";
							}
							out += String::utf8(
								(cls && CFStringGetCString(cls, cls_buf, sizeof(cls_buf), kCFStringEncodingUTF8)) ? cls_buf : "?");
							out += "/";
							out += String::utf8(
								(transport && CFStringGetCString(transport, tr_buf, sizeof(tr_buf), kCFStringEncodingUTF8)) ? tr_buf : "?");
							devices_seen++;
							CFRelease(props);
						}
					}
					IOObjectRelease(service);
				}
				IOObjectRelease(services);
			}
			// Also enumerate ALL IOHIDDevice nodes that report being a
			// gamepad (PrimaryUsagePage 0x05, Usage 0x05 = joystick), to
			// see how the pad appears to the HID layer at all.
			int hid_devices = 0;
			String hid_out;
			if (IORegistryCreateIterator(master, kIOServicePlane,
					kIORegistryIterateParents | kIORegistryIterateRecursively,
					&services) == KERN_SUCCESS) {
				io_object_t service = IO_OBJECT_NULL;
				while ((service = IOIteratorNext(services)) != IO_OBJECT_NULL) {
					CFMutableDictionaryRef props = nullptr;
					bool is_hid = false;
					if (IORegistryEntryCreateCFProperties(service, &props,
							kCFAllocatorDefault, 0) == KERN_SUCCESS && props) {
						CFTypeRef io_class = nullptr;
						if (CFDictionaryGetValueIfPresent(props, CFSTR("IOClass"), &io_class)) {
							char buf[64] = {0};
							CFStringRef cls = (CFStringRef)io_class;
							if (cls && CFStringGetCString(cls, buf, sizeof(buf), kCFStringEncodingUTF8) &&
								strcmp(buf, "IOHIDDevice") == 0) {
								is_hid = true;
								// Check product id from either naming scheme.
								uint16_t pid = 0, vid = 0;
								bool okp = iokit_get_id(service, CFSTR("ProductID"), pid) ||
										   iokit_get_id(service, CFSTR("idProduct"), pid);
								bool okv = iokit_get_id(service, CFSTR("VendorID"), vid) ||
										   iokit_get_id(service, CFSTR("idVendor"), vid);
								if (okp && okv && vid == 0x054C) {
									if (!hid_out.is_empty()) {
										hid_out += ", ";
									}
									hid_out += String::num(pid);
									hid_devices++;
								}
							}
						}
						CFRelease(props);
					}
					IOObjectRelease(service);
				}
				IOObjectRelease(services);
			}
			int mypid = (int)getpid();
			UtilityFunctions::print(String("DualSenseTriggers diag: DualSense IORegistry nodes=") +
				String::num(devices_seen) + " [" + out + "] Sony IOHIDDevices=" +
				String::num(hid_devices) + " [" + hid_out + "] our pid=" + String::num(mypid));
			if (master != MACH_PORT_NULL) {
				mach_port_deallocate(mach_task_self_, master);
			}
		}

		void log_trigger_state() {
			if (gamepad == nil) {
				return;
			}
			if (gamepad.leftTrigger == nil || gamepad.rightTrigger == nil) {
				UtilityFunctions::print("DualSenseTriggers diag: adaptive trigger objects are nil on this pad");
				return;
			}
			UtilityFunctions::print(String("DualSenseTriggers diag: L mode=") +
				String::utf8(mode_name((int)gamepad.leftTrigger.mode)) +
				" status=" + String::utf8(status_name((int)gamepad.leftTrigger.status)) +
				" arm=" + String::num(gamepad.leftTrigger.armPosition) +
				" | R mode=" + String::utf8(mode_name((int)gamepad.rightTrigger.mode)) +
				" status=" + String::utf8(status_name((int)gamepad.rightTrigger.status)) +
				" arm=" + String::num(gamepad.rightTrigger.armPosition));
		}

		// Per-frame tick, driven by DualSenseTriggers::_process():
		//  - Re-applies active trigger effects every frame (macOS drops
		//    single setMode... commands; working third-party Mac software
		//    re-applies from a 60 Hz timer instead — we mirror that).
		//  - Runs the post-attach self-test: phase 1 holds max feedback for
		//    ~1s (the user should FEEL them lock), phase 2 logs the pad's
		//    reported mode/status and releases the triggers.
		void tick() {
			// Re-arm continuous haptics whose finite event is about to
			// expire, but ONLY while the commanded intensity is still above
			// zero. When an envelope (impact / pulse / double-tap) zeroes
			// the sliders, intensity_right/left drop to 0 and nothing is
			// re-armed, so the one-shot ends instead of rumbling forever.
			// The engine/player calls take haptics_mutex internally via
			// set_vibration(); call through the public path to stay safe.
			// Release the startup ping after a few frames.
			if (haptics_ping_timer > 0) {
				--haptics_ping_timer;
				if (haptics_ping_timer == 0) {
					std::lock_guard<std::mutex> lock(haptics_mutex);
					if (player_right != nil) {
						safe_stop_player(player_right);
						player_right = nil;
						intensity_right = 0.0f;
					}
					if (player_left != nil) {
						safe_stop_player(player_left);
						player_left = nil;
						intensity_left = 0.0f;
					}
				}
			}
			if (haptics_rearm_timer > 0) {
				--haptics_rearm_timer;
			} else if (intensity_right > 0.0f || intensity_left > 0.0f) {
				haptics_rearm_timer = 10; // re-arm well before the 0.25s event ends
				{
					std::lock_guard<std::mutex> lock(haptics_mutex);
					if (intensity_right > 0.0f) {
						set_continuous_intensity(true, engine_right, player_right,
							intensity_right, intensity_right, sharpness_right);
					}
					if (intensity_left > 0.0f) {
						set_continuous_intensity(false, engine_left, player_left,
							intensity_left, intensity_left, sharpness_left);
					}
				}
			}
			// Re-push OFF commands for a short burst after a side was turned
			// off: macOS drops single setModeOff commands, leaving the pad
			// stuck in the previous Feedback/Weapon mode.
			if (off_hold_left > 0) {
				--off_hold_left;
				apply_effect(false, effect_left);
			}
			if (off_hold_right > 0) {
				--off_hold_right;
				apply_effect(true, effect_right);
			}
			// Re-apply active effects every frame for as long as any effect
			// is set (no countdown: macOS can drop commands while the app
			// is unfocused, and the effect must survive until changed).
			if (effect_left.kind != EffectOff || effect_right.kind != EffectOff) {
				// No foreground grabbing here anymore (removed at the user's
				// request). Effects are still re-applied every frame, so they
				// land again as soon as the app becomes frontmost.
				if (effect_left.kind != EffectOff) {
					apply_effect(false, effect_left);
				}
				if (effect_right.kind != EffectOff) {
					apply_effect(true, effect_right);
				}
			}
			if (selftest_phase == 1) {
				if (--selftest_timer <= 0) {
					selftest_phase = 2;
					selftest_timer = 30; // let the pad report state back
				}
				return;
			}
			if (selftest_phase == 2) {
				if (--selftest_timer <= 0) {
					log_trigger_state();
					log_hid_client_census();
					if (!selftest_log_only) {
						TriggerEffect off;
						set_effect(true, off);
						set_effect(false, off);
					}
					selftest_phase = 0;
					selftest_timer = 0;
				}
			}
			// One-shot verification ~2s after the last attach: re-send the
			// self-test effect and report the pad's mode. Distinguishes
			// "commands dropped on a detached shadow instance" (mode=Off)
			// from "commands land but nothing actuates" (mode=Feedback).
			if (verify_timer > 0) {
				if (--verify_timer <= 0) {
					TriggerEffect vf;
					vf.kind = EffectFeedback;
					vf.a = 0.0f;
					vf.c = 1.0f;
					set_effect(true, vf);
					set_effect(false, vf);
					int vt = 45; // ~0.75s for the mode round-trip
					// Defer the report via the selftest mechanism: reuse
					// phase 2 timing by scheduling a second one-shot.
					verify_report_timer = vt;
				}
			}
			if (verify_report_timer > 0) {
				if (--verify_report_timer <= 0) {
					UtilityFunctions::print("DualSenseTriggers: verify (2s post-attach re-send) — pad state:");
					log_trigger_state();
					verify_report_timer = 0;
					TriggerEffect off;
					set_effect(true, off);
					set_effect(false, off);
				}
			}
		}

		void start_selftest() {
			if (selftest_phase != 0) {
				return;
			}
			TriggerEffect max_feedback;
			max_feedback.kind = EffectFeedback;
			max_feedback.a = 0.0f;
			max_feedback.c = 1.0f;
			set_effect(true, max_feedback);
			set_effect(false, max_feedback);
			// ~1s at 60Hz: long enough to feel, short enough not to surprise.
			selftest_phase = 1;
			selftest_timer = 60;
			UtilityFunctions::print("DualSenseTriggers: adaptive trigger self-test running — triggers should lock for ~1 second");
		}

		// --- haptics ----------------------------------------------------------

		// CoreHaptics raises ObjC exceptions (not NSError) when a player or
		// engine is used after the system tore the session down — e.g. when
		// the pad disconnects over USB/BT, the engines die BEFORE our
		// disconnect handler runs, and [player stopAtTime:] then throws
		// 'self.running' and crashes the app. Every teardown call goes
		// through these guarded helpers.
		static void safe_stop_player(id<CHHapticPatternPlayer> __strong player) {
			if (player == nil) {
				return;
			}
			@try {
				[player stopAtTime:CHHapticTimeImmediate error:nil];
			} @catch (NSException *e) {
				// Engine/session already gone: nothing left to stop.
			}
		}

		static void safe_stop_engine(CHHapticEngine *engine) {
			if (engine == nil) {
				return;
			}
			@try {
				[engine stopWithCompletionHandler:nil];
			} @catch (NSException *e) {
			}
		}

		// Create (once) the per-handle CHHapticEngine instances. Recreate
		// them whenever the haptics generation moved on (transport change):
		// engines built against the previous transport keep failing to start.
		bool ensure_engines() {
			if (engine_right != nil && engine_left != nil &&
					engine_gen_right == haptics_generation &&
					engine_gen_left == haptics_generation) {
				return true;
			}
			if (controller == nil || controller.haptics == nil) {
				// No pad attached (or one without haptics). Callers can hit
				// this on every effect command (even per-frame transient
				// graphs) — warn once, not per call, to avoid log floods.
				if (!no_haptics_warned) {
					no_haptics_warned = true;
					UtilityFunctions::push_warning("DualSenseTriggers: controller exposes no haptics device");
				}
				return false;
			}
			no_haptics_warned = false;
			// Drop stale engines from the previous generation first.
			engine_right = nil;
			engine_left = nil;
			GCDeviceHaptics *haptics = controller.haptics;
			NSSet<GCHapticsLocality> *supported = haptics.supportedLocalities;
			engine_right = [haptics createEngineWithLocality:GCHapticsLocalityRightHandle];
			engine_left = [haptics createEngineWithLocality:GCHapticsLocalityLeftHandle];
			if (engine_right == nil || engine_left == nil) {
				// Fall back to the default locality for whichever engine is
				// missing (both then play on all handles).
				if (engine_right == nil) engine_right = [haptics createEngineWithLocality:GCHapticsLocalityDefault];
				if (engine_left == nil) engine_left = [haptics createEngineWithLocality:GCHapticsLocalityDefault];
			}
			if (engine_right == nil || engine_left == nil) {
				UtilityFunctions::push_warning("DualSenseTriggers: failed to create CHHapticEngine instances");
				engine_right = nil;
				engine_left = nil;
				return false;
			}
			engine_gen_right = haptics_generation;
			engine_gen_left = haptics_generation;
			UtilityFunctions::print("DualSenseTriggers: haptics engines created (localities supported=" +
				String::num_int64((int64_t)[supported count]) + ")");
			attach_reset_handlers();
			return true;
		}

		// Start an engine if it isn't running yet. Caller holds haptics_mutex.
		bool start_engine(bool right_side, CHHapticEngine *engine) {
			if (engine == nil) {
				return false;
			}
			if (!(right_side ? right_started : left_started)) {
				NSError *err = nil;
				@try {
					if (![engine startAndReturnError:&err]) {
						UtilityFunctions::push_warning(String("DualSenseTriggers: CHHapticEngine start failed: ") +
							(err ? String::utf8(err.localizedDescription.UTF8String) : "unknown"));
						return false;
					}
				} @catch (NSException *e) {
					// Session torn down underneath us (pad disconnect race).
					UtilityFunctions::push_warning(String("DualSenseTriggers: CHHapticEngine start threw: ") +
						String::utf8([e.reason UTF8String]));
					return false;
				}
				if (right_side) {
					right_started = true;
				} else {
					left_started = true;
				}
				engines_running = true;
				// Players are invalidated when an engine starts fresh; drop
				// stale ones so they get recreated against the running engine.
				player_right = nil;
				player_left = nil;
				intensity_right = 0.0f;
				intensity_left = 0.0f;
			}
			return true;
		}

		// Engines can be stopped by the system asynchronously (the app going
		// to the background, a CoreHaptics "reset"). Register reset handlers
		// so the stopped state is noticed and players are dropped; the next
		// set_vibration() then lazily restarts the engine.
		void attach_reset_handlers() {
			if (engine_right != nil) {
				[engine_right setResetHandler:^{
					right_started = false;
					player_right = nil;
				}];
			}
			if (engine_left != nil && engine_left != engine_right) {
				[engine_left setResetHandler:^{
					left_started = false;
					player_left = nil;
				}];
			}
			if (engine_right != nil && engine_right != engine_left) {
				[engine_right setResetHandler:^{
					right_started = false;
					left_started = false;
					player_right = nil;
					player_left = nil;
				}];
			}
		}

		// Drive one handle's continuous haptic player to the requested
		// intensity (0..1, from the rumble slider). Caller holds
		// haptics_mutex.
		//
		// The event is built with intensity 1.0 / a fixed sharpness, and the
		// slider value is applied live through HapticIntensityControl, whose
		// documented range 0..1 scales the event's maximum intensity. This
		// keeps the full slider span meaningful even though macOS caps the
		// DualSense weak motor's absolute intensity below 1.0.
		// The player runs a CONTINUOUS event with a finite duration; while
		// the slider stays above zero the event is extended before it would
		// expire (a watchdog in tick() re-calls this every frame). When the
		// slider hits zero the player is stopped, so one-shot envelopes
		// (impact / pulse / double-tap) actually END instead of rumbling
		// forever. Intensity is baked directly into the event parameters —
		// HapticIntensityControl dynamic scaling proved unreliable on the
		// DualSense handles, leaving the motor at whatever level the
		// initial event used (sliders "not affecting intensity").
		void set_continuous_intensity(bool right_side, CHHapticEngine *engine,
			id<CHHapticPatternPlayer> __strong &player,
			float &current,
			float intensity,
			float sharpness = 0.5f) {
			if (engine == nil || !start_engine(right_side, engine)) {
				return;
			}
			intensity = std::fmin(std::fmax(intensity, 0.0f), 1.0f);
			sharpness = std::fmin(std::fmax(sharpness, 0.0f), 1.0f);

			if (intensity <= 0.0f) {
				if (player != nil) {
					safe_stop_player(player);
					player = nil;
					current = 0.0f;
				}
				return;
			}

			if (player != nil) {
				if (std::fabs(current - intensity) < 0.001f) {
					return; // same level: keep the running player
				}
				// (Sharpness is baked into the event, so a new player is
				// started for level changes; the caller stores the new
				// sharpness so the per-frame re-arm keeps it.)
				// Level changed: stop the old player and fall through to
				// start a FRESH event at the new intensity. A new player
				// takes the new latched level (modifying a running player
				// does not — that is why the sliders seemed dead before).
				safe_stop_player(player);
				player = nil;
			}

			NSError *err = nil;
			id<CHHapticPatternPlayer> __strong new_player = nil;
			@try {
				CHHapticEvent *ev = [[CHHapticEvent alloc] initWithEventType:CHHapticEventTypeHapticContinuous
																 parameters:@[
							 [[CHHapticEventParameter alloc] initWithParameterID:CHHapticEventParameterIDHapticIntensity value:intensity],
							 [[CHHapticEventParameter alloc] initWithParameterID:CHHapticEventParameterIDHapticSharpness value:sharpness],
						 ]
															   relativeTime:0
																   duration:0.25];
				CHHapticPattern *pattern = [[CHHapticPattern alloc] initWithEvents:@[ev]
																	  parameters:@[]
																			error:&err];
				if (err != nil || pattern == nil) {
					UtilityFunctions::push_warning(String("DualSenseTriggers: failed to create haptic pattern: ") +
						(err ? String::utf8(err.localizedDescription.UTF8String) : "unknown"));
					return;
				}
				new_player = [engine createPlayerWithPattern:pattern error:&err];
				if (err != nil || new_player == nil) {
					UtilityFunctions::push_warning(String("DualSenseTriggers: failed to create haptic player: ") +
						(err ? String::utf8(err.localizedDescription.UTF8String) : "unknown"));
					return;
				}
				[new_player startAtTime:0 error:&err];
				if (err != nil) {
					UtilityFunctions::push_warning(String("DualSenseTriggers: haptic player start failed: ") +
						String::utf8(err.localizedDescription.UTF8String));
					return;
				}
			} @catch (NSException *e) {
				// Engine/session died mid-setup (pad disconnect race).
				UtilityFunctions::push_warning(String("DualSenseTriggers: haptic player setup threw: ") +
					String::utf8([e.reason UTF8String]));
				return;
			}
			player = new_player;
			current = intensity;
		}

		// Fire a self-terminating transient (one-shot) haptic on one handle.
		// Caller holds haptics_mutex. Transient events end in hardware after
		// ~80ms, so no player bookkeeping, re-arm timer, or continuous
		// intensity state is touched — one-shots never disturb a running
		// continuous rumble.
		void fire_transient(bool right_side, CHHapticEngine *engine,
			float right_amp, float left_amp, float sharpness) {
			if (engine == nil || !start_engine(right_side, engine)) {
				return;
			}
			float amp = std::fmin(std::fmax(right_side ? right_amp : left_amp, 0.0f), 1.0f);
			sharpness = std::fmin(std::fmax(sharpness, 0.0f), 1.0f);
			if (amp <= 0.0f) {
				return;
			}
			NSError *err = nil;
			@try {
				CHHapticEvent *ev = [[CHHapticEvent alloc] initWithEventType:CHHapticEventTypeHapticTransient
																 parameters:@[
							 [[CHHapticEventParameter alloc] initWithParameterID:CHHapticEventParameterIDHapticIntensity value:amp],
							 [[CHHapticEventParameter alloc] initWithParameterID:CHHapticEventParameterIDHapticSharpness value:sharpness],
						 ]
															   relativeTime:0
																   duration:0];
				CHHapticPattern *pattern = [[CHHapticPattern alloc] initWithEvents:@[ev]
																	  parameters:@[]
																			error:&err];
				if (err != nil || pattern == nil) {
					UtilityFunctions::push_warning(String("DualSenseTriggers: failed to create transient pattern: ") +
						(err ? String::utf8(err.localizedDescription.UTF8String) : "unknown"));
					return;
				}
				id<CHHapticPatternPlayer> __strong transient_player = [engine createPlayerWithPattern:pattern error:&err];
				if (err != nil || transient_player == nil) {
					UtilityFunctions::push_warning(String("DualSenseTriggers: failed to create transient player: ") +
						(err ? String::utf8(err.localizedDescription.UTF8String) : "unknown"));
					return;
				}
				[transient_player startAtTime:0 error:&err];
				if (err != nil) {
					UtilityFunctions::push_warning(String("DualSenseTriggers: transient player start failed: ") +
						String::utf8(err.localizedDescription.UTF8String));
				}
			} @catch (NSException *e) {
				// Engine/session died mid-setup (pad disconnect race).
				UtilityFunctions::push_warning(String("DualSenseTriggers: transient player setup threw: ") +
					String::utf8([e.reason UTF8String]));
			}
		}

		// Fire the startup ping: a very short, very low-intensity pulse on
		// both motors. Wakes/initializes the haptic handles so the first
		// real effect lands cleanly, and gives immediate feedback that the
		// motors are alive. Called from attach(); released by tick() after
		// haptics_ping_timer expires. Caller does NOT hold haptics_mutex.
		void fire_haptics_ping() {
			std::lock_guard<std::mutex> lock(haptics_mutex);
			if (!ensure_engines()) {
				return;
			}
			set_continuous_intensity(true, engine_right, player_right,
				intensity_right, 0.01f);
			set_continuous_intensity(false, engine_left, player_left,
				intensity_left, 0.01f);
			haptics_ping_timer = 1; // ~1 frame (~16ms), close to the 10ms target
			UtilityFunctions::print("DualSenseTriggers: vibration startup ping fired");
		}

		void stop_all() {
			if (engine_right == nil && engine_left == nil) {
				return;
			}
			safe_stop_player(player_right);
			safe_stop_player(player_left);
			player_right = nil;
			player_left = nil;
			if (engines_running) {
				safe_stop_engine(engine_right);
				if (engine_left != engine_right) {
					safe_stop_engine(engine_left);
				}
				engines_running = false;
			}
			right_started = false;
			left_started = false;
			intensity_right = 0.0f;
			intensity_left = 0.0f;
		}
	};

	// -----------------------------------------------------------------------
	// Construction / destruction
	// -----------------------------------------------------------------------
	DualSenseTriggers::DualSenseTriggers() {
		impl = new Impl();
		set_process(true); // drive the adaptive-trigger self-test timer
	}

	void DualSenseTriggers::_process(double p_delta) {
		(void)p_delta;
		if (impl && (impl->selftest_phase != 0 || impl->any_effect_active() ||
					impl->verify_timer > 0 || impl->verify_report_timer > 0 ||
					impl->haptics_rearm_timer > 0 || impl->haptics_ping_timer > 0 ||
					impl->intensity_right > 0.0f || impl->intensity_left > 0.0f)) {
			impl->tick();
		}
		// Mic-button element census: retry ~1 Hz until the 0x00CD element
		// shows up (HID device matching completes asynchronously after the
		// pad is already attached).
		if (impl && impl->mic_hid_manager != nullptr &&
				impl->mic_element == nullptr && --impl->mic_census_timer <= 0) {
			impl->mic_census_timer = 60;
			impl->mic_hid_census();
		}
		// CoreAudio mic-mute probe (~4 Hz): the pad's BT HID interfaces never
		// stream the 0x00CD value; macOS consumes the mute toggle on its own
		// audio device instead. One discovery dump per attach, then poll.
		if (impl && impl->mic_hid_manager != nullptr) {
			if (--impl->mic_audio_timer <= 0) {
				impl->mic_audio_timer = 15; // ~4 Hz at 60 fps
				if (!impl->mic_audio_dump_done) {
					impl->mic_audio_dump_done = 1;
					impl->audio_discovery_dump();
				}
				impl->probe_audio_mute();
			}
		}
	}

	DualSenseTriggers::~DualSenseTriggers() {
		if (impl) {
			// Mark Impl dead FIRST, so any scan-thread block already queued
			// on the main queue no-ops even though Impl is about to be
			// deleted. The flag is a deliberately leaked heap cell (never
			// freed) so late-running blocks can read it safely.
			impl->alive_flag->store(false, std::memory_order_relaxed);
			// Stop the background scan thread so it can never touch Impl
			// after it is deleted.
			impl->stop_scan = true;
			if (impl->scan_thread) {
				impl->scan_thread->join();
				delete impl->scan_thread;
				impl->scan_thread = nullptr;
			}
			// Then remove the GCController notification observers: the
			// block-based observers capture the Impl pointer raw, and the
			// notification center may hold/deliver them asynchronously.
			//
			// NOTE: no dispatch_sync to the main queue here. During project
			// close the object destructor can run ON the main thread (Godot
			// deletes the node while generating editor docs on the main
			// thread), and dispatch_sync(main) from the main thread is an
			// instant deadlock/abort — the dispatch_sync_f_slow frames in
			// the crash log.
			for (id token in impl->observers) {
				[[NSNotificationCenter defaultCenter] removeObserver:token];
			}
			[impl->observers removeAllObjects];
			// Kill the touch HID callback liveness flag before Impl dies: the
			// IOKit run-loop source can still fire it briefly after teardown.
			impl->touch_alive->store(false, std::memory_order_relaxed);
			impl->close_touch_hid();
			// Close the mic HID manager + tear down speaker routing too.
			// close_mic_hid() flips mic_alive false (late HID callbacks no-op)
			// and calls speaker_disable(). Without this, a node destroyed by a
			// scene swap left the mic manager scheduled on the main run loop
			// with a raw Impl* refcon — the next pad HID report dereferenced
			// freed memory (SIGSEGV inside IOKit's input callback).
			impl->close_mic_hid();
			// Same for the private speaker output manager (only ever opened by
			// set_speaker_enabled / speaker test paths).
			impl->speaker_close_hid();
			{
				std::lock_guard<std::mutex> lock(impl->haptics_mutex);
				impl->stop_all();
			}
			delete impl;
			impl = nullptr;
		}
	}

	// -----------------------------------------------------------------------
	// Binding (API unchanged from the raw-IOHID implementation)
	// -----------------------------------------------------------------------
	void DualSenseTriggers::_bind_methods() {
		ClassDB::bind_method(D_METHOD("connect_dualsense"), &DualSenseTriggers::connect_dualsense);
		ClassDB::bind_method(D_METHOD("set_right_trigger_resistance", "start_zone", "force"), &DualSenseTriggers::set_right_trigger_resistance);
		ClassDB::bind_method(D_METHOD("set_left_trigger_resistance", "start_zone", "force"), &DualSenseTriggers::set_left_trigger_resistance);
		ClassDB::bind_method(D_METHOD("set_right_trigger_weapon", "start_zone", "end_zone", "force"), &DualSenseTriggers::set_right_trigger_weapon);
		ClassDB::bind_method(D_METHOD("set_left_trigger_weapon", "start_zone", "end_zone", "force"), &DualSenseTriggers::set_left_trigger_weapon);
		ClassDB::bind_method(D_METHOD("set_right_trigger_vibration", "start_zone", "amplitude", "frequency"), &DualSenseTriggers::set_right_trigger_vibration);
		ClassDB::bind_method(D_METHOD("set_left_trigger_vibration", "start_zone", "amplitude", "frequency"), &DualSenseTriggers::set_left_trigger_vibration);
		ClassDB::bind_method(D_METHOD("reset_triggers"), &DualSenseTriggers::reset_triggers);
		ClassDB::bind_method(D_METHOD("update_motion"), &DualSenseTriggers::update_motion);
		ClassDB::bind_method(D_METHOD("get_motion_rotation_rate"), &DualSenseTriggers::get_motion_rotation_rate);
		ClassDB::bind_method(D_METHOD("get_motion_user_acceleration"), &DualSenseTriggers::get_motion_user_acceleration);
		ClassDB::bind_method(D_METHOD("get_motion_gravity"), &DualSenseTriggers::get_motion_gravity);
		ClassDB::bind_method(D_METHOD("get_motion_acceleration"), &DualSenseTriggers::get_motion_acceleration);
		ClassDB::bind_method(D_METHOD("get_motion_attitude"), &DualSenseTriggers::get_motion_attitude);
		ClassDB::bind_method(D_METHOD("has_motion_rotation_rate"), &DualSenseTriggers::has_motion_rotation_rate);
		ClassDB::bind_method(D_METHOD("get_mic_button"), &DualSenseTriggers::get_mic_button);
		ClassDB::bind_method(D_METHOD("has_mic_button"), &DualSenseTriggers::has_mic_button);
		ClassDB::bind_method(D_METHOD("get_touch_state"), &DualSenseTriggers::get_touch_state);
		ClassDB::bind_method(D_METHOD("has_touchpad"), &DualSenseTriggers::has_touchpad);
		ClassDB::bind_method(D_METHOD("speaker_enable"), &DualSenseTriggers::speaker_enable);
		ClassDB::bind_method(D_METHOD("speaker_disable"), &DualSenseTriggers::speaker_disable);
		ClassDB::bind_method(D_METHOD("speaker_play_test"), &DualSenseTriggers::speaker_play_test);
		ClassDB::bind_method(D_METHOD("speaker_list_devices"), &DualSenseTriggers::speaker_list_devices);
		ClassDB::bind_method(D_METHOD("is_speaker_routed"), &DualSenseTriggers::is_speaker_routed);
		ClassDB::bind_method(D_METHOD("set_speaker_enabled", "enabled"), &DualSenseTriggers::set_speaker_enabled);
		ClassDB::bind_method(D_METHOD("set_speaker_volume", "volume"), &DualSenseTriggers::set_speaker_volume);
		ClassDB::bind_method(D_METHOD("get_battery_level"), &DualSenseTriggers::get_battery_level);
		ClassDB::bind_method(D_METHOD("get_battery_state"), &DualSenseTriggers::get_battery_state);
		ClassDB::bind_method(D_METHOD("set_vibration", "right", "left"), &DualSenseTriggers::set_vibration);
		ClassDB::bind_method(D_METHOD("set_vibration_sharp", "right", "left", "sharpness", "sharpness_left"), &DualSenseTriggers::set_vibration_sharp, DEFVAL(-1));
		ClassDB::bind_method(D_METHOD("play_transient", "right", "left", "sharpness"), &DualSenseTriggers::play_transient);
		ClassDB::bind_method(D_METHOD("stop_vibration"), &DualSenseTriggers::stop_vibration);
		ClassDB::bind_method(D_METHOD("set_lightbar", "r", "g", "b"), &DualSenseTriggers::set_lightbar);
		ClassDB::bind_method(D_METHOD("reset_lightbar"), &DualSenseTriggers::reset_lightbar);
		ClassDB::bind_method(D_METHOD("get_transport"), &DualSenseTriggers::get_transport);
		ClassDB::bind_method(D_METHOD("set_startup_check", "enabled"), &DualSenseTriggers::set_startup_check);
		ClassDB::bind_method(D_METHOD("set_verbose_startup", "enabled"), &DualSenseTriggers::set_verbose_startup);
	}

	void DualSenseTriggers::set_startup_check(bool enabled) {
		if (impl) {
			impl->startup_check = enabled;
		}
	}

	void DualSenseTriggers::set_verbose_startup(bool enabled) {
		if (impl) {
			impl->verbose_startup = enabled;
		}
	}

	// -----------------------------------------------------------------------
	// Connection
	// -----------------------------------------------------------------------
	bool DualSenseTriggers::connect_dualsense() {
		// Already attached: just confirm.
		if (impl->connected()) {
			return true;
		}

		// Arm the auto-attach machinery FIRST (idempotent): even when this
		// call fails to find a pad, the notification observers and the
		// background scan thread stay armed, so a pad connected later
		// (re-pairing, plugging in USB, waking from sleep) attaches itself
		// and logs — no Godot restart needed.
		impl->arm_auto_attach();

		// GameController delivers connection state through the controller
		// array; a short poll handles pads connected before this call. The
		// array is only populated once the GameController system service has
		// enumerated devices, so give it a moment (bounded, non-blocking UI).
		GCController *found = nil;
		for (int i = 0; i < 25; i++) {
			found = impl->find_dualsense();
			if (found != nil) {
				break;
			}
			// Yield to the main run loop so GCController's own discovery can
			// make progress while we wait.
			CFRunLoopRunInMode(kCFRunLoopDefaultMode, 0.02, false);
		}

		if (found == nil) {
			if (impl->verbose_startup) {
				UtilityFunctions::push_warning("DualSenseTriggers: no DualSense controller found yet — auto-attach armed; it will connect automatically when the pad appears");
			}
			return false;
		}

		impl->attach(found);
		return true;
	}

	String DualSenseTriggers::get_transport() const {
		if (!impl->connected()) {
			return "Disconnected";
		}
		return impl->transport ? String::utf8(impl->transport.UTF8String) : "USB";
	}

	// -----------------------------------------------------------------------
	// Light bar (controller RGB)
	// -----------------------------------------------------------------------
	void DualSenseTriggers::set_lightbar(double r, double g, double b) {
		if (!impl || !impl->controller) {
			return;
		}
		GCDeviceLight *light = impl->controller.light;
		if (!light) {
			return;
		}
		GCColor *color = [[GCColor alloc] initWithRed:(float)r green:(float)g blue:(float)b];
		light.color = color;
	}

	void DualSenseTriggers::reset_lightbar() {
		if (!impl || !impl->controller) {
			return;
		}
		GCDeviceLight *light = impl->controller.light;
		if (!light) {
			return;
		}
		// Default DualSense light bar: soft white.
		GCColor *color = [[GCColor alloc] initWithRed:1.0f green:1.0f blue:1.0f];
		light.color = color;
	}

	// -----------------------------------------------------------------------
	// Adaptive trigger effects
	// -----------------------------------------------------------------------
	void DualSenseTriggers::set_right_trigger_resistance(int start_zone, int force) {
		Impl::TriggerEffect eff;
		eff.kind = Impl::EffectFeedback;
		eff.a = Impl::zone_to_float(start_zone);
		eff.c = Impl::force_to_float(force);
		impl->set_effect(true, eff);
	}

	void DualSenseTriggers::set_left_trigger_resistance(int start_zone, int force) {
		Impl::TriggerEffect eff;
		eff.kind = Impl::EffectFeedback;
		eff.a = Impl::zone_to_float(start_zone);
		eff.c = Impl::force_to_float(force);
		impl->set_effect(false, eff);
	}

	void DualSenseTriggers::set_right_trigger_weapon(int start_zone, int end_zone, int force) {
		float start = Impl::zone_to_float(start_zone);
		float end = Impl::zone_to_float(end_zone);
		// GameController requires endPosition > startPosition for weapon mode.
		if (end <= start) {
			end = std::fmin(start + 1.0f / 9.0f, 1.0f);
			if (end <= start) {
				start = std::fmax(end - 1.0f / 9.0f, 0.0f);
			}
		}
		Impl::TriggerEffect eff;
		eff.kind = Impl::EffectWeapon;
		eff.a = start;
		eff.b = end;
		eff.c = Impl::force_to_float(force);
		impl->set_effect(true, eff);
	}

	void DualSenseTriggers::set_left_trigger_weapon(int start_zone, int end_zone, int force) {
		float start = Impl::zone_to_float(start_zone);
		float end = Impl::zone_to_float(end_zone);
		if (end <= start) {
			end = std::fmin(start + 1.0f / 9.0f, 1.0f);
			if (end <= start) {
				start = std::fmax(end - 1.0f / 9.0f, 0.0f);
			}
		}
		Impl::TriggerEffect eff;
		eff.kind = Impl::EffectWeapon;
		eff.a = start;
		eff.b = end;
		eff.c = Impl::force_to_float(force);
		impl->set_effect(false, eff);
	}

	void DualSenseTriggers::set_right_trigger_vibration(int start_zone, int amplitude, int frequency) {
		Impl::TriggerEffect eff;
		eff.kind = Impl::EffectVibration;
		eff.a = Impl::zone_to_float(start_zone);
		eff.b = Impl::force_to_float(amplitude);
		eff.c = Impl::force_to_float(frequency);
		impl->set_effect(true, eff);
	}

	void DualSenseTriggers::set_left_trigger_vibration(int start_zone, int amplitude, int frequency) {
		Impl::TriggerEffect eff;
		eff.kind = Impl::EffectVibration;
		eff.a = Impl::zone_to_float(start_zone);
		eff.b = Impl::force_to_float(amplitude);
		eff.c = Impl::force_to_float(frequency);
		impl->set_effect(false, eff);
	}

	void DualSenseTriggers::reset_triggers() {
		Impl::TriggerEffect eff; // EffectOff
		impl->set_effect(true, eff);
		impl->set_effect(false, eff);
	}

	// -----------------------------------------------------------------------
	// Motion sensors (gyroscope / accelerometer / attitude)
	// -----------------------------------------------------------------------

	// Pull the latest GCMotion sample from the attached pad. The DualSense
	// IMU streams only while sensors are active, so poke sensorsActive here
	// as well; GDScript is expected to call this at a modest rate (~30 Hz).
	void DualSenseTriggers::update_motion() {
		if (!impl || impl->controller == nil) {
			return;
		}
		GCMotion *motion = impl->controller.motion;
		if (motion == nil) {
			return;
		}
		if (motion.sensorsRequireManualActivation && !motion.sensorsActive) {
			motion.sensorsActive = true;
		}
		if (!motion.sensorsActive) {
			return; // not streaming yet; keep previous sample
		}
		impl->motion_gyro[0] = motion.rotationRate.x;
		impl->motion_gyro[1] = motion.rotationRate.y;
		impl->motion_gyro[2] = motion.rotationRate.z;
		impl->motion_accel[0] = motion.acceleration.x;
		impl->motion_accel[1] = motion.acceleration.y;
		impl->motion_accel[2] = motion.acceleration.z;
		impl->motion_grav[0] = motion.gravity.x;
		impl->motion_grav[1] = motion.gravity.y;
		impl->motion_grav[2] = motion.gravity.z;
		if (motion.hasAttitude) {
			GCQuaternion q = motion.attitude; // struct: x, y, z, w
			impl->motion_attitude[0] = q.x;
			impl->motion_attitude[1] = q.y;
			impl->motion_attitude[2] = q.z;
			impl->motion_attitude[3] = q.w;
		}
		impl->motion_valid = true;
	}

	// -----------------------------------------------------------------------
	// Mic button (HID consumer usage 0x00CD)
	// -----------------------------------------------------------------------
	float DualSenseTriggers::get_mic_button() const {
		if (!impl) {
			return -1.0f;
		}
		return (float)impl->mic_value;
	}

	bool DualSenseTriggers::has_mic_button() const {
		return impl && impl->mic_element != nullptr;
	}

	// -----------------------------------------------------------------------
	// Touchpad (raw HID input reports)
	// -----------------------------------------------------------------------
	Array DualSenseTriggers::get_touch_state() const {
		Array out;
		if (!impl) {
			for (int i = 0; i < 8; i++) {
				out.append(0.0f);
			}
			return out;
		}
		out.append(impl->touch_active[0] ? 1.0f : 0.0f);
		out.append((float)impl->touch_x[0]);
		out.append((float)impl->touch_y[0]);
		out.append(impl->touch_active[1] ? 1.0f : 0.0f);
		out.append((float)impl->touch_x[1]);
		out.append((float)impl->touch_y[1]);
		out.append(impl->touch_click ? 1.0f : 0.0f);
		out.append(impl->touch_seen ? 1.0f : 0.0f);
		return out;
	}

	bool DualSenseTriggers::has_touchpad() const {
		return impl && impl->touch_seen;
	}

	// -----------------------------------------------------------------------
	// Built-in speaker (CoreAudio default-output route to the pad)
	// -----------------------------------------------------------------------
	bool DualSenseTriggers::speaker_enable() {
		return impl ? impl->speaker_enable() : false;
	}

	void DualSenseTriggers::speaker_disable() {
		if (impl) {
			impl->speaker_disable();
		}
	}

	void DualSenseTriggers::speaker_play_test() {
		if (impl) {
			impl->speaker_play_test();
		}
	}

	void DualSenseTriggers::speaker_list_devices() {
		if (impl) {
			impl->speaker_list_devices();
		}
	}

	bool DualSenseTriggers::is_speaker_routed() const {
		return impl && impl->speaker_device_id != kAudioObjectUnknown;
	}

	bool DualSenseTriggers::set_speaker_enabled(bool enabled) {
		return impl ? impl->set_speaker_enabled(enabled) : false;
	}

	void DualSenseTriggers::set_speaker_volume(int volume) {
		if (impl) {
			impl->set_speaker_volume(volume);
		}
	}

	bool DualSenseTriggers::has_motion_rotation_rate() const {
		if (!impl || impl->controller == nil || impl->controller.motion == nil) {
			return false;
		}
		return impl->controller.motion.hasRotationRate;
	}

	Array DualSenseTriggers::get_motion_rotation_rate() const {
		Array out;
		for (int i = 0; i < 3; i++) {
			out.append(impl->motion_gyro[i]);
		}
		return out;
	}

	// User acceleration = linear acceleration minus gravity. GCMotion's
	// own userAcceleration is frequently left at (0,0,0) on the DualSense
	// (BT especially), while gravity IS streamed — derive it here.
	Array DualSenseTriggers::get_motion_user_acceleration() const {
		Array out;
		for (int i = 0; i < 3; i++) {
			out.append(impl->motion_accel[i] - impl->motion_grav[i]);
		}
		return out;
	}

	Array DualSenseTriggers::get_motion_gravity() const {
		Array out;
		for (int i = 0; i < 3; i++) {
			out.append(impl->motion_grav[i]);
		}
		return out;
	}

	// -----------------------------------------------------------------------
	// Battery
	// -----------------------------------------------------------------------

	float DualSenseTriggers::get_battery_level() const {
		if (!impl || impl->controller == nil || impl->controller.battery == nil) {
			return -1.0f; // no battery info
		}
		return impl->controller.battery.batteryLevel;
	}

	int DualSenseTriggers::get_battery_state() const {
		if (!impl || impl->controller == nil || impl->controller.battery == nil) {
			return 0;
		}
		switch (impl->controller.battery.batteryState) {
			case GCDeviceBatteryStateDischarging: return 1;
			case GCDeviceBatteryStateCharging: return 2;
			case GCDeviceBatteryStateFull: return 3;
			default: return 0;
		}
	}

	Array DualSenseTriggers::get_motion_acceleration() const {
		Array out;
		for (int i = 0; i < 3; i++) {
			out.append(impl->motion_accel[i]);
		}
		return out;
	}

	Array DualSenseTriggers::get_motion_attitude() const {
		Array out;
		for (int i = 0; i < 4; i++) {
			out.append(impl->motion_attitude[i]);
		}
		return out;
	}

	// -----------------------------------------------------------------------
	// Haptic vibration motors
	// -----------------------------------------------------------------------
	void DualSenseTriggers::set_vibration(double right, double left) {
		set_vibration_sharp(right, left, 0.5);
	}

	void DualSenseTriggers::set_vibration_sharp(double right, double left, double sharpness,
			double sharpness_left) {
		std::lock_guard<std::mutex> lock(impl->haptics_mutex);
		if (!impl->ensure_engines()) {
			return;
		}
		// Latch the sharpness so the per-frame re-arm in tick() rebuilds the
		// continuous events with the same texture. sharpness_left < 0 means
		// "not specified": mirror the right (weak-handle) sharpness so a
		// single-sharpness call keeps both handles on one texture.
		impl->sharpness_right = std::fmin(std::fmax((float)sharpness, 0.0f), 1.0f);
		impl->sharpness_left = sharpness_left < 0.0
				? impl->sharpness_right
				: std::fmin(std::fmax((float)sharpness_left, 0.0f), 1.0f);
		impl->set_continuous_intensity(true, impl->engine_right, impl->player_right, impl->intensity_right, (float)right, impl->sharpness_right);
		impl->set_continuous_intensity(false, impl->engine_left, impl->player_left, impl->intensity_left, (float)left, impl->sharpness_left);
	}

	void DualSenseTriggers::play_transient(double right, double left, double sharpness) {
		std::lock_guard<std::mutex> lock(impl->haptics_mutex);
		if (!impl->ensure_engines()) {
			return;
		}
		// Transients self-terminate in hardware: deliberately no changes to
		// player_right/left, intensity_right/left, or the re-arm timer.
		impl->fire_transient(true, impl->engine_right, (float)right, (float)left, (float)sharpness);
		impl->fire_transient(false, impl->engine_left, (float)right, (float)left, (float)sharpness);
	}

	void DualSenseTriggers::stop_vibration() {
		std::lock_guard<std::mutex> lock(impl->haptics_mutex);
		// Cancel any pending re-arm so the stopped state sticks.
		impl->haptics_rearm_timer = 0;
		// Stop the continuous players without tearing the engines down, so
		// the next set_vibration() starts instantly.
		if (impl->player_right != nil) {
			Impl::safe_stop_player(impl->player_right);
			impl->player_right = nil;
			impl->intensity_right = 0.0f;
		}
		if (impl->player_left != nil) {
			Impl::safe_stop_player(impl->player_left);
			impl->player_left = nil;
			impl->intensity_left = 0.0f;
		}
	}

} // namespace godot