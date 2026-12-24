# godot-cpp's SConscript registers the platform/arch/target Variables (its
# custom "godotcpp" tool) and builds the static godot-cpp library, returning
# the fully configured env.
env = SConscript("godot-cpp/SConstruct")

# Output naming contract (see dualsense_triggers.gdextension):
#   libdualsense_triggers.{platform}.{target_short}.{arch}.dylib in bin/
_target = env["target"]
_target_short = _target
if _target == "template_debug":
    _target_short = "debug"
elif _target == "template_release":
    _target_short = "release"
else:
    _target_short = _target

if env["platform"] == "macos":
    # Note: env["LIBSUFFIX"] is the *static* library suffix (".a"); shared
    # libraries use SHLINKSUFFIX (".dylib").
    #
    # The macOS backend is Objective-C++ (src/dualsense_triggers.mm) and uses
    # Apple's GameController (GCDualSenseGamepad adaptive triggers) and
    # CoreHaptics (per-handle CHHapticEngine). No external libraries: the old
    # hidapi dependency was removed with the pivot away from raw IOHID.
    env.Append(
        FRAMEWORKS=["GameController", "CoreHaptics", "Foundation", "IOKit", "AppKit", "CoreAudio", "AudioToolbox"],
        CPPPATH=["src"],
        CXXFLAGS=env.get("CXXFLAGS", "") + " -fobjc-arc -x objective-c++",
    )
    # SHLINKFLAGS is a frozen snapshot of LINKFLAGS taken when the link tool
    # was initialized, so appending to LINKFLAGS here is not enough — the
    # framework flags must be set on SHLINKFLAGS directly.
    env["SHLINKFLAGS"] = (
        env.get("SHLINKFLAGS", "")
        + " -framework GameController -framework CoreHaptics -framework Foundation -framework IOKit -framework AppKit -framework CoreAudio -framework AudioToolbox"
    )

_extension = env.SharedLibrary(
    target=f"bin/libdualsense_triggers.{env['platform']}.{_target_short}.{env['arch']}.dylib",
    source=[
        "src/register_types.cpp",
        "src/dualsense_triggers.mm",
    ],
)

# godot-cpp's SConscript sets the static godot-cpp library as THE default
# target (env.Default), which would otherwise shadow our SharedLibrary when
# no target is given on the command line.
env.Default(_extension)