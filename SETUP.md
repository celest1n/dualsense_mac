# Building godot-cpp for dualsense_mac (source builds only)

You only need this file if you are **rebuilding the dylibs from source**
(e.g. on an Intel Mac, after editing `src/`, or for a custom Godot 4.x
version). To simply *use* the extension, see README.md — the prebuilt
arm64 dylibs in `bin/` are ready to copy.

## 1. Vendor godot-cpp

The extension expects godot-cpp **inside** the addon folder so the
self-contained `SConstruct` can find it without external paths:

```
addons/dualsense_triggers/
├── godot-cpp/        ← clone here
├── src/
├── SConstruct
└── dualsense_triggers.gdextension
```

Pick the godot-cpp branch matching your Godot engine version:

| Godot engine | godot-cpp branch/tag        |
|--------------|-----------------------------|
| 4.3.x        | `godot-4.3-stable`          |
| 4.4.x        | `godot-4.4-stable`          |
| 4.5.x        | `godot-4.5-stable` (used during development of this code) |
| 4.6.x        | `godot-4.5-stable` works (extension ABI compatible; 4.6 tag also fine) |

```bash
cd addons/dualsense_triggers
git clone --branch godot-4.5-stable --depth 1 \
    https://github.com/godotengine/godot-cpp
```

> Keep godot-cpp out of your project's own git history if you like — it is
> a build dependency only and never ships with the game.

## 2. Toolchain

```bash
xcode-select --install          # clang, macOS SDK
pip3 install scons
```

## 3. Build

Run from **inside** `addons/dualsense_triggers/` (the SConstruct is
self-contained; it references nothing outside this folder):

```bash
# Apple Silicon (default target machine):
scons platform=macos arch=arm64 target=template_debug
scons platform=macos arch=arm64 target=template_release

# Intel Mac:
scons platform=macos arch=x86_64 target=template_release
```

Output lands in `bin/`:

```
bin/libdualsense_triggers.macos.debug.arm64.dylib
bin/libdualsense_triggers.macos.release.arm64.dylib
```

These names are a hard contract with `dualsense_triggers.gdextension` —
do not rename them. The `[libraries]` section of the manifest already
lists `debug.x86_64` / `release.x86_64` entries, so Intel output is picked
up automatically once built.

Expected build noise: 7 `IOMasterPort` deprecation warnings from the
vendored IOKit usage in `src/dualsense_triggers.mm`. Everything else
should be silent.

## 4. Sanity check

Open (or re-open) the project in the Godot editor. `Project → Project
Settings → Plugins` should show *dualsense_triggers* as active, and the
output console should stay free of
`ERROR: Can't load library ... dylib` lines.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `scons: command not found` | `pip3 install scons` (or `brew install scons`) |
| `error: no such file or directory: 'godot-cpp/SConstruct'` | godot-cpp not cloned into the addon folder (step 1) |
| `ERROR: Can't load library res://addons/.../bin/...dylib` | dylib missing/arch mismatch — rebuild for your arch |
| Editor works, exported build has no haptics | you built `template_debug` only — build `template_release` too |
| `Undefined symbols` on link | godot-cpp version mismatch — use the branch for your engine version (table above) and delete `godot-cpp/bin/` + rebuild objects |
| Trigger effects silent in background | macOS drops output from non-frontmost apps — expected; bring the app forward |