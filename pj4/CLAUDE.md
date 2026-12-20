# pj4 — PlotJuggler 4 drone plugins

Plugins built against the `plotjuggler_sdk` Conan package (from the `plotjuggler-conan` remote; no sibling
checkout needed). SDK docs: https://github.com/PlotJuggler/plotjuggler_sdk. Reference plugins:
https://github.com/PlotJuggler/pj-official-plugins.

## Build and test

```bash
./build.sh [--debug] [--package]   # conan install + cmake + build (PowerShell: ./build.ps1 [-Debug])
./test.sh              # ctest
./build.sh --clean [build|dist|all]   # delete build/ (default), dist/ or both (PowerShell: ./build.ps1 -Clean [...])
```

- Bump the SDK by editing `SDK_VERSION`; `conan install` fetches it from the remote.
  To build against an unreleased local SDK checkout: `./build.sh --sdk-path /path/to/plotjuggler_sdk`.
- New plugin: copy `plugins/hello_source`, keep `pj_configure_plugin()`; it is discovered automatically.
  Add its third-party deps to `conanfile.py`.
- Warnings are errors (`PJ_WARNING_FLAGS`). Style: Google clang-format, 120 columns (`pre-commit run -a`).

## Shared code

`../core/` (`pj_drone::core`, pure C++20, no Qt / SDK) holds what both PJ3 and PJ4 plugins can share: the ArduPilot
BIN reader (`pj_drone::ardupilot`: prescan / decode into a `TopicSink`, collectors, parameter / file / mode tools; see
`core/include/pj_drone_core/ardupilot/README.md`) and a memory-mapped file. Plugins link it; keep SDK types out of it.
Its tests (`pj_drone_core_test`) run with `./test.sh`.

## Package

`./build.sh --package [plugin...]` (PowerShell: `./build.ps1 -Package`) builds, then zips the plugins into `dist/`
(Debug builds go to `dist/debug/`), then checks them with `release_tools.py` (`validate-manifest`,
`verify-version-consistency`, `validate-distribution-package`). Manifests need `category` and
`min_sdk_required` (<= `SDK_VERSION`).
Extra files (xml, etc.) go in `plugins/<p>/resources/`; they are copied alongside the binary and manifest.
The ZIP has a single top-level `<plugin id>/` entry containing everything.

`scripts/release_tools.py` is a copy of the pj-official-plugins one (registry submission / release tagging scripts
from there were NOT ported). Its local changes are marked `pj-drone:` (plugins/ layout, `resources/` bundling, Windows
temp-dir cleanup); re-apply them when syncing from upstream. `scripts/vendor/feature_floor_check.py` is the SDK's
floor checker that it imports: refresh it from the SDK package whenever `SDK_VERSION` is bumped.
