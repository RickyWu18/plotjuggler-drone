#!/usr/bin/env bash
# Build the PJ4 drone plugins on Windows (Git Bash), Linux and macOS.
#   ./build.sh                       Release build, all plugins  -> build/all/
#   ./build.sh <plugin> [plugin...]  Only the named plugins (dirs under plugins/)
#                                    -> build/<plugin>[+<plugin>...]/
#   ./build.sh --debug [...]         Debug build                 -> <the above>/debug/
#   ./build.sh --package [...]       After building, zip the built plugins into dist/ (Debug: dist/debug/)
#   ./build.sh --sdk-path DIR [...]  Build against the unreleased plotjuggler_sdk checked out at DIR
#                                    (conan create as plotjuggler_sdk/<DIR/VERSION>@local/dev)
#   ./build.sh --clean [build|dist|all]
#                                    Delete build/ (default), dist/, or both (every scope and config), then exit;
#                                    builds nothing
# Plugins land in <build dir>/bin/.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
USAGE="Usage: ./build.sh [--debug] [--package] [--sdk-path DIR] [plugin ...] | ./build.sh --clean [build|dist|all]"

BUILD_TYPE=Release
DEBUG_SUFFIX=
SDK_PATH=
PACKAGE=0
PLUGINS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --clean)
      [[ $# -le 2 ]] || { echo "${USAGE}"; exit 1; }
      case "${2:-build}" in
        build) rm -rf "${ROOT}/build" ;;
        dist) rm -rf "${ROOT}/dist" ;;
        all) rm -rf "${ROOT}/build" "${ROOT}/dist" ;;
        *) echo "${USAGE}"; exit 1 ;;
      esac
      echo "build.sh: cleaned ${2:-build}"
      exit 0
      ;;
    --debug) BUILD_TYPE=Debug; DEBUG_SUFFIX=/debug ;;
    --package) PACKAGE=1 ;;
    --sdk-path)
      [[ $# -ge 2 ]] || { echo "${USAGE}"; exit 1; }
      SDK_PATH="$2"; shift
      [[ -f "${SDK_PATH}/conanfile.py" && -f "${SDK_PATH}/VERSION" ]] \
        || { echo "Not a plotjuggler_sdk checkout (conanfile.py/VERSION missing): ${SDK_PATH}"; exit 1; }
      SDK_PATH="$(cd "${SDK_PATH}" && pwd)"
      ;;
    -*) echo "${USAGE}"; exit 1 ;;
    *)
      [[ -f "${ROOT}/plugins/$1/CMakeLists.txt" ]] || { echo "Unknown plugin: $1"; exit 1; }
      PLUGINS+=("$1")
      ;;
  esac
  shift
done

PJ_PLUGINS=""
SCOPE=all
if [[ ${#PLUGINS[@]} -gt 0 ]]; then
  PJ_PLUGINS="$(IFS=';'; echo "${PLUGINS[*]}")"
  SCOPE="$(IFS='+'; echo "${PLUGINS[*]}")"
fi
BUILD_DIR="${ROOT}/build/${SCOPE}"
BUILD_DIR="${BUILD_DIR}${DEBUG_SUFFIX}"
# Read by conanfile.py (fetch only the selected plugins' deps) and passed to CMake below.
export BUILD_TYPE PJ_PLUGINS

if [[ -n "${SDK_PATH}" ]]; then
  # Local SDK: build it into the cache under @local/dev so it never shadows a released package.
  SDK_VER="$(tr -d '[:space:]' < "${SDK_PATH}/VERSION")"
  export PJ_SDK_REF="plotjuggler_sdk/${SDK_VER}@local/dev"
  echo "build.sh: building ${PJ_SDK_REF} from ${SDK_PATH}"
  conan create "${SDK_PATH}" --user=local --channel=dev -s build_type="${BUILD_TYPE}" -s compiler.cppstd=20 \
    --build="plotjuggler_sdk/*" --build=missing
fi

# Otherwise plotjuggler_sdk/<SDK_VERSION> is resolved from the plotjuggler-conan remote by `conan install`.
conan install "${ROOT}" --output-folder="${BUILD_DIR}" --build=missing \
  -s build_type="${BUILD_TYPE}" -s compiler.cppstd=20

CCACHE_ARGS=()
if command -v ccache >/dev/null 2>&1; then
  CCACHE_ARGS=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
fi
GEN_ARGS=()
# Conan's toolchain targets the Visual Studio generator on Windows; Ninja elsewhere.
if [[ "${OSTYPE:-}" != msys* && "${OSTYPE:-}" != cygwin* ]] && command -v ninja >/dev/null 2>&1; then
  GEN_ARGS=(-G Ninja)
fi

cmake -S "${ROOT}" -B "${BUILD_DIR}" ${GEN_ARGS[@]+"${GEN_ARGS[@]}"} \
  -DCMAKE_TOOLCHAIN_FILE="${BUILD_DIR}/conan_toolchain.cmake" \
  -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" -DPJ_PLUGINS="${PJ_PLUGINS}" ${CCACHE_ARGS[@]+"${CCACHE_ARGS[@]}"}
# nproc is GNU coreutils (absent on macOS); fall back to sysctl, then to 4.
JOBS="$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 4)"
cmake --build "${BUILD_DIR}" --config "${BUILD_TYPE}" -j "${JOBS}"

# Package exactly what was just built (BUILD_DIR/bin), so no build dir is ever guessed.
# dist/<id>-<version>-<os>-<arch>.zip (Debug: dist/debug/) with a single top-level <id>/ entry (PJ requirement);
# files in plugins/<p>/resources/ are copied into <id>/ too.
if [[ "${PACKAGE}" == 1 ]]; then
  DIST_DIR="${ROOT}/dist"
  [[ "${BUILD_TYPE}" == Debug ]] && DIST_DIR="${ROOT}/dist/debug"
  case "$(uname -s)" in
    MINGW*|MSYS*|CYGWIN*) OS_LABEL=windows ;;
    Darwin) OS_LABEL=macos ;;
    *) OS_LABEL=linux ;;
  esac
  ARCH="${ARCH:-$(uname -m | sed 's/AMD64/x86_64/')}"
  PY="$(command -v python3 || command -v python)"
  TOOLS="${ROOT}/scripts/release_tools.py"
  PKG_PLUGINS=(${PLUGINS[@]+"${PLUGINS[@]}"})
  if [[ ${#PKG_PLUGINS[@]} -eq 0 ]]; then
    for d in "${ROOT}"/plugins/*/; do [[ -f "${d}manifest.json" ]] && PKG_PLUGINS+=("$(basename "$d")"); done
  fi
  for p in "${PKG_PLUGINS[@]}"; do
    manifest="${ROOT}/plugins/${p}/manifest.json"
    "$PY" "${TOOLS}" validate-manifest "${manifest}"
    id="$("$PY" -c 'import json,sys; print(json.load(open(sys.argv[1]))["id"])' "${manifest}")"
    version="$("$PY" -c 'import json,sys; print(json.load(open(sys.argv[1]))["version"])' "${manifest}")"
    stage_dir="${DIST_DIR}/${id}"
    rm -rf "${stage_dir}"  # drop leftovers from earlier runs so they don't end up in the ZIP
    "$PY" "${TOOLS}" verify-version-consistency "$p" --build-dir "${BUILD_DIR}/bin" --expected-version "${version}"
    # release_tools stages <dist>/<id>/ (binary, manifest.json, resources/) and prints the zip name on stdout;
    # it never writes the zip itself.
    zip_name="$("$PY" "${TOOLS}" create-distribution-package "$p" \
      --build-dir "${BUILD_DIR}/bin" --output-dir "${DIST_DIR}" --os-label "${OS_LABEL}" --arch "${ARCH}" | tail -n 1)"
    "$PY" - "${stage_dir}" "${DIST_DIR}/${zip_name}" <<'PYEOF'
import sys, zipfile
from pathlib import Path
src, dst = Path(sys.argv[1]), Path(sys.argv[2])
dst.unlink(missing_ok=True)
with zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as zf:
    top = src.name
    zf.writestr(top + "/", "")
    for f in sorted(src.rglob("*")):
        arc = f"{top}/{f.relative_to(src).as_posix()}"
        if f.is_dir():
            zf.writestr(arc + "/", "")
        else:
            zf.write(f, arc)
print(f"Created {dst}")
PYEOF
    "$PY" "${TOOLS}" validate-distribution-package "${DIST_DIR}/${zip_name}"
  done
fi
