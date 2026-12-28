#!/usr/bin/env bash
# Run from the source root. Never opens a peripheral.
set -euo pipefail
platform=${1:?host or x5}
san=${2:-none}
build=${3:?specify a fresh build directory}
case "$platform" in host|x5) ;; *) exit 2;; esac
case "$san" in none) kind=Release;; address|thread) kind=Debug;; *) exit 2;; esac
mkdir "$build"
set -x
uname -smr
cmake --version
c++ --version
sha256sum CMakeLists.txt src/*.cpp src/*.hpp src/gimbal/* src/control/*.hpp src/control/*.cpp \
    src/calibration/*.hpp src/calibration/*.cpp src/common/*.hpp src/tracking/*.hpp src/tracking/*.cpp \
    src/composition/framing_anchor.{hpp,cpp} src/quality/sharpness.{hpp,cpp} \
    src/modes/shoot_mode.{hpp,cpp} tests/fault/test_fault_and_latency.cpp \
    src/inference/yolo_postprocess.{hpp,cpp} tests/inference/test_yolo_postprocess.cpp \
    src/record/record_policy.{hpp,cpp} tests/record/test_record_and_snapshot.cpp \
    src/app/pocket_orchestrator.{hpp,cpp} tests/app/test_pocket_orchestrator.cpp \
    tests/composition/test_composition_quality.cpp \
    tests/identity/test_tracker_identity.cpp tests/servo/test_visual_servo.cpp tests/test_replay.cpp \
    tests/pty/*.cpp tests/pty/*.py tests/missing_file.cmake tests/fixtures/* scripts/test_native.sh
cmake -S . -B "$build" -DCMAKE_BUILD_TYPE="$kind" -DPOCKET_PLATFORM="$platform" \
    -DPOCKET_SANITIZER="$san" -DBUILD_TESTING=ON -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$build" --parallel 2 --verbose
export ASAN_OPTIONS=detect_leaks=1:halt_on_error=1
export TSAN_OPTIONS=halt_on_error=1
bounded() {
    # Terminate a runaway producer after 256 KiB, preserving pipe failures.
    timeout -k 2 200 "$@" 2>&1 | head -c 262144
}
(cd "$build" && bounded ctest -V --timeout 12 --output-on-failure)
bounded "$build/pocket_replay" tests/fixtures/uart-motion.log
