#!/usr/bin/env bash
# Verify that the depth quantization / equal-depth decisions are identical
# across compilers, optimization levels and fast-math settings.
#
# For every variant we:
#   1. build the standalone test suite (test_depth.cpp + our_gl.cpp + tgaimage.cpp)
#   2. run the full assertion suite
#   3. emit the canonical decision trace (--trace)
# and finally diff every trace against the -O0 gcc baseline.
#
# Note: clang 18 in this environment crashes in its OpenMP parser on the
# pre-existing `#pragma omp parallel for` loop in our_gl.cpp (reproduces on the
# pristine upstream file), so clang variants are built without -fopenmp: the
# pragma is ignored and rasterize runs serially, which is itself a useful
# serial-vs-parallel consistency check.  GCC variants keep OpenMP enabled.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORK="${TMPDIR:-/tmp}/depth-flag-check"
mkdir -p "$WORK"

CXX_GCC="${CXX_GCC:-g++}"
CXX_CLANG="${CXX_CLANG:-clang++}"

COMMON_FLAGS=(-std=c++20 -Wall -Wextra -I"$ROOT")
SOURCES=("$ROOT/tests/test_depth.cpp" "$ROOT/our_gl.cpp" "$ROOT/tgaimage.cpp")

TRACES=()

build_and_run() {
    local name="$1"; shift
    local cxx="$1"; shift
    local with_omp="$1"; shift
    local bin="$WORK/depth_tests_${name}"
    local trace="$WORK/trace_${name}.txt"
    local omp_flag=()
    if [[ "$with_omp" == "yes" ]]; then omp_flag=(-fopenmp); fi
    echo ">>> [$name] $cxx $* ${omp_flag[*]:-"(serial)"}"
    "$cxx" "${COMMON_FLAGS[@]}" "$@" "${omp_flag[@]}" "${SOURCES[@]}" -o "$bin"
    if ! "$bin" >"$WORK/run_${name}.log" 2>&1; then
        echo "TEST SUITE FAILED under [$name]"
        tail -n 40 "$WORK/run_${name}.log"
        exit 1
    fi
    tail -n 1 "$WORK/run_${name}.log"
    "$bin" --trace >"$trace"
    TRACES+=("$trace")
}

build_and_run gcc_O0        "$CXX_GCC"   yes -O0
build_and_run gcc_O2        "$CXX_GCC"   yes -O2
build_and_run gcc_O3        "$CXX_GCC"   yes -O3
build_and_run gcc_fastmath  "$CXX_GCC"   yes -O2 -ffast-math
build_and_run gcc_serial_O2 "$CXX_GCC"   no  -O2
build_and_run clang_O0      "$CXX_CLANG" no  -O0
build_and_run clang_O2      "$CXX_CLANG" no  -O2
build_and_run clang_fastmath "$CXX_CLANG" no -O2 -ffast-math

baseline="${TRACES[0]}"
echo ">>> diffing all traces against $(basename "$baseline")"
for t in "${TRACES[@]:1}"; do
    if ! diff -u "$baseline" "$t" >"$WORK/diff_$(basename "$t" .txt).log"; then
        echo "TRACE MISMATCH: $t differs from baseline"
        cat "$WORK/diff_$(basename "$t" .txt).log" | head -40
        exit 1
    fi
    echo "    identical: $(basename "$t")"
done

echo
echo "FLAG MATRIX OK: ${#TRACES[@]} builds, assertion suites passed, traces byte-identical"
