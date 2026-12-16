#!/bin/sh
# Rebuild the Zephyr test fixtures (embembsim-cli/tests/fixtures/zephyr_*.elf).
#
# Needs: git, python3 (venv), cmake >= 3.20, ninja, dtc, clang/lld >= 14 with
# the RISC-V target. No Zephyr SDK is required: this uses the host/llvm
# toolchain variant. Set ZEPHYR_WORK to reuse a checkout between runs.
set -eu
ZEPHYR_COMMIT=4de97358bcb46f2d7b6eba68aa8c3521b018ab60
HERE=$(cd "$(dirname "$0")" && pwd)
OUT="$HERE/../embsim-cli/tests/fixtures"
WORK=${ZEPHYR_WORK:-${TMPDIR:-/tmp}/embsim-zephyr}

mkdir -p "$WORK"
if [ ! -d "$WORK/zephyr/.git" ]; then
    git clone --filter=blob:none https://github.com/zephyrproject-rtos/zephyr "$WORK/zephyr"
fi
git -C "$WORK/zephyr" fetch --depth 1 origin "$ZEPHYR_COMMIT" 2>/dev/null || true
git -C "$WORK/zephyr" checkout -q "$ZEPHYR_COMMIT"
if [ ! -d "$WORK/venv" ]; then
    python3 -m venv "$WORK/venv"
    "$WORK/venv/bin/pip" install -q -r "$WORK/zephyr/scripts/requirements-base.txt"
fi
. "$WORK/venv/bin/activate"
export ZEPHYR_BASE="$WORK/zephyr"

build() { # sample fixture-name
    rm -rf "$WORK/build-$2"
    cmake -S "$ZEPHYR_BASE/samples/$1" -B "$WORK/build-$2" -GNinja \
        -DBOARD=embsim_rv32 -DZEPHYR_TOOLCHAIN_VARIANT=host/llvm \
        -DBOARD_ROOT="$HERE" -DSOC_ROOT="$HERE" -DCONFIG_LLVM_USE_LLD=y
    ninja -C "$WORK/build-$2"
    llvm-strip -o "$OUT/zephyr_$2.elf" "$WORK/build-$2/zephyr/zephyr.elf"
}
build hello_world hello
build synchronization sync
build philosophers philosophers
ls -l "$OUT"/zephyr_*.elf
