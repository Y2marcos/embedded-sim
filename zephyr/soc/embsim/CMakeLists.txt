# SPDX-License-Identifier: Apache-2.0
set(SOC_LINKER_SCRIPT ${ZEPHYR_BASE}/include/zephyr/arch/riscv/common/linker.ld CACHE INTERNAL "")

# clang's host/llvm variant ships no riscv32 compiler-rt; supply the 64-bit
# division helpers that cbprintf and the timer code need.
if(CMAKE_C_COMPILER_ID STREQUAL "Clang")
  zephyr_sources(libgcc_shim.c)
endif()
