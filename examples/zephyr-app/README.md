# Zephyr application for embsim

A producer thread, a kernel timer, a semaphore and a message queue on the
`embsim_rv32` board. Build it like any Zephyr app, pointing Zephyr at the
board files in `zephyr/` (no Zephyr SDK needed, host clang/lld is enough):

```sh
west build -b embsim_rv32 examples/zephyr-app -- \
    -DBOARD_ROOT=$PWD/zephyr -DSOC_ROOT=$PWD/zephyr \
    -DZEPHYR_TOOLCHAIN_VARIANT=host/llvm -DCONFIG_LLVM_USE_LLD=y
embsim run build/zephyr/zephyr.elf --max-cycles 10000000
```

See the [user guide](../../docs/guide.md#zephyr) for setting up Zephyr.
