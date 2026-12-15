# C runtime start-up for the reference board.
    .section .text.start, "ax"
    .globl _start
_start:
    la      sp, _stack_top
    la      t0, trap_entry
    csrw    mtvec, t0
    # copy .data from flash to SRAM
    la      a0, _data_load
    la      a1, _data_start
    la      a2, _data_end
1:  bgeu    a1, a2, 2f
    lw      t0, 0(a0)
    sw      t0, 0(a1)
    addi    a0, a0, 4
    addi    a1, a1, 4
    j       1b
    # zero .bss
2:  la      a1, _bss_start
    la      a2, _bss_end
3:  bgeu    a1, a2, 4f
    sw      zero, 0(a1)
    addi    a1, a1, 4
    j       3b
4:  call    main
    .globl _halt
_halt:
    csrw    mie, zero
5:  wfi
    j       5b

    .align 2
trap_entry:                         # unexpected trap: report mcause in a0 and halt
    csrr    a0, mcause
    j       _halt
