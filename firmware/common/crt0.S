# C runtime start-up with a nesting-capable trap entry.
    .section .text.start, "ax"
    .globl _start
_start:
    la      sp, _stack_top
#ifdef __riscv_flen
    li      t0, 0x2000              # mstatus.FS = Initial: enable the FPU
    csrs    mstatus, t0
#endif
    la      t0, trap_entry
    csrw    mtvec, t0
    la      a0, _data_load
    la      a1, _data_start
    la      a2, _data_end
1:  bgeu    a1, a2, 2f
    lw      t0, 0(a0)
    sw      t0, 0(a1)
    addi    a0, a0, 4
    addi    a1, a1, 4
    j       1b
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
    csrci   mstatus, 8
5:  wfi
    j       5b

    .text
    .align 2
trap_entry:
    addi    sp, sp, -80
    sw      ra, 0(sp)
    sw      t0, 4(sp)
    sw      t1, 8(sp)
    sw      t2, 12(sp)
    sw      a0, 16(sp)
    sw      a1, 20(sp)
    sw      a2, 24(sp)
    sw      a3, 28(sp)
    sw      a4, 32(sp)
    sw      a5, 36(sp)
    sw      a6, 40(sp)
    sw      a7, 44(sp)
    sw      t3, 48(sp)
    sw      t4, 52(sp)
    sw      t5, 56(sp)
    sw      t6, 60(sp)
    csrr    t0, mepc
    sw      t0, 64(sp)
    csrr    t0, mstatus
    sw      t0, 68(sp)
    csrr    a0, mcause
    csrr    a1, mepc
    call    trap_handler
    csrci   mstatus, 8              # no nesting while restoring
    lw      t0, 64(sp)
    csrw    mepc, t0
    lw      t0, 68(sp)
    csrw    mstatus, t0
    lw      ra, 0(sp)
    lw      t0, 4(sp)
    lw      t1, 8(sp)
    lw      t2, 12(sp)
    lw      a0, 16(sp)
    lw      a1, 20(sp)
    lw      a2, 24(sp)
    lw      a3, 28(sp)
    lw      a4, 32(sp)
    lw      a5, 36(sp)
    lw      a6, 40(sp)
    lw      a7, 44(sp)
    lw      t3, 48(sp)
    lw      t4, 52(sp)
    lw      t5, 56(sp)
    lw      t6, 60(sp)
    addi    sp, sp, 80
    mret
