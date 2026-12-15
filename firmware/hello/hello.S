# Minimal hand-written firmware: print "HELLO\n" on UART0, then halt.
# Busy-waits on STATUS.TX_FULL so it works at any baud divisor.
    .section .text.start, "ax"
    .globl _start
_start:
    li      t0, 0x40000000          # UART0 base
    la      a0, msg
1:  lbu     a1, 0(a0)
    beqz    a1, 3f
2:  lw      t1, 4(t0)               # STATUS
    andi    t1, t1, 1               # TX_FULL
    bnez    t1, 2b
    sw      a1, 0(t0)               # DATA
    addi    a0, a0, 1
    j       1b
3:  lw      t1, 4(t0)               # wait for TX_IDLE so every byte leaves the wire
    andi    t1, t1, 2
    beqz    t1, 3b
    csrw    mie, zero               # no wake-up sources: wfi halts the simulator
4:  wfi
    j       4b

    .section .rodata
msg: .asciz "HELLO\n"
