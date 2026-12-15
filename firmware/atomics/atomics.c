/* A extension + Zicntr self-test (build with -march=rv32imac).
 *
 * The main loop increments a shared counter with lr/sc compare-and-swap
 * loops and amoadd while a fast CLINT timer interrupt also hammers it with
 * amoadd/amoswap. Every update must land exactly once. Then it checks the
 * remaining AMOs (min/max/and/or/xor), sc.w failure semantics, and that
 * rdtime equals the CLINT's mtime and rdcycle/rdinstret advance. Prints
 * "atomics: ok" or the first failing check. */
#include "board.h"
#include <stdatomic.h>

static _Atomic uint32_t shared;
static _Atomic uint32_t ticks;
static volatile uint32_t failures;

#define MAIN_ITERS 2000u
#define TICK_PERIOD 97u /* cycles: interrupts land between lr and sc often */
#define MAX_TICKS 300u


static void check(int ok, const char *what) {
    if (!ok) { failures++; puts_("FAIL: "); puts_(what); putc_('\n'); }
}

static inline uint64_t rdtime64(void) {
    uint32_t hi, lo, hi2;
    do {
        __asm__ volatile("rdtimeh %0" : "=r"(hi));
        __asm__ volatile("rdtime %0" : "=r"(lo));
        __asm__ volatile("rdtimeh %0" : "=r"(hi2));
    } while (hi != hi2);
    return ((uint64_t)hi << 32) | lo;
}

static inline uint32_t rdcycle(void) { uint32_t v; __asm__ volatile("rdcycle %0" : "=r"(v)); return v; }
static inline uint32_t rdinstret(void) { uint32_t v; __asm__ volatile("rdinstret %0" : "=r"(v)); return v; }

static void arm_timer(void) {
    uint32_t now = CLINT_MTIME_LO;
    CLINT_MTIMECMP_HI = 0xFFFFFFFFu;
    CLINT_MTIMECMP_LO = now + TICK_PERIOD;
    CLINT_MTIMECMP_HI = 0;
}

void trap_handler(uint32_t mcause, uint32_t mepc) {
    (void)mepc;
    if (mcause == MCAUSE_MTI) {
        uint32_t n = atomic_fetch_add(&ticks, 1) + 1;
        atomic_fetch_add(&shared, 1000u);
        if (n < MAX_TICKS) {
            arm_timer();
        } else {
            CLINT_MTIMECMP_HI = 0xFFFFFFFFu;
            CLINT_MTIMECMP_LO = 0xFFFFFFFFu;
        }
    } else {
        failures++;
        puts_("FAIL: unexpected trap ");
        put_u32(mcause);
        putc_('\n');
        for (;;) {}
    }
}

static uint32_t cas_increment(_Atomic uint32_t *p) {
    uint32_t old = atomic_load_explicit(p, memory_order_relaxed);
    while (!atomic_compare_exchange_weak(p, &old, old + 1)) {}
    return old;
}

int main(void) {
    UART0_CTRL = UART_TXEN;

    /* Counters. */
    uint32_t c0 = rdcycle(), i0 = rdinstret();
    uint64_t t0 = rdtime64();
    uint32_t m0 = CLINT_MTIME_LO;
    check((uint32_t)t0 <= m0 && m0 - (uint32_t)t0 < 16u, "rdtime tracks mtime");
    for (volatile int k = 0; k < 10; k++) {}
    check(rdcycle() - c0 >= 10u, "rdcycle advances");
    check(rdinstret() - i0 >= 10u, "rdinstret advances");
    check(rdtime64() > t0, "rdtime advances");

    /* Contended increments: main loop vs. timer ISR. */
    arm_timer();
    csr_set(mie, MIE_MTIE);
    csr_set(mstatus, MSTATUS_MIE);
    for (uint32_t k = 0; k < MAIN_ITERS; k++) {
        cas_increment(&shared);
        atomic_fetch_add(&shared, 2u);
    }
    while (atomic_load(&ticks) < MAX_TICKS) {}
    csr_clear(mstatus, MSTATUS_MIE);
    check(atomic_load(&shared) == MAIN_ITERS * 3u + MAX_TICKS * 1000u, "no lost updates");

    /* The other AMOs. */
    _Atomic uint32_t v = 10;
    check(atomic_exchange(&v, 7u) == 10u && v == 7u, "amoswap");
    check(atomic_fetch_and(&v, 6u) == 7u && v == 6u, "amoand");
    check(atomic_fetch_or(&v, 9u) == 6u && v == 15u, "amoor");
    check(atomic_fetch_xor(&v, 5u) == 15u && v == 10u, "amoxor");
    volatile uint32_t u = 10;
    check(__atomic_fetch_min(&u, 3u, __ATOMIC_SEQ_CST) == 10u && u == 3u, "amominu");
    check(__atomic_fetch_max(&u, 0x80000000u, __ATOMIC_SEQ_CST) == 3u && u == 0x80000000u, "amomaxu");
    volatile int32_t s = -5;
    check(__atomic_fetch_max(&s, 4, __ATOMIC_SEQ_CST) == -5 && s == 4, "amomax");
    check(__atomic_fetch_min(&s, -9, __ATOMIC_SEQ_CST) == 4 && s == -9, "amomin");

    /* sc.w without a reservation must fail and leave memory alone. */
    uint32_t word = 0x1234, rc;
    __asm__ volatile("sc.w %0, %2, (%1)" : "=&r"(rc) : "r"(&word), "r"(0x5678u) : "memory");
    check(rc != 0 && word == 0x1234u, "sc.w fails without lr.w");
    /* ...and succeed right after lr.w, then fail again (reservation used up). */
    uint32_t got;
    __asm__ volatile("lr.w %0, (%1)" : "=r"(got) : "r"(&word) : "memory");
    __asm__ volatile("sc.w %0, %2, (%1)" : "=&r"(rc) : "r"(&word), "r"(0x5678u) : "memory");
    check(got == 0x1234u && rc == 0 && word == 0x5678u, "lr.w/sc.w pair");
    __asm__ volatile("sc.w %0, %2, (%1)" : "=&r"(rc) : "r"(&word), "r"(0x9999u) : "memory");
    check(rc != 0 && word == 0x5678u, "sc.w consumes the reservation");

    if (failures == 0) {
        puts_("atomics: ok (");
        put_u32(atomic_load(&shared));
        puts_(")\n");
    }
    while (!(UART0_STATUS & UART_TX_IDLE)) {}
    return 0;
}
