/* F/D extension test: arithmetic, conversions, rounding modes and flags.
 * Every result is printed as raw hex bits so the host test can check it
 * bit for bit. Built with -ffp-contract=off so a*b+c is never fused
 * unless written as fma(). */
#include "board.h"

static void put_hex(uint32_t v) {
    for (int i = 7; i >= 0; i--) putc_("0123456789abcdef"[(v >> (4 * i)) & 15]);
}
static void put_f(const char *name, float v) {
    union { float f; uint32_t u; } x = { .f = v };
    puts_(name); puts_("=");
    put_hex(x.u); putc_('\n');
}
static void put_d(const char *name, double v) {
    union { double d; uint64_t u; } x = { .d = v };
    puts_(name); puts_("=");
    put_hex((uint32_t)(x.u >> 32)); put_hex((uint32_t)x.u); putc_('\n');
}
static void put_x(const char *name, uint32_t v) {
    puts_(name); puts_("="); put_hex(v); putc_('\n');
}

static inline uint32_t fclass_d(double d) { uint32_t v; __asm__ volatile("fclass.d %0, %1" : "=r"(v) : "f"(d)); return v; }

/* Inputs the compiler cannot constant-fold. */
static volatile float vf[4] = { 1.5f, -2.25f, 3.0f, 0.1f };
static volatile double vd[4] = { 1.0, 3.0, 2.0, 1e-300 };
static volatile int32_t vi = -7;

int main(void) {
    UART0_CTRL = UART_TXEN;
    float a = vf[0], b = vf[1], c = vf[2], t = vf[3];
    double one = vd[0], three = vd[1], two = vd[2], tiny = vd[3];

    put_f("fadd", a + b);
    put_f("fmul", a * b);
    put_f("fdiv", a / c);
    put_f("fsqrt", __builtin_sqrtf(c));
    put_f("fmadd", __builtin_fmaf(a, b, t));
    put_d("dadd", one / three + two);
    put_d("ddiv", one / three);
    put_d("dsqrt", __builtin_sqrt(two));
    put_d("dfma", __builtin_fma(one / three, three, -one));
    put_d("cvt_ds", (double)t);
    put_f("cvt_sd", (float)(one / three));
    put_x("cvt_wd", (uint32_t)(int32_t)(-three * 2.5));
    put_d("cvt_dw", (double)vi);
    put_f("fmin", __builtin_fminf(a, b));
    put_f("fmax", __builtin_fmaxf(a, b));
    put_x("flt", (uint32_t)(a < b) | (uint32_t)(b < a) << 1 | (uint32_t)(a == a) << 2);
    put_x("fclass", fclass_d(-one) | fclass_d(tiny * tiny) << 10);

    /* Rounding modes: 1/3 in each mode. The mode switch and the divide
     * are in one asm block so the compiler cannot move them apart. */
    float fone = (float)one, fthree = (float)three;
    for (uint32_t rm = 0; rm <= 4; rm++) {
        float q;
        __asm__ volatile("fsrm %1\n\tfdiv.s %0, %2, %3, dyn\n\tfsrm zero"
                         : "=&f"(q) : "r"(rm), "f"(fone), "f"(fthree));
        put_f("rm", q);
    }

    /* Exception flags, each from one instruction. */
    uint32_t fl;
    double r, zero = one - one;
    __asm__ volatile("fsflags zero\n\tfdiv.d %0, %2, %3\n\tfrflags %1"
                     : "=&f"(r), "=r"(fl) : "f"(one), "f"(zero));
    put_x("flags_dz", fl);
    __asm__ volatile("fsflags zero\n\tfsub.d %0, %2, %2\n\tfrflags %1"
                     : "=&f"(r), "=r"(fl) : "f"(r));
    put_x("flags_nv", fl);
    put_d("nan", r);
    __asm__ volatile("fsflags zero\n\tfmul.d %0, %2, %2\n\tfrflags %1"
                     : "=&f"(r), "=r"(fl) : "f"(tiny));
    put_x("flags_uf", fl);
    __asm__ volatile("fsflags zero\n\tfadd.d %0, %2, %3\n\tfrflags %1"
                     : "=&f"(r), "=r"(fl) : "f"(one), "f"(three));
    put_x("flags_exact", fl);

    /* A small numerical workload: sum of 1/k^2 for k = 1..2000. */
    double s = 0.0;
    for (int k = 1; k <= 2000; k++) {
        double kk = (double)k;
        s += 1.0 / (kk * kk);
    }
    put_d("basel", s);
    float f = 1.0f;
    for (int k = 0; k < 50; k++) f = f * 1.0625f - 0.03125f;
    put_f("series", f);
    puts_("fpu done\n");
    uart_flush();
    return 0;
}

void trap_handler(uint32_t mcause, uint32_t mepc) {
    put_x("TRAP mcause", mcause);
    put_x("mepc", mepc);
    uart_flush();
    for (;;) wfi();
}
