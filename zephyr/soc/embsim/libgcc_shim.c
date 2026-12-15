/* SPDX-License-Identifier: Apache-2.0 */
/*
 * 64-bit shift and division helpers for clang builds that have no riscv32
 * compiler-rt (the host/llvm toolchain variant). GCC builds get these from
 * libgcc and do not compile this file. Everything here works on 32-bit
 * halves so that it never calls back into itself.
 */
#include <stdint.h>

static inline uint64_t mk(uint32_t hi, uint32_t lo)
{
	union {
		uint64_t v;
		uint32_t w[2];
	} u;

	u.w[0] = lo;
	u.w[1] = hi;
	return u.v;
}

static inline uint32_t hi32(uint64_t v)
{
	union {
		uint64_t v;
		uint32_t w[2];
	} u = { .v = v };

	return u.w[1];
}

static inline uint32_t lo32(uint64_t v)
{
	union {
		uint64_t v;
		uint32_t w[2];
	} u = { .v = v };

	return u.w[0];
}

uint64_t __lshrdi3(uint64_t a, int b)
{
	uint32_t h = hi32(a), l = lo32(a);

	b &= 63;
	if (b == 0) {
		return a;
	}
	if (b >= 32) {
		return mk(0, h >> (b - 32));
	}
	return mk(h >> b, (l >> b) | (h << (32 - b)));
}

uint64_t __ashldi3(uint64_t a, int b)
{
	uint32_t h = hi32(a), l = lo32(a);

	b &= 63;
	if (b == 0) {
		return a;
	}
	if (b >= 32) {
		return mk(l << (b - 32), 0);
	}
	return mk((h << b) | (l >> (32 - b)), l << b);
}

int64_t __ashrdi3(int64_t a, int b)
{
	int32_t h = (int32_t)hi32((uint64_t)a);
	uint32_t l = lo32((uint64_t)a);

	b &= 63;
	if (b == 0) {
		return a;
	}
	if (b >= 32) {
		return (int64_t)mk((uint32_t)(h >> 31), (uint32_t)(h >> (b - 32)));
	}
	return (int64_t)mk((uint32_t)(h >> b), (l >> b) | ((uint32_t)h << (32 - b)));
}

/* Restoring division one bit at a time, on 32-bit halves. */
static uint64_t udivmod(uint64_t n, uint64_t d, uint64_t *rem)
{
	uint32_t nh = hi32(n), nl = lo32(n);
	uint32_t dh = hi32(d), dl = lo32(d);
	uint32_t qh = 0, ql = 0, rh = 0, rl = 0;

	if ((dh | dl) == 0U) {
		/* Match the RISC-V M extension: quotient all ones, remainder n. */
		*rem = n;
		return mk(UINT32_MAX, UINT32_MAX);
	}
	for (int i = 63; i >= 0; i--) {
		uint32_t bit = i >= 32 ? (nh >> (i - 32)) & 1U : (nl >> i) & 1U;

		rh = (rh << 1) | (rl >> 31);
		rl = (rl << 1) | bit;
		if (rh > dh || (rh == dh && rl >= dl)) {
			uint32_t borrow = rl < dl;

			rl -= dl;
			rh -= dh + borrow;
			if (i >= 32) {
				qh |= 1U << (i - 32);
			} else {
				ql |= 1U << i;
			}
		}
	}
	*rem = mk(rh, rl);
	return mk(qh, ql);
}

static inline uint64_t neg(uint64_t v)
{
	uint32_t l = ~lo32(v) + 1U;
	uint32_t h = ~hi32(v) + (l == 0U);

	return mk(h, l);
}

uint64_t __udivdi3(uint64_t n, uint64_t d)
{
	uint64_t r;

	return udivmod(n, d, &r);
}

uint64_t __umoddi3(uint64_t n, uint64_t d)
{
	uint64_t r;

	(void)udivmod(n, d, &r);
	return r;
}

int64_t __divdi3(int64_t a, int64_t b)
{
	uint64_t r;
	int na = hi32((uint64_t)a) >> 31, nb = hi32((uint64_t)b) >> 31;
	uint64_t q = udivmod(na ? neg((uint64_t)a) : (uint64_t)a,
			     nb ? neg((uint64_t)b) : (uint64_t)b, &r);

	return (int64_t)(na != nb ? neg(q) : q);
}

int64_t __moddi3(int64_t a, int64_t b)
{
	uint64_t r;
	int na = hi32((uint64_t)a) >> 31, nb = hi32((uint64_t)b) >> 31;

	(void)udivmod(na ? neg((uint64_t)a) : (uint64_t)a,
		      nb ? neg((uint64_t)b) : (uint64_t)b, &r);
	return (int64_t)(na ? neg(r) : r);
}
