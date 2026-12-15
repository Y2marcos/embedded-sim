/* CPU benchmark kernel for the simulator itself (not a CoreMark port):
 * CRC32, integer matrix multiply, insertion sort and a linked-list walk,
 * repeated ITERS times. Prints a checksum so results can be checked. */
#include "board.h"

#ifndef ITERS
#define ITERS 200u
#endif
#define N 12u

static uint32_t buf[256];
static int32_t a[N][N], b[N][N], c[N][N];
static int32_t arr[64];
static struct node { struct node *next; uint32_t v; } nodes[64];

static uint32_t crc32(const uint32_t *p, uint32_t n, uint32_t crc) {
    for (uint32_t i = 0; i < n; i++) {
        uint32_t w = p[i];
        for (int k = 0; k < 32; k++) {
            crc = (crc >> 1) ^ (((crc ^ w) & 1u) ? 0xEDB88320u : 0u);
            w >>= 1;
        }
    }
    return crc;
}

static uint32_t matmul(uint32_t seed) {
    for (uint32_t i = 0; i < N; i++)
        for (uint32_t j = 0; j < N; j++) {
            a[i][j] = (int32_t)((i * 7u + j * 3u + seed) % 17u) - 8;
            b[i][j] = (int32_t)((i * 5u + j * 11u + seed) % 13u) - 6;
        }
    uint32_t sum = 0;
    for (uint32_t i = 0; i < N; i++)
        for (uint32_t j = 0; j < N; j++) {
            int32_t acc = 0;
            for (uint32_t k = 0; k < N; k++) acc += a[i][k] * b[k][j];
            c[i][j] = acc;
            sum += (uint32_t)acc;
        }
    return sum;
}

static uint32_t sort(uint32_t seed) {
    uint32_t x = seed | 1u;
    for (uint32_t i = 0; i < 64; i++) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; arr[i] = (int32_t)(x % 1000u); }
    for (uint32_t i = 1; i < 64; i++) {
        int32_t v = arr[i]; uint32_t j = i;
        while (j > 0 && arr[j - 1] > v) { arr[j] = arr[j - 1]; j--; }
        arr[j] = v;
    }
    return (uint32_t)(arr[0] + arr[31] * 3 + arr[63] * 7) / ((seed % 7u) + 1u);
}

static uint32_t walk(uint32_t seed) {
    for (uint32_t i = 0; i < 64; i++) { nodes[i].next = &nodes[(i * 37u + seed) % 64u]; nodes[i].v = i * seed; }
    uint32_t s = 0; struct node *p = &nodes[0];
    for (uint32_t i = 0; i < 256; i++) { s += p->v; p = p->next; }
    return s;
}

void trap_handler(uint32_t mcause, uint32_t mepc) { (void)mcause; (void)mepc; for (;;) {} }

int main(void) {
    for (uint32_t i = 0; i < 256; i++) buf[i] = i * 0x9E3779B1u;
    uint32_t check = 0;
    for (uint32_t it = 0; it < ITERS; it++) {
        check = crc32(buf, 64, check ^ it);
        check += matmul(it);
        check ^= sort(it + 1);
        check += walk(it + 3);
    }
    puts_("bench checksum "); put_u32(check); putc_('\n');
    uart_flush();
    return 0;
}
