/* A/B record update with power-fail safety.
 *
 * Two flash sectors each hold a record {payload, seq, crc, magic}. The
 * magic word is programmed last, so a record is only "committed" once
 * everything before it is in flash. On boot the firmware validates both
 * slots (magic + CRC), boots the newest valid one, then writes seq+1 into
 * the other slot and soft-resets, until seq reaches 3. Any power cut during
 * an erase or program leaves the slot being written invalid, never the one
 * being booted. */
#include "board.h"

#define SLOT_A 0x08070000u
#define SLOT_B 0x08071000u
#define WORDS 256u
#define MAGIC 0x0A7A0A7Au
#define TARGET_SEQ 3u

typedef struct {
    uint32_t payload[WORDS];
    uint32_t seq;
    uint32_t crc;
    uint32_t magic;
} record_t;

void trap_handler(uint32_t mcause, uint32_t mepc) { (void)mcause; (void)mepc; }

static uint32_t crc32_update(uint32_t crc, uint32_t word) {
    for (int b = 0; b < 32; b++) {
        uint32_t bit = (word >> b) & 1u;
        crc = (crc >> 1) ^ (((crc ^ bit) & 1u) ? 0xEDB88320u : 0u);
    }
    return crc;
}

static uint32_t gen(uint32_t seq, uint32_t i) { return seq * 0x9E3779B1u ^ i * 0x85EBCA6Bu; }

static uint32_t record_crc(const volatile record_t *r) {
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < WORDS; i++) crc = crc32_update(crc, r->payload[i]);
    return ~crc32_update(crc, r->seq);
}

/* 0 = blank (never committed), 1 = valid, 2 = corrupt */
static int check(uint32_t addr) {
    const volatile record_t *r = (const volatile record_t *)addr;
    if (r->magic == 0xFFFFFFFFu) return 0;
    if (r->magic != MAGIC || r->crc != record_crc(r)) return 2;
    return 1;
}

static void write_record(uint32_t addr, uint32_t seq) {
    flash_unlock();
    flash_erase_sector(addr);
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < WORDS; i++) {
        uint32_t v = gen(seq, i);
        flash_program_word(addr + 4u * i, v);
        crc = crc32_update(crc, v);
    }
    crc = ~crc32_update(crc, seq);
    flash_program_word(addr + 4u * WORDS, seq);
    flash_program_word(addr + 4u * WORDS + 4u, crc);
    flash_program_word(addr + 4u * WORDS + 8u, MAGIC); /* commit */
    flash_lock();
}

static const char *const state_name[] = {"blank", "ok", "bad"};

int main(void) {
    uint32_t cause = SYSCTL_RSTCAUSE;
    SYSCTL_RSTCAUSE = cause;
    puts_("RESET");
    if (cause & RST_POR) puts_(" POR");
    if (cause & RST_BOR) puts_(" BOR");
    if (cause & RST_WDG) puts_(" WDG");
    if (cause & RST_SW) puts_(" SW");
    putc_('\n');

    int a = check(SLOT_A), b = check(SLOT_B);
    puts_("A="); puts_(state_name[a]); puts_(" B="); puts_(state_name[b]); putc_('\n');
    uint32_t sa = a == 1 ? ((const volatile record_t *)SLOT_A)->seq : 0;
    uint32_t sb = b == 1 ? ((const volatile record_t *)SLOT_B)->seq : 0;

    uint32_t seq, next_slot;
    if (sa == 0 && sb == 0) {
        puts_("BOOT none\n");
        seq = 0;
        next_slot = SLOT_A;
    } else if (sa >= sb) {
        puts_("BOOT A seq="); put_u32(sa); putc_('\n');
        seq = sa;
        next_slot = SLOT_B;
    } else {
        puts_("BOOT B seq="); put_u32(sb); putc_('\n');
        seq = sb;
        next_slot = SLOT_A;
    }
    if (seq >= TARGET_SEQ) {
        puts_("DONE\n");
        uart_flush();
        return 0;
    }
    write_record(next_slot, seq + 1);
    puts_("WROTE "); putc_(next_slot == SLOT_A ? 'A' : 'B'); puts_(" seq="); put_u32(seq + 1); putc_('\n');
    uart_flush();
    software_reset();
}
