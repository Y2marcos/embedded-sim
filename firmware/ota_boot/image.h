/* OTA demo flash layout and image header (shared by bootloader and app). */
#ifndef OTA_IMAGE_H
#define OTA_IMAGE_H
#include <stdint.h>

#define SLOT_A 0x08010000u
#define SLOT_B 0x08020000u
#define SLOT_SIZE 0x10000u
#define HEADER_SIZE 0x100u
#define IMAGE_MAGIC 0x3141544Fu /* "OTA1" */

/* At the start of a slot. The payload (the app, linked to run at
 * slot + HEADER_SIZE) follows. `magic` is programmed last: an image is only
 * bootable once everything else is in flash. */
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t size;  /* payload bytes */
    uint32_t crc;   /* CRC-32 (zlib) of the payload */
    uint32_t entry; /* absolute entry address */
} image_header_t;

static inline uint32_t crc32_bytes(const volatile uint8_t *p, uint32_t n) {
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < n; i++) {
        crc ^= p[i];
        for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
    }
    return ~crc;
}

/* Valid = committed (magic), plausible size, payload CRC matches. */
static inline int image_valid(uint32_t slot) {
    const volatile image_header_t *h = (const volatile image_header_t *)slot;
    if (h->magic != IMAGE_MAGIC) return 0;
    if (h->size == 0 || h->size > SLOT_SIZE - HEADER_SIZE) return 0;
    if (h->entry < slot + HEADER_SIZE || h->entry >= slot + HEADER_SIZE + h->size) return 0;
    return crc32_bytes((const volatile uint8_t *)(slot + HEADER_SIZE), h->size) == h->crc;
}
#endif
