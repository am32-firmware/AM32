/* SPDX-License-Identifier: GPL-3.0-only */
/* AM32 settings in the last flash page. Defaults when the marker is missing. */
#include "eeprom.h"

#include <string.h>

#define PAGE_SIZE 256u
#define PAGE_MAGIC 0x32334D41u /* "AM32", last word of the page */

/* AM32 configurator defaults, with the input type set to automatic */
static const uint8_t default_settings[48] = {
    0x01, 0x03, 0x01, 0x01, 0x23, 0xa0, 0x04, 0x00, 0x0a, 0x64, 0x00, 0x32, 0x02, 0x00, 0x00, 0x31,
    0x20, 0x00, 0x00, 0x00, 0x01, 0x01, 0x01, 0x1a, 0x18, 0x64, 0x37, 0x0e, 0x00, 0x00, 0x05, 0x00,
    0x80, 0x80, 0x80, 0x32, 0x00, 0x32, 0x00, 0x00, 0x0f, 0x0a, 0x0a, 0x8d, 0x66, 0x06, 0x00, 0x00
};

void save_flash_nolib(uint8_t* data, int length, uint32_t add)
{
    uint32_t page[PAGE_SIZE / 4];
    const uint32_t base = add & ~(PAGE_SIZE - 1u);
    const uint32_t offset = add - base;

    if (length <= 0 || offset + (uint32_t)length > PAGE_SIZE - 4u) {
        return;
    }
    memcpy(page, (const void*)base, PAGE_SIZE);
    if (page[PAGE_SIZE / 4 - 1] != PAGE_MAGIC) {
        memset(page, 0xFF, PAGE_SIZE);
    }
    memcpy((uint8_t*)page + offset, data, (size_t)length);
    page[PAGE_SIZE / 4 - 1] = PAGE_MAGIC;

    if (FLASH_ROM_ERASE(base, PAGE_SIZE) == FLASH_COMPLETE) {
        FLASH_ROM_WRITE(base, page, PAGE_SIZE);
    }
}

void read_flash_bin(uint8_t* data, uint32_t add, int out_buff_len)
{
    const uint32_t base = add & ~(PAGE_SIZE - 1u);

    if (out_buff_len <= 0) {
        return;
    }
    if (*(const uint32_t*)(base + PAGE_SIZE - 4u) == PAGE_MAGIC) {
        memcpy(data, (const void*)add, (size_t)out_buff_len);
        return;
    }
    memset(data, 0xFF, (size_t)out_buff_len);
    if (add == base) {
        size_t n = sizeof(default_settings);

        if (n > (size_t)out_buff_len) {
            n = (size_t)out_buff_len;
        }
        memcpy(data, default_settings, n);
    }
}
