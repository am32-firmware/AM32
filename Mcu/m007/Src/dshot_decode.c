/* SPDX-License-Identifier: GPL-3.0-only */
#include "dshot_decode.h"

#define TOTAL DSHOT_RING
#define AT(i) (buf[((i) + ring_pos) & (DSHOT_RING - 1u)] & DSHOT_PIN_MASK)

uint8_t dshotDecode(const uint8_t* buf, uint8_t ring_pos, uint16_t* frame)
{
    uint16_t i = TOTAL - DSHOT_POST + 3u;
    uint16_t rise = 0;
    uint16_t value = 0;
    uint8_t lows = 0;
    uint8_t found = 0;
    uint8_t n;

    /* back to the first pulse: the one that follows an idle line */
    while (i > 0) {
        i--;
        if (AT(i)) {
            rise = i;
            found = 1;
            lows = 0;
        } else if (++lows >= DSHOT_IDLE) {
            break;
        }
    }
    if (!found || lows < DSHOT_IDLE) {
        return 0;
    }

    for (n = 0;; n++) {
        uint8_t d;

        if (rise + DSHOT_NEXT_MAX + 2u > TOTAL) {
            return 0;
        }
        value = (uint16_t)((value << 1) | (AT(rise + DSHOT_ONE_SAMPLE) ? 1u : 0u));
        if (n == 15u) {
            break;
        }
        for (d = DSHOT_NEXT_MIN; !(AT(rise + d) && !AT(rise + d - 1u)); d++) {
            if (d >= DSHOT_NEXT_MAX) {
                return 0;
            }
        }
        rise += d;
    }
    /* no seventeenth pulse */
    for (i = rise + DSHOT_NEXT_MIN + 1u; i <= rise + DSHOT_NEXT_MAX + 1u; i++) {
        if (AT(i)) {
            return 0;
        }
    }
    *frame = value;
    return 1;
}

uint8_t dshotCrcOk(uint16_t frame)
{
    uint16_t data = frame >> 4;

    return ((data ^ (data >> 4) ^ (data >> 8)) & 0x0Fu) == (frame & 0x0Fu);
}

/* line low for the last DSHOT_IDLE samples of the ring, ring_pos = next write */
uint8_t dshotRingIdle(const uint8_t* buf, uint8_t ring_pos)
{
    uint8_t n;

    for (n = 1; n <= DSHOT_IDLE; n++) {
        if (buf[(ring_pos - n) & (DSHOT_RING - 1u)] & DSHOT_PIN_MASK) {
            return 0;
        }
    }
    return 1;
}

/* line high since the edge interrupt: a servo pulse, not a DShot frame */
uint8_t dshotHeldHigh(const uint8_t* buf, uint8_t ring_pos)
{
    uint16_t i;

    for (i = TOTAL - DSHOT_POST + 4u; i < TOTAL; i += 4u) {
        if (!AT(i)) {
            return 0;
        }
    }
    return 1;
}
