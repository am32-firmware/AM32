/* SPDX-License-Identifier: GPL-3.0-only */
/* DShot300 frame from line samples: 6.7 samples per bit, 2.5 high for a 0, 5 for a 1. */
#ifndef DSHOT_DECODE_H_
#define DSHOT_DECODE_H_

#include <stdint.h>

/* The three DMA transfers of a sample take 20 to 22 ticks: at 22 or less
 * some periods are skipped. */
#define DSHOT_SAMPLE_TICKS 24u /* 48 MHz / 24 = 2 MHz */
#define DSHOT_NEXT_MIN 5u /* next pulse 6 or 7 samples later, one more or less */
#define DSHOT_NEXT_MAX 8u
#define DSHOT_ONE_SAMPLE 3u /* still high this far into the pulse: a 1 */
#define DSHOT_RING 256u /* samples kept, power of two */
#define DSHOT_POST 128u /* samples taken after the edge interrupt */
#define DSHOT_IDLE 10u /* low samples in a row: never inside a frame */
#define DSHOT_PIN_MASK 0x02u /* PA1 */

/* buf: ring of DSHOT_RING samples, oldest at ring_pos, stopped DSHOT_POST
 * samples after the edge interrupt. The interrupt may come up to
 * DSHOT_RING - DSHOT_POST - DSHOT_IDLE samples after the edge, or the frame
 * length (53 us) if shorter. */
uint8_t dshotDecode(const uint8_t* buf, uint8_t ring_pos, uint16_t* frame);
uint8_t dshotCrcOk(uint16_t frame);
uint8_t dshotRingIdle(const uint8_t* buf, uint8_t ring_pos);
uint8_t dshotHeldHigh(const uint8_t* buf, uint8_t ring_pos);

#endif /* DSHOT_DECODE_H_ */
