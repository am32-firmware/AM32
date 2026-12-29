/* SPDX-License-Identifier: GPL-3.0-only */
/* No telemetry pad on the board. */
#include "serial_telemetry.h"

void telem_UART_Init(void)
{
}

void send_telem_DMA(uint8_t bytes)
{
    (void)bytes;
}
