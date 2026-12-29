/*
 * This file is contains the build_dshot function,
 * along with necessary defines. Used for dshot.c
 */

#ifndef DSHOT_H
#define DSHOT_H

#include <stdint.h>
#include <stdbool.h>

#define DSHOT_BITS 16U
#define DSHOT_FRAME_LEN (DSHOT_BITS + 2U)
#define TIM2_ARR 666U
// No telemetry data for our ESC
#define TELEMETRY_STATE 0U
#define MIN_DSHOT 48U
#define MAX_DSHOT 2047U

/*
 * Function prototypes
 */

// Building 16-bit DShot packets: throttle, telemetry flag, CRC
void build_dshot(uint16_t throttle, uint8_t telem, uint32_t *buf);

// Sending DShot packets to ESC over DMA
void dshot_send(uint32_t *buf, uint32_t channel);

#endif /* DSHOT_H */
