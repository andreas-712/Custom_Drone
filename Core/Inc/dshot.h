/* DShot motor output. */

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

// Write all motor commands to RAM after the latest RAM-DMA transaction is complete
void dshot_send_all(const uint16_t throttle[4]);

#endif /* DSHOT_H */
