/*
 * DShot implementation
 */

#include "dshot.h"
#include "tim.h"

uint8_t dshot_crc(uint16_t pack) {
	uint8_t crc = 0;
	for (int i = 0; i < 3; i++) {
		// Calculations for CRC are DShot specific, XOR-folding 4-bits at a time
		crc ^= ((pack >> (i * 4)) & 0xF);
	}

	// Mask CRC to last 4 bits [3:0]
	return crc & 0xF;
}


// Build the 16b DShot packet
void build_dshot(uint16_t throttle, uint8_t telem, uint32_t *buf) {
	// [15:5 (throttle) | 4 (telemetry) | 3:0 (CRC)]
	uint16_t pack = ((throttle << 1) | (telem & 0x1));

	// Append CRC
	pack = ((pack << 4) | dshot_crc(pack));

	// TIM2 consumes one compare value per bit, MSB first
	const uint32_t high_one = (TIM2_ARR + 1U) * 3U / 4U;
	const uint32_t high_zero = (TIM2_ARR + 1U) * 3U / 8U;
	for (uint32_t i = 0; i < DSHOT_BITS; i++) {
		uint32_t mask = 1U << (DSHOT_BITS - 1U - i);
		buf[i] = (pack & mask) ? high_one : high_zero;
	}

	// Leave both the active and preloaded compare values at idle low
	buf[DSHOT_BITS] = 0U;
	buf[DSHOT_BITS + 1U] = 0U;
}

// Write CCR values from DMA to TIM2 CHx
void dshot_send(uint32_t *dshot_buf, uint32_t tim2_channel) {
	// Stop any transfers
	HAL_TIM_PWM_Stop_DMA(&htim2, tim2_channel);

	// Begin transmission
	HAL_TIM_PWM_Start_DMA(&htim2, tim2_channel, dshot_buf, DSHOT_FRAME_LEN);
}
