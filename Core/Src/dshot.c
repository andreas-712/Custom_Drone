/*
 * DShot implementation
 */

#include "dshot.h"

// Lookup array to iterate through motors
static const uint32_t motorChannels[4] = {
	TIM_CHANNEL_1,
	TIM_CHANNEL_2,
	TIM_CHANNEL_3,
	TIM_CHANNEL_4,
};


void build_dshot(uint16_t throttle, uint8_t telem, uint16_t *buf) {
	// Build 12 bits of the packet, first with throttle and telemetry state bit
	// Bits [11:1] are throttle, shift left, then OR with a masked telemetry state bit
	unit16_t pack = ((throttle << 1) | (telem & 0x1));


	// Compute the 4-bit CRC with the 12 control bits
	uint8_t crc = 0;
	for (int i = 0; i < 3; i++) {
		// Calculations for CRC are DShot specific, XOR-folding 4-bits at a time
		crc ^= ((pack >> (i * 4)) & 0xF);
	}

	// Mask CRC to last 4 bits [3:0]
	crc &= 0xF;
	// Shift the packet over 4 bits left, then add the 4 CRC bits to the end
	pack = ((pack << 4) | crc);

	// Now the packet is 16 bits, [15:5] throttle, [4] telemetry, [3:0] CRC

	// Fill the buffer, where bit 0 is packet's bit 15 (MSB first)
	for (int i = (DSHOT_BITS - 1); i >= 0; i--) {
		// Store each bit left to right
		bool bit = ((pack & (1 << i)) != 0);

		/*
		 PWM for a "1" bit must be HIGH for twice as long as for a 0
		 for DShot protocol, and 37.5% vs 75% is standard.
		 */

		// "1" bit = 75% duty high for 0.75 (ARR + 1)
		// "0" bit = 37.5% duty high for 0.375 * (ARR + 1)
		buf[i] = bit
		? (uint16_t)((TIM2_ARR + 1) * 0.75)
		: (uint16_t)((TIM2_ARR + 1) * 0.375);

	}


}


// Must pass in timer2 channels (1-4)
void dshot_send(uint16_t *buf, uint32_t channel) {
	// Stop any transfers
	HAL_TIM_PWM_Stop_DMA(&htim2, channel);

	// Start DMA transfer with DShot packet (HAL expects uint32_t)
	HAL_TIM_PWM_Start_DMA(&htim2, channel, (uint32_t*)buf, DSHOT_BITS);
}
