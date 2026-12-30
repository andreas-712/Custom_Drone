/*
 * DShot implementation
 */

#include "dshot.h"
#include "tim.h"
#include "cmsis_os2.h"

extern osThreadId_t MotorTaskHandle;

// MotorTask thread flags 0-3 correspond to TIM2 channels 1-4
#define DMA_WAIT_TICKS 2U
#define MOTOR_DONE(m) (1U << (m))
#define ALL_MOTORS_DONE (MOTOR_DONE(0) | MOTOR_DONE(1) | MOTOR_DONE(2) | MOTOR_DONE(3))

static const uint32_t motorChannels[4] = {
	TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4
};
static uint32_t dshot_buf[4][DSHOT_FRAME_LEN];
static volatile uint32_t dmaStartErrors[4];

void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance != TIM2) return;

	// HAL_TIM_ACTIVE_CHANNEL_1-4 are already the one-bit masks 1, 2, 4, 8
	uint32_t motor = htim->Channel & ALL_MOTORS_DONE;
	if (motor != 0U) osThreadFlagsSet(MotorTaskHandle, motor);
}

uint8_t dshot_crc(uint16_t pack) {
	uint8_t crc = 0;
	for (int i = 0; i < 3; i++) {
		// Calculations for CRC are DShot specific, XOR-folding 4-bits at a time
		crc ^= ((pack >> (i * 4)) & 0xF);
	}

	// Mask CRC to last 4 bits [3:0]
	return crc & 0xF;
}


/* Build the 16b DShot packet
 * [15:5 (throttle) | 4 (telemetry) | 3:0 (CRC)]
 */
static void build_dshot(uint16_t throttle, uint8_t telem, uint32_t *buf) {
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

static bool wait_for_motors(uint32_t pending)
{
	if (pending == 0U) return true;

	// Keep partial completions across timeouts. Clear only after all motors finish.
	uint32_t result = osThreadFlagsWait(pending, osFlagsWaitAll | osFlagsNoClear, DMA_WAIT_TICKS);
	if (result & osFlagsError) return false;

	uint32_t cleared = osThreadFlagsClear(pending);
	return (cleared & osFlagsError) == 0U;
}

void dshot_send_all(const uint16_t throttle[4])
{
	// Channels we expect completion from previous send
	static uint32_t pending = 0U;
	if (!wait_for_motors(pending)) return;

	for (unsigned m = 0; m < 4; m++) {
		build_dshot(throttle[m], TELEMETRY_STATE, dshot_buf[m]);
	}

	pending = ALL_MOTORS_DONE;
	for (unsigned m = 0; m < 4; m++) {
		HAL_StatusTypeDef status = HAL_TIM_PWM_Start_DMA(&htim2, motorChannels[m],
		                                                dshot_buf[m], DSHOT_FRAME_LEN);
		if (status == HAL_OK) continue;

		dmaStartErrors[m]++;
		// Expect no completion from a failed DMA start
		if (status != HAL_BUSY) {
			HAL_TIM_PWM_Stop_DMA(&htim2, motorChannels[m]);
			pending &= ~MOTOR_DONE(m);
		}
	}
}
