/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "dshot.h"
#include "spi.h"
#include "i2c.h"
#include <stdint.h>
#include <stdbool.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef enum {
	DRONE_DISARMED,
	DRONE_ARMING,
	DRONE_ARMED,
	DRONE_DISARMING
} DroneState_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

// Controller
#define DSHOT_FRAME_LEN DSHOT_BITS
#define XY_SCALER 50
#define VERT_SENS_MULTIPLIER 1
#define MIN_RAW_THROTTLE 2000
#define MAX_RAW_THROTTLE 20000
#define IDLE_TIME_THRESHOLD 500U

// IMU and PID
#define ACCEL_LSB_PER_G 16384.0f // LSB to m/s^2
#define G_TO_MS2 9.80665f
#define Ki 100 // Integral coeff

// State transition signals
#define DISARM_VALUE -30000
#define ARM_VALUE 30000

// State constraints and parameters
#define COMMAND_HOLD_TIME_MS 500U
#define ARMING_RAMP_TIME_MS 1000U
#define DISARMING_RAMP_TIME_MS 1000U
#define JOYSTICK_REST_VALUE 10000
#define ARMING_RAW_THROTTLE MIN_RAW_THROTTLE

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

// Make a timer, keeping track of last unique input time
volatile uint32_t lastInputTime = 0;
// Initilialize P(I)D correction value
static float correction = 0;
// Loads IMU data into this buffer
uint8_t imuRxBuf[IMU_RX_LEN];
// Loads SPI data into this buffer
uint8_t spiRxBuf[SPI_FRAME_LEN];
// Loads DShot data into this buffer
static uint16_t dshot_buf[DSHOT_FRAME_LEN];
// Processes and stores SPI data, then gets pushed to queue
static Motion_t newMotion;
// PWM data channels for motors
static const uint32_t motorChannels[4] = {
		TIM_CHANNEL_1,
		TIM_CHANNEL_2,
		TIM_CHANNEL_3,
		TIM_CHANNEL_4
};


/* USER CODE END Variables */
/* Definitions for ControlTask */
osThreadId_t ControlTaskHandle;
const osThreadAttr_t ControlTask_attributes = {
  .name = "ControlTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh1,
};
/* Definitions for MotorTask */
osThreadId_t MotorTaskHandle;
const osThreadAttr_t MotorTask_attributes = {
  .name = "MotorTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityRealtime1,
};
/* Definitions for SPITask */
osThreadId_t SPITaskHandle;
const osThreadAttr_t SPITask_attributes = {
  .name = "SPITask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal1,
};
/* Definitions for IMUTask */
osThreadId_t IMUTaskHandle;
const osThreadAttr_t IMUTask_attributes = {
  .name = "IMUTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal1,
};
/* Definitions for ThrottleQueue */
osMessageQueueId_t ThrottleQueueHandle;
const osMessageQueueAttr_t ThrottleQueue_attributes = {
  .name = "ThrottleQueue"
};
/* Definitions for IMU_Queue */
osMessageQueueId_t IMU_QueueHandle;
const osMessageQueueAttr_t IMU_Queue_attributes = {
  .name = "IMU_Queue"
};
/* Definitions for SPI_Sem */
osSemaphoreId_t SPI_SemHandle;
const osSemaphoreAttr_t SPI_Sem_attributes = {
  .name = "SPI_Sem"
};
/* Definitions for IMU_Sem */
osSemaphoreId_t IMU_SemHandle;
const osSemaphoreAttr_t IMU_Sem_attributes = {
  .name = "IMU_Sem"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

static bool is_command_packet(const Motion_t *motion, int16_t commandValue);
static uint16_t raw_to_dshot(int32_t raw);
static int32_t ramp_raw_value(int32_t start, int32_t end, uint32_t elapsed, uint32_t duration);
static void send_all_motors_dshot(uint16_t throttle);
static void send_all_motors_raw(int32_t raw);

/* USER CODE END FunctionPrototypes */

void StartControlTask(void *argument);
void StartMotorTask(void *argument);
void StartSPITask(void *argument);
void StartIMUTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* creation of SPI_Sem */
  SPI_SemHandle = osSemaphoreNew(1, 0, &SPI_Sem_attributes);

  /* creation of IMU_Sem */
  IMU_SemHandle = osSemaphoreNew(1, 0, &IMU_Sem_attributes);

  /* USER CODE BEGIN RTOS_SEMAPHORES */

  // Receive SPI data from Pi for throttle data
  HAL_SPI_Receive_IT(&hspi1, spiRxBuf, SPI_FRAME_LEN);

  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of ThrottleQueue */
  ThrottleQueueHandle = osMessageQueueNew (10, sizeof(Motion_t), &ThrottleQueue_attributes);

  /* creation of IMU_Queue */
  // Hold up to 6, in case I decide to add gyro measurements too
  IMU_QueueHandle = osMessageQueueNew (6, sizeof(Accel_t), &IMU_Queue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of ControlTask */
  ControlTaskHandle = osThreadNew(StartControlTask, NULL, &ControlTask_attributes);

  /* creation of MotorTask */
  MotorTaskHandle = osThreadNew(StartMotorTask, NULL, &MotorTask_attributes);

  /* creation of SPITask */
  SPITaskHandle = osThreadNew(StartSPITask, NULL, &SPITask_attributes);

  /* creation of IMUTask */
  IMUTaskHandle = osThreadNew(StartIMUTask, NULL, &IMUTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartControlTask */
/**
  * @brief  Function implementing the ControlTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartControlTask */
void StartControlTask(void *argument)
{
  /* USER CODE BEGIN StartControlTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartControlTask */
}

/* USER CODE BEGIN Header_StartMotorTask */
/**
* @brief Function implementing the MotorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMotorTask */
void StartMotorTask(void *argument)
{
  /* USER CODE BEGIN StartMotorTask */

	uint16_t throttle;
	int32_t raw_dshot[4];
	Motion_t motion;
	Motion_t lastValidMotion = {
		.front = 0,
		.side = 0,
		.vertical = JOYSTICK_REST_VALUE
	};
	DroneState_t droneState = DRONE_DISARMED;
	uint32_t lastLoopTick;
	// Last loop tick to calcualate dt term for (PI)D loop
	uint32_t prevLoopTick = osKernelGetTickCount();
	uint32_t armHoldStartTick = 0U;
	uint32_t disarmHoldStartTick = 0U;
	uint32_t transitionStartTick = 0U;
	int32_t lastMotorRaw[4] = {0, 0, 0, 0};
	int32_t disarmStartRaw[4] = {0, 0, 0, 0};

  /* Infinite loop */
  for(;;)
  {

	  // Wait for SPI task to populate queue with next throttle values
	  osMessageQueueGet(ThrottleQueueHandle, &motion, NULL, osWaitForever);

	  lastLoopTick = osKernelGetTickCount();
	  
	  bool armCommand = is_command_packet(&motion, ARM_VALUE);
	  bool disarmCommand = is_command_packet(&motion, DISARM_VALUE);

	  if (!armCommand) armHoldStartTick = 0U;
	  if (!disarmCommand) disarmHoldStartTick = 0U;

	  if (!armCommand && !disarmCommand) {
		  lastValidMotion = motion;
	  }

	  switch (droneState) {
	  case DRONE_DISARMED:
		  send_all_motors_dshot(0U); // 0 sends disarm command in DShot

		  if (armCommand) {
			  if (armHoldStartTick == 0U) armHoldStartTick = lastLoopTick;

			  if ((lastLoopTick - armHoldStartTick) >= COMMAND_HOLD_TIME_MS) {
				  droneState = DRONE_ARMING;
				  transitionStartTick = lastLoopTick;
			  }
		  }
		  continue;

	  case DRONE_ARMING: {
		  uint32_t elapsed = lastLoopTick - transitionStartTick;
		  int32_t raw = ramp_raw_value(0, ARMING_RAW_THROTTLE, elapsed, ARMING_RAMP_TIME_MS);

		  send_all_motors_raw(raw);

		  if (disarmCommand) {
			  droneState = DRONE_DISARMED;
			  continue;
		  }

		  if (elapsed >= ARMING_RAMP_TIME_MS) {
			  droneState = DRONE_ARMED;
			  prevLoopTick = lastLoopTick;
		  }
		  continue;
	  }

	  case DRONE_ARMED:
		  if (disarmCommand) {
			  if (disarmHoldStartTick == 0U) disarmHoldStartTick = lastLoopTick;

			  if ((lastLoopTick - disarmHoldStartTick) >= COMMAND_HOLD_TIME_MS) {
				  for (int m = 0; m < 4; m++) {
					  disarmStartRaw[m] = lastMotorRaw[m];
				  }

				  droneState = DRONE_DISARMING;
				  transitionStartTick = lastLoopTick;
				  continue;
			  }

			  motion = lastValidMotion;
		  } else if (armCommand) {
			  motion = lastValidMotion;
		  }
		  break;

	  case DRONE_DISARMING: {
		  uint32_t elapsed = lastLoopTick - transitionStartTick;

		  for (int m = 0; m < 4; m++) {
			  int32_t raw = ramp_raw_value(disarmStartRaw[m], 0, elapsed, DISARMING_RAMP_TIME_MS);
			  uint16_t rampThrottle = raw_to_dshot(raw);

			  build_dshot(rampThrottle, TELEMETRY_STATE, dshot_buf);
			  dshot_send(dshot_buf, motorChannels[m]);
		  }

		  if (elapsed >= DISARMING_RAMP_TIME_MS) {
			  droneState = DRONE_DISARMED;
		  }
		  continue;
	  }
	  }

	  // Log the time difference between non-zero motor inputs
	  if (motion.side != 0 || motion.front != 0 || motion.vertical != JOYSTICK_REST_VALUE) {
	  	lastInputTime = lastLoopTick;
	  }

	  // Check whether accel is + or -, and change scaler to compensate
	  // Do this ONLY while controller is idle
	  if ((lastLoopTick - lastInputTime) > IDLE_TIME_THRESHOLD) {
	      Accel_t accels;

	      // Ensure we have an IMU reading ready
	      if (osMessageQueueGet(IMU_QueueHandle, &accels, NULL, 0) == osOK) {
	          // Center around 1g
	    	  float accel_ms2 = ((float)accels.az / ACCEL_LSB_PER_G) * G_TO_MS2;

			  // PID loop: if reading is > 9.80665, reduce lift. If < 9.80665, increase lift.
			  float error = accel_ms2 - G_TO_MS2; // (+) = accelerating up -- want to reduce upward thrust
			  float dt = (float)(lastLoopTick - prevLoopTick) / 1000.0f;
	          correction -= Ki * error * dt;
	      }
	  }
	  prevLoopTick = lastLoopTick;

	  /* Define raw[0] as CH1, raw[1] as CH2, raw[2] as CH3, raw[3] as CH4
	   * Define CH1 as front-right, CH2 front-left, CH3 back-left, CH4 back-right
	   * Back and right are +, front and left are -
	   * Expect values from -10,000 to 10,000 for 2D planar motion, 0 to 20,000 for vertical motion
	   * Based on rigid-body dynamics, constant differences for roll and pitch
	   * XY values will be doubly applied (the opposite operation for both opposing motors)
	   */

	  raw_dshot[0] = motion.vertical * VERT_SENS_MULTIPLIER + correction + (motion.front - motion.side) / XY_SCALER;
	  raw_dshot[1] = motion.vertical * VERT_SENS_MULTIPLIER + correction + (motion.front + motion.side) / XY_SCALER;
	  raw_dshot[2] = motion.vertical * VERT_SENS_MULTIPLIER + correction - (motion.front - motion.side) / XY_SCALER;
	  raw_dshot[3] = motion.vertical * VERT_SENS_MULTIPLIER + correction - (motion.front + motion.side) / XY_SCALER;

	  for (int m = 0; m < 4; m++) {
		  // Temporary signed int to handle out-of-bound values
		  int32_t temp = raw_dshot[m];

		  // CRITICAL: Ensure motors don't completely stop spinning when armed
		  if (temp > MAX_RAW_THROTTLE) temp = MAX_RAW_THROTTLE;
		  else if (temp < MIN_RAW_THROTTLE) temp = MIN_RAW_THROTTLE;

		  lastMotorRaw[m] = temp;
		  throttle = raw_to_dshot(temp);

		  // Build the DShot packet, filling our buffer pointer with the bits
		  build_dshot(throttle, TELEMETRY_STATE, dshot_buf);

		  // Send off the packet to TIM2 CH[m] via DMA + PWM
		  dshot_send(dshot_buf, motorChannels[m]);

	  }
  }
  /* USER CODE END StartMotorTask */
}

/* USER CODE BEGIN Header_StartSPITask */
/**
* @brief Function implementing the SPITask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSPITask */
void StartSPITask(void *argument)
{
  /* USER CODE BEGIN StartSPITask */
  /* Infinite loop */
  for(;;)
  {
	  // Blocks task until SPI_SemHandle flags that spiRxBuf is filled with new data
	  osSemaphoreAcquire(SPI_SemHandle, osWaitForever);

	  // Decode the 3 axes (signed 16-bit ints)
	  // Python Pygame sends the side, then front, and finally vertical
	  // newMotion is just the buffer that holds the SPI data in the queue
	  newMotion.side = (int16_t)((spiRxBuf[0] << 8) | spiRxBuf[1]);
	  newMotion.front = (int16_t)((spiRxBuf[2] << 8) | spiRxBuf[3]);
	  newMotion.vertical = (int16_t)((spiRxBuf[4] << 8) | spiRxBuf[5]);

	  // Re-arm STM for next transfer
	  HAL_SPI_Receive_IT(&hspi1, spiRxBuf, SPI_FRAME_LEN);

	  // Send the struct to ThrottleQueueHandle
	  // First 0U is priority (unused), second is for timeout (no timeout)
	  osMessageQueuePut(ThrottleQueueHandle, &newMotion, 0U, 0U);
  }
  /* USER CODE END StartSPITask */
}

/* USER CODE BEGIN Header_StartIMUTask */
/**
* @brief Function implementing the IMUTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartIMUTask */
void StartIMUTask(void *argument)
{
  /* USER CODE BEGIN StartIMUTask */

	// Prime first DMA read
	HAL_I2C_Mem_Read_DMA(
		&hi2c1,
	    MPU6050_ADDR,
	    REG_ACCEL_XOUT_H,
		I2C_MEMADD_SIZE_8BIT,
		imuRxBuf,
		IMU_RX_LEN
		);

  /* Infinite loop */
  for(;;)
  {
	  // Wait for IMU data to arrive
	  osSemaphoreAcquire(IMU_SemHandle, osWaitForever);

	  // Invalidate D-cache
	  uintptr_t start  = (uintptr_t)imuRxBuf;
	  uintptr_t end    = start + IMU_RX_LEN;
	  uintptr_t astart = start & ~31U;
	  uintptr_t aend   = (end + 31U) & ~31U;

	  // Clear cache to avoid serving old data
	  SCB_InvalidateDCache_by_Addr((void*)astart, (int32_t)(aend - astart));


	  Accel_t aVal;

	  // Store acceleration data in aVal
	  aVal.ax = (int16_t)((imuRxBuf[0] << 8) | imuRxBuf[1]);
	  aVal.ay = (int16_t)((imuRxBuf[2] << 8) | imuRxBuf[3]);
	  aVal.az = (int16_t)((imuRxBuf[4] << 8) | imuRxBuf[5]);

	  // Add data to the IMU queue, pushing out old data if queue is full
	  osStatus_t st = osMessageQueuePut(IMU_QueueHandle, &aVal, 0U, 0U);
	  if (st == osErrorResource) {
	      Accel_t dump;
	      // Pop oldest data
	      (void)osMessageQueueGet(IMU_QueueHandle, &dump, NULL, 0U);
	      // Push newest data
	      (void)osMessageQueuePut(IMU_QueueHandle, &aVal, 0U, 0U);
	  }


	  // Re-arm I2C to read
	  HAL_I2C_Mem_Read_DMA(
	  		&hi2c1,
	  	    MPU6050_ADDR,
	  	    REG_ACCEL_XOUT_H,
	  		I2C_MEMADD_SIZE_8BIT,
	  		imuRxBuf,
	  		IMU_RX_LEN
	  		);
  }

  /* USER CODE END StartIMUTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

static bool is_command_packet(const Motion_t *motion, int16_t commandValue)
{
	return motion->side == commandValue &&
		   motion->front == commandValue &&
		   motion->vertical == commandValue;
}

static uint16_t raw_to_dshot(int32_t raw)
{
	if (raw <= 0) return 0U;

	if (raw > MAX_RAW_THROTTLE) raw = MAX_RAW_THROTTLE;

	uint16_t throttle = (uint16_t)((uint32_t)raw * MAX_DSHOT / MAX_RAW_THROTTLE);
	throttle += MIN_DSHOT;

	if (throttle > MAX_DSHOT) throttle = MAX_DSHOT;
	return throttle;
}

static int32_t ramp_raw_value(int32_t start, int32_t end, uint32_t elapsed, uint32_t duration)
{
	if (elapsed >= duration) return end;

	return start + ((end - start) * (int32_t)elapsed) / (int32_t)duration;
}

static void send_all_motors_dshot(uint16_t throttle)
{
	for (int m = 0; m < 4; m++) {
		build_dshot(throttle, TELEMETRY_STATE, dshot_buf);
		dshot_send(dshot_buf, motorChannels[m]);
	}
}

static void send_all_motors_raw(int32_t raw)
{
	send_all_motors_dshot(raw_to_dshot(raw));
}

/* USER CODE END Application */

