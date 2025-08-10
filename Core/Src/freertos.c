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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "dshot.h"
#include "spi.h"
#include <stdint.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

// Motion types that will be received over SPI
typedef struct {
	int16_t front;
	int16_t side;
	int16_t vertical;
}; Motion_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

// Unsigned
#define SPI_FRAME_LEN 6U
#define DSHOT_FRAME_LEN DSHOT_BITS
#define MIN_DSHOT 48U
#define MAX_DSHOT 2047U
// Signed
#define XY_SCALER 50
#define VERT_SENS_MULTIPLIER 1
#define MIN_RAW_THROTTLE 2000
#define MAX_RAW_THROTTLE 20000

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

// Loads SPI data into this buffer
static uint8_t spiRxBuf[SPI_FRAME_LEN];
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
/* Definitions for SPI_Sem */
osSemaphoreId_t SPI_SemHandle;
const osSemaphoreAttr_t SPI_Sem_attributes = {
  .name = "SPI_Sem"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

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
  // Create SPI semaphore
  SPI_SemHandle = osSemaphoreNew(1, 0, &SPI_Sem_attributes);

  /* USER CODE BEGIN RTOS_SEMAPHORES */

  // Receive SPI data from Pi for throttle data
  HAL_SPI_Slave_Receive_IT(hspi1, spiRxBuf, SPI_FRAME_LEN);

  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  // Creation of ThrottleQueueHandle when queue is available
  ThrottleQueueHandle = osMessageQueueNew (12, sizeof(Motion_t), &ThrottleQueue_attributes);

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

  /* Infinite loop */
  for(;;)
  {

	  // Wait for SPI task to populate queue with next throttle values
	  osMessageQueueGet(ThrottleQueueHandle, &motion, NULL, osWaitForever);

	  /* Define raw[0] as CH1, raw[1] as CH2, raw[2] as CH3, raw[3] as CH4
	   * Define CH1 as front-right, CH2 front-left, CH3 back-left, CH4 back-right
	   * Back and left are +, front and right are -
	   * Expect values from -10,000 to 10,000 for 2D planar motion, 0 to 20,000 for vertical motion
	   * Based on rigid-body dynamics, constant differences for roll and pitch
	   * XY values will be doubly applied (the opposite operation for both opposing motors)
	   */

	  raw_dshot[0] = motion.vertical * VERT_SENS_MULTIPLIER + (motion.front + motion.side) / XY_SCALER;
	  raw_dshot[1] = motion.vertical * VERT_SENS_MULTIPLIER + (motion.front - motion.side) / XY_SCALER;
	  raw_dshot[2] = motion.vertical * VERT_SENS_MULTIPLIER - (motion.front + motion.side) / XY_SCALER;
	  raw_dshot[3] = motion.vertical * VERT_SENS_MULTIPLIER - (motion.front - motion.side) / XY_SCALER;

	  for (int m = 0; m < 4; m++) {
		  // Temporary signed int to handle out-of-bound values
		  int32_t temp = raw_dshot[m];

		  // CRITICAL: Ensure motors don't completely stop spinning
		  if (temp > MAX_RAW_THROTTLE) temp = MAX_RAW_THROTTLE;
		  else if (temp < MIN_RAW_THROTTLE) temp = MIN_RAW_THROTTLE;

		  // Scale values from from 253-2047 (~12% is lowest spin)
		  throttle = (uint16_t)((uint32_t)temp * MAX_DSHOT / MAX_RAW_THROTTLE);
		  // Add 48 as DShot reserves 0-47 for special functions
		  throttle += MIN_DSHOT;

		  if (throttle > MAX_DSHOT) throttle = MAX_DSHOT;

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
	  HAL_SPI_Slave_Receive_IT(&hspi1, spiRxBuf, SPI_FRAME_LEN);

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
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartIMUTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

