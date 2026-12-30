/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    spi.c
  * @brief   This file provides code for the configuration
  *          of the SPI instances.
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
#include "spi.h"

/* USER CODE BEGIN 0 */
#include "cmsis_os2.h"
extern osSemaphoreId_t SPI_SemHandle;

/* USER CODE END 0 */

SPI_HandleTypeDef hspi1;

/* SPI1 init function */
void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_SLAVE;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_HARD_INPUT;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x0;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

void HAL_SPI_MspInit(SPI_HandleTypeDef* spiHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};
  if(spiHandle->Instance==SPI1)
  {
  /* USER CODE BEGIN SPI1_MspInit 0 */

  /* USER CODE END SPI1_MspInit 0 */

  /** Initializes the peripherals clock
  */
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_SPI1;
    PeriphClkInitStruct.Spi123ClockSelection = RCC_SPI123CLKSOURCE_CLKP;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
    {
      Error_Handler();
    }

    /* SPI1 clock enable */
    __HAL_RCC_SPI1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**SPI1 GPIO Configuration
    PA4     ------> SPI1_NSS
    PA5     ------> SPI1_SCK
    PA6     ------> SPI1_MISO
    PA7     ------> SPI1_MOSI
    */
    GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* SPI1 interrupt Init */
    HAL_NVIC_SetPriority(SPI1_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(SPI1_IRQn);
  /* USER CODE BEGIN SPI1_MspInit 1 */
    // Watch PA4 rising edges without changing its SPI1_NSS alternate function
    CLEAR_BIT(SYSCFG->EXTICR[1], SYSCFG_EXTICR2_EXTI4);
    SET_BIT(EXTI->RTSR1, EXTI_RTSR1_TR4);
    SET_BIT(EXTI_D1->IMR1, EXTI_IMR1_IM4);
    // Let SPI1 process the last byte before checking completion
    HAL_NVIC_SetPriority(EXTI4_IRQn, 7, 0);
  /* USER CODE END SPI1_MspInit 1 */
  }
}

void HAL_SPI_MspDeInit(SPI_HandleTypeDef* spiHandle)
{

  if(spiHandle->Instance==SPI1)
  {
  /* USER CODE BEGIN SPI1_MspDeInit 0 */

  /* USER CODE END SPI1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_SPI1_CLK_DISABLE();

    /**SPI1 GPIO Configuration
    PA4     ------> SPI1_NSS
    PA5     ------> SPI1_SCK
    PA6     ------> SPI1_MISO
    PA7     ------> SPI1_MOSI
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7);

    /* SPI1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(SPI1_IRQn);
  /* USER CODE BEGIN SPI1_MspDeInit 1 */
    HAL_NVIC_DisableIRQ(EXTI4_IRQn);
    CLEAR_BIT(EXTI_D1->IMR1, EXTI_IMR1_IM4);
    CLEAR_BIT(EXTI->RTSR1, EXTI_RTSR1_TR4);
  /* USER CODE END SPI1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

static volatile bool frameComplete;

// One wakeup per CS release, including short packets and HAL errors.
void EXTI4_IRQHandler(void) {
	if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_4)) {
		HAL_NVIC_DisableIRQ(EXTI4_IRQn);
		__HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_4);
		frameComplete = HAL_SPI_GetState(&hspi1) == HAL_SPI_STATE_READY &&
		                HAL_SPI_GetError(&hspi1) == HAL_SPI_ERROR_NONE;
		osSemaphoreRelease(SPI_SemHandle);
	}
}

static void AbortReceive(void) {
	// A new clock edge must not run the SPI ISR during a partial-frame reset.
	HAL_NVIC_DisableIRQ(SPI1_IRQn);
	HAL_SPI_Abort(&hspi1);
	HAL_NVIC_ClearPendingIRQ(SPI1_IRQn);
	HAL_NVIC_EnableIRQ(SPI1_IRQn);
}

// StartSPITask calls this before the first packet and after each packet
void SPI_ArmReceive(uint8_t *buffer) {
	// for (;;) has no stop condition. Keep retrying until we reach return.
	for (;;) {
		// PA4 is cs (reset == low)
		// Wait for CS to go high to avoid reading a transfer halfway through
		while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_RESET) {
			osDelay(1);
		}

		// Clear any old CS rising edge at the pin's edge detector (EXTI) and the CPU's interrupt controller (NVIC)
		__HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_4);
		HAL_NVIC_ClearPendingIRQ(EXTI4_IRQn);
		// Request 6 bytes to receive, check CS value and edge reads
		if (HAL_SPI_Receive_IT(&hspi1, buffer, SPI_FRAME_LEN) == HAL_OK &&
		    HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET &&
		    !__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_4)) {
			// Let the next CS rising edge wake StartSPITask via the semaphore
			HAL_NVIC_EnableIRQ(EXTI4_IRQn);
			return;
		}

		// HAL failed to arm
		AbortReceive();
		osDelay(1);
	}
}

bool SPI_WaitForFrame(void) {
	osSemaphoreAcquire(SPI_SemHandle, osWaitForever);
	if (!frameComplete) {
		// Discard partial bytes before another CS assertion can complete the buffer
		AbortReceive();
		return false;
	}
	return true;
}

/* USER CODE END 1 */
