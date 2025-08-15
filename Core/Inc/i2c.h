/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    i2c.h
  * @brief   This file contains all the function prototypes for
  *          the i2c.c file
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __I2C_H__
#define __I2C_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdint.h>
/* USER CODE END Includes */

/* USER CODE BEGIN Private defines */

// MPU6050 IMU I2C address
#define MPU6050_ADDR (0x68U << 1)
#define REG_ACCEL_XOUT_H 0x3B
// Only accels (each axis is 2 bytes)
#define IMU_RX_LEN 6U

extern I2C_HandleTypeDef hi2c1;
// Buffer, so i2c.c can access when re-arming on error
extern uint8_t imuRxBuf[IMU_RX_LEN];

// Motion types that will be received over I2C (from IMU)
typedef struct {
	int16_t ax;
	int16_t ay;
	int16_t az;
} Accel_t;

/* USER CODE END Private defines */

void MX_I2C1_Init(void);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __I2C_H__ */

