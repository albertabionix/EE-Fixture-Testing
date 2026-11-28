/* test_imu_target.h - on-target IMU tests. See test_imu_target.c. */
#ifndef TEST_IMU_TARGET_H
#define TEST_IMU_TARGET_H

#include "main.h"

/* Runs every IMU on-target test once and prints [TEST] lines on LPUART1.
 * Call after MX_I2C1_Init() and MX_LPUART1_UART_Init(). Takes about 2 s per IMU found. */
void IMU_RunTargetTests(I2C_HandleTypeDef *hi2c);

#endif