/* =============================================================================
 * test_ism330dhcx_target.h
 * On-target tests for the ST ISM330DHCX IMU driver. See test_ism330dhcx_target.c.
 * File named after the part; test names inside use the component code IMU
 * (test doc 0.2), so they stay the same if the part is ever swapped.
 * ============================================================================= */
#ifndef TEST_ISM330DHCX_TARGET_H
#define TEST_ISM330DHCX_TARGET_H

#include "main.h"

/* Runs every IMU on-target test once and prints [TEST] lines on LPUART1.
 * Call after MX_I2C1_Init() and MX_LPUART1_UART_Init().
 * Takes about 2 s per IMU found. */
void IMU_RunTargetTests(I2C_HandleTypeDef *hi2c);

#endif /* TEST_ISM330DHCX_TARGET_H */