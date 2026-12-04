/* =============================================================================
 * app.h
 * Fixture application layer: connects the sensor drivers to the CubeMX
 * peripherals and streams their data over LPUART1.
 * =============================================================================
 * main.c only calls two functions, both inside USER CODE blocks:
 *   USER CODE 2 : App_Init();
 *   USER CODE 3 : App_Loop();
 * Everything else (driver instances, HAL callbacks, printf retarget) lives in
 * app.c, so regenerating main.c in CubeMX never touches it.
 *
 * app.c is the ONLY file that includes the CubeMX peripheral headers
 * (i2c.h, spi.h, tim.h, usart.h). Drivers get their handles as parameters.
 *
 * Output (LPUART1 via the ST-LINK virtual COM port, 115200 8N1):
 *   # ...                      comment / status line
 *   [TEST] ...                 on-board test result (when enabled)
 *   ENC_K,t_ms,...             knee encoder  (Orbis)
 *   ENC_M,time_ms,...          motor encoder (AMT132, Jordan's CSV format)
 *   IMU,t_ms,...               IMU           (ISM330DHCX)
 * One line of each per stream period. Column names are printed once at start.
 * ============================================================================= */
#ifndef APP_H
#define APP_H

#include <stdint.h>

/* ---- Settings ---------------------------------------------------------------- */

/* Stream period. 20 ms = 50 Hz. About 175 characters per period, which uses
 * ~75 % of 115200 baud. For a faster stream, raise LPUART1's baud rate in
 * CubeMX first (and in the Python logger). */
#define APP_STREAM_PERIOD_MS      20u

/* BENCH SESSION 2026-12-04: loose IMU only (IMU-L1).
 * Before committing, set back to: TESTS 0, KNEE 1, MOTOR 1, IMU 1. */

/* 1 = run the IMU on-board tests ([TEST] lines) once before streaming. */
#define APP_RUN_IMU_TARGET_TESTS  1

/* Which sensors to stream. Set to 0 to leave one out (e.g. not plugged in). */
#define APP_USE_KNEE_ENCODER      0
#define APP_USE_MOTOR_ENCODER     0
#define APP_USE_IMU               1

/* ---- Functions ----------------------------------------------------------------- */

/* Start every sensor and print the start-up status and column names.
 * Call once in USER CODE 2, after all MX_..._Init() calls.
 * Blocks about 0.5 s (plus about 2 s per IMU when the on-board tests are on).
 * The motor must be stopped while it runs. */
void App_Init(void);

/* Read the sensors and print one line each, every APP_STREAM_PERIOD_MS.
 * Call every pass of the while(1) loop in USER CODE 3. Returns right away
 * when it isn't time yet. */
void App_Loop(void);

#endif /* APP_H */