/* =============================================================================
 * orbis.h
 * Knee encoder (ENC_K) - RLS Orbis BR10SPC14B12DD00 absolute encoder, SPI
 * =============================================================================
 * Component : Knee encoder, RLS Orbis, 14-bit single-turn       Code: ENC_K
 * Bus       : SPI1, mode 1 (CPOL low, CPHA 2nd edge), 8-bit, MSB first.
 *             Fixture prescaler 128 -> 1.33 MHz (Orbis max 4 MHz).
 * Pins      : ENC_K_SPI1_SCK  PA5  CN10-11
 *             ENC_K_SPI1_MISO PA6  CN10-13
 *             ENC_K_SPI1_MOSI PA7  CN10-15
 *             ENC_K_CS        PB6  CN10-17   (GPIO output, idle high)
 * Based on  : Ru's Orbis_Read (EE-Sensors-Firmware, rzsyed-patch-3,
 *             "real orbis.c"), bench-tested 2026-11-27: CRC start 0x00
 *             confirmed over 2336 reads with 0 failures.
 *
 * Frame (BRD01 p.22-23), 3 bytes for this single-turn part:
 *   byte 0..1 : b15..b2 position (14 bits), b1 error, b0 warning
 *               error and warning are ACTIVE LOW (0 = problem)
 *   byte 2    : CRC-8, polynomial 0x97, start 0x00, sent inverted
 * Timing (BRD01 p.22): CS low -> first clock >= 9 us (tS),
 *                      CS high -> next CS low >= 20 us (tP).
 * Start-up (BRD01 p.9): no valid data for the first 200 ms after power-on.
 *
 * The file has two layers, like the IMU driver:
 *   1. Logic    - plain C, no HAL calls. CRC, frame parsing, wraparound,
 *                 unit conversion. Tested on the PC (level 1).
 *   2. Hardware - talks to the encoder with HAL_SPI_TransmitReceive.
 *
 * Units follow the test doc (0.8): counts and mdeg, integers only.
 * ============================================================================= */
#ifndef ORBIS_H
#define ORBIS_H

#include "main.h"      /* HAL types: SPI_HandleTypeDef, GPIO_TypeDef */
#include <stdint.h>

/* ---- Constants ------------------------------------------------------------- */
#define ORBIS_FRAME_LEN         3u
#define ORBIS_COUNTS_PER_REV    16384      /* 14 bits */
#define ORBIS_CRC_POLY          0x97u
#define ORBIS_CRC_INIT          0x00u      /* confirmed on the bench */
#define ORBIS_TS_US             10u        /* >= 9 us,  CS low  -> first clock */
#define ORBIS_TP_US             20u        /* >= 20 us, CS high -> next CS low */
#define ORBIS_STARTUP_MS        200u
#define ORBIS_SPI_TIMEOUT_MS    5u

/* Flip to -1 if the angle goes the wrong way on the fixture
 * (BRD01 p.5: counts rise clockwise looking at the magnet side). */
#define ORBIS_DIRECTION         1

/* ---- Result of one read ------------------------------------------------------ */
typedef enum
{
    ORBIS_OK = 0,
    ORBIS_ERR_SPI,       /* HAL SPI call failed or timed out             */
    ORBIS_ERR_CRC,       /* bytes corrupted on the wire                  */
    ORBIS_ERR_FLAG,      /* encoder set its error bit (e.g. no magnet)   */
    ORBIS_ERR_ARG        /* NULL pointer                                 */
} OrbisStatus;

/* One decoded frame (logic layer output) */
typedef struct
{
    uint16_t position;   /* 0..16383 counts            */
    uint8_t  error;      /* 1 = encoder reports error  */
    uint8_t  warning;    /* 1 = encoder reports warning (magnet distance) */
} OrbisFrame;

/* One encoder (hardware layer) */
typedef struct
{
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef      *cs_port;
    uint16_t           cs_pin;

    OrbisFrame         last;       /* last good frame                 */
    uint16_t           zero;       /* position counted as 0 mdeg      */
    uint32_t           reads;      /* every read attempted            */
    uint32_t           spi_fail;   /* counters for the level 2 tests  */
    uint32_t           crc_fail;
    uint32_t           flag_fail;
} Orbis;

/* ---- 1. Logic layer (no HAL) ----------------------------------------------- */
uint8_t     ORBIS_Crc8(const uint8_t *data, uint32_t len);
OrbisStatus ORBIS_ParseFrame(const uint8_t rx[ORBIS_FRAME_LEN], OrbisFrame *out);
int32_t     ORBIS_DeltaCounts(uint16_t now, uint16_t ref);  /* -8192..8191 */
int32_t     ORBIS_CountsToMdeg(int32_t counts);

/* ---- 2. Hardware layer ------------------------------------------------------ */
OrbisStatus ORBIS_Init(Orbis *enc, SPI_HandleTypeDef *hspi,
                       GPIO_TypeDef *cs_port, uint16_t cs_pin);
OrbisStatus ORBIS_Read(Orbis *enc);
void        ORBIS_SetZero(Orbis *enc);          /* current position = 0 mdeg */
int32_t     ORBIS_AngleMdeg(const Orbis *enc);  /* from zero, with wraparound */

#endif /* ORBIS_H */