/* =============================================================================
 * orbis.c
 * Knee encoder (ENC_K) - RLS Orbis driver. See orbis.h for the datasheet notes.
 * ============================================================================= */
#include "orbis.h"
#include <stddef.h>

/* =============================================================================
 * 1. Logic layer - no HAL calls, runs on the PC for level 1 tests
 * ============================================================================= */

/* CRC-8, polynomial 0x97, start 0x00 (from Ru's driver, bench-confirmed).
 * The encoder sends this value INVERTED. */
uint8_t ORBIS_Crc8(const uint8_t *data, uint32_t len)
{
    uint8_t crc = ORBIS_CRC_INIT;
    for (uint32_t i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++)
        {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ ORBIS_CRC_POLY)
                                : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

OrbisStatus ORBIS_ParseFrame(const uint8_t rx[ORBIS_FRAME_LEN], OrbisFrame *out)
{
    if (rx == NULL || out == NULL)
    {
        return ORBIS_ERR_ARG;
    }

    if ((uint8_t)~ORBIS_Crc8(rx, 2) != rx[2])
    {
        return ORBIS_ERR_CRC;
    }

    uint16_t word  = (uint16_t)(((uint16_t)rx[0] << 8) | rx[1]);
    out->position  = (uint16_t)((word >> 2) & 0x3FFFu);
    out->error     = (word & 0x02u) ? 0u : 1u;   /* active low */
    out->warning   = (word & 0x01u) ? 0u : 1u;   /* active low */

    return out->error ? ORBIS_ERR_FLAG : ORBIS_OK;
}

/* Shortest signed distance from ref to now, so 16383 -> 2 is +3, not -16381. */
int32_t ORBIS_DeltaCounts(uint16_t now, uint16_t ref)
{
    int32_t d = (int32_t)now - (int32_t)ref;
    if (d >=  ORBIS_COUNTS_PER_REV / 2) d -= ORBIS_COUNTS_PER_REV;
    if (d <  -ORBIS_COUNTS_PER_REV / 2) d += ORBIS_COUNTS_PER_REV;
    return d;
}

/* 1 count = 360000 / 16384 = 21.97 mdeg */
int32_t ORBIS_CountsToMdeg(int32_t counts)
{
    return (int32_t)(((int64_t)counts * 360000) / ORBIS_COUNTS_PER_REV);
}

/* =============================================================================
 * 2. Hardware layer
 * ============================================================================= */

/* Microsecond busy-wait on the CPU cycle counter (DWT). HAL_Delay only does ms. */
static void orbis_delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000u);   /* 170 per us */
    while ((DWT->CYCCNT - start) < ticks) { }
}

static void orbis_dwt_enable(void)
{
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0u)
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0u;
        DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
    }
}

OrbisStatus ORBIS_Init(Orbis *enc, SPI_HandleTypeDef *hspi,
                       GPIO_TypeDef *cs_port, uint16_t cs_pin)
{
    if (enc == NULL || hspi == NULL || cs_port == NULL)
    {
        return ORBIS_ERR_ARG;
    }

    enc->hspi      = hspi;
    enc->cs_port   = cs_port;
    enc->cs_pin    = cs_pin;
    enc->last.position = 0u;
    enc->last.error    = 0u;
    enc->last.warning  = 0u;
    enc->zero      = 0u;
    enc->reads     = 0u;
    enc->spi_fail  = 0u;
    enc->crc_fail  = 0u;
    enc->flag_fail = 0u;

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);   /* deselected */
    orbis_dwt_enable();

    /* No valid data for 200 ms after power-on (only waits if we booted faster) */
    while (HAL_GetTick() < ORBIS_STARTUP_MS) { }

    /* First read sets the zero, so the angle starts at 0 */
    OrbisStatus st = ORBIS_Read(enc);
    if (st == ORBIS_OK)
    {
        ORBIS_SetZero(enc);
    }
    return st;
}

OrbisStatus ORBIS_Read(Orbis *enc)
{
    if (enc == NULL || enc->hspi == NULL)
    {
        return ORBIS_ERR_ARG;
    }

    uint8_t tx[ORBIS_FRAME_LEN] = {0u, 0u, 0u};   /* zeros = plain position read */
    uint8_t rx[ORBIS_FRAME_LEN] = {0u, 0u, 0u};

    enc->reads++;

    HAL_GPIO_WritePin(enc->cs_port, enc->cs_pin, GPIO_PIN_RESET);
    orbis_delay_us(ORBIS_TS_US);
    HAL_StatusTypeDef hs = HAL_SPI_TransmitReceive(enc->hspi, tx, rx,
                                                   ORBIS_FRAME_LEN,
                                                   ORBIS_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(enc->cs_port, enc->cs_pin, GPIO_PIN_SET);
    orbis_delay_us(ORBIS_TP_US);

    if (hs != HAL_OK)
    {
        enc->spi_fail++;
        return ORBIS_ERR_SPI;
    }

    OrbisFrame f;
    OrbisStatus st = ORBIS_ParseFrame(rx, &f);
    if (st == ORBIS_ERR_CRC)
    {
        enc->crc_fail++;
        return st;               /* keep the last good frame */
    }
    if (st == ORBIS_ERR_FLAG)
    {
        enc->flag_fail++;
        enc->last.error   = 1u;
        enc->last.warning = f.warning;
        return st;               /* position not valid, keep the old one */
    }

    enc->last = f;
    return ORBIS_OK;
}

void ORBIS_SetZero(Orbis *enc)
{
    if (enc != NULL)
    {
        enc->zero = enc->last.position;
    }
}

int32_t ORBIS_AngleMdeg(const Orbis *enc)
{
    if (enc == NULL)
    {
        return 0;
    }
    int32_t d = ORBIS_DeltaCounts(enc->last.position, enc->zero);
    return ORBIS_DIRECTION * ORBIS_CountsToMdeg(d);
}