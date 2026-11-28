/* =============================================================================
 * ism330dhcx.h
 * IMU (IMU) - ST ISM330DHCX 6-axis accel + gyro driver, I2C communication protocoll.
 * =============================================================================
 * Component : IMU, ST ISM330DHCX on Adafruit 4502 breakout     Code: IMU
 * Bus       : I2C1. Fixture pins: IMU_I2C1_SCL (PA15), IMU_I2C1_SDA (PB7).
 *             (PA15 = CN7 pin 17, PB7 = CN7 pin 21 on the Nucleo morpho header.)
 * Address   : 0x6A with the breakout's address jumper open,
 *             0x6B with it bridged (SDO/SA0 pulled high).
 * Based on  : Jackson's WHO_AM_I check (EE-MCU, branch jackson/dual-imu-i2c),
 *             moved out of main.c into driver functions so it can be tested.
 *
 * The file has two layers:
 *   1. Logic   - plain C, no HAL calls. Byte assembly, unit conversion,
 *                ID check, register values. Tested on the PC (level 1).
 *   2. Hardware - talks to the chip with HAL_I2C_Mem_Read/Write.
 *
 * Units follow the test doc (0.8): integers in mg, mdps and mC.
 *
 * TODO(confirm): every register address, bit position, sensitivity and the
 * boot time below must be checked against ST's ISM330DHCX datasheet (DS13012).
 * The project currently only has Adafruit's guide.
 * ============================================================================= */
#ifndef ISM330DHCX_H
#define ISM330DHCX_H

#include "main.h"      /* HAL types: I2C_HandleTypeDef, HAL_StatusTypeDef */
#include <stdint.h>
#include <stddef.h>

/* ---- Addresses (7-bit) ---------------------------------------------------- */
#define IMU_I2C_ADDR_SA0_LOW    0x6Au   /* address jumper open    */
#define IMU_I2C_ADDR_SA0_HIGH   0x6Bu   /* address jumper bridged */

/* ---- Registers ------------------------------------------------------------- */
#define IMU_REG_WHO_AM_I        0x0Fu
#define IMU_REG_CTRL1_XL        0x10u   /* accel output rate + full scale */
#define IMU_REG_CTRL2_G         0x11u   /* gyro output rate + full scale  */
#define IMU_REG_CTRL3_C         0x12u   /* BOOT, BDU, IF_INC, SW_RESET    */
#define IMU_REG_STATUS          0x1Eu   /* data-ready flags               */
#define IMU_REG_OUT_TEMP_L      0x20u   /* start of the 14-byte burst     */

#define IMU_WHO_AM_I_VALUE      0x6Bu

/* CTRL3_C bits */
#define IMU_CTRL3_BDU           (1u << 6)   /* block data update */
#define IMU_CTRL3_IF_INC        (1u << 2)   /* auto-increment register address */
#define IMU_CTRL3_SW_RESET      (1u << 0)

/* ---- Burst read layout ----------------------------------------------------
 * One read starting at OUT_TEMP_L (0x20) gets 14 bytes:
 *   [0..1]  temperature
 *   [2..7]  gyro  X, Y, Z
 *   [8..13] accel X, Y, Z
 * Every value is little endian (low byte first). */
#define IMU_BURST_LEN           14u
#define IMU_OFS_TEMP            0u
#define IMU_OFS_GYRO            2u
#define IMU_OFS_ACCEL           8u

/* ---- Timing ---------------------------------------------------------------- */
#define IMU_BOOT_TIME_MS        10u     /* TODO(confirm) turn-on time, datasheet */
#define IMU_I2C_TIMEOUT_MS      10u     /* per transfer (Jackson used 100) */
#define IMU_RESET_POLL_MAX      10u     /* SW_RESET poll attempts, 1 ms apart */

/* ---- Settings ---------------------------------------------------------------
 * Enum values are what goes into the register bits. Note the accel order is
 * NOT in size order: 00 = 2 g, 01 = 16 g, 10 = 4 g, 11 = 8 g. */
typedef enum {
    IMU_ACCEL_FS_2G  = 0u,
    IMU_ACCEL_FS_16G = 1u,
    IMU_ACCEL_FS_4G  = 2u,
    IMU_ACCEL_FS_8G  = 3u
} IMU_AccelFs;

typedef enum {
    IMU_GYRO_FS_125DPS,
    IMU_GYRO_FS_250DPS,
    IMU_GYRO_FS_500DPS,
    IMU_GYRO_FS_1000DPS,
    IMU_GYRO_FS_2000DPS,
    IMU_GYRO_FS_4000DPS
} IMU_GyroFs;

/* Output data rate code (bits 7:4 of CTRL1_XL / CTRL2_G). */
typedef enum {
    IMU_ODR_OFF     = 0x0u,
    IMU_ODR_12_5HZ  = 0x1u,
    IMU_ODR_26HZ    = 0x2u,
    IMU_ODR_52HZ    = 0x3u,
    IMU_ODR_104HZ   = 0x4u,
    IMU_ODR_208HZ   = 0x5u,
    IMU_ODR_416HZ   = 0x6u,
    IMU_ODR_833HZ   = 0x7u,
    IMU_ODR_1666HZ  = 0x8u,
    IMU_ODR_3333HZ  = 0x9u,
    IMU_ODR_6666HZ  = 0xAu
} IMU_Odr;

/* Fixture defaults. TODO: set from the requirements doc. */
#define IMU_DEFAULT_ACCEL_FS    IMU_ACCEL_FS_16G
#define IMU_DEFAULT_GYRO_FS     IMU_GYRO_FS_2000DPS
#define IMU_DEFAULT_ODR         IMU_ODR_833HZ

/* ---- Results ---------------------------------------------------------------- */
typedef enum {
    IMU_OK = 0,
    IMU_ERR_BUS,        /* I2C error, NACK or timeout: unplugged, wrong address */
    IMU_ERR_WRONG_ID,   /* something answered, but WHO_AM_I is not 0x6B */
    IMU_ERR_RESET,      /* SW_RESET bit never cleared */
    IMU_ERR_BAD_ARG     /* NULL pointer, short buffer or unknown setting */
} IMU_Status;

typedef struct {
    int32_t accel_mg[3];    /* X, Y, Z */
    int32_t gyro_mdps[3];   /* X, Y, Z */
    int32_t temp_mC;
} IMU_Sample;

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t     addr7;          /* 7-bit address, 0x6A or 0x6B */
    IMU_AccelFs accel_fs;
    IMU_GyroFs  gyro_fs;
    IMU_Odr     odr;
    uint8_t     who_am_i;       /* last value read, 0xFF if never read */
    uint32_t    bus_errors;     /* I2C failures since init */
} IMU;

/* ---- 1. Logic layer (no HAL, tested on the PC) ----------------------------- */
int16_t    IMU_AssembleI16(uint8_t low, uint8_t high);
int32_t    IMU_AccelCountsToMg(int16_t counts, IMU_AccelFs fs);
int32_t    IMU_GyroCountsToMdps(int16_t counts, IMU_GyroFs fs);
int32_t    IMU_TempCountsToMc(int16_t counts);
IMU_Status IMU_CheckWhoAmI(uint8_t value);
IMU_Status IMU_ParseBurst(const uint8_t *buf, size_t len,
                          IMU_AccelFs afs, IMU_GyroFs gfs, IMU_Sample *out);
uint8_t    IMU_Ctrl1XlValue(IMU_Odr odr, IMU_AccelFs fs);
uint8_t    IMU_Ctrl2GValue(IMU_Odr odr, IMU_GyroFs fs);

/* ---- 2. Hardware layer --------------------------------------------------------
 * IMU_Init      : waits out the boot time, reads WHO_AM_I and checks it.
 *                 This is Jackson's main.c check, as a function.
 * IMU_ReadWhoAmI: one WHO_AM_I read, no check.
 * IMU_Configure : software reset, then BDU + auto-increment, then the
 *                 accel and gyro rate and full scale.
 * IMU_ReadSample: one 14-byte burst read, converted to mg / mdps / mC.     */
IMU_Status IMU_Init(IMU *imu, I2C_HandleTypeDef *hi2c, uint8_t addr7);
IMU_Status IMU_ReadWhoAmI(IMU *imu, uint8_t *value);
IMU_Status IMU_Configure(IMU *imu, IMU_Odr odr, IMU_AccelFs afs, IMU_GyroFs gfs);
IMU_Status IMU_ReadSample(IMU *imu, IMU_Sample *out);

#endif /* ISM330DHCX_H */