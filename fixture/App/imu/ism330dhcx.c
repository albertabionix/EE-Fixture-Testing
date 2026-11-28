/* =============================================================================
 * ism330dhcx.c
 * IMU (IMU) - ST ISM330DHCX driver, I2C. See ism330dhcx.h for the overview.
 * ============================================================================= */
#include "ism330dhcx.h"

/* ---- Sensitivities ------------------------------------------------------------
 * Stored as micro-units per count so the maths stays in integers.
 * TODO(confirm) against the ISM330DHCX datasheet, mechanical characteristics. */
static int32_t accel_ug_per_count(IMU_AccelFs fs)
{
    switch (fs) {
    case IMU_ACCEL_FS_2G:  return 61;     /* 0.061 mg */
    case IMU_ACCEL_FS_4G:  return 122;    /* 0.122 mg */
    case IMU_ACCEL_FS_8G:  return 244;    /* 0.244 mg */
    case IMU_ACCEL_FS_16G: return 488;    /* 0.488 mg */
    default:               return 0;
    }
}

static int32_t gyro_udps_per_count(IMU_GyroFs fs)
{
    switch (fs) {
    case IMU_GYRO_FS_125DPS:  return 4375;     /*   4.375 mdps */
    case IMU_GYRO_FS_250DPS:  return 8750;     /*   8.75  mdps */
    case IMU_GYRO_FS_500DPS:  return 17500;    /*  17.5   mdps */
    case IMU_GYRO_FS_1000DPS: return 35000;    /*  35     mdps */
    case IMU_GYRO_FS_2000DPS: return 70000;    /*  70     mdps */
    case IMU_GYRO_FS_4000DPS: return 140000;   /* 140     mdps */
    default:                  return 0;
    }
}

/* Divide by 1000 and round to nearest, halves away from zero. */
static int32_t div1000_round(int64_t v)
{
    return (int32_t)(v >= 0 ? (v + 500) / 1000 : (v - 500) / 1000);
}

/* ============================================================================
 * 1. Logic layer
 * ============================================================================ */

int16_t IMU_AssembleI16(uint8_t low, uint8_t high)
{
    return (int16_t)(uint16_t)(((uint16_t)high << 8) | low);
}

int32_t IMU_AccelCountsToMg(int16_t counts, IMU_AccelFs fs)
{
    return div1000_round((int64_t)counts * accel_ug_per_count(fs));
}

int32_t IMU_GyroCountsToMdps(int16_t counts, IMU_GyroFs fs)
{
    return div1000_round((int64_t)counts * gyro_udps_per_count(fs));
}

/* 256 counts per degree C, 0 counts = 25 C.  TODO(confirm) */
int32_t IMU_TempCountsToMc(int16_t counts)
{
    int64_t scaled = (int64_t)counts * 1000;
    int32_t frac = (int32_t)(scaled >= 0 ? (scaled + 128) / 256 : (scaled - 128) / 256);
    return 25000 + frac;
}

IMU_Status IMU_CheckWhoAmI(uint8_t value)
{
    return (value == IMU_WHO_AM_I_VALUE) ? IMU_OK : IMU_ERR_WRONG_ID;
}

IMU_Status IMU_ParseBurst(const uint8_t *buf, size_t len,
                          IMU_AccelFs afs, IMU_GyroFs gfs, IMU_Sample *out)
{
    if (buf == NULL || out == NULL || len < IMU_BURST_LEN) return IMU_ERR_BAD_ARG;
    if (accel_ug_per_count(afs) == 0 || gyro_udps_per_count(gfs) == 0) return IMU_ERR_BAD_ARG;

    IMU_Sample s;
    s.temp_mC = IMU_TempCountsToMc(IMU_AssembleI16(buf[IMU_OFS_TEMP], buf[IMU_OFS_TEMP + 1]));
    for (size_t i = 0; i < 3u; i++) {
        int16_t g = IMU_AssembleI16(buf[IMU_OFS_GYRO  + 2 * i], buf[IMU_OFS_GYRO  + 2 * i + 1]);
        int16_t a = IMU_AssembleI16(buf[IMU_OFS_ACCEL + 2 * i], buf[IMU_OFS_ACCEL + 2 * i + 1]);
        s.gyro_mdps[i] = IMU_GyroCountsToMdps(g, gfs);
        s.accel_mg[i]  = IMU_AccelCountsToMg(a, afs);
    }
    *out = s;   /* only written once everything is valid */
    return IMU_OK;
}

/* CTRL1_XL: ODR_XL[7:4] | FS_XL[3:2]. LPF2 off. */
uint8_t IMU_Ctrl1XlValue(IMU_Odr odr, IMU_AccelFs fs)
{
    return (uint8_t)((((uint8_t)odr & 0x0Fu) << 4) | (((uint8_t)fs & 0x03u) << 2));
}

/* CTRL2_G: ODR_G[7:4] | FS_G[3:2] | FS_125[1] | FS_4000[0]. */
uint8_t IMU_Ctrl2GValue(IMU_Odr odr, IMU_GyroFs fs)
{
    uint8_t v = (uint8_t)(((uint8_t)odr & 0x0Fu) << 4);
    switch (fs) {
    case IMU_GYRO_FS_125DPS:  v |= 0x02u;      break;   /* FS_125 = 1  */
    case IMU_GYRO_FS_250DPS:  v |= 0x0u << 2;  break;
    case IMU_GYRO_FS_500DPS:  v |= 0x1u << 2;  break;
    case IMU_GYRO_FS_1000DPS: v |= 0x2u << 2;  break;
    case IMU_GYRO_FS_2000DPS: v |= 0x3u << 2;  break;
    case IMU_GYRO_FS_4000DPS: v |= 0x01u;      break;   /* FS_4000 = 1 */
    default: break;
    }
    return v;
}

/* ============================================================================
 * 2. Hardware layer
 * ============================================================================ */

static IMU_Status read_regs(IMU *imu, uint8_t reg, uint8_t *dst, uint16_t n)
{
    /* HAL wants the 7-bit address shifted left by one (as in Jackson's code). */
    if (HAL_I2C_Mem_Read(imu->hi2c, (uint16_t)(imu->addr7 << 1), reg,
                         I2C_MEMADD_SIZE_8BIT, dst, n, IMU_I2C_TIMEOUT_MS) != HAL_OK) {
        imu->bus_errors++;
        return IMU_ERR_BUS;
    }
    return IMU_OK;
}

static IMU_Status write_reg(IMU *imu, uint8_t reg, uint8_t value)
{
    if (HAL_I2C_Mem_Write(imu->hi2c, (uint16_t)(imu->addr7 << 1), reg,
                          I2C_MEMADD_SIZE_8BIT, &value, 1, IMU_I2C_TIMEOUT_MS) != HAL_OK) {
        imu->bus_errors++;
        return IMU_ERR_BUS;
    }
    return IMU_OK;
}

IMU_Status IMU_ReadWhoAmI(IMU *imu, uint8_t *value)
{
    if (imu == NULL || value == NULL) return IMU_ERR_BAD_ARG;
    uint8_t id = 0xFFu;
    IMU_Status st = read_regs(imu, IMU_REG_WHO_AM_I, &id, 1);
    imu->who_am_i = id;
    *value = id;
    return st;
}

IMU_Status IMU_Init(IMU *imu, I2C_HandleTypeDef *hi2c, uint8_t addr7)
{
    if (imu == NULL || hi2c == NULL) return IMU_ERR_BAD_ARG;
    if (addr7 != IMU_I2C_ADDR_SA0_LOW && addr7 != IMU_I2C_ADDR_SA0_HIGH) return IMU_ERR_BAD_ARG;

    imu->hi2c       = hi2c;
    imu->addr7      = addr7;
    imu->accel_fs   = IMU_DEFAULT_ACCEL_FS;
    imu->gyro_fs    = IMU_DEFAULT_GYRO_FS;
    imu->odr        = IMU_ODR_OFF;
    imu->who_am_i   = 0xFFu;
    imu->bus_errors = 0;

    /* The IMU powers up with the board; give it its boot time first. */
    HAL_Delay(IMU_BOOT_TIME_MS);

    uint8_t id;
    IMU_Status st = IMU_ReadWhoAmI(imu, &id);
    if (st != IMU_OK) return st;
    return IMU_CheckWhoAmI(id);
}

IMU_Status IMU_Configure(IMU *imu, IMU_Odr odr, IMU_AccelFs afs, IMU_GyroFs gfs)
{
    if (imu == NULL) return IMU_ERR_BAD_ARG;
    if (accel_ug_per_count(afs) == 0 || gyro_udps_per_count(gfs) == 0) return IMU_ERR_BAD_ARG;

    /* Software reset: all registers back to defaults. */
    IMU_Status st = write_reg(imu, IMU_REG_CTRL3_C, IMU_CTRL3_SW_RESET | IMU_CTRL3_IF_INC);
    if (st != IMU_OK) return st;

    uint8_t c3 = IMU_CTRL3_SW_RESET;
    for (uint32_t i = 0; i < IMU_RESET_POLL_MAX && (c3 & IMU_CTRL3_SW_RESET); i++) {
        HAL_Delay(1);
        st = read_regs(imu, IMU_REG_CTRL3_C, &c3, 1);
        if (st != IMU_OK) return st;
    }
    if (c3 & IMU_CTRL3_SW_RESET) return IMU_ERR_RESET;

    /* BDU: a read never mixes bytes from two samples. IF_INC: burst reads. */
    if ((st = write_reg(imu, IMU_REG_CTRL3_C, IMU_CTRL3_BDU | IMU_CTRL3_IF_INC)) != IMU_OK) return st;
    if ((st = write_reg(imu, IMU_REG_CTRL1_XL, IMU_Ctrl1XlValue(odr, afs)))      != IMU_OK) return st;
    if ((st = write_reg(imu, IMU_REG_CTRL2_G,  IMU_Ctrl2GValue(odr, gfs)))       != IMU_OK) return st;

    imu->odr      = odr;
    imu->accel_fs = afs;
    imu->gyro_fs  = gfs;
    return IMU_OK;
}

IMU_Status IMU_ReadSample(IMU *imu, IMU_Sample *out)
{
    if (imu == NULL || out == NULL) return IMU_ERR_BAD_ARG;
    uint8_t buf[IMU_BURST_LEN];
    IMU_Status st = read_regs(imu, IMU_REG_OUT_TEMP_L, buf, IMU_BURST_LEN);
    if (st != IMU_OK) return st;
    return IMU_ParseBurst(buf, sizeof buf, imu->accel_fs, imu->gyro_fs, out);
}