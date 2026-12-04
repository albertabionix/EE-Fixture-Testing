/* =============================================================================
 * test_ism330dhcx_target.c
 * IMU (ST ISM330DHCX) - on-target tests (levels 2-3), run on the NUCLEO-G474RE
 * with the IMU wired.
 * =============================================================================
 * Component : IMU, ST ISM330DHCX (Adafruit 4502)        Code: IMU
 * Bus       : I2C1, IMU_I2C1_SCL (PA15, CN7-17) / IMU_I2C1_SDA (PB7, CN7-21), 400 kHz
 * Driver    : ism330dhcx.c / .h
 * Output    : printf -> __io_putchar() in app.c -> LPUART1 -> ST-LINK virtual
 *             COM port, 115200 8N1. serial_logger.py saves [TEST] lines to tests.csv.
 *
 * Called from App_Init() when APP_RUN_IMU_TARGET_TESTS is 1 (app.h).
 * Every address (0x6A, 0x6B) that answers is tested, so one or two IMUs work.
 *
 * File named after the part (register-level tests only fit this chip). Test
 * names use the component code IMU (test doc 0.2).
 *
 * Output format (test doc 0.9):
 *   [TEST] <REQ> <NAME> <measured> <min> <max> <unit> PASS|FAIL
 *   Level 2 tests have no limits yet. They print RECORD instead of PASS/FAIL,
 *   with "-" for min and max.
 *   Lines starting with "  " are detail, not results.
 *
 * Tests in this file:
 *   Name                      Doc    Level  Description
 *   IMU_ID_ADDRESS            4.3.1  3      Lists which addresses answer. Bench version:
 *                                           passes if 1 or 2 IMUs answer. (On the
 *                                           fixture the card wants 0x6A only.)
 *   IMU_ID_WHO_AM_I           4.3.2  3      WHO_AM_I (0x0F) reads 0x6B.
 *   IMU_CONFIG_READBACK       4.3.3  3      CTRL1_XL, CTRL2_G, CTRL3_C read back exactly
 *                                           what IMU_Configure wrote.
 *   IMU_TIME_READ_DURATION    4.2.4  2      Time for one 14-byte burst read (us).
 *   IMU_DATA_GRAVITY_AT_REST  4.3.6  3      At rest, total acceleration is about 1 g.
 *                                           Provisional limit 900..1100 mg; the card
 *                                           limit 915..1085 mg moves in with test_limits.h.
 *   IMU_DATA_ACCEL_NOISE      4.2.2  2      Spread (std dev) of each accel axis at rest.
 *   IMU_DATA_GYRO_BIAS        4.2.1  2      Average of each gyro axis at rest.
 *   IMU_DATA_TEMP_READING     4.2.5  2      IMU temperature during the bias reading.
 *
 * Keep the IMU flat and still while this runs (about 2 s per IMU).
 * ============================================================================= */
#include "test_ism330dhcx_target.h"
#include "ism330dhcx.h"
#include <stdio.h>

#define NOISE_SAMPLES   500u

static int n_tests, n_failed;

/* ---- helpers --------------------------------------------------------------- */

static void report(const char *name, long measured, long min, long max, const char *unit)
{
    int pass = (measured >= min && measured <= max);
    n_tests++;
    if (!pass) n_failed++;
    printf("[TEST] TBD %s %ld %ld %ld %s %s\r\n", name, measured, min, max, unit, pass ? "PASS" : "FAIL");
}

static void record(const char *name, long measured, const char *unit)
{
    printf("[TEST] TBD %s %ld - - %s RECORD\r\n", name, measured, unit);
}

static uint32_t isqrt64(uint64_t v)
{
    uint64_t r = 0, bit = (uint64_t)1 << 62;
    while (bit > v) bit >>= 2;
    while (bit) {
        if (v >= r + bit) { v -= r + bit; r = (r >> 1) + bit; }
        else              { r >>= 1; }
        bit >>= 2;
    }
    return (uint32_t)r;
}

static void cycle_counter_start(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t cycles_to_us(uint32_t cycles) { return cycles / (SystemCoreClock / 1000000u); }

/* Wait for new accel data (STATUS bit 0), up to ~20 ms. */
static int wait_accel_ready(IMU *imu)
{
    for (int i = 0; i < 20; i++) {
        uint8_t st = 0;
        if (HAL_I2C_Mem_Read(imu->hi2c, (uint16_t)(imu->addr7 << 1), IMU_REG_STATUS,
                             I2C_MEMADD_SIZE_8BIT, &st, 1, IMU_I2C_TIMEOUT_MS) == HAL_OK && (st & 0x01u))
            return 1;
        HAL_Delay(1);
    }
    return 0;
}

/* ---- tests for one IMU ------------------------------------------------------ */

static void test_one_imu(I2C_HandleTypeDef *hi2c, uint8_t addr7)
{
    IMU imu;
    printf("\r\n  ---- IMU at 0x%02X ----\r\n", addr7);

    /* IMU_ID_WHO_AM_I (4.3.2) */
    IMU_Status st = IMU_Init(&imu, hi2c, addr7);
    printf("  IMU_Init -> status %d, WHO_AM_I 0x%02X\r\n", (int)st, imu.who_am_i);
    report("IMU_ID_WHO_AM_I", imu.who_am_i, 0x6B, 0x6B, "count");
    if (st != IMU_OK) { printf("  skipping the rest for this address\r\n"); return; }

    /* IMU_CONFIG_READBACK (4.3.3) */
    st = IMU_Configure(&imu, IMU_DEFAULT_ODR, IMU_DEFAULT_ACCEL_FS, IMU_DEFAULT_GYRO_FS);
    uint8_t want[3] = { IMU_Ctrl1XlValue(IMU_DEFAULT_ODR, IMU_DEFAULT_ACCEL_FS),
                        IMU_Ctrl2GValue(IMU_DEFAULT_ODR, IMU_DEFAULT_GYRO_FS),
                        (uint8_t)(IMU_CTRL3_BDU | IMU_CTRL3_IF_INC) };
    uint8_t got[3] = { 0, 0, 0 };
    HAL_I2C_Mem_Read(hi2c, (uint16_t)(addr7 << 1), IMU_REG_CTRL1_XL, I2C_MEMADD_SIZE_8BIT,
                     got, 3, IMU_I2C_TIMEOUT_MS);
    int ok = 0;
    const char *names[3] = { "CTRL1_XL", "CTRL2_G ", "CTRL3_C " };
    for (int i = 0; i < 3; i++) {
        printf("  case %s wrote 0x%02X read 0x%02X %s\r\n", names[i], want[i], got[i],
               want[i] == got[i] ? "ok" : "WRONG");
        ok += (want[i] == got[i]);
    }
    printf("  IMU_Configure -> status %d\r\n", (int)st);
    report("IMU_CONFIG_READBACK", ok, 3, 3, "count");
    if (st != IMU_OK) { printf("  skipping data tests for this address\r\n"); return; }

    HAL_Delay(100);   /* let the filters settle after power-up */

    /* IMU_TIME_READ_DURATION (4.2.4) */
    IMU_Sample s;
    uint32_t t0 = DWT->CYCCNT;
    st = IMU_ReadSample(&imu, &s);
    uint32_t us = cycles_to_us(DWT->CYCCNT - t0);
    printf("  IMU_ReadSample -> status %d\r\n", (int)st);
    record("IMU_TIME_READ_DURATION", (long)us, "us");

    /* Collect samples at rest for the data tests */
    int64_t sum_a[3] = {0}, sq_a[3] = {0}, sum_g[3] = {0};
    uint32_t n = 0, misses = 0, errs_before = imu.bus_errors;
    for (uint32_t k = 0; k < NOISE_SAMPLES; k++) {
        if (!wait_accel_ready(&imu)) { misses++; continue; }
        if (IMU_ReadSample(&imu, &s) != IMU_OK) continue;
        for (int i = 0; i < 3; i++) {
            sum_a[i] += s.accel_mg[i];
            sq_a[i]  += (int64_t)s.accel_mg[i] * s.accel_mg[i];
            sum_g[i] += s.gyro_mdps[i];
        }
        n++;
    }
    printf("  %lu samples, %lu data-ready timeouts, %lu bus errors, temp %ld mC\r\n",
           (unsigned long)n, (unsigned long)misses,
           (unsigned long)(imu.bus_errors - errs_before), (long)s.temp_mC);
    if (n == 0) { report("IMU_DATA_GRAVITY_AT_REST", 0, 900, 1100, "mg"); return; }

    /* IMU_DATA_GRAVITY_AT_REST (4.3.6): magnitude of the average accel vector */
    int64_t mean_a[3];
    for (int i = 0; i < 3; i++) mean_a[i] = sum_a[i] / (int64_t)n;
    printf("  mean accel X %ld  Y %ld  Z %ld mg\r\n", (long)mean_a[0], (long)mean_a[1], (long)mean_a[2]);
    uint32_t mag = isqrt64((uint64_t)(mean_a[0] * mean_a[0] + mean_a[1] * mean_a[1] + mean_a[2] * mean_a[2]));
    report("IMU_DATA_GRAVITY_AT_REST", (long)mag, 900, 1100, "mg");

    /* IMU_DATA_ACCEL_NOISE (4.2.2): std dev per axis */
    const char axis[3] = { 'X', 'Y', 'Z' };
    for (int i = 0; i < 3; i++) {
        int64_t nn  = (int64_t)n;
        int64_t var = (nn * sq_a[i] - sum_a[i] * sum_a[i]) / (nn * nn);
        if (var < 0) var = 0;
        printf("  accel %c std dev:\r\n", axis[i]);
        record("IMU_DATA_ACCEL_NOISE", (long)isqrt64((uint64_t)var), "mg");
    }

    /* IMU_DATA_GYRO_BIAS (4.2.1): average per axis */
    for (int i = 0; i < 3; i++) {
        printf("  gyro %c average:\r\n", axis[i]);
        record("IMU_DATA_GYRO_BIAS", (long)(sum_g[i] / (int64_t)n), "mdps");
    }

    /* IMU_DATA_TEMP_READING (4.2.5): temperature at the time of the bias reading */
    record("IMU_DATA_TEMP_READING", (long)s.temp_mC, "mC");
}

/* ---- entry point ------------------------------------------------------------- */

void IMU_RunTargetTests(I2C_HandleTypeDef *hi2c)
{
    setvbuf(stdout, NULL, _IONBF, 0);   /* print each character straight away */
    cycle_counter_start();
    n_tests = 0;
    n_failed = 0;

    printf("\r\nIMU on-target tests | ISM330DHCX | I2C1 | SYSCLK %lu Hz\r\n",
           (unsigned long)SystemCoreClock);

    /* IMU_ID_ADDRESS (4.3.1): which addresses answer at all */
    const uint8_t addrs[2] = { IMU_I2C_ADDR_SA0_LOW, IMU_I2C_ADDR_SA0_HIGH };
    int found[2] = { 0, 0 }, n_found = 0;
    for (int i = 0; i < 2; i++) {
        found[i] = (HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(addrs[i] << 1), 3, IMU_I2C_TIMEOUT_MS) == HAL_OK);
        printf("  case address 0x%02X %s\r\n", addrs[i], found[i] ? "answers" : "no answer");
        n_found += found[i];
    }
    report("IMU_ID_ADDRESS", n_found, 1, 2, "count");

    for (int i = 0; i < 2; i++)
        if (found[i]) test_one_imu(hi2c, addrs[i]);

    printf("\r\n[SUMMARY] %d/%d passed\r\n[DONE]\r\n", n_tests - n_failed, n_tests);
}