/* =============================================================================
 * app.c
 * Fixture application layer. See app.h for the overview and output format.
 * ============================================================================= */
#include "app.h"

#include "main.h"     /* pin labels: ENC_K_CS_..., ENC_M_Z_Pin, USER_BTN_Pin, ... */
#include "i2c.h"      /* hi2c1    - IMU            */
#include "spi.h"      /* hspi1    - knee encoder   */
#include "tim.h"      /* htim3    - motor encoder, htim6 - 100 Hz sample timer */
#include "usart.h"    /* hlpuart1 - output to the PC */

#include "orbis.h"
#include "amt132.h"
#include "ism330dhcx.h"
#if APP_RUN_IMU_TARGET_TESTS
#include "test_ism330dhcx_target.h"
#endif

#include <stdio.h>

/* ---- Driver instances ------------------------------------------------------------ */
static Orbis   knee;
static Encoder motor;
static IMU     imu;

static uint8_t  knee_ok;    /* init succeeded; skip a sensor that failed at start */
static uint8_t  motor_ok;
static uint8_t  imu_ok;

static uint32_t next_ms;    /* when the next stream line is due */

/* Set by the USER button interrupt, handled in App_Loop (not in the interrupt). */
static volatile uint8_t zero_request;
/* Set by the motor driver's fault pin. Fault detection comes later; for now
 * it is only reported in a comment line. */
static volatile uint8_t motor_fault_seen;

/* ---- printf -> LPUART1 ------------------------------------------------------------ */
int __io_putchar(int ch)
{
    HAL_UART_Transmit(&hlpuart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}

/* ---- Start-up --------------------------------------------------------------------- */
void App_Init(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);   /* print each character right away */
    printf("\r\n# FIXTURE START\r\n");

#if APP_RUN_IMU_TARGET_TESTS
    IMU_RunTargetTests(&hi2c1);
#endif

#if APP_USE_IMU
    IMU_Status is = IMU_Init(&imu, &hi2c1, IMU_I2C_ADDR_SA0_LOW);
    if (is == IMU_OK)
    {
        is = IMU_Configure(&imu, IMU_DEFAULT_ODR, IMU_DEFAULT_ACCEL_FS, IMU_DEFAULT_GYRO_FS);
    }
    imu_ok = (is == IMU_OK);
    printf("# INIT IMU %s (status %d)\r\n", imu_ok ? "OK" : "FAIL", (int)is);
#endif

#if APP_USE_KNEE_ENCODER
    OrbisStatus ks = ORBIS_Init(&knee, &hspi1, ENC_K_CS_GPIO_Port, ENC_K_CS_Pin);
    knee_ok = (ks == ORBIS_OK);
    printf("# INIT ENC_K %s (status %d)\r\n", knee_ok ? "OK" : "FAIL", (int)ks);
#endif

#if APP_USE_MOTOR_ENCODER
    /* Shaft must be still: Encoder_Init waits 250 ms for the encoder start-up.
     * MOTOR_EN starts low (motor off) from MX_GPIO_Init. */
    Encoder_Init(&motor, &htim3, NULL);   /* calls Error_Handler() on a setup error */
    HAL_TIM_Base_Start_IT(&htim6);         /* 100 Hz Encoder_Update, after init */
    motor_ok = 1u;
    printf("# INIT ENC_M OK\r\n");
#endif

    /* Column names, once. The Python logger uses these as CSV headers. */
#if APP_USE_KNEE_ENCODER
    printf("# ENC_K,t_ms,pos_count,angle_mdeg,err,warn,crc_fail,spi_fail,flag_fail\r\n");
#endif
#if APP_USE_MOTOR_ENCODER
    printf("# ENC_M,%s", ENC_CSV_HEADER);   /* header already ends in \r\n */
#endif
#if APP_USE_IMU
    printf("# IMU,t_ms,ax_mg,ay_mg,az_mg,gx_mdps,gy_mdps,gz_mdps,temp_mC,bus_errors\r\n");
#endif
    printf("# STREAM %lu ms. Press USER button (blue) to zero both encoders.\r\n",
           (unsigned long)APP_STREAM_PERIOD_MS);

    next_ms = HAL_GetTick();
}

/* ---- Main loop -------------------------------------------------------------------- */
void App_Loop(void)
{
    uint32_t now = HAL_GetTick();
    if ((int32_t)(now - next_ms) < 0)
    {
        return;                              /* not time yet */
    }

    /* Next line due one period later. If printing ever falls behind (more
     * text than the baud rate allows), skip ahead instead of bursting. */
    next_ms += APP_STREAM_PERIOD_MS;
    if ((int32_t)(now - next_ms) >= 0)
    {
        next_ms = now + APP_STREAM_PERIOD_MS;
    }

    if (zero_request)
    {
        zero_request = 0u;
        if (knee_ok)  ORBIS_SetZero(&knee);
        if (motor_ok) Encoder_Zero(&motor);  /* applied at the next 100 Hz update */
        printf("# ZERO %lu\r\n", (unsigned long)now);
    }

    if (motor_fault_seen)
    {
        motor_fault_seen = 0u;
        printf("# MOTOR_FAULT %lu\r\n", (unsigned long)now);
    }

#if APP_USE_KNEE_ENCODER
    if (knee_ok)
    {
        ORBIS_Read(&knee);   /* a failed read keeps the last good position and counts the failure */
        printf("ENC_K,%lu,%u,%ld,%u,%u,%lu,%lu,%lu\r\n",
               (unsigned long)now,
               (unsigned)knee.last.position,
               (long)ORBIS_AngleMdeg(&knee),
               (unsigned)knee.last.error,
               (unsigned)knee.last.warning,
               (unsigned long)knee.crc_fail,
               (unsigned long)knee.spi_fail,
               (unsigned long)knee.flag_fail);
    }
#endif

#if APP_USE_MOTOR_ENCODER
    if (motor_ok)
    {
        char line[ENC_CSV_LEN];
        Encoder_FormatCSV(&motor, line, sizeof line);
        printf("ENC_M,%s", line);            /* line already ends in \r\n */
    }
#endif

#if APP_USE_IMU
    if (imu_ok)
    {
        static IMU_Sample s;                 /* keeps the last good sample */
        IMU_ReadSample(&imu, &s);            /* failures counted in imu.bus_errors */
        printf("IMU,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu\r\n",
               (unsigned long)now,
               (long)s.accel_mg[0],  (long)s.accel_mg[1],  (long)s.accel_mg[2],
               (long)s.gyro_mdps[0], (long)s.gyro_mdps[1], (long)s.gyro_mdps[2],
               (long)s.temp_mC,
               (unsigned long)imu.bus_errors);
    }
#endif
}

/* ---- HAL callbacks ----------------------------------------------------------------
 * There is only one of each callback for the whole program, so every timer
 * and every EXTI pin is handled here. Add new pins as extra if-blocks. */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        Encoder_Update(&motor);              /* ignored until Encoder_Init has run */
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == ENC_M_Z_Pin)
    {
        Encoder_OnIndex(&motor);             /* ignored until Encoder_Init has run */
    }
    else if (GPIO_Pin == USER_BTN_Pin)
    {
        zero_request = 1u;
    }
    else if (GPIO_Pin == MOTOR_FAULT_Pin)
    {
        motor_fault_seen = 1u;               /* TODO: fault response (later) */
    }
}