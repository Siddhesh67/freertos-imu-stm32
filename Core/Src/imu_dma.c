/*
 * imu_dma.c
 *
 * Timer-triggered, DMA-driven MPU6050 acquisition on STM32F401RE.
 *
 * Before: the IMU task called HAL_I2C_Mem_Read() in a loop paced by
 * vTaskDelayUntil(). The task blocked for the whole transfer and the
 * sample instant moved around with scheduling.
 *
 * After: TIM3 fires at a fixed rate. Its ISR kicks off a DMA read of
 * the 14-byte burst. The CPU is not involved in moving the bytes. On
 * transfer-complete the ISR notifies the filter task, which wakes and
 * processes the buffer.
 *
 * Why it is worth doing, beyond the line on a resume:
 *   - Sampling is paced by hardware, so jitter no longer depends on
 *     whether a higher-priority task happened to be running.
 *   - The CPU is free during the ~340 us the transfer occupies.
 *   - Overruns become visible and countable instead of silent.
 *
 * NOTE ON HAL: this file uses HAL_I2C_Mem_Read_DMA. That is a
 * deliberate choice, not an oversight. The register-level work in
 * this project is in acq_timebase.c. Do not describe this file as
 * register-level; describe it as DMA-driven acquisition. Those are
 * different claims and only one of them is true here.
 */

#include "imu_dma.h"
#include "acq_timebase.h"

#include "FreeRTOS.h"
#include "task.h"

extern I2C_HandleTypeDef hi2c1;

/* MPU6050 */
#define MPU6050_ADDR_7B     0x68U
#define MPU6050_ADDR_HAL    (MPU6050_ADDR_7B << 1)   /* HAL wants 8-bit */
#define REG_ACCEL_XOUT_H    0x3BU
#define IMU_BURST_LEN       14U   /* ax,ay,az, temp, gx,gy,gz : 7 * 2 */

/* DMA destination. Must live in memory DMA1 can reach (SRAM1 is fine
 * on F401). Aligned so the compiler cannot place it awkwardly. */
static volatile uint8_t  s_burst[IMU_BURST_LEN] __attribute__((aligned(4)));

/* Snapshot handed to the consumer, written only on a good transfer. */
static imu_sample_t      s_latest;

static TaskHandle_t      s_consumer       = NULL;
static volatile uint32_t s_overruns       = 0U;
static volatile uint32_t s_errors         = 0U;
static volatile uint32_t s_completed      = 0U;
static volatile uint8_t  s_busy           = 0U;

void imu_dma_init(TaskHandle_t consumer)
{
    s_consumer  = consumer;
    s_overruns  = 0U;
    s_errors    = 0U;
    s_completed = 0U;
    s_busy      = 0U;

    acq_timebase_init();
    acq_timebase_start();
}

uint32_t imu_dma_overruns(void)  { return s_overruns;  }
uint32_t imu_dma_errors(void)    { return s_errors;    }
uint32_t imu_dma_completed(void) { return s_completed; }

int imu_dma_get(imu_sample_t *out)
{
    if (out == NULL) {
        return -1;
    }
    /* Short critical section: the ISR writes s_latest. */
    taskENTER_CRITICAL();
    *out = s_latest;
    taskEXIT_CRITICAL();
    return 0;
}

/* ------------------------------------------------------------------
 * TIM3 ISR: start the transfer. Nothing else happens here.
 *
 * If the previous transfer has not finished, we do NOT queue another.
 * We count it and move on. A silently dropped sample is a bug you
 * find six months later; a counter you can print is one you find
 * today. This counter is also the honest way to show the rate is
 * actually sustainable: if s_overruns stays at 0 across a long run,
 * the bus is keeping up.
 * ------------------------------------------------------------------ */
void TIM3_IRQHandler(void)
{
    /* Clear the update flag first so a slow handler cannot re-enter. */
    if ((TIM3_SR_REG & 0x1UL) != 0UL) {
        TIM3_SR_REG &= ~0x1UL;

        acq_dbg_set();     /* rising edge = sample instant. Scope here. */

        if (s_busy) {
            s_overruns++;
            acq_dbg_clear();
            return;
        }

        s_busy = 1U;

        if (HAL_I2C_Mem_Read_DMA(&hi2c1,
                                 MPU6050_ADDR_HAL,
                                 REG_ACCEL_XOUT_H,
                                 I2C_MEMADD_SIZE_8BIT,
                                 (uint8_t *)s_burst,
                                 IMU_BURST_LEN) != HAL_OK) {
            s_busy = 0U;
            s_errors++;
            acq_dbg_clear();
        }
    }
}

/* ------------------------------------------------------------------
 * DMA transfer complete. Reassemble and notify the filter task.
 *
 * Big-endian on the wire: the MPU6050 gives you the high byte first.
 * The cast to int16_t is what makes negative readings come out
 * negative; without it you get 65000-ish values and a filter that
 * looks broken for reasons that have nothing to do with the filter.
 * ------------------------------------------------------------------ */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    BaseType_t higher_woken = pdFALSE;

    if (hi2c->Instance != I2C1) {
        return;
    }

    s_latest.ax = (int16_t)((s_burst[0]  << 8) | s_burst[1]);
    s_latest.ay = (int16_t)((s_burst[2]  << 8) | s_burst[3]);
    s_latest.az = (int16_t)((s_burst[4]  << 8) | s_burst[5]);
    /* s_burst[6..7] is temperature, skipped */
    s_latest.gx = (int16_t)((s_burst[8]  << 8) | s_burst[9]);
    s_latest.gy = (int16_t)((s_burst[10] << 8) | s_burst[11]);
    s_latest.gz = (int16_t)((s_burst[12] << 8) | s_burst[13]);

    s_completed++;
    s_busy = 0U;

    acq_dbg_clear();   /* falling edge = transfer done. Pulse width on
                        * the scope is the real transfer duration.    */

    if (s_consumer != NULL) {
        vTaskNotifyGiveFromISR(s_consumer, &higher_woken);
    }
    portYIELD_FROM_ISR(higher_woken);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance != I2C1) {
        return;
    }
    s_errors++;
    s_busy = 0U;
    acq_dbg_clear();
}
