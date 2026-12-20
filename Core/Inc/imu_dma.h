/*
 * imu_dma.h
 *
 * Timer-triggered, DMA-driven MPU6050 acquisition.
 */

#ifndef IMU_DMA_H
#define IMU_DMA_H

#include <stdint.h>
#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

/* TIM3_SR, used by the ISR in imu_dma.c. Declared here so that file
 * does not need to re-derive the base address. */
#define TIM3_SR_REG     (*(volatile uint32_t *)(0x40000400UL + 0x10UL))

typedef struct {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
} imu_sample_t;

/* Pass the task that should be woken on each completed transfer.
 * That task must use ulTaskNotifyTake(pdTRUE, portMAX_DELAY). */
void     imu_dma_init(TaskHandle_t consumer);

/* Copy the most recent good sample. Returns 0 on success. */
int      imu_dma_get(imu_sample_t *out);

/* Diagnostics. Print these over UART; they are the evidence that the
 * configured rate is actually being sustained. */
uint32_t imu_dma_overruns(void);   /* timer fired while still busy   */
uint32_t imu_dma_errors(void);     /* I2C/DMA errors                 */
uint32_t imu_dma_completed(void);  /* successful transfers           */

#endif /* IMU_DMA_H */
