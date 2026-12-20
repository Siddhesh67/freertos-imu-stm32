/*
 * acq_timebase.h
 *
 * Register-level TIM3 timebase + GPIO instrumentation pin for the
 * STM32F401RE (Nucleo-F401RE).
 *
 * This file deliberately does NOT use the HAL. Every peripheral
 * register is written directly from the STM32F401 reference manual
 * (RM0368). That is the point of it: it is the part of the project
 * that is genuinely register-level rather than HAL wrappers.
 *
 * What it gives you:
 *   - TIM3 generating a periodic update interrupt at ACQ_RATE_HZ.
 *     This is what paces acquisition instead of vTaskDelayUntil.
 *   - PB0 as a push-pull output you toggle for external measurement.
 *     Put the logic analyzer on PB0. The period you measure there is
 *     the real acquisition rate, and it is the ONLY number you should
 *     ever put on a resume.
 *
 * Clock assumptions (check these against your CubeMX clock config):
 *   SYSCLK   = 84 MHz
 *   APB1 presc = 2  ->  PCLK1 = 42 MHz
 *   Because the APB1 prescaler is not 1, the timer clock is doubled:
 *   TIM3 counter clock source = 84 MHz.
 *   If your clock tree differs, fix TIM_CLK_HZ below or every number
 *   downstream is wrong.
 */

#ifndef ACQ_TIMEBASE_H
#define ACQ_TIMEBASE_H

#include <stdint.h>

/* Timer input clock. See note above. */
#define TIM_CLK_HZ      84000000UL

/* Target acquisition rate.
 *
 * 500 Hz is reachable on this hardware: a 14-byte burst read from the
 * MPU6050 at 400 kHz I2C takes roughly 340 us including addressing,
 * so a 2 ms period leaves the bus about 83% idle. Do not take that
 * arithmetic as the measurement. Measure PB0 and use what you see.
 */
#define ACQ_RATE_HZ     500UL

/* PSC/ARR for the rate above.
 * TIM_CLK / (PSC+1) / (ARR+1) = ACQ_RATE_HZ
 * 84e6 / 84 / 2000 = 500 Hz exactly.
 */
#define ACQ_TIM_PSC     (84UL - 1UL)
#define ACQ_TIM_ARR     ((TIM_CLK_HZ / (ACQ_TIM_PSC + 1UL) / ACQ_RATE_HZ) - 1UL)

/* Instrumentation pin: PB0. Scope/logic analyzer goes here. */
#define ACQ_DBG_PIN     0U

void acq_timebase_init(void);      /* register-level GPIO + TIM3 setup */
void acq_timebase_start(void);     /* enable counter */
void acq_timebase_stop(void);

/* Inline so the toggle costs a couple of instructions, not a call.
 * BSRR is write-only and atomic, so no read-modify-write race with
 * anything else touching port B.
 */
static inline void acq_dbg_set(void)
{
    /* GPIOB_BSRR set bits are [15:0] */
    *(volatile uint32_t *)(0x40020400UL + 0x18UL) = (1UL << ACQ_DBG_PIN);
}

static inline void acq_dbg_clear(void)
{
    /* GPIOB_BSRR reset bits are [31:16] */
    *(volatile uint32_t *)(0x40020400UL + 0x18UL) = (1UL << (ACQ_DBG_PIN + 16U));
}

#endif /* ACQ_TIMEBASE_H */
