/*
 * acq_timebase.c
 *
 * Register-level TIM3 + GPIOB setup, STM32F401RE.
 * No HAL calls. Register names and offsets from RM0368.
 *
 * Base addresses (RM0368 section 2.3, memory map):
 *   RCC    0x40023800
 *   GPIOB  0x40020400
 *   TIM3   0x40000400
 */

#include "acq_timebase.h"

/* ---- minimal register definitions ------------------------------- */

#define RCC_BASE        0x40023800UL
#define GPIOB_BASE      0x40020400UL
#define TIM3_BASE       0x40000400UL

#define RCC_AHB1ENR     (*(volatile uint32_t *)(RCC_BASE + 0x30UL))
#define RCC_APB1ENR     (*(volatile uint32_t *)(RCC_BASE + 0x40UL))

#define GPIOB_MODER     (*(volatile uint32_t *)(GPIOB_BASE + 0x00UL))
#define GPIOB_OTYPER    (*(volatile uint32_t *)(GPIOB_BASE + 0x04UL))
#define GPIOB_OSPEEDR   (*(volatile uint32_t *)(GPIOB_BASE + 0x08UL))
#define GPIOB_PUPDR     (*(volatile uint32_t *)(GPIOB_BASE + 0x0CUL))

#define TIM3_CR1        (*(volatile uint32_t *)(TIM3_BASE + 0x00UL))
#define TIM3_DIER       (*(volatile uint32_t *)(TIM3_BASE + 0x0CUL))
#define TIM3_SR         (*(volatile uint32_t *)(TIM3_BASE + 0x10UL))
#define TIM3_EGR        (*(volatile uint32_t *)(TIM3_BASE + 0x14UL))
#define TIM3_CNT        (*(volatile uint32_t *)(TIM3_BASE + 0x24UL))
#define TIM3_PSC        (*(volatile uint32_t *)(TIM3_BASE + 0x28UL))
#define TIM3_ARR        (*(volatile uint32_t *)(TIM3_BASE + 0x2CUL))

#define RCC_AHB1ENR_GPIOBEN   (1UL << 1)
#define RCC_APB1ENR_TIM3EN    (1UL << 1)

#define TIM_CR1_CEN           (1UL << 0)
#define TIM_CR1_URS           (1UL << 2)   /* only overflow raises UIF */
#define TIM_CR1_ARPE          (1UL << 7)   /* ARR is buffered          */
#define TIM_DIER_UIE          (1UL << 0)
#define TIM_SR_UIF            (1UL << 0)
#define TIM_EGR_UG            (1UL << 0)

/* Cortex-M4 NVIC. TIM3 global interrupt is IRQn 29 (RM0368 Table 38). */
#define NVIC_ISER0      (*(volatile uint32_t *)0xE000E100UL)
#define NVIC_IPR        ((volatile uint8_t  *)0xE000E400UL)
#define TIM3_IRQn       29U

/*
 * Interrupt priority.
 *
 * This matters and it is easy to get wrong with FreeRTOS. The ISR
 * calls a FreeRTOS "FromISR" API, so its priority number must be
 * numerically >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY,
 * i.e. a LOWER logical priority. That config value is 5 in this
 * project, and configPRIO_BITS is 4, so the priority field is the
 * top 4 bits of the 8-bit register: value << 4.
 *
 * Using 6 here keeps it safely below the syscall ceiling.
 */
#define TIM3_IRQ_PRIO   6U

void acq_timebase_init(void)
{
    /* ---- GPIOB clock, then PB0 as push-pull output --------------- */
    RCC_AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC_AHB1ENR;                 /* read back: let the clock settle */

    GPIOB_MODER   &= ~(3UL << (ACQ_DBG_PIN * 2U));   /* clear mode bits   */
    GPIOB_MODER   |=  (1UL << (ACQ_DBG_PIN * 2U));   /* 01 = output       */
    GPIOB_OTYPER  &= ~(1UL << ACQ_DBG_PIN);          /* 0  = push-pull    */
    GPIOB_OSPEEDR |=  (3UL << (ACQ_DBG_PIN * 2U));   /* 11 = very high    */
    GPIOB_PUPDR   &= ~(3UL << (ACQ_DBG_PIN * 2U));   /* 00 = no pull      */

    acq_dbg_clear();

    /* ---- TIM3 clock and timebase --------------------------------- */
    RCC_APB1ENR |= RCC_APB1ENR_TIM3EN;
    (void)RCC_APB1ENR;

    TIM3_CR1 = 0UL;                    /* counter off while configuring  */
    TIM3_PSC = ACQ_TIM_PSC;
    TIM3_ARR = ACQ_TIM_ARR;
    TIM3_CNT = 0UL;

    TIM3_CR1 |= TIM_CR1_ARPE | TIM_CR1_URS;

    /* Force a load of PSC/ARR from their shadow registers, then clear
     * the update flag that generating it just set. Without the clear
     * you take a spurious interrupt the moment UIE is enabled. */
    TIM3_EGR  = TIM_EGR_UG;
    TIM3_SR  &= ~TIM_SR_UIF;

    TIM3_DIER |= TIM_DIER_UIE;

    /* ---- NVIC ----------------------------------------------------- */
    NVIC_IPR[TIM3_IRQn] = (uint8_t)(TIM3_IRQ_PRIO << 4U);  /* 4 prio bits */
    NVIC_ISER0 = (1UL << TIM3_IRQn);                       /* IRQn 29 < 32 */
}

void acq_timebase_start(void)
{
    TIM3_CNT  = 0UL;
    TIM3_SR  &= ~TIM_SR_UIF;
    TIM3_CR1 |= TIM_CR1_CEN;
}

void acq_timebase_stop(void)
{
    TIM3_CR1 &= ~TIM_CR1_CEN;
}
