// SPDX-License-Identifier: MIT
// Copyright (c) 2018-2026 The Pybricks Authors

// Manages power off and reset for STM32 MCUs.

#include <pbdrv/config.h>

#if PBDRV_CONFIG_RESET_STM32

#include STM32_H

#include "reset_stm32.h"

#include <pbdrv/reset.h>
#include <pbdrv/watchdog.h>

#if PBDRV_CONFIG_RESET_STM32_HAS_BLE_BOOTLOADER
// Bootloader reads the value at this RAM address to know if BLE firmware loader
// should run or not.
// NB: this can't be static, otherwise section attribute is ignored.
uint32_t pbdrv_reset_stm32_bootloader_selector __attribute__((section(".magic"), used));
#elif PBDRV_CONFIG_RESET_STM32_HAS_MBOOT_BOOTLOADER
// Survives reset since .bootloader_selector is not zero-initialized by startup.
// Checked by the platform's early init to enter mboot. NB: this can't be
// static, otherwise section attribute is ignored.
uint32_t pbdrv_reset_stm32_bootloader_selector __attribute__((section(".bootloader_selector"), used));
#endif

#define BOOTLOADER_HAS_UPDATE_MODE (PBDRV_CONFIG_RESET_STM32_HAS_BLE_BOOTLOADER || PBDRV_CONFIG_RESET_STM32_HAS_MBOOT_BOOTLOADER)

#define BOOTLOADER_FIRMWARE_UPDATE_MODE 0xAAAAAAAA

#if BOOTLOADER_HAS_UPDATE_MODE
/**
 * Returns true if the bootloader should be entered after reset.
 *
 * Flag is always unset after reading.
 */
bool pbdrv_reset_stm32_is_bootloader_requested(void) {
    if (pbdrv_reset_stm32_bootloader_selector == BOOTLOADER_FIRMWARE_UPDATE_MODE) {
        pbdrv_reset_stm32_bootloader_selector = 0;
        return true;
    }
    return false;
}
#endif // BOOTLOADER_HAS_UPDATE_MODE

#if PBDRV_CONFIG_RESET_STM32_HAS_BLE_BOOTLOADER && (defined(STM32L4) || defined(STM32F0))

#include <pbdrv/motor_driver.h>

#include STM32_HAL_H

// Movable Bricks, an experiment for an attended bench trial (pybricks/support#2847): on the Technic
// and City hubs, a reset into update mode switches the hub off, since the reset releases the
// power-hold pin (PC12 on the Technic hub, PB11 on the City hub) and LEGO's bootloader does not hold
// power at once. This enters the bootloader without a reset, as dlech suggested there: the power-hold
// pin stays driven high throughout. Nothing here is known to work on a hub; the bootloader has no
// public disassembly, so whether it reconfigures the pin, checks the reset flags or needs other
// reset state is what the trial finds out. If it fails, this commit is dropped.

#if PBDRV_CONFIG_BLUETOOTH_STM32_CC2640
// Holds the radio chip in reset (bluetooth_stm32_cc2640.c); the bootloader starts it again itself.
void pbdrv_bluetooth_controller_reset_hard(void);
#endif

#define BOOTLOADER_ADDRESS 0x08000000u

static void __attribute__((noreturn)) pbdrv_reset_stm32_enter_bootloader(void) {
    // Every motor output coasts, while the drivers' code still runs.
    for (uint8_t i = 0; i < PBDRV_CONFIG_MOTOR_DRIVER_NUM_DEV; i++) {
        pbdrv_motor_driver_dev_t *driver;
        if (pbdrv_motor_driver_get_dev(i, &driver) == PBIO_SUCCESS) {
            pbdrv_motor_driver_coast(driver);
        }
    }
    #if PBDRV_CONFIG_BLUETOOTH_STM32_CC2640
    pbdrv_bluetooth_controller_reset_hard();
    #endif

    __disable_irq();

    // The power-hold pin, driven high again in case anything touched it. Its port is never reset
    // below, so it stays an output, high, until the bootloader changes it.
    #if defined(STM32L4)
    GPIOC->BSRR = GPIO_BSRR_BS12;
    #else
    GPIOB->BSRR = GPIO_BSRR_BS_11;
    #endif

    // No interrupt source left: every NVIC line disabled and its pending bit cleared (SysTick after
    // the clock's reset below, which starts it again).
    for (uint32_t i = 0; i < sizeof(NVIC->ICER) / sizeof(NVIC->ICER[0]); i++) {
        NVIC->ICER[i] = 0xFFFFFFFFu;
        NVIC->ICPR[i] = 0xFFFFFFFFu;
    }
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;

    // The bootloader starts from its own reset vector, so give it a reset's state wherever that can
    // be had without a reset: the clock back on the reset oscillator with the PLL off, and every
    // peripheral reset but the GPIO ports (which hold the power) and the flash interface.
    #if defined(STM32L4)
    HAL_RCC_DeInit();
    #else
    // The City image has no HAL RCC (its clock is the bootloader's): HSI on and the system clock, then
    // the PLL and HSE off and the clock configuration at its reset value. Each wait is bounded.
    RCC->CR |= RCC_CR_HSION;
    for (uint32_t n = 0; n < 100000u && !(RCC->CR & RCC_CR_HSIRDY); n++) {
    }
    RCC->CFGR &= ~RCC_CFGR_SW;
    for (uint32_t n = 0; n < 100000u && (RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI; n++) {
    }
    RCC->CR &= ~(RCC_CR_PLLON | RCC_CR_HSEON | RCC_CR_CSSON);
    RCC->CFGR = 0;
    RCC->CFGR2 = 0;
    RCC->CFGR3 = 0;
    RCC->CIR = 0;
    #endif
    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL = 0;
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
    #if defined(STM32L4)
    RCC->AHB1RSTR = RCC_AHB1RSTR_DMA1RST | RCC_AHB1RSTR_DMA2RST | RCC_AHB1RSTR_CRCRST;
    RCC->AHB1RSTR = 0;
    RCC->APB1RSTR1 = 0xFFFFFFFFu;
    RCC->APB1RSTR1 = 0;
    RCC->APB1RSTR2 = 0xFFFFFFFFu;
    RCC->APB1RSTR2 = 0;
    RCC->APB2RSTR = 0xFFFFFFFFu;
    RCC->APB2RSTR = 0;
    // The vector table at the bootloader's.
    SCB->VTOR = BOOTLOADER_ADDRESS;
    #else
    // The F0 has no VTOR: the firmware maps SRAM at 0 for its vectors (MEM_MODE 3). Main flash, the
    // bootloader's, at 0 again; SYSCFG's own reset below does the same.
    SYSCFG->CFGR1 &= ~SYSCFG_CFGR1_MEM_MODE;
    RCC->AHBENR &= ~RCC_AHBENR_DMAEN;
    RCC->APB1RSTR = 0xFFFFFFFFu;
    RCC->APB1RSTR = 0;
    RCC->APB2RSTR = 0xFFFFFFFFu;
    RCC->APB2RSTR = 0;
    #endif
    __DSB();
    __ISB();

    // The update-mode word the bootloader reads, and the watchdog fed once more: it cannot be
    // stopped, so the bootloader has its full 3 s, and one that never feeds it resets the hub then,
    // which releases the power-hold pin: the hub goes off, as it does today.
    pbdrv_reset_stm32_bootloader_selector = BOOTLOADER_FIRMWARE_UPDATE_MODE;
    pbdrv_watchdog_update();

    // No external interrupt line left armed or pending.
    #if defined(STM32L4)
    EXTI->IMR1 = 0;
    EXTI->EMR1 = 0;
    EXTI->PR1 = 0xFFFFFFFFu;
    #else
    EXTI->IMR = 0;
    EXTI->EMR = 0;
    EXTI->PR = 0xFFFFFFFFu;
    #endif

    // The processor as after a reset: privileged, on the main stack, and (on the L4) no floating-point
    // context, which the service's float use leaves set.
    __set_CONTROL(0);
    __ISB();

    uint32_t stack = *(volatile uint32_t *)BOOTLOADER_ADDRESS;
    uint32_t entry = *(volatile uint32_t *)(BOOTLOADER_ADDRESS + 4u);
    // The stack switch and the branch in one: nothing is read from the old stack after it. As after a
    // reset, interrupts are not masked: none is enabled now.
    __asm__ volatile (
        "msr msp, %0\n"
        "cpsie i\n"
        "bx %1\n"
        : : "r" (stack), "r" (entry) : "memory");
    __builtin_unreachable();
}

#endif

static pbdrv_reset_reason_t reset_reason;

#if defined(STM32H5)
#define RESET_STATUS_REG (RCC->RSR)
#define RESET_STATUS_SFTRSTF (RCC_RSR_SFTRSTF)
#define RESET_STATUS_IWDGRSTF (RCC_RSR_IWDGRSTF)
#define RESET_STATUS_RMVF (RCC_RSR_RMVF)
#else
#define RESET_STATUS_REG (RCC->CSR)
#define RESET_STATUS_SFTRSTF (RCC_CSR_SFTRSTF)
#define RESET_STATUS_IWDGRSTF (RCC_CSR_IWDGRSTF)
#define RESET_STATUS_RMVF (RCC_CSR_RMVF)
#endif

void pbdrv_reset_init(void) {
    uint32_t status = RESET_STATUS_REG;
    if (status & RESET_STATUS_SFTRSTF) {
        reset_reason = PBDRV_RESET_REASON_SOFTWARE;
    } else if (status & RESET_STATUS_IWDGRSTF) {
        reset_reason = PBDRV_RESET_REASON_WATCHDOG;
    } else {
        reset_reason = PBDRV_RESET_REASON_NONE;
    }
    // clear flags for next reset
    RESET_STATUS_REG |= RESET_STATUS_RMVF;
}

void pbdrv_reset(pbdrv_reset_action_t action) {
    switch (action) {
        // Some platforms can't reboot in update mode. In those cases it will
        // just shutdown instead so that update mode can be manually activated.
        #if BOOTLOADER_HAS_UPDATE_MODE
        case PBDRV_RESET_ACTION_RESET_IN_UPDATE_MODE:
            #if PBDRV_CONFIG_RESET_STM32_HAS_BLE_BOOTLOADER && (defined(STM32L4) || defined(STM32F0))
            pbdrv_reset_stm32_enter_bootloader();
            #endif
            pbdrv_reset_stm32_bootloader_selector = BOOTLOADER_FIRMWARE_UPDATE_MODE;
            // fallthrough to PBDRV_RESET_ACTION_RESET
            __attribute__((fallthrough));
        #endif // BOOTLOADER_HAS_UPDATE_MODE

        case PBDRV_RESET_ACTION_RESET:
            NVIC_SystemReset(); // does not return

        default:
            break;
    }

    __disable_irq();

    // need to loop because power will stay on as long as button is pressed
    for (;;) {
        // defined in platform/*/platform.c
        pbdrv_reset_power_off();
        pbdrv_watchdog_update();
    }
}

// NB: Individual platforms must override pbdrv_reset_power_off() function in
// platform.c to physically turn off power.
__WEAK void pbdrv_reset_power_off(void) {
}

pbdrv_reset_reason_t pbdrv_reset_get_reason(void) {
    return reset_reason;
}

#endif // PBDRV_CONFIG_RESET_STM32
