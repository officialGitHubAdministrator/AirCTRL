/**
 * @file app_main.c
 * @brief Hardware extras (SW3 PA4, IWDG, UART NVIC) and main scheduler loop.
 */

#include "app_main.h"

#include "app_cli.h"
#include "app_config.h"
#include "app_io.h"
#include "app_rs485.h"
#include "app_ui.h"
#include "stm32g0xx_hal.h"

static uint32_t g_last_tick_ms = 0U;

static void init_sw3_button_gpio(void) {
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_4;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL; /* External 10k pull-up R6 on PCB */
    HAL_GPIO_Init(GPIOA, &gpio);
}

static void init_iwdg_1s(void) {
    /* Freeze IWDG counter while halted in SWD debugger */
    __HAL_RCC_DBGMCU_CLK_ENABLE();
    DBG->APBFZ1 |= DBG_APB_FZ1_DBG_IWDG_STOP;

    /* LSI ~32kHz / 32 = 1kHz; RLR=1000 => ~1.0s timeout */
    IWDG->KR = 0x0000CCCCUL; /* Start IWDG */
    IWDG->KR = 0x00005555UL; /* Enable register write access */
    IWDG->PR = 0x03UL;       /* Prescaler /32 */
    IWDG->RLR = 1000UL;
    while ((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0UL) {
        /* Wait for update */
    }
    IWDG->KR = 0x0000AAAAUL; /* Reload */
}

static void init_uart_irqs(void) {
    HAL_NVIC_SetPriority(USART1_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(USART1_IRQn);

    HAL_NVIC_SetPriority(USART2_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

void app_init(void) {
    init_sw3_button_gpio();
    app_config_init();
    app_io_init();
    app_ui_init();
    app_rs485_init();
    app_cli_init();
    init_uart_irqs();

    g_last_tick_ms = HAL_GetTick();
    init_iwdg_1s();
}

void app_loop(void) {
    IWDG->KR = 0x0000AAAAUL;

    app_rs485_poll();
    app_cli_poll();

    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - g_last_tick_ms;
    if (elapsed > 0U) {
        g_last_tick_ms = now;
        app_io_tick_1ms(elapsed);
        app_rs485_check_timeout();
        app_ui_tick_1ms(elapsed, app_rs485_is_timed_out());
    }
}
