/**
 * @file app_io.c
 * @brief 10-channel pneumatic output mapping (CH1..CH5, OUT1..OUT2) with interlock & pulses.
 */

#include "app_io.h"

#include "stm32g0xx_hal.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} io_pin_map_t;

static const io_pin_map_t k_out_pins[AIRCTRL_TOTAL_OUTS] = {
    {GPIOB, GPIO_PIN_9},  /* bit 0: CH1.OUT1 (J1  Pin3) */
    {GPIOB, GPIO_PIN_8},  /* bit 1: CH1.OUT2 (J1  Pin2) */
    {GPIOD, GPIO_PIN_0},  /* bit 2: CH2.OUT1 (J8  Pin3) */
    {GPIOD, GPIO_PIN_1},  /* bit 3: CH2.OUT2 (J8  Pin2) */
    {GPIOB, GPIO_PIN_14}, /* bit 4: CH3.OUT1 (J10 Pin3) */
    {GPIOB, GPIO_PIN_13}, /* bit 5: CH3.OUT2 (J10 Pin2) */
    {GPIOC, GPIO_PIN_7},  /* bit 6: CH4.OUT1 (J11 Pin3) */
    {GPIOC, GPIO_PIN_6},  /* bit 7: CH4.OUT2 (J11 Pin2) */
    {GPIOB, GPIO_PIN_12}, /* bit 8: CH5.OUT1 (J12 Pin3) */
    {GPIOB, GPIO_PIN_11}  /* bit 9: CH5.OUT2 (J12 Pin2) */
};

static uint16_t g_out_mask = 0U;
static uint16_t g_pulse_ms[AIRCTRL_TOTAL_OUTS];
static bool g_interlock_clipped = false;

static void write_hardware_outputs(uint16_t new_mask) {
    new_mask &= AIRCTRL_ALL_OUT_MASK;
    for (uint8_t i = 0U; i < AIRCTRL_TOTAL_OUTS; ++i) {
        GPIO_PinState st = ((new_mask & (1U << i)) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
        HAL_GPIO_WritePin(k_out_pins[i].port, k_out_pins[i].pin, st);
    }
    g_out_mask = new_mask;
}

static uint16_t resolve_interlock(uint16_t desired, uint16_t prev, uint8_t interlock_mask) {
    desired &= AIRCTRL_ALL_OUT_MASK;
    for (uint8_t ch = 0U; ch < AIRCTRL_CH_COUNT; ++ch) {
        if ((interlock_mask & (1U << ch)) == 0U) {
            continue;
        }
        uint16_t b0 = (uint16_t)(1U << (ch * 2U));
        uint16_t b1 = (uint16_t)(1U << (ch * 2U + 1U));
        uint16_t pair = (uint16_t)(b0 | b1);

        if ((desired & pair) == pair) {
            g_interlock_clipped = true;
            if (((prev & b0) != 0U) && ((prev & b1) == 0U)) {
                desired &= (uint16_t)~b0;
            } else if (((prev & b1) != 0U) && ((prev & b0) == 0U)) {
                desired &= (uint16_t)~b1;
            } else {
                desired &= (uint16_t)~pair;
            }
        }
    }
    return desired;
}

static void cancel_pulses_on_off_bits(uint16_t off_mask) {
    for (uint8_t i = 0U; i < AIRCTRL_TOTAL_OUTS; ++i) {
        if ((off_mask & (1U << i)) != 0U) {
            g_pulse_ms[i] = 0U;
        }
    }
}

void app_io_init(void) {
    for (uint8_t i = 0U; i < AIRCTRL_TOTAL_OUTS; ++i) {
        g_pulse_ms[i] = 0U;
    }
    g_interlock_clipped = false;
    write_hardware_outputs(0U);
}

void app_io_set_outputs(uint16_t mask, uint16_t value, uint8_t interlock_mask) {
    mask &= AIRCTRL_ALL_OUT_MASK;
    uint16_t prev = g_out_mask;
    uint16_t desired = (uint16_t)((prev & (uint16_t)~mask) | (value & mask));

    desired = resolve_interlock(desired, prev, interlock_mask);
    cancel_pulses_on_off_bits((uint16_t)(mask | (prev & (uint16_t)~desired)));
    write_hardware_outputs(desired);
}

void app_io_toggle_outputs(uint16_t mask, uint8_t interlock_mask) {
    mask &= AIRCTRL_ALL_OUT_MASK;
    uint16_t prev = g_out_mask;
    uint16_t desired = (uint16_t)(prev ^ mask);

    desired = resolve_interlock(desired, prev, interlock_mask);
    cancel_pulses_on_off_bits((uint16_t)(mask | (prev & (uint16_t)~desired)));
    write_hardware_outputs(desired);
}

void app_io_pulse_outputs(uint16_t mask, uint16_t duration_ms, uint8_t interlock_mask) {
    mask &= AIRCTRL_ALL_OUT_MASK;
    uint16_t prev = g_out_mask;

    if (duration_ms == 0U) {
        cancel_pulses_on_off_bits(mask);
        write_hardware_outputs((uint16_t)(prev & (uint16_t)~mask));
        return;
    }

    uint16_t desired = resolve_interlock((uint16_t)(prev | mask), prev, interlock_mask);
    cancel_pulses_on_off_bits((uint16_t)(prev & (uint16_t)~desired));

    for (uint8_t i = 0U; i < AIRCTRL_TOTAL_OUTS; ++i) {
        uint16_t bit = (uint16_t)(1U << i);
        if ((desired & mask & bit) != 0U) {
            g_pulse_ms[i] = duration_ms;
        }
    }
    write_hardware_outputs(desired);
}

void app_io_all_off(void) {
    cancel_pulses_on_off_bits(AIRCTRL_ALL_OUT_MASK);
    write_hardware_outputs(0U);
}

void app_io_apply_failsafe(uint16_t failsafe_mask, uint8_t interlock_mask) {
    cancel_pulses_on_off_bits(AIRCTRL_ALL_OUT_MASK);
    uint16_t safe = resolve_interlock(failsafe_mask, 0U, interlock_mask);
    write_hardware_outputs(safe);
}

void app_io_tick_1ms(uint32_t elapsed_ms) {
    if (elapsed_ms == 0U) {
        return;
    }

    uint16_t next = g_out_mask;
    for (uint8_t i = 0U; i < AIRCTRL_TOTAL_OUTS; ++i) {
        if (g_pulse_ms[i] > 0U) {
            if (elapsed_ms >= g_pulse_ms[i]) {
                g_pulse_ms[i] = 0U;
                next &= (uint16_t)~(1U << i);
            } else {
                g_pulse_ms[i] = (uint16_t)(g_pulse_ms[i] - elapsed_ms);
            }
        }
    }

    if (next != g_out_mask) {
        write_hardware_outputs(next);
    }
}

uint16_t app_io_get_outputs(void) {
    return g_out_mask;
}

uint16_t app_io_get_pulse_mask(void) {
    uint16_t m = 0U;
    for (uint8_t i = 0U; i < AIRCTRL_TOTAL_OUTS; ++i) {
        if (g_pulse_ms[i] > 0U) {
            m |= (uint16_t)(1U << i);
        }
    }
    return m;
}

bool app_io_is_interlock_clipped(void) {
    return g_interlock_clipped;
}

void app_io_clear_interlock_clipped(void) {
    g_interlock_clipped = false;
}
