/**
 * @file app_ui.c
 * @brief Non-blocking LED indicator and SW3 button state machine.
 */

#include "app_ui.h"

#include "app_config.h"
#include "main.h"

#define SW3_GPIO_Port            GPIOA
#define SW3_Pin                  GPIO_PIN_4

#define UI_DEBOUNCE_MS           25U
#define UI_LONG_PRESS_ENTER_MS   3000U
#define UI_LONG_PRESS_SAVE_MS    2000U
#define UI_EDIT_IDLE_TIMEOUT_MS  15000U
#define UI_LOCAL_ID_MAX          AIRCTRL_ADDR_MAX
#define UI_DEFAULT_CLAIM_EXIT_S  30U

typedef enum {
    UI_MODE_NORMAL = 0,
    UI_MODE_CLAIM_WAIT,
    UI_MODE_CLAIM_PENDING,
    UI_MODE_LOCAL_ID_EDIT
} ui_mode_t;

static ui_mode_t g_mode = UI_MODE_NORMAL;
static uint8_t   g_edit_id = 1U;
static uint32_t  g_edit_idle_ms = 0U;
static uint32_t  g_claim_remain_ms = 0U;

static uint16_t  g_identify_ms = 0U;
static uint16_t  g_confirm_ms = 0U;
static uint32_t  g_led_phase_ms = 0U;

/* Button debounce & hold tracking */
static bool     g_btn_raw_prev = false;
static bool     g_btn_stable = false;
static uint16_t g_btn_debounce_ms = 0U;
static uint32_t g_btn_hold_ms = 0U;
static bool     g_btn_hold_handled = false;

static void led_write(bool on) {
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static bool read_sw3_pressed(void) {
    /* SW3 has external 10k pull-up R6; pressed pulls PA4 LOW */
    return (HAL_GPIO_ReadPin(SW3_GPIO_Port, SW3_Pin) == GPIO_PIN_RESET);
}

static void enter_local_edit(void) {
    uint8_t cur = app_config_get()->node_id;
    g_edit_id = ((cur >= 1U) && (cur <= UI_LOCAL_ID_MAX)) ? cur : 1U;
    g_mode = UI_MODE_LOCAL_ID_EDIT;
    g_edit_idle_ms = 0U;
    g_led_phase_ms = 0U;
}

static void handle_button(uint32_t elapsed_ms) {
    bool raw = read_sw3_pressed();
    if (raw != g_btn_raw_prev) {
        g_btn_raw_prev = raw;
        g_btn_debounce_ms = 0U;
    } else if (g_btn_debounce_ms < UI_DEBOUNCE_MS) {
        g_btn_debounce_ms = (uint16_t)(g_btn_debounce_ms + elapsed_ms);
    }

    bool prev_stable = g_btn_stable;
    if (g_btn_debounce_ms >= UI_DEBOUNCE_MS) {
        g_btn_stable = raw;
    }

    /* Rising edge (button pressed) */
    if (!prev_stable && g_btn_stable) {
        g_btn_hold_ms = 0U;
        g_btn_hold_handled = false;
    }

    /* Held down */
    if (g_btn_stable) {
        g_btn_hold_ms += elapsed_ms;

        if ((g_mode == UI_MODE_NORMAL) &&
            !g_btn_hold_handled &&
            (g_btn_hold_ms >= UI_LONG_PRESS_ENTER_MS)) {
            g_btn_hold_handled = true;
            enter_local_edit();
        } else if ((g_mode == UI_MODE_LOCAL_ID_EDIT) &&
                   !g_btn_hold_handled &&
                   (g_btn_hold_ms >= UI_LONG_PRESS_SAVE_MS)) {
            g_btn_hold_handled = true;
            (void)app_config_set_node_id(g_edit_id, true);
            g_mode = UI_MODE_NORMAL;
            g_confirm_ms = 1500U;
            g_led_phase_ms = 0U;
        }
    }

    /* Falling edge (button released) */
    if (prev_stable && !g_btn_stable) {
        if (!g_btn_hold_handled) {
            if (g_mode == UI_MODE_CLAIM_WAIT) {
                g_mode = UI_MODE_CLAIM_PENDING;
                g_led_phase_ms = 0U;
            } else if (g_mode == UI_MODE_LOCAL_ID_EDIT) {
                g_edit_id = (g_edit_id >= UI_LOCAL_ID_MAX) ? 1U : (uint8_t)(g_edit_id + 1U);
                g_edit_idle_ms = 0U;
                g_led_phase_ms = 0U;
            }
            /* Short press in UI_MODE_NORMAL is intentionally ignored */
        }
        g_btn_hold_ms = 0U;
        g_btn_hold_handled = false;
    }
}

static bool blink_count_pattern(uint32_t phase_ms, uint8_t count,
                                uint32_t on_ms, uint32_t period_ms,
                                uint32_t pause_ms) {
    uint32_t burst_ms = (uint32_t)count * period_ms;
    uint32_t cycle_ms = burst_ms + pause_ms;
    uint32_t t = phase_ms % cycle_ms;
    if (t < burst_ms) {
        return ((t % period_ms) < on_ms);
    }
    return false;
}

static bool compute_led_state(bool comms_timed_out) {
    if (g_confirm_ms > 0U) {
        return true;
    }

    if (g_identify_ms > 0U) {
        return ((g_led_phase_ms % 100U) < 50U);
    }

    if (g_mode == UI_MODE_LOCAL_ID_EDIT) {
        /* Faster burst so edit mode is distinct from normal RUN ID blink */
        return blink_count_pattern(g_led_phase_ms, g_edit_id, 80U, 200U, 500U);
    }

    if (g_mode == UI_MODE_CLAIM_PENDING) {
        return ((g_led_phase_ms % 160U) < 80U);
    }

    if (g_mode == UI_MODE_CLAIM_WAIT) {
        /* Double blink every 1200ms */
        uint32_t t = g_led_phase_ms % 1200U;
        return ((t < 100U) || ((t >= 200U) && (t < 300U)));
    }

    if (comms_timed_out) {
        /* Rapid alarm blink */
        return ((g_led_phase_ms % 200U) < 100U);
    }

    /* Normal RUN (DJI C610/C620 style): blink node_id times (1..8) + pause */
    uint8_t id = app_config_get()->node_id;
    if ((id >= AIRCTRL_ADDR_MIN) && (id <= UI_LOCAL_ID_MAX)) {
        return blink_count_pattern(g_led_phase_ms, id, 100U, 240U, 1000U);
    }
    return ((g_led_phase_ms % 1400U) < 400U);
}

void app_ui_init(void) {
    g_mode = UI_MODE_NORMAL;
    g_edit_id = 1U;
    g_edit_idle_ms = 0U;
    g_claim_remain_ms = 0U;
    g_identify_ms = 0U;
    g_confirm_ms = 0U;
    g_led_phase_ms = 0U;
    g_btn_raw_prev = read_sw3_pressed();
    g_btn_stable = g_btn_raw_prev;
    g_btn_debounce_ms = 0U;
    g_btn_hold_ms = 0U;
    g_btn_hold_handled = false;
    led_write(false);
}

void app_ui_tick_1ms(uint32_t elapsed_ms, bool comms_timed_out) {
    if (elapsed_ms == 0U) {
        return;
    }

    g_led_phase_ms += elapsed_ms;

    if (g_identify_ms > 0U) {
        g_identify_ms = (elapsed_ms >= g_identify_ms) ? 0U : (uint16_t)(g_identify_ms - elapsed_ms);
    }
    if (g_confirm_ms > 0U) {
        g_confirm_ms = (elapsed_ms >= g_confirm_ms) ? 0U : (uint16_t)(g_confirm_ms - elapsed_ms);
    }

    if ((g_mode == UI_MODE_CLAIM_WAIT) || (g_mode == UI_MODE_CLAIM_PENDING)) {
        if (elapsed_ms >= g_claim_remain_ms) {
            g_mode = UI_MODE_NORMAL;
            g_claim_remain_ms = 0U;
        } else {
            g_claim_remain_ms -= elapsed_ms;
        }
    } else if (g_mode == UI_MODE_LOCAL_ID_EDIT) {
        g_edit_idle_ms += elapsed_ms;
        if (g_edit_idle_ms >= UI_EDIT_IDLE_TIMEOUT_MS) {
            g_mode = UI_MODE_NORMAL;
            g_edit_idle_ms = 0U;
        }
    }

    handle_button(elapsed_ms);
    led_write(compute_led_state(comms_timed_out));
}

void app_ui_notify_rx(void) {
    /* Normal RUN keeps clean DJI-style ID blink count without RX flicker */
}

void app_ui_start_identify(uint16_t duration_ms) {
    g_identify_ms = duration_ms;
    g_led_phase_ms = 0U;
}

void app_ui_enter_claim_mode(uint16_t auto_exit_s) {
    uint16_t sec = (auto_exit_s == 0U) ? UI_DEFAULT_CLAIM_EXIT_S : auto_exit_s;
    if (g_mode != UI_MODE_CLAIM_PENDING) {
        g_mode = UI_MODE_CLAIM_WAIT;
    }
    g_claim_remain_ms = (uint32_t)sec * 1000U;
    g_led_phase_ms = 0U;
}

void app_ui_exit_claim_mode(void) {
    if ((g_mode == UI_MODE_CLAIM_WAIT) || (g_mode == UI_MODE_CLAIM_PENDING)) {
        g_mode = UI_MODE_NORMAL;
        g_claim_remain_ms = 0U;
        g_led_phase_ms = 0U;
    }
}

bool app_ui_is_claim_mode(void) {
    return (g_mode == UI_MODE_CLAIM_WAIT) || (g_mode == UI_MODE_CLAIM_PENDING);
}

bool app_ui_is_claim_pending(void) {
    return (g_mode == UI_MODE_CLAIM_PENDING);
}

void app_ui_on_claim_assigned(void) {
    g_mode = UI_MODE_NORMAL;
    g_claim_remain_ms = 0U;
    g_confirm_ms = 1500U;
    g_led_phase_ms = 0U;
}

airctrl_state_t app_ui_get_state(bool comms_timed_out) {
    switch (g_mode) {
        case UI_MODE_CLAIM_WAIT:    return AIRCTRL_STATE_CLAIM_WAIT;
        case UI_MODE_CLAIM_PENDING: return AIRCTRL_STATE_CLAIM_PENDING;
        case UI_MODE_LOCAL_ID_EDIT: return AIRCTRL_STATE_LOCAL_ID_EDIT;
        case UI_MODE_NORMAL:
        default:
            return comms_timed_out ? AIRCTRL_STATE_COMMS_TIMEOUT : AIRCTRL_STATE_RUN;
    }
}
