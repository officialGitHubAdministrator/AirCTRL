/**
 * @file app_rs485.c
 * @brief Interrupt-driven RS485 slave with auto error recovery and UID provisioning.
 */

#include "app_rs485.h"

#include <string.h>

#include "app_config.h"
#include "app_io.h"
#include "app_ui.h"
#include "usart.h"

#define RS485_RX_RING_SIZE 256U /* power of 2 */
#define RS485_RX_RING_MASK (RS485_RX_RING_SIZE - 1U)

static volatile uint8_t  g_rx_ring[RS485_RX_RING_SIZE];
static volatile uint16_t g_rx_head = 0U;
static volatile uint16_t g_rx_tail = 0U;
static volatile uint16_t g_uart_err_cnt = 0U;
static volatile bool     g_uart_err_seen = false;

static airctrl_parser_t g_parser;
static uint32_t g_last_valid_rx_ms = 0U;
static bool     g_comms_timed_out = false;
static bool     g_was_timeout = false;
static uint16_t g_timeout_cnt = 0U;

/* Non-blocking delayed TX (used for slotted UID scan & jittered claim report) */
static bool     g_delayed_tx_pending = false;
static uint32_t g_delayed_tx_due_ms = 0U;
static uint8_t  g_delayed_tx_buf[AIRCTRL_MAX_FRAME_LEN];
static size_t   g_delayed_tx_len = 0U;

static void delay_us_systick(uint32_t us) {
    uint32_t ticks_needed = us * (SystemCoreClock / 1000000UL);
    uint32_t reload = SysTick->LOAD + 1UL;
    uint32_t prev = SysTick->VAL;
    uint32_t elapsed = 0UL;

    while (elapsed < ticks_needed) {
        uint32_t cur = SysTick->VAL;
        if (cur <= prev) {
            elapsed += (prev - cur);
        } else {
            elapsed += (prev + (reload - cur));
        }
        prev = cur;
    }
}

static void rs485_send_now(const uint8_t *buf, size_t len) {
    if ((buf == NULL) || (len == 0U)) {
        return;
    }
    /* Brief turnaround margin so master finishes releasing its DE pin */
    delay_us_systick(80U);
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)len, 25U);
}

static void rs485_schedule_tx(const uint8_t *buf, size_t len, uint32_t delay_ms) {
    if ((buf == NULL) || (len == 0U) || (len > sizeof(g_delayed_tx_buf))) {
        return;
    }
    if (delay_ms == 0U) {
        rs485_send_now(buf, len);
        return;
    }
    memcpy(g_delayed_tx_buf, buf, len);
    g_delayed_tx_len = len;
    g_delayed_tx_due_ms = HAL_GetTick() + delay_ms;
    g_delayed_tx_pending = true;
}

static uint16_t collect_fault_flags(void) {
    uint16_t f = 0U;
    if (g_comms_timed_out) {
        f |= AIRCTRL_FAULT_COMMS_TIMEOUT;
    }
    if (g_was_timeout) {
        f |= AIRCTRL_FAULT_WAS_TIMEOUT;
    }
    if (g_uart_err_seen || (g_parser.crc_err_count > 0U)) {
        f |= AIRCTRL_FAULT_UART_ERR;
    }
    if (app_io_is_interlock_clipped()) {
        f |= AIRCTRL_FAULT_INTERLOCK_CLIPPED;
    }
    if (app_config_has_flash_err()) {
        f |= AIRCTRL_FAULT_FLASH_ERR;
    }
    return f;
}

void app_rs485_fill_status(airctrl_status_t *st) {
    if (st == NULL) {
        return;
    }
    st->node_id = app_config_get()->node_id;
    st->state = (uint8_t)app_ui_get_state(g_comms_timed_out);
    st->actual_out_mask = app_io_get_outputs();
    st->pulse_active_mask = app_io_get_pulse_mask();
    st->fault_flags = collect_fault_flags();

    uint32_t total_err = (uint32_t)g_uart_err_cnt + g_parser.crc_err_count;
    st->rx_err_cnt = (total_err > 0xFFFFUL) ? 0xFFFFU : (uint16_t)total_err;
    st->timeout_cnt = g_timeout_cnt;
    st->uptime_ms = HAL_GetTick();
}

static void send_status_resp(uint8_t cmd) {
    airctrl_status_t st;
    app_rs485_fill_status(&st);

    uint8_t payload[AIRCTRL_STATUS_WIRE_LEN];
    airctrl_pack_status(payload, &st);

    uint8_t tx[AIRCTRL_MAX_FRAME_LEN];
    size_t n = airctrl_frame_encode(tx, sizeof(tx), AIRCTRL_FLAG_RESPONSE,
                                    st.node_id, cmd, payload, sizeof(payload));
    rs485_send_now(tx, n);
}

static void send_error_resp(uint8_t cmd, airctrl_err_t err) {
    uint8_t payload[AIRCTRL_ERR_RESP_WIRE_LEN] = {cmd, (uint8_t)err};
    uint8_t tx[AIRCTRL_MAX_FRAME_LEN];
    size_t n = airctrl_frame_encode(tx, sizeof(tx), AIRCTRL_FLAG_RESPONSE,
                                    app_config_get()->node_id,
                                    (uint8_t)(cmd | AIRCTRL_CMD_ERR_FLAG),
                                    payload, sizeof(payload));
    rs485_send_now(tx, n);
}

static void send_info_resp(void) {
    const app_config_t *cfg = app_config_get();
    airctrl_info_t info = {0};
    info.proto_ver = AIRCTRL_PROTO_VER;
    info.fw_major = APP_FW_MAJOR;
    info.fw_minor = APP_FW_MINOR;
    info.node_id = cfg->node_id;
    info.interlock_mask = cfg->interlock_mask;
    info.timeout_ms = cfg->timeout_ms;
    info.failsafe_mask = cfg->failsafe_mask;
    app_config_get_uid(info.uid);

    uint8_t payload[AIRCTRL_INFO_WIRE_LEN];
    airctrl_pack_info(payload, &info);

    uint8_t tx[AIRCTRL_MAX_FRAME_LEN];
    size_t n = airctrl_frame_encode(tx, sizeof(tx), AIRCTRL_FLAG_RESPONSE,
                                    cfg->node_id, AIRCTRL_CMD_GET_INFO,
                                    payload, sizeof(payload));
    rs485_send_now(tx, n);
}

static void handle_broadcast_provisioning(const airctrl_frame_t *f) {
    uint8_t my_uid[AIRCTRL_UID_LEN];
    app_config_get_uid(my_uid);

    switch (f->cmd) {
        case AIRCTRL_CMD_CLAIM_MODE:
            if (f->len == AIRCTRL_CLAIM_MODE_WIRE_LEN) {
                bool enable = (f->payload[0] != 0U);
                uint16_t auto_exit_s = airctrl_get_u16(&f->payload[1]);
                if (enable) {
                    app_ui_enter_claim_mode(auto_exit_s);
                } else {
                    app_ui_exit_claim_mode();
                }
            }
            break;

        case AIRCTRL_CMD_POLL_CLAIMED:
            if ((f->len == 0U) && app_ui_is_claim_pending()) {
                uint8_t payload[AIRCTRL_UID_REPORT_WIRE_LEN];
                memcpy(payload, my_uid, AIRCTRL_UID_LEN);
                payload[AIRCTRL_UID_LEN] = app_config_get()->node_id;

                uint8_t tx[AIRCTRL_MAX_FRAME_LEN];
                size_t n = airctrl_frame_encode(tx, sizeof(tx), AIRCTRL_FLAG_RESPONSE,
                                                app_config_get()->node_id,
                                                AIRCTRL_CMD_POLL_CLAIMED,
                                                payload, sizeof(payload));
                /* Tiny deterministic jitter in case two buttons are pressed simultaneously */
                uint32_t jitter_ms = (uint32_t)(my_uid[0] & 0x03U) * 2U;
                rs485_schedule_tx(tx, n, jitter_ms);
            }
            break;

        case AIRCTRL_CMD_ASSIGN_ID_BY_UID:
            if (f->len == AIRCTRL_ASSIGN_ID_UID_WIRE_LEN) {
                if (memcmp(f->payload, my_uid, AIRCTRL_UID_LEN) == 0) {
                    uint8_t new_id = f->payload[12];
                    bool save = (f->payload[13] != 0U);
                    if (app_config_set_node_id(new_id, save)) {
                        app_ui_on_claim_assigned();
                        send_status_resp(AIRCTRL_CMD_ASSIGN_ID_BY_UID);
                    } else {
                        send_error_resp(AIRCTRL_CMD_ASSIGN_ID_BY_UID,
                                        app_config_has_flash_err() ? AIRCTRL_ERR_FLASH_FAIL : AIRCTRL_ERR_BAD_PARAM);
                    }
                }
            }
            break;

        case AIRCTRL_CMD_SCAN_UID:
            if (f->len == AIRCTRL_SCAN_UID_WIRE_LEN) {
                uint8_t slot_count = f->payload[0];
                uint8_t slot_ms = f->payload[1];
                if (slot_count == 0U) {
                    slot_count = 16U;
                }
                if (slot_ms == 0U) {
                    slot_ms = 4U;
                }
                uint16_t slot = airctrl_crc16(my_uid, AIRCTRL_UID_LEN) % slot_count;

                uint8_t payload[AIRCTRL_UID_REPORT_WIRE_LEN];
                memcpy(payload, my_uid, AIRCTRL_UID_LEN);
                payload[AIRCTRL_UID_LEN] = app_config_get()->node_id;

                uint8_t tx[AIRCTRL_MAX_FRAME_LEN];
                size_t n = airctrl_frame_encode(tx, sizeof(tx), AIRCTRL_FLAG_RESPONSE,
                                                app_config_get()->node_id,
                                                AIRCTRL_CMD_SCAN_UID,
                                                payload, sizeof(payload));
                rs485_schedule_tx(tx, n, (uint32_t)slot * (uint32_t)slot_ms);
            }
            break;

        default:
            break;
    }
}

static void process_frame(const airctrl_frame_t *f) {
    /* Ignore response frames from peer slaves on the shared bus */
    if ((f->flags & AIRCTRL_FLAG_RESPONSE) != 0U) {
        return;
    }

    const app_config_t *cfg = app_config_get();
    bool is_broadcast = (f->node_id == AIRCTRL_ADDR_BROADCAST);
    bool is_mine = (f->node_id == cfg->node_id);

    if (!is_broadcast && !is_mine) {
        return;
    }

    /* Valid frame for us (or broadcast): self-heal comms timeout immediately */
    g_last_valid_rx_ms = HAL_GetTick();
    if (g_comms_timed_out) {
        g_comms_timed_out = false;
    }
    app_ui_notify_rx();

    if (is_broadcast && (f->cmd >= AIRCTRL_CMD_CLAIM_MODE)) {
        handle_broadcast_provisioning(f);
        return;
    }

    bool want_ack = is_mine && ((f->flags & AIRCTRL_FLAG_NO_ACK) == 0U);
    airctrl_err_t err = AIRCTRL_ERR_OK;

    switch (f->cmd) {
        case AIRCTRL_CMD_PING:
            if (f->len != 0U) {
                err = AIRCTRL_ERR_BAD_LEN;
            }
            break;

        case AIRCTRL_CMD_GET_INFO:
            if (f->len != 0U) {
                err = AIRCTRL_ERR_BAD_LEN;
            } else if (want_ack) {
                send_info_resp();
                return;
            }
            break;

        case AIRCTRL_CMD_SET_OUTPUTS:
            if (f->len != AIRCTRL_SET_OUTPUTS_WIRE_LEN) {
                err = AIRCTRL_ERR_BAD_LEN;
            } else {
                uint16_t mask = airctrl_get_u16(&f->payload[0]);
                uint16_t val  = airctrl_get_u16(&f->payload[2]);
                app_io_set_outputs(mask, val, cfg->interlock_mask);
            }
            break;

        case AIRCTRL_CMD_TOGGLE_OUTPUTS:
            if (f->len != AIRCTRL_TOGGLE_WIRE_LEN) {
                err = AIRCTRL_ERR_BAD_LEN;
            } else {
                uint16_t mask = airctrl_get_u16(&f->payload[0]);
                app_io_toggle_outputs(mask, cfg->interlock_mask);
            }
            break;

        case AIRCTRL_CMD_PULSE_OUTPUT:
            if (f->len != AIRCTRL_PULSE_WIRE_LEN) {
                err = AIRCTRL_ERR_BAD_LEN;
            } else {
                uint16_t mask = airctrl_get_u16(&f->payload[0]);
                uint16_t dur  = airctrl_get_u16(&f->payload[2]);
                app_io_pulse_outputs(mask, dur, cfg->interlock_mask);
            }
            break;

        case AIRCTRL_CMD_ALL_OFF:
            if (f->len != 0U) {
                err = AIRCTRL_ERR_BAD_LEN;
            } else {
                app_io_all_off();
            }
            break;

        case AIRCTRL_CMD_SET_CONFIG:
            if (f->len != AIRCTRL_SET_CONFIG_WIRE_LEN) {
                err = AIRCTRL_ERR_BAD_LEN;
            } else {
                bool save_flash = (f->payload[0] != 0U);
                uint8_t ilock   = f->payload[1];
                uint16_t tmo    = airctrl_get_u16(&f->payload[2]);
                uint16_t fsafe  = airctrl_get_u16(&f->payload[4]);
                if (!app_config_set_params(ilock, tmo, fsafe, save_flash)) {
                    err = AIRCTRL_ERR_FLASH_FAIL;
                }
            }
            break;

        case AIRCTRL_CMD_SET_ID:
            if (f->len != AIRCTRL_SET_ID_WIRE_LEN) {
                err = AIRCTRL_ERR_BAD_LEN;
            } else {
                uint8_t new_id = f->payload[0];
                bool save_flash = (f->payload[1] != 0U);
                if (!app_config_set_node_id(new_id, save_flash)) {
                    err = app_config_has_flash_err() ? AIRCTRL_ERR_FLASH_FAIL : AIRCTRL_ERR_BAD_PARAM;
                }
            }
            break;

        case AIRCTRL_CMD_IDENTIFY:
            if (f->len != AIRCTRL_IDENTIFY_WIRE_LEN) {
                err = AIRCTRL_ERR_BAD_LEN;
            } else {
                app_ui_start_identify(airctrl_get_u16(&f->payload[0]));
            }
            break;

        case AIRCTRL_CMD_CLEAR_FAULTS:
            if (f->len != 0U) {
                err = AIRCTRL_ERR_BAD_LEN;
            } else {
                g_was_timeout = false;
                g_uart_err_seen = false;
                g_uart_err_cnt = 0U;
                g_timeout_cnt = 0U;
                g_parser.crc_err_count = 0U;
                app_io_clear_interlock_clipped();
            }
            break;

        default:
            err = AIRCTRL_ERR_UNKNOWN_CMD;
            break;
    }

    if (want_ack) {
        if (err == AIRCTRL_ERR_OK) {
            send_status_resp(f->cmd);
        } else {
            send_error_resp(f->cmd, err);
        }
    }
}

void app_rs485_init(void) {
    g_rx_head = 0U;
    g_rx_tail = 0U;
    g_uart_err_cnt = 0U;
    g_uart_err_seen = false;
    g_comms_timed_out = false;
    g_was_timeout = false;
    g_timeout_cnt = 0U;
    g_delayed_tx_pending = false;
    g_last_valid_rx_ms = HAL_GetTick();
    airctrl_parser_init(&g_parser);

    /* Clear any stale flags and enable RXNE + IDLE interrupts on USART1 */
    USART1->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF |
                  USART_ICR_ORECF | USART_ICR_IDLECF;
    USART1->CR1 |= USART_CR1_RXNEIE_RXFNEIE | USART_CR1_IDLEIE;
}

void app_rs485_irq_handler(void) {
    uint32_t isr = USART1->ISR;

    if ((isr & (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)) != 0U) {
        USART1->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
        g_uart_err_cnt++;
        g_uart_err_seen = true;
    }

    if ((isr & USART_ISR_RXNE_RXFNE) != 0U) {
        uint8_t byte = (uint8_t)(USART1->RDR & 0xFFU);
        uint16_t next_head = (uint16_t)((g_rx_head + 1U) & RS485_RX_RING_MASK);
        if (next_head != g_rx_tail) {
            g_rx_ring[g_rx_head] = byte;
            g_rx_head = next_head;
        } else {
            g_uart_err_cnt++;
            g_uart_err_seen = true;
        }
    }

    if ((isr & USART_ISR_IDLE) != 0U) {
        USART1->ICR = USART_ICR_IDLECF;
    }
}

void app_rs485_poll(void) {
    if (g_delayed_tx_pending && ((int32_t)(HAL_GetTick() - g_delayed_tx_due_ms) >= 0)) {
        g_delayed_tx_pending = false;
        rs485_send_now(g_delayed_tx_buf, g_delayed_tx_len);
    }

    airctrl_frame_t frame;
    while (g_rx_tail != g_rx_head) {
        uint8_t b = g_rx_ring[g_rx_tail];
        g_rx_tail = (uint16_t)((g_rx_tail + 1U) & RS485_RX_RING_MASK);
        if (airctrl_parser_feed(&g_parser, b, &frame)) {
            process_frame(&frame);
        }
    }
}

void app_rs485_check_timeout(void) {
    const app_config_t *cfg = app_config_get();
    if (cfg->timeout_ms == 0U) {
        g_comms_timed_out = false;
        return;
    }

    uint32_t elapsed = HAL_GetTick() - g_last_valid_rx_ms;
    if (!g_comms_timed_out && (elapsed >= cfg->timeout_ms)) {
        g_comms_timed_out = true;
        g_was_timeout = true;
        g_timeout_cnt++;
        app_io_apply_failsafe(cfg->failsafe_mask, cfg->interlock_mask);
    }
}

bool app_rs485_is_timed_out(void) {
    return g_comms_timed_out;
}
