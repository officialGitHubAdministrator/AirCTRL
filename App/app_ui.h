/**
 * @file app_ui.h
 * @brief PB5 status LED patterns, PA4 (SW3) button state machine, and ID claim/edit modes.
 */

#ifndef APP_UI_H
#define APP_UI_H

#include <stdbool.h>
#include <stdint.h>

#include "airctrl_proto.h"

void app_ui_init(void);
void app_ui_tick_1ms(uint32_t elapsed_ms, bool comms_timed_out);

void app_ui_notify_rx(void);
void app_ui_start_identify(uint16_t duration_ms);

void app_ui_enter_claim_mode(uint16_t auto_exit_s);
void app_ui_exit_claim_mode(void);
bool app_ui_is_claim_mode(void);
bool app_ui_is_claim_pending(void);
void app_ui_on_claim_assigned(void);

airctrl_state_t app_ui_get_state(bool comms_timed_out);

#endif /* APP_UI_H */
