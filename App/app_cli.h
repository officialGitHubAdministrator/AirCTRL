/**
 * @file app_cli.h
 * @brief Lightweight non-blocking ASCII debug CLI on USART2 (J7).
 */

#ifndef APP_CLI_H
#define APP_CLI_H

void app_cli_init(void);
void app_cli_irq_handler(void);
void app_cli_poll(void);

#endif /* APP_CLI_H */
