/**
 * @file app_cli.c
 * @brief Lightweight J7 USART2 CLI without stdio/printf Flash overhead.
 */

#include "app_cli.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "airctrl_proto.h"
#include "app_config.h"
#include "app_io.h"
#include "app_rs485.h"
#include "usart.h"

#define CLI_RX_RING_SIZE 128U
#define CLI_RX_RING_MASK (CLI_RX_RING_SIZE - 1U)
#define CLI_LINE_MAX     64U

static volatile uint8_t  g_rx_ring[CLI_RX_RING_SIZE];
static volatile uint16_t g_rx_head = 0U;
static volatile uint16_t g_rx_tail = 0U;

static char    g_line[CLI_LINE_MAX];
static uint8_t g_line_len = 0U;

static void cli_puts(const char *s) {
    if (s == NULL) {
        return;
    }
    size_t n = strlen(s);
    if (n > 0U) {
        (void)HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)n, 50U);
    }
}

static void cli_put_u32(uint32_t v) {
    char buf[12];
    uint8_t idx = 0U;
    if (v == 0U) {
        cli_puts("0");
        return;
    }
    while ((v > 0U) && (idx < sizeof(buf))) {
        buf[idx++] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    while (idx > 0U) {
        char c[2] = {buf[--idx], '\0'};
        cli_puts(c);
    }
}

static void cli_put_hex(uint32_t v, uint8_t digits) {
    static const char k_hex[] = "0123456789ABCDEF";
    char buf[12];
    if (digits > 8U) {
        digits = 8U;
    }
    for (uint8_t i = 0U; i < digits; ++i) {
        uint8_t nib = (uint8_t)((v >> ((digits - 1U - i) * 4U)) & 0x0FU);
        buf[i] = k_hex[nib];
    }
    buf[digits] = '\0';
    cli_puts("0x");
    cli_puts(buf);
}

static bool parse_u32(const char *s, uint32_t *out) {
    if ((s == NULL) || (*s == '\0') || (out == NULL)) {
        return false;
    }
    uint32_t base = 10U;
    if ((s[0] == '0') && ((s[1] == 'x') || (s[1] == 'X'))) {
        base = 16U;
        s += 2;
        if (*s == '\0') {
            return false;
        }
    }
    uint32_t val = 0U;
    while (*s != '\0') {
        uint32_t d;
        char c = *s++;
        if ((c >= '0') && (c <= '9')) {
            d = (uint32_t)(c - '0');
        } else if ((base == 16U) && (c >= 'a') && (c <= 'f')) {
            d = (uint32_t)(c - 'a' + 10);
        } else if ((base == 16U) && (c >= 'A') && (c <= 'F')) {
            d = (uint32_t)(c - 'A' + 10);
        } else {
            return false;
        }
        val = (val * base) + d;
    }
    *out = val;
    return true;
}

static uint8_t split_args(char *line, char *argv[], uint8_t max_args) {
    uint8_t argc = 0U;
    char *p = line;
    while (*p != '\0') {
        while ((*p == ' ') || (*p == '\t')) {
            *p++ = '\0';
        }
        if (*p == '\0') {
            break;
        }
        if (argc < max_args) {
            argv[argc++] = p;
        }
        while ((*p != '\0') && (*p != ' ') && (*p != '\t')) {
            p++;
        }
    }
    return argc;
}

static void print_help(void) {
    cli_puts(
        "\r\nCommands:\r\n"
        "  help                   - show this help\r\n"
        "  status                 - show runtime outputs & comms status\r\n"
        "  info                   - show FW version, UID, config\r\n"
        "  id <1..8>              - set node ID in RAM\r\n"
        "  set <ch 1..5> <out 1..2> <0|1> - set one output\r\n"
        "  pulse <ch 1..5> <out 1..2> <ms>- pulse one output\r\n"
        "  off                    - all outputs OFF\r\n"
        "  interlock <mask>       - 5-bit CH1..CH5 interlock (e.g. 0x03)\r\n"
        "  timeout <ms>           - comms timeout in ms (0=disable)\r\n"
        "  failsafe <mask>        - 10-bit failsafe output mask\r\n"
        "  save                   - save config to Flash\r\n"
        "  reboot                 - MCU reset\r\n");
}

static void print_status(void) {
    airctrl_status_t st;
    app_rs485_fill_status(&st);

    cli_puts("id=");
    cli_put_u32(st.node_id);
    cli_puts(" state=");
    cli_put_u32(st.state);
    cli_puts(" out=");
    cli_put_hex(st.actual_out_mask, 3U);
    cli_puts(" pulse=");
    cli_put_hex(st.pulse_active_mask, 3U);
    cli_puts(" fault=");
    cli_put_hex(st.fault_flags, 2U);
    cli_puts(" rx_err=");
    cli_put_u32(st.rx_err_cnt);
    cli_puts(" tmo_cnt=");
    cli_put_u32(st.timeout_cnt);
    cli_puts(" up_ms=");
    cli_put_u32(st.uptime_ms);
    cli_puts("\r\n");
}

static void print_info(void) {
    const app_config_t *cfg = app_config_get();
    uint8_t uid[AIRCTRL_UID_LEN];
    app_config_get_uid(uid);

    cli_puts("AirCTRL FW v");
    cli_put_u32(APP_FW_MAJOR);
    cli_puts(".");
    cli_put_u32(APP_FW_MINOR);
    cli_puts(" id=");
    cli_put_u32(cfg->node_id);
    cli_puts(" ilock=");
    cli_put_hex(cfg->interlock_mask, 2U);
    cli_puts(" tmo_ms=");
    cli_put_u32(cfg->timeout_ms);
    cli_puts(" failsafe=");
    cli_put_hex(cfg->failsafe_mask, 3U);
    cli_puts(" UID=");
    for (uint8_t i = 0U; i < AIRCTRL_UID_LEN; ++i) {
        static const char k_hex[] = "0123456789ABCDEF";
        char hex[3] = {k_hex[(uid[i] >> 4) & 0x0FU], k_hex[uid[i] & 0x0FU], '\0'};
        cli_puts(hex);
    }
    cli_puts("\r\n");
}

static void execute_line(char *line) {
    char *argv[6];
    uint8_t argc = split_args(line, argv, 6U);
    if (argc == 0U) {
        return;
    }

    const app_config_t *cfg = app_config_get();
    uint32_t a = 0U, b = 0U, c = 0U;

    if (strcmp(argv[0], "help") == 0) {
        print_help();
    } else if (strcmp(argv[0], "status") == 0) {
        print_status();
    } else if (strcmp(argv[0], "info") == 0) {
        print_info();
    } else if ((strcmp(argv[0], "id") == 0) && (argc == 2U) && parse_u32(argv[1], &a)) {
        if ((a >= AIRCTRL_ADDR_MIN) && (a <= AIRCTRL_ADDR_MAX) &&
            app_config_set_node_id((uint8_t)a, false)) {
            cli_puts("OK (RAM). Run 'save' to persist.\r\n");
        } else {
            cli_puts("ERR: id must be 1..8\r\n");
        }
    } else if ((strcmp(argv[0], "set") == 0) && (argc == 4U) &&
               parse_u32(argv[1], &a) && parse_u32(argv[2], &b) && parse_u32(argv[3], &c)) {
        if ((a >= 1U) && (a <= AIRCTRL_CH_COUNT) && (b >= 1U) && (b <= AIRCTRL_OUT_PER_CH)) {
            uint16_t bit = AIRCTRL_OUT_BIT(a, b);
            app_io_set_outputs(bit, (c != 0U) ? bit : 0U, cfg->interlock_mask);
            cli_puts("OK\r\n");
        } else {
            cli_puts("ERR: ch 1..5, out 1..2\r\n");
        }
    } else if ((strcmp(argv[0], "pulse") == 0) && (argc == 4U) &&
               parse_u32(argv[1], &a) && parse_u32(argv[2], &b) && parse_u32(argv[3], &c)) {
        if ((a >= 1U) && (a <= AIRCTRL_CH_COUNT) && (b >= 1U) && (b <= AIRCTRL_OUT_PER_CH) &&
            (c <= 0xFFFFUL)) {
            uint16_t bit = AIRCTRL_OUT_BIT(a, b);
            app_io_pulse_outputs(bit, (uint16_t)c, cfg->interlock_mask);
            cli_puts("OK\r\n");
        } else {
            cli_puts("ERR: ch 1..5, out 1..2, ms 0..65535\r\n");
        }
    } else if (strcmp(argv[0], "off") == 0) {
        app_io_all_off();
        cli_puts("OK\r\n");
    } else if ((strcmp(argv[0], "interlock") == 0) && (argc == 2U) && parse_u32(argv[1], &a)) {
        (void)app_config_set_params((uint8_t)a, cfg->timeout_ms, cfg->failsafe_mask, false);
        cli_puts("OK (RAM)\r\n");
    } else if ((strcmp(argv[0], "timeout") == 0) && (argc == 2U) && parse_u32(argv[1], &a) && (a <= 0xFFFFUL)) {
        (void)app_config_set_params(cfg->interlock_mask, (uint16_t)a, cfg->failsafe_mask, false);
        cli_puts("OK (RAM)\r\n");
    } else if ((strcmp(argv[0], "failsafe") == 0) && (argc == 2U) && parse_u32(argv[1], &a)) {
        (void)app_config_set_params(cfg->interlock_mask, cfg->timeout_ms, (uint16_t)a, false);
        cli_puts("OK (RAM)\r\n");
    } else if (strcmp(argv[0], "save") == 0) {
        cli_puts(app_config_save() ? "Saved to Flash.\r\n" : "ERR: Flash save failed.\r\n");
    } else if (strcmp(argv[0], "reboot") == 0) {
        cli_puts("Rebooting...\r\n");
        NVIC_SystemReset();
    } else {
        cli_puts("Unknown cmd. Type 'help'.\r\n");
    }
}

void app_cli_init(void) {
    g_rx_head = 0U;
    g_rx_tail = 0U;
    g_line_len = 0U;

    USART2->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
    USART2->CR1 |= USART_CR1_RXNEIE_RXFNEIE;

    cli_puts("\r\n=== AirCTRL Node Boot ===\r\n");
    print_info();
    cli_puts("airctrl> ");
}

void app_cli_irq_handler(void) {
    uint32_t isr = USART2->ISR;
    if ((isr & (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)) != 0U) {
        USART2->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
    }
    if ((isr & USART_ISR_RXNE_RXFNE) != 0U) {
        uint8_t b = (uint8_t)(USART2->RDR & 0xFFU);
        uint16_t next = (uint16_t)((g_rx_head + 1U) & CLI_RX_RING_MASK);
        if (next != g_rx_tail) {
            g_rx_ring[g_rx_head] = b;
            g_rx_head = next;
        }
    }
}

void app_cli_poll(void) {
    while (g_rx_tail != g_rx_head) {
        char ch = (char)g_rx_ring[g_rx_tail];
        g_rx_tail = (uint16_t)((g_rx_tail + 1U) & CLI_RX_RING_MASK);

        if ((ch == '\r') || (ch == '\n')) {
            cli_puts("\r\n");
            g_line[g_line_len] = '\0';
            if (g_line_len > 0U) {
                execute_line(g_line);
                g_line_len = 0U;
            }
            cli_puts("airctrl> ");
        } else if ((ch == '\b') || (ch == 0x7F)) {
            if (g_line_len > 0U) {
                g_line_len--;
                cli_puts("\b \b");
            }
        } else if ((ch >= 0x20) && (ch <= 0x7E) && (g_line_len < (CLI_LINE_MAX - 1U))) {
            g_line[g_line_len++] = ch;
            char echo[2] = {ch, '\0'};
            cli_puts(echo);
        }
    }
}
