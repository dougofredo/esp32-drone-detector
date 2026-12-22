#include "serial_cli.h"

#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <ctype.h>
#include <string.h>

#define CLI_UART_PORT   UART_NUM_0
#define CLI_RX_BUF_SIZE 256
#define CLI_TX_BUF_SIZE 1024

static SemaphoreHandle_t s_tx_mutex = NULL;
static char              s_line_buf[32];
static size_t            s_line_len = 0;

void serial_cli_init(void)
{
    s_tx_mutex = xSemaphoreCreateMutex();

    /* Install UART0 driver; pins & 115200 baud are already configured by ESP-IDF bootloader */
    if (!uart_is_driver_installed(CLI_UART_PORT)) {
        uart_driver_install(CLI_UART_PORT, CLI_RX_BUF_SIZE, CLI_TX_BUF_SIZE, 0, NULL, 0);
    }
}

void serial_cli_write(const char *data, size_t len)
{
    if (!data || len == 0) {
        return;
    }
    if (s_tx_mutex && xSemaphoreTake(s_tx_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
        uart_write_bytes(CLI_UART_PORT, data, len);
        xSemaphoreGive(s_tx_mutex);
    } else {
        uart_write_bytes(CLI_UART_PORT, data, len);
    }
}

void serial_cli_writeln(const char *line)
{
    if (!line) {
        return;
    }
    if (s_tx_mutex && xSemaphoreTake(s_tx_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
        uart_write_bytes(CLI_UART_PORT, line, strlen(line));
        uart_write_bytes(CLI_UART_PORT, "\r\n", 2);
        xSemaphoreGive(s_tx_mutex);
    } else {
        uart_write_bytes(CLI_UART_PORT, line, strlen(line));
        uart_write_bytes(CLI_UART_PORT, "\r\n", 2);
    }
}

static serial_cmd_t parse_cmd_token(const char *tok)
{
    if (!tok || tok[0] == '\0') {
        return SERIAL_CMD_NONE;
    }
    if (strcmp(tok, "j") == 0 || strcmp(tok, "json") == 0) {
        return SERIAL_CMD_MODE_JSON;
    }
    if (strcmp(tok, "t") == 0 || strcmp(tok, "table") == 0) {
        return SERIAL_CMD_MODE_TABLE;
    }
    if (strcmp(tok, "p") == 0 || strcmp(tok, "print") == 0) {
        return SERIAL_CMD_PRINT_TABLE;
    }
    if (strcmp(tok, "s") == 0 || strcmp(tok, "status") == 0) {
        return SERIAL_CMD_STATUS;
    }
    if (strcmp(tok, "c") == 0 || strcmp(tok, "clear") == 0) {
        return SERIAL_CMD_CLEAR;
    }
    if (strcmp(tok, "h") == 0 || strcmp(tok, "help") == 0 || strcmp(tok, "?") == 0) {
        return SERIAL_CMD_HELP;
    }
    return SERIAL_CMD_NONE;
}

serial_cmd_t serial_cli_poll_cmd(void)
{
    uint8_t ch = 0;
    while (uart_read_bytes(CLI_UART_PORT, &ch, 1, 0) > 0) {
        if (ch == '\r' || ch == '\n') {
            if (s_line_len > 0) {
                s_line_buf[s_line_len] = '\0';
                s_line_len = 0;
                return parse_cmd_token(s_line_buf);
            }
            continue;
        }
        if (ch == '\b' || ch == 0x7F) {
            if (s_line_len > 0) {
                s_line_len--;
            }
            continue;
        }
        if (isprint(ch) && s_line_len + 1 < sizeof(s_line_buf)) {
            s_line_buf[s_line_len++] = (char)tolower(ch);
        }
    }
    return SERIAL_CMD_NONE;
}

void serial_cli_print_help(void)
{
    static const char *help =
        "\r\n--- ESP32 Drone Detector Commands (send + Enter) ---\r\n"
        "  j | json   : NDJSON streaming mode (default, for viewer.html)\r\n"
        "  t | table  : Human-readable summary table mode (auto-refresh 2s)\r\n"
        "  p | print  : Print one-shot summary table now\r\n"
        "  s | status : Print Wi-Fi / BLE radio counters & active drones\r\n"
        "  c | clear  : Clear tracked drone table\r\n"
        "  h | help   : Show this help\r\n";
    serial_cli_write(help, strlen(help));
}
