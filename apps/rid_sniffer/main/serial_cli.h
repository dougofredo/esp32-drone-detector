#ifndef SERIAL_CLI_H
#define SERIAL_CLI_H

#include <stdbool.h>
#include <stddef.h>

typedef enum {
    SERIAL_MODE_NDJSON = 0,
    SERIAL_MODE_TABLE  = 1
} serial_output_mode_t;

typedef enum {
    SERIAL_CMD_NONE = 0,
    SERIAL_CMD_MODE_JSON,
    SERIAL_CMD_MODE_TABLE,
    SERIAL_CMD_PRINT_TABLE,
    SERIAL_CMD_STATUS,
    SERIAL_CMD_CLEAR,
    SERIAL_CMD_HELP
} serial_cmd_t;

/**
 * Initialize UART0 (CH340 @ 115200 baud) for thread-safe output and non-blocking CLI input.
 */
void serial_cli_init(void);

/**
 * Write raw text atomically to UART0.
 */
void serial_cli_write(const char *data, size_t len);

/**
 * Write a line (appending "\r\n") atomically to UART0.
 */
void serial_cli_writeln(const char *line);

/**
 * Poll UART0 for any pending user command (non-blocking).
 */
serial_cmd_t serial_cli_poll_cmd(void);

/**
 * Print interactive command help over UART0.
 */
void serial_cli_print_help(void);

#endif /* SERIAL_CLI_H */
