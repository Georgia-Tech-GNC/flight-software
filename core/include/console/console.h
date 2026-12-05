/**
 * @file    console.h
 * @brief   Console: printing on the debug UART and running typed lines.
 *
 * console_task.c collects a typed line and passes it to console_run().
 * The command tables are in console.c, the commands in cmd.c. Everything here
 * must be called from a task (the UART is shared through the port.h bus lock).
 */

#ifndef CONSOLE_H
#define CONSOLE_H

#include <stddef.h>
#include <stdint.h>
#include "colors.h"

/* 24-bit ANSI colors; each takes a colors.h color as input */
#define ANSI_BG    "\x1b[48;2;%d;%d;%dm"
#define ANSI_FG    "\x1b[38;2;%d;%d;%dm"
#define ANSI_RESET "\x1b[0m"
#define BAR_WIDTH  30u

/**
 * @brief  Sends a NUL-terminated string on the debug UART (WITH_UART(debug, ...)).
 * @param  s  String to send. Blocking, 100 ms timeout.
 */
void uart_print(const char *s);

/**
 * @brief  Sends len bytes as they are, NUL bytes included (for file contents).
 * @param  data  Bytes to send.
 * @param  len   Number of bytes, up to 65535. Blocking, 1 s timeout.
 */
void uart_write(const void *data, size_t len);

/** @brief Draws a colored progress bar on one line (redrawn in place; newline at done == total). */
void console_progress_bar(uint32_t done, uint32_t total);

/**
 * @brief  Runs one typed line, e.g. "ls" or "read notes.txt".
 *
 * If a yes/no question is open (console_confirm()), the line is its answer
 * instead. Otherwise the whole line is matched against the commands without
 * arguments, then split into "name arg rest" for the commands with arguments.
 * Unknown names print a hint.
 *
 * @param  line  The typed line without the line ending.
 */
void console_run(const char *line);

/**
 * @brief  Asks a yes/no question; the next line typed is the answer.
 *
 * "yes" (exactly) calls on_yes(arg); anything else prints "cancelled".
 * Commands use it before destructive actions (see "rm").
 *
 * @param  question  Printed, followed by "type yes to confirm, anything else cancels".
 * @param  on_yes    Called with the copy of arg when the answer is "yes".
 * @param  arg       Copied (up to 63 characters), so it may be a temporary string.
 */
void console_confirm(const char *question, void (*on_yes)(const char *arg), const char *arg);

/** @brief  Prints every command with what it does (the "fhelp" command). */
void console_print_help(void);

#endif /* CONSOLE_H */
