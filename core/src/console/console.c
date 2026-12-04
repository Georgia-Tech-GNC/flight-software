/**
 * @file    console.c
 * @brief   Console: printing, the command tables, and splitting a typed
 *          line into a command and its arguments. See console.h.
 *
 * To add a command: write it in cmd.c, declare it in cmd.h, and add one line
 * to commands[] (no arguments) or arg_commands[] (with arguments) below.
 */

#include "console.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "w25q.h"

#include "cmd.h"
#include "port.h"       // WITH_UART: the debug UART, shared through a bus lock

/*****************************/
/***** Output *****/
/*****************************/

void uart_print(const char *s)
{
  WITH_UART(debug,
    HAL_UART_Transmit(uart, (const uint8_t *)s, (uint16_t)strlen(s), 100);
  );
}

void uart_write(const void *data, size_t len)
{
  WITH_UART(debug,
    HAL_UART_Transmit(uart, (const uint8_t *)data, (uint16_t)len, 1000);
  );
}

/** Draws "[green bar][grey rest]  X%" on one line, redrawn in place. Prints a newline at done == total */
void console_progress_bar(uint32_t done, uint32_t total)
{
  const uint32_t step = (done * BAR_WIDTH) / total;
  const uint32_t prev = (done == 0u) ? UINT32_MAX : ((done - 1u) * BAR_WIDTH) / total;
  if (step == prev && done != total) {
    return;   // the bar didn't grow since the last call: nothing to redraw
  }

  char line[160];
  size_t n = (size_t)snprintf(line, sizeof line, "\r" ANSI_BG, GREEN);
  for (uint32_t i = 0; i < step; i++)         { line[n++] = ' '; }
  n += (size_t)snprintf(&line[n], sizeof line - n, ANSI_BG, CHARCOAL);
  for (uint32_t i = step; i < BAR_WIDTH; i++) { line[n++] = ' '; }

  const unsigned long pct = (unsigned long)((done * 100u) / total);
  if (done == total) {
    snprintf(&line[n], sizeof line - n, ANSI_RESET " " ANSI_FG "%3lu%%" ANSI_RESET "\r\n", GREEN, pct);
  } else {
    snprintf(&line[n], sizeof line - n, ANSI_RESET " " ANSI_FG "%3lu%%" ANSI_RESET, YELLOW, pct);
  }
  uart_print(line);
}

/*****************************/
/***** Command tables *****/
/*****************************/

// Commands without arguments: the whole line is the name
static const struct {
  const char *name;
  void (*run)(void);
  const char *what;
} commands[] = {
  // USB drive
  { "usbon",     cmd_usbon,     "unmount littlefs and give the flash to the laptop (read-only)" },
  { "usboff",    cmd_usboff,    "take the flash back from the laptop and mount littlefs" },
  // raw flash: ftest writes straight to the last sector of the chip
  { "ftest",     cmd_ftest,     "raw: write a string, read it back every way" },
  { "fscan",     cmd_fscan,     "read only: list every block that is not blank" },
  // littlefs
  { "ls",        cmd_ls,        "list files" },
  { "format",    cmd_format,    "erase the filesystem and start empty" },
  { "mount",     cmd_mount,     "mount the filesystem on the chip (never formats)" },
  { "unmount",   cmd_unmount,   "let go of the filesystem" },
  { "lfsstress", cmd_lfsstress, "256 KB in 64 B writes: speed + data check" },
  { "lfsprep",   cmd_lfsprep,   "pre-erase: erase every free block that isn't blank" },
  { "post",      cmd_post,      "self-test: flash id, read modes, littlefs, file" },
  { "fhelp",     cmd_fhelp,     "this list" },
  { "ferase",    cmd_ferase,    "erase the WHOLE chip (asks first), then run format" },
  { "exit",      cmd_exit,      "close the console and go back to logging" },
};
#define NUM_COMMANDS (sizeof commands / sizeof commands[0])

// Commands with arguments: "name arg rest". arg is the first word after the
// name, rest is everything after that (may contain spaces, or be empty).
static const struct {
  const char *name;
  void (*run)(const char *arg, const char *rest);
  const char *usage;
  const char *what;
} arg_commands[] = {
  { "read",   cmd_read,   "read <file>",             "print a file" },
  { "cp",     cmd_cp,     "cp <src> <dest>",         "copy a file" },
  { "rm",     cmd_rm,     "rm <file>",               "delete a file (asks first)" },
  { "write",  cmd_write,  "write <file> <text>",     "replace a file with text" },
  { "logcsv", cmd_logcsv, "logcsv <logfreq> <time>", "append 50 floats per line to data.csv, logfreq Hz for time s" },
  { "fdump",  cmd_fdump,  "fdump [addr] [len]",      "raw hex dump of the chip (all of it by default), blank lines skipped" },
  { "logbin", cmd_logbin, "logbin <logfreq> <time>", "sampler task + 16 KB buffer: 50 floats per sample to data.bin" },
};
#define NUM_ARG_COMMANDS (sizeof arg_commands / sizeof arg_commands[0])

void console_print_help(void)
{
  char msg[128];
  for (size_t i = 0; i < NUM_COMMANDS; i++) {
    snprintf(msg, sizeof msg, "  %-24s %s\r\n", commands[i].name, commands[i].what);
    uart_print(msg);
  }
  for (size_t i = 0; i < NUM_ARG_COMMANDS; i++) {
    snprintf(msg, sizeof msg, "  %-24s %s\r\n", arg_commands[i].usage, arg_commands[i].what);
    uart_print(msg);
  }
}

/*****************************/
/***** Yes/no questions *****/
/*****************************/

// While a question is open, the next line typed answers it instead of running a command
static void (*confirm_fn)(const char *arg);
static char confirm_arg[64];

void console_confirm(const char *question, void (*on_yes)(const char *arg), const char *arg)
{
  if (strlen(arg) >= sizeof confirm_arg) { uart_print("name too long\r\n"); return; }
  strcpy(confirm_arg, arg);
  confirm_fn = on_yes;
  uart_print(question);
  uart_print(" type yes to confirm, anything else cancels\r\n");
}

/*****************************/
/***** Running a line *****/
/*****************************/

/** Skips spaces, returns the next word's length (word ends at a space or the end) */
static size_t next_word(const char **p)
{
  while (**p == ' ') {
    (*p)++;
  }
  size_t n = 0;
  while ((*p)[n] != '\0' && (*p)[n] != ' ') {
    n++;
  }
  return n;
}

void console_run(const char *line)
{
  // A question is open: this line is the answer
  if (confirm_fn != NULL) {
    void (*fn)(const char *arg) = confirm_fn;
    confirm_fn = NULL;
    if (strcmp(line, "yes") == 0) {
      fn(confirm_arg);
    } else {
      uart_print("cancelled\r\n");
    }
    return;
  }

  // Commands without arguments
  for (size_t i = 0; i < NUM_COMMANDS; i++) {
    if (strcmp(line, commands[i].name) == 0) {
      commands[i].run();
      return;
    }
  }

  // Commands with arguments
  char name[16], arg[48];
  const char *p = line;
  size_t n = next_word(&p);
  if (n == 0 || n >= sizeof name) { uart_print("unknown command (type fhelp)\r\n"); return; }
  memcpy(name, p, n);
  name[n] = '\0';
  p += n;

  n = next_word(&p);
  if (n >= sizeof arg) { uart_print("file name too long\r\n"); return; }
  memcpy(arg, p, n);
  arg[n] = '\0';
  p += n;
  while (*p == ' ') {
    p++;
  }
  static char rest[128]; // the rest with no trailing spaces
  n = strlen(p);
  if (n >= sizeof rest) { uart_print("line too long\r\n"); return; }
  while (n > 0 && p[n - 1] == ' ') {
    n--;
  }
  memcpy(rest, p, n);
  rest[n] = '\0';

  for (size_t i = 0; i < NUM_ARG_COMMANDS; i++) {
    if (strcmp(name, arg_commands[i].name) == 0) {
      arg_commands[i].run(arg, rest);
      return;
    }
  }
  uart_print("unknown command (type fhelp)\r\n");
}
