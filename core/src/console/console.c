/**
 * @file    console.c
 * @brief   Console: printing, the command tables, and splitting a typed
 *          line into a command and its arguments. See console.h.
 *
 * To add a command: write it in cmd.c, declare it in cmd.h, and add one line
 * to commands[] (no arguments) or arg_commands[] (with arguments) below,
 * with the group fhelp lists it under.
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

// fhelp prints the commands grouped, in this order
enum { G_FILES, G_FLASH, G_ERASE, G_USB, G_LOG, G_TEST, G_CONSOLE, G_COUNT };
static const char *const group_names[G_COUNT] = {
  "FILES", "FLASH CHIP", "ERASE (destroys data)", "USB DRIVE", "LOGGER", "TESTS", "CONSOLE",
};

// Commands without arguments: the whole line is the name
static const struct {
  uint8_t group;
  const char *name;
  void (*run)(void);
  const char *what;
} commands[] = {
  { G_FILES,   "mount",     cmd_mount,     "mount the filesystem (never formats)" },
  { G_FILES,   "unmount",   cmd_unmount,   "let go of the filesystem" },
  { G_FLASH,   "fscan",     cmd_fscan,     "list every block that is not blank" },
  { G_FLASH,   "lfsprep",   cmd_lfsprep,   "pre-erase the free blocks that aren't blank" },
  { G_ERASE,   "format",    cmd_format,    "erase the filesystem and start empty" },
  { G_ERASE,   "ferase",    cmd_ferase,    "erase the whole chip, then format (asks)" },
  { G_USB,     "usbon",     cmd_usbon,     "give the flash to the laptop (read-only)" },
  { G_USB,     "usboff",    cmd_usboff,    "take the flash back and mount it" },
  { G_LOG,     "logstat",   cmd_logstat,   "logger state, log.bin size, room left" },
  { G_TEST,    "post",      cmd_post,      "self-test: id, read modes, littlefs, file" },
  { G_TEST,    "ftest",     cmd_ftest,     "raw write/read of the last sector" },
  { G_TEST,    "lfsstress", cmd_lfsstress, "256 KB in 64 B writes: speed + check" },
  { G_CONSOLE, "fhelp",     cmd_fhelp,     "this list" },
  { G_CONSOLE, "exit",      cmd_exit,      "close the console and resume logging" },
};
#define NUM_COMMANDS (sizeof commands / sizeof commands[0])

// Commands with arguments: "name arg rest". arg is the first word after the
// name, rest is everything after that (may contain spaces, or be empty).
static const struct {
  uint8_t group;
  const char *name;
  void (*run)(const char *arg, const char *rest);
  const char *usage;
  const char *what;
} arg_commands[] = {
  { G_FILES, "ls",     cmd_ls,     "ls [dir]",                "list a folder (root by default) and blocks used" },
  { G_FILES, "read",   cmd_read,   "read <file>",             "print a file" },
  { G_FILES, "xxd",    cmd_xxd,    "xxd <file> [len]",        "hex dump of a file (first 256 B by default)" },
  { G_FILES, "write",  cmd_write,  "write <file> <text>",     "replace a file with text" },
  { G_FILES, "cp",     cmd_cp,     "cp <src> <dest>",         "copy a file" },
  { G_FILES, "mv",     cmd_mv,     "mv <src> <dest>",         "rename or move a file or folder" },
  { G_FILES, "rm",     cmd_rm,     "rm <file>",               "delete a file (asks)" },
  { G_FILES, "mkdir",  cmd_mkdir,  "mkdir <dir>",             "create a folder" },
  { G_FLASH, "fdump",  cmd_fdump,  "fdump [addr] [len]",      "hex dump of the raw chip" },
  { G_TEST,  "logcsv", cmd_logcsv, "logcsv <logfreq> <time>", "50 floats per line to data.csv" },
  { G_TEST,  "logbin", cmd_logbin, "logbin <logfreq> <time>", "50 floats per sample to data.bin" },
};
#define NUM_ARG_COMMANDS (sizeof arg_commands / sizeof arg_commands[0])

#define ANSI_BOLD  "\x1b[1m"
#define HELP_RULE  "  ----------------------------------------------------------------------\r\n"

/** One row: the command in cyan, padded to a column, then what it does */
static void help_row(const char *name, const char *what)
{
  char msg[128];
  snprintf(msg, sizeof msg, "    " ANSI_FG "%-25s" ANSI_RESET "%s\r\n", CYAN, name, what);
  uart_print(msg);
}

void console_print_help(void)
{
  char msg[96];
  uart_print("\r\n" HELP_RULE "  " ANSI_BOLD "W25Q FLASH CONSOLE" ANSI_RESET "\r\n" HELP_RULE);

  for (uint8_t g = 0; g < G_COUNT; g++) {
    if (g == G_ERASE) {
      snprintf(msg, sizeof msg, "\r\n  " ANSI_BOLD ANSI_FG "%s" ANSI_RESET "\r\n", RED, group_names[g]);
    } else {
      snprintf(msg, sizeof msg, "\r\n  " ANSI_BOLD ANSI_FG "%s" ANSI_RESET "\r\n", GOLD, group_names[g]);
    }
    uart_print(msg);
    for (size_t i = 0; i < NUM_COMMANDS; i++) {
      if (commands[i].group == g) { help_row(commands[i].name, commands[i].what); }
    }
    for (size_t i = 0; i < NUM_ARG_COMMANDS; i++) {
      if (arg_commands[i].group == g) { help_row(arg_commands[i].usage, arg_commands[i].what); }
    }
  }

  uart_print("\r\n" HELP_RULE "  <x> required   [x] optional   numbers: decimal or 0x hex\r\n" HELP_RULE "\r\n");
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