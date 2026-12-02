/**
 * @file    console_task.c
 * @brief   The console task: waits for "console" on the debug UART, then runs
 *          typed lines as commands (console.c) until "exit". See console_task.h.
 *
 * Input is polled: once per tick (1 ms) the task checks the UART receive
 * register and sleeps in between, so no UART interrupt is needed in the target
 * code. Checking a register costs about a microsecond. At 115200 baud a
 * character takes 87 us, so typed input never overruns; pasting a long line
 * can drop characters (the UART FIFO is off and only one character fits
 * between two checks).
 */

#include "console_task.h"

#include <stdbool.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "console.h"
#include "lfs_app.h"
#include "logger_task.h"
#include "port.h"
#include "usb_msc.h"

#define LINE_MAX  160u   // longest line: "write <file> <text>" with 127 characters of text
#define WAKE_WORD "console"

static UART_HandleTypeDef *rx_uart;   // debug UART, for reading only
static volatile bool active;          // console mode: commands run, logger is paused

/** @return The next typed character. Sleeps a tick between checks. */
static char uart_getc(void)
{
  for (;;) {
    // a framing, noise or overrun error blocks reception until it is cleared
    __HAL_UART_CLEAR_FLAG(rx_uart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
    if (__HAL_UART_GET_FLAG(rx_uart, UART_FLAG_RXNE)) {
      return (char)(rx_uart->Instance->RDR & 0xFFu);   // reading clears RXNE
    }
    vTaskDelay(1);
  }
}

/** PrintS only in console mode */
static void print_active(const char *s)
{
  if (active) {
    uart_print(s);
  }
}

static void enter_console(void)
{
  logger_pause(); // close log.bin, every command can use the flash
  active = true;
  uart_print("\r\nconsole: logging paused, type fhelp for the commands, exit to log again\r\n");
  (void)post_run();
}

void console_exit(void)
{
  if (usb_msc_ready()) {
    uart_print("usb mode is on: type usboff first\r\n");
    return;
  }
  active = false;
  logger_resume();
  uart_print("console closed, logging (type " WAKE_WORD " to open it again)\r\n");
}

void console_task(void *_params)
{
  UNUSED(_params);
  static char line[LINE_MAX];
  size_t len = 0;
  bool last_was_cr = false;

  // Only handle is needed; receiving doesn't interfere with transmitting
  WITH_UART(debug, rx_uart = uart;);

  for (;;) {
    const char c = uart_getc();

    if (c == '\r' || c == '\n') {
      if (c == '\n' && last_was_cr) {   // line already ran
        last_was_cr = false;
        continue;
      }
      last_was_cr = (c == '\r');
      line[len] = '\0';
      len = 0;
      if (!active) {
        if (strcmp(line, WAKE_WORD) == 0) {
          enter_console();
          uart_print("> ");
        }
        continue;                       // anything else is ignored while logging
      }
      uart_print("\r\n");
      if (line[0] != '\0') {
        console_run(line);
      }
      print_active("> ");               // no prompt after "exit"
    } else if (c == '\b' || c == 0x7F) {  // backspace (terminal sends one or the other)
      last_was_cr = false;
      if (len > 0u) {
        len--;
        print_active("\b \b");          // erase the character on the screen
      }
    } else if (c >= ' ' && c <= '~') {    // printable: store and echo
      last_was_cr = false;
      if (len < LINE_MAX - 1u) {
        line[len++] = c;
        const char echo[2] = { c, '\0' };
        print_active(echo);
      }
    }
  }
}
