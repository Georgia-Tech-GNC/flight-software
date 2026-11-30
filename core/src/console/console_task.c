/**
 * @file    console_task.c
 * @brief   The console task reads lines typed on the debug UART and runs
 *          them as commands (console.c). See console_task.h.
 *
 * Input is polled: the task checks the UART receive register once per tick
 * (1 ms) and sleeps in between, so no UART interrupt has to be set up in
 * CubeMX. At 115200 baud a character takes 87 us, so typed input never
 * overruns. Pasting a long line can drop characters, because the UART FIFO is
 * disabled in CubeMX and only one character fits between two checks.
 */

#include "console_task.h"

#include "w25q.h"

#include "FreeRTOS.h"
#include "task.h"

#include "port.h"

#if W25Q_AVAILABLE

#include <stdbool.h>
#include <string.h>

#include "console.h"
#include "lfs_app.h"

#define LINE_MAX 160u       // longest line: "write <file> <text>" with 127 characters of text

/** @return The next received character, or -1 if none is waiting. */
static int uart_getc(void)
{
  int c = -1;
  WITH_UART(debug,
    // a framing, noise or overrun error blocks reception until it is cleared
    __HAL_UART_CLEAR_FLAG(uart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF);
    if (__HAL_UART_GET_FLAG(uart, UART_FLAG_RXNE)) {
      c = (int)(uart->Instance->RDR & 0xFFu);
    }
  );
  return c;
}

void console_task(void *_params)
{
  UNUSED(_params);
  static char line[LINE_MAX];
  size_t len = 0;
  bool last_was_cr = false;

  uart_print("\r\nconsole: mounting the W25Q...\r\n");
  lfs_start();
  (void)post_run();
  uart_print("type fhelp for the commands\r\n> ");

  for (;;) {
    const int c = uart_getc();
    if (c < 0) {
      vTaskDelay(1); // nothing typed
      continue;
    }

    if (c == '\r' || c == '\n') {
      if (c == '\n' && last_was_cr) {   // line already ran
        last_was_cr = false;
        continue;
      }
      last_was_cr = (c == '\r');
      uart_print("\r\n");
      if (len > 0u) {
        line[len] = '\0';
        console_run(line);
        len = 0;
      }
      uart_print("> ");
    } else if (c == '\b' || c == 0x7F) {  // backspace (terminals send one or the other)
      last_was_cr = false;
      if (len > 0u) {
        len--;
        uart_print("\b \b");              // erase the character on the screen
      }
    } else if (c >= ' ' && c <= '~') {    // printable: store it and echo it
      last_was_cr = false;
      if (len < LINE_MAX - 1u) {
        line[len++] = (char)c;
        const char echo[2] = { (char)c, '\0' };
        uart_print(echo);
      }
    }
  }
}

#else /* no flash on this target */

void console_task(void *_params)
{
  UNUSED(_params);
  static const char msg[] = "console: no W25Q on this target\r\n";
  WITH_UART(debug,
    HAL_UART_Transmit(uart, (const uint8_t *)msg, (uint16_t)(sizeof msg - 1u), HAL_MAX_DELAY);
  );
  vTaskDelete(NULL);
}

#endif /* W25Q_AVAILABLE */
