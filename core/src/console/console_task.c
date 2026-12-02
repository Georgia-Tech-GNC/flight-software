/**
 * @file    console_task.c
 * @brief   The console task reads lines typed on the debug UART and runs
 *          them as commands (console.c). See console_task.h.
 *
 * Input is interrupt driven: the UART receive interrupt calls
 * console_uart_rx_isr(), which puts each character into a stream buffer. The
 * task blocks on that buffer, so it doesn't run at all until something is typed.
 */

#include "console_task.h"

#include <stdbool.h>
#include <string.h>

#include "FreeRTOS.h"
#include "stream_buffer.h"
#include "task.h"

#include "console.h"
#include "lfs_app.h"
#include "port.h"

#define LINE_MAX     160u   // longest line: "write <file> <text>" with 127 characters of text
#define RX_BUF_SIZE  256u   // typed or pasted characters waiting for the task
#define PRIORITY     (tskIDLE_PRIORITY + 1u)   // lowest of the real tasks: never delays flight code

static StaticTask_t tcb;
static StackType_t  stack[CONSOLE_STACK_SIZE];

/* Single writer (the interrupt), single reader (the task): no lock needed */
static StaticStreamBuffer_t rx_sb_struct;
static uint8_t              rx_sb_storage[RX_BUF_SIZE + 1u];   // one extra byte (FreeRTOS rule)
static StreamBufferHandle_t rx_sb;

static UART_HandleTypeDef *volatile rx_uart;   // the debug UART, set once the interrupt is on

void console_uart_rx_isr(void)
{
  UART_HandleTypeDef *const huart = rx_uart;
  if (huart == NULL) {
    return;
  }
  BaseType_t woken = pdFALSE;

  // a framing, noise or overrun error blocks reception until it is cleared
  __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
  while (__HAL_UART_GET_FLAG(huart, UART_FLAG_RXNE)) {
    const uint8_t c = (uint8_t)(huart->Instance->RDR & 0xFFu);   // reading clears RXNE
    (void)xStreamBufferSendFromISR(rx_sb, &c, 1, &woken);        // full: the character is dropped
  }
  portYIELD_FROM_ISR(woken);   // run the console now if it outranks the interrupted task
}

/** Turns on the receive interrupt. Called again every second: HAL_UART_Transmit
 *  turns it off if it ever sees an overrun. */
static void rx_interrupt_on(void)
{
  WITH_UART(debug,
    rx_uart = uart;
    __HAL_UART_ENABLE_IT(uart, UART_IT_RXNE);
  );
}

/** @return The next typed character. Sleeps until there is one. */
static char uart_getc(void)
{
  uint8_t c;
  while (xStreamBufferReceive(rx_sb, &c, 1, pdMS_TO_TICKS(1000)) == 0u) {
    rx_interrupt_on();   // nothing typed for a second: make sure the interrupt is still on
  }
  return (char)c;
}

static void console_task(void *_params)
{
  UNUSED(_params);
  static char line[LINE_MAX];
  size_t len = 0;
  bool last_was_cr = false;

  rx_interrupt_on();
  (void)post_run();
  uart_print("console: type fhelp for the commands\r\n> ");

  for (;;) {
    const char c = uart_getc();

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

void console_start(void)
{
  rx_sb = xStreamBufferCreateStatic(RX_BUF_SIZE, 1, rx_sb_storage, &rx_sb_struct);
  (void)xTaskCreateStatic(console_task, "Console", CONSOLE_STACK_SIZE, NULL,
                          PRIORITY, stack, &tcb);
}
