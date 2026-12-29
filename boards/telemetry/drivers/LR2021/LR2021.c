#include "LR2021.h"
#include <stdint.h>

/*
 * All functions here are blocking and that should be kept in mind when calling them in shared_main.c
 *
 * TODO - Add timeout to while loops to prevent infinite loops
 */

#define SPI_TIMEOUT_MS 100
#define RADIO_FREQUENCY_HZ 915000000

static void waitUntilReadyRadio(void)
{
  while (HAL_GPIO_ReadPin(lr2021_busy_port, lr2021_busy_pin) == HAL_GPIO_PIN_SET)
  {
    // Wait for BUSY
  }
}

static void resetRadio(void)
{
  HAL_GPIO_WritePin(lr2021_nrst_port, lr2021_nrst_pin, HAL_GPIO_PIN_RESET);
  HAL_Delay(1);
  HAL_GPIO_WritePin(lr2021_nrst_port, lr2021_nrst_pin, HAL_GPIO_PIN_SET);

  // Ensure NSS is pulled high
  HAL_GPIO_WritePin(lr2021_nss_port, lr2021_nss_pin, HAL_GPIO_PIN_SET);

  waitUntilReadyRadio();
}

// Args must include opcode bytes
static hal_status_t writeCommandToRadio(uint8_t args[], uint8_t rxData[], uint32_t len)
{
  waitUntilReadyRadio();

  HAL_GPIO_WritePin(lr2021_nss_port, lr2021_nss_pin, HAL_GPIO_PIN_RESET);

  hal_status_t res = HAL_SPI_TransmitReceive(lr2021_spi, args, rxData, len, SPI_TIMEOUT_MS);

  HAL_GPIO_WritePin(lr2021_nss_port, lr2021_nss_pin, HAL_GPIO_PIN_SET);

  if (res != HAL_OK)
  {
    return res;
  }

  waitUntilReadyRadio();

  return res;
}

hal_status_t initRadio(void)
{
  resetRadio();

  // Configure XOSC Trim -> XTA and XTB capacitance to 16 pF
  uint8_t xoscTrimArgs[] = {0x01, 0x31, 0x0A, 0x0A};
  uint8_t xoscTrimRx[4];

  hal_status_t res = writeCommandToRadio(xoscTrimArgs, xoscTrimRx, 4);
  
  if (res != HAL_OK)
  {
    return res;
  }

  // Configure radio frequency to RADIO_FREQUENCY_HZ

  return HAL_OK;
}