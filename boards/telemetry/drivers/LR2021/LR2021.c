#include "LR2021.h"
#include <stdint.h>

/*
 * All functions here are blocking and that should be kept in mind when calling them in shared_main.c
 *
 * TODO - Add timeout to while loops to prevent infinite loops
 */

#define SPI_TIMEOUT_MS 100
#define RADIO_FREQUENCY_HZ (uint32_t) 915000000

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

hal_status_t clearIrqRadio(void)
{
  uint8_t clearIrqArgs[] = {0x01, 0x16, 0x00, 0x04, 0x00, 0x00};
  uint8_t clearIrqRx[6];

  return writeCommandToRadio(clearIrqArgs, clearIrqRx, 6);
}

hal_status_t initRadio(void)
{
  resetRadio();

  hal_status_t ret;

  // Configure XOSC Trim -> XTA and XTB capacitance to 16 pF
  uint8_t xoscTrimArgs[] = {0x01, 0x31, 0x0A, 0x0A};
  uint8_t xoscTrimRx[4];

  ret = writeCommandToRadio(xoscTrimArgs, xoscTrimRx, 4);
  
  if (ret != HAL_OK)
  {
    return ret;
  }

  // Configure radio frequency to RADIO_FREQUENCY_HZ
  uint8_t rfFrequencyArgs[] = {
    0x02, 
    0x00, 
    (uint8_t)(RADIO_FREQUENCY_HZ >> 24), 
    (uint8_t)((RADIO_FREQUENCY_HZ >> 16) & 0xFF), 
    (uint8_t)((RADIO_FREQUENCY_HZ >> 8) & 0xFF), 
    (uint8_t)(RADIO_FREQUENCY_HZ & 0xFF)
  };

  uint8_t rfFrequencyRx[6];

  ret = writeCommandToRadio(rfFrequencyArgs, rfFrequencyRx, 6);

  if (ret != HAL_OK)
  {
    return ret;
  }

  // Set PA config -> LF PA (sub-GHz frequency range), 22 dBm targeted power
  uint8_t paConfigArgs[] = {0x02, 0x02, 0x00, (uint8_t)((0x07 << 4) | 6), 0x10};
  uint8_t paConfigRx[5];

  ret = writeCommandToRadio(paConfigArgs, paConfigRx, 5);

  if (ret != HAL_OK)
  {
    return ret;
  }

  // Configure DIO5 as an IRQ pin and connect it to the RxDone IRQ
  uint8_t dioFunctionArgs[] = {0x01, 0x12, 0x05, (uint8_t)((0x01 << 4) | 0x02)};
  uint8_t dioFunctionRx[4];

  ret = writeCommandToRadio(dioFunctionArgs, dioFunctionRx, 4);

  if (ret != HAL_OK)
  {
    return ret;
  }

  uint8_t dioIrqArgs[] = {0x01, 0x15, 0x05, 0x00, 0x04, 0x00, 0x00};
  uint8_t dioIrqRx[7];

  ret = writeCommandToRadio(dioIrqArgs, dioIrqRx, 7);

  if (ret != HAL_OK)
  {
    return ret;
  }

  // Configure FLRC modulation

  return HAL_OK;
}