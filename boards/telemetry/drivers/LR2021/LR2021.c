#include "LR2021.h"
#include <stdint.h>

/*
 * All functions here are blocking and that should be kept in mind when calling them in shared_main.c
 *
 * TODO - Add timeout to while loops to prevent infinite loops
 * TODO - Add error checking to command return values
 */

#define SPI_TIMEOUT_MS 100
#define RADIO_FREQUENCY_HZ (uint32_t) 915000000
#define RADIO_FLRC_PAYLOAD_LENGTH_BYTES 17
#define RADIO_FLRC_SYNCWORD 0x1ACFFC1D
#define RADIO_TX_TIMEOUT_MS 100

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
  uint8_t clearIrqArgs[] = {0x01, 0x16, 0x00, 0x2C, 0x00, 0x00};
  uint8_t clearIrqRx[6];

  return writeCommandToRadio(clearIrqArgs, clearIrqRx, 6);
}

hal_status_t getAndClearIrqsRadio(uint32_t *irqs)
{
  hal_status_t ret;

  uint8_t getClearIrqsArgs[] = {0x01, 0x17};
  uint8_t getClearIrqsRx[2];
  
  ret = writeCommandToRadio(getClearIrqsArgs, getClearIrqsRx, 2);

  if (ret != HAL_OK)
  {
    return ret;
  }

  uint8_t getClearIrqsDummyArgs[] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  uint8_t getClearIrqsDataRx[6];

  ret = writeCommandToRadio(getClearIrqsDummyArgs, getClearIrqsDataRx, 6);

  if (ret != HAL_OK)
  {
    return ret;
  }

  *irqs = (uint32_t)(((uint32_t)getClearIrqsDataRx[2] << 24) |
          ((uint32_t)getClearIrqsDataRx[3] << 16) |
          ((uint32_t)getClearIrqsDataRx[4] << 8) |
          getClearIrqsDataRx[5]);

  return HAL_OK;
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

  // Configure DIO5 as an IRQ pin and connect it to the RxDone, TxDone and Timeout IRQs
  uint8_t dioFunctionArgs[] = {0x01, 0x12, 0x05, (uint8_t)((0x01 << 4) | 0x02)};
  uint8_t dioFunctionRx[4];

  ret = writeCommandToRadio(dioFunctionArgs, dioFunctionRx, 4);

  if (ret != HAL_OK)
  {
    return ret;
  }

  uint8_t dioIrqArgs[] = {0x01, 0x15, 0x05, 0x00, 0x2C, 0x00, 0x00};
  uint8_t dioIrqRx[7];

  ret = writeCommandToRadio(dioIrqArgs, dioIrqRx, 7);

  if (ret != HAL_OK)
  {
    return ret;
  }

  // Set packet type to FLRC
  uint8_t packetTypeArgs[] = {0x02, 0x07, 0x05};
  uint8_t packetTypeRx[3];

  ret = writeCommandToRadio(packetTypeArgs, packetTypeRx, 3);

  if (ret != HAL_OK)
  {
    return ret;
  }

  /*
   * Set FLRC modulation parameters:
   * - 1.3 Mbps raw bit rate, 1.2 MHz Bandwidth (FLRC_BR_1_300_BW_1_2),
   * - 3/4 FEC coding rate resulting in 975 kbps effective bit rate,
   * - Gaussian filter enabled with 0.5 filtering effort (pulse_shape = 0x05)
   */

  uint8_t flrcModulationArgs[] = {0x02, 0x48, 0x02, (uint8_t)((0x01 << 4) | 0x05)};
  uint8_t flrcModulationRx[4];

  ret = writeCommandToRadio(flrcModulationArgs, flrcModulationRx, 4);

  if (ret != HAL_OK)
  {
    return ret;
  }

  /*
   * Set FLRC packet parameters:
   * - 16 bit AGC preamble (agc_pbl_len = 0x03)
   * - 4 byte syncword length (sync_len = 0x02)
   * - Use syncword 1 for Tx operations (sync_tx = 0x01)
   * - Modem looks for the first specified syncword to detect packet synchronization (sync_match = 0x01)
   * - Fixed payload length (pkt_format = 0x01)
   * - 16 bit CRC length (Crc = 0x01)
   * - RADIO_FLRC_PAYLOAD_LENGTH_BYTES byte payload (pld_len = RADIO_FLRC_PAYLOAD_LENGTH_BYTES)
   */

  uint8_t flrcPacketArgs[] = {
    0x02,
    0x49,
    (uint8_t)((0x03 << 2) | 0x02),
    (uint8_t)((0x01 << 6) | (0x01 << 3) | (0x01 << 2) | 0x01),
    (uint8_t)((RADIO_FLRC_PAYLOAD_LENGTH_BYTES >> 8) & 0xFF),
    (uint8_t)(RADIO_FLRC_PAYLOAD_LENGTH_BYTES & 0xFF)
  };
  uint8_t flrcPacketRx[6];

  ret = writeCommandToRadio(flrcPacketArgs, flrcPacketRx, 6);

  if (ret != HAL_OK)
  {
    return ret;
  }

  /*
   * Configure FLRC syncword:
   * - 1 correlator used (sw_num = 0x01)
   * - Syncword is RADIO_FLRC_SYNCWORD (Syncword = RADIO_FLRC_SYNCWORD)
   */

  uint8_t flrcSyncwordArgs[] = {
    0x02,
    0x4C,
    0x01,
    (uint8_t)((RADIO_FLRC_SYNCWORD >> 24) & 0xFF),
    (uint8_t)((RADIO_FLRC_SYNCWORD >> 16) & 0xFF),
    (uint8_t)((RADIO_FLRC_SYNCWORD >> 8) & 0xFF),
    (uint8_t)(RADIO_FLRC_SYNCWORD & 0xFF)
  };
  uint8_t flrcSyncwordRx[7];

  ret = writeCommandToRadio(flrcSyncwordArgs, flrcSyncwordRx, 7);

  if (ret != HAL_OK)
  {
    return ret;
  }

  // Set rxpath to LF path (rx_path = 0x00)
  uint8_t rxPathArgs[] = {0x02, 0x01, 0x00};
  uint8_t rxPathRx[3];

  ret = writeCommandToRadio(rxPathArgs, rxPathRx, 3);

  if (ret != HAL_OK)
  {
    return ret;
  }

  // Configure tx parameters -> 22 dBm output power (tx_power = 0x2C), 16 us PA ramp time (ramp_time = 0x03)
  uint8_t txParametersArgs[] = {0x02, 0x03, 0x2C, 0x03};
  uint8_t txParametersRx[4];

  ret = writeCommandToRadio(txParametersArgs, txParametersRx, 4);
  
  if (ret != HAL_OK)
  {
    return ret;
  }

  // Set rx and tx fallback to FS mode for fast switching between modes
  uint8_t rxtxFallbackModeArgs[] = {0x02, 0x06, 0x03};
  uint8_t rxtxFallbackModeRx[3];

  ret = writeCommandToRadio(rxtxFallbackModeArgs, rxtxFallbackModeRx, 3);

  if (ret != HAL_OK)
  {
    return ret;
  }

  // Run calibration and calibfe
  uint8_t calibrateArgs[] = {0x01, 0x22, 0x6F};
  uint8_t calibrateRx[3];

  ret = writeCommandToRadio(calibrateArgs, calibrateRx, 3);

  if (ret != HAL_OK)
  {
    return ret;
  }

  uint8_t calibFeArgs[] = {0x01, 0x23};
  uint8_t calibFeRx[2];

  ret = writeCommandToRadio(calibFeArgs, calibFeRx, 2);

  if (ret != HAL_OK)
  {
    return ret;
  }

  return HAL_OK;
}

/*
 * Length of data must be RADIO_FLRC_PAYLOAD_LENGTH_BYTES.
 * Note that this function returns before the transmission necessarily completes.
 * Use the IRQ for TX_DONE for a signal when the TX finishes.
 */
hal_status_t transmitDataRadio(uint8_t data[])
{
  // Write to the radio tx FIFO
  uint8_t writeTxFifoArgs[RADIO_FLRC_PAYLOAD_LENGTH_BYTES + 2];
  uint8_t writeTxFifoRx[RADIO_FLRC_PAYLOAD_LENGTH_BYTES + 2];
  hal_status_t ret;

  writeTxFifoArgs[0] = 0x00;
  writeTxFifoArgs[1] = 0x02;

  for (int i = 0; i < RADIO_FLRC_PAYLOAD_LENGTH_BYTES; i++)
  {
    writeTxFifoArgs[i + 2] = data[i];
  }

  ret = writeCommandToRadio(writeTxFifoArgs, writeTxFifoRx, RADIO_FLRC_PAYLOAD_LENGTH_BYTES + 2);

  if (ret != HAL_OK)
  {
    return ret;
  }

  // Set tx
  uint32_t txTimeoutTicks = (uint32_t)((RADIO_TX_TIMEOUT_MS * 0.001) / 0.00003051757);
  uint8_t setTxArgs[] = {
    0x02,
    0x0D,
    (uint8_t)((txTimeoutTicks >> 16) & 0xFF),
    (uint8_t)((txTimeoutTicks >> 8) & 0xFF),
    (uint8_t)(txTimeoutTicks & 0xFF)
  };
  uint8_t setTxRx[5];

  ret = writeCommandToRadio(setTxArgs, setTxRx, 5);

  return ret;
}

hal_status_t setRxRadio(void)
{
  uint8_t setRxArgs[] = {0x02, 0x0C, 0xFF, 0xFF, 0xFF};
  uint8_t setRxRx[5];

  return writeCommandToRadio(setRxArgs, setRxRx, 5);
}

// Length of data must be RADIO_FLRC_PAYLOAD_LENGTH_BYTES
hal_status_t readRxFifoRadio(uint8_t data[])
{
  uint8_t readRxFifoArgs[RADIO_FLRC_PAYLOAD_LENGTH_BYTES + 2] = {0};
  uint8_t readRxFifoRx[RADIO_FLRC_PAYLOAD_LENGTH_BYTES + 2];

  readRxFifoArgs[0] = 0x00;
  readRxFifoArgs[1] = 0x01;

  hal_status_t ret = writeCommandToRadio(readRxFifoArgs, readRxFifoRx, RADIO_FLRC_PAYLOAD_LENGTH_BYTES + 2);

  if (ret != HAL_OK)
  {
    return ret;
  }

  for (int i = 0; i < (int)RADIO_FLRC_PAYLOAD_LENGTH_BYTES; i++)
  {
    data[i] = readRxFifoRx[i + 2];
  }

  return HAL_OK;
}