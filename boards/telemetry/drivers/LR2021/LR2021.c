#include "LR2021.h"
#include "port.h"

static void resetRadio()
{
  HAL_GPIO_WritePin(lr2021_nrst_port, lr2021_nrst_pin, HAL_GPIO_PIN_RESET);
  HAL_Delay(1);
  HAL_GPIO_WritePin(lr2021_nrst_port, lr2021_nrst_pin, HAL_GPIO_PIN_SET);

  while (HAL_GPIO_ReadPin(lr2021_busy_port, lr2021_busy_pin) == HAL_GPIO_PIN_SET)
  {
    // Wait for start-up and boot calibration to be completed
  }
}

void initRadio()
{
  resetRadio();
}