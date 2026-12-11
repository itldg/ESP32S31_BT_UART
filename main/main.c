#include "ldg_bt.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

void app_main(void)
{
  ldg_bt_start();

  while (1)
  {
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}
