#include "ldg_internal.h"

#include <string.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#define TAG "ldg_uart"

#define LDG_UART_PORT UART_NUM_1
#define LDG_UART_RX_BUF 2048
#define LDG_UART_TX_BUF 4096

/* 状态行合并窗口: 连续输出的多行攒在一起一次写出去, 避免被串口工具按空闲超时分包 */
#define LDG_TX_STAGE_SIZE 512
#define LDG_TX_STAGE_IDLE_MS 30

#ifndef CONFIG_LDG_BT_UART_TX_GPIO
#define CONFIG_LDG_BT_UART_TX_GPIO 21
#endif
#ifndef CONFIG_LDG_BT_UART_RX_GPIO
#define CONFIG_LDG_BT_UART_RX_GPIO 20
#endif

static SemaphoreHandle_t s_tx_mutex;
static bool s_driver_installed;

static uint8_t s_stage[LDG_TX_STAGE_SIZE];
static size_t s_stage_len;
static SemaphoreHandle_t s_stage_mutex;
static TaskHandle_t s_stage_task;

static void tx_stage_task(void *arg);

static uart_config_t uart_config_from_params(void)
{
  uart_config_t cfg = {
      .baud_rate = ldg_baud_to_value(g_ldg.baud),
      .data_bits = UART_DATA_8_BITS,
      .parity = UART_PARITY_DISABLE,
      .stop_bits = UART_STOP_BITS_1,
      .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
      .source_clk = UART_SCLK_DEFAULT,
  };

  if (g_ldg.parity == 1)
  {
    cfg.parity = UART_PARITY_ODD;
  }
  else if (g_ldg.parity == 2)
  {
    cfg.parity = UART_PARITY_EVEN;
  }
  return cfg;
}

static void uart_rx_task(void *arg)
{
  (void)arg;
  uint8_t buf[256];
  while (1)
  {
    int len = uart_read_bytes(LDG_UART_PORT, buf, sizeof(buf), pdMS_TO_TICKS(20));
    if (len > 0)
    {
      ldg_at_uart_rx(buf, (size_t)len);
    }
    else
    {
      vTaskDelay(1);
    }
  }
}

void ldg_uart_init(void)
{
  s_tx_mutex = xSemaphoreCreateMutex();
  s_stage_mutex = xSemaphoreCreateMutex();

  uart_config_t cfg = uart_config_from_params();
  ESP_ERROR_CHECK(uart_driver_install(LDG_UART_PORT, LDG_UART_RX_BUF, LDG_UART_TX_BUF, 0, NULL, 0));
  ESP_ERROR_CHECK(uart_param_config(LDG_UART_PORT, &cfg));
  ESP_ERROR_CHECK(uart_set_pin(LDG_UART_PORT,
                               CONFIG_LDG_BT_UART_TX_GPIO,
                               CONFIG_LDG_BT_UART_RX_GPIO,
                               UART_PIN_NO_CHANGE,
                               UART_PIN_NO_CHANGE));
  s_driver_installed = true;

  xTaskCreate(uart_rx_task, "ldg_uart_rx", 4096, NULL, 10, NULL);
  xTaskCreate(tx_stage_task, "ldg_uart_tx", 4096, NULL, 9, &s_stage_task);

  ESP_LOGI(TAG, "UART%d started: TX=%d RX=%d %d/8%c1",
           LDG_UART_PORT,
           CONFIG_LDG_BT_UART_TX_GPIO,
           CONFIG_LDG_BT_UART_RX_GPIO,
           ldg_baud_to_value(g_ldg.baud),
           g_ldg.parity == 0 ? 'N' : (g_ldg.parity == 1 ? 'O' : 'E'));
}

static void uart_tx_raw(const uint8_t *data, size_t len)
{
  if (s_tx_mutex != NULL)
  {
    xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
  }

  size_t written = 0;
  while (written < len)
  {
    int ret = uart_write_bytes(LDG_UART_PORT, (const char *)data + written, len - written);
    if (ret <= 0)
    {
      break;
    }
    written += (size_t)ret;
  }

  if (s_tx_mutex != NULL)
  {
    xSemaphoreGive(s_tx_mutex);
  }
}

/* 把暂存区的内容立即写出去: 先在锁内拷出, 再在锁外发送, 避免发送期间卡住其它任务 */
static void stage_flush(void)
{
  uint8_t tmp[LDG_TX_STAGE_SIZE];
  size_t len = 0;

  if (s_stage_mutex != NULL)
  {
    xSemaphoreTake(s_stage_mutex, portMAX_DELAY);
  }
  len = s_stage_len;
  if (len > 0)
  {
    memcpy(tmp, s_stage, len);
    s_stage_len = 0;
  }
  if (s_stage_mutex != NULL)
  {
    xSemaphoreGive(s_stage_mutex);
  }

  if (len > 0)
  {
    uart_tx_raw(tmp, len);
  }
}

/* 空闲 LDG_TX_STAGE_IDLE_MS 后统一写出, 一次 uart_write_bytes 形成一段连续字节流 */
static void tx_stage_task(void *arg)
{
  (void)arg;
  while (1)
  {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    for (;;)
    {
      vTaskDelay(pdMS_TO_TICKS(LDG_TX_STAGE_IDLE_MS));
      if (ulTaskNotifyTake(pdTRUE, 0) == 0)
      {
        break; /* 安静了一个窗口: 可以整段发出了 */
      }
    }
    stage_flush();
  }
}

void ldg_uart_write(const uint8_t *data, size_t len)
{
  if (!s_driver_installed || data == NULL || len == 0)
  {
    return;
  }

  /* 立即回包: 先把攒着的状态行发掉, 保证先后顺序 */
  stage_flush();
  uart_tx_raw(data, len);
}

void ldg_uart_write_staged(const uint8_t *data, size_t len)
{
  if (!s_driver_installed || data == NULL || len == 0)
  {
    return;
  }

  if (len > sizeof(s_stage))
  {
    stage_flush();
    uart_tx_raw(data, len);
    return;
  }

  /* 空间不够先冲一次 (在锁外发送), 再重新尝试放入 */
  if (s_stage_mutex != NULL)
  {
    xSemaphoreTake(s_stage_mutex, portMAX_DELAY);
  }
  bool full = (s_stage_len + len > sizeof(s_stage));
  if (s_stage_mutex != NULL)
  {
    xSemaphoreGive(s_stage_mutex);
  }
  if (full)
  {
    stage_flush();
  }

  if (s_stage_mutex != NULL)
  {
    xSemaphoreTake(s_stage_mutex, portMAX_DELAY);
  }
  if (s_stage_len + len <= sizeof(s_stage))
  {
    memcpy(s_stage + s_stage_len, data, len);
    s_stage_len += len;
    len = 0;
  }
  if (s_stage_mutex != NULL)
  {
    xSemaphoreGive(s_stage_mutex);
  }

  if (len > 0)
  {
    /* 极端并发下仍放不下: 直接发, 不丢数据 */
    uart_tx_raw(data, len);
  }

  if (s_stage_task != NULL)
  {
    xTaskNotifyGive(s_stage_task);
  }
}

void ldg_uart_apply_config(void)
{
  if (!s_driver_installed)
  {
    return;
  }

  stage_flush();

  if (s_tx_mutex != NULL)
  {
    xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
  }

  uart_wait_tx_done(LDG_UART_PORT, pdMS_TO_TICKS(500));
  uart_config_t cfg = uart_config_from_params();
  esp_err_t err = uart_param_config(LDG_UART_PORT, &cfg);
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "apply UART config failed: %s", esp_err_to_name(err));
  }

  if (s_tx_mutex != NULL)
  {
    xSemaphoreGive(s_tx_mutex);
  }
}
