#include "debug.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "commonDef.h"
#include "hal/uart_types.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "debug";

#define JF_UART_NUM       DEBUG_UART_NUM
#define JF_TX_BUF_SIZE    256
#define JF_BAUD           115200

static const uint8_t jfTail[4] = {0x00, 0x00, 0x80, 0x7F};

void debugInit(void)
{
    uart_config_t uartCfg = {
        .baud_rate = JF_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(JF_UART_NUM, JF_TX_BUF_SIZE, 0, 0, NULL, 0);
    uart_param_config(JF_UART_NUM, &uartCfg);
    uart_set_pin(JF_UART_NUM, DEBUG_UART_TX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    ESP_LOGI(TAG, "init done, UART%d TX=GPIO%d", JF_UART_NUM, DEBUG_UART_TX);
}

void debugLog(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    char buf[128];
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    ESP_LOGI(TAG, "%s", buf);
}

void debugSendFrame(const float *data, uint8_t count)
{
    uart_write_bytes(JF_UART_NUM, (const char *)data, count * sizeof(float));
    uart_write_bytes(JF_UART_NUM, (const char *)jfTail, sizeof(jfTail));
}
