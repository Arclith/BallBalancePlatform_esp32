#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_camera.h"
#include "my_ov7670.h"
#include "esp_log.h"
#include "driver/gpio.h"

static const char *TAG = "OV7670_DRV";

// 引脚宏定义 (统一在此维护)
#define CAM_PIN_PWDN    47  // 功耗控制 (Power Down)
#define CAM_PIN_RESET   38  // 复位引脚 (Reset)
#define CAM_PIN_XCLK    39  // 外部主时钟 (System Clock Input)
#define CAM_PIN_SIOD    41  // SCCB 数据 (I2C SDA)
#define CAM_PIN_SIOC    2   // SCCB 时钟 (I2C SCL)

#define CAM_PIN_D7      18  // 数据线 D7
#define CAM_PIN_D6      17  // 数据线 D6
#define CAM_PIN_D5      16  // 数据线 D5
#define CAM_PIN_D4      15  // 数据线 D4
#define CAM_PIN_D3      7   // 数据线 D3
#define CAM_PIN_D2      6   // 数据线 D2
#define CAM_PIN_D1      5   // 数据线 D1
#define CAM_PIN_D0      4   // 数据线 D0
#define CAM_PIN_VSYNC   1   // 场同步信号 (Vertical Sync)
#define CAM_PIN_HREF    40  // 行同步信号 (Horizontal Reference)
#define CAM_PIN_PCLK    42  // 像素时钟 (Pixel Clock)

/**
 * @brief 使用官方 esp32-camera 驱动初始化 OV7670
 */
esp_err_t ov7670_init(void)
{
    // 1. 之前你自己写的 I2C 初始化有 ACK，是因为你手动控制了 STOP。
    // 我们在这里强制官方驱动进入“软件模拟”或者“强制 STOP”模式。
    
    camera_config_t config = {
        .pin_pwdn = CAM_PIN_PWDN,
        .pin_reset = CAM_PIN_RESET,
        .pin_xclk = CAM_PIN_XCLK,
        .pin_sccb_sda = CAM_PIN_SIOD,
        .pin_sccb_scl = CAM_PIN_SIOC,

        .pin_d7 = CAM_PIN_D7,
        .pin_d6 = CAM_PIN_D6,
        .pin_d5 = CAM_PIN_D5,
        .pin_d4 = CAM_PIN_D4,
        .pin_d3 = CAM_PIN_D3,
        .pin_d2 = CAM_PIN_D2,
        .pin_d1 = CAM_PIN_D1,
        .pin_d0 = CAM_PIN_D0,
        .pin_vsync = CAM_PIN_VSYNC,
        .pin_href = CAM_PIN_HREF,
        .pin_pclk = CAM_PIN_PCLK,

        .xclk_freq_hz = 10000000, // 降低到 10MHz 确保信号稳定性，排除 DMA 性能问题
        
        .sccb_i2c_port = -1, 

        .pixel_format = PIXFORMAT_RGB565,
        .frame_size = FRAMESIZE_QVGA, // 恢复为小分辨率 QVGA (320x240)
        .fb_count = 2,
        .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
    };

    // 【核心修改 2】
    // 官方驱动在扫描时非常快，OV7670 可能还没准备好。
    // 我们手动做一次硬复位，确保时序。
    gpio_config_t rst_conf = {
        .pin_bit_mask = (1ULL << CAM_PIN_RESET) | (1ULL << CAM_PIN_PWDN),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&rst_conf);
    
    gpio_set_level(CAM_PIN_PWDN, 0); // 正常模式
    gpio_set_level(CAM_PIN_RESET, 0); // 复位
    vTaskDelay(pdMS_TO_TICKS(100));     // 给够时间
    gpio_set_level(CAM_PIN_RESET, 1); // 释放复位
    vTaskDelay(pdMS_TO_TICKS(100));

    return esp_camera_init(&config);
}