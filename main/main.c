/*                              
可用gpio
低位组: GPIO 1, 2, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 21
高位组: GPIO 38, 39, 40, 41, 42, 47
 */




#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_camera.h"      
#include "my_ov7670.h"
#include "driver/usb_serial_jtag.h"

static const char *TAG = "MAIN";

void app_main(void)
{
    // 配置 USB Serial JTAG 驱动。
    // 使用较大的 TX 缓冲区来平滑大数据量的发送。
    usb_serial_jtag_driver_config_t jtag_config = {
        .tx_buffer_size = 16384, // 16KB 缓存
        .rx_buffer_size = 1024,
    };
    
    // 如果系统已经占用了，先尝试卸载（防止冲突）
    usb_serial_jtag_driver_uninstall(); 
    if (usb_serial_jtag_driver_install(&jtag_config) != ESP_OK) {
        return;
    }

    // 严禁任何日志输出，防止污染数据流
    esp_log_level_set("*", ESP_LOG_NONE);

    if (ov7670_init() != ESP_OK) {
        return;
    }
    
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        ESP_LOGI(TAG, "Configuring OV7670 sensor (with safety checks)...");
        
        // 增加函数指针判空检查，防止驱动未实现相关功能导致的 _invalid_pc 崩溃
        if (s->set_colorbar) { s->set_colorbar(s, 0); vTaskDelay(pdMS_TO_TICKS(50)); }
        
        if (s->set_whitebal) { s->set_whitebal(s, 1); vTaskDelay(pdMS_TO_TICKS(50)); }
        if (s->set_gain_ctrl) { s->set_gain_ctrl(s, 1); vTaskDelay(pdMS_TO_TICKS(50)); }
        if (s->set_exposure_ctrl) { s->set_exposure_ctrl(s, 1); vTaskDelay(pdMS_TO_TICKS(50)); }

        if (s->set_brightness) { s->set_brightness(s, 0x00); vTaskDelay(pdMS_TO_TICKS(50)); }
        // 对比度：默认0x40，降低到0x30减少分层
        if (s->set_contrast) { s->set_contrast(s, 0x40); vTaskDelay(pdMS_TO_TICKS(50)); }
        // 饱和度：默认0x60，降低到0x40减少溢出
        if (s->set_saturation) { s->set_saturation(s, 0x60); vTaskDelay(pdMS_TO_TICKS(50)); }

        if (s->set_hmirror) { s->set_hmirror(s, 0); vTaskDelay(pdMS_TO_TICKS(50)); }
        if (s->set_vflip) { s->set_vflip(s, 0); vTaskDelay(pdMS_TO_TICKS(50)); }

        // --- 仅调低刷新率 (CLKRC, 0x11) --- 
        // 0x01: 2分频, 0x03: 4分频, 0x07: 8分频
        // 分频越高，PCLK越低，传输越稳，单帧曝光时间越长
        if (s->set_reg) {
            s->set_reg(s, 0x11, 0x3F, 0x01); 
        }
        
        // 【解决噪点关键方案 1】测试模式
        // 如果你还是觉得噪点多，请把下面的 0 改成 1 开启彩条测试模式。
        // 如果开启彩条后画面清晰，说明是摄像头感光芯片或光线问题；
        // 如果开启彩条依然有噪点（花屏），说明是 PCLK/数据线 干扰或时序问题。
        if (s->set_colorbar) { s->set_colorbar(s, 0); } 

        ESP_LOGI(TAG, "Safe configuration complete. Starting warm-up...");
        for(int i=0; i<5; i++){
            ESP_LOGI(TAG, "Fetching warm-up frame %d...", i);
            camera_fb_t *tfb = esp_camera_fb_get();
            if(tfb) {
                ESP_LOGI(TAG, "Frame %d OK (len: %zu)", i, tfb->len);
                esp_camera_fb_return(tfb);
            } else {
                ESP_LOGW(TAG, "Frame %d TIMEOUT!", i);
            }
        }
    }

    ESP_LOGI(TAG, "Ready for Stream! Connect your Python script now...");
    
    while (1) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (fb) {
            // 简化协议头，避开 0xFF 等可能触发某些终端控制序列的字符
            uint8_t head[] = {0xAA, 0xBB, 0xCC, 0xDD, 0x00, 0x11, 0x22, 0x33};
            uint8_t tail[] = {0x33, 0x22, 0x11, 0x00, 0xDD, 0xCC, 0xBB, 0xAA};
            uint32_t len = fb->len;

            // 1. 发送头
            usb_serial_jtag_write_bytes(head, 8, pdMS_TO_TICKS(10));
            // 2. 发送长度 (4 字节)
            usb_serial_jtag_write_bytes((uint8_t*)&len, 4, pdMS_TO_TICKS(10));
            // 3. 分块发送图像数据，防止阻塞太久
            size_t sent = 0;
            while(sent < fb->len) {
                size_t chunk = (fb->len - sent) > 1024 ? 1024 : (fb->len - sent);
                int res = usb_serial_jtag_write_bytes(fb->buf + sent, chunk, pdMS_TO_TICKS(100));
                if (res < 0) break; // 发生错误
                sent += res;
            }
            // 4. 发送尾
            usb_serial_jtag_write_bytes(tail, 8, pdMS_TO_TICKS(10));
            
            esp_camera_fb_return(fb);
        }
        // 不需要很长的 Delay，USB 速度很快
        vTaskDelay(pdMS_TO_TICKS(10)); 
    }
}
