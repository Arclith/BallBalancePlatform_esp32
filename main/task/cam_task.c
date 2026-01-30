#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_camera.h"      
#include "my_ov7670.h"
#include "driver/gpio.h"
#include "esp_timer.h" 
#include "tft.h"
#include "esp_heap_caps.h"
#include <assert.h>

// 使用 GCC 向量扩展，128-bit 向量（4 x 32-bit）用于并行处理 4 个像素
typedef uint32_t v4u32 __attribute__((vector_size(16)));

static const char *TAG = "cam_task";
#define LOG_LOCAL_LEVEL ESP_LOG_DEBUG
#include "esp_log.h"

volatile uint8_t *p = NULL;

void cal_frame_rate(){

    static uint32_t frame_count = 0;
    static uint64_t start_time = 0;
    
    if (frame_count == 0) {
        start_time = esp_timer_get_time();
    }
    
    frame_count++;
    
    if (frame_count % 10 == 0) {
        uint64_t current_time = esp_timer_get_time();
        uint64_t elapsed_us = current_time - start_time;
        float fps = (frame_count * 1000000.0f) / elapsed_us;
        ESP_LOGI(TAG, "Current FPS: %.2f (frames: %lu, time: %.2f ms)", 
                fps, frame_count, elapsed_us / 1000.0f);
                
        // 重置计数器
        frame_count = 0;
        start_time = current_time;
    }
}

void rgb565_to_binary(uint8_t *buf, uint16_t *binary, int width, int height, uint8_t threshold) {
    uint16_t *img = (uint16_t *)buf;
    uint32_t cnt1 = 999,cnt2 = 99990,cnt3=9990,cnt4=9990;
    int total = width * height;
    int i = 0;
    // 每次处理 8 个像素（128-bit 向量，8 x 16-bit），系数基于 RGB565 直接计算
    typedef uint16_t v8u16 __attribute__((vector_size(16)));
    const v8u16 cr = {630,630,630,630,630,630,630,630};
    const v8u16 cg = {608,608,608,608,608,608,608,608};
    const v8u16 cb = {240,240,240,240,240,240,240,240};
    for(; i + 7 < total; i += 8) {
        uint32_t cnt41 = xthal_get_ccount();
        uint16_t p0 = img[i+0];
        uint16_t p1 = img[i+1];
        uint16_t p2 = img[i+2];
        uint16_t p3 = img[i+3];
        uint16_t p4 = img[i+4];
        uint16_t p5 = img[i+5];
        uint16_t p6 = img[i+6];
        uint16_t p7 = img[i+7];
        uint32_t cnt42 = xthal_get_ccount();
        cnt4 += cnt42 - cnt41;

        uint32_t cnt21 = xthal_get_ccount();
        // 字节交换
        p0 = (p0 >> 8) | (p0 << 8);
        p1 = (p1 >> 8) | (p1 << 8);
        p2 = (p2 >> 8) | (p2 << 8);
        p3 = (p3 >> 8) | (p3 << 8);
        p4 = (p4 >> 8) | (p4 << 8);
        p5 = (p5 >> 8) | (p5 << 8);
        p6 = (p6 >> 8) | (p6 << 8);
        p7 = (p7 >> 8) | (p7 << 8);

        uint16_t rr[8], gg[8], bb[8];
        rr[0] = (p0 >> 11) & 0x1F; rr[1] = (p1 >> 11) & 0x1F; rr[2] = (p2 >> 11) & 0x1F; rr[3] = (p3 >> 11) & 0x1F;
        rr[4] = (p4 >> 11) & 0x1F; rr[5] = (p5 >> 11) & 0x1F; rr[6] = (p6 >> 11) & 0x1F; rr[7] = (p7 >> 11) & 0x1F;

        gg[0] = (p0 >> 5) & 0x3F; gg[1] = (p1 >> 5) & 0x3F; gg[2] = (p2 >> 5) & 0x3F; gg[3] = (p3 >> 5) & 0x3F;
        gg[4] = (p4 >> 5) & 0x3F; gg[5] = (p5 >> 5) & 0x3F; gg[6] = (p6 >> 5) & 0x3F; gg[7] = (p7 >> 5) & 0x3F;

        bb[0] = p0 & 0x1F; bb[1] = p1 & 0x1F; bb[2] = p2 & 0x1F; bb[3] = p3 & 0x1F;
        bb[4] = p4 & 0x1F; bb[5] = p5 & 0x1F; bb[6] = p6 & 0x1F; bb[7] = p7 & 0x1F;

        uint32_t cnt22 = xthal_get_ccount();
        cnt2 += cnt22 - cnt21;

        uint32_t cnt31 = xthal_get_ccount();
        v8u16 vr = *(v8u16*)rr;
        v8u16 vg = *(v8u16*)gg;
        v8u16 vb = *(v8u16*)bb;

        v8u16 sum = vr * cr + vg * cg + vb * cb;
        sum = sum >> 8;
        uint16_t out[8];
        *(v8u16*)out = sum;
        // 二值化并写回
        for(int j = 0; j < 8; j++) {
            binary[i + j] = (out[j] >= threshold) ? 0xFFFF : 0x0000;
        }
        uint32_t cnt32 = xthal_get_ccount();
        cnt3 += cnt32 - cnt31;

        uint32_t cnt11 = xthal_get_ccount();
        uint32_t cnt12 = xthal_get_ccount();
        cnt1 += (cnt12 - cnt11);
    }

    // 处理尾部像素
    for(; i < total; i++) {
        uint32_t cnt41 = xthal_get_ccount();
        uint16_t pixel = img[i];
        uint32_t cnt42 = xthal_get_ccount();
        cnt4 += cnt42 - cnt41;
        uint32_t cnt21 = xthal_get_ccount();
        pixel = (pixel >> 8) | (pixel << 8);
        uint8_t r5 = (pixel >> 11) & 0x1F; // 5位红色
        uint8_t g6 = (pixel >> 5)  & 0x3F; // 6位绿色
        uint8_t b5 = pixel & 0x1F;         // 5位蓝色

        uint32_t cnt22 = xthal_get_ccount();
        cnt2 += cnt22 - cnt21;  

        uint32_t cnt31 = xthal_get_ccount();
        uint8_t gray = (uint8_t)(((uint16_t)r5 * 630 + (uint16_t)g6 * 608 + (uint16_t)b5 * 240) >> 8);
        uint32_t cnt32 = xthal_get_ccount();
        cnt3 += cnt32 - cnt31;

        // 二值化
        uint32_t cnt11 = xthal_get_ccount();
        if(gray >= threshold)
            binary[i] = 0xFFFF; // 白色
        else
            binary[i] = 0x0000; // 黑色
        uint32_t cnt12 = xthal_get_ccount();
        cnt1 += (cnt12 - cnt11);
    }
    ESP_LOGI(TAG, "cnt1: %u, cnt2: %u, cnt3: %u, cnt4: %u", cnt1/76800, cnt2/76800, cnt3/76800, cnt4/76800);
}

void cam_task_entry(void *par){
    
    while(1){
        volatile camera_fb_t * volatile fb = esp_camera_fb_get();
        if (fb) {
            rgb565_to_binary(fb->buf, (uint16_t *)p, fb->width, fb->height, 128);
         //   tft_display(0, 0, fb->width, fb->height, (uint8_t *)p, 2000);
            esp_camera_fb_return(fb);
            cal_frame_rate();
            vTaskDelay(10);
        } else {
            ESP_LOGW(TAG, "Failed to get frame buffer");
            vTaskDelay(10); 
        }
    }
}

void cam_task_init(void){
    esp_log_level_set(TAG, ESP_LOG_DEBUG);
    ov7670_init();
    ov7670_set_clock_divider(CONFIG_CLK_DIV1);
    ov7670_set_night_mode(0);
    ov7670_color_test(1);
    p = (uint8_t *)heap_caps_malloc(240*320*2, MALLOC_CAP_SPIRAM);
    assert(p != NULL && "Failed to allocate memory");
    if(p) ESP_LOGI(TAG, "Memory allocated");

    xTaskCreate(cam_task_entry,
                "cam_task",
                4096,
                NULL,
                20,
                NULL);
}