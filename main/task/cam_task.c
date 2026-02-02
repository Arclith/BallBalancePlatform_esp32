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
#define CONFIG_ESP32S3_VECTOR_ENABLE 1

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

void rgb565_to_binary(uint16_t *img, uint16_t *binary, int width, int height, uint8_t threshold) {
    int total = width * height;
    int i = 0;
    // 每次处理 8 个像素（128-bit 向量，8 x 16-bit），系数基于 RGB565 直接计算
    typedef uint16_t v8u16 __attribute__((vector_size(16)));
    const v8u16 cr = {630,630,630,630,630,630,630,630};
    const v8u16 cg = {608,608,608,608,608,608,608,608};
    const v8u16 cb = {240,240,240,240,240,240,240,240};
    for(; i + 7 < total; i += 8) {
        uint16_t p0 = img[i+0];
        uint16_t p1 = img[i+1];
        uint16_t p2 = img[i+2];
        uint16_t p3 = img[i+3];
        uint16_t p4 = img[i+4];
        uint16_t p5 = img[i+5];
        uint16_t p6 = img[i+6];
        uint16_t p7 = img[i+7];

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
    }

    // 处理尾部像素
    for(; i < total; i++) {
        uint16_t pixel = img[i];

        pixel = (pixel >> 8) | (pixel << 8);
        uint8_t r5 = (pixel >> 11) & 0x1F; // 5位红色
        uint8_t g6 = (pixel >> 5)  & 0x3F; // 6位绿色
        uint8_t b5 = pixel & 0x1F;         // 5位蓝色

        uint8_t gray = (uint8_t)(((uint16_t)r5 * 630 + (uint16_t)g6 * 608 + (uint16_t)b5 * 240) >> 8);

        // 二值化
        if(gray >= threshold)
            binary[i] = 0xFFFF; // 白色
        else
            binary[i] = 0x0000; // 黑色
    }
}

void yuyv_to_binary_self(uint16_t *buf,int width, int height, uint8_t thr);

void yuyv_to_binary(uint16_t *buf, uint16_t *binary, int width, int height, uint8_t thr) {
    int len = width * height;
    for (int i = 0; i  < len; i++) {
        uint8_t y = buf[i]&0x00FF;
        binary[i] = (y < thr) ? 0 : 0xFFFF;
    }
}

// 定义一个 128 位向量类型，包含 8 个 uint16_t
typedef uint16_t v8u16 __attribute__((vector_size(16)));

void yuyv_to_binary_simd(uint16_t *buf, int width, int height, uint8_t thr) {
    int total_pixels = width * height;
    

    int vec_count = total_pixels / 8;
    
    // 准备参数块（必须 16 字节对齐）
    uint16_t params[24] __attribute__((aligned(16))) = {
        thr, thr, thr, thr, thr, thr, thr, thr,             
        0x00FF, 0x00FF, 0x00FF, 0x00FF, 0x00FF, 0x00FF, 0x00FF, 0x00FF, 
        0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF  
    };

    uint16_t *p_in = buf;
    uint16_t *p_out = buf;
    uint16_t *p_p = params; // 关键修正 2: 使用明确的指针变量
    int loop_count = vec_count;

    asm volatile (
        "ee.vld.128.ip q1, %3, 16 \n"    // 加载阈值，p_p 指针后移 16
        "ee.vld.128.ip q2, %3, 16 \n"    // 加载掩码，p_p 指针后移 16
        "ee.xorq q4, q4, q4 \n"          // q4 = 0
        "ee.vld.128.ip q5, %3, 0 \n"     // 加载全 1 (0xFFFF)
        "1: \n"
        "ee.vld.128.ip q0, %0, 16 \n"    // 加载 8 像素
        "ee.andq q0, q0, q2 \n"          // 提取 Y
        "ee.vsubs.s16 q0, q0, q1 \n"     // q0 = Y - thr
        "ee.vmin.s16 q0, q0, q4 \n"      // q0 = min(q0, 0)
        "ee.vmax.s16 q0, q0, q5 \n"      // q0 = max(q0, -1)
        "ee.notq q0, q0 \n"              // 取反得到结果
        "ee.vst.128.ip q0, %1, 16 \n"    // 写回
        "addi %2, %2, -1 \n"            
        "bnez %2, 1b \n"
        : "+r"(p_in), "+r"(p_out), "+r"(loop_count), "+r"(p_p)
        : 
        : "memory"
    );

    // 处理不足 8 个像素的末尾部分
    for (int i = 0; i < (total_pixels % 8); i++) {
        int idx = vec_count * 8 + i;
        uint8_t y = buf[idx] & 0x00FF;
        buf[idx] = (y >= thr) ? 0xFFFF : 0x0000;
    }
}

void cam_task_entry(void *par){
    
    //>dump binary memory output2.bin 0x3c07ad90 0x3C0A05D0
    //>dump binary memory output1.bin 0x3c051930 0x3c07792f fb->buf
    //>dump binary memory output.bin 0x3c0a4164 0x3c0c6963 p
    while(1){
        volatile camera_fb_t * volatile fb = esp_camera_fb_get();
        if (fb) {
            yuyv_to_binary_simd((uint16_t *)fb->buf, fb->width, fb->height, 64);
          //yuyv_to_binary_self((uint16_t *)fb->buf, fb->width, fb->height, 128);
         
                  tft_display(0, 0, fb->width, fb->height,fb->buf, 2000);
            esp_camera_fb_return(fb);
            cal_frame_rate();
           // vTaskDelay(1);
        } else {
            ESP_LOGW(TAG, "Failed to get frame buffer");
            vTaskDelay(10); 
        }
    }
}

void cam_task_init(void){
    esp_log_level_set(TAG, ESP_LOG_DEBUG);
    ov7670_init();
     vTaskDelay(pdMS_TO_TICKS(500));
    ov7670_set_clock_divider(CONFIG_CLK_DIV1);
    ov7670_set_night_mode(0);
    ov7670_color_test(0);
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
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