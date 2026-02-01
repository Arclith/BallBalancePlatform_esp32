#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "tft.h"
#include "driver/gpio.h"
#include "esp_timer.h"  


static const char *TAG = "lcd_task";
#define LOG_LOCAL_LEVEL ESP_LOG_DEBUG
#include "esp_log.h"


void lcd_task_entry(void *p){

    while(1){


     vTaskDelay(200000);

    }
}

void lcd_task_init(void){
    tft_init();
    esp_log_level_set(TAG, ESP_LOG_DEBUG);
    xTaskCreate(lcd_task_entry,
                "lcd_task",
                4096,
                NULL,
                20,
                NULL);
}