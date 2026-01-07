#ifndef OV7670_H
#define OV7670_H

#ifdef __cplusplus
extern "C" {
#endif

#include "esp_err.h"
#define CONFIG_CLK_DIV1          0x00    //不分频
#define CONFIG_CLK_DIV2          0x01    //2倍分频
#define CONFIG_CLK_DIV4          0x03    //4倍分频

/**
 * @brief 初始化 LEDC 以产生 OV7670 所需的 XCLK (20MHz)
 */

 
/**
 * @brief 初始化 GPIO、I2C 并探测 OV7670
 */
esp_err_t ov7670_init(void);

/**
 * @brief 设置 OV7670 的时钟分频
 * @param div 分频系数 (0-63, 实际分频为 div+1)
 */
void ov7670_set_clock_divider(uint8_t div);

/**
 * @brief 开启或关闭夜间模式 (自动降帧增加曝光)
 * @param enable true: 开启, false: 关闭
 */
void ov7670_set_night_mode(bool enable);

/**
 * @brief 应用预设的优化参数 (Gamma, 对比度等)
 */
void ov7670_apply_optimal_settings(void);

#ifdef __cplusplus
}
#endif

#endif /* OV7670_H */