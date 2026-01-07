#ifndef OV7670_H
#define OV7670_H

#ifdef __cplusplus
extern "C" {
#endif

/*
d0-d7:4,5,6,7,15,16,17,18
plk:42 scl:2 vs:1 sda:41 hs:40 xlk:39 pwdm:47 ret:38
*/


#include "esp_err.h"

/**
 * @brief 初始化 LEDC 以产生 OV7670 所需的 XCLK (20MHz)
 */

 
/**
 * @brief 初始化 GPIO、I2C 并探测 OV7670
 */
esp_err_t ov7670_init(void);

#ifdef __cplusplus
}
#endif

#endif /* OV7670_H */