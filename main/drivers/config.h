#ifndef TYPEDEF_H
#define TYPEDEF_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>



#define CAM_PSRAM_LEN_CHECK

/*开启后tft屏显示原始图像*/
//#define DEBUG 

/*关闭后可通过camera_viewer.py在电脑上查看图像*/
#define CAM_TO_TFT_ENABLE 

#ifdef __cplusplus
}
#endif

#endif /* TYPEDEF_H */