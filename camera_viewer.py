import serial
import numpy as np
import cv2
import struct
import time

# ================= 配置区 =================
SERIAL_PORT = 'COM6'  
BAUD_RATE = 2000000   

# 分辨率配置: QVGA=320x240, VGA=640x480
IMG_WIDTH = 320
IMG_HEIGHT = 240
# ==========================================

def main():
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
        ser.reset_input_buffer()
        print(f"--- 开启串口 {SERIAL_PORT} (Baud: {BAUD_RATE}) ---")
    except Exception as e:
        print(f"无法打开串口: {e}")
        return

    # --- 匹配最新的 main.c 协议 ---
    HEAD = bytes([0xAA, 0xBB, 0xCC, 0xDD, 0x00, 0x11, 0x22, 0x33])
    TAIL = bytes([0x33, 0x22, 0x11, 0x00, 0xDD, 0xCC, 0xBB, 0xAA])
    
    buffer = b''
    last_frame_time = time.time()
    
    while True:
        if ser.in_waiting > 0:
            buffer += ser.read(ser.in_waiting)
        
        # 找头
        idx = buffer.find(HEAD)
        if idx == -1:
            if len(buffer) > 1024 * 1024: buffer = b'' # 防溢出
            continue
            
        # 确保收够 头(8) + 长度(4)
        if len(buffer) < idx + 12:
            continue
            
        data_len = struct.unpack('<I', buffer[idx+8:idx+12])[0]
        
        # 确保收够 头(8) + 长度(4) + 数据 + 尾(8)
        total_len = 8 + 4 + data_len + 8
        if len(buffer) < idx + total_len:
            continue
            
        # 提取 Payload
        img_payload = buffer[idx+12 : idx+12+data_len]
        footer = buffer[idx+12+data_len : idx+total_len]
        
        # 验证尾部
        if footer == TAIL:
            try:
                # 重新解析 RGB565 (手动处理大端字节序)
                raw_bytes = np.frombuffer(img_payload, dtype=np.uint8)
                
                # 每两个字节拼接成一个 uint16
                high = raw_bytes[0::2].astype(np.uint16)
                low = raw_bytes[1::2].astype(np.uint16)
                arr16 = (high << 8) | low
                
                # 使用顶部宏定义的宽高
                arr16 = arr16.reshape((IMG_HEIGHT, IMG_WIDTH))
                
                img = np.empty((IMG_HEIGHT, IMG_WIDTH, 3), dtype=np.uint8)
                img[:,:,2] = ((arr16 & 0xF800) >> 11) << 3 # R
                img[:,:,1] = ((arr16 & 0x07E0) >> 5) << 2  # G
                img[:,:,0] = (arr16 & 0x001F) << 3         # B
                
                cv2.imshow('ESP32-S3 Camera Stream', img)
                if cv2.waitKey(1) & 0xFF == ord('q'): break
            except Exception as e:
                print(f"解析失败: {e}")
            
            buffer = buffer[idx + total_len:] # 移动指针
        else:
            # 如果尾部校验失败，尝试在当前 buffer 中找下一个头，而不是只跳过一个字节
            buffer = buffer[idx + 1:] 
            
    ser.close()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
