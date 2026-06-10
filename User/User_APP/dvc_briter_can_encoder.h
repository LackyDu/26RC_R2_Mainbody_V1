#ifndef __DVC_BRITER_CAN_ENCODER_H
#define __DVC_BRITER_CAN_ENCODER_H

#include "stdint.h"
#include "drv_fdcan_h7.h"
#include "dvc_motor_dji_h7.h"

// 布瑞特CAN绝对值编码器类
class Class_Briter_CAN_Encoder
{
public:
    int32_t  raw_value;     // 原始编码值(直接读取多圈绝对位置)
    float    angle_deg;     // 单圈角度(°)
    int32_t  speed_rpm;     // 转速

    int32_t last_raw_value;     // 上一次原始值
    int32_t total_round;        // 总量程圈数
    int32_t total_range;        // 总量程 = single_resolution * 16圈
    int64_t total_raw_value;    // 连续总原始值
    float   total_angle_deg;    // 连续总角度(°)
    int64_t zero_offset;        // 零点偏移
    bool    first_run=false;          // 上电初始化标志
    bool    is_zero_set;        // 零点是否已设置
    bool    zero_pending;       // 等待0x06硬件归零完成

    void Init(void);
    void CAN_Decode(uint8_t *data);  // 解包CAN数据

    void Set_Zero(void);             // 设置零点
    float Get_Final_Angle(void);     // 获取最终角度(rad)
};

#endif