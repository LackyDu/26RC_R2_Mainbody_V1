#include "dvc_briter_can_encoder.h"

int32_t single_resolution = 32768;

void Class_Briter_CAN_Encoder::Init(void)
{
    raw_value = 0;

    
    angle_deg = 0.0f;
    speed_rpm = 0;

    last_raw_value = 0;
    total_round = 0;
    total_raw_value = 0;
    total_angle_deg = 0;
    zero_offset = 0;
    first_run = false;//表示是否收到了值
    is_zero_set = false;
    zero_pending = false;
}

void Class_Briter_CAN_Encoder::CAN_Decode(uint8_t *data)
{
    
    if(data[0]==0x07)
    {
        // 低字节在前，合成32位多圈绝对位置
        raw_value = (int32_t)((uint32_t)data[3]
                   | (uint32_t)data[4] << 8
                   | (uint32_t)data[5] << 16
                   | (uint32_t)data[6] << 24);

        angle_deg = raw_value * 2.0f * PI / single_resolution;

        first_run=true;
    }
        // 0x06硬件归零完成检测：归零后编码器输出值在0附近
        if (zero_pending && raw_value < single_resolution)
        {
            total_round = 0;
            zero_offset = raw_value;
            last_raw_value = raw_value;
            zero_pending = false;
            is_zero_set = true;
        }
        total_raw_value=raw_value;
        total_angle_deg = total_raw_value * 2.0f * PI / single_resolution;
}

void Class_Briter_CAN_Encoder::Set_Zero(void)
{
    zero_offset = total_raw_value;
    is_zero_set = true;
}

float Class_Briter_CAN_Encoder::Get_Final_Angle(void)
{
    int64_t final_raw_value = total_raw_value - zero_offset;
    return final_raw_value * 2.0f * PI / single_resolution;
}
