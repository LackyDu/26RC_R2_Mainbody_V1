#ifndef _APP_ARM_H
#define _APP_ARM_H

#include "alg_slope.h"
#include "dvc_motor_dm_h7.h"
#include "dvc_motor_dji_h7.h"
#include "vision.h"
#include <cmath>

extern Class_Motor_DM_Normal motor_dm[4];
extern Class_Slope slope_dm[4];
extern Class_Motor_DJI_C620 motor_3508;
extern Class_Slope slope_3508;
extern Class_Slope slope_x;
extern Class_Slope slope_y;
extern uint8_t flag_slope_en;
extern uint8_t flag_vision_receive;
extern KFS_Pos_struct KFS_Pos;

/* 机械臂物理尺寸定义 (单位: mm)
 x轴范围(290,700) y轴范围(51,351)*/
#define UPPER_ARM_LENGTH    383.68f  // 大臂长度
#define FORE_ARM_LENGTH     329.49f  // 小臂长度
#define END_ARM_LENGTH    60.0f   // 横竖电机长度
#define UP_FIXED_HIGH   113.5f // 电机到吸盘打印件长度

#define UP_ANGLE    40.0f * DEG_TO_RAD  // 末端电机最大角度
#define SUCKER_LENGTH 24.0f
#define PULLEY_R   13.37f // 3508同步带轮半径

enum Enum_Up_Mode
{
    MODE_NOMAL,
    MODE_HIGH,
    MODE_LOW,
};

extern Enum_Up_Mode up_mode;

class Class_Arm_Control
{
public:
    float end_level_height = 0.0f;
    void Init();
    // 解算当前坐标
    void Arm_Solve_IK();
    // 逆解算电机目标角度
    void Arm_Solve_FK();
    // 角度给电机输出
    void Arm_Drive_Motors();
    void TIM_5ms_PeriodElapsedCallback();
    void TIM_1ms_PeriodElapsedCallback();
    void Arm_Catch_KFS();
    inline float Get_Now_Position_x();
    inline float Get_Now_Position_y();
    inline float Get_Now_Position_z();

private:
    // 末端水平方向长度
    float end_level_length = 0.0f;

    // 逆解算：目标结果角度
    float target_angle_upper = 0.0f;
    float target_angle_fore = 0.0f;
    float target_angle_end = 0.0f;
    float target_angle_up = 0.0f;

    float current_angle_upper = 0.0f;
    float current_angle_fore = 0.0f;
    float current_angle_end = 0.0f;
    float current_angle_up = 0.0f;

    // 正解算：当前末端坐标
    float target_x = 0.0f;
    float target_y = 0.0f;
    float target_z = 0.0f;

    float current_x = 0.0f;
    float current_y = 0.0f;
    float current_z = 0.0f;
};


inline float Class_Arm_Control::Get_Now_Position_x()
{
    return current_x;
}

inline float Class_Arm_Control::Get_Now_Position_y()
{
    return current_y;
}

inline float Class_Arm_Control::Get_Now_Position_z()
{
    return current_z;
}

#endif
