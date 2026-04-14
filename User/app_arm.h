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
 x轴范围(290,700) y轴范围(51,351) */
#define UPPER_ARM_LENGTH    332.3f         // 大臂长度
#define FORE_ARM_LENGTH     273.83f         // 小臂长度
#define END_ARM_LENGTH    60.0f             // 横竖电机长度
#define UP_FIXED_HIGH   113.5f              // 电机到吸盘打印件长度
#define SUCKER_LENGTH 24.0f                 // 末端水平电机到吸盘中心固定高度
#define PULLEY_R   13.37f                   // 3508同步带轮半径

/* 机械臂角度限幅 （单位: rad) */
#define UPPER_ARM_ANGLE 150.0f * DEG_TO_RAD  // 大臂最大角度
#define FORE_ARM_ANGLE 170.0f * DEG_TO_RAD  // 小臂最大角度
#define END_ARM_ANGLE 40.0f * DEG_TO_RAD    // 手腕最大角度
#define UP_ANGLE    45.0f * DEG_TO_RAD      // 末端电机最大角度

/* 机械臂工作坐标位置 */
#define ARM_READY_X 300.0f
#define ARM_READY_Y 200.0f
#define ARM_READY_Z 200.0f

/* 功能函数定义 */
#define Pump_Suck_KFS HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_SET)
#define Pump_Release_KFS HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_RESET)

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
    float delta_z = 0.0f;
    void Init();
    // 解算当前坐标
    void Arm_Solve_IK();
    // 逆解算电机目标角度
    void Arm_Solve_FK();
    // 角度给电机输出
    void Arm_Drive_Motors();
    // 定时器回调函数
    void TIM_5ms_PeriodElapsedCallback();
    void TIM_1ms_PeriodElapsedCallback();
    // 应用层
    void Arm_Catch_KFS();
    void Arm_Get_Ready();

    inline float Get_Now_Position_x();
    inline float Get_Now_Position_y();
    inline float Get_Now_Position_z();

private:
    // 末端水平方向长度
    float end_level_length = 0.0f;
    // 末端竖直方向高度
    float end_level_height = 0.0f;

    // 逆解算：吸盘目标位置→电机目标角度
    float target_x = 0.0f;
    float target_y = 0.0f;
    float target_z = 0.0f;

    float target_angle_upper = 0.0f;
    float target_angle_fore = 0.0f;
    float target_angle_end = 0.0f;
    float target_angle_up = 0.0f;

    // 正解算：电机实际角度→吸盘实际坐标
    float current_angle_upper = 0.0f;
    float current_angle_fore = 0.0f;
    float current_angle_end = 0.0f;
    float current_angle_up = 0.0f;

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
