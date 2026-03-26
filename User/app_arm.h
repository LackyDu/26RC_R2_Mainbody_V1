#ifndef _APP_ARM_H
#define _APP_ARM_H

#include "alg_slope.h"
#include <cmath>

extern Class_Slope slope_4310;
extern Class_Slope slope_8006;
extern Class_Slope slope_3507;

/* 机械臂物理尺寸定义 (单位: mm)
 x轴范围(290,700) y轴范围(51,351)*/
#define UPPER_ARM_LENGTH    412.61f  // 大臂长度
#define FORE_ARM_LENGTH     370.0f  // 小臂长度
#define END_FIXED_LENGTH    50.0f   // 末端固定段长度
#define X_MIN 290.0f
#define X_MAX 700.0f
#define Y_MIN 51.0f
#define Y_MAX 351.0f

class Class_Arm_Control
{
public:
    // 解算当前坐标
    void Arm_Solve_IK();
    // 逆解算电机目标角度
    void Arm_Solve_FK();
    void Arm_Drive_Motors();
    inline void Set_Now_Angle_Upper(float _current_angle_upper);
    inline void Set_Now_Angle_Fore(float _current_angle_fore);
    inline void Set_Now_Angle_End(float _current_angle_end);
    inline void Set_Target_Position_x(float _target_x);
    inline void Set_Target_Position_y(float _target_y);
    inline float Get_Now_Position_x();
    inline float Get_Now_Position_y();

private:
    // 逆解算：目标结果角度
    float target_angle_upper = 0.0f;
    float target_angle_fore = 0.0f;
    float target_angle_end = 0.0f;

    float current_angle_upper = 0.0f;
    float current_angle_fore = 0.0f;
    float current_angle_end = 0.0f;

    // 正解算：当前末端坐标
    float target_x = 0.0f;
    float target_y = 0.0f;

    float current_x = 0.0f;
    float current_y = 0.0f;
};

inline void Class_Arm_Control::Set_Now_Angle_Upper(float _current_angle_upper)
{
    current_angle_upper = _current_angle_upper;
}

inline void Class_Arm_Control::Set_Now_Angle_Fore(float _current_angle_fore)
{
    current_angle_fore = _current_angle_fore;
}

inline void Class_Arm_Control::Set_Now_Angle_End(float _current_angle_end)
{
    current_angle_end = _current_angle_end;
}

inline void Class_Arm_Control::Set_Target_Position_x(float _target_x)
{
    if (_target_x > X_MAX)
    {
        _target_x = X_MAX;
    }
    if (_target_x < X_MIN)
    {
        _target_x = X_MIN;
    }
    target_x = _target_x;
}

inline void Class_Arm_Control::Set_Target_Position_y(float _target_y)
{
    if (_target_y > Y_MAX)
    {
        _target_y = Y_MAX;
    }
    if (_target_y < Y_MIN)
    {
        _target_y = Y_MIN;
    }
    target_y = _target_y;
}

inline float Class_Arm_Control::Get_Now_Position_x()
{
    return current_x;
}

inline float Class_Arm_Control::Get_Now_Position_y()
{
    return current_y;
}

#endif
