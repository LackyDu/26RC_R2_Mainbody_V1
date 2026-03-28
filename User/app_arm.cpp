#include "app_arm.h"

//定义电机类
//序号从顶端到末端
Class_Motor_DM_Normal motor_dm[4];
Class_PID motor_dm_pid[3];
//电机输出斜坡
Class_Slope slope_dm[4];
//路径规划
Class_Slope slope_x;
Class_Slope slope_y;
// 末端工作模式
Enum_Up_Mode up_mode;

void Class_Arm_Control::Init()
{
    motor_dm[0].Init(&hfdcan2, 0x10, 0x00, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 20.0f, 41.044777f);
    motor_dm[1].Init(&hfdcan2, 0x11, 0x01, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 10.0f, 10.261194f);
    motor_dm[2].Init(&hfdcan2, 0x12, 0x02, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 10.0f, 10.261194f);
    motor_dm[3].Init(&hfdcan2, 0x13, 0x03, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 10.0f, 10.261194f);

    // MIT模式速度环
    motor_dm[0].Set_K_D(2.0f);
    motor_dm[1].Set_K_D(2.0f);
    motor_dm[2].Set_K_D(1.5f);

    // PID位置环
    motor_dm_pid[0].Init(40.0f, 0.0f, 0.05f, 0.0f, 0.5f * PI, 0.5f * PI, 0.001f, 0.005f);
    motor_dm_pid[1].Init(40.0f, 0.0f, 0.1f, 0.0f, 0.5f * PI, 0.5f * PI, 0.001f, 0.005f);
    motor_dm_pid[2].Init(15.0f, 0.0f, 0.1f, 0.0f, 0.5f * PI, 0.5f * PI, 0.001f, 0.005f);

    // 最末端直接MIT位置+力矩
    motor_dm[3].Set_K_P(20.0f);
    motor_dm[3].Set_K_D(1.5f);

    //斜坡函数初始化
    slope_dm[0].Init(0.025f, 0.025f, Slope_First_REAL);
    slope_dm[1].Init(0.025f, 0.025f, Slope_First_REAL);
    slope_dm[2].Init(0.025f, 0.025f, Slope_First_REAL);
    slope_dm[3].Init(0.025f, 0.025f, Slope_First_REAL);
    slope_x.Init(1.0f, 1.0f, Slope_First_TARGET);
    slope_y.Init(1.0f, 1.0f, Slope_First_TARGET);
}

void Class_Arm_Control::Arm_Solve_IK()
{
    // 末端模式控制
    if (up_mode == MODE_HIGH)
    {
        target_angle_up = UP_ANGLE;
        end_level_length = END_ARM_LENGTH + cos(UP_ANGLE) * UP_FIXED_HIGH;
    }
    else if (up_mode == MODE_NOMAL)
    {
        target_angle_up = 0.0f;
        end_level_length = END_ARM_LENGTH + UP_FIXED_HIGH;
    }
    else if (up_mode == MODE_LOW)
    {
        target_angle_up = -UP_ANGLE;
        end_level_length = END_ARM_LENGTH + cos(UP_ANGLE) * UP_FIXED_HIGH;
    }

    // 1. 计算目标距离（斜边）
    float center_sq = (target_x - end_level_length) * (target_x - end_level_length) + target_y * target_y;
    float center = sqrtf(center_sq);

    // 2. 计算大臂和小臂之间的内角 (使用余弦定理)
    // 平方
    float upper_sq = UPPER_ARM_LENGTH * UPPER_ARM_LENGTH;
    float fore_sq = FORE_ARM_LENGTH * FORE_ARM_LENGTH;

    // 计算角度中间变量
    float angle_upper_center = acosf((upper_sq + center_sq - fore_sq) / (2 * UPPER_ARM_LENGTH * center));
    float angle_upper_fore = acosf((upper_sq + fore_sq - center_sq) / (2 * UPPER_ARM_LENGTH * FORE_ARM_LENGTH));
    float angle_fore_center = acosf((fore_sq + center_sq - upper_sq) / (2 * FORE_ARM_LENGTH * center));

    float angle_center_base = atan2f(target_y, target_x - end_level_length);

    // 计算目标输出角度
    target_angle_upper = (angle_upper_center + angle_center_base - 90.0f * DEG_TO_RAD);
    target_angle_fore = -(180.0f * DEG_TO_RAD - angle_upper_fore);
    target_angle_end = -(90.0f * DEG_TO_RAD - angle_fore_center - (90.0f * DEG_TO_RAD - angle_center_base));
}

void Class_Arm_Control::Arm_Solve_FK()
{
    // 1. 从小臂电机角度反推内角 (angle_upper_fore)
    float angle_upper_fore = 180.0f * DEG_TO_RAD - current_angle_fore;

    // 2. 利用余弦定理反推 center_sq (原点到手腕距离的平方)
    float upper_sq = UPPER_ARM_LENGTH * UPPER_ARM_LENGTH;
    float fore_sq = FORE_ARM_LENGTH * FORE_ARM_LENGTH;

    // cos(angle_upper_fore) = (upper_sq + fore_sq - center_sq) / (2 * upper * fore)
    float center_sq = upper_sq + fore_sq - 2 * UPPER_ARM_LENGTH * FORE_ARM_LENGTH * cosf(angle_upper_fore);
    if (center_sq < 0.0f) center_sq = 0.0f; // 防止精度问题导致开方报错
    float center = sqrtf(center_sq);

    // 3. 反推 angle_upper_center
    float cos_upper_center = (upper_sq + center_sq - fore_sq) / (2 * UPPER_ARM_LENGTH * center);
    Math_Constrain(&cos_upper_center, -1.0f, 1.0f);
    float angle_upper_center = acosf(cos_upper_center);

    // 4. 从大臂电机角度反推 angle_center_base
    // 根据 IK: target_angle_upper = angle_upper_center + angle_center_base - 90°
    float angle_center_base = current_angle_upper + 90.0f * DEG_TO_RAD - angle_upper_center;

    // 5. 核心：通过解一元二次方程求出指尖到原点的直线距离 D
    // 在你的 IK 中存在以下数学关系：
    // center_sq = (x - L)^2 + y^2
    // y / x = tan(angle_center_base)
    // 设 x = D*cos, y = D*sin 代入化简得到：D^2 - 2*L*cos*D + L^2 - center_sq = 0
    float L = END_ARM_LENGTH;
    float cos_base = cosf(angle_center_base);
    float sin_base = sinf(angle_center_base);

    // 计算判别式
    float discriminant = center_sq - L * L * sin_base * sin_base;
    float D = 0.0f;

    if (discriminant >= 0.0f)
    {
        // 取正根，代表手臂向前伸出的实际距离
        D = L * cos_base + sqrtf(discriminant);
    }
    else
    {
        D = L * cos_base; // 极端情况下的容错
    }

    // 6. 最终还原 X 和 Y
    current_x = D * cos_base;
    current_y = D * sin_base;
}

void Class_Arm_Control::Arm_Drive_Motors()
{
    // 输出值限幅
    Math_Constrain(&target_angle_upper, -85.0f * DEG_TO_RAD, 85.0f * DEG_TO_RAD);
    Math_Constrain(&target_angle_fore, -170.0f * DEG_TO_RAD, 170.0f * DEG_TO_RAD);
    Math_Constrain(&target_angle_end, -38.0f * DEG_TO_RAD, 38.0f * DEG_TO_RAD);
    Math_Constrain(&target_angle_up, -50.0f * DEG_TO_RAD, 50.0f * DEG_TO_RAD);

    //设置电机目标值
    slope_dm[0].Set_Target(target_angle_upper);
    slope_dm[1].Set_Target(target_angle_fore);
    slope_dm[2].Set_Target(target_angle_end);
    slope_dm[3].Set_Target(target_angle_up);
}

void Class_Arm_Control::TIM_10ms_PeriodElapsedCallback()
{
    // 路径规划xy斜坡计算
    slope_x.TIM_Calculate_PeriodElapsedCallback();
    slope_y.TIM_Calculate_PeriodElapsedCallback();

    // 电机输出目标角度逆解算
    target_x = slope_x.Get_Out();
    target_y = slope_y.Get_Out();
    Arm_Solve_IK();
    Arm_Drive_Motors();

    // 电机输出斜坡计算
    slope_dm[0].Set_Now_Real(motor_dm[0].Get_Now_Angle());
    slope_dm[1].Set_Now_Real(motor_dm[1].Get_Now_Angle());
    slope_dm[2].Set_Now_Real(motor_dm[2].Get_Now_Angle());
    slope_dm[3].Set_Now_Real(motor_dm[3].Get_Now_Angle());

    slope_dm[0].TIM_Calculate_PeriodElapsedCallback();
    slope_dm[1].TIM_Calculate_PeriodElapsedCallback();
    slope_dm[2].TIM_Calculate_PeriodElapsedCallback();
    slope_dm[3].TIM_Calculate_PeriodElapsedCallback();
}

void Class_Arm_Control::TIM_1ms_PeriodElapsedCallback()
{
    // 更新实际值
    motor_dm_pid[0].Set_Now(motor_dm[0].Get_Now_Angle());
    motor_dm_pid[1].Set_Now(motor_dm[1].Get_Now_Angle());
    motor_dm_pid[2].Set_Now(motor_dm[2].Get_Now_Angle());

    // 斜坡输出给位置环
    motor_dm_pid[0].Set_Target(slope_dm[0].Get_Out());
    motor_dm_pid[1].Set_Target(slope_dm[1].Get_Out());
    motor_dm_pid[2].Set_Target(slope_dm[2].Get_Out());

    // 计算位置环输出
    motor_dm_pid[0].TIM_Calculate_PeriodElapsedCallback();
    motor_dm_pid[1].TIM_Calculate_PeriodElapsedCallback();
    motor_dm_pid[2].TIM_Calculate_PeriodElapsedCallback();

    // 位置环输出给电机
    motor_dm[0].Set_Control_Omega(motor_dm_pid[0].Get_Out());
    motor_dm[1].Set_Control_Omega(motor_dm_pid[1].Get_Out());
    motor_dm[2].Set_Control_Omega(motor_dm_pid[2].Get_Out());

    // 末端直接控制位置
    motor_dm[3].Set_Control_Angle(slope_dm[3].Get_Out());

    //TIM定时器中断发送回调函数
    TIM_1ms_FDCAN_PeriodElapsedCallback();

    // 1ms 一次：把当前目标值发给达妙电机
    motor_dm[0].TIM_Send_PeriodElapsedCallback();
    motor_dm[1].TIM_Send_PeriodElapsedCallback();
    motor_dm[2].TIM_Send_PeriodElapsedCallback();
    motor_dm[3].TIM_Send_PeriodElapsedCallback();

    // 实际xy位置解算
    current_angle_upper = motor_dm[0].Get_Now_Angle();
    current_angle_fore = motor_dm[1].Get_Now_Angle();
    current_angle_end = motor_dm[2].Get_Now_Angle();
    Arm_Solve_FK();
}
