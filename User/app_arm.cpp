#include "app_arm.h"

//定义电机类
//序号从顶端到末端
Class_Motor_DM_Normal motor_dm[4];
Class_Motor_DJI_C620 motor_3508;
//电机输出斜坡
Class_Slope slope_dm[4];
Class_Slope slope_3508;
Class_PID torque_PID[3];
//路径规划
Class_Slope slope_x;
Class_Slope slope_y;
// 末端工作模式
Enum_Up_Mode up_mode;
// 标志位
uint8_t flag_slope_en; // 使能开始计算斜坡
uint8_t flag_vision_receive; // 视觉数据接收完成
//视觉KFS坐标
KFS_Pos_struct KFS_Pos;

void Class_Arm_Control::Arm_Catch_KFS()
{
    if (flag_vision_receive)
    {
        flag_vision_receive = 0;

        // 3508控制z轴逻辑
        delta_z = KFS_Pos.KFS_Pos_z - end_level_height; // 目标高度差
        float delta_angle = delta_z / PULLEY_R / 2.0f; // 高度转换为角度
        delta_angle = -delta_angle; // 负转向上
        float target_3508_angle = motor_3508.Get_Now_Angle() + delta_angle; // 增量累加到绝对角度上
        Math_Constrain(&target_3508_angle, -32.0f, 0.0f);
        if (Math_Abs(target_3508_angle - slope_3508.Get_Target()) > 0.2f)
        {
            slope_3508.Set_Target(target_3508_angle);
        }

        // 达妙控制xy轴逻辑
        if (Math_Abs(delta_z) < 10.0f)
        {
            slope_x.Set_Target(KFS_Pos.KFS_Pos_x);
            slope_y.Set_Target(KFS_Pos.KFS_Pos_y);
            Pump_Suck_KFS;
        }
    }
}

void Class_Arm_Control::Arm_Get_Ready()
{
    slope_x.Set_Target(ARM_READY_X);
    slope_y.Set_Target(ARM_READY_Y);
    slope_3508.Set_Target(- (ARM_READY_Z - end_level_height) / PULLEY_R / 2.0f);

    Pump_Release_KFS;
}

void Class_Arm_Control::Init()
{
    // 竖直大疆初始化
    motor_3508.Init(&hfdcan1, Motor_DJI_ID_0x202, Motor_DJI_Control_Method_ANGLE);
    motor_3508.PID_Omega.Init(4.5f, 0.0006f, 0.006f, 0.0f, 10.0f * PI, 16.0f * PI, 0.001f, 0.005f);
    motor_3508.PID_Angle.Init(10.0f, 1.0f, 0.0f, 0.0f, 5.0f * PI, 5.0f * PI, 0.001f, 0.001f);

    // 水平机械臂达妙初始化
    motor_dm[0].Init(&hfdcan2, 0x10, 0x00, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 20.0f, 41.044777f);
    motor_dm[1].Init(&hfdcan2, 0x11, 0x01, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 10.0f, 10.261194f);
    motor_dm[2].Init(&hfdcan2, 0x12, 0x02, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 10.0f, 10.261194f);
    motor_dm[3].Init(&hfdcan2, 0x13, 0x03, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 10.0f, 10.261194f);

    motor_dm[0].Set_K_P(60.0f);
    motor_dm[0].Set_K_D(2.0f);
    motor_dm[1].Set_K_P(50.0f);
    motor_dm[1].Set_K_D(2.0f);
    motor_dm[2].Set_K_P(25.0f);
    motor_dm[2].Set_K_D(1.5f);
    motor_dm[3].Set_K_P(25.0f);
    motor_dm[3].Set_K_D(1.5f);

    // 力矩PID初始化
    torque_PID[0].Init(35.0f, 0.0f, 0.0f, 0.0f, 3.0f, 3.0f, 0.001f, 0.005f);
    torque_PID[1].Init(20.0f, 0.0f, 0.0f, 0.0f, 3.0f, 3.0f, 0.001f, 0.005f);
    torque_PID[2].Init(1.0f, 0.0f, 0.0f, 0.0f, 2.0f, 2.0f, 0.001f, 0.005f);

    //斜坡函数初始化
    slope_3508.Init(0.02f, 0.02, Slope_First_REAL);
    slope_dm[0].Init(0.005f, 0.005f, Slope_First_REAL);
    slope_dm[1].Init(0.005f, 0.005f, Slope_First_REAL);
    slope_dm[2].Init(0.005f, 0.005f, Slope_First_REAL);
    slope_dm[3].Init(0.005f, 0.005f, Slope_First_REAL);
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
    // --- 1. 获取当前所有电机的真实角度 ---
    current_angle_upper = motor_dm[0].Get_Now_Angle(); // 大臂
    current_angle_fore = motor_dm[1].Get_Now_Angle(); // 小臂
    current_angle_end = motor_dm[2].Get_Now_Angle(); // 手腕
    current_angle_up = motor_dm[3].Get_Now_Angle(); // 俯仰

    // --- 2. 独立计算 Z 轴 (相对于相机/motor[0]) ---
    // 根据俯仰角度直接计算高度偏移
    end_level_height = sinf(current_angle_up) * UP_FIXED_HIGH - SUCKER_LENGTH;
    current_z = end_level_height - motor_3508.Get_Now_Angle() * PULLEY_R * 2.0f;

    // --- 3. 计算末端在 XY 平面上的水平投影长度 ---
    float L_horiz = END_ARM_LENGTH + cosf(current_angle_up) * UP_FIXED_HIGH;

    // --- 4. 纯几何正运动学 (向量累加法) ---
    // A. 大臂绝对角
    // 根据 IK：target_angle_upper = ... - 90度。说明物理 0 度是指向 Y 轴正向。
    // 所以转到标准笛卡尔坐标系需要 + 90度
    float alpha = current_angle_upper + 90.0f * DEG_TO_RAD;

    // B. 小臂绝对角
    // 小臂是相对于大臂弯折的，直接将大臂绝对角与小臂相对角相加
    float beta = alpha + current_angle_fore;

    // C. 末端执行器绝对角
    // 手腕角度也是叠加在小臂上的
    float gamma = beta + current_angle_end;

    // --- 5. 坐标投影累加 ---
    // 将三段连杆在 X 和 Y 轴上的投影直接相加，得出最真实的指尖坐标！
    current_x = UPPER_ARM_LENGTH * cosf(alpha) + FORE_ARM_LENGTH * cosf(beta) + L_horiz * cosf(gamma);
    current_y = UPPER_ARM_LENGTH * sinf(alpha) + FORE_ARM_LENGTH * sinf(beta) + L_horiz * sinf(gamma);
}

void Class_Arm_Control::Arm_Drive_Motors()
{
    // 输出值限幅
    Math_Constrain(&target_angle_upper, -UPPER_ARM_ANGLE, UPPER_ARM_ANGLE);
    Math_Constrain(&target_angle_fore, -FORE_ARM_ANGLE, 0.0f);
    Math_Constrain(&target_angle_end, -END_ARM_ANGLE, END_ARM_ANGLE);
    Math_Constrain(&target_angle_up, -UP_ANGLE, UP_ANGLE);

    //设置电机目标值
    if (flag_slope_en)
    {
        slope_dm[0].Set_Target(target_angle_upper);
        slope_dm[1].Set_Target(target_angle_fore);
        slope_dm[2].Set_Target(target_angle_end);
        slope_dm[3].Set_Target(target_angle_up);
    }
    else
    {
        slope_dm[0].Set_Target(motor_dm[0].Get_Now_Angle());
        slope_dm[1].Set_Target(motor_dm[1].Get_Now_Angle());
        slope_dm[2].Set_Target(motor_dm[2].Get_Now_Angle());
        slope_dm[3].Set_Target(motor_dm[3].Get_Now_Angle());
    }
}

void Class_Arm_Control::TIM_5ms_PeriodElapsedCallback()
{
    // 路径规划xy斜坡计算
    slope_x.Set_Now_Real(current_x);
    slope_y.Set_Now_Real(current_y);
    slope_x.TIM_Calculate_PeriodElapsedCallback();
    slope_y.TIM_Calculate_PeriodElapsedCallback();

    // 电机输出目标角度逆解算
    target_x = slope_x.Get_Out();
    target_y = slope_y.Get_Out();
    Arm_Solve_IK();
    Arm_Drive_Motors();

    // 电机输出斜坡计算
    slope_3508.Set_Now_Real(motor_3508.Get_Now_Angle());
    slope_dm[0].Set_Now_Real(motor_dm[0].Get_Now_Angle());
    slope_dm[1].Set_Now_Real(motor_dm[1].Get_Now_Angle());
    slope_dm[2].Set_Now_Real(motor_dm[2].Get_Now_Angle());
    slope_dm[3].Set_Now_Real(motor_dm[3].Get_Now_Angle());

    slope_3508.TIM_Calculate_PeriodElapsedCallback();
    slope_dm[0].TIM_Calculate_PeriodElapsedCallback();
    slope_dm[1].TIM_Calculate_PeriodElapsedCallback();
    slope_dm[2].TIM_Calculate_PeriodElapsedCallback();
    slope_dm[3].TIM_Calculate_PeriodElapsedCallback();
}

void Class_Arm_Control::TIM_1ms_PeriodElapsedCallback()
{
    // 力矩PID 更新实际值
    torque_PID[0].Set_Now(motor_dm[0].Get_Now_Angle());
    torque_PID[1].Set_Now(motor_dm[1].Get_Now_Angle());
    torque_PID[2].Set_Now(motor_dm[2].Get_Now_Angle());

    // 力矩PID 目标值输出给力矩
    torque_PID[0].Set_Target(slope_dm[0].Get_Out());
    torque_PID[1].Set_Target(slope_dm[1].Get_Out());
    torque_PID[2].Set_Target(slope_dm[2].Get_Out());

    // 力矩PID 计算力矩环输出
    torque_PID[0].TIM_Calculate_PeriodElapsedCallback();
    torque_PID[1].TIM_Calculate_PeriodElapsedCallback();
    torque_PID[2].TIM_Calculate_PeriodElapsedCallback();

    // 力矩PID 输出给电机力矩
    motor_dm[0].Set_Control_Torque(torque_PID[0].Get_Out());
    motor_dm[1].Set_Control_Torque(torque_PID[1].Get_Out());
    motor_dm[2].Set_Control_Torque(torque_PID[2].Get_Out());

    // 斜坡输出给位置
    motor_dm[0].Set_Control_Angle(slope_dm[0].Get_Out());
    motor_dm[1].Set_Control_Angle(slope_dm[1].Get_Out());
    motor_dm[2].Set_Control_Angle(slope_dm[2].Get_Out());
    motor_dm[3].Set_Control_Angle(slope_dm[3].Get_Out());

    // 大疆斜坡输出
    motor_3508.Set_Target_Angle(slope_3508.Get_Out());
    motor_3508.TIM_Calculate_PeriodElapsedCallback();

    //TIM定时器中断发送回调函数
    TIM_1ms_FDCAN_PeriodElapsedCallback();

    // 1ms 一次：把当前 Control_Omega 等目标值通过 CAN 发给达妙电机
    motor_dm[0].TIM_Send_PeriodElapsedCallback();
    motor_dm[1].TIM_Send_PeriodElapsedCallback();
    motor_dm[2].TIM_Send_PeriodElapsedCallback();
    motor_dm[3].TIM_Send_PeriodElapsedCallback();

    // 实际xy位置解算
    Arm_Solve_FK();
}
