#include "app_arm.h"
//========================================================================
//===========================以下是机械臂控制相关=============================
//========================================================================
// 定义电机类
Class_Motor_DM_Normal motor_dm[4]; //序号从顶端到末端
Class_Motor_DJI_C620 motor_3508;
// 电机输出斜坡
Class_Slope slope_dm[4];
Class_Slope slope_3508;
// 扭矩PID
Class_PID torque_PID[3];
// 路径规划斜坡
Class_Slope slope_x;
Class_Slope slope_y;
// 状态联合体
Enum_Up_Mode up_mode; // 机械臂末端工作模式
Enum_Catch_Low_Status Catch_Low_Status; // 机械臂吸取下一层KFS任务状态
Enum_Receive_Status Receive_Status; // 机械臂回收KFS任务状态
Enum_Arm_Work_Status Arm_Work_Status; // 机械臂工作状态
Enum_Arm_Work_Directions Arm_Work_Directions; // 机械臂吸取方向
// 标志位
uint8_t flag_slope_en; // 使能开始计算斜坡
uint8_t flag_vision_receive; // 视觉数据接收完成
// 视觉接收坐标
Vision_Pos_struct Vision_Pos;
//========================================================================

/*
 * 机械臂置于准备位置任务
 */
void Class_Arm_Control::Arm_Get_Ready()
{
    up_mode = MODE_NOMAL;
    slope_x.Set_Target(ARM_READY_X);
    slope_y.Set_Target(ARM_READY_Y);
    slope_3508.Set_Target(-(ARM_READY_Z - end_level_height) / PULLEY_R / 2.0f);
    Pump_Release_KFS;

    // KFS状态机回到初始状态
    Catch_Low_Status = STEP_CATCH_EXTEND;
    Receive_Status = STEP_RECEIVE_LIFT;
}

/*
 * 机械臂吸取上一层（常规）KFS任务
 */
void Class_Arm_Control::Arm_Catch_Nomal_KFS()
{
    if (flag_vision_receive)
    {
        flag_vision_receive = 0;

        // 选择末端模式
        up_mode = MODE_NOMAL;

        // 3508控制z轴逻辑
        delta_z = Vision_Pos.Vision_Pos_z - end_level_height; // 目标高度差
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
            slope_x.Set_Target(Vision_Pos.Vision_Pos_x);
            slope_y.Set_Target(Vision_Pos.Vision_Pos_y);
            Pump_Suck_KFS;
        }
    }
}

/*
 * 机械臂吸取下一层KFS任务
 */
void Class_Arm_Control::Arm_Catch_Low_KFS()
{
    // 选择末端模式
    up_mode = MODE_LOW;

    // 状态机
    switch (Catch_Low_Status)
    {
    case STEP_CATCH_EXTEND:
        {
            // 末端置于x轴的安全位置
            slope_x.Set_Target(ARM_SAFE_X);

            if (Math_Abs(current_x - ARM_SAFE_X) < 10.0f)
            {
                Catch_Low_Status = STEP_CATCH_LOWER;
            }
            break;
        }
    case STEP_CATCH_LOWER:
        {
            // 3508控制z轴降到底部
            slope_3508.Set_Target(-0.1f); // 预留0.1容错

            if (Math_Abs(motor_3508.Get_Now_Angle()) < 0.5f)
            {
                Catch_Low_Status = STEP_CATCHING;
            }
            break;
        }
    case STEP_CATCHING:
        {
            // 达妙控制xy轴微调并吸取
            if (flag_vision_receive)
            {
                flag_vision_receive = 0;
                slope_x.Set_Target(Vision_Pos.Vision_Pos_x);
                slope_y.Set_Target(Vision_Pos.Vision_Pos_y);
                Pump_Suck_KFS;
            }
            break;
        }
    }
}

/*
 * 机械臂回收KFS任务
 */
void Class_Arm_Control::Arm_Receive_KFS()
{
    // 选择末端模式
    up_mode = MODE_NOMAL;

    // 吹气时间戳
    static uint32_t blow_start_tick = 0;

    switch (Receive_Status)
    {
    case STEP_RECEIVE_LIFT:
        {
            // z轴回收
            slope_3508.Set_Target(-(ARM_RECEIVE_Z - end_level_height) / PULLEY_R / 2.0f);

            // 高度进入安全区
            if (current_z > SAFE_DSI_TO_360)
            {
                Receive_Status = STEP_RECEIVEING;
            }
            break;
        }
    case STEP_RECEIVEING:
        {
            slope_x.Set_Target(ARM_RECEIVE_X);
            slope_y.Set_Target(ARM_RECEIVE_Y);

            // 等待 XYZ 到位
            if (Math_Abs(ARM_RECEIVE_X - current_x) < 10.0f && Math_Abs(ARM_RECEIVE_Y - current_y) < 10.0f && Math_Abs(ARM_RECEIVE_Z - current_z) < 10.0f)
            {
                Receive_Status = STEP_RECEIVE_RELEASE;
            }
            break;
        }
    case STEP_RECEIVE_RELEASE:
        // 松开吸盘，气瓶吹气
        Pump_Release_KFS;
        Blow_Enable;

        // 记录时间戳
        blow_start_tick = HAL_GetTick();

        Receive_Status = STEP_RECEIVE_BLOWING;
        break;

    case STEP_RECEIVE_BLOWING:
        // 到 300ms 关气
        if (HAL_GetTick() - blow_start_tick >= 300)
        {
            Blow_Disable;
        }
        break;
    }
}

/* 机械臂任务调度中断回调函数 */
void Class_Arm_Control::TIM_Task_PeriodElapsedCallback()
{
    switch (Arm_Work_Status)
    {
    case ARM_READY:
        {
            Arm_Get_Ready();
            break;
        }
    case ARM_CATCH:
        {
            if (KFS_Pos_z < 0.0f)
            {
                Arm_Catch_Low_KFS();
            }
            else
            {
                Arm_Catch_Nomal_KFS();
            }
            break;
        }
    case ARM_RECEIVE:
        {
            Arm_Receive_KFS();
        }
    }
}

//========================================================================
//===========================以下是机械臂解算相关=============================
//========================================================================
void Class_Arm_Control::Init()
{
    // 竖直大疆初始化
    motor_3508.Init(&hfdcan1, Motor_DJI_ID_0x202, Motor_DJI_Control_Method_ANGLE);
    motor_3508.PID_Omega.Init(4.5f, 0.0006f, 0.0f, 0.0f, 10.0f * PI, 16.0f * PI, 0.001f, 0.005f);
    motor_3508.PID_Angle.Init(10.0f, 0.5f, 0.0f, 0.0f, 5.0f * PI, 5.0f * PI, 0.001f, 0.001f);

    // 水平机械臂达妙初始化
    motor_dm[0].Init(&hfdcan2, 0x10, 0x00, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 20.0f, 10.261194f);
    motor_dm[1].Init(&hfdcan2, 0x11, 0x01, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 10.0f, 10.261194f);
    motor_dm[2].Init(&hfdcan2, 0x12, 0x02, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 10.0f, 10.261194f);
    motor_dm[3].Init(&hfdcan2, 0x13, 0x03, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 10.0f, 10.261194f);

    motor_dm[0].Set_K_P(80.0f);
    motor_dm[0].Set_K_D(2.0f);
    motor_dm[1].Set_K_P(50.0f);
    motor_dm[1].Set_K_D(2.0f);
    motor_dm[2].Set_K_P(30.0f);
    motor_dm[2].Set_K_D(1.5f);
    motor_dm[3].Set_K_P(25.0f);
    motor_dm[3].Set_K_D(1.5f);

    // 力矩PID初始化
    torque_PID[0].Init(40.0f, 0.0f, 0.0f, 0.0f, 3.0f, 3.0f, 0.001f, 0.005f);
    torque_PID[1].Init(20.0f, 0.0f, 0.0f, 0.0f, 3.0f, 3.0f, 0.001f, 0.005f);
    torque_PID[2].Init(10.0f, 0.0f, 0.0f, 0.0f, 2.0f, 2.0f, 0.001f, 0.005f);

    // 斜坡函数初始化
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
    // -----------------------末端模式控制-----------------------------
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
        target_angle_up = -DOWN_ANGLE;
        end_level_length = END_ARM_LENGTH + cos(DOWN_ANGLE) * UP_FIXED_HIGH;
    }

    // ------------------------腕点分离-------------------------------
    float wrist_x = target_x;
    float wrist_y = target_y;
    if (Arm_Work_Directions == ARM_LEFT)
    {
        wrist_x = target_x - end_level_length;
        wrist_y = target_y;
    }
    else if (Arm_Work_Directions == ARM_FRONT)
    {
        wrist_x = target_x;
        wrist_y = target_y - end_level_length;
    }
    else if (Arm_Work_Directions == ARM_RIGHT)
    {
        wrist_x = target_x + end_level_length;
        wrist_y = target_y;
    }

    // -----------------------解算大臂和小臂----------------------------
    // 1. 计算目标距离（斜边）
    float center_sq = wrist_x * wrist_x + wrist_y * wrist_y;
    float center = sqrtf(center_sq);

    // 2. 增加物理限幅
    float max_reach = UPPER_ARM_LENGTH + FORE_ARM_LENGTH;
    float min_reach = Math_Abs(UPPER_ARM_LENGTH - FORE_ARM_LENGTH);
    Math_Constrain(&center, min_reach, max_reach);

    // 3. 计算大臂和小臂之间的内角 (使用余弦定理)
    // 平方
    float upper_sq = UPPER_ARM_LENGTH * UPPER_ARM_LENGTH;
    float fore_sq = FORE_ARM_LENGTH * FORE_ARM_LENGTH;
    center_sq = center * center;

    // 计算角度中间变量
    float angle_upper_center = acosf((upper_sq + center_sq - fore_sq) / (2 * UPPER_ARM_LENGTH * center));
    float angle_upper_fore = acosf((upper_sq + fore_sq - center_sq) / (2 * UPPER_ARM_LENGTH * FORE_ARM_LENGTH));
    float angle_fore_center = acosf((fore_sq + center_sq - upper_sq) / (2 * FORE_ARM_LENGTH * center));

    float angle_center_base = atan2f(wrist_y, wrist_x);

    // 计算目标输出角度
    if (Arm_Work_Directions == ARM_LEFT)
    {
        target_angle_upper = (angle_upper_center + angle_center_base - 90.0f * DEG_TO_RAD);
        target_angle_fore = -(180.0f * DEG_TO_RAD - angle_upper_fore);
        target_angle_end = -(90.0f * DEG_TO_RAD - angle_fore_center - (90.0f * DEG_TO_RAD - angle_center_base));
    }
    else if (Arm_Work_Directions == ARM_FRONT)
    {
        target_angle_upper = (angle_upper_center + angle_center_base - 90.0f * DEG_TO_RAD);
        target_angle_fore = -(180.0f * DEG_TO_RAD - angle_upper_fore);
        target_angle_end = 90.0f * DEG_TO_RAD - (90.0f * DEG_TO_RAD - angle_fore_center - (90.0f * DEG_TO_RAD - angle_center_base));
    }
    // 向右和向左对称，符号相反
    else if (Arm_Work_Directions == ARM_RIGHT)
    {
        target_angle_upper = -(90.0f * DEG_TO_RAD - (angle_center_base - angle_upper_center));
        target_angle_fore = (180.0f * DEG_TO_RAD - angle_upper_fore);
        target_angle_end = (180.0f * DEG_TO_RAD - angle_fore_center - angle_center_base);
    }
}

void Class_Arm_Control::Arm_Solve_FK()
{
    // --- 1. 获取当前所有电机的真实角度 ---
    current_angle_upper = motor_dm[0].Get_Now_Angle(); // 大臂
    current_angle_fore = motor_dm[1].Get_Now_Angle();  // 小臂
    current_angle_end = motor_dm[2].Get_Now_Angle();   // 手腕
    current_angle_up = motor_dm[3].Get_Now_Angle();    // 俯仰

    // --- 2. 独立计算 Z 轴 (相对于相机/motor[0]) ---
    end_level_height = sinf(current_angle_up) * UP_FIXED_HIGH - SUCKER_LENGTH;
    current_z = end_level_height - motor_3508.Get_Now_Angle() * PULLEY_R * 2.0f;
    KFS_Pos_z = current_z + Vision_Pos.Vision_Pos_z;

    // --- 3. 计算末端在 XY 平面上的水平投影长度 ---
    float L_horiz = END_ARM_LENGTH + cosf(current_angle_up) * UP_FIXED_HIGH;

    // --- 4. 纯几何正运动学 (向量累加法，分方向处理) ---
    float alpha = 0.0f; // 大臂绝对几何角
    float beta = 0.0f;  // 小臂绝对几何角
    float gamma = 0.0f; // 末端执行器绝对几何角

    if (Arm_Work_Directions == ARM_LEFT)
    {
        // 还原 IK：target_angle_upper = alpha - 90
        alpha = current_angle_upper + 90.0f * DEG_TO_RAD;

        // 还原 IK：小臂相对角是负数（内折）
        beta = alpha + current_angle_fore;

        // 还原 IK：target_angle_end = -(90 - fore_center - (90 - center_base))
        // 绝对朝向 gamma = 180 度 (指向左)
        gamma = beta + current_angle_end;
    }
    else if (Arm_Work_Directions == ARM_FRONT)
    {
        // 还原 IK：与向左相同
        alpha = current_angle_upper + 90.0f * DEG_TO_RAD;
        beta = alpha + current_angle_fore;

        // 绝对朝向 gamma = 90 度 (指向前)
        gamma = beta + current_angle_end;
    }
    else if (Arm_Work_Directions == ARM_RIGHT)
    {
        // 还原 IK：target_angle_upper = -(90 - (base - upper_center))
        // 在右侧下肘位，大臂绝对角 = current_angle_upper + 90
        alpha = current_angle_upper + 90.0f * DEG_TO_RAD;

        // 还原 IK：target_angle_fore 是正数（外折）
        // 因为小臂反折，我们需要正确累加它的角度
        beta = alpha + current_angle_fore;

        // 还原你的“手腕铁律”：target_angle_end = angle_center_base - 2*upper_center - fore_center
        // 在你的铁律推导下，绝对朝向 gamma 应该强行补偿为 0 度 (指向右)
        // 这里的符号必须与你在 IK 里推导的铁律匹配：
        gamma = alpha - current_angle_fore - current_angle_end;
    }

    // --- 5. 坐标投影累加 ---
    // 将三段连杆在 X 和 Y 轴上的投影直接相加，得出最真实的指尖坐标！
    current_x = UPPER_ARM_LENGTH * cosf(alpha) + FORE_ARM_LENGTH * cosf(beta) + L_horiz * cosf(gamma);
    current_y = UPPER_ARM_LENGTH * sinf(alpha) + FORE_ARM_LENGTH * sinf(beta) + L_horiz * sinf(gamma);
}

void Class_Arm_Control::Arm_Drive_Motors()
{
    // 输出值限幅
    Math_Constrain(&target_angle_upper, -63.0f * DEG_TO_RAD, 68.0f * DEG_TO_RAD);
    Math_Constrain(&target_angle_fore, -131.0f * DEG_TO_RAD, 22.0f * DEG_TO_RAD);
    Math_Constrain(&target_angle_end, -40.0f * DEG_TO_RAD, 68.0f * DEG_TO_RAD);
    Math_Constrain(&target_angle_up, -51.0f * DEG_TO_RAD, 57.0f * DEG_TO_RAD);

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
    slope_x.Set_Now_Real(current_x);
    slope_y.Set_Now_Real(current_y);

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
