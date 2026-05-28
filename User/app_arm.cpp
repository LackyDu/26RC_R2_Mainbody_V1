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
Class_PID torque_PID[4];
// 路径规划斜坡
Class_Slope slope_x;
Class_Slope slope_y;
// 状态联合体
Enum_Up_Mode up_mode; // 机械臂末端工作模式
Enum_Catch_Low_Status Catch_Low_Status; // 机械臂吸取下一层KFS任务状态
Enum_Receive_Status Receive_Status; // 机械臂回收KFS任务状态
Enum_Arm_Zone2_Status Arm_Zone2_Status; // 机械臂二区工作状态
Enum_Arm_Zone3_Status Arm_Zone3_Status; // 机械臂三区工作状态
Enum_Arm_Work_Directions Arm_Work_Directions; // 机械臂吸取方向
Enum_Arm_Receive_Positions Arm_Receive_Positions = ARM_RECEIVE_LEFT; // 机械臂存放位置
Enum_Arm_Put_Status Arm_Put_Status;
// 标志位
uint8_t flag_slope_en; // 使能开始计算斜坡
uint8_t flag_vision_receive; // 视觉数据接收完成
uint8_t flag_KFS_exist[3] = {0, 1, 1}; // 对应位置是否有KFS（[0]左侧[1]吸盘[2]右侧）
// 视觉接收坐标
Vision_Pos_struct Vision_Pos;
// 视觉接受指令
uint8_t Vision_Cmd;
//========================================================================

/* 机械臂中断回调函数（主状态机） */
void Class_Arm_Control::TIM_Task_PeriodElapsedCallback()
{
    // 二区任务
    Task_Zone2();

    // 三区任务
    // Task_Zone3();
}

/*
 * 二级状态机：机械臂二区取KFS
 */
void Class_Arm_Control::Task_Zone2()
{
    // 坐标变换
    Set_Relative_To_Reality();

    // 视觉控制取KFS取方向
    switch (Vision_Cmd)
    {
    case 0x01:
        {
            Arm_Work_Directions = ARM_WORK_LEFT;
            break;
        }
    case 0x02:
        {
            Arm_Work_Directions = ARM_WORK_FRONT;
            break;
        }
    case 0x03:
        {
            Arm_Work_Directions = ARM_WORK_RIGHT;
            break;
        }
    }

    // 工作状态控制
    switch (Arm_Zone2_Status)
    {
    case ARM_ZONE2_READY:
        {
            Arm_Catch_Ready();
            break;
        }
    case ARM_ZONE2_CATCH:
        {
            if (Reality_Pos_z < 0.0f)
            {
                Arm_Catch_Low_KFS();
            }
            else
            {
                Arm_Catch_Nomal_KFS();
            }
            break;
        }
    case ARM_ZONE2_RECEIVE:
        {
            Arm_Receive_KFS();
            break;
        }
    }
}

/*
 * 二级状态机：机械臂三区存KFS
 */
void Class_Arm_Control::Task_Zone3()
{
    // 正向工作
    Arm_Work_Directions = ARM_WORK_FRONT;

    switch (Arm_Zone3_Status)
    {
    case ARM_ZONE3_READY:
        {
            Arm_Put_Ready();
            break;
        }
    case ARM_ZONE3_PUT:
        {
            Arm_Put_KFS();
            break;
        }
    }
}

/*
 * 三级状态机：机械臂置于准备位置
 */
void Class_Arm_Control::Arm_Catch_Ready()
{
    up_mode = MODE_NOMAL;
    if (Arm_Work_Directions == ARM_WORK_FRONT)
    {
        slope_x.Set_Target(ARM_READY_F_X);
        slope_y.Set_Target(ARM_READY_F_Y);
    }
    if (Arm_Work_Directions == ARM_WORK_LEFT)
    {
        slope_x.Set_Target(ARM_READY_L_X);
        slope_y.Set_Target(ARM_READY_L_Y);
    }
    if (Arm_Work_Directions == ARM_WORK_RIGHT)
    {
        slope_x.Set_Target(ARM_READY_R_X);
        slope_y.Set_Target(ARM_READY_R_Y);
    }
    slope_3508.Set_Target(-(ARM_READY_Z - end_level_height) / PULLEY_R / 2.0f);
    Pump_Release_KFS;

    // KFS状态机回到初始状态
    Catch_Low_Status = STEP_CATCH_EXTEND;
    Receive_Status = STEP_RECEIVE_LIFT;
}

/*
 * 三级状态机：机械臂吸取上一层（常规）KFS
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
            slope_x.Set_Target(Reality_Pos_x);
            slope_y.Set_Target(Reality_Pos_y);
            Pump_Suck_KFS;
        }
    }
}

/*
 * 三级状态机：机械臂吸取下一层KFS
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
            if (Arm_Work_Directions == ARM_WORK_FRONT)
            {
                // 末端置于y轴的安全位置
                slope_y.Set_Target(ARM_SAFE_Y);

                if (Math_Abs(current_y - ARM_SAFE_Y) < 10.0f)
                {
                    Catch_Low_Status = STEP_CATCH_LOWER;
                }
            }
            else
            {
                Catch_Low_Status = STEP_CATCH_LOWER;
            }
            break;
        }
    case STEP_CATCH_LOWER:
        {
            // 3508控制z轴降到底部
            slope_3508.Set_Target(-0.1f); // 预留0.1容错

            if (Math_Abs(motor_3508.Get_Now_Angle() + 0.1f) < 0.5f)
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
                slope_x.Set_Target(Reality_Pos_x);
                slope_y.Set_Target(Reality_Pos_y);
                Pump_Suck_KFS;
            }
            break;
        }
    case STEP_CATCH_OVER:
        {
            break;
        }
    }
}

/*
 * 三级状态机：机械臂回收KFS
 */
void Class_Arm_Control::Arm_Receive_KFS()
{
    // 选择末端模式
    up_mode = MODE_NOMAL;

    // 吹气时间戳
    static uint32_t blow_start_tick = 0;

    // z轴回收
    slope_3508.Set_Target(-(ARM_RECEIVE_Z - end_level_height) / PULLEY_R / 2.0f);

    switch (Receive_Status)
    {
    case STEP_RECEIVE_LIFT:
        {
            // 高度进入安全区
            if (current_z > SAFE_DSI_TO_360)
            {
                Receive_Status = STEP_RECEIVEING;
            }
            break;
        }
    case STEP_RECEIVEING:
        {
            if (Arm_Receive_Positions == ARM_RECEIVE_LEFT)
            {
                Arm_Work_Directions = ARM_WORK_LEFT;
                slope_x.Set_Target(ARM_RECEIVE_L_X);
                slope_y.Set_Target(ARM_RECEIVE_L_Y);
                // 等待 XYZ 到位
                if (Math_Abs(ARM_RECEIVE_L_X - current_x) < 10.0f && Math_Abs(ARM_RECEIVE_L_Y - current_y) < 10.0f && Math_Abs(ARM_RECEIVE_Z - current_z) < 10.0f)
                {
                    Receive_Status = STEP_RECEIVE_RELEASE;
                }
            }
            else if (Arm_Receive_Positions == ARM_RECEIVE_RIGHT)
            {
                Arm_Work_Directions = ARM_WORK_RIGHT;
                slope_x.Set_Target(ARM_RECEIVE_R_X);
                slope_y.Set_Target(ARM_RECEIVE_R_Y);
                // 等待 XYZ 到位
                if (Math_Abs(ARM_RECEIVE_R_X - current_x) < 10.0f && Math_Abs(ARM_RECEIVE_R_Y - current_y) < 10.0f && Math_Abs(ARM_RECEIVE_Z - current_z) < 10.0f)
                {
                    Receive_Status = STEP_RECEIVE_RELEASE;
                }
            }
            break;
        }
    case STEP_RECEIVE_RELEASE:
        {
            // 松开吸盘，气瓶吹气
            Pump_Release_KFS;
            Blow_Enable;

            // 记录时间戳
            blow_start_tick = HAL_GetTick();

            Receive_Status = STEP_RECEIVE_BLOWING;
            break;
        }
    case STEP_RECEIVE_BLOWING:
        {
            // 到 200ms 关气
            if (HAL_GetTick() - blow_start_tick >= 200)
            {
                Receive_Status = STEP_RECEIVE_OVER;
                Blow_Disable;
            }
            break;
        }
    case STEP_RECEIVE_OVER:
        {
            break;
        }
    }
}

/*
 * 三级状态机：机械臂置于准备位置
 */
void Class_Arm_Control::Arm_Put_Ready()
{
    // 选择末端模式
    up_mode = MODE_NOMAL;

    slope_x.Set_Target(ARM_READY_F_X);
    slope_y.Set_Target(ARM_READY_F_Y);
    slope_3508.Set_Target(-(ARM_RECEIVE_Z - end_level_height) / PULLEY_R / 2.0f);
    Pump_Suck_KFS;

    // KFS状态机回到初始状态
    Arm_Put_Status = STEP_PUT_RISING;
}

/*
 * 三级状态机：机械臂放置KFS
 */
void Class_Arm_Control::Arm_Put_KFS()
{
    // 吹气时间戳
    static uint32_t blow_start_tick = 0;

    switch (Arm_Put_Status)
    {
    case STEP_PUT_RISING:
        {
            // 3508抬升
            float target_3508_angle = -(ARM_PUT_SECOND_Z - end_level_height) / PULLEY_R / 2.0f;
            Math_Constrain(&target_3508_angle, -32.0f, 0.0f);
            slope_3508.Set_Target(target_3508_angle);

            if (Math_Abs(ARM_PUT_SECOND_Z - current_z) < 10.0f)
            {
                Arm_Put_Status = STEP_PUT_PUSH;
            }
            break;
        }
    case STEP_PUT_PUSH:
        {
            slope_x.Set_Target(ARM_PUT_SECOND_X);
            slope_y.Set_Target(ARM_PUT_SECOND_Y);
            if (Math_Abs(ARM_PUT_SECOND_X - current_x) < 10.0f && Math_Abs(ARM_PUT_SECOND_Y - current_y) < 10.0f)
            {
                Arm_Put_Status = STEP_PUT_RELEASE;
            }
            break;
        }
    case STEP_PUT_RELEASE:
        {
            // 松开吸盘，气瓶吹气
            Pump_Release_KFS;
            Blow_Enable;

            // 记录时间戳
            blow_start_tick = HAL_GetTick();

            Arm_Put_Status = STEP_PUT_BLOWING;
            break;
        }
    case STEP_PUT_BLOWING:
        {
            // 到 200ms 关气
            if (HAL_GetTick() - blow_start_tick >= 200)
            {
                Blow_Disable;
                Arm_Put_Status = STEP_PUT_PULL;
            }
            break;
        }
    case STEP_PUT_PULL:
        {
            slope_x.Set_Target(ARM_READY_F_X);
            slope_y.Set_Target(ARM_READY_F_Y);

            if (Math_Abs(ARM_READY_F_X - current_x) < 10.0f && Math_Abs(ARM_READY_F_Y - current_y) < 10.0f)
            {
                Arm_Put_Status = STEP_PULL_DOWN;
            }
            break;
        }
    case STEP_PULL_DOWN:
        {
            slope_3508.Set_Target(-(ARM_RECEIVE_Z - end_level_height) / PULLEY_R / 2.0f);
            if (Math_Abs(ARM_RECEIVE_Z - current_z) < 10.0f)
            {
                Arm_Put_Status = STEP_PUT_OVER;
            }
            break;
        }
    case STEP_PUT_OVER:
        {
            break;
        }
    }
}


/*
 * 坐标变换，将视觉发来相对于机械臂末端的相对坐标映射为全平面的绝对坐标
 */
void Class_Arm_Control::Set_Relative_To_Reality()
{
    Reality_Pos_z = current_z + Vision_Pos.Vision_Pos_z;
    if (Arm_Work_Directions == ARM_WORK_LEFT)
    {
        Reality_Pos_x = current_camera_x + Vision_Pos.Vision_Pos_y;
        Reality_Pos_y = current_camera_y - Vision_Pos.Vision_Pos_x;
    }
    else if (Arm_Work_Directions == ARM_WORK_FRONT)
    {
        Reality_Pos_x = current_camera_x + Vision_Pos.Vision_Pos_x;
        Reality_Pos_y = current_camera_y + Vision_Pos.Vision_Pos_y;
    }
    else if (Arm_Work_Directions == ARM_WORK_RIGHT)
    {
        Reality_Pos_x = current_camera_x - Vision_Pos.Vision_Pos_y;
        Reality_Pos_y = current_camera_y + Vision_Pos.Vision_Pos_x;
    }
}

//========================================================================
//===========================以下是机械臂解算相关=============================
//========================================================================
void Class_Arm_Control::Init()
{
    // 竖直大疆初始化
    motor_3508.Init(&hfdcan1, Motor_DJI_ID_0x203, Motor_DJI_Control_Method_ANGLE);
    motor_3508.PID_Omega.Init(4.5f, 0.0006f, 0.0f, 0.0f, 10.0f * PI, 16.0f * PI, 0.001f, 0.005f);
    motor_3508.PID_Angle.Init(10.0f, 0.5f, 0.0f, 0.0f, 5.0f * PI, 5.0f * PI, 0.001f, 0.001f);

    // 水平机械臂达妙初始化
    motor_dm[0].Init(&hfdcan2, 0x10, 0x00, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 20.0f, 10.261194f);
    motor_dm[1].Init(&hfdcan2, 0x11, 0x01, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 20.0f, 10.261194f);
    motor_dm[2].Init(&hfdcan2, 0x12, 0x02, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 10.0f, 10.261194f);
    motor_dm[3].Init(&hfdcan2, 0x13, 0x03, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 10.0f, 10.261194f);

    motor_dm[0].Set_K_P(300.0f);
    motor_dm[0].Set_K_D(2.0f);
    motor_dm[1].Set_K_P(100.0f);
    motor_dm[1].Set_K_D(2.0f);
    motor_dm[2].Set_K_P(70.0f);
    motor_dm[2].Set_K_D(1.5f);
    motor_dm[3].Set_K_P(80.0f);
    motor_dm[3].Set_K_D(1.5f);

    // 力矩PID初始化
    torque_PID[0].Init(200.0f, 0.0f, 0.0f, 0.0f, 3.0f, 3.0f, 0.001f, 0.005f);
    torque_PID[1].Init(100.0f, 0.0f, 0.0f, 0.0f, 3.0f, 3.0f, 0.001f, 0.005f);
    torque_PID[2].Init(20.0f, 0.0f, 0.0f, 0.0f, 2.0f, 2.0f, 0.001f, 0.005f);
    torque_PID[3].Init(80.0f, 0.0f, 0.0f, 0.0f, 2.0f, 2.0f, 0.001f, 0.005f);

    // 斜坡函数初始化
    slope_3508.Init(0.02f, 0.02, Slope_First_REAL);
    slope_dm[0].Init(0.005f, 0.005f, Slope_First_REAL);
    slope_dm[1].Init(0.01f, 0.01f, Slope_First_REAL);
    slope_dm[2].Init(0.01f, 0.01f, Slope_First_REAL);
    slope_dm[3].Init(0.005f, 0.005f, Slope_First_REAL);
    slope_x.Init(1.5f, 1.5f, Slope_First_TARGET);
    slope_y.Init(1.5f, 1.5f, Slope_First_TARGET);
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
    if (Arm_Work_Directions == ARM_WORK_LEFT)
    {
        wrist_x = target_x - end_level_length;
        wrist_y = target_y;
    }
    else if (Arm_Work_Directions == ARM_WORK_FRONT)
    {
        wrist_x = target_x;
        wrist_y = target_y - end_level_length;
    }
    else if (Arm_Work_Directions == ARM_WORK_RIGHT)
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
    if (Arm_Work_Directions == ARM_WORK_LEFT)
    {
        target_angle_upper = (angle_upper_center + angle_center_base - 90.0f * DEG_TO_RAD);
        target_angle_fore = -(180.0f * DEG_TO_RAD - angle_upper_fore);
        target_angle_end = -(90.0f * DEG_TO_RAD - angle_fore_center - (90.0f * DEG_TO_RAD - angle_center_base));
    }
    else if (Arm_Work_Directions == ARM_WORK_FRONT)
    {
        target_angle_upper = (angle_upper_center + angle_center_base - 90.0f * DEG_TO_RAD);
        target_angle_fore = -(180.0f * DEG_TO_RAD - angle_upper_fore);
        target_angle_end = 90.0f * DEG_TO_RAD - (90.0f * DEG_TO_RAD - angle_fore_center - (90.0f * DEG_TO_RAD - angle_center_base));
    }
    // 向右和向左对称，符号相反
    else if (Arm_Work_Directions == ARM_WORK_RIGHT)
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
    current_angle_fore = motor_dm[1].Get_Now_Angle(); // 小臂
    current_angle_end = motor_dm[2].Get_Now_Angle(); // 手腕
    current_angle_up = motor_dm[3].Get_Now_Angle(); // 俯仰

    // --- 2. Z 轴实际高度 ---
    end_level_height = sinf(current_angle_up) * UP_FIXED_HIGH - SUCKER_LENGTH; // 吸盘相对大臂的高度
    current_z = end_level_height - motor_3508.Get_Now_Angle() * PULLEY_R * 2.0f;

    // --- 3. 末端水平投影长度 ---
    float L_horiz = END_ARM_LENGTH + cosf(current_angle_up) * UP_FIXED_HIGH;

    // --- 4. 纯几何正运动学 ---
    float alpha = current_angle_upper + 90.0f * DEG_TO_RAD;
    float beta = alpha + current_angle_fore;
    float gamma = beta + current_angle_end;

    // --- 5. 坐标投影累加 ---
    // 末端载摄像头电机实际坐标
    current_camera_x = UPPER_ARM_LENGTH * cosf(alpha) + FORE_ARM_LENGTH * cosf(beta);
    current_camera_y = UPPER_ARM_LENGTH * sinf(alpha) + FORE_ARM_LENGTH * sinf(beta);

    // 末端吸盘实际坐标
    current_x = current_camera_x + L_horiz * cosf(gamma);
    current_y = current_camera_y + L_horiz * sinf(gamma);
}

void Class_Arm_Control::Arm_Drive_Motors()
{
    // 输出值限幅
    Math_Constrain(&target_angle_upper, -60.0f * DEG_TO_RAD, 85.0f * DEG_TO_RAD);
    Math_Constrain(&target_angle_fore, -140.0f * DEG_TO_RAD, 140.0f * DEG_TO_RAD);
    Math_Constrain(&target_angle_end, -120.0f * DEG_TO_RAD, 120.0f * DEG_TO_RAD);
    Math_Constrain(&target_angle_up, -65.0f * DEG_TO_RAD, 40.0f * DEG_TO_RAD);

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
    torque_PID[3].Set_Now(motor_dm[3].Get_Now_Angle());

    // 力矩PID 目标值输出给力矩
    torque_PID[0].Set_Target(slope_dm[0].Get_Out());
    torque_PID[1].Set_Target(slope_dm[1].Get_Out());
    torque_PID[2].Set_Target(slope_dm[2].Get_Out());
    torque_PID[3].Set_Target(slope_dm[3].Get_Out());

    // 力矩PID 计算力矩环输出
    torque_PID[0].TIM_Calculate_PeriodElapsedCallback();
    torque_PID[1].TIM_Calculate_PeriodElapsedCallback();
    torque_PID[2].TIM_Calculate_PeriodElapsedCallback();
    torque_PID[3].TIM_Calculate_PeriodElapsedCallback();

    // 力矩PID 输出给电机力矩
    motor_dm[0].Set_Control_Torque(torque_PID[0].Get_Out());
    motor_dm[1].Set_Control_Torque(torque_PID[1].Get_Out());
    motor_dm[2].Set_Control_Torque(torque_PID[2].Get_Out());
    motor_dm[3].Set_Control_Torque(torque_PID[3].Get_Out());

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
