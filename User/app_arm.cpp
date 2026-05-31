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
Enum_Up_Mode up_mode; // 末端工作模式
Enum_Arm_Zone2_Status Arm_Zone2_Status; // 机械臂二区工作状态
Enum_Arm_Zone3_Status Arm_Zone3_Status; // 机械臂三区工作状态
Enum_Catch_Low_Status Catch_Low_Status; // 吸取下一层KFS任务状态
Enum_Catch_Nomal_Status Catch_Nomal_Status; // 吸取正常KFS任务状态
Enum_Receive_Status Receive_Status; // 回收KFS任务状态
Enum_Arm_Put_Status Arm_Put_Status; // 放置KFS任务状态
// 标志位
uint8_t flag_slope_en; // 使能开始计算斜坡
uint8_t flag_vision_receive; // 视觉接收完成
uint8_t flag_catch_begin; // 机械臂开始吸取KFS
uint8_t flag_catch_ready_over; // 机械臂准备位置完成
uint8_t flag_receive_over;
uint8_t flag_view;
// 视觉接收坐标
Vision_Pos_struct Vision_Pos;
// 视觉坐标高度
Enum_Next_Target_z Next_Target_z;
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

    // 工作状态控制
    switch (Arm_Zone2_Status)
    {
    case ARM_ZONE2_READY:
        {
            Arm_Catch_Ready();
            if (flag_catch_begin && flag_catch_ready_over)
            {
                Arm_Zone2_Status = ARM_ZONE2_CATCH;
            }
            break;
        }
    case ARM_ZONE2_CATCH:
        {
            if (Next_Target_z == HEIGHT_NEG200)
            {
                Arm_Catch_Low_KFS();
            }
            else
            {
                Arm_Catch_Nomal_KFS();
            }

            if (Is_Sucked)
            {
                Arm_Zone2_Status = ARM_ZONE2_RECEIVE;
            }
            break;
        }
    case ARM_ZONE2_RECEIVE:
        {
            Arm_Receive_KFS();
            if (flag_receive_over == 1)
            {
                Arm_Zone2_Status = ARM_ZONE2_READY;
            }
            break;
        }
    }
}

/*
 * 二级状态机：机械臂三区存KFS
 */
void Class_Arm_Control::Task_Zone3()
{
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
    float target_ready_z;
    if (Next_Target_z == HEIGHT_NEG200)
    {
        up_mode = MODE_LOW;
        target_ready_z = ARM_READY_NEG200_Z;
    }
    else if (Next_Target_z == HEIGHT_0)
    {
        up_mode = MODE_NOMAL;
        target_ready_z = ARM_READY_0_Z;
    }
    else if (Next_Target_z == HEIGHT_200)
    {
        up_mode = MODE_NOMAL;
        target_ready_z = ARM_READY_200_Z;
    }
    else if (Next_Target_z == HEIGHT_400)
    {
        up_mode = MODE_NOMAL;
        target_ready_z = ARM_READY_400_Z;
    }

    // 开始运动
    slope_3508.Set_Target(-(target_ready_z - end_level_height) / PULLEY_R / 2.0f);
    slope_x.Set_Target(ARM_READY_X);
    slope_y.Set_Target(ARM_READY_Y);
    Pump_Release_KFS;

    // 等待到位
    if (Math_Abs(current_z - target_ready_z) < 10.0f && Math_Abs(current_x - ARM_READY_X) < 10.0f && Math_Abs(current_y - ARM_READY_Y) < 10.0f)
    {
        flag_catch_ready_over = 1;
    }
    else
    {
        flag_catch_ready_over = 0;
    }

    // 复位状态机
    Catch_Nomal_Status = STEP_NOMAL_CATCH_READY;
    Catch_Low_Status = STEP_LOW_CATCH_EXTEND;
    Receive_Status = STEP_RECEIVE_LIFT;
}

/*
 * 三级状态机：机械臂吸取上一层（常规）KFS
 */
void Class_Arm_Control::Arm_Catch_Nomal_KFS()
{
    static uint8_t View_Counter = 0;
    static uint32_t View_start_tick = 0;
    static float View_Target_x, View_Target_y;

    switch (Catch_Nomal_Status)
    {
    case STEP_NOMAL_CATCH_READY:
        {
            View_start_tick = HAL_GetTick();
            Catch_Nomal_Status = STEP_NOMAL_CATCH_AIM;
            break;
        }
    case STEP_NOMAL_CATCH_AIM:
        {
            // 清空缓存数据
            if (View_Counter == 0)
            {
                View_Target_x = 0.0f;
                View_Target_y = 0.0f;
            }
            // 收到数据累加求平均
            if (flag_vision_receive)
            {
                flag_vision_receive = 0;

                View_Target_x += Reality_Pos_x;
                View_Target_y += Reality_Pos_y;
                View_Counter++;

                if (View_Counter >= 20)
                {
                    View_Counter = 0;
                    View_Target_x /= 20.0f;
                    View_Target_y /= 20.0f;

                    Catch_Nomal_Status = STEP_NOMAL_CATCHING;
                }
            }

            if (HAL_GetTick() - View_start_tick > 5000)
            {
                View_Counter = 0;
                Catch_Nomal_Status = STEP_NOMAL_BLIND_CATCHING;
            }
            break;
        }
    case STEP_NOMAL_CATCHING:
        {
            slope_x.Set_Target(View_Target_x);
            slope_y.Set_Target(View_Target_y);
            Pump_Suck_KFS;
            break;
        }
    case STEP_NOMAL_BLIND_CATCHING:
        {
            slope_x.Set_Target(ARM_BLIND_X);
            slope_y.Set_Target(ARM_BLIND_Y);
            Pump_Suck_KFS;
            break;
        }
    }
}

/*
 * 三级状态机：机械臂吸取下一层KFS
 */
void Class_Arm_Control::Arm_Catch_Low_KFS()
{
    static uint8_t View_Counter = 0;
    static uint32_t View_start_tick = 0;
    static float View_Target_x, View_Target_y;

    // 状态机
    switch (Catch_Low_Status)
    {
    case STEP_LOW_CATCH_EXTEND:
        {
            // 末端置于x轴的安全位置
            slope_x.Set_Target(ARM_SAFE_X);

            if (Math_Abs(current_x - ARM_SAFE_X) < 10.0f)
            {
                Catch_Low_Status = STEP_LOW_CATCH_LOWER;
            }
            break;
        }
    case STEP_LOW_CATCH_LOWER:
        {
            // 3508控制z轴降到底部
            slope_3508.Set_Target(-2.0f); // 预留0.1容错

            if (Math_Abs(motor_3508.Get_Now_Angle() + 2.0f) < 0.5f)
            {
                Catch_Low_Status = STEP_LOW_CATCH_AIM;
                View_start_tick = HAL_GetTick();
            }
            break;
        }
    case STEP_LOW_CATCH_AIM:
        {
            // 清空缓存数据
            if (View_Counter == 0)
            {
                View_Target_x = 0.0f;
                View_Target_y = 0.0f;
            }
            // 收到数据累加求平均
            if (flag_vision_receive)
            {
                flag_vision_receive = 0;

                View_Target_x += Reality_Pos_x;
                View_Target_y += Reality_Pos_y;
                View_Counter++;

                if (View_Counter >= 20)
                {
                    View_Counter = 0;
                    View_Target_x /= 20.0f;
                    View_Target_y /= 20.0f;
                    flag_view = 1;

                    Catch_Low_Status = STEP_LOW_CATCHING;
                }
            }

            if (HAL_GetTick() - View_start_tick > 5000)
            {
                flag_view = 0;
                View_Counter = 0;
                Catch_Low_Status = STEP_LOW_BLIND_CATCHING;
            }
            break;
        }
    case STEP_LOW_CATCHING:
        {
            // 达妙控制xy轴微调并吸取
            slope_x.Set_Target(View_Target_x);
            slope_y.Set_Target(View_Target_y);
            Pump_Suck_KFS;
            break;
        }
    case STEP_LOW_BLIND_CATCHING:
        {
            slope_x.Set_Target(ARM_BLIND_X);
            slope_y.Set_Target(ARM_BLIND_Y);
            Pump_Suck_KFS;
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
            flag_receive_over = 0;
            // 高度进入安全区
            if (current_z > SAFE_DSI_TO_UP)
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
            flag_receive_over = 1;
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

    slope_x.Set_Target(ARM_READY_X);
    slope_y.Set_Target(ARM_READY_Y);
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
            slope_x.Set_Target(ARM_READY_X);
            slope_y.Set_Target(ARM_READY_Y);

            if (Math_Abs(ARM_READY_X - current_x) < 10.0f && Math_Abs(ARM_READY_Y - current_y) < 10.0f)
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
    Reality_Pos_x = current_camera_x + Vision_Pos.Vision_Pos_y;
    Reality_Pos_y = current_camera_y - Vision_Pos.Vision_Pos_x;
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
        target_angle_up = -DOWN_ANGLE;
        end_level_length = END_ARM_LENGTH + cos(DOWN_ANGLE) * UP_FIXED_HIGH;
    }

    // 计算斜边
    float center_sq = (target_x - end_level_length) * (target_x - end_level_length) + target_y * target_y;
    float center = sqrtf(center_sq);

    // 计算大臂和小臂之间的内角
    float upper_sq = UPPER_ARM_LENGTH * UPPER_ARM_LENGTH;
    float fore_sq = FORE_ARM_LENGTH * FORE_ARM_LENGTH;

    // 中间变量
    float cos_upper_center = (upper_sq + center_sq - fore_sq) / (2 * UPPER_ARM_LENGTH * center);
    float cos_upper_fore = (upper_sq + fore_sq - center_sq) / (2 * UPPER_ARM_LENGTH * FORE_ARM_LENGTH);
    float cos_fore_center = (fore_sq + center_sq - upper_sq) / (2 * FORE_ARM_LENGTH * center);

    // 安全限幅
    Math_Constrain(&cos_upper_center, -1.0f, 1.0f);
    Math_Constrain(&cos_upper_fore, -1.0f, 1.0f);
    Math_Constrain(&cos_fore_center, -1.0f, 1.0f);
    // 反余弦计算
    float angle_upper_center = acosf(cos_upper_center);
    float angle_upper_fore = acosf(cos_upper_fore);
    float angle_fore_center = acosf(cos_fore_center);
    float angle_center_base = atan2f(target_y, target_x - end_level_length);

    // 计算目标输出角度
    target_angle_upper = angle_upper_center + angle_center_base;
    target_angle_fore = -(180.0f * DEG_TO_RAD - angle_upper_fore);
    target_angle_end = -(90.0f * DEG_TO_RAD - angle_fore_center - (90.0f * DEG_TO_RAD - angle_center_base));
}

void Class_Arm_Control::Arm_Solve_FK()
{
    // 获取真实角度
    current_angle_upper = motor_dm[0].Get_Now_Angle(); // 大臂
    current_angle_fore = motor_dm[1].Get_Now_Angle(); // 小臂
    current_angle_end = motor_dm[2].Get_Now_Angle(); // 手腕
    current_angle_up = motor_dm[3].Get_Now_Angle(); // 俯仰

    // 独立计算Z轴
    // 根据俯仰角度直接计算高度偏移
    end_level_height = sinf(current_angle_up) * UP_FIXED_HIGH - SUCKER_LENGTH;
    current_z = end_level_height - motor_3508.Get_Now_Angle() * PULLEY_R * 2.0f;

    // 末端水平投影
    float L_horiz = END_ARM_LENGTH + cosf(current_angle_up) * UP_FIXED_HIGH;

    // 向量累加
    float alpha = current_angle_upper;
    float beta = alpha + current_angle_fore;
    float gamma = beta + current_angle_end;

    // 坐标投影累加
    current_camera_x = UPPER_ARM_LENGTH * cosf(alpha) + FORE_ARM_LENGTH * cosf(beta);
    current_camera_y = UPPER_ARM_LENGTH * sinf(alpha) + FORE_ARM_LENGTH * sinf(beta);

    // 吸盘实际坐标
    current_x = current_camera_x + L_horiz * cosf(gamma);
    current_y = current_camera_y + L_horiz * sinf(gamma);
}

void Class_Arm_Control::Arm_Drive_Motors()
{
    // 输出值限幅
    Math_Constrain(&target_angle_upper, 0.0f, 180.0f * DEG_TO_RAD);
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
