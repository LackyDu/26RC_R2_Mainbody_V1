#include "app_arm.h"

#include "vofa_setting.h"
//========================================================================
//===========================以下是机械臂控制相关=============================
//========================================================================
// 定义电机类
Class_Motor_DM_Normal motor_dm[4]; //序号从顶端到末端
Class_Motor_DJI_C620 motor_3508;
// 电机输出斜坡
Class_Slope slope_dm;
Class_Slope slope_3508;
// 扭矩PID
Class_PID torque_PID;
// 路径规划
Class_CubicPlanner planner_x;
Class_CubicPlanner planner_y;
// 手腕机械臂规划
Class_CubicPlanner planner_gamma;
// 状态联合体
Enum_Up_Mode up_mode; // 末端工作模式
Enum_Arm_Zone2_Status Arm_Zone2_Status; // 机械臂二区工作状态
Enum_Arm_Zone3_Status Arm_Zone3_Status; // 机械臂三区工作状态
Enum_Catch_Low_Status Catch_Low_Status; // 吸取下一层KFS任务状态
Enum_Catch_Nomal_Status Catch_Nomal_Status; // 吸取正常KFS任务状态
Enum_Receive_Status Receive_Status; // 回收KFS任务状态
Enum_Put_Status Arm_Put_Status; // 放置KFS任务状态
Enum_Get_Status Arm_Get_Status; // 取回KFS任务状态
// 标志位
uint8_t flag_vision_receive; // 视觉接收完成
uint8_t flag_catch_begin; // 机械臂开始吸取KFS
uint8_t flag_catch_ready_over; // 机械臂准备位置完成
uint8_t flag_catch_over; // 机械臂吸取完成
uint8_t flag_receive_over; // 机械臂回收完成

uint8_t flag_put_begin; // 机械臂开始放置KFS
uint8_t flag_put_ready_over; // 机械臂放置准备完成
uint8_t flag_get_over; // 机械臂取存完成
uint8_t flag_put_over;
uint8_t flag_zone = 1; // 任务区标志位
bool flag_kfs_pos[2] = {false, false}; // KFS所在位置 [0]表示机械臂吸盘 [1]表示右侧存放吸盘
// 视觉接收坐标
Vision_Pos_struct Vision_Pos;
// 视觉坐标高度
Enum_Next_Target_z Next_Target_z;
//========================================================================

/** 机械臂中断回调函数（主状态机） */
void Class_Arm_Control::TIM_Task_PeriodElapsedCallback()
{
    // 给底盘发送数据
    transmit_chassis_data();

    if (init_finished)
    {
        if (flag_zone == 1)
        {
            // 一区任务
            Task_Zone1();
        }
        else if (flag_zone == 2)
        {
            // 二区任务
            Task_Zone2();
        }
        else if (flag_zone == 3)
        {
            // 三区任务
            Task_Zone3();
        }
    }
}

void Class_Arm_Control::Task_Zone1()
{
    // 0x15进入视觉观察高度
    //if (chassis_cmd==0x15)
    if (VofaData[17])
    {
        up_mode = MODE_LOW;
        slope_3508.Set_Target(-(ARM_VIEW_Z - end_level_height) / PULLEY_R / 2.0f);
        Set_Cartesian_Target(ARM_VIEW_X,ARM_VIEW_Y, 0.0f, 2.0f);
    }
    else
    {
        up_mode = MODE_NOMAL;
        slope_3508.Set_Target(-(ARM_READY_200_Z - end_level_height) / PULLEY_R / 2.0f);
        Set_Cartesian_Target(ARM_READY_X,ARM_READY_Y, 0.0f, 2.0f);
    }
    Pump_Disable;
    Pump_Release_KFS;
}

/**
 * 二级状态机：机械臂二区取KFS
 */
void Class_Arm_Control::Task_Zone2()
{
    // 开气泵
    Pump_Enable;

    // 坐标变换
    Set_Relative_To_Reality();

    // 工作状态控制
    switch (Arm_Zone2_Status)
    {
    case ARM_ZONE2_READY:
        {
            Arm_Catch_Ready();

            // 复位标志位
            flag_catch_over = 0;
            flag_put_over = 0;

            // 手中没有KFS
            // 准备完成且视觉发送抓取信号
            if (!flag_kfs_pos[0] && flag_catch_begin && flag_catch_ready_over)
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
                // 修改KFS位置标志位
                flag_kfs_pos[0] = true;

                // 抓取成功
                flag_catch_over = 1;

                // 存放/保持逻辑
                if (!flag_kfs_pos[1])
                {
                    Arm_Zone2_Status = ARM_ZONE2_RECEIVE;
                }
                else if (flag_kfs_pos[1])
                {
                    Arm_Zone2_Status = ARM_ZONE2_HOLD;
                }
            }
            break;
        }
    case ARM_ZONE2_RECEIVE:
        {
            Arm_Receive_KFS();
            if (flag_receive_over)
            {
                flag_receive_over = 0;

                flag_kfs_pos[0] = false;
                flag_kfs_pos[1] = true;
                Arm_Zone2_Status = ARM_ZONE2_READY;
            }
            break;
        }
    case ARM_ZONE2_HOLD:
        {
            Arm_Holding_KFS();
            if (!flag_kfs_pos[0])
            {
                Arm_Zone2_Status = ARM_ZONE2_READY;
            }
            break;
        }
    }
}

/**
 * 二级状态机：机械臂三区存KFS
 */
void Class_Arm_Control::Task_Zone3()
{
    // 开气泵
    Pump_Enable;

    switch (Arm_Zone3_Status)
    {
    case ARM_ZONE3_READY:
        {
            Arm_Put_Ready();

            // 复位标志位
            flag_catch_over = 0;
            flag_put_over = 0;

            if (flag_kfs_pos[0] && flag_put_begin && flag_put_ready_over)
            {
                Arm_Zone3_Status = ARM_ZONE3_PUT;
            }
            else if (!flag_kfs_pos[0] && flag_kfs_pos[1])
            {
                Arm_Zone3_Status = ARM_ZONE3_GET;
            }
            break;
        }
    case ARM_ZONE3_PUT:
        {
            Arm_Put_KFS();
            if (flag_put_over)
            {
                flag_kfs_pos[0] = false;
                Arm_Zone3_Status = ARM_ZONE3_READY;
            }
            break;
        }
    case ARM_ZONE3_GET:
        {
            Arm_Get_KFS();
            if (flag_get_over)
            {
                flag_get_over = 0;

                flag_kfs_pos[0] = true;
                flag_kfs_pos[1] = false;
                Arm_Zone3_Status = ARM_ZONE3_READY;
            }
            break;
        }
    }
}

/**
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
    Set_Cartesian_Target(ARM_READY_X,ARM_READY_Y, 0.0f, 2.0f);
    Pump_Release_KFS;

    // 等待到位
    if (Math_Abs(current_x - ARM_READY_X) < ARRIVED_DISTANCE && Math_Abs(current_y - ARM_READY_Y) < ARRIVED_DISTANCE && Math_Abs(current_z - target_ready_z) < ARRIVED_DISTANCE)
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

/**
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

                if (View_Counter >= 10)
                {
                    View_Counter = 0;
                    View_Target_x /= 10.0f;
                    View_Target_y /= 10.0f;

                    Catch_Nomal_Status = STEP_NOMAL_CATCHING;
                }
            }

            if (HAL_GetTick() - View_start_tick > 3000)
            {
                View_Counter = 0;
                Catch_Nomal_Status = STEP_NOMAL_BLIND_CATCHING;
            }
            break;
        }
    case STEP_NOMAL_CATCHING:
        {
            Set_Cartesian_Target(View_Target_x, View_Target_y, 0.0f, 2.0f);
            Pump_Suck_KFS;
            break;
        }
    case STEP_NOMAL_BLIND_CATCHING:
        {
            Set_Cartesian_Target(ARM_BLIND_X,ARM_BLIND_Y, 0.0f, 2.0f);
            Pump_Suck_KFS;
            break;
        }
    }
}

/**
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
            Set_Cartesian_Target(ARM_SAFE_X,ARM_READY_Y, 0.0f, 2.0f);

            if (Math_Abs(current_x - ARM_SAFE_X) < ARRIVED_DISTANCE)
            {
                Catch_Low_Status = STEP_LOW_CATCH_LOWER;
            }
            break;
        }
    case STEP_LOW_CATCH_LOWER:
        {
            // 3508控制z轴降到底部
            slope_3508.Set_Target(-2.5f); // 预留1.0容错

            if (Math_Abs(motor_3508.Get_Now_Angle() + 2.5f) < 0.5f)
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

                if (View_Counter >= 10)
                {
                    View_Counter = 0;
                    View_Target_x /= 10.0f;
                    View_Target_y /= 10.0f;

                    Catch_Low_Status = STEP_LOW_CATCHING;
                }
            }

            if (HAL_GetTick() - View_start_tick > 3000)
            {
                View_Counter = 0;
                Catch_Low_Status = STEP_LOW_BLIND_CATCHING;
            }
            break;
        }
    case STEP_LOW_CATCHING:
        {
            // 达妙控制xy轴微调并吸取
            Set_Cartesian_Target(View_Target_x, View_Target_y, 0.0f, 2.0f);
            Pump_Suck_KFS;
            break;
        }
    case STEP_LOW_BLIND_CATCHING:
        {
            Set_Cartesian_Target(ARM_BLIND_X,ARM_BLIND_Y, 0.0f, 2.0f);
            Pump_Suck_KFS;
            break;
        }
    }
}

/**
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
            if (current_z > SAFE_DSI_TO_UP)
            {
                Receive_Status = STEP_RECEIVEING_POS1;
            }
            break;
        }
    case STEP_RECEIVEING_POS1:
        {
            Set_Cartesian_Target(ARM_RECEIVE_POS1_X,ARM_RECEIVE_POS1_Y, 0.0f, 2.0f);
            // 等待 XYZ 到位
            if (Math_Abs(ARM_RECEIVE_POS1_X - current_x) < ARRIVED_DISTANCE && Math_Abs(ARM_RECEIVE_POS1_Y - current_y) < ARRIVED_DISTANCE && Math_Abs(ARM_RECEIVE_Z - current_z) < ARRIVED_DISTANCE)
            {
                Receive_Status = STEP_RECEIVEING_POS2;
            }
            break;
        }
    case STEP_RECEIVEING_POS2:
        {
            Set_Cartesian_Target(ARM_RECEIVE_POS2_X,ARM_RECEIVE_POS2_Y, ARM_RECEIVE_R_ANGLE, 2.0f);
            // 等待 XY 到位
            if (Math_Abs(ARM_RECEIVE_POS2_X - current_x) < ARRIVED_DISTANCE && Math_Abs(ARM_RECEIVE_POS2_Y - current_y) < ARRIVED_DISTANCE)
            {
                Receive_Status = STEP_RECEIVEING_POS3;
            }
            break;
        }
    case STEP_RECEIVEING_POS3:
        {
            Set_Cartesian_Target(ARM_RECEIVE_POS3_X,ARM_RECEIVE_POS3_Y, ARM_RECEIVE_R_ANGLE, 1.5f);
            // 等待 XY 到位
            if (Math_Abs(ARM_RECEIVE_POS3_X - current_x) < ARRIVED_DISTANCE && Math_Abs(ARM_RECEIVE_POS3_Y - current_y) < ARRIVED_DISTANCE)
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
                Receive_Status = STEP_RECEIVEING_POS4;
                Blow_Disable;
            }
            break;
        }
    case STEP_RECEIVEING_POS4:
        {
            Set_Cartesian_Target(ARM_RECEIVE_POS4_X,ARM_RECEIVE_POS4_Y, ARM_RECEIVE_R_ANGLE, 1.0f);
            // 等待 XY 到位
            if (Math_Abs(ARM_RECEIVE_POS4_X - current_x) < ARRIVED_DISTANCE && Math_Abs(ARM_RECEIVE_POS4_Y - current_y) < ARRIVED_DISTANCE)
            {
                Receive_Status = STEP_RECEIVE_OVER;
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

/**
 * 三级状态机：机械臂持KFS
 */
void Class_Arm_Control::Arm_Holding_KFS()
{
    // 选择末端模式
    up_mode = MODE_NOMAL;

    // 复位抓取完成标志位
    flag_catch_over = 0;

    slope_3508.Set_Target(-(ARM_HOLD_Z - end_level_height) / PULLEY_R / 2.0f);

    if (Math_Abs(current_z - ARM_HOLD_Z) < SAFE_DSI_TO_UP)
    {
        Set_Cartesian_Target(ARM_HOLD_X,ARM_HOLD_Y, 0.0f, 1.5f);
    }
}

/**
 * 三级状态机：机械臂置于准备位置
 */
void Class_Arm_Control::Arm_Put_Ready()
{
    // 选择末端模式
    up_mode = MODE_HIGH;

    Set_Cartesian_Target(ARM_READY_X,ARM_READY_Y, 0.0f, 2.0f);
    slope_3508.Set_Target(-(ARM_PUT_SECOND_Z - end_level_height) / PULLEY_R / 2.0f);
    Pump_Suck_KFS;

    // 等待到位
    if (Math_Abs(current_x - ARM_READY_X) < ARRIVED_DISTANCE && Math_Abs(current_y - ARM_READY_Y) < ARRIVED_DISTANCE && Math_Abs(current_z - ARM_PUT_SECOND_Z) < ARRIVED_DISTANCE)
    {
        flag_put_ready_over = 1;
    }
    else
    {
        flag_put_ready_over = 0;
    }

    // KFS状态机回到初始状态
    Arm_Put_Status = STEP_PUT_PUSH;
    Arm_Get_Status = STEP_GET_POS1;
}

/**
 * 三级状态机：机械臂放置KFS
 */
void Class_Arm_Control::Arm_Put_KFS()
{
    // 吹气时间戳
    static uint32_t blow_start_tick = 0;

    switch (Arm_Put_Status)
    {
    case STEP_PUT_PUSH:
        {
            Set_Cartesian_Target(ARM_PUT_SECOND_X,ARM_PUT_SECOND_Y, 0.0f, 2.0f);
            if (Math_Abs(ARM_PUT_SECOND_X - current_x) < ARRIVED_DISTANCE && Math_Abs(ARM_PUT_SECOND_Y - current_y) < ARRIVED_DISTANCE)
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
            Set_Cartesian_Target(ARM_READY_X,ARM_READY_Y, 0.0f, 2.0f);

            if (Math_Abs(ARM_READY_X - current_x) < ARRIVED_DISTANCE && Math_Abs(ARM_READY_Y - current_y) < ARRIVED_DISTANCE)
            {
                Arm_Put_Status = STEP_PUT_OVER;
            }
            break;
        }
    case STEP_PUT_OVER:
        {
            flag_put_over = 1;
            break;
        }
    }
}

/**
 * 三级状态机：取存放好的KFS
 */
void Class_Arm_Control::Arm_Get_KFS()
{
    // 选择末端模式
    up_mode = MODE_NOMAL;

    // z轴回收
    slope_3508.Set_Target(-(ARM_GET_Z - end_level_height) / PULLEY_R / 2.0f);

    switch (Arm_Get_Status)
    {
    case STEP_GET_POS1:
        {
            Set_Cartesian_Target(ARM_RECEIVE_POS4_X,ARM_RECEIVE_POS4_Y, ARM_RECEIVE_R_ANGLE, 2.0f);
            // 等待 XY 到位
            if (Math_Abs(ARM_RECEIVE_POS4_X - current_x) < ARRIVED_DISTANCE && Math_Abs(ARM_RECEIVE_POS4_Y - current_y) < ARRIVED_DISTANCE)
            {
                Arm_Get_Status = STEP_GET_POS2;
            }
            break;
        }
    case STEP_GET_POS2:
        {
            Set_Cartesian_Target(ARM_RECEIVE_POS3_X,ARM_RECEIVE_POS3_Y, ARM_RECEIVE_R_ANGLE, 1.0f);
            // 等待 XY 到位
            if (Math_Abs(ARM_RECEIVE_POS3_X - current_x) < ARRIVED_DISTANCE && Math_Abs(ARM_RECEIVE_POS3_Y - current_y) < ARRIVED_DISTANCE)
            {
                Arm_Get_Status = STEP_GET_POS3;
            }
            break;
        }
    case STEP_GET_POS3:
        {
            Set_Cartesian_Target(ARM_RECEIVE_POS2_X,ARM_RECEIVE_POS2_Y, ARM_RECEIVE_R_ANGLE, 1.5f);
            // 等待 XY 到位
            if (Math_Abs(ARM_RECEIVE_POS2_X - current_x) < ARRIVED_DISTANCE && Math_Abs(ARM_RECEIVE_POS2_Y - current_y) < ARRIVED_DISTANCE)
            {
                Arm_Get_Status = STEP_GET_POS4;
            }
            break;
        }
    case STEP_GET_POS4:
        {
            Set_Cartesian_Target(ARM_RECEIVE_POS1_X,ARM_RECEIVE_POS1_Y, 0.0f, 2.0f);
            // 等待 XYZ 到位
            if (Math_Abs(ARM_RECEIVE_POS1_X - current_x) < ARRIVED_DISTANCE && Math_Abs(ARM_RECEIVE_POS1_Y - current_y) < ARRIVED_DISTANCE && Math_Abs(ARM_RECEIVE_Z - current_z) < ARRIVED_DISTANCE)
            {
                Arm_Get_Status = STEP_GET_OVER;
            }
            break;
        }
    case STEP_GET_OVER:
        {
            flag_get_over = 1;
        }
    }
}


/**
 * 坐标变换，将视觉发来相对于机械臂末端的相对坐标映射为全平面的绝对坐标
 */
void Class_Arm_Control::Set_Relative_To_Reality()
{
    Reality_Pos_z = current_z + Vision_Pos.Vision_Pos_z;
    Reality_Pos_x = current_wrist_x + Vision_Pos.Vision_Pos_y;
    Reality_Pos_y = current_wrist_y - Vision_Pos.Vision_Pos_x;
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
    motor_dm[1].Set_K_P(150.0f);
    motor_dm[1].Set_K_D(2.0f);
    motor_dm[2].Set_K_P(80.0f);
    motor_dm[2].Set_K_D(1.5f);
    motor_dm[3].Set_K_P(80.0f);
    motor_dm[3].Set_K_D(1.5f);

    // 末端电机 力矩PID+斜坡
    torque_PID.Init(60.0f, 0.0f, 0.0f, 0.0f, 2.0f, 2.0f, 0.001f, 0.005f);
    slope_3508.Init(0.04f, 0.04, Slope_First_TARGET);
    slope_dm.Init(0.005f, 0.005f, Slope_First_REAL);

    motor_dm[0].FDCAN_Send_Enter();
    motor_dm[1].FDCAN_Send_Enter();
    motor_dm[2].FDCAN_Send_Enter();
    motor_dm[3].FDCAN_Send_Enter();

    slope_dm.Set_Now_Real(motor_dm[3].Get_Now_Angle());
    slope_dm.Set_Target(motor_dm[3].Get_Now_Angle());
    slope_dm.TIM_Calculate_PeriodElapsedCallback();

    HAL_Delay(500);

    slope_dm.Reset_To(motor_dm[3].Get_Now_Angle());

    Arm_Solve_FK();
    planner_x.Set_Current_Pos(current_x);
    planner_y.Set_Current_Pos(current_y);
}

void Class_Arm_Control::Arm_Solve_IK()
{
    // =================末端俯仰模式控制=================
    if (up_mode == MODE_HIGH) target_angle_up = UP_ANGLE;
    else if (up_mode == MODE_NOMAL) target_angle_up = 0.0f;
    else if (up_mode == MODE_LOW) target_angle_up = -DOWN_ANGLE;

    float current_planned_up_angle = slope_dm.Get_Out();
    end_level_length = END_ARM_LENGTH + cosf(current_planned_up_angle) * UP_FIXED_HIGH;

    // =================手腕电机角度+末端长度 反推手腕位置=================
    float planned_gamma = planner_gamma.Get_Out_Pos();
    float wrist_x = target_x - cosf(planned_gamma) * end_level_length;
    float wrist_y = target_y - sinf(planned_gamma) * end_level_length;

    // =================大臂与小臂逆运动学解算=================
    float center_sq = wrist_x * wrist_x + wrist_y * wrist_y;
    float center = sqrtf(center_sq);

    float max_reach = UPPER_ARM_LENGTH + FORE_ARM_LENGTH;
    float min_reach = Math_Abs(UPPER_ARM_LENGTH - FORE_ARM_LENGTH);
    Math_Constrain(&center, min_reach, max_reach);
    center_sq = center * center;

    float upper_sq = UPPER_ARM_LENGTH * UPPER_ARM_LENGTH;
    float fore_sq = FORE_ARM_LENGTH * FORE_ARM_LENGTH;

    float cos_upper_center = (upper_sq + center_sq - fore_sq) / (2 * UPPER_ARM_LENGTH * center);
    float cos_upper_fore = (upper_sq + fore_sq - center_sq) / (2 * UPPER_ARM_LENGTH * FORE_ARM_LENGTH);
    float cos_fore_center = (fore_sq + center_sq - upper_sq) / (2 * FORE_ARM_LENGTH * center);

    Math_Constrain(&cos_upper_center, -1.0f, 1.0f);
    Math_Constrain(&cos_upper_fore, -1.0f, 1.0f);
    Math_Constrain(&cos_fore_center, -1.0f, 1.0f);

    float angle_upper_center = acosf(cos_upper_center);
    float angle_upper_fore = acosf(cos_upper_fore);
    float angle_fore_center = acosf(cos_fore_center);
    float angle_center_base = atan2f(wrist_y, wrist_x);

    target_angle_upper = angle_upper_center + angle_center_base;
    target_angle_fore = -(180.0f * DEG_TO_RAD - angle_upper_fore);

    // =================末端手腕姿态补偿=================
    float base_fore_diff = angle_center_base - angle_fore_center;
    target_angle_end = planned_gamma - base_fore_diff;
}

void Class_Arm_Control::Arm_Solve_FK()
{
    // 获取真实角度
    current_angle_upper = motor_dm[0].Get_Now_Angle(); // 大臂
    current_angle_fore = motor_dm[1].Get_Now_Angle(); // 小臂
    current_angle_end = motor_dm[2].Get_Now_Angle(); // 手腕
    current_angle_up = motor_dm[3].Get_Now_Angle(); // 俯仰

    // 独立计算Z轴
    end_level_height = sinf(current_angle_up) * UP_FIXED_HIGH - SUCKER_LENGTH;
    current_z = end_level_height - motor_3508.Get_Now_Angle() * PULLEY_R * 2.0f;

    // 末端水平投影
    float L_horiz = END_ARM_LENGTH + cosf(current_angle_up) * UP_FIXED_HIGH;

    // 电机朝向角度累加
    float alpha = current_angle_upper;
    float beta = alpha + current_angle_fore;

    // 手腕电机实际坐标
    current_wrist_x = UPPER_ARM_LENGTH * cosf(alpha) + FORE_ARM_LENGTH * cosf(beta);
    current_wrist_y = UPPER_ARM_LENGTH * sinf(alpha) + FORE_ARM_LENGTH * sinf(beta);

    // 吸盘朝向角度
    current_angel_cup = current_angle_upper + current_angle_fore + current_angle_end;

    // 吸盘实际坐标
    current_x = current_wrist_x + L_horiz * cosf(current_angel_cup);
    current_y = current_wrist_y + L_horiz * sinf(current_angel_cup);
}

void Class_Arm_Control::Arm_Drive_Motors()
{
    // 输出值限幅
    Math_Constrain(&target_angle_upper, 0.0f, 180.0f * DEG_TO_RAD);
    Math_Constrain(&target_angle_fore, -140.0f * DEG_TO_RAD, 140.0f * DEG_TO_RAD);
    Math_Constrain(&target_angle_end, -120.0f * DEG_TO_RAD, 120.0f * DEG_TO_RAD);
    Math_Constrain(&target_angle_up, -65.0f * DEG_TO_RAD, 40.0f * DEG_TO_RAD);

    // 三次多项式输入目标角度并计算
    motor_dm[0].Set_Control_Angle(target_angle_upper);
    motor_dm[1].Set_Control_Angle(target_angle_fore);
    motor_dm[2].Set_Control_Angle(target_angle_end);

    // 斜坡规划
    slope_dm.Set_Target(target_angle_up);
}

/**
 * 笛卡尔空间直线发车函数
 */
void Class_Arm_Control::Set_Cartesian_Target(float End_Pos_x, float End_Pos_y, float End_Gamma, float T)
{
    static float last_target_x, last_target_y, last_target_gamma;

    if (Math_Abs(End_Pos_x - last_target_x) < 10.0f && Math_Abs(End_Pos_y - last_target_y) < 10.0f && Math_Abs(End_Gamma - last_target_gamma) < 0.05f)
    {
        return;
    }

    // 更新目标记录
    last_target_x = End_Pos_x;
    last_target_y = End_Pos_y;
    last_target_gamma = End_Gamma;

    // 设置目标值
    planner_x.Set_Current_Pos(current_x);
    planner_y.Set_Current_Pos(current_y);
    planner_gamma.Set_Current_Pos(current_angel_cup);

    planner_x.Set_Target(End_Pos_x, 0.0f, T);
    planner_y.Set_Target(End_Pos_y, 0.0f, T);
    planner_gamma.Set_Target(End_Gamma, 0.0f, T);
}

void Class_Arm_Control::TIM_5ms_PeriodElapsedCallback()
{
    if (init_finished)
    {
        // 吸盘路径笛卡尔空间路径规划
        planner_x.TIM_CubicPlanner_PeriodElapsedCallback(0.005f);
        planner_y.TIM_CubicPlanner_PeriodElapsedCallback(0.005f);

        // 末端电机关节空间规划
        planner_gamma.TIM_CubicPlanner_PeriodElapsedCallback(0.005f);

        // 电机输出目标角度计算
        target_x = planner_x.Get_Out_Pos();
        target_y = planner_y.Get_Out_Pos();
        Arm_Solve_IK();
        Arm_Solve_FK();
        Arm_Drive_Motors();

        // 电机输出斜坡计算
        slope_3508.Set_Now_Real(motor_3508.Get_Now_Angle());
        slope_3508.TIM_Calculate_PeriodElapsedCallback();
        slope_dm.Set_Now_Real(motor_dm[3].Get_Now_Angle());
        slope_dm.TIM_Calculate_PeriodElapsedCallback();
    }
}

void Class_Arm_Control::TIM_1ms_PeriodElapsedCallback()
{
    if (init_finished)
    {
        // 末端电机力矩PID
        torque_PID.Set_Now(motor_dm[3].Get_Now_Angle()); // 更新实际值
        torque_PID.Set_Target(slope_dm.Get_Out()); // 目标值输出给力矩
        torque_PID.TIM_Calculate_PeriodElapsedCallback(); // 计算力矩环输出
        motor_dm[3].Set_Control_Torque(torque_PID.Get_Out()); // 输出给电机力矩
        motor_dm[3].Set_Control_Angle(slope_dm.Get_Out()); // 输出给目标位置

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
    }
}
