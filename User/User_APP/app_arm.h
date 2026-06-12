#ifndef _APP_ARM_H
#define _APP_ARM_H

#include "alg_slope.h"
#include "dvc_motor_dm_h7.h"
#include "dvc_motor_dji_h7.h"
#include "alg_CubicPlanner.h"
#include "tsk_config_and_callback.h"
#include "chassis_communication.h"
#include <cmath>

extern Class_Motor_DM_Normal motor_dm[4];
extern Class_Slope slope_dm;
extern Class_Motor_DJI_C620 motor_3508;
extern Class_PID torque_PID;
extern Class_Slope slope_3508;
extern uint8_t flag_catch_begin;
extern uint8_t flag_catch_over;
extern uint8_t flag_zone;
extern uint8_t flag_put_ready_over;
extern bool flag_kfs_pos[2];

/* 机械臂物理尺寸定义 (单位: mm) */
#define UPPER_ARM_LENGTH    316.3f          // 大臂长度
#define FORE_ARM_LENGTH     337.49f         // 小臂长度
#define END_ARM_LENGTH    75.0f             // 横竖电机长度
#define UP_FIXED_HIGH   183.5f              // 电机到吸盘打印件长度
#define SUCKER_LENGTH 24.0f                 // 末端水平电机到吸盘中心固定高度
#define PULLEY_R   14.32f                   // 3508同步带轮半径

/* 到位判断距离 */
#define ARRIVED_DISTANCE 15.0f

/* 机械臂末端角度 */
#define UP_ANGLE    40.0f * DEG_TO_RAD       // 末端电机向上最大角度
#define DOWN_ANGLE    60.0f * DEG_TO_RAD     // 末端电机向下最大角度

/* 机械臂准备位置 */
#define ARM_VIEW_X 380.0f
#define ARM_VIEW_Y 430.0f
#define ARM_VIEW_Z 600.0f
#define ARM_READY_X 380.0f
#define ARM_READY_Y 200.0f
#define ARM_READY_NEG200_Z 50.0f
#define ARM_READY_0_Z 50.0f
#define ARM_READY_200_Z 250.0f
#define ARM_READY_400_Z 450.0f

/* 机械臂盲抓位置 */
#define ARM_BLIND_X 810.0f
#define ARM_BLIND_Y 200.0f

/* 机械臂存放位置 */
#define ARM_RECEIVE_R_ANGLE 88.0f * DEG_TO_RAD
#define ARM_RECEIVE_Z 635.0f
#define ARM_GET_Z 620.0f

#define ARM_RECEIVE_POS1_X 580.0f
#define ARM_RECEIVE_POS1_Y 450.0f
#define ARM_RECEIVE_POS2_X 250.0f
#define ARM_RECEIVE_POS2_Y 700.0f
#define ARM_RECEIVE_POS3_X 250.0f
#define ARM_RECEIVE_POS3_Y 548.0f
#define ARM_RECEIVE_POS4_X 250.0f
#define ARM_RECEIVE_POS4_Y 450.0f

/* 机械臂抓持位置 */
#define ARM_HOLD_X 400.0f
#define ARM_HOLD_Y 200.0f
#define ARM_HOLD_Z 500.0f

/* 路径安全距离限幅 */
#define SAFE_DSI_TO_UP 100.0f
#define ARM_SAFE_X 600.0f

/* 三区放置位置 */
#define ARM_PUT_SECOND_Z 1000.0f
#define ARM_PUT_SECOND_Y 200.0f
#define ARM_PUT_SECOND_X 750.0f

/* 功能函数定义 */
// 开气泵
#define Pump_Enable HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10, GPIO_PIN_SET)
#define Pump_Disable HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10, GPIO_PIN_RESET)
// 开存KFS气泵
#define Pump_Receive_Enable HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET)
#define Pump_Receive_Disable HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET)
// 吸KFS
#define Pump_Suck_KFS HAL_GPIO_WritePin(GPIOC, GPIO_PIN_11, GPIO_PIN_SET)
#define Pump_Release_KFS HAL_GPIO_WritePin(GPIOC, GPIO_PIN_11, GPIO_PIN_RESET)
// 吹气
#define Blow_Enable HAL_GPIO_WritePin(GPIOC, GPIO_PIN_12, GPIO_PIN_SET)
#define Blow_Disable HAL_GPIO_WritePin(GPIOC, GPIO_PIN_12, GPIO_PIN_RESET)
// 气压计判断吸住
#define Is_Sucked (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_14)==GPIO_PIN_RESET)

// 存KFS气压计判断吸住
#define Is_Received (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_9)==GPIO_PIN_RESET)

/* 模式：末端状态定义 */
enum Enum_Up_Mode
{
    MODE_NOMAL,
    MODE_HIGH,
    MODE_LOW,
};

extern Enum_Up_Mode up_mode;

/* 模式：机械臂吸取方向定义 */
enum Enum_Arm_Work_Directions
{
    ARM_WORK_FRONT,
    ARM_WORK_RIGHT,
};

extern Enum_Arm_Work_Directions Arm_Work_Directions;

/* 二级子状态：机械臂二区工作状态定义 */
enum Enum_Arm_Zone2_Status
{
    ARM_ZONE2_READY, // 准备抓
    ARM_ZONE2_CATCH, // 抓取KFS
    ARM_ZONE2_RECEIVE, // 存KFS
    ARM_ZONE2_HOLD, // 持KFS
};

extern Enum_Arm_Zone2_Status Arm_Zone2_Status;

/* 二级子状态：机械臂三区工作状态定义 */
enum Enum_Arm_Zone3_Status
{
    ARM_ZONE3_READY,
    ARM_ZONE3_PUT,
    ARM_ZONE3_GET,
};

extern Enum_Arm_Zone3_Status Arm_Zone3_Status;

/* 三级子状态:放置KFS */
enum Enum_Put_Status
{
    STEP_PUT_PUSH,
    STEP_PUT_RELEASE,
    STEP_PUT_BLOWING,
    STEP_PUT_PULL,
    STEP_PUT_OVER,
};

/* 三级子状态：吸取正常KFS任务定义 */
enum Enum_Catch_Nomal_Status
{
    STEP_NOMAL_CATCH_READY, // 准备
    STEP_NOMAL_CATCH_AIM, // 瞄准
    STEP_NOMAL_CATCHING, // 抓取
    STEP_NOMAL_BLIND_CATCHING, // 盲抓
};

/* 三级子状态：吸取低一层KFS任务定义 */
enum Enum_Catch_Low_Status
{
    STEP_LOW_CATCH_EXTEND, // 伸出X轴
    STEP_LOW_CATCH_LOWER, // 降下Z轴
    STEP_LOW_CATCH_AIM, // 瞄准
    STEP_LOW_CATCHING, // 抓取
    STEP_LOW_BLIND_CATCHING,
};

/* 三级子状态：存KFS任务定义 */
enum Enum_Receive_Status
{
    STEP_RECEIVE_LIFT = 0, // Z轴单独升高
    STEP_RECEIVEING_POS1, // XY轴准备外翻
    STEP_RECEIVEING_POS2, // XY轴外翻
    STEP_RECEIVEING_POS3, // XY轴存放
    STEP_RECEIVE_RELEASE, // 松开吸盘，开启吹气
    STEP_RECEIVE_BLOWING, // 吹气计时中
    STEP_RECEIVEING_POS4, // XY轴回收
    STEP_RECEIVE_OVER, // 任务完成
};

/* 三级子状态：取存的KFS任务定义 */
enum Enum_Get_Status
{
    STEP_GET_POS1,
    STEP_GET_POS2,
    STEP_GET_POS3,
    STEP_GET_POS4,
    STEP_GET_OVER,
};

class Class_Arm_Control
{
public:
    void Init();
    // 解算当前坐标
    void Arm_Solve_IK();
    // 逆解算电机目标角度
    void Arm_Solve_FK();
    // 角度给电机输出
    void Arm_Drive_Motors();
    // 笛卡尔空间直线发车函数
    void Set_Cartesian_Target(float End_Pos_x, float End_Pos_y, float End_Gamma, float T);
    // 视觉坐标变换
    void Set_Relative_To_Reality();
    // 定时器回调函数
    void TIM_5ms_PeriodElapsedCallback();
    void TIM_1ms_PeriodElapsedCallback();
    // 主状态机
    void TIM_Task_PeriodElapsedCallback();
    // 二级状态机
    void Task_Zone1();
    void Task_Zone2();
    void Task_Zone3();
    // 三级状态机
    //------------------二区取KFS----------------------
    void Arm_Catch_Nomal_KFS();
    void Arm_Catch_Low_KFS();
    void Arm_Catch_Ready();
    void Arm_Receive_KFS();
    void Arm_Holding_KFS();
    //------------------三区存KFS----------------------
    void Arm_Put_Ready();
    void Arm_Put_KFS();
    void Arm_Get_KFS();
    //------------------------------------------------

    inline float Get_Now_Position_x();
    inline float Get_Now_Position_y();
    inline float Get_Now_Position_z();

private:
    // 末端水平方向长度
    float end_level_length = 0.0f;
    // 末端竖直方向高度
    float end_level_height = 0.0f;

    // 逆解算：吸盘目标位置→电机目标角度
    float target_angle_upper = 0.0f;
    float target_angle_fore = 0.0f;
    float target_angle_end = 0.0f;
    float target_angle_up = 0.0f;

    float target_x = 0.0f;
    float target_y = 0.0f;
    float target_z = 0.0f;

    // 正解算：电机实际角度→吸盘实际坐标
    float current_angle_upper = 0.0f;
    float current_angle_fore = 0.0f;
    float current_angle_end = 0.0f;
    float current_angle_up = 0.0f;

    // 手腕（摄像头）电机实际坐标
    float current_wrist_x = 0.0f;
    float current_wrist_y = 0.0f;

    // 吸盘正方向朝向角度
    float current_angel_cup = 0.0f;

    float current_x = 0.0f;
    float current_y = 0.0f;
    float current_z = 0.0f;

    // 视觉坐标变换：KFS实际位置
    float Reality_Pos_x = 0.0f;
    float Reality_Pos_y = 0.0f;
    float Reality_Pos_z = 0.0f;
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
