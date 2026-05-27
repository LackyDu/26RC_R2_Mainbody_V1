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
extern Class_PID torque_PID[4];
extern Class_Slope slope_3508;
extern Class_Slope slope_x;
extern Class_Slope slope_y;
extern uint8_t flag_slope_en;
extern uint8_t flag_vision_receive;
extern Vision_Pos_struct Vision_Pos;

/* 机械臂物理尺寸定义 (单位: mm)
 x轴范围(290,700) y轴范围(51,351) */
#define UPPER_ARM_LENGTH    316.3f          // 大臂长度
#define FORE_ARM_LENGTH     337.49f         // 小臂长度
#define END_ARM_LENGTH    75.0f             // 横竖电机长度
#define UP_FIXED_HIGH   153.5f              // 电机到吸盘打印件长度
#define SUCKER_LENGTH 24.0f                 // 末端水平电机到吸盘中心固定高度
#define PULLEY_R   14.32f                   // 3508同步带轮半径

/* 机械臂末端角度 */
#define UP_ANGLE    45.0f * DEG_TO_RAD       // 末端电机向上最大角度
#define DOWN_ANGLE    50.0f * DEG_TO_RAD     // 末端电机向下最大角度

/* 机械臂准备位置 */
#define ARM_READY_F_X 0.0f
#define ARM_READY_F_Y 450.0f
#define ARM_READY_L_X 400.0f
#define ARM_READY_L_Y 300.0f
#define ARM_READY_R_X -400.0f
#define ARM_READY_R_Y 300.0f
#define ARM_READY_Z 100.0f

/* 机械臂回收位置 */
#define ARM_RECEIVE_L_X 100.0f
#define ARM_RECEIVE_L_Y 500.0f
#define ARM_RECEIVE_R_X 100.0f
#define ARM_RECEIVE_R_Y 500.0f
#define ARM_RECEIVE_Z 600.0f

/* 路径安全距离限幅 */
#define SAFE_DSI_TO_360 200.0f
#define ARM_SAFE_Y 600.0f

/* 功能函数定义 */
// 开气泵
#define Pump_Enable HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_SET)
#define Pump_Disable HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_RESET)
// 吸KFS
#define Pump_Suck_KFS HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET)
#define Pump_Release_KFS HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET)
// 吹气
#define Blow_Enable HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_SET)
#define Blow_Disable HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET)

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
    ARM_WORK_LEFT,
    ARM_WORK_RIGHT,
};

/* 模式：机械臂存放位置定义 */
enum Enum_Arm_Receive_Positions
{
    ARM_RECEIVE_LEFT,
    ARM_RECEIVE_RIGHT,
};

extern Enum_Arm_Work_Directions Arm_Work_Directions;

/* 主状态：机械臂工作状态定义 */
enum Enum_Arm_Work_Status
{
    ARM_READY,
    ARM_CATCH,
    ARM_RECEIVE,
    ARM_WATCH_KFS,
};

extern Enum_Arm_Work_Status Arm_Work_Status;

/* 一级子状态：摄像头看全局状态定义 */
enum Eunm_Watch_KFS_Status
{
    STEP_WATCH_LEFT,
    STEP_WATCH_FRONT,
    STEP_WATCH_RIGHT,
};

extern Eunm_Watch_KFS_Status Watch_KFS_Status;

/* 一级子状态：吸取低一层KFS任务定义 */
enum Enum_Catch_Low_Status
{
    STEP_CATCH_EXTEND = 0, // 伸出X轴
    STEP_CATCH_LOWER, // 降下Z轴
    STEP_CATCHING, // 视觉微调与吸取
};

/* 一级子状态：回收KFS任务定义 */
enum Enum_Receive_Status
{
    STEP_RECEIVE_LIFT = 0, // Z轴单独升高
    STEP_RECEIVEING, // XY轴收回
    STEP_RECEIVE_RELEASE, // 松开吸盘，开启吹气
    STEP_RECEIVE_BLOWING, // 吹气计时中
};

class Class_Arm_Control
{
public:
    float target_angle_upper = 0.0f;
    float target_angle_fore = 0.0f;
    float target_angle_end = 0.0f;
    float target_angle_up = 0.0f;
    // KFS实际高度
    float Reality_Pos_x = 0.0f;
    float Reality_Pos_y = 0.0f;
    float Reality_Pos_z = 0.0f;

    // 末端载摄像头电机实际坐标
    float current_camera_x = 0.0f;
    float current_camera_y = 0.0f;
    // 竖直方向高度差
    float delta_z = 0.0f;

    float current_x = 0.0f;
    float current_y = 0.0f;
    float current_z = 0.0f;

    void Init();
    // 解算当前坐标
    void Arm_Solve_IK();
    // 逆解算电机目标角度
    void Arm_Solve_FK();
    // 角度给电机输出
    void Arm_Drive_Motors();
    // 视觉坐标变换
    void Set_Relative_To_Reality();
    // 定时器回调函数
    void TIM_5ms_PeriodElapsedCallback();
    void TIM_1ms_PeriodElapsedCallback();
    void TIM_Task_PeriodElapsedCallback();
    // 应用层
    void Arm_Watch_KFS();
    void Arm_Catch_Nomal_KFS();
    void Arm_Catch_Low_KFS();
    void Arm_Get_Ready();
    void Arm_Receive_KFS();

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


    // 正解算：电机实际角度→吸盘实际坐标
    float current_angle_upper = 0.0f;
    float current_angle_fore = 0.0f;
    float current_angle_end = 0.0f;
    float current_angle_up = 0.0f;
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
