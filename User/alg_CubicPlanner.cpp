/*
 * 机械臂三次多项式规划
 */

#include "alg_CubicPlanner.h"

/**
 * 清除规划数据
 */
void Class_CubicPlanner::CubicPlanner_Reset()
{
    a0 = 0;
    a1 = 0;
    a2 = 0;
    a3 = 0;
    Total_T = 0;
    Current_T = 0;
    is_active = false;
}

/**
 * 计算三次多项式系数
 */
void Class_CubicPlanner::CubicPlanner_Calculate()
{
    // 安全防护，防止时间过短
    if (Total_T < 0.001f)
    {
        Total_T = 0.001f;
    }

    // 计算位置差
    float delta_pos = End_Pos - Start_Pos;

    // 提前算出T²和T³
    float T2 = Total_T * Total_T;
    float T3 = T2 * Total_T;

    // 计算三次多项式系数
    a0 = Start_Pos;
    a1 = Start_Vel;
    a2 = (3.0f * delta_pos / T2) - (2.0f * Start_Vel / Total_T) - (End_Vel / Total_T);
    a3 = (-2.0f * delta_pos / T3) + ((Start_Vel + End_Vel) / T2);

    // 重置秒表并开始规划
    Current_T = 0.0f;
    is_active = true;
}

/**
 * 动态打断并更新目标
 */
void Class_CubicPlanner::Set_Target(float Target_Pos, float Target_Vel, float T)
{
    if (is_active)
    {
        // 当前瞬间作为新的起点
        Start_Pos = Out_Pos;
        Start_Vel = Out_Vel;
    }
    else
    {
        Start_Pos = Current_Pos;
        Start_Vel = 0.0f;
    }

    // 存入新的终点和时间
    End_Pos = Target_Pos;
    End_Vel = Target_Vel;
    Total_T = T;

    CubicPlanner_Calculate();
}

/**
 * 实时插补计算
 */
void Class_CubicPlanner::TIM_CubicPlanner_PeriodElapsedCallback(float dT)
{
    if (is_active)
    {
        // 时间更新
        Current_T += dT;

        if (Current_T > Total_T)
        {
            Current_T = Total_T;
            is_active = false;
        }

        // 提前算出T²和T³
        float T2 = Current_T * Current_T;
        float T3 = T2 * Current_T;

        Out_Pos = a0 + a1 * Current_T + a2 * T2 + a3 * T3;
        Out_Vel = a1 + 2.0f * a2 * Current_T + 3.0f * a3 * T2;
        Out_Acc = 2.0f * a2 + 6.0f * a3 * Current_T;
    }
}
