#ifndef MY_H7_DM_ARM_ALG_CUBLICPLANER_H
#define MY_H7_DM_ARM_ALG_CUBLICPLANER_H

class Class_CubicPlanner
{
public:
    void CubicPlanner_Reset();
    void CubicPlanner_Calculate();
    void Set_Target(float Target_Pos, float Target_Vel, float T);
    void TIM_CubicPlanner_PeriodElapsedCallback(float dT);
    inline void Set_Current_Pos(float _Current_Pos);
    inline float Get_Out_Pos();
    inline float Get_Out_Vel();
    inline float Get_Out_Acc();
    inline bool Is_active();

private:
    float a0, a1, a2, a3; // 三次多项式系数
    float Total_T = 0.0f; // 规划时间
    float Current_T = 0.0f; // 当前时间

    float Start_Pos = 0.0f; // 起始位置
    float End_Pos = 0.0f; // 目标位置
    float Current_Pos = 0.0f; // 目标位置

    float Start_Vel = 0.0f; // 起始速度
    float End_Vel = 0.0f; // 目标速度
    bool is_active = false;
    float Out_Pos = 0.0f; // 输出位置
    float Out_Vel = 0.0f; // 输出速度
    float Out_Acc = 0.0f; // 输出加速度
};

inline void Class_CubicPlanner::Set_Current_Pos(float _Current_Pos)
{
    Current_Pos=_Current_Pos;
}

inline float Class_CubicPlanner::Get_Out_Pos()
{
    return Out_Pos;
}

inline float Class_CubicPlanner::Get_Out_Vel()
{
    return Out_Vel;
}

inline float Class_CubicPlanner::Get_Out_Acc()
{
    return Out_Acc;
}

inline bool Class_CubicPlanner::Is_active()
{
    return is_active;
}

#endif
