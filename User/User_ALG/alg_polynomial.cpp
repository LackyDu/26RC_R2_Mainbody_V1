//
// Created by caipeihong on 26-5-21.
//
/**
 * @file alg_polynomial.cpp
 * @brief 五次多项式轨迹规划，确定起始和结束的状态，可以使在运动时位置、速度、加速度平滑
 *
 * --------------------------------------------------------------------------------------------------
 * ***此方法仅适用于跑点，并不适合遥控器实时控制运动***
 * ***此方法暂不涉及各点间速度、加速度设计***
 * ***此方法较占资源，H7以下不建议为1ms控制频率***
 * 因为轨迹计算的前提是确定初末位置与经历的时间
 * 如果要用遥杆实时规划，会有两个问题：
 * 一是会发现目标运动断断续续
 * 二是会有较大延迟，因为要跑完规划的轨迹
 * ***不过也有优化办法***
 * 可以在运动时的数据作为初始状态放入Joint_Space_Quintic_Cal_Para
 * 因为可以得知每一刻的位置、速度、加速度
 * 可以在上一轮未结束的时候，输入当前点与新的目标点放入Joint_Space_Quintic_Cal_Para解算
 * 位置、速度、加速度依旧连续，不过会失去平滑性，因此有特别需要也可以使用
 * --------------------------------------------------------------------------------------------------
 *
 **/

/** --------------------------------------------------------------------------------------------------
 * *** 这是该库为简化版代码，如果想参考完整版，可以看主包的机械臂代码robotic_arm.cpp/.h ***
 *  --------------------------------------------------------------------------------------------------
 **/

#include "alg_polynomial.h"

/**
 * @brief 计算该段路径规划区间角度方程的六个参数
 * @param T:该段路程设计的总时间
 * @param theta0:初始角度
 * @param d_theta0:初始角速度
 * @param dd_theta0:初始角加速度
 * @param thetaf:结束角度
 * @param d_thetaf:结束角速度
 * @param dd_thetaf:结束角加速度
 * @param a:得出轨迹的各个参数
 */
void Class_Polynomial::Joint_Space_Quintic_Cal_Para(float T,float theta0, float d_theta0, float dd_theta0,
    float thetaf, float d_thetaf, float dd_thetaf,float a[6],ALG_POLYNOMIAL_Enum_Order Target_Order_Num)
{
    if (T <= 0) {
        return ;// 检查时间间隔有效性
    }

    if (Target_Order_Num==ALG_POLYNOMIAL_Fifth_Order)
    {
        // 计算高次项系数
        float T2=T*T;
        float T3=T2*T;
        float T4=T3*T;
        float T5=T4*T;
        float H=thetaf-theta0;
        // 计算误差项
        float temp1=20.0f*H-(8.0f*d_thetaf+12.0f*d_theta0)*T-(3.0f*dd_theta0-dd_thetaf)*T2;
        float temp2=-30.0f*H+(14.0f*d_thetaf+16.0f*d_theta0)*T+(3.0f*dd_theta0-2.0f*dd_thetaf)*T2;
        float temp3=12.0f*H-6.0f*(d_thetaf+d_theta0)*T+(dd_thetaf-dd_theta0)*T2;
        // 计算各系数
        a[0]=theta0;														// a0
        a[1]=d_theta0;														// a1
        a[2]=dd_theta0/2;													// a2
        a[3]=temp1*0.5f/T3;													// a3
        a[4]=temp2*0.5f/T4;													// a4
        a[5]=temp3*0.5f/T5;													// a5
    }

    if (Target_Order_Num==ALG_POLYNOMIAL_Third_Order)
    {
        float H=thetaf-theta0;
        a[0]=theta0;														// a0
        a[1]=d_theta0;														// a1
        a[2]=(3.0f*H/T-2.0f*d_theta0-d_thetaf)/T;							// a2
        a[3]=(-2.0f*H/T+d_theta0+d_thetaf)/(T*T);							// a3
        a[4]=0;																// a4
        a[5]=0;																// a5
    }
}

/**
 * @brief 向轨迹中加入新点
 * @param Next_point:下一个点的位置
 * @param Target_Order_Num:下一个点规划用的多项式方程
 */
void Class_Polynomial::Set_Target_point(float Next_point, float T, ALG_POLYNOMIAL_Enum_Order Target_Order_Num)
{
    para_position[total_num]=Next_point;
    para_enum_order[total_num]=Target_Order_Num;
    para_T[total_num]=T;
    total_num++;
}

/**
 * @brief 当前的目标角度的计算
 * @param a:方程的六个参数
 */
void Class_Polynomial::Joint_Space_Path_Planning()
{
    runtime++;      //更新数值
    float theta_now=runtime*ALG_POLYNOMIAL_Shortest_Interval;
    if (theta_now<=para_T[now_num])
    {
        float theta_now2=theta_now*theta_now;
        float theta_now3=theta_now2*theta_now;
        float theta_now4=theta_now3*theta_now;
        float theta_now5=theta_now4*theta_now;
        float Angle=para_a[now_num][0]+theta_now*para_a[now_num][1]+theta_now2*para_a[now_num][2]+theta_now3*para_a[now_num][3]+theta_now4*para_a[now_num][4]+theta_now5*para_a[now_num][5];
        float Speed=para_a[now_num][1]+2*para_a[now_num][2]*theta_now+3*para_a[now_num][3]*theta_now2+4*para_a[now_num][4]*theta_now3+5*para_a[now_num][5]*theta_now4;
        float Acceleration=2*para_a[now_num][2]+6*para_a[now_num][3]*theta_now+12*para_a[now_num][4]*theta_now2+20*para_a[now_num][5]*theta_now3;
        //存储目标值
        next_angle=Angle;
        next_omega=Speed;
        next_acceleration=Acceleration;
    }
    else
    {
        runtime=0;
        now_num++;
        if (now_num>=total_num)
        {
            Clear_Path_Planning();
        }
    }
}

/**
 * @brief 任务结束或发生错误时清理数据
 */
void Class_Polynomial::Clear_Path_Planning()
{
    //清除para_position
    for (int i=0;i<total_num;i++)
    {
        para_position[i]=0;
    }
    //清除para_T
    for (int i=0;i<total_num;i++)
    {
        para_T[i]=0;
    }
    //清除para_a
    for (int i=0;i<total_num;i++)
    {
        for (int j=0;j<6;j++)
        {
            para_a[i][j]=0;
        }
    }
    runtime=0;
    total_num=0;
    now_num=0;
    polynomial_finish_flag=1;
}

/**
 * @brief 计算所有轨迹的参数a
 */
void Class_Polynomial::Joint_Space_Para_Cal()
{
    if (total_num==0)   return;
    //只有一个点的情况
    Joint_Space_Quintic_Cal_Para(para_T[0],start_angle,0,0,para_position[0],0,0,para_a[0],para_enum_order[0]);
    if (total_num==1)   return;
    //2个点及以上
    for (int i=1;i<total_num;i++)
    {
        Joint_Space_Quintic_Cal_Para(para_T[i],para_position[i-1],0,0,para_position[i],0,0,para_a[i],para_enum_order[i]);
    }
}

