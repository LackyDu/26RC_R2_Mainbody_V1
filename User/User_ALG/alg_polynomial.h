//
// Created by caipeihong on 26-5-21.
//

#ifndef ALG_POLYNOMIAL_H
#define ALG_POLYNOMIAL_H

#define ALG_POLYNOMIAL_POS_MAX_NUM 10                           // 暂定可存10个点

#include <stdint.h>

enum ALG_POLYNOMIAL_Enum_Order {
    ALG_POLYNOMIAL_Third_Order = 0,
    ALG_POLYNOMIAL_Fifth_Order = 1
};

/**
 * @brief 部分参数引用说明
 * @param runtime 放在定时器或freertos定时运行的任务里
 * @param ALG_POLYNOMIAL_POS_MAX_NUM 最大可存点数,一般5~10个即可
 * @param ALG_POLYNOMIAL_Shortest_Interval 连续两次插值的时间差
 * @param start_angle 开始按轨迹运动时的起点
 **/

class Class_Polynomial {
public:
    void Set_Target_point(float Next_point, float T, ALG_POLYNOMIAL_Enum_Order Target_Order_Num);

    void Joint_Space_Quintic_Cal_Para(float T, float theta0, float d_theta0, float dd_theta0, float thetaf,
                                      float d_thetaf, float dd_thetaf, float a[6],
                                      ALG_POLYNOMIAL_Enum_Order Target_Order_Num);

    void Joint_Space_Para_Cal();

    void Joint_Space_Path_Planning();

    void Clear_Path_Planning();

    float para_position[ALG_POLYNOMIAL_POS_MAX_NUM];
    float para_T[ALG_POLYNOMIAL_POS_MAX_NUM]; // [0]为T,[1]为N
    float para_a[ALG_POLYNOMIAL_POS_MAX_NUM][6];
    ALG_POLYNOMIAL_Enum_Order para_enum_order[ALG_POLYNOMIAL_POS_MAX_NUM];
    uint8_t total_num = 0, now_num = 0;

    float start_angle;
    float next_angle, next_omega, next_acceleration;
    float runtime;
    uint8_t polynomial_finish_flag = 1; // 完成的标志

    float ALG_POLYNOMIAL_Shortest_Interval = 0.01f; // 两点之间最小时间间隔10ms 可直接改
};


#endif //ALG_POLYNOMIAL_H
