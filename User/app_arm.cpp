#include "app_arm.h"

void Class_Arm_Control::Arm_Solve_IK()
{
    // 1. 计算目标距离（斜边）
    float center_sq = (target_x - END_FIXED_LENGTH) * (target_x - END_FIXED_LENGTH) + target_y * target_y;
    float center = sqrtf(center_sq);

    // 2. 计算大臂和小臂之间的内角 (使用余弦定理)
    // 平方
    float upper_sq = UPPER_ARM_LENGTH * UPPER_ARM_LENGTH;
    float fore_sq = FORE_ARM_LENGTH * FORE_ARM_LENGTH;

    // 计算角度中间变量
    float angle_upper_center = acosf((upper_sq + center_sq - fore_sq) / (2 * UPPER_ARM_LENGTH * center));
    float angle_upper_fore = acosf(
        (upper_sq + fore_sq - center_sq) / (2 * UPPER_ARM_LENGTH * FORE_ARM_LENGTH));
    float angle_fore_center = acosf((fore_sq + center_sq - upper_sq) / (2 * FORE_ARM_LENGTH * center));

    float angle_center_base = atan2f(target_y, target_x);

    // 计算目标输出角度
    target_angle_upper = (angle_upper_center + angle_center_base - 90.0f * DEG_TO_RAD);
    target_angle_fore = 180.0f * DEG_TO_RAD - angle_upper_fore;
    target_angle_end = -(90.0f * DEG_TO_RAD - angle_fore_center - (90.0f * DEG_TO_RAD - angle_center_base));
}

void Class_Arm_Control::Arm_Solve_FK()
{
    // 1. 从小臂电机角度反推内角 (angle_upper_fore)
    float angle_upper_fore = 180.0f * DEG_TO_RAD - current_angle_fore;

    // 2. 利用余弦定理反推 center_sq (原点到手腕距离的平方)
    float upper_sq = UPPER_ARM_LENGTH * UPPER_ARM_LENGTH;
    float fore_sq = FORE_ARM_LENGTH * FORE_ARM_LENGTH;

    // cos(angle_upper_fore) = (upper_sq + fore_sq - center_sq) / (2 * upper * fore)
    float center_sq = upper_sq + fore_sq - 2 * UPPER_ARM_LENGTH * FORE_ARM_LENGTH * cosf(angle_upper_fore);
    if (center_sq < 0.0f) center_sq = 0.0f; // 防止精度问题导致开方报错
    float center = sqrtf(center_sq);

    // 3. 反推 angle_upper_center
    float cos_upper_center = (upper_sq + center_sq - fore_sq) / (2 * UPPER_ARM_LENGTH * center);
    Math_Constrain(&cos_upper_center, -1.0f, 1.0f);
    float angle_upper_center = acosf(cos_upper_center);

    // 4. 从大臂电机角度反推 angle_center_base
    // 根据 IK: target_angle_upper = angle_upper_center + angle_center_base - 90°
    float angle_center_base = current_angle_upper + 90.0f * DEG_TO_RAD - angle_upper_center;

    // 5. 核心：通过解一元二次方程求出指尖到原点的直线距离 D
    // 在你的 IK 中存在以下数学关系：
    // center_sq = (x - L)^2 + y^2
    // y / x = tan(angle_center_base)
    // 设 x = D*cos, y = D*sin 代入化简得到：D^2 - 2*L*cos*D + L^2 - center_sq = 0
    float L = END_FIXED_LENGTH;
    float cos_base = cosf(angle_center_base);
    float sin_base = sinf(angle_center_base);

    // 计算判别式
    float discriminant = center_sq - L * L * sin_base * sin_base;
    float D = 0.0f;

    if (discriminant >= 0.0f)
    {
        // 取正根，代表手臂向前伸出的实际距离
        D = L * cos_base + sqrtf(discriminant);
    }
    else
    {
        D = L * cos_base; // 极端情况下的容错
    }

    // 6. 最终还原 X 和 Y
    current_x = D * cos_base;
    current_y = D * sin_base;
}

void Class_Arm_Control::Arm_Drive_Motors()
{
    // 输出值限幅
    Math_Constrain(&target_angle_upper, -90.0f * DEG_TO_RAD, 90.0f * DEG_TO_RAD);
    Math_Constrain(&target_angle_fore, -140.0f * DEG_TO_RAD, 140.0f * DEG_TO_RAD);
    Math_Constrain(&target_angle_end, -105.0f * DEG_TO_RAD, 105.0f * DEG_TO_RAD);

    //设置电机目标值
    slope_4310.Set_Target(target_angle_fore);
    slope_8006.Set_Target(target_angle_upper);
    slope_3507.Set_Target(target_angle_end);
}
