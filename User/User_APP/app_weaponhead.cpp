#include "app_weaponhead.h"
// ================= 取头模块 全局实体定义 =================
#include "dvc_motor_dji_h7.h"
#include "dvc_motor_dm_h7.h"
#include "alg_slope.h"
#include "alg_pid.h"
#include "Robot.h"

extern Class_Robot R2;


/**
 * @brief 云台整体初始化：电机、PID、斜坡
 */
void Class_WeaponHead:: Init(void)
{
    // 达妙电机初始化
    Motor_DM.Init(&hfdcan2, 0x04, 0x14, Motor_DM_Control_Method_NORMAL_MIT,
                  12.5f, 30.0f, 10.0f, 1.261194f);
    Motor_DM.Set_K_P(6.5f);
    Motor_DM.Set_K_D(0.9f);
    Motor_DM.Set_Control_Torque(0.0f);

    //2006初始化
    motor_2006.Init(&hfdcan1, Motor_DJI_ID_0x201, Motor_DJI_Control_Method_Briter_ANGLE);
    motor_2006.PID_Omega.Init(4.5f, 0.5f, 0.000f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.00);//只调速度环PID和外加编码器的PID
	// motor_2006.PID_Angle.Init(13.0f, 0.00f, 0.0f, 0.1f, 10.5f * PI, 10.5f * PI, 0.001f, 0.00);//不调
    BriterPID.Init(4.5f, 0.5f, 0.000f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.00);//只调速度环PID和外加编码器的PID
    // motor_2006.PID_Omega.Init(0.1f, 0.0f, 0.000f, 0.0f, 15.0f * PI, 15.0f * PI, 0.001f, 0.00);
    // motor_2006.PID_Omega.Init(0.0f, 0.0f, 0.000f, 0.0f, 4.0f * PI, 4.0f * PI, 0.001f, 0.00);

    motor_2006_2.Init(&hfdcan1, Motor_DJI_ID_0x202, Motor_DJI_Control_Method_Briter_ANGLE);
    motor_2006_2.PID_Omega.Init(4.5f, 0.5f, 0.000f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.00);//只调速度环PID和外加编码器的PID
	// motor_2006_2.PID_Angle.Init(12.0f, 0.0f, 0.3f, 0.1f, 9.5f * PI, 9.5f * PI, 0.001f, 0.00);//不调
    BriterPID_2.Init(4.5f, 0.5f, 0.000f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.00);//只调速度环PID和外加编码器的PID
    // motor_2006_2.PID_Omega.Init(0.0f, 0.00f, 0.000f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.00);//只调速度环PID和外加编码器的

    // 斜坡初始化
     Briter_pos_slope.Init(0.25f, 0.25f, Slope_First_TARGET);
     slope_4310.Init(0.05f, 0.05f, Slope_First_TARGET);
     Briter_pos_slope_2.Init(0.25f, 0.25f, Slope_First_TARGET);

}

/**
 * @brief 编码器初始化
 */
void Class_WeaponHead:: Encoder_Init(void)
{
    // 编码器初始化
    R2.WeaponHead.Briter_Encoder.Init();
    R2.WeaponHead.Briter_Encoder_2.Init();
    while (R2.WeaponHead.Briter_Encoder.first_run == false || R2.WeaponHead.Briter_Encoder_2.first_run == false)
    {
    }
    HAL_Delay(1500);
    // 同步编码器初始值到斜坡
    float enc1_cur = R2.WeaponHead.Briter_Encoder.Get_Final_Angle();
    R2.WeaponHead.Briter_pos_slope.Now_Real = enc1_cur;
    R2.WeaponHead.Briter_pos_slope.Out = enc1_cur;
    R2.WeaponHead.Briter_pos_slope.Now_Planning = enc1_cur;
    R2.WeaponHead.Briter_pos_slope.Target = enc1_cur;

    float enc2_cur = R2.WeaponHead.Briter_Encoder_2.Get_Final_Angle();
    R2.WeaponHead.Briter_pos_slope_2.Now_Real = enc2_cur;
    R2.WeaponHead.Briter_pos_slope_2.Out = enc2_cur;
    R2.WeaponHead.Briter_pos_slope_2.Now_Planning = enc2_cur;
    R2.WeaponHead.Briter_pos_slope_2.Target = enc2_cur;

    // 上电归位目标角度
    R2.WeaponHead.Briter_pos_slope.Set_Target(48.98f);
<<<<<<< HEAD
    R2.WeaponHead.Briter_pos_slope_2.Set_Target(35.0f);
=======
    R2.WeaponHead.Briter_pos_slope_2.Set_Target(47.0f);
>>>>>>> 20e820a0085c876f6cc3be52437a3fbfcacfc93c

    // 内部状态变量清零
    R2.WeaponHead.speed_mode = 0;
    R2.WeaponHead.grab_state = 0;
    R2.WeaponHead.grab_timer = 0;
    R2.WeaponHead.cnt = 0;

}

/**
 * @brief 独立函数：所有斜坡运算
 */
void Class_WeaponHead:: Slope_Calc(void)
{
     slope_4310.Set_Now_Real(Motor_DM.Get_Now_Angle());
     Briter_pos_slope.Set_Now_Real(Briter_Encoder.Get_Final_Angle());
     Briter_pos_slope_2.Set_Now_Real(Briter_Encoder_2.Get_Final_Angle());
     
     slope_4310.TIM_Calculate_PeriodElapsedCallback();
     Briter_pos_slope.TIM_Calculate_PeriodElapsedCallback();
     Briter_pos_slope_2.TIM_Calculate_PeriodElapsedCallback();
}

/**
 * @brief 独立函数：所有PID运算
 */
void Class_WeaponHead:: PID_Calc(void)
{
     /* // 编码器还没收到数据就不计算PID，电机不动
    if (Briter_Encoder.first_run == false || Briter_Encoder_2.first_run == false)
    {
        // 输出力矩=0，电机不转
        motor_2006.Set_Target_Current(0);
        motor_2006_2.Set_Target_Current(0);
        return; // 直接退出，不执行后面的PID
    } */
     motor_2006.TIM_Calculate_PeriodElapsedCallback();
     motor_2006_2.TIM_Calculate_PeriodElapsedCallback();
     
}

/**
 * @brief 电机目标值赋值 + CAN总线数据发送
 */
void Class_WeaponHead:: Motor_Output_Send(void)
{
    // 斜坡输出赋值给电机
    Motor_DM.Set_Control_Angle(slope_4310.Get_Out());
}

/**
 * @brief 状态机：上电归位、角度微调、抓取、对接、VOFA调试输出
 */
void Class_WeaponHead:: Weapon_State_Machine(void)
{
    // 上电3秒自动归位
    static uint32_t homing_ticks;
    homing_ticks ++ ;
     
    if (homing_ticks < 100)
    {
         Briter_pos_slope.Set_Target(48.98f);
         Briter_pos_slope_2.Set_Target(35.0f);
         //HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_RESET);
    }
    else
    {
            // 读取视觉数据
            uint8_t speed_mode = 0;   // 0：快速取头，1：慢速对接
             float turn_step = (speed_mode == 0) ? TURN_STEP_FAST : TURN_STEP_SLOW;
            // 左右微调
            // if(vision_data.turn == 1.0f)
            // if((int)(vision_data.turn)==1)
            if(turn == 1)
            {
                if((Briter_Encoder.Get_Final_Angle() - turn_step) < 15.0f) //下一次想运动到的位置不超限位则可以动，否则只能动到限位处
                {
                    Briter_pos_slope.Set_Target(15.0f);
                }
                else{
                    Briter_pos_slope.Set_Target(Briter_Encoder.Get_Final_Angle() - turn_step);
   
                }
                    
                    
            }
            else if(turn == 2)
            {
                if((Briter_Encoder.Get_Final_Angle() + turn_step) > 83.0f) //下一次想运动到的位置不超限位则可以动，否则只能动到限位处
                    Briter_pos_slope.Set_Target(83.0f);
                else
                    Briter_pos_slope.Set_Target(Briter_Encoder.Get_Final_Angle() + turn_step);
            }
             else if(turn == 3)
            {
                // Briter_pos_slope.Set_Target(Briter_Encoder.Get_Final_Angle());
                 Briter_pos_slope.Set_Target(Briter_Encoder.Get_Final_Angle());
                 BriterPID.Set_Integral_Error(0.0f);
                 motor_2006.PID_Omega.Set_Integral_Error(0.0f);

            }
            else if(turn == 4)
            {
                HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_RESET);

            }
            

             // 上下微调
            if(updown == 1)
            {
                if((Briter_Encoder_2.Get_Final_Angle() + turn_step) > 75.0f) //下一次想运动到的位置不超限位则可以动，否则只能动到限位处
                    Briter_pos_slope_2.Set_Target(75.0f);
                else
                    Briter_pos_slope_2.Set_Target(Briter_Encoder_2.Get_Final_Angle() + turn_step);
            }
            else if(updown == 2)
            {
                if((Briter_Encoder_2.Get_Final_Angle() - turn_step) < 34.5f) //下一次想运动到的位置不超限位则可以动，否则只能动到限位处
                    Briter_pos_slope_2.Set_Target(34.5f);
                else
                    Briter_pos_slope_2.Set_Target(Briter_Encoder_2.Get_Final_Angle() - turn_step);
            }
            else if(updown == 3)  // 停止：清积分，否则积分残留会导致缓慢漂移
            {
                Briter_pos_slope_2.Set_Target(Briter_Encoder_2.Get_Final_Angle());
                BriterPID_2.Set_Integral_Error(0.0f);
                motor_2006_2.PID_Omega.Set_Integral_Error(0.0f);
            } 


    // ===================== 最终稳定抓取状态机 =====================
        
        if (grab == 1)
        {
            // 状态 0：下降
            if (grab_state == 0)
            {
                slope_4310.Set_Target(-1.71f);

                // 吸合
            	// 首次进入状态记录时间
                cnt ++ ;
                if(cnt == 90)
                {
                    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_SET);
                    grab_state = 1;
                    cnt = 0; 
                }

            }
            // 状态 1：收回
            else if (grab_state == 1)
            {
                cnt ++ ;
                if(cnt == 40)
                {
                    slope_4310.Set_Target(0.04f);
                    grab_state = 2;  // 进入状态2
                    cnt = 0;
                }
            		
                    
            }
            // 状态 2：完成动作
            else if (grab_state == 2)
            {
                //HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_RESET);
                UART7_Send_All_To_Vision(
                    0.0f,    // turn 转向
                    0.0f,    // dist 距离
                    0.0f,    // grab 抓取
                    1.0f,    // judge_enable 判断
                    0.0f,    // again 再发
                    0.0f,    // updown 上下
                    0.0f   // diff
                );
                Briter_pos_slope.Set_Target(48.98f);
                Briter_pos_slope_2.Set_Target(56.84f);
                speed_mode = 1;
                Briter_pos_slope.Set_Decrease_Value(0.02);
                Briter_pos_slope.Set_Increase_Value(0.02);
                Briter_pos_slope_2.Set_Decrease_Value(0.02);
                Briter_pos_slope_2.Set_Increase_Value(0.02);
                grab_state = 3;

            } else if (grab_state == 3)
            {
                // 0开始  1结束  2重新抓
                if(R2.Optical_Module.Optical_Module_Rx_Data.docking_start == 1 && R2.Optical_Module.Optical_Module_Rx_Data.docking_end == 0 && R2.Optical_Module.Optical_Module_Rx_Data.docking_failure == 0)
                {
                    UART7_Send_All_To_Vision(
                    0.0f,    // turn 转向
                    3.0f,    // dist 距离
                    0.0f,    // grab 抓取
                    1.0f,    // judge_enable 判断
                    0.0f,    // again 再发
                    0.0f,    // updown 上下
                    0.0f    // diff
                );
                }else if(R2.Optical_Module.Optical_Module_Rx_Data.docking_start == 0 && R2.Optical_Module.Optical_Module_Rx_Data.docking_end == 1 && R2.Optical_Module.Optical_Module_Rx_Data.docking_failure == 0)//R2.Optical_Module.Optical_Module_Rx_Data.docking_start == 0 && R2.Optical_Module.Optical_Module_Rx_Data.docking_end == 1 && R2.Optical_Module.Optical_Module_Rx_Data.docking_failure == 0
                {
                    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_RESET);
                    Briter_pos_slope.Set_Target(Briter_Encoder.Get_Final_Angle());
                    BriterPID.Set_Integral_Error(0.0f);
                    motor_2006.PID_Omega.Set_Integral_Error(0.0f);
                    Briter_pos_slope_2.Set_Target(Briter_Encoder_2.Get_Final_Angle());
                    BriterPID_2.Set_Integral_Error(0.0f);
                    motor_2006_2.PID_Omega.Set_Integral_Error(0.0f);
                    UART7_Send_All_To_Vision(
                    0.0f,    // turn 转向
                    1.0f,    // dist 距离
                    0.0f,    // grab 抓取
                    1.0f,    // judge_enable 判断
                    0.0f,    // again 再发
                    0.0f,    // updown 上下
                    0.0f    // diff
                );
                    
                    grab_state = 99;
                }else if(R2.Optical_Module.Optical_Module_Rx_Data.docking_start == 0 && R2.Optical_Module.Optical_Module_Rx_Data.docking_end == 1 && R2.Optical_Module.Optical_Module_Rx_Data.docking_failure == 1)
                {
                    UART7_Send_All_To_Vision(
                    0.0f,    // turn 转向
                    2.0f,    // dist 距离
                    0.0f,    // grab 抓取
                    1.0f,    // judge_enable 判断
                    0.0f,    // again 再发
                    0.0f,    // updown 上下
                    0.0f   // diff
                );
                    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_RESET);
                    Briter_pos_slope.Set_Target(48.98f);
                    Briter_pos_slope_2.Set_Target(35.5f);
                    Briter_pos_slope.Set_Decrease_Value(0.25f);
                    Briter_pos_slope_2.Set_Increase_Value(0.25f);
                    cnt++;
                    if(cnt == 70)
                    {
                        grab_state = 0;
                        cnt = 0; 
                    }
                    
                } 
            }
        }
    }
}