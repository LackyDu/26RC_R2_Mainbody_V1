#ifndef __APP_WEAPONHEAD_H
#define __APP_WEAPONHEAD_H

#include "main.h"
#include "stdint.h"
#include "arm_math.h"

#include "dvc_motor_dji_h7.h"
#include "dvc_motor_dm_h7.h"
#include "alg_slope.h"
#include "dvc_briter_can_encoder.h"
#include "UART_DMA_h7.h"
#include "vofa.h"
#include "drv_fdcan_h7.h"
#include "vision_uart.h"
#include "cmsis_os.h"
#include "freertos.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint8_t docking_start;
    uint8_t docking_end;
    uint8_t docking_failure;
} Optical_Module_Data_t;

void UART7_Send_All_To_Vision(float, float, float, float, float, float, float);
// 给 UART_DMA 调用的外部解析函数
extern "C" void WeaponHead_UART2_Stream_Parse(uint8_t *data, uint16_t len);
extern "C" void WeaponHead_UART7_Stream_Parse(uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

class Class_WeaponHead
{
public:
    Vision_Data_t vision_data;

    Class_PID BriterPID;
    Class_PID BriterPID_2;
    Class_Slope Briter_pos_slope;
    Class_Slope Briter_pos_slope_2;
    Class_Briter_CAN_Encoder Briter_Encoder;
    Class_Briter_CAN_Encoder Briter_Encoder_2;

    Class_Motor_DM_Normal Motor_DM;
    Class_Motor_DJI_C610 motor_2006;
    Class_Motor_DJI_C610 motor_2006_2;

    Class_Slope slope_4310;
    Class_Slope slope_2006;
    Class_Slope slope_2006_2;


public:
    void Init(void);
    void Slope_Calc(void);
    void PID_Calc(void);
    void Motor_Output_Send(void);
    void Weapon_State_Machine(void);

    
    uint32_t grab_delay_tick = 0;
    uint8_t  speed_mode;
    uint8_t  grab_state;
    uint16_t grab_timer;
    uint32_t cnt = 0;

    #define TURN_STEP_SLOW  0.5f
    #define TURN_STEP_FAST  2.5f
};

extern uint32_t ffffffffff;
extern uint8_t turn ;
extern uint8_t grab;
extern uint8_t grab_state;
extern uint8_t weapon;
extern uint8_t finish;

#endif