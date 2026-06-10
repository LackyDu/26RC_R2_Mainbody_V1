#include "drv_buzzer.h"
#include "cmsis_os.h"

void Class_Buzzer::Buzzer_on(uint32_t frequency)
{
    __HAL_TIM_PRESCALER(&htim12, frequency);
    __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2, 9);
}

void Class_Buzzer::Buzzer_off()
{
    __HAL_TIM_SetCompare(&htim12, TIM_CHANNEL_2, 0);
}
void Class_Buzzer::music(int num, int time)
{
    switch (num) 
    {
        case 0: Buzzer_off();break;
        case 1: Buzzer_on(61068); break;//Cb
        case 2: Buzzer_on(54421); break;//Db
        case 3: Buzzer_on(48485); break;//Eb
        case 4: Buzzer_on(45845); break;//Fb
        case 5: Buzzer_on(40816); break;//Gb
        case 6: Buzzer_on(36364); break;//Ab
        case 7: Buzzer_on(32389); break;//Bb
        case 11: Buzzer_on(30592); break;//C
        case 12: Buzzer_on(27256); break;//D
        case 13: Buzzer_on(24279); break;//E
        case 14: Buzzer_on(22922); break;//F
        case 15: Buzzer_on(20408); break;//G
        case 16: Buzzer_on(18181); break;//A
        case 17: Buzzer_on(16193); break;//B
        case 21: Buzzer_on(15281); break;//C#
        case 22: Buzzer_on(13617); break;//D#
        case 23: Buzzer_on(12129); break;//E#
        case 24: Buzzer_on(11452); break;//F#
        case 25: Buzzer_on(10204); break;//G#
        case 26: Buzzer_on(9091); break;//A#
        case 27: Buzzer_on(8097); break;//B#
    }
    vTaskDelay(time);
    Buzzer_off();
}
void Class_Buzzer::After_Initialization()
{
    music(11, 150);
    music(12, 150);
    music(13, 150);
}
void Class_Buzzer::See_You_Again()
{
    // music(0,time4);music(0,time4);music(0,time4);music(0,time8);music(11,time8);music(13,time8);music(15,time8);
    // music(16,time8);music(16,time4);music(15,time8);music(15,time8);music(16,time8);music(0,time8);music(0,time16);music(11,time16);
    // music(12,time8);music(13,time16);music(12,time16);music(11,time8);music(12,time16);music(13,time16);music(0,time4);music(0,time8);music(13,time16);music(15,time16);
    // music(16,time8);music(16,time16);music(17,time16);music(16,time8);music(15,time8);music(13,time8);music(12,time8);music(12,time8);music(11,time8);
    // music(12,time8);music(12,time8);music(12,time16);music(13,time8);music(11,time16);music(11,time16);music(6,time16);music(0,time8);music(0,time16);music(1,time16);music(13,time16);music(15,time16);
    // music(16,time8);music(16,time8);music(15,time8);music(15,time8);music(16,time8);music(16,time8);music(0,time8);music(11,time16);
    // music(12,time8);music(13,time16);music(12,time16);music(11,time8);music(12,time16);music(13,time16);music(12,time8);music(0,time8);music(13,time8);music(15,time8);
    // music(16,time8);music(21,time8);music(22,time8);music(22,time8);music(23,time16);music(22,time8);music(21,time8);music(16,time8);music(21,time8);
    // music(22,time8);music(22,time8);music(21,time8);music(21,time8);music(0,time4);music(16,time8);music(21,time8);
    // music(22,time8);music(22,time8);music(21,time8);music(21,time8);music(0,time8);music(22,time8);music(22,time8);music(21,time8);music(21,time8);music(0,time8);music(0,time4);
    //
    // music(13,time8_16);music(12,time16);music(13,time8_16);music(12,time16);music(13,time8_16);music(12,time16);music(13,time16);music(15,time16);music(13,time16);music(12,time16);
    // music(11,time8_16);music(6,time16); music(11,time8);music(12,time16);music(13,time16); music(13,time4); music(0,time8);music(11,time16);music(6,time16);
    // music(11,time8_16);music(6,time16); music(11,time8);music(12,time16);music(13,time16); music(13,time4); music(0,time8);music(11,time16);music(6,time16);
    // music(11,time8_16);music(6,time16); music(11,time8);music(12,time16);music(11,time16); music(11,time4); music(0,time8);music(11,time16);music(12,time16);
    // music(13,time8_16);music(12,time16); music(13,time8_16);music(12,time16); music(13,time8_16);music(12,time16); music(13,time16);music(15,time16);music(13,time16);music(12,time16);
    // music(11,time8_16);music(6,time16); music(11,time8);music(12,time16);music(13,time16); music(13,time4); music(0,time8);music(11,time16);music(6,time16);
    // music(11,time8_16);music(6,time16); music(11,time8);music(12,time16);music(13,time16); music(13,time4); music(0,time8);music(11,time16);music(6,time16);
    // music(11,time8_16);music(6,time16); music(11,time8);music(12,time16);music(11,time16); music(11,time4); music(0,time4);
    // //
    // music(22,time8);music(22,time8); music(21,time8);music(21,time8); music(0,time4); music(16,time8);music(21,time8);
    // music(22,time8);music(22,time8); music(21,time8);music(21,time8); music(0,time4); music(16,time8);music(21,time8);
    // music(22,time8);music(22,time8); music(21,time8);music(21,time8); music(21,time8);music(0,time8);
    //
    // music(21,time8);music(17,time8);
    // music(16,time4); music(16,time8);music(15,time8); music(15,time4); music(21,time8);music(17,time8);
    // music(16,time8_16);music(17,time16); music(16,time8);music(15,time8); music(13,time4); music(5,time16);music(6,time16);music(11,time16);music(12,time16);
    // music(13,time8_16);music(12,time16); music(13,time8_16);music(12,time16); music(13,time8_16);music(12,time16); music(13,time16);music(15,time16);music(13,time16);music(12,time16);
    // music(11,time8_16);music(6,time16); music(11,time8);music(12,time16);music(11,time16); music(11,time4);
    //
    // music(11, time8);
    // music(11, time8);
    // music(12, time8);
    // music(11, time8);
    // music(14, time4);
    // music(13, time4);
    //
    // music(11, time8);
    // music(11, time8);
    // music(12, time8);
    // music(11, time8);
    // music(15, time4);
    // music(14, time4);
    //
    // // 🎶 中段（高潮）
    // music(11, time8);
    // music(11, time8);
    // music(17, time8);
    // music(16, time8);
    // music(14, time4);
    // music(13, time8);
    // music(12, time4);
    //
    // // 🎶 副句
    // music(16, time8);
    // music(16, time8);
    // music(15, time8);
    // music(14, time8);
    // music(15, time4);
    // music(14, time4);
    //
    // // 🎶 结尾
    // music(11, time4);
    // music(0,  time8);   // 休止

}
void Class_Buzzer::Ring_once()
{
    music(25, 150);
    music(0,20);
    music(25, 150);
    music(0,20);
    music(25, 150);
    music(0,20);
}
