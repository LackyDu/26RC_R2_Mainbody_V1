#ifndef BUZZER_H
#define BUZZER_H
#include "drv_tim_h7.h"

// #define t4 500
// #define t8 250
// #define t8_16 375
// #define t16 125

//音符时长
#define time4 333
#define time8 167
#define time8_16 250
#define time16 83

// #define t4     592
// #define t8     296
// #define t8_16  444
// #define t16    147

class Class_Buzzer
{
public:

    void Buzzer_on(uint32_t frequency);

    void Buzzer_off(void);

    void After_Initialization();

    void See_You_Again();

    void Ring_once();

protected:

    void music(int num, int time);

};

#endif
