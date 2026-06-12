#include "vision_uart.h"
#include <string.h>
#include "main.h"
#include "UART_DMA_h7.h"


#define FRAME_HEADER_0  0xAA
#define FRAME_HEADER_1  0x55
#define FRAME_HEADER_2  0xBB
#define FRAME_HEADER_3  0xCC
#define FRAME_DATA_LEN   28
#define FRAME_TAIL_LEN   4
#define FRAME_TOTAL_LEN  (4 + FRAME_DATA_LEN + FRAME_TAIL_LEN)  // 36

const uint8_t FRAME_MARKER[4] = {0x00, 0x00, 0x87, 0x42};
Vision_Data_t vision_data = {0};

//========================= UART2 光模块解包 ==========================
#define  UART2_Frame_length 10  // UART2帧长度：用于两车485光通信
//环形缓冲区
typedef struct
{
  uint8_t buf[UART2_Frame_length];//buf长度指的是：帧头+数据+帧尾 总共占的字节数
  uint8_t cnt;
} UART2_Frame_t;

static UART2_Frame_t uart2_frame = {0};
static uint16_t uart2_last_pos = 0;
void Vision_UART2_Parse(uint8_t *data, uint16_t len)
{
  for(uint16_t i = 0; i < len; i++)
  {
    uint8_t byte = data[i];
    // 等待帧头 0xAA
    if(uart2_frame.cnt == 0)
    {
      if(byte == 0x55)
      {
        uart2_frame.buf[0] = byte;
        uart2_frame.cnt = 1;
      }
      continue;
    }
    // 收数据
    uart2_frame.buf[uart2_frame.cnt++] = byte;
    // 收满一帧
    if(uart2_frame.cnt == UART2_Frame_length)//改成一个数据包的长度
    {
      // 判断校验字节
      if(uart2_frame.buf[UART2_Frame_length-1] == 0xAA)//校验字节对上
      {
        //写自己的解包
        cpp_get_optical_module_data(uart2_frame.buf, UART2_Frame_length);
      }
      // 无论成功失败，都重新找下一帧
      uart2_frame.cnt = 0;
    }
    // 防止异常溢出
    if(uart2_frame.cnt > UART2_Frame_length)//改成一个数据包的长度
    {
      uart2_frame.cnt = 0;
    }
  }
}

//========================= UART7 视觉解包 ==========================
#define VISION_FRAME_LENGTH 36

typedef struct
{
    uint8_t buf[VISION_FRAME_LENGTH];
    uint8_t cnt;
} Vision_Frame_t;

static Vision_Frame_t vision_frame = {0};

void Vision_UART7_Parse(uint8_t *data, uint16_t len)
{
    for(uint16_t i = 0; i < len; i++)
    {
        uint8_t byte = data[i];

        if(vision_frame.cnt == 0 && byte == 0xAA)
        {
            vision_frame.buf[0] = byte;
            vision_frame.cnt = 1;
            continue;
        }
        else if(vision_frame.cnt == 1 && byte == 0x55)
        {
            vision_frame.buf[1] = byte;
            vision_frame.cnt = 2;
            continue;
        }
        else if(vision_frame.cnt == 2 && byte == 0xBB)
        {
            vision_frame.buf[2] = byte;
            vision_frame.cnt = 3;
            continue;
        }
        else if(vision_frame.cnt == 3 && byte == 0xCC)
        {
            vision_frame.buf[3] = byte;
            vision_frame.cnt = 4;
            continue;
        }

        if(vision_frame.cnt >= 4 && vision_frame.cnt < VISION_FRAME_LENGTH)
        {
            vision_frame.buf[vision_frame.cnt++] = byte;

            if(vision_frame.cnt == VISION_FRAME_LENGTH)
            {
                const uint8_t tail_check[4] = {0x00,0x00,0x87,0x42};
                uint8_t *tail = &vision_frame.buf[VISION_FRAME_LENGTH - 4];

                if(memcmp(tail, tail_check, 4) == 0)
                {
                    uint8_t *data_start = vision_frame.buf + 4;
                    vision_data.turn   = (int)(*(float*)(data_start + 0));
                    vision_data.dist   = (int)(*(float*)(data_start + 4));
                    vision_data.grab   = (int)(*(float*)(data_start + 8));
                    vision_data.judge  = (int)(*(float*)(data_start + 12));
                    vision_data.again  = (int)(*(float*)(data_start + 16));
                    vision_data.updown = (int)(*(float*)(data_start + 20));
                    vision_data.diff   = (int)(*(float*)(data_start + 24));
                    vision_data.valid  = 1;
                }
                vision_frame.cnt = 0;
            }
        }
        else
        {
            vision_frame.cnt = 0;
        }
    }
}

//========================= UART7 发给视觉 ==========================
void UART7_Send_All_To_Vision(
    float turn,        // 转向
    float dist,        // 对接
    float grab,        // 抓取
    float judge_enable,// 判断
    float again,       // 再抓
    float updown,      // 武器
    float diff         // 差值
)
{
    uint8_t tx_buf[FRAME_TOTAL_LEN];  // 发送缓冲区

    // 帧头 4字节
    tx_buf[0] = FRAME_HEADER_0;
    tx_buf[1] = FRAME_HEADER_1;
    tx_buf[2] = FRAME_HEADER_2;
    tx_buf[3] = FRAME_HEADER_3;

    // 按顺序填充所有float数据（每个float占4字节）
    memcpy(tx_buf + 4,  &turn,         4);  // 4~7
    memcpy(tx_buf + 8,  &dist,         4);  // 8~11
    memcpy(tx_buf + 12, &grab,         4);  // 12~15
    memcpy(tx_buf + 16, &judge_enable, 4);  // 16~19
    memcpy(tx_buf + 20, &again,        4);  // 20~23
    memcpy(tx_buf + 24, &updown,       4);  // 24~27
    memcpy(tx_buf + 28, &diff,         4);  // 28~31

    // 帧尾 4字节（32~35）
    memcpy(tx_buf + 32, FRAME_MARKER, 4);

    // 串口7 发送整个数据包
    HAL_UART_Transmit(&huart7, tx_buf, FRAME_TOTAL_LEN, 100);
}
