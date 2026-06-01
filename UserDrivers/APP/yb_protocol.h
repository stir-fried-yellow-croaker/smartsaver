#ifndef _YB_PROTOCOL_H_
#define _YB_PROTOCOL_H_
#include "stdint.h"
#include "main.h"

#define PTO_BUF_LEN_MAX (50)

#define PTO_HEAD (0x24)
#define PTO_TAIL (0x23)

typedef enum FUNC_ID
{
    FUNC_ID_COLOR = 1,
    FUNC_ID_LINE
} FUNC_ID;

typedef enum COLOR
{
    NONE,
    RED,
    BLUE,
    GREEN
} COLOR;

/// @brief 色块
typedef struct BLOG
{
    COLOR color;
    int data[10];
} BLOG;

/// @brief 线段
typedef struct Line
{
    int x1;
    int y1;
    int x2;
    int y2;
} Line;

extern Line line;
extern BLOG blog;

void Pto_Data_Receive(uint8_t Rx_Temp);
void Pto_Data_Parse(uint8_t *data_buf, uint8_t num);
void Pto_Clear_CMD_Flag(void);
void Pto_Loop(void);

#endif
