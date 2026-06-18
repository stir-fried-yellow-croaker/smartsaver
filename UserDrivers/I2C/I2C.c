#include "I2C.h"

// 引脚定义
#define SCL_PIN    GPIO_PIN_14
#define SCL_PORT   GPIOB
#define SDA_PIN    GPIO_PIN_12
#define SDA_PORT   GPIOB

// 宏定义
#define SCL_HIGH()     HAL_GPIO_WritePin(SCL_PORT, SCL_PIN, GPIO_PIN_SET)
#define SCL_LOW()      HAL_GPIO_WritePin(SCL_PORT, SCL_PIN, GPIO_PIN_RESET)
#define SDA_HIGH()     HAL_GPIO_WritePin(SDA_PORT, SDA_PIN, GPIO_PIN_SET)
#define SDA_LOW()      HAL_GPIO_WritePin(SDA_PORT, SDA_PIN, GPIO_PIN_RESET)
#define SDA_READ()     HAL_GPIO_ReadPin(SDA_PORT, SDA_PIN)

// 延时函数 — 使用 DWT->CYCCNT (Cortex-M4 cycle counter)，无 SysTick 回绕问题
void delay_us(uint16_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000);
    while ((DWT->CYCCNT - start) < ticks);
}

// I2C初始化
void I2C_Init(void)
{
    // 使能 DWT cycle counter（用于 delay_us 精确微秒延时）
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    // 初始化GPIO
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    // 使能GPIOB时钟
    __HAL_RCC_GPIOB_CLK_ENABLE();
    
    // 配置PB14为SCL
    GPIO_InitStruct.Pin = SCL_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;  // 开漏输出
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(SCL_PORT, &GPIO_InitStruct);
    
    // 配置PB12为SDA
    GPIO_InitStruct.Pin = SDA_PIN;
    HAL_GPIO_Init(SDA_PORT, &GPIO_InitStruct);
    
    // 初始化为高电平
    SCL_HIGH();
    SDA_HIGH();
    delay_us(10);
}

// 产生起始信号
void I2C_Start(void)
{
    SDA_HIGH();
    SCL_HIGH();
    delay_us(5);
    
    SDA_LOW();      // START: SDA从高变低
    delay_us(5);
    
    SCL_LOW();      // 钳住总线
    delay_us(5);
}

// 产生停止信号
void I2C_Stop(void)
{
    SDA_LOW();
    delay_us(5);
    
    SCL_HIGH();
    delay_us(5);
    
    SDA_HIGH();     // STOP: SDA从低变高
    delay_us(5);
}

// 发送应答
void I2C_Ack(void)
{
    SCL_LOW();
    SDA_LOW();
    delay_us(5);
    
    SCL_HIGH();
    delay_us(5);
    
    SCL_LOW();
}

// 发送非应答
void I2C_NAck(void)
{
    SCL_LOW();
    SDA_HIGH();
    delay_us(5);
    
    SCL_HIGH();
    delay_us(5);
    
    SCL_LOW();
}

// 等待应答
// 返回0:有应答，1:无应答
uint8_t I2C_Wait_Ack(void)
{
    uint8_t timeout = 0;
    
    SCL_LOW();
    SDA_HIGH();     // 释放SDA
    delay_us(5);
    
    SCL_HIGH();
    delay_us(5);
    
    // 等待SDA变低（从机应答）
    while(SDA_READ())
    {
        timeout++;
        if(timeout > 250)
        {
            I2C_Stop();
            return 1;
        }
        delay_us(1);
    }
    
    SCL_LOW();
    return 0;
}

// 发送一个字节
void I2C_Send_Byte(uint8_t data)
{
    uint8_t i;
    
    for(i = 0; i < 8; i++)
    {
        SCL_LOW();
        
        if(data & 0x80)
            SDA_HIGH();
        else
            SDA_LOW();
        
        delay_us(5);
        
        SCL_HIGH();
        delay_us(5);
        
        data <<= 1;  // 左移一位
    }
    
    SCL_LOW();
}

// 读取一个字节
// ack: 0-发送NACK，1-发送ACK
uint8_t I2C_Read_Byte(uint8_t ack)
{
    uint8_t i, data = 0;
    
    // 释放SDA线
    SDA_HIGH();
    
    for(i = 0; i < 8; i++)
    {
        SCL_LOW();
        delay_us(5);
        
        SCL_HIGH();
        delay_us(5);
        
        data <<= 1;  // 左移一位
        
        if(SDA_READ())
            data |= 0x01;  // 读取数据位
    }
    
    // 发送ACK或NACK
    if(ack)
        I2C_Ack();
    else
        I2C_NAck();
    
    return data;
}
