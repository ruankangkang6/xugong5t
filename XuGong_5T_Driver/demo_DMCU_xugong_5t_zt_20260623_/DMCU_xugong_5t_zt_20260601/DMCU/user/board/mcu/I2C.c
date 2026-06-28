/*
 * mdl_eeprom.c
 *
 *  Created on: 2024年7月14日
 *      Author: zuoan
 */
#include "DSP2833x_Device.h"     // DSP2833x Headerfile Include File
#include "DSP2833x_Examples.h"   // DSP2833x Examples Include File
#include "DSP28x_Project.h"
#include "i2c.h"
#include "cputimer.h"


//#define I2C_SUCCESS      0
//#define I2C_NACK_ERROR   1
#define I2C_ARB_LOST     2
#define I2C_TIMEOUT      3

#define I2C_TIMEOUT_VAL  10000

void I2C_UnlockI2cBus(void)
{
    EALLOW;
    // 1. 禁用I2C模块
    I2caRegs.I2CMDR.bit.IRS = 0;

    // 2. 保存原始GPIO配置
    Uint16 sdaMux = GpioCtrlRegs.GPBMUX1.bit.GPIO32;
    Uint16 sclMux = GpioCtrlRegs.GPBMUX1.bit.GPIO33;
    Uint16 sdaDir = GpioCtrlRegs.GPBDIR.bit.GPIO32;
    Uint16 sclDir = GpioCtrlRegs.GPBDIR.bit.GPIO33;

    // 3. 配置为通用GPIO
    GpioCtrlRegs.GPBMUX1.bit.GPIO32 = 0;  // GPIO32为通用IO
    GpioCtrlRegs.GPBMUX1.bit.GPIO33 = 0;  // GPIO33为通用IO

    // 4. 设置SCL为输出，SDA为输入（检测状态）
    GpioCtrlRegs.GPBDIR.bit.GPIO32 = 0;  // SDA输入
    GpioCtrlRegs.GPBDIR.bit.GPIO33 = 1;  // SCL输出

    // 5. 释放SCL线（输出高电平）
    GpioDataRegs.GPBSET.bit.GPIO33 = 1;
    DELAY_US(10);

    // 6. 检测SDA状态
    if (GpioDataRegs.GPBDAT.bit.GPIO32 == 0) {

        // 7. 生成时钟脉冲尝试释放SDA
        Uint16 clockPulses = 0;
        while (clockPulses++ < 20 && GpioDataRegs.GPBDAT.bit.GPIO32 == 0) {
            // 拉低SCL
            GpioDataRegs.GPBCLEAR.bit.GPIO33 = 1;
            DELAY_US(5);

            // 释放SCL
            GpioDataRegs.GPBSET.bit.GPIO33 = 1;
            DELAY_US(5);
        }
        
        // 8. 如果SDA仍低，尝试STOP序列
        if (GpioDataRegs.GPBDAT.bit.GPIO32 == 0) {

            // 配置SDA为输出
            GpioCtrlRegs.GPBDIR.bit.GPIO32 = 1;
            
            // 生成STOP条件：SCL高时SDA从低到高
            GpioDataRegs.GPBCLEAR.bit.GPIO32 = 1;  // SDA拉低
            GpioDataRegs.GPBSET.bit.GPIO33 = 1;    // SCL拉高
            DELAY_US(5);
            GpioDataRegs.GPBSET.bit.GPIO32 = 1;    // SDA释放
            DELAY_US(5);
        }
    }
    
    // 9. 恢复GPIO配置
    InitI2CGpio();

    // 10. 重新启用I2C模块
    I2caRegs.I2CMDR.bit.IRS = 1;
    EDIS;
    }
void I2C_Init(void)
{
    I2C_UnlockI2cBus();

    InitI2CGpio();


    I2caRegs.I2CMDR.all = 0x0000;       // IRS=0, 复位状态机
    DELAY_US(10);                       // 短暂延迟
    I2caRegs.I2CFFTX.all = 0x0000;  // Disable FIFO mode and TXFIFO
    I2caRegs.I2CFFRX.all = 0x0040;   // Disable RXFIFO, clear RXFFINT,
    // 步骤4：配置比特率
#if (CPU_FRQ_150MHZ)             // Default - For 150MHz SYSCLKOUT
    I2caRegs.I2CPSC.all = 14;   // Prescaler - need 7-12 Mhz on module clk (150/15 = 10MHz)
#endif
#if (CPU_FRQ_100MHZ)             // For 100 MHz SYSCLKOUT
    I2caRegs.I2CPSC.all = 9;	    // Prescaler - need 7-12 Mhz on module clk (100/10 = 10MHz)
#endif

   I2caRegs.I2CCLKL = 10;			// NOTE: must be non zero
   I2caRegs.I2CCLKH = 10;			// NOTE: must be non zero
    // 步骤5：禁用FIFO（使用轮询模式）
   I2caRegs.I2CFFTX.all = 0x6000;   // Enable FIFO mode and TXFIFO
   I2caRegs.I2CFFRX.all = 0x2040;   // Enable RXFIFO, clear RXFFINT,
    
   I2caRegs.I2CMDR.all = 0x0020;   // Take I2C out of reset
                                       // Stop I2C when suspended
    
    // 步骤7：清除所有状态标志
    I2caRegs.I2CSTR.all = 0xFFFF;       // 清除所有状态位
}
Uint16 I2C_WriteWordData(Uint16 sub_addr, Uint32 *pdat)
{
    Uint32 timeout = I2C_TIMEOUT_VAL;
/*
    if(I2caRegs.I2CSTR.bit.NACK == 1)
    {
        I2caRegs.I2CMDR.bit.STP = 1;
        I2caRegs.I2CSTR.bit.NACK = 1;
    }
*/
    while((I2caRegs.I2CMDR.bit.STP == 1)&&(timeout--));
    if(timeout==0)
    {
      return I2C_STP_NOT_READY_ERROR;
    }

    // Setup slave address
    I2caRegs.I2CSAR = 0x50;
    timeout = I2C_TIMEOUT_VAL;
    // Check if bus busy
    while ((I2caRegs.I2CSTR.bit.BB == 1)&&(timeout--));
    if(timeout==0)
    {
      return I2C_BUS_BUSY_ERROR;
    }
    if(I2caRegs.I2CFFTX.bit.TXFFST!=0)
    {
        I2caRegs.I2CFFTX.all = 0x0000;
        DELAY_US(20);
        I2caRegs.I2CFFTX.all = 0x6000;
    }
    // Setup number of bytes to send
    // MsgBuffer + Address
    I2caRegs.I2CCNT = 6;

    // Setup data to send
    sub_addr = sub_addr * 4;
    I2caRegs.I2CDXR = (sub_addr>>8)&0x00FF;
    I2caRegs.I2CDXR = (sub_addr>>0)&0x00FF;

    I2caRegs.I2CDXR = (*pdat>>24)&0x00FF;
    I2caRegs.I2CDXR = (*pdat>>16)&0x00FF;
    I2caRegs.I2CDXR = (*pdat>>8)&0x00FF;
    I2caRegs.I2CDXR = (*pdat>>0)&0x00FF;

    // Send start as master transmitter
    I2caRegs.I2CMDR.all = 0x2E20;
    //DELAY_US(1000);
    return I2C_SUCCESS;
}
Uint16 I2C_ReadWordData(Uint16 sub_addr, Uint32 *pdat)
{
    Uint32 timeout = I2C_TIMEOUT_VAL;

 /*
    if(I2caRegs.I2CSTR.bit.NACK == 1)
    {
        I2caRegs.I2CMDR.bit.STP = 1;
        I2caRegs.I2CSTR.bit.NACK = 1;
    }
*/
    timeout = I2C_TIMEOUT_VAL;
    while((I2caRegs.I2CMDR.bit.STP == 1)&&(timeout--));
    if(timeout==0)
    {
      return I2C_STP_NOT_READY_ERROR;
    }

    // Setup slave address
    I2caRegs.I2CSAR = 0x50;
    timeout = I2C_TIMEOUT_VAL;
    // Check if bus busy
    while ((I2caRegs.I2CSTR.bit.BB == 1)&&(timeout--));
    if(timeout==0)
    {
      return I2C_BUS_BUSY_ERROR;
    }
    if(I2caRegs.I2CFFTX.bit.TXFFST!=0)
    {
        I2caRegs.I2CFFTX.all = 0x0000;
        DELAY_US(20);
        I2caRegs.I2CFFTX.all = 0x6000;
    }
	sub_addr = sub_addr * 4;
    I2caRegs.I2CCNT = 2;
    I2caRegs.I2CDXR = (sub_addr>>8)&0x00FF;
    I2caRegs.I2CDXR = (sub_addr>>0)&0x00FF;
    I2caRegs.I2CMDR.all = 0x2620;         // Send data to setup RTC address

    timeout = I2C_TIMEOUT_VAL;
    while(I2caRegs.I2CSTR.bit.ARDY == 0 && timeout--);
    I2caRegs.I2CCNT = 4;    // Setup how many bytes to expect
    I2caRegs.I2CMDR.all = 0x2C20;         // Send restart as master receiver
    //DELAY_US(2000);
    timeout = I2C_TIMEOUT_VAL;
    while(I2caRegs.I2CSTR.bit.BB == 1 && timeout--);
    *pdat = I2caRegs.I2CDRR;
    *pdat = *pdat<<8;
    *pdat |= I2caRegs.I2CDRR;
    *pdat = *pdat<<8;
    *pdat |= I2caRegs.I2CDRR;
    *pdat = *pdat<<8;
    *pdat |= I2caRegs.I2CDRR;
    return I2C_SUCCESS;
}

