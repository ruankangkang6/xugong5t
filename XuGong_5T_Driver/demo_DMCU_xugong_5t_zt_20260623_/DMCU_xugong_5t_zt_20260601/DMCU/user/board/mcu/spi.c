/*
 * spi.c
 *
 *  Created on: 20250728
 *      Author: vboxuser
 */

#include "DSP28x_Project.h"
#include "Data_Types.h"

Uint16 SPI_isInitialised = FALSE;

Uint16 spiFIFOtest = 0;
Uint16 writeCnt = 0;
Uint16 readCnt = 0;

void spi_fifo_init(void);
void spi_init(void);

void ConfigSPI(void)
{
    spi_fifo_init();
    spi_init();

    //DELAY_US(1000000);
    SPI_isInitialised = TRUE;
}

void spi_fifo_init(void)
{
//    SpiaRegs.SPICCR.bit.SPISWRESET = 0; // Reset SPI
//    //
//    // Initialize SPI FIFO registers
//    //
//    SpiaRegs.SPIFFTX.all = 0xE040;
//    SpiaRegs.SPIFFRX.all = 0x204F;
//    SpiaRegs.SPIFFCT.all = 0x0;

    //
    // Initialize SPI FIFO registers
    //
    SpiaRegs.SPICCR.bit.SPISWRESET=0; // Reset SPI

    SpiaRegs.SPIFFTX.all = 0xE040;
    SpiaRegs.SPIFFRX.all = 0x204F;
    SpiaRegs.SPIFFCT.all = 22;//22

//        SpiaRegs.SPICCR.all = 0x07;    //8bit
//        SpiaRegs.SPICTL.all = 0x0006;
//
//
//        SpiaRegs.SPISTS.all=0x0000;
//        SpiaRegs.SPIBRR = 0x0012;
//        //自由运行
//        SpiaRegs.SPIPRI.bit.FREE = 1;
//        //自测模式禁止，为复位后的默认值
//            SpiaRegs.SPICCR.bit.SPILBK = 0;
//        //复位结束准备发送/接收
//         SpiaRegs.SPICCR.bit.SPISWRESET = 1;

}

void spi_init(void)
{

//     SpibRegs.SPICCR.all = 0x001F;  // 8-bit character, Loopback mode
    SpiaRegs.SPICCR.bit.SPICHAR = 7;    //8bit
    SpiaRegs.SPICCR.bit.CLKPOLARITY = 0;    //和SPICTL中的一位一起控制相位
    SpiaRegs.SPICCR.bit.SPILBK = 0;     //Loopback mode

    SpiaRegs.SPICTL.all = 0x000E;  //Interrupt disabled, Master/Slave XMIT enabled
    SpiaRegs.SPICTL.bit.TALK = 1;   //4 line mode
    SpiaRegs.SPICTL.bit.CLK_PHASE = 0;

    SpiaRegs.SPISTS.all = 0x0000;
    SpiaRegs.SPIBRR = 0x05;     // Baud rate  37.5MHz/6 = 6.25MHz

    SpiaRegs.SPICCR.bit.SPISWRESET = 1;
    SpiaRegs.SPIPRI.bit.FREE = 1;  // Set so breakpoints don't disturb xmission

    SpiaRegs.SPIFFTX.bit.TXFIFO = 1;
    SpiaRegs.SPIFFRX.bit.RXFIFORESET = 1;
}

//发送左对齐
//由于SPI的特性，只要发送数据，就会有接收数据，在写数据的时候，同时读出反馈数据，保证RX FIFO为空
Uint16 spiWriteOneByte(Uint16 data)
{
    Uint16 rtn = 0;
    Uint16 temp = 0;

    temp = (data & 0x00FF) << 8;
    SpiaRegs.SPITXBUF = temp;

    DELAY_US(10);

    rtn = SpiaRegs.SPIRXBUF;
    rtn = rtn & 0x00FF;

    return rtn;
}

//接收右对齐
Uint16 spiReadOneByte(Uint16 data)
{
    Uint16 rtn = 0;
    Uint16 temp = 0;

    temp = (data & 0x00FF) << 8;
    SpiaRegs.SPITXBUF = temp;

    DELAY_US(10);

    rtn = SpiaRegs.SPIRXBUF;
    rtn = rtn & 0x00FF;

    return rtn;
}

#pragma CODE_SECTION(spiReadPositionOrSpdReg, ".TI.ramfunc");
void spiReadPositionOrSpdReg(Uint16 *data)
{
    Uint16 temp = 0;

//    if (SpiaRegs.SPIFFRX.bit.RXFFST != 0)   //没有效果
//        SpiaRegs.SPIFFRX.bit.RXFIFORESET = 1;

//    DINT;////没有效果

    writeCnt++;

    temp = (*(data + 0) & 0x00FF) << 8;
    SpiaRegs.SPITXBUF = temp;

    temp = (*(data + 1) & 0x00FF) << 8;
    SpiaRegs.SPITXBUF = temp;

    temp = (*(data + 2) & 0x00FF) << 8;
    SpiaRegs.SPITXBUF = temp;

    temp = (*(data + 3) & 0x00FF) << 8;
    SpiaRegs.SPITXBUF = temp;



//    EINT ;
//    ERTM ;

//    DELAY_US(4);//没有效果

}

#pragma CODE_SECTION(spiGetPositionOrSpdReg, ".TI.ramfunc");
void spiGetPositionOrSpdReg(Uint16 *data)
{
    Uint16 temp = 0;

//    DINT;//没有效果

    readCnt++;

    temp = SpiaRegs.SPIRXBUF;
    *(data + 0) = temp & 0x00FF;

    temp = SpiaRegs.SPIRXBUF;
    *(data + 1) = temp & 0x00FF;

    temp = SpiaRegs.SPIRXBUF;
    *(data + 2) = temp & 0x00FF;

    temp = SpiaRegs.SPIRXBUF;
    *(data + 3) = temp & 0x00FF;

    while (SpiaRegs.SPIFFRX.bit.RXFFST != 0)   //有效果
    {
        temp = SpiaRegs.SPIRXBUF;
        spiFIFOtest++;
    }


//    DELAY_US(4);//没有效果

//    EINT ;
//    ERTM ;
}
