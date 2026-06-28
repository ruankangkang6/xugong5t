/*
 * cputimer.c
 *
 *  Created on: 2025Äê6ÔÂ5ÈÕ
 *      Author: zuoan
 */


#include "DSP28x_Project.h"
#include "motor_interface.h"

Uint16 TIMER_isInitialised = FALSE;

void Timer0Init(void);
__interrupt void cpu_timer2_isr(void);

void ConfigTimer(void)
{
    EALLOW;  // This is needed to write to EALLOW protected registers
    PieVectTable.TINT2 = &cpu_timer2_isr;
    EDIS;    // This is needed to disable write to EALLOW protected registers

    InitCpuTimers();   // For this example, only initialize the Cpu Timers

    Timer0Init();
    
    ConfigCpuTimer(&CpuTimer2, 150, 250);//250us

    IER |= M_INT14;

//    StartCpuTimer2();

    StartCpuTimer0();

    TIMER_isInitialised = TRUE;
}

void Timer0Init(void)
{
    //
   // CPU Timer 0 - Initialize address pointers to respective timer registers
   //
   CpuTimer0.RegsAddr = &CpuTimer0Regs;

   //
   // Initialize timer period to maximum
   //
   CpuTimer0Regs.PRD.all  = 0xFFFFFFFF;

   //
   // Initialize pre-scale counter to divide by 1 (SYSCLKOUT)
   //
   /*  初始化CPU Timer 0  输入时钟150MHz ,注意是递减计数
       设计成1us计数一次，所以要先分频150MHz/1MHz = 150 (0x0096 - 1 = 0x0095)*/
   CpuTimer0Regs.TPR.all  = 0x95;
   CpuTimer0Regs.TPRH.all = 0x0;

   //
   // Make sure timer is stopped
   //
   CpuTimer0Regs.TCR.bit.TSS = 1;

   //
   // Reload all counter register with period value
   //
   CpuTimer0Regs.TCR.bit.TRB = 1;

   //
   // Reset interrupt counters
   //
   CpuTimer0.InterruptCount = 0;
}

__interrupt void cpu_timer2_isr(void)
{
    EINT ;  //打开全局中断
    ERTM ;

//    EALLOW;
    CpuTimer2.InterruptCount++;

    MDL_hw_timer_task();

    //
    // The CPU acknowledges the interrupt.
    //
//    EDIS;
}


Uint32 getTimerCounter(void)
{
    return CpuTimer0Regs.TIM.all;
}

// CpuTimer0Regs.TIM.all是一个无符号32位整型变量，递减计数，计数一次时间是1us
// 该函数检查从开始时间start到当前时间current是否已经超过指定的超时timeout
// 返回值：如果超过超时时间，返回TRUE；否则返回FALSE。
Uint16 checkTimeOut(Uint32 start, Uint32 timeout)
{
    // 获取当前时间
    Uint32 current = CpuTimer0Regs.TIM.all;
    Uint32 diff = 0;

    // 处理时间溢出情况
    if(current <= start)
    {
        diff = start - current;
    }
    else
    {
        diff = 0xFFFFFFFF - current + start;
    }

    // 检查时间差是否大于等于超时值
    if (diff >= timeout)
    {
        return TRUE;
    }
    else
    {
        return FALSE;
    }
}
