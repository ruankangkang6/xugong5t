
#include <mcuinit.h>
#include "DSP28x_Project.h"
#include "math.h"

///////////////////////
#include "boardinterface.h"
#include "motor_main.h"
#include "motor_interface.h"

#include "nvm.h"
#include "SoftScope.h"

//
// These are defined by the linker (see F28335.cmd)
//
extern Uint16 RamfuncsLoadStart;
extern Uint16 RamfuncsLoadEnd;
extern Uint16 RamfuncsRunStart;
extern Uint16 RamfuncsLoadSize;

static boolean warmStartFlg = 0;
static void MCU_powerStartModeCheck(void);

void main(void)
{
    BSP_RES_AD2S1210_err_E errRes;

    //
    //Step 1. Initialize System Control:
    //PLL, WatchDog,enabe Peripheral Clocks
    //
    InitSysCtrl();

    MCU_powerStartModeCheck();

    //
    //Step 2. Initialize GPIO
    //
    InitGpio();

    //
    //Step 3. Clear all __interrupts and initialize PIE vector table:
    //Disable CPU __interrupts
    //
    DINT;

    //
    //Initialize the PIE control registers to their default state.
    //The default state is all PIE interrupts disabled and flags
    //are cleared.
    //
    InitPieCtrl();

    //
    //Disable CPU interrupts and clear all CPU interrupt flags:
    //
    IER = 0x0000;
    IFR = 0x0000;
    //
    //Initialize the PIE vector table with pointers to the shell Interrupt
    //Service Routines (ISR).
    //
    InitPieVectTable();

    // Copy time critical code and Flash setup code to RAM
    // The  RamfuncsLoadStart, RamfuncsLoadEnd, and RamfuncsRunStart
    // symbols are created by the linker. Refer to the F28335.cmd file.
    //
    memcpy(&RamfuncsRunStart, &RamfuncsLoadStart, (Uint32)&RamfuncsLoadSize);

    //
    // Call Flash Initialization to setup flash waitstates
    // This function must reside in RAM
    //
    InitFlash();

    //
    //Step 4. mcu Initialize
    //
    ConfigGpio();
    ConfigEpwm();
    ConfigADC();
    ConfigXint();
    ConfigCan();
    ConfigTimer();
    ConfigSPI();

//    DELAY_US(2000000);
    //
    //Step 5.
    //
    BSP_RES_AD2S1210_init(&BSP_RES_AD2S1210_device, &CFG_resInitad2s, &errRes);

    while ((GPIO_isInitialised == FALSE) ||
            (EPWM_isInitialised == FALSE) ||
            (ADC_isInitialised == FALSE) ||
            (XINT_isInitialised == FALSE) ||
            (CAN_isInitialised == FALSE) ||
            (TIMER_isInitialised == FALSE) ||
            (SPI_isInitialised == FALSE) ||
            (errRes != BSP_RES_AD2S1210_err_OK));

 //0   CANIF_vInit();   /*Can interface init*/
 //   CanIL_vColdInit( );
 //   CanIL_vTxStart (0);
 //   CanIL_vRxStart(0);

    //EEPROM参数初始化
    NVM_ColdInit();
    //
    //Step 6.
    //
    Motor_Main_init();
	HighPerformanceCurrentLoopPIInit(&HiProCurloopStuct);
   Scope_Init(MODE_WAIT_TRIGGER);

    enablePWMallIsr();
    StartCpuTimer2();

    EINT ;
    ERTM ;

    while(1)
    {
        mdl_sw_timer_task();
    }
}


/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DEFINITION                                             *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief 判断芯片重启方式
 *************************************************************************************************************
 * @param  [in, out]       *param - 指向指令的指针
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/
static void MCU_powerStartModeCheck(void)
{
    if (SysCtrlRegs.WDCR&0x0080)
    {
        EALLOW;
        warmStartFlg = TRUE;
        SysCtrlRegs.WDCR = 0x00E8;
        EDIS;
    }
    else
    {
        warmStartFlg = FALSE;
    }
}

boolean getWarmStartFlg(void)
{
    return warmStartFlg;
}
