/*
 * epwm.c
 *
 *  Created on: 20250604
 *      Author: zuoan
 */

#include "DSP28x_Project.h"
#include "mcuinit.h"
#include "boardinterface.h"
#include "motor_interface.h"


//#define PWM_CH            6        // # of PWM channels
//
// Array of pointers to EPwm register structures:
// *ePWM[0] is defined as dummy value not used in the example
//
//volatile struct EPWM_REGS *ePWM[PWM_CH] = { &EPwm1Regs, &EPwm2Regs,&EPwm3Regs,&EPwm4Regs,&EPwm5Regs,&EPwm6Regs};
Uint16 EPWM_isInitialised = FALSE;
Uint16 PWM_UVW_PRD  = EPWM123_PRD;

void InitEpwm123(Uint16 period,Uint16 dbd);
static void EPWM4_Config(void);
static void EPWM6_Config(void);
static void InitEPWMtz(void);
static void PWM1_IsrConfig(void);
__interrupt void Pwm1Isr(void);
__interrupt void Pwm6Isr(void);
__interrupt void epwm1_tzint_isr(void);
__interrupt void epwm2_tzint_isr(void);
__interrupt void epwm3_tzint_isr(void);

void ConfigEpwm(void)
{
    EALLOW;
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 0;   // Disable TBCLK within the EPWM
    EDIS;

    InitEpwm123(EPWM123_PRD, EPWM123_DBD);//逆变器三相

    GATE_DRIVE_pwmOff();

    EPWM4_Config();//风扇控制

    InitEPWMtz();

    EPWM6_Config();//FOC主中断
//
    PWM1_IsrConfig();//读旋变角度中断

    EALLOW;
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC  = 1;   // Enable TBCLK within the EPWM
    EDIS;

    EPWM_isInitialised = TRUE;
}

void InitEpwm123(Uint16 period,Uint16 dbd)
{
    EPwm1Regs.TBCTL.bit.PRDLD = TB_SHADOW;  // set Shadow load
    EPwm1Regs.TBPRD = period;               // PWM frequency = 1/(2*TBPRD)
    EPwm1Regs.CMPA.half.CMPA = period / 2;   // set duty 50% initially
        // EPwm1Regs.CMPA.bit.CMPAHR = (1 << 8);   // initialize HRPWM extension
        // EPwm1Regs.CMPB.bit.CMPB = period / 2;   // set duty 50% initially
        //EPwm1Regs.CMPB.all |= 1;
    EPwm1Regs.TBPHS.all = 0;
    EPwm1Regs.TBCTR = 0;

    EPwm1Regs.TBCTL.bit.PHSEN = TB_DISABLE;
    EPwm1Regs.TBCTL.bit.SWFSYNC = 0;
    EPwm1Regs.TBCTL.bit.SYNCOSEL = TB_CTR_ZERO;

    EPwm1Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN; // Select up-down
                                                        // count mode

    EPwm1Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm1Regs.TBCTL.bit.CLKDIV = TB_DIV1;          // TBCLK = SYSCLKOUT
    EPwm1Regs.TBCTL.bit.FREE_SOFT = 0x3;

    EPwm1Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;  // LOAD CMPA on CTR = 0
    EPwm1Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO;
    EPwm1Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
    EPwm1Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;

    EPwm1Regs.AQCTLA.bit.CAU = AQ_CLEAR;             // PWM toggle high/low
    EPwm1Regs.AQCTLA.bit.CAD = AQ_SET;

    //ASC时有用
    EPwm1Regs.AQCTLB.bit.CAU = AQ_CLEAR;           // PWM toggle high/low
    EPwm1Regs.AQCTLB.bit.CAD = AQ_SET;

    EPwm1Regs.DBCTL.bit.IN_MODE = 0;   //EPMWA S4=0 S5=0
    EPwm1Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC;  //S3=1; S2=0

    EPwm1Regs.DBFED = dbd;
    EPwm1Regs.DBRED = dbd;
               
/////////////////////////////////////////////////////////////////////////////////
    EPwm2Regs.TBCTL.bit.PRDLD = TB_SHADOW;  // set Shadow load
    EPwm2Regs.TBPRD = period;               // PWM frequency = 1/(2*TBPRD)
    EPwm2Regs.CMPA.half.CMPA = period / 2;   // set duty 50% initially
        // EPwm2Regs.CMPA.bit.CMPAHR = (1 << 8);   // initialize HRPWM extension
        // EPwm2Regs.CMPB.bit.CMPB = period / 2;   // set duty 50% initially
        //EPwm2Regs.CMPB.all |= 1;
    EPwm2Regs.TBPHS.all = 0;
    EPwm2Regs.TBCTR = 0;

    EPwm2Regs.TBCTL.bit.PHSEN = TB_ENABLE;
    EPwm2Regs.TBCTL.bit.SWFSYNC = 0;
    EPwm2Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;

    EPwm2Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN; // Select up-down
                                                        // count mode

    EPwm2Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm2Regs.TBCTL.bit.CLKDIV = TB_DIV1;          // TBCLK = SYSCLKOUT
    EPwm2Regs.TBCTL.bit.FREE_SOFT = 0x3;

    EPwm2Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;  // LOAD CMPA on CTR = 0
    EPwm2Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO;
    EPwm2Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
    EPwm2Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;

    EPwm2Regs.AQCTLA.bit.CAU = AQ_CLEAR;             // PWM toggle high/low
    EPwm2Regs.AQCTLA.bit.CAD = AQ_SET;

    //ASC时有用
    EPwm2Regs.AQCTLB.bit.CAU = AQ_CLEAR;           // PWM toggle high/low
    EPwm2Regs.AQCTLB.bit.CAD = AQ_SET;

    EPwm2Regs.DBCTL.bit.IN_MODE = 0;   //EPMWA S4=0 S5=0
    EPwm2Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC;  //S3=1; S2=0

    EPwm2Regs.DBFED = dbd;
    EPwm2Regs.DBRED = dbd;


/////////////////////////////////////////////////////////////////////////////////
    EPwm3Regs.TBCTL.bit.PRDLD = TB_SHADOW;  // set Shadow load
    EPwm3Regs.TBPRD = period;               // PWM frequency = 1/(2*TBPRD)
    EPwm3Regs.CMPA.half.CMPA = period / 2;   // set duty 50% initially
        // EPwm3Regs.CMPA.bit.CMPAHR = (1 << 8);   // initialize HRPWM extension
        // EPwm3Regs.CMPB.bit.CMPB = period / 2;   // set duty 50% initially
        //EPwm3Regs.CMPB.all |= 1;
    EPwm3Regs.TBPHS.all = 0;
    EPwm3Regs.TBCTR = 0;

    EPwm3Regs.TBCTL.bit.PHSEN = TB_ENABLE;
    EPwm3Regs.TBCTL.bit.SWFSYNC = 0;
    EPwm3Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;

    EPwm3Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN; // Select up-down
                                                        // count mode

    EPwm3Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm3Regs.TBCTL.bit.CLKDIV = TB_DIV1;          // TBCLK = SYSCLKOUT
    EPwm3Regs.TBCTL.bit.FREE_SOFT = 0x3;

    EPwm3Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;  // LOAD CMPA on CTR = 0
    EPwm3Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO;
    EPwm3Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
    EPwm3Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;

    EPwm3Regs.AQCTLA.bit.CAU = AQ_CLEAR;             // PWM toggle high/low
    EPwm3Regs.AQCTLA.bit.CAD = AQ_SET;

    //ASC时有用
    EPwm3Regs.AQCTLB.bit.CAU = AQ_CLEAR;           // PWM toggle high/low
    EPwm3Regs.AQCTLB.bit.CAD = AQ_SET;

    EPwm3Regs.DBCTL.bit.IN_MODE = 0;   //EPMWA S4=0 S5=0
    EPwm3Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC;  //S3=1; S2=0

    EPwm3Regs.DBFED = dbd;
    EPwm3Regs.DBRED = dbd;
}

void GATE_DRIVE_pwmOff(void)
{
    EPwm1Regs.DBCTL.bit.OUT_MODE = DB_DISABLE;
    EPwm2Regs.DBCTL.bit.OUT_MODE = DB_DISABLE;
    EPwm3Regs.DBCTL.bit.OUT_MODE = DB_DISABLE;

    EPwm1Regs.AQCSFRC.bit.CSFA = 1;
    EPwm1Regs.AQCSFRC.bit.CSFB = 1;
    EPwm2Regs.AQCSFRC.bit.CSFA = 1;
    EPwm2Regs.AQCSFRC.bit.CSFB = 1;
    EPwm3Regs.AQCSFRC.bit.CSFA = 1;
    EPwm3Regs.AQCSFRC.bit.CSFB = 1;
}

void GATE_DRIVE_pwmOn(void)
{
    EPwm1Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
    EPwm2Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
    EPwm3Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;

    EPwm1Regs.AQCSFRC.bit.CSFA = 0;
    EPwm1Regs.AQCSFRC.bit.CSFB = 0;
    EPwm2Regs.AQCSFRC.bit.CSFA = 0;
    EPwm2Regs.AQCSFRC.bit.CSFB = 0;
    EPwm3Regs.AQCSFRC.bit.CSFA = 0;
    EPwm3Regs.AQCSFRC.bit.CSFB = 0;
}

void MCU_PWM_setPWMDutyIndependent(void)
{
    EPwm1Regs.DBCTL.bit.OUT_MODE = DB_DISABLE;
    EPwm2Regs.DBCTL.bit.OUT_MODE = DB_DISABLE;
    EPwm3Regs.DBCTL.bit.OUT_MODE = DB_DISABLE;
}

void MCU_PWM_setPWMDutycomplementary(void)
{
    EPwm1Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
    EPwm2Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
    EPwm3Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
}

void PWM_UVW_SetDuty(float d1,float d2,float d3)
{
    EPwm1Regs.CMPA.half.CMPA = (Uint16)(PWM_UVW_PRD*d1);
    EPwm2Regs.CMPA.half.CMPA = (Uint16)(PWM_UVW_PRD*d2);
    EPwm3Regs.CMPA.half.CMPA = (Uint16)(PWM_UVW_PRD*d3);
}

void PWM_UVW_SetFreq(Uint16 Freq)
{
    Uint16 temp = 0;

    temp = (Uint16)(EPWM_INPUT_CLK / Freq);

    PWM_UVW_PRD = (Uint16)(temp / 2);

    EPwm1Regs.TBPRD = PWM_UVW_PRD;
    EPwm2Regs.TBPRD = PWM_UVW_PRD;
    EPwm3Regs.TBPRD = PWM_UVW_PRD;
}

/* 下桥ASC，下桥输出高 */
void PWM_UVW_SetAsc_L(void)
{
    //上桥强制输出低
    EPwm1Regs.AQCSFRC.bit.CSFA = 1;
    EPwm2Regs.AQCSFRC.bit.CSFA = 1;
    EPwm3Regs.AQCSFRC.bit.CSFA = 1;

    EPwm1Regs.AQCSFRC.bit.CSFB = 0;
    EPwm2Regs.AQCSFRC.bit.CSFB = 0;
    EPwm3Regs.AQCSFRC.bit.CSFB = 0;
}

/* 上桥ASC，上桥输出高 */
void PWM_UVW_SetAsc_H(void)
{
    EPwm1Regs.AQCSFRC.bit.CSFA = 0;
    EPwm2Regs.AQCSFRC.bit.CSFA = 0;
    EPwm3Regs.AQCSFRC.bit.CSFA = 0;

    EPwm1Regs.AQCSFRC.bit.CSFB = 1;
    EPwm2Regs.AQCSFRC.bit.CSFB = 1;
    EPwm3Regs.AQCSFRC.bit.CSFB = 1;
}

//读旋变角度中断
static void PWM1_IsrConfig(void)
{   
    EPwm1Regs.ETSEL.bit.INTSEL = ET_CTR_ZERO ;    //CTR = 0
//    EPwm1Regs.ETSEL.bit.INTEN  = 1 ;
    EPwm1Regs.ETSEL.bit.INTEN  = 0 ;
    EPwm1Regs.ETPS.bit.INTPRD  = ET_1ST;          //

    IER |= M_INT3 ;
    PieCtrlRegs.PIEIER3.bit.INTx1 = 1 ;

    EALLOW ;
    PieVectTable.EPWM1_INT = &Pwm1Isr;
    EDIS ;
}


//
static void EPWM4_Config(void)
{
    EPwm4Regs.TBPRD = EPWM4_PRD_FAN; //
    EPwm4Regs.TBPHS.half.TBPHS = 0; // Set Phase register to zero
    EPwm4Regs.TBCTL.bit.CTRMODE = TB_COUNT_UP; // Asymmetrical mode
    EPwm4Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm4Regs.TBCTL.bit.CLKDIV = TB_DIV1;
    EPwm4Regs.TBCTL.bit.PHSEN = TB_DISABLE; // Phase loading disabled
    EPwm4Regs.TBCTL.bit.PRDLD = TB_SHADOW;
    EPwm4Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_DISABLE;
//    EPwm4Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
    EPwm4Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
//    EPwm4Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO; // load on CTR=Zero
    EPwm4Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO; // load on CTR=Zero
    EPwm4Regs.AQCTLB.bit.PRD = AQ_CLEAR;
    EPwm4Regs.AQCTLB.bit.CBU = AQ_SET;
    EPwm4Regs.CMPB = 0;
}


//FOC主中断
static void EPWM6_Config(void)
{
    EPwm6Regs.TBPRD = EPWM6_PRD; // Period
    EPwm6Regs.TBPHS.half.TBPHS = 0; // Set Phase register to zero
    EPwm6Regs.TBCTR = 0;
    EPwm6Regs.TBCTL.bit.CTRMODE = TB_COUNT_UP; // Asymmetrical mode
    EPwm6Regs.TBCTL.bit.PHSEN = TB_ENABLE; // Phase loading
    EPwm6Regs.TBCTL.bit.SWFSYNC = 0;
    EPwm6Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;
    EPwm6Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm6Regs.TBCTL.bit.CLKDIV = TB_DIV1;

    EPwm6Regs.TBCTL.bit.PRDLD = TB_SHADOW;
    EPwm2Regs.TBCTL.bit.FREE_SOFT = 0x3;

//    EPwm6Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
//    EPwm6Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
//    EPwm6Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO; // load on CTR=Zero
//    EPwm6Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO; // load on CTR=Zero
//    EPwm6Regs.AQCTLB.bit.PRD = AQ_CLEAR;
//    EPwm6Regs.AQCTLB.bit.CBU = AQ_SET;
    EPwm6Regs.CMPA.half.CMPA = EPWM6_CMPA;

    EPwm6Regs.ETSEL.bit.INTSEL = ET_CTRU_CMPA ;    //CTR = CMPA
//    EPwm6Regs.ETSEL.bit.INTEN  = 1 ;
    EPwm6Regs.ETSEL.bit.INTEN  = 0 ;
    EPwm6Regs.ETPS.bit.INTPRD  = ET_1ST;          //

    IER |= M_INT3 ;
    PieCtrlRegs.PIEIER3.bit.INTx6 = 1 ;

    EALLOW ;
    PieVectTable.EPWM6_INT = &Pwm6Isr;
    EDIS ;
}

//目前没有使用CBC功能
//硬件过流时，没有设置直接关管。在FOC程序中读硬件故障标志，再关管
static void InitEPWMtz(void)
{
    EALLOW;
    EPwm3Regs.TZSEL.bit.OSHT1 = 1;
    EPwm2Regs.TZSEL.bit.OSHT2 = 1;
    EPwm1Regs.TZSEL.bit.OSHT3 = 1;


    EPwm1Regs.TZCTL.bit.TZA = TZ_NO_CHANGE;
    EPwm1Regs.TZCTL.bit.TZB = TZ_NO_CHANGE;
    EPwm2Regs.TZCTL.bit.TZA = TZ_NO_CHANGE;
    EPwm2Regs.TZCTL.bit.TZB = TZ_NO_CHANGE;
    EPwm3Regs.TZCTL.bit.TZA = TZ_NO_CHANGE;
    EPwm3Regs.TZCTL.bit.TZB = TZ_NO_CHANGE;

    //
    // Enable TZ interrupt
    //
//    EPwm1Regs.TZEINT.bit.OST = 1;
//    EPwm2Regs.TZEINT.bit.OST = 1;
//    EPwm3Regs.TZEINT.bit.OST = 1;
    EPwm1Regs.TZEINT.bit.OST = 0;
    EPwm2Regs.TZEINT.bit.OST = 0;
    EPwm3Regs.TZEINT.bit.OST = 0;

    PieCtrlRegs.PIEIER2.bit.INTx1 = 1;
    PieVectTable.EPWM1_TZINT = &epwm1_tzint_isr;

    PieCtrlRegs.PIEIER2.bit.INTx2 = 1;
    PieVectTable.EPWM2_TZINT = &epwm2_tzint_isr;

    PieCtrlRegs.PIEIER2.bit.INTx3 = 1;
    PieVectTable.EPWM3_TZINT = &epwm3_tzint_isr;

    IER |= M_INT2;

    EDIS ;

}

void enablePWMtz(void)
{
    EALLOW;
    //
    // Enable TZ interrupt
    //
    EPwm1Regs.TZEINT.bit.OST = 1;
    EPwm2Regs.TZEINT.bit.OST = 1;
    EPwm3Regs.TZEINT.bit.OST = 1;

    EDIS ;
}

void enablePWMallIsr(void)
{
    EPwm6Regs.ETSEL.bit.INTEN  = 1 ;

    EPwm1Regs.ETSEL.bit.INTEN  = 1 ;

    enablePWMtz();
}
//
// epwm2_tzint_isr -
//
__interrupt void epwm1_tzint_isr(void)
{
    //EPwm2TZIntCount++;

    FaultDiag_PhaseOverCrnt(CDD_Fault_UPhaseOverCrnt);

    //
    // Clear the flags - we will continue to take this interrupt until the
    // TZ pin goes high
    //
    EALLOW;
    EPwm1Regs.TZCLR.bit.OST = 1;
    EPwm1Regs.TZCLR.bit.INT = 1;

    EPwm1Regs.TZEINT.bit.OST = 0;
    EDIS;

    //
    // Acknowledge this interrupt to receive more interrupts from group 2
    //
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP2;
}

//
// epwm2_tzint_isr -
//
__interrupt void epwm2_tzint_isr(void)
{
    //EPwm2TZIntCount++;

    FaultDiag_PhaseOverCrnt(CDD_Fault_VPhaseOverCrnt);
    //
    // Clear the flags - we will continue to take this interrupt until the
    // TZ pin goes high
    //
    EALLOW;
    EPwm2Regs.TZCLR.bit.OST = 1;
    EPwm2Regs.TZCLR.bit.INT = 1;

    EPwm2Regs.TZEINT.bit.OST = 0;
    EDIS;

    //
    // Acknowledge this interrupt to receive more interrupts from group 2
    //
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP2;
}

//
// epwm2_tzint_isr -
//
__interrupt void epwm3_tzint_isr(void)
{
    //EPwm2TZIntCount++;

    FaultDiag_PhaseOverCrnt(CDD_Fault_WPhaseOverCrnt);

    //
    // Clear the flags - we will continue to take this interrupt until the
    // TZ pin goes high
    //
    EALLOW;
    EPwm3Regs.TZCLR.bit.OST = 1;
    EPwm3Regs.TZCLR.bit.INT = 1;

    EPwm3Regs.TZEINT.bit.OST = 0;
    EDIS;

    //
    // Acknowledge this interrupt to receive more interrupts from group 2
    //
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP2;
}

#pragma CODE_SECTION(Pwm1Isr, ".TI.ramfunc");
__interrupt void Pwm6Isr(void)
{
    GpioDataRegs.GPACLEAR.bit.GPIO18 = 1;
    // Clear INT flag for this timer
    EPwm6Regs.ETCLR.bit.INT = 1;

    GpioDataRegs.GPASET.bit.GPIO23 = 1;
    FOC_measurementHandler();
    FOC_mainHandler();
    GpioDataRegs.GPACLEAR.bit.GPIO23 = 1;

    // Acknowledge this interrupt to receive more interrupts from group 3
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;
}


#pragma CODE_SECTION(Pwm1Isr, ".TI.ramfunc");
__interrupt void Pwm1Isr(void)
{
//    EPwm1Regs.TBCTL.bit.SWFSYNC = 1;
//    GpioDataRegs.GPATOGGLE.bit.GPIO18 = 1;
//    GpioDataRegs.GPACLEAR.bit.GPIO18 = 1;

    GpioDataRegs.GPASET.bit.GPIO18 = 1;
    EPwm6Regs.TBCTR = 0;
//    GpioDataRegs.GPASET.bit.GPIO23 = 1;
    FOC_startHandler();
//    GpioDataRegs.GPACLEAR.bit.GPIO23 = 1;

    // Clear INT flag for this timer
    EPwm1Regs.ETCLR.bit.INT = 1;

    // Acknowledge this interrupt to receive more interrupts from group 3
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;
}
