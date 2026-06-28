/*
 * adc.c
 *
 *  Created on: 2025Äê6ÔÂ5ÈÕ
 *      Author: zuoan
 */

#include "DSP28x_Project.h"
#include "Data_Types.h"

Uint16 ADC_isInitialised = FALSE;

void initADC(void);
void initEPWM(void);
void initADCSOC(void);

void ConfigADC(void)
{
    initADC();

    initADCSOC();

    initEPWM();

    ADC_isInitialised = TRUE;
}


void initADC(void)
{
    AdcRegs.ADCTRL1.bit.RESET = 1;

    InitAdc();

    //--- Select the ADC reference
//    AdcRegs.ADCREFSEL.bit.REF_SEL = 0x0;
    AdcRegs.ADCREFSEL.bit.REF_SEL = 0x1;//External reference, 2.048 V on ADCREFIN

    //ADC CLK=   HSPCLK/4 = 18.75MHz ,HSPCLK=75MHz
    AdcRegs.ADCTRL1.bit.CPS = 0;
    AdcRegs.ADCTRL3.bit.ADCCLKPS = 2;

    AdcRegs.ADCTRL3.bit.ADCBGRFDN = 3;
    AdcRegs.ADCTRL3.bit.ADCPWDN = 1;

    AdcRegs.ADCTRL3.bit.SMODE_SEL = 1;
}

//
// initEPWM - Function to configure ePWM1 to generate the SOC.
//
void initEPWM(void)
{
    EALLOW;

    EPwm1Regs.ETSEL.bit.SOCAEN = 1;             // Enable SOCA
    EPwm1Regs.ETSEL.bit.SOCASEL = ET_CTR_ZERO;//Enable CNT_zero event for SOCA
    EPwm1Regs.ETPS.bit.SOCAPRD = ET_1ST;        // Generate SOCA on the 1st event
    EPwm1Regs.ETCLR.bit.SOCA = 1;               // Clear SOCA flag

    EDIS;
}

//
// initADCSOC - Function to configure ADCA's SOC0 to be triggered by ePWM1.
//
void initADCSOC(void)
{
    //
    // Select the channels to convert and the end of conversion flag
    //
    EALLOW;

    AdcRegs.ADCTRL1.bit.SEQ_CASC = 1;   //0=dual sequencer, 1=cascaded sequencer
    AdcRegs.ADCTRL1.bit.SEQ_OVRD = 0;
    AdcRegs.ADCTRL1.bit.CONT_RUN = 0;   //0=start/stop mode, 1=continuous run
    AdcRegs.ADCTRL1.bit.ACQ_PS = 15;



    AdcRegs.ADCTRL2.all = 0x4100;
    // bit15,   0,  ePWM_SOCB_SEQ, 0=no action
    // bit14,   1,  RST_SEQ1, 0=no action,1=Reset SEQ1 to CONV00
    // bit13,   0,  SOC_SEQ1, 0=clear any pending SOCs, 1=software trigger
    // bit12,   0,  reserved
    // bit11,   0,  INT_ENA_SEQ1, 0=disable  1=enable interrupt
    // bit10,   0,  INT_MOD_SEQ1, 0=int on every SEQ1 conv, 1=int on every other SEQ1 conv
    // bit9,    0,  reserved
    // bit8,    1,  ePWM_SOCA_SEQ1, 1=SEQ1 start from ePWM_SOCA trigger
    // bit7,    0,  EXT_SOC_SEQ1, 1=SEQ1 start from ADCSOC pin
    // bit6,    0,  RST_SEQ2, 0=no action
    // bit5,    0,  SOC_SEQ2, no effect in cascaded mode
    // bit4,    0,  reserved
    // bit3,    0,  INT_ENA_SEQ2, 0=int disabled
    // bit2,    0,  INT_MOD_SEQ2, 0=int on every other SEQ2 conv
    // bit1,    0,  reserved
    // bit0,    0,  ePWM_SOCB_SEQ2, 0=no action

    //--- for SVPWM data acquisition simultaneously in cascaded mode
    AdcRegs.ADCMAXCONV.all = 0x0007;        // 8 double's conversions

    AdcRegs.ADCCHSELSEQ1.bit.CONV00 = 0x0;  // Convert Channel ADCINA/B0
    AdcRegs.ADCCHSELSEQ1.bit.CONV01 = 0x1;  // Convert Channel ADCINA/B1
    AdcRegs.ADCCHSELSEQ1.bit.CONV02 = 0x2;  // Convert Channel ADCINA/B2
    AdcRegs.ADCCHSELSEQ1.bit.CONV03 = 0x3;  // Convert Channel ADCINA/B3
    AdcRegs.ADCCHSELSEQ2.bit.CONV04 = 0x4;  // Convert Channel ADCINA/B4
    AdcRegs.ADCCHSELSEQ2.bit.CONV05 = 0x5;  // Convert Channel ADCINA/B5
    AdcRegs.ADCCHSELSEQ2.bit.CONV06 = 0x6;  // Convert Channel ADCINA/B6
    AdcRegs.ADCCHSELSEQ2.bit.CONV07 = 0x7;  // Convert Channel ADCINA/B7


    EDIS;
}
