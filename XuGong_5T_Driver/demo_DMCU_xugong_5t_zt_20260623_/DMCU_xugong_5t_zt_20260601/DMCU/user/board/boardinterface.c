/*
 * interface.c
 *
 *  Created on: Jul 22, 2025
 *      Author: vboxuser
 */

#include "DSP28x_Project.h"


/*********************************************************************************************************//**
 * @brief å…³é—­å…¨å±€ä¸­æ–­
 *************************************************************************************************************
 * @param  [in]       void
 * @return            void
 *************************************************************************************************************
 * @exception
 *************************************************************************************************************
 * @authors
 * @date    2019-05-13
 *************************************************************************************************************/
void SchM_disableIRQs(void)
{
//    SuspendAllInterrupts();
    DINT;
}

/*********************************************************************************************************//**
 * @brief æ‰“å¼€å…¨ä¸­æ–­
 *************************************************************************************************************
 * @param  [in]       void
 * @return            void
 *************************************************************************************************************
 * @exception
 *************************************************************************************************************
 * @authors
 * @date    2019-05-13
 *************************************************************************************************************/
void SchM_enableIRQs(void)
{
//    ResumeAllInterrupts();
    EINT ;
    ERTM ;
}


void SwsGet_AI_U_CUR(Uint16 *adcRaw)
{
    *adcRaw = AdcMirror.ADCRESULT1;
}

void SwsGet_AI_V_CUR(Uint16 *adcRaw)
{
    *adcRaw = AdcMirror.ADCRESULT2;
}

void SwsGet_AI_W_CUR(Uint16 *adcRaw)
{
    *adcRaw = AdcMirror.ADCRESULT0;
}


void SwsGet_AI_VDC_M(Uint16 *adcRaw)
{
    *adcRaw = AdcMirror.ADCRESULT10;
}

void Get_AI_MOTOR_TEMP1(Uint16 *adcRaw)
{
    *adcRaw = AdcMirror.ADCRESULT9;
}

void Get_AI_MOTOR_TEMP2(Uint16 *adcRaw)
{
    *adcRaw = AdcMirror.ADCRESULT7;
}

void Get_AI_IGBT_A_TEMP(Uint16 *adcRaw)
{
    *adcRaw = AdcMirror.ADCRESULT12;
}

void Get_AI_IGBT_B_TEMP(Uint16 *adcRaw)
{
    *adcRaw = AdcMirror.ADCRESULT6;
}

void Get_AI_IGBT_C_TEMP(Uint16 *adcRaw)
{
    *adcRaw = AdcMirror.ADCRESULT8;
}

void Get_AI_KL30(Uint16 *adcRaw)
{
    *adcRaw = AdcMirror.ADCRESULT14;
}

void Get_AI_VOLTAGE_13V(Uint16 *adcRaw)
{
    *adcRaw = AdcMirror.ADCRESULT15;
}

void Get_AI_VOLTAGE_5V(Uint16 *adcRaw)
{
    *adcRaw = AdcMirror.ADCRESULT13;
}

void Get_AI_CTLB_TEMP(Uint16 *adcRaw)
{
    *adcRaw = AdcMirror.ADCRESULT11;
}

Uint16 readKL15Signal(void)
{
    Uint16 rtn;

    rtn = GpioDataRegs.GPBDAT.bit.GPIO47;

    return rtn;
}

void powerLock(void)
{
    GpioDataRegs.GPBSET.bit.GPIO39 = 1;
}

void powerUnlock(void)
{
    GpioDataRegs.GPBCLEAR.bit.GPIO39 = 1;
}

void motorTempLowHighSwitchIO(Uint16 LowOrHigh)
{
    if (LowOrHigh == 1)
    {
        GpioDataRegs.GPBSET.bit.GPIO46 = 1;
    }
    else
    {
        GpioDataRegs.GPBCLEAR.bit.GPIO46 = 1;
    }
}

Uint16 motorTempSwitchIOstatus(void)
{
    Uint16 rtn;

    rtn = GpioDataRegs.GPBDAT.bit.GPIO46;

    return rtn;
}


/*********************************************************************************************************//**
 * @brief   Function used to enable MOSFET drivers.
 * @details Function accesses MCU peripheral directly because this operation needs to be done fast.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @authors
 * @date    2019-06-13
 ************************************************************************************************************/
void GATE_DRIVE_enable(void)//高电平使能
{
//    boolean gateLevel = FALSE;

    GpioDataRegs.GPBSET.bit.GPIO45 = 1;

    return;
}

/*********************************************************************************************************//**
 * @brief   Function used to disable MOSFET drivers.
 * @details Function accesses MCU peripheral directly because this operation needs to be done fast.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @authors
 * @date    2019-06-13
 ************************************************************************************************************/
void GATE_DRIVE_disable(void)
{
//    boolean gateLevel = TRUE;

    GpioDataRegs.GPBCLEAR.bit.GPIO45 = 1;
}

/*****************************************
 * 旋变复位引脚
 */
void writeResAd2s1210ResetPin(Uint16 level)
{
    if (level == 1)
    {
        GpioDataRegs.GPCSET.bit.GPIO79 = 1;
    }
    else
    {
        GpioDataRegs.GPCCLEAR.bit.GPIO79 = 1;

    }
}

/*****************************************
 * 旋变SAMPLE引脚
 */
void writeResAd2s1210SamplePin(Uint16 level)
{
    if (level == 1)
    {
        GpioDataRegs.GPBSET.bit.GPIO61 = 1;
    }
    else
    {
        GpioDataRegs.GPBCLEAR.bit.GPIO61 = 1;

    }
}

/*****************************************
 * 旋变模式引脚A0
 */
void writeResAd2s1210ModePinA0(Uint16 level)
{
    if (level == 1)
    {
        GpioDataRegs.GPCSET.bit.GPIO80 = 1;
    }
    else
    {
        GpioDataRegs.GPCCLEAR.bit.GPIO80 = 1;

    }
}

/*****************************************
 * 旋变模式引脚A1
 */
void writeResAd2s1210ModePinA1(Uint16 level)
{
    if (level == 1)
    {
        GpioDataRegs.GPCSET.bit.GPIO81 = 1;
    }
    else
    {
        GpioDataRegs.GPCCLEAR.bit.GPIO81 = 1;

    }
}

Uint16 readResAd2s1210LotPin(void)
{
    Uint16 rtn;

    rtn = GpioDataRegs.GPBDAT.bit.GPIO63;

    return rtn;
}


Uint16 readResAd2s1210DosPin(void)
{
    Uint16 rtn;

    rtn = GpioDataRegs.GPCDAT.bit.GPIO76;

    return rtn;
}
