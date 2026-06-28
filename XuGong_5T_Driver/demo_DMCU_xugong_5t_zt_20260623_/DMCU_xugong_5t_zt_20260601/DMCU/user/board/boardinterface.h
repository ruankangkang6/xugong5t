/*
 * interface.h
 *
 *  Created on: Jul 22, 2025
 *      Author: vboxuser
 */

#ifndef USER_BOARDINIT_BOARDINTERFACE_H_
#define USER_BOARDINIT_BOARDINTERFACE_H_

#include "DSP28x_Project.h"
#include "mcuinit.h"

#include "bsp_res_ad2s1210.h"
#include "cfg_bsp_res.h"
#include "CDD_FaultDiag.h"

extern void SchM_disableIRQs(void);
extern void SchM_enableIRQs(void);


extern void SwsGet_AI_U_CUR(Uint16 *adcRaw);
extern void SwsGet_AI_V_CUR(Uint16 *adcRaw);
extern void SwsGet_AI_W_CUR(Uint16 *adcRaw);
extern void SwsGet_AI_VDC_M(Uint16 *adcRaw);
extern void Get_AI_MOTOR_TEMP1(Uint16 *adcRaw);
extern void Get_AI_MOTOR_TEMP2(Uint16 *adcRaw);
extern void Get_AI_IGBT_A_TEMP(Uint16 *adcRaw);
extern void Get_AI_IGBT_B_TEMP(Uint16 *adcRaw);
extern void Get_AI_IGBT_C_TEMP(Uint16 *adcRaw);
extern void Get_AI_KL30(Uint16 *adcRaw);
extern void Get_AI_VOLTAGE_13V(Uint16 *adcRaw);
extern void Get_AI_VOLTAGE_5V(Uint16 *adcRaw);
extern void Get_AI_CTLB_TEMP(Uint16 *adcRaw);

extern Uint16 readKL15Signal(void);
extern void powerLock(void);
extern void powerUnlock(void);
extern void motorTempLowHighSwitchIO(Uint16 LowOrHigh);
extern Uint16 motorTempSwitchIOstatus(void);

extern Uint32 getTimerCounter(void);

//driver
extern void GATE_DRIVE_enable(void);
extern void GATE_DRIVE_disable(void);

//PWM
extern void PWM_UVW_SetDuty(float d1,float d2,float d3);
extern void PWM_UVW_SetFreq(Uint16 Freq);
extern void GATE_DRIVE_pwmOff(void);
extern void GATE_DRIVE_pwmOn(void);
extern void PWM_UVW_SetAsc_L(void);
extern void PWM_UVW_SetAsc_H(void);
extern void MCU_PWM_setPWMDutyIndependent(void);
extern void enablePWMtz(void);
extern void enablePWMallIsr(void);

//////SPI
extern Uint16 spiWriteOneByte(Uint16 data);
extern Uint16 spiReadOneByte(Uint16 data);
extern void spiReadPositionOrSpdReg(Uint16 *data);
extern void spiGetPositionOrSpdReg(Uint16 *data);
///////////////AD2S1210
extern void writeResAd2s1210ResetPin(Uint16 level);
extern void writeResAd2s1210SamplePin(Uint16 level);
extern void writeResAd2s1210ModePinA0(Uint16 level);
extern void writeResAd2s1210ModePinA1(Uint16 level);
extern Uint16 readResAd2s1210LotPin(void);
extern Uint16 readResAd2s1210DosPin(void);

extern void BSP_RES_AD2S1210_init(BSP_RES_AD2S1210_device_S *resolver,
                            BSP_RES_AD2S1210_config_S *inConfig,
                            BSP_RES_AD2S1210_err_E *outErr);

#endif /* USER_BOARDINIT_BOARDINTERFACE_H_ */
