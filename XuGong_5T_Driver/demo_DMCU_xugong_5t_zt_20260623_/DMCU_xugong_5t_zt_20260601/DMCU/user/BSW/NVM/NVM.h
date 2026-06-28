#ifndef __NVM_H__
#define __NVM_H__

typedef struct
{
    uint32  angleOffset;
    float32 spdUpLimit;
    float32 spdUnderLimit;
    float32 trqUpLimit;
    float32 trqUnderLimit;
    float32 loSpdCmdFltCoff;
    float32 hiSpdCmdFltCoff;
    float32 brakeSpdCmdFltCoff ;
    float32 kpKiLoSpdTh;
    float32 kpKiHiSpdTh;
    float32 kpLoSpd;
    float32 KiLoSpd;
    float32 kpHiSpd;
    float32 kiHiSpd;
    float32 slopeHoldTime;
    float32 slopeHoldTrq;
    float32 slopeExitTime;
    float32 slopeExitTrq;
    float32 handBrakeClearTrqTime;
    float32 kf;
}MOTOR_PARA_T;
extern MOTOR_PARA_T *ptMotPara;
#define NVM_PARA_NUM    100
typedef struct
{
    uint32  trapFlgA;
	uint32	softVer;
	uint32	resRoom[13];
	uint32  trapFlgB;
	uint32  motPara[NVM_PARA_NUM];
	uint32  trapFlgC;
	uint32  powerHour[10];
	uint32  workHour[10];
	uint32  trapFlgD;
}NVM_DAT_T;
extern NVM_DAT_T tNvmDat;

#define NVM_SOFT_VER		tNvmDat.softVer
#define NVM_MOT_PARA		tNvmDat.motPara
#define NVM_POWER_HOUR		tNvmDat.powerHour
#define NVM_WORK_HOUR		tNvmDat.workHour


extern void NVM_RestoreMotorParameter(void);
extern void NVM_ResetAppVersion(void);
extern void NVM_ColdInit(void);
extern void NVM_MainTask(void);
extern void NVM_InitTask(void);
extern void NVM_ValidateMotorPara(void);
extern uint8 Get_NVM_parameter_St(void);
#endif
