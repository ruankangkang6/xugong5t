#include <string.h>
#include "def.h"
#include "NVM_CFG.h"
#include "NVM.h"
#include "i2c.h"
#include "nm.h"

uint32 NvmBuff[((sizeof(NVM_DAT_T)+1)>>1)];
NVM_DAT_T tNvmDat;
MOTOR_PARA_T *ptMotPara;
uint16 WritePatrol = 0;
uint16 ReadPatrol = 0;
uint8 NVM_parameter_ERR = 0;

// Motor parameter limits configuration table (index corresponds to MOTOR_PARA_IDX_E enum)
const MOTOR_PARA_LIMIT_T MOTOR_PARA_LIMITS[MOTOR_PARA_MAX_NUM] = 
{
    // 0: EE_angleOffset (uint32, range 0-4095)
    {336.0f,       0.0f,    4095.0f},
    // 1: EE_spd_upLimit
    {8000.0f,       0.0f,    8500.0f},
    // 2: EE_spd_underLimit
    {-8000.0f,      -8500.0f,   0.0f},
    // 3: EE_trq_upLimit
    {250.0f,        0.0f,     300.0f},
    // 4: EE_trq_underLimit
    {-250.0f,       -300.0f,    0.0f},
    // 5: EE_lowSpd_spdCmdFltCoff
    {0.997f,        0.0f,       1.0f},
    // 6: EE_highSpd_spdCmdFltCoff
    {0.9f,          0.0f,       1.0f},
    // 7: EE_brake_spdCmdFltCoff
    {0.9f,          0.0f,       1.0f},
    // 8: EE_KpKiLowSpdTh
    {120.0f,        0.0f,       10000.0f},
    // 9: EE_KpKiHiSpdTh
    {1200.0f,       0.0f,       10000.0f},
    // 10: EE_KpLowSpd
    {0.3f,          0.0f,       1.0f},
    // 11: EE_KiLowSpd
    {0.00043f,      0.0f,       0.005f},
    // 12: EE_KpHiSpd
    {0.26f,         0.0f,       1.0f},
    // 13: EE_KiHiSpd
    {0.00033f,      0.0f,       0.005f},
    // 14: EE_SlopeHoldTime
    {4.0f,          0.0f,       10.0f},
    // 15: EE_SlopeHoldTrq
    {15.0f,         -200.0f,    200.0f},
    // 16: EE_SlopeExitTime
    {2.0f,          0.0f,       10.0f},
    // 17: EE_SlopeExitTrq
    {2.0f,          -200.0f,    200.0f},
    // 18: EE_HandBrakeClearTrqTime
    {1.0f,          0.0f,       10.0f},
    // 19: EE_Kf
    {0.5f,          0.0f,       1.0f}
};
void NVM_RestoreMotorParameter(void)
{
// Default parameters (read from MOTOR_PARA_LIMITS configuration table)
        ptMotPara->angleOffset = (uint32)MOTOR_PARA_LIMITS[MOTOR_PARA_ANGLE_OFFSET].defaultVal;
        ptMotPara->spdUpLimit = MOTOR_PARA_LIMITS[MOTOR_PARA_SPD_UP_LIMIT].defaultVal;
        ptMotPara->spdUnderLimit = MOTOR_PARA_LIMITS[MOTOR_PARA_SPD_UNDER_LIMIT].defaultVal;
        ptMotPara->trqUpLimit = MOTOR_PARA_LIMITS[MOTOR_PARA_TRQ_UP_LIMIT].defaultVal;
        ptMotPara->trqUnderLimit = MOTOR_PARA_LIMITS[MOTOR_PARA_TRQ_UNDER_LIMIT].defaultVal;
        ptMotPara->loSpdCmdFltCoff = MOTOR_PARA_LIMITS[MOTOR_PARA_LO_SPD_CMD_FLT_COFF].defaultVal;
        ptMotPara->hiSpdCmdFltCoff = MOTOR_PARA_LIMITS[MOTOR_PARA_HI_SPD_CMD_FLT_COFF].defaultVal;
        ptMotPara->brakeSpdCmdFltCoff = MOTOR_PARA_LIMITS[MOTOR_PARA_BRAKE_SPD_CMD_FLT_COFF].defaultVal;
        ptMotPara->kpKiLoSpdTh = MOTOR_PARA_LIMITS[MOTOR_PARA_KP_KI_LO_SPD_TH].defaultVal;
        ptMotPara->kpKiHiSpdTh = MOTOR_PARA_LIMITS[MOTOR_PARA_KP_KI_HI_SPD_TH].defaultVal;
        ptMotPara->kpLoSpd = MOTOR_PARA_LIMITS[MOTOR_PARA_KP_LO_SPD].defaultVal;
        ptMotPara->KiLoSpd = MOTOR_PARA_LIMITS[MOTOR_PARA_KI_LO_SPD].defaultVal;
        ptMotPara->kpHiSpd = MOTOR_PARA_LIMITS[MOTOR_PARA_KP_HI_SPD].defaultVal;
        ptMotPara->kiHiSpd = MOTOR_PARA_LIMITS[MOTOR_PARA_KI_HI_SPD].defaultVal;
        ptMotPara->slopeHoldTime = MOTOR_PARA_LIMITS[MOTOR_PARA_SLOPE_HOLD_TIME].defaultVal;
        ptMotPara->slopeHoldTrq = MOTOR_PARA_LIMITS[MOTOR_PARA_SLOPE_HOLD_TRQ].defaultVal;
        ptMotPara->slopeExitTime = MOTOR_PARA_LIMITS[MOTOR_PARA_SLOPE_EXIT_TIME].defaultVal;
        ptMotPara->slopeExitTrq = MOTOR_PARA_LIMITS[MOTOR_PARA_SLOPE_EXIT_TRQ].defaultVal;
        ptMotPara->handBrakeClearTrqTime = MOTOR_PARA_LIMITS[MOTOR_PARA_HAND_BRAKE_CLEAR_TRQ_TIME].defaultVal;
        ptMotPara->kf = MOTOR_PARA_LIMITS[MOTOR_PARA_KF].defaultVal;
}
void NVM_RestoreDefault(void)
{
    if((tNvmDat.trapFlgA!=NVM_TRAP_FALG_A)&&
       (tNvmDat.trapFlgB!=NVM_TRAP_FALG_B)&&
       (tNvmDat.trapFlgC!=NVM_TRAP_FALG_C)&&
       (tNvmDat.trapFlgD!=NVM_TRAP_FALG_D))
    {
        tNvmDat.trapFlgA = NVM_TRAP_FALG_A;
        tNvmDat.trapFlgB = NVM_TRAP_FALG_B;
        tNvmDat.trapFlgC = NVM_TRAP_FALG_C;
        tNvmDat.trapFlgD = NVM_TRAP_FALG_D;
		NVM_RestoreMotorParameter();
    }
	else
	{
		NVM_ValidateMotorPara();  // Validate parameter range
	}
    tNvmDat.softVer  = ((Uint32)PLATFORM_CODE<<24)+((Uint32)VERSION_TYPE<<16)+((Uint32)PUBLISH_VER<<8)+((Uint32)DEBUG_VER);
}
void NVM_WriteData(void)
{
    static Uint16 err_cnt=0;
	uint16 n=0;
	uint32 *psrc,*pdes;

	psrc = (uint32 *)&tNvmDat;
	pdes = (uint32 *)&NvmBuff;

	while(n<64)
	{
		if(psrc[WritePatrol]!=pdes[WritePatrol])
		{
		    if(I2C_WriteWordData(WritePatrol,&psrc[WritePatrol])==I2C_SUCCESS)
            {
		        pdes[WritePatrol] = psrc[WritePatrol];
		        err_cnt = 0;
            }
		    else
		    {
                err_cnt++;
		    }
			break;
		}
		WritePatrol++;
		if(WritePatrol >= (sizeof(NvmBuff)>>1))
		{
			WritePatrol = 0;
		}
		n++;
	}
	if(n==64)
	{
		if(I2C_ReadWordData(ReadPatrol,&pdes[ReadPatrol])==I2C_SUCCESS)
        {
            err_cnt = 0;
        }
		else
		{
			err_cnt++;
		}
		ReadPatrol++;
		if(ReadPatrol >= (sizeof(NvmBuff)>>1))
		{
			ReadPatrol = 0;
		}
	}
	 if(err_cnt>=5)
    {
        I2C_Init();
    }
}

void NVM_ReadData(void)
{
	uint16 i,nvm_size;
	uint32 *psrc,*pdes;

	nvm_size = sizeof(NvmBuff)>>1;
	psrc = (uint32 *)&tNvmDat;
	pdes = (uint32 *)&NvmBuff;
	for(i=0;i<nvm_size;i++)
	{
	    I2C_ReadWordData(i,&psrc[i]);
		pdes[i] = psrc[i];

	}
}
void NVM_ColdInit(void)
{
    I2C_Init();
	NVM_ReadData();
	ptMotPara = (MOTOR_PARA_T *)&NVM_MOT_PARA;
	NVM_RestoreDefault();
	
}
void NVM_ValidateMotorPara(void)
{
    float32 *pPara = (float32 *)ptMotPara;
    uint32 *pParaU32 = (uint32 *)ptMotPara;
    uint16 i;
    // 0: angleOffset (uint32 type, special handling)
    if(pParaU32[0] < (uint32)MOTOR_PARA_LIMITS[MOTOR_PARA_ANGLE_OFFSET].minVal || 
       pParaU32[0] > (uint32)MOTOR_PARA_LIMITS[MOTOR_PARA_ANGLE_OFFSET].maxVal)
    {
        pParaU32[0] = (uint32)MOTOR_PARA_LIMITS[MOTOR_PARA_ANGLE_OFFSET].defaultVal;
        NVM_parameter_ERR = 1;
    }
    
    // 1-19: float32 type parameters
    for( i = 1; i < MOTOR_PARA_MAX_NUM; i++)
    {
        if(pPara[i] < MOTOR_PARA_LIMITS[i].minVal || 
           pPara[i] > MOTOR_PARA_LIMITS[i].maxVal)
        {
            pPara[i] = MOTOR_PARA_LIMITS[i].defaultVal;
            NVM_parameter_ERR = 1;
        }
    }
}

void NVM_MainTask(void)
{
	NVM_WriteData();
}

uint8 Get_NVM_parameter_St(void)
{
    return NVM_parameter_ERR;
}
