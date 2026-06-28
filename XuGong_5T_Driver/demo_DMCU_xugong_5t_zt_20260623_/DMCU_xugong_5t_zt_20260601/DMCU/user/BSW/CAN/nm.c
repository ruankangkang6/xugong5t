#include "string.h"
#include "def.h"
#include "il.h"
#include "nm.h"
#include "foc.h"
/*====================CAN1 TX===================*/
NM_DRVMCU_VCU1_0xCFF0008_T tNmTxDrvMcuVcu1_0xCFF0008;
NM_DRVMCU_VCU2_0xCFF0108_T tNmTxDrvMcuVcu2_0xCFF0108;
NM_DRVMCU_VCU3_0xCFF0208_T tNmTxDrvMcuVcu3_0xCFF0208;
NM_DRVMCU_VCU4_0xCFF0308_T tNmTxDrvMcuVcu4_0xCFF0308;

NM_LiftMCU_VCU1_0xCFF0009_T tNmTxLiftMcuVcu1_0xCFF0009;
NM_LiftMCU_VCU2_0xCFF0109_T tNmTxLiftMcuVcu2_0xCFF0109;
NM_LiftMCU_VCU3_0xCFF0209_T tNmTxLiftMcuVcu3_0xCFF0209;
NM_LiftMCU_VCU4_0xCFF0309_T tNmTxLiftMcuVcu4_0xCFF0309;
NM_DRVMCU1_VCU5_0xCFF0508_T tNmTxDrvMcu1Vcu5_0xCFF0508;
/*====================CAN1 RX===================*/
NM_VCU_DRVMCU1_0xCFF08EF_T tNmRxVcuDrvMcu1_0xCFF08EF={1,0,1};
NM_VCU_DRVMCU2_0xCFF18EF_T tNmRxVcuDrvMcu2_0xCFF18EF={1,0,1};
NM_VCU_DRVMCU3_0xCFF28EF_T tNmRxVcuDrvMcu3_0xCFF28EF={1,0,1};

NM_VCU_LiftMCU1_0xCFF09EF_T tNmRxVcuLiftMcu1_0xCFF09EF={1,0,1};
NM_VCU_LiftMCU2_0xCFF19EF_T tNmRxVcuLiftMcu2_0xCFF19EF={1,0,1};
NM_VCU_LiftMCU3_0xCFF29EF_T tNmRxVcuLiftMcu3_0xCFF29EF={1,0,1};
/*====================CAN2 TX===================*/
NM_FBI_DEBUG_VALUE_0x016_T  tNmTxFbiDebugValue0x016;
NM_FBI_DRIVE_FB_0x020_T     tNmTxFbiDriveFb0x020;
NM_LTS_UD_UQ_OBS_0x022_T    tNmTxLtsUdUqAbs0x022;
NM_BFI_DRIVE_LIMIT_0x024_T  tNmTxBfiDriveLimit0x024;
NM_BFI_CROSS_CHECK_0x030_T  tNmTxBfiCrossCheck0x030;
NM_BFI_ERROR_FLAG_0x060_T   tNmTxBfiErrorFlag0x060;
NM_BFI_TEMP_1_0x0A0_T       tNmTxBfiTemp1_0x0A0;
NM_BFI_TEMP_2_0x0A4_T       tNmTxBfiTemp2_0x0A4;
NM_BFI_TEMP_3_0x0A8_T       tNmTxBfiTemp3_0x0A8;
NM_BFI_XCP_0x0E4_T          tNmTxBfiXcp0x0E4;
NM_BFI_SW_VER_0x0F4_T 		tNmTxBfiSwVer0x0F4;
NM_BFI_DEBUG_SYS_FB_0x110_T tNmTxBfiDebugSysFb0x110;
NM_BFI_DEBUG_CURRENT_0x120_T tNmTxBfiDebugCurrent0x120;
NM_BFI_VERSION_INFO_0x170_T tNmTxBfiVersionInfo0x170;
/*====================CAN2 RX===================*/
NM_PCU_BFI_DRV_CMD_0x010_T tNmRxPcuBfiDrvCmd0x010={1,0,1};
NM_PCU_BFI_DRV_ERR_0x014_T tNmRxPcuBfiDrvErr0x014={1,0,1};
NM_BFI_DEBUG_VALUE_0x015_T tNmRxBfiDebugValue0x015={1,0,1};
NM_LTS_DEBUG_VALUE_0x023_T tNmRxLtsDebugValue0x023={1,0,1};
NM_LTS_DEBUG_VALUE_0x025_T tNmRxLtsDebugValue0x025={1,0,1};
NM_LTS_DEBUG_VALUE_0x026_T tNmRxLtsDebugValue0x026={1,0,1};
NM_LTS_DEBUG_VALUE_0x027_T tNmRxLtsDebugValue0x027={1,0,1};
NM_OFFCAR_BFI_XCP_0x0E0_T  tNmRxOffcarBfiXcp0x0E0={1,0,1};
NM_DEBUG_MUX_DATA_0x0EC_T  tNmRxDebugMuxData0x0EC={1,0,1};
NM_OFFCAR_BFI_FBL_0x0F0_T  tNmRxOffcarBfiFbl0x0F0={1,0,1};
/*===============================CAN1 RX Analysis==============================*/
void NM_CanRxMessageAnalysis0xCFF08EF(uint16 *pdat)
{
	IL_VCU_DRVMCU1_0xCFF08EF_U *pmsg;
	if(pdat!=NULL)
	{
		pmsg =(IL_VCU_DRVMCU1_0xCFF08EF_U *) pdat;
		tNmRxVcuDrvMcu1_0xCFF08EF.msgMiss = 0;
		tNmRxVcuDrvMcu1_0xCFF08EF.msgNever= 0;
		tNmRxVcuDrvMcu1_0xCFF08EF.msgUpd  = 1;

		tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_Enable 	= pmsg->dat.VCU_DriveMCU_Enable;
		tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_ReqMode 	= pmsg->dat.VCU_DriveMCU_ReqMode;
		tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_Seat3s     = pmsg->dat.VCU_DriveMCU_Seat3s;
		tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_Safebelt   = pmsg->dat.VCU_DriveMCU_Safebelt;
		tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_HParkHold  = pmsg->dat.VCU_DriveMCU_HParkHold;
		tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_BrakeSignal= pmsg->dat.VCU_DriveMCU_BrakeSignal;
		tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_GearSignal = pmsg->dat.VCU_DriveMCU_GearSignal;
		tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_ReqSpd 	= (pmsg->dat.VCU_DriveMCU_ReqSpd_H<<8) + pmsg->dat.VCU_DriveMCU_ReqSpd_L -  10000;
		tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_ReqTorq 	= (pmsg->dat.VCU_DriveMCU_ReqTorq_H<<8) + pmsg->dat.VCU_DriveMCU_ReqTorq_L - 5000;
		tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_AccSignal= pmsg->dat.VCU_DriveMCU_AccSignal;
		tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_RollBackActiveTime = pmsg->dat.VCU_DriveMCU_RollBackActiveTime;
	}
	else
	{
		tNmRxVcuDrvMcu1_0xCFF08EF.msgMiss = 1;
	}
}
void NM_CanRxMessageAnalysis0xCFF18EF(uint16 *pdat)
{
	IL_VCU_DRVMCU2_0xCFF18EF_U *pmsg;
	if(pdat!=NULL)
	{
		pmsg =(IL_VCU_DRVMCU2_0xCFF18EF_U *) pdat;
		tNmRxVcuDrvMcu2_0xCFF18EF.msgMiss = 0;
		tNmRxVcuDrvMcu2_0xCFF18EF.msgNever= 0;
		tNmRxVcuDrvMcu2_0xCFF18EF.msgUpd  = 1;

		tNmRxVcuDrvMcu2_0xCFF18EF.VCU_DriveMCU_MaxSpdLimit	= (uint16)pmsg->dat.VCU_DriveMCU_MaxSpdLimit - 10000;
		tNmRxVcuDrvMcu2_0xCFF18EF.VCU_DriveMCU_MinSpdLimit	= (uint16)pmsg->dat.VCU_DriveMCU_MinSpdLimit - 10000;
		tNmRxVcuDrvMcu2_0xCFF18EF.VCU_DriveMCU_PosSpdGradient  = pmsg->dat.VCU_DriveMCU_PosSpdGradient;
	}
	else
	{
	    tNmRxVcuDrvMcu2_0xCFF18EF.msgMiss = 1;
	}
}
void NM_CanRxMessageAnalysis0xCFF28EF(uint16 *pdat)
{
    IL_VCU_DRVMCU3_0xCFF28EF_U *pmsg;
    if(pdat!=NULL)
    {
        pmsg =(IL_VCU_DRVMCU3_0xCFF28EF_U *) pdat;
        tNmRxVcuDrvMcu3_0xCFF28EF.msgMiss = 0;
        tNmRxVcuDrvMcu3_0xCFF28EF.msgNever= 0;
        tNmRxVcuDrvMcu3_0xCFF28EF.msgUpd  = 1;

        tNmRxVcuDrvMcu3_0xCFF28EF.VCU_DriveMCU_MaxTorqLimit = pmsg->dat.VCU_DriveMCU_MaxTorqLimit - 1023;
        tNmRxVcuDrvMcu3_0xCFF28EF.VCU_DriveMCU_MinTorqLimit = pmsg->dat.VCU_DriveMCU_MinTorqLimit - 1023;
        tNmRxVcuDrvMcu3_0xCFF28EF.VCU_DriveMCU_NegSpdGradient = pmsg->dat.VCU_DriveMCU_NegSpdGradient;
    }
    else
    {
        tNmRxVcuDrvMcu3_0xCFF28EF.msgMiss = 1;
    }
}
void NM_CanRxMessageAnalysis0xCFF09EF(uint16 *pdat)
{
	IL_VCU_LiftMCU1_0xCFF09EF_U *pmsg;
	if(pdat!=NULL)
	{
		pmsg =(IL_VCU_LiftMCU1_0xCFF09EF_U *) pdat;
		tNmRxVcuLiftMcu1_0xCFF09EF.msgMiss = 0;
		tNmRxVcuLiftMcu1_0xCFF09EF.msgNever= 0;
		tNmRxVcuLiftMcu1_0xCFF09EF.msgUpd  = 1;

		tNmRxVcuLiftMcu1_0xCFF09EF.VCU_LiftMCU_Enable 	= pmsg->dat.VCU_LiftMCU_Enable;
		tNmRxVcuLiftMcu1_0xCFF09EF.VCU_LiftMCU_BrakeSignal= pmsg->dat.VCU_LiftMCU_BrakeSignal;
		tNmRxVcuLiftMcu1_0xCFF09EF.VCU_LiftMCU_GearSignal = pmsg->dat.VCU_LiftMCU_GearSignal;
		tNmRxVcuLiftMcu1_0xCFF09EF.VCU_LiftMCU_ReqMode 	= pmsg->dat.VCU_LiftMCU_ReqMode;
		tNmRxVcuLiftMcu1_0xCFF09EF.VCU_LiftMCU_ReqSpd    = (pmsg->dat.VCU_LiftMCU_ReqSpd_H<<8) + pmsg->dat.VCU_LiftMCU_ReqSpd_L - 10000;
		tNmRxVcuLiftMcu1_0xCFF09EF.VCU_LiftMCU_ReqTorq   = (pmsg->dat.VCU_LiftMCU_ReqTorq_H<<8) + pmsg->dat.VCU_LiftMCU_ReqTorq_L - 5000;
	}
	else
	{
	    tNmRxVcuLiftMcu1_0xCFF09EF.msgMiss = 1;
	}
}
void NM_CanRxMessageAnalysis0xCFF19EF(uint16 *pdat)
{
    IL_VCU_LiftMCU2_0xCFF19EF_U *pmsg;
    if(pdat!=NULL)
    {
        pmsg =(IL_VCU_LiftMCU2_0xCFF19EF_U *) pdat;
        tNmRxVcuLiftMcu2_0xCFF19EF.msgMiss = 0;
        tNmRxVcuLiftMcu2_0xCFF19EF.msgNever= 0;
        tNmRxVcuLiftMcu2_0xCFF19EF.msgUpd  = 1;

        tNmRxVcuLiftMcu2_0xCFF19EF.VCU_LiftMCU_MaxSpdLimit  = (uint16)pmsg->dat.VCU_LiftMCU_MaxSpdLimit - 10000;
        tNmRxVcuLiftMcu2_0xCFF19EF.VCU_LiftMCU_MinSpdLimit  = (uint16)pmsg->dat.VCU_LiftMCU_MinSpdLimit - 10000;
        tNmRxVcuLiftMcu2_0xCFF19EF.VCU_LiftMCU_PosSpdGradient  = pmsg->dat.VCU_LiftMCU_PosSpdGradient;
    }
    else
    {
        tNmRxVcuLiftMcu2_0xCFF19EF.msgMiss = 1;
    }
}
void NM_CanRxMessageAnalysis0xCFF29EF(uint16 *pdat)
{
    IL_VCU_LiftMCU3_0xCFF29EF_U *pmsg;
    if(pdat!=NULL)
    {
        pmsg =(IL_VCU_LiftMCU3_0xCFF29EF_U *) pdat;
        tNmRxVcuLiftMcu3_0xCFF29EF.msgMiss = 0;
        tNmRxVcuLiftMcu3_0xCFF29EF.msgNever= 0;
        tNmRxVcuLiftMcu3_0xCFF29EF.msgUpd  = 1;

        tNmRxVcuLiftMcu3_0xCFF29EF.VCU_LiftMCU_MaxTorqLimit = pmsg->dat.VCU_LiftMCU_MaxTorqLimit - 1023;
        tNmRxVcuLiftMcu3_0xCFF29EF.VCU_LiftMCU_MinTorqLimit = pmsg->dat.VCU_LiftMCU_MinTorqLimit - 1023;
        tNmRxVcuLiftMcu3_0xCFF29EF.VCU_LiftMCU_NegSpdGradient = pmsg->dat.VCU_LiftMCU_NegSpdGradient;
    }
    else
    {
        tNmRxVcuLiftMcu3_0xCFF29EF.msgMiss = 1;
    }
}
/*====================CAN2 RX Analysis===================*/
void NM_CanRxMessageAnalysis0x010(uint16 *pdat)
{
    IL_PCU_BFI_DRV_CMD_0x010_U *pmsg;

	if(pdat!=NULL)
	{
		pmsg =(IL_PCU_BFI_DRV_CMD_0x010_U *) pdat;
		tNmRxPcuBfiDrvCmd0x010.msgMiss = 0;
		tNmRxPcuBfiDrvCmd0x010.msgNever  = 0;
		tNmRxPcuBfiDrvCmd0x010.msgUpd = 1;

		if(pmsg->dat1.PCU_BFI_cmd_drive_mode_MUX==FOC_driveMode_TORQUE)
		{
		    tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_drive_mode_MUX = FOC_driveMode_TORQUE;
		    tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_torque = (pmsg->dat1.PCU_BFI_cmd_torque_H<<8)+pmsg->dat1.PCU_BFI_cmd_torque_L;
			
			tNmRxPcuBfiDrvCmd0x010.PCU_BFI_discharge_inverter_REQ = pmsg->dat1.PCU_BFI_discharge_inverter_REQ;
			tNmRxPcuBfiDrvCmd0x010.PCU_LTS_angle_calibrate_REQ 	= pmsg->dat1.PCU_LTS_angle_calibrate_REQ;
			tNmRxPcuBfiDrvCmd0x010.PCU_LTS_ControlSwitch 			= pmsg->dat1.PCU_LTS_ControlSwitch;
			tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_direction_reference= pmsg->dat1.PCU_BFI_cmd_direction_reference;
			tNmRxPcuBfiDrvCmd0x010.PCU_BFI_enable_inverter_REQ 	= pmsg->dat1.PCU_BFI_enable_inverter_REQ;
			//TODO:增加弱磁模式的赋值
            tNmRxPcuBfiDrvCmd0x010.PCU_BFI_Weak_Mode_cmd  = pmsg->dat1.PCU_BFI_Weak_Mode_cmd;
		}	
		else if(pmsg->dat2.PCU_BFI_cmd_drive_mode_MUX==FOC_driveMode_SPEED)
		{
			tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_drive_mode_MUX = FOC_driveMode_SPEED;
		    tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_speed = (pmsg->dat2.PCU_BFI_cmd_speed_H<<8) + pmsg->dat2.PCU_BFI_cmd_speed_L;
			
			tNmRxPcuBfiDrvCmd0x010.PCU_BFI_discharge_inverter_REQ = pmsg->dat2.PCU_BFI_discharge_inverter_REQ;
			tNmRxPcuBfiDrvCmd0x010.PCU_LTS_angle_calibrate_REQ 	= pmsg->dat2.PCU_LTS_angle_calibrate_REQ;
			tNmRxPcuBfiDrvCmd0x010.PCU_LTS_ControlSwitch 			= pmsg->dat2.PCU_LTS_ControlSwitch;
			tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_direction_reference= pmsg->dat2.PCU_BFI_cmd_direction_reference;
			tNmRxPcuBfiDrvCmd0x010.PCU_BFI_enable_inverter_REQ 	= pmsg->dat2.PCU_BFI_enable_inverter_REQ;	
            //TODO:增加弱磁模式的赋值
            tNmRxPcuBfiDrvCmd0x010.PCU_BFI_Weak_Mode_cmd  = pmsg->dat2.PCU_BFI_Weak_Mode_cmd;
		}
		else if(pmsg->dat3.PCU_BFI_cmd_drive_mode_MUX==FOC_driveMode_CURRENT)
		{
			tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_drive_mode_MUX = FOC_driveMode_CURRENT;
		    tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_is = (pmsg->dat3.PCU_BFI_cmd_is_H<<8) + pmsg->dat3.PCU_BFI_cmd_is_L;
			tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_theta = (pmsg->dat3.PCU_BFI_cmd_theta_H<<8) + pmsg->dat3.PCU_BFI_cmd_theta_L;
			
			tNmRxPcuBfiDrvCmd0x010.PCU_BFI_discharge_inverter_REQ = pmsg->dat1.PCU_BFI_discharge_inverter_REQ;
            tNmRxPcuBfiDrvCmd0x010.PCU_LTS_angle_calibrate_REQ  = pmsg->dat1.PCU_LTS_angle_calibrate_REQ;
            tNmRxPcuBfiDrvCmd0x010.PCU_LTS_ControlSwitch            = pmsg->dat1.PCU_LTS_ControlSwitch;
            tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_direction_reference= pmsg->dat1.PCU_BFI_cmd_direction_reference;
            tNmRxPcuBfiDrvCmd0x010.PCU_BFI_enable_inverter_REQ  = pmsg->dat1.PCU_BFI_enable_inverter_REQ;
            //TODO:增加弱磁模式的赋值
            tNmRxPcuBfiDrvCmd0x010.PCU_BFI_Weak_Mode_cmd  = pmsg->dat3.PCU_BFI_Weak_Mode_cmd;
		}
		else if(pmsg->dat3.PCU_BFI_cmd_drive_mode_MUX==FOC_driveMode_AGING)
        {
            tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_drive_mode_MUX = FOC_driveMode_AGING;
            tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_is = (pmsg->dat3.PCU_BFI_cmd_is_H<<8) + pmsg->dat3.PCU_BFI_cmd_is_L;

            tNmRxPcuBfiDrvCmd0x010.PCU_BFI_discharge_inverter_REQ = pmsg->dat1.PCU_BFI_discharge_inverter_REQ;
            tNmRxPcuBfiDrvCmd0x010.PCU_LTS_angle_calibrate_REQ  = pmsg->dat1.PCU_LTS_angle_calibrate_REQ;
            tNmRxPcuBfiDrvCmd0x010.PCU_LTS_ControlSwitch            = pmsg->dat1.PCU_LTS_ControlSwitch;
            tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_direction_reference= pmsg->dat1.PCU_BFI_cmd_direction_reference;
            tNmRxPcuBfiDrvCmd0x010.PCU_BFI_enable_inverter_REQ  = pmsg->dat1.PCU_BFI_enable_inverter_REQ;
            //TODO:增加弱磁模式的赋值
            tNmRxPcuBfiDrvCmd0x010.PCU_BFI_Weak_Mode_cmd  = pmsg->dat3.PCU_BFI_Weak_Mode_cmd;
        }
		else
		{
		    tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_drive_mode_MUX = FOC_driveMode_DISABLED;
            tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_is = 0;

            tNmRxPcuBfiDrvCmd0x010.PCU_BFI_discharge_inverter_REQ = 0;
            tNmRxPcuBfiDrvCmd0x010.PCU_LTS_angle_calibrate_REQ  = 0;
            tNmRxPcuBfiDrvCmd0x010.PCU_LTS_ControlSwitch            = 0;
            tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_direction_reference= 0;
            tNmRxPcuBfiDrvCmd0x010.PCU_BFI_enable_inverter_REQ  = pmsg->dat1.PCU_BFI_enable_inverter_REQ;
            //TODO:增加弱磁模式的赋值
            tNmRxPcuBfiDrvCmd0x010.PCU_BFI_Weak_Mode_cmd  = pmsg->dat1.PCU_BFI_Weak_Mode_cmd;
		}
	}
	else
	{
		tNmRxPcuBfiDrvCmd0x010.msgMiss = 1;
	}
}
void NM_CanRxMessageAnalysis0x014(uint16 *pdat)
{
    IL_PCU_BFI_DRV_ERR_0x014_U *pmsg;
	if(pdat!=NULL)
	{
		pmsg =(IL_PCU_BFI_DRV_ERR_0x014_U *) pdat;
		tNmRxPcuBfiDrvErr0x014.msgMiss = 0;
		tNmRxPcuBfiDrvErr0x014.msgNever= 0;
		tNmRxPcuBfiDrvErr0x014.msgUpd  = 1;

		tNmRxPcuBfiDrvErr0x014.PCU_BFI_allFault_clr_REQ = pmsg->dat.PCU_BFI_allFault_clr_REQ;
	}
	else
	{
	    tNmRxPcuBfiDrvErr0x014.msgMiss = 1;
	}
}
void NM_CanRxMessageAnalysis0x015(uint16 *pdat)
{
    IL_BFI_DEBUG_VALUE_0x015_U *pmsg;
	if(pdat!=NULL)
	{
		pmsg =(IL_BFI_DEBUG_VALUE_0x015_U *) pdat;
		tNmRxBfiDebugValue0x015.msgMiss = 0;
		tNmRxBfiDebugValue0x015.msgNever= 0;
		tNmRxBfiDebugValue0x015.msgUpd  = 1;

		tNmRxBfiDebugValue0x015.DebugValue1_angleoffset = (pmsg->dat.DebugValue1_angleoffset_H<<8) + pmsg->dat.DebugValue1_angleoffset_L;
		tNmRxBfiDebugValue0x015.DebugValue2_FWLoop_Ki   = (pmsg->dat.DebugValue2_FWLoop_Ki_H<<2) + pmsg->dat.DebugValue2_FWLoop_Ki_L;
		tNmRxBfiDebugValue0x015.DebugValue3_FWLoop_Kp   = (pmsg->dat.DebugValue3_FWLoop_Kp_H<<4) + pmsg->dat.DebugValue3_FWLoop_Kp_L;
		tNmRxBfiDebugValue0x015.DebugValue4_SpdLoop_Ki  = (pmsg->dat.DebugValue4_SpdLoop_Ki_H<<6) + pmsg->dat.DebugValue4_SpdLoop_Ki_L;
		tNmRxBfiDebugValue0x015.DebugValue5_SpdLoop_Kp  = (pmsg->dat.DebugValue5_SpdLoop_Kp_H<<8) + pmsg->dat.DebugValue5_SpdLoop_Kp_L;
	}
	else
	{
	    tNmRxBfiDebugValue0x015.msgMiss = 1;
	}
}
void NM_CanRxMessageAnalysis0x023(uint16 *pdat)
{
    IL_LTS_DEBUG_VALUE_0x023_U *pmsg;
    if(pdat!=NULL)
    {
        pmsg =(IL_LTS_DEBUG_VALUE_0x023_U *) pdat;
        tNmRxLtsDebugValue0x023.msgMiss = 0;
        tNmRxLtsDebugValue0x023.msgNever= 0;
        tNmRxLtsDebugValue0x023.msgUpd  = 1;

        tNmRxLtsDebugValue0x023.LTS_param_Ki_id = (pmsg->dat.LTS_param_Ki_id_H<<12) + (pmsg->dat.LTS_param_Ki_id_M<<4) + pmsg->dat.LTS_param_Ki_id_L;
        tNmRxLtsDebugValue0x023.LTS_param_Ki_iq   = (pmsg->dat.LTS_param_Ki_iq_H<<8) + pmsg->dat.LTS_param_Ki_iq_L;
        tNmRxLtsDebugValue0x023.LTS_param_Kp_id   = (pmsg->dat.LTS_param_Kp_id_H<<6) + pmsg->dat.LTS_param_Kp_id_L;
        tNmRxLtsDebugValue0x023.LTS_param_Kp_iq  = (pmsg->dat.LTS_param_Kp_iq_H<<10) + (pmsg->dat.LTS_param_Kp_iq_M<<2) + pmsg->dat.LTS_param_Kp_iq_L;
    }
    else
    {
        tNmRxLtsDebugValue0x023.msgMiss = 1;
    }
}
void NM_CanRxMessageAnalysis0x025(uint16 *pdat)
{
    IL_LTS_DEBUG_VALUE_0x025_U *pmsg;
    if(pdat!=NULL)
    {
        pmsg =(IL_LTS_DEBUG_VALUE_0x025_U *) pdat;
        tNmRxLtsDebugValue0x025.msgMiss = 0;
        tNmRxLtsDebugValue0x025.msgNever= 0;
        tNmRxLtsDebugValue0x025.msgUpd  = 1;

        tNmRxLtsDebugValue0x025.Protect_cpu_over_temp 		= pmsg->dat.Protect_cpu_over_temp;
        tNmRxLtsDebugValue0x025.Protect_ctrl_board_over_temp  = pmsg->dat.Protect_ctrl_board_over_temp;
        tNmRxLtsDebugValue0x025.Protect_drive_board_over_temp = pmsg->dat.Protect_drive_board_over_temp;
        tNmRxLtsDebugValue0x025.Protect_motor_1_over_temp     = pmsg->dat.Protect_motor_1_over_temp;
		tNmRxLtsDebugValue0x025.Protect_swModule_over_temp    = pmsg->dat.Protect_swModule_over_temp;
    }
    else
    {
        tNmRxLtsDebugValue0x025.msgMiss = 1;
    }
}
void NM_CanRxMessageAnalysis0x026(uint16 *pdat)
{
    IL_LTS_DEBUG_VALUE_0x026_U *pmsg;
    if(pdat!=NULL)
    {
        pmsg =(IL_LTS_DEBUG_VALUE_0x026_U *) pdat;
        tNmRxLtsDebugValue0x026.msgMiss = 0;
        tNmRxLtsDebugValue0x026.msgNever= 0;
        tNmRxLtsDebugValue0x026.msgUpd  = 1;

        tNmRxLtsDebugValue0x026.LTS_param_Ld 		= (pmsg->dat.LTS_param_Ld_H<<2) + pmsg->dat.LTS_param_Ld_L;
        tNmRxLtsDebugValue0x026.LTS_param_Lq  	= (pmsg->dat.LTS_param_Lq_H<<4) + pmsg->dat.LTS_param_Lq_L;
        tNmRxLtsDebugValue0x026.LTS_param_Phi 	= (pmsg->dat.LTS_param_Phi_H<<6) + pmsg->dat.LTS_param_Phi_L;
        tNmRxLtsDebugValue0x026.LTS_param_PWM_freq= (pmsg->dat.LTS_param_PWM_freq_H<<8) + pmsg->dat.LTS_param_PWM_freq_L;
		tNmRxLtsDebugValue0x026.LTS_param_Rs    	= (pmsg->dat.LTS_param_Rs_H<<8) + pmsg->dat.LTS_param_Rs_L;
    }
    else
    {
        tNmRxLtsDebugValue0x026.msgMiss = 1;
    }
}
void NM_CanRxMessageAnalysis0x027(uint16 *pdat)
{
    IL_LTS_DEBUG_VALUE_0x027_U *pmsg;
    if(pdat!=NULL)
    {
        pmsg =(IL_LTS_DEBUG_VALUE_0x027_U *) pdat;
        tNmRxLtsDebugValue0x027.msgMiss = 0;
        tNmRxLtsDebugValue0x027.msgNever= 0;
        tNmRxLtsDebugValue0x027.msgUpd  = 1;

        tNmRxLtsDebugValue0x027.Protect_over_current_value      = (pmsg->dat.Protect_over_current_value_H<<9) + (pmsg->dat.Protect_over_current_value_M<<1) +pmsg->dat.Protect_over_current_value_L;
        tNmRxLtsDebugValue0x027.Protect_over_voltage_value      = (pmsg->dat.Protect_over_voltage_value_H<<6) + pmsg->dat.Protect_over_voltage_value_L;
        tNmRxLtsDebugValue0x027.Protect_under_voltage_value     = (pmsg->dat.Protect_under_voltage_value_H<<3) + pmsg->dat.Protect_under_voltage_value_L;
    }
    else
    {
        tNmRxLtsDebugValue0x027.msgMiss = 1;
    }
}
void NM_CanRxMessageAnalysis0x0E0(uint16 *pdat)
{
    IL_OFFCAR_BFI_XCP_0x0E0_U *pmsg;
    if(pdat!=NULL)
    {
        pmsg =(IL_OFFCAR_BFI_XCP_0x0E0_U *) pdat;
        tNmRxOffcarBfiXcp0x0E0.msgMiss = 0;
        tNmRxOffcarBfiXcp0x0E0.msgNever= 0;
        tNmRxOffcarBfiXcp0x0E0.msgUpd  = 1;

        tNmRxOffcarBfiXcp0x0E0.OFFCAR_BFI_XCP_tx_Byte0      = pmsg->dat.OFFCAR_BFI_XCP_tx_Byte0;
        tNmRxOffcarBfiXcp0x0E0.OFFCAR_BFI_XCP_tx_Byte1      = pmsg->dat.OFFCAR_BFI_XCP_tx_Byte1;
        tNmRxOffcarBfiXcp0x0E0.OFFCAR_BFI_XCP_tx_Byte2      = pmsg->dat.OFFCAR_BFI_XCP_tx_Byte2;
        tNmRxOffcarBfiXcp0x0E0.OFFCAR_BFI_XCP_tx_Byte3      = pmsg->dat.OFFCAR_BFI_XCP_tx_Byte3;
        tNmRxOffcarBfiXcp0x0E0.OFFCAR_BFI_XCP_tx_Byte4      = pmsg->dat.OFFCAR_BFI_XCP_tx_Byte4;
        tNmRxOffcarBfiXcp0x0E0.OFFCAR_BFI_XCP_tx_Byte5      = pmsg->dat.OFFCAR_BFI_XCP_tx_Byte5;
        tNmRxOffcarBfiXcp0x0E0.OFFCAR_BFI_XCP_tx_Byte6      = pmsg->dat.OFFCAR_BFI_XCP_tx_Byte6;
        tNmRxOffcarBfiXcp0x0E0.OFFCAR_BFI_XCP_tx_Byte7      = pmsg->dat.OFFCAR_BFI_XCP_tx_Byte7;
    }
    else
    {
        tNmRxOffcarBfiXcp0x0E0.msgMiss = 1;
    }
}

void NM_CanRxMessageAnalysis0x0EC(uint16 *pdat)
{
    IL_DEBUG_MUX_DATA_0x0EC_U *pmsg;
    if(pdat!=NULL)
    {
        pmsg =(IL_DEBUG_MUX_DATA_0x0EC_U *) pdat;
        tNmRxDebugMuxData0x0EC.msgMiss = 0;
        tNmRxDebugMuxData0x0EC.msgNever= 0;
        tNmRxDebugMuxData0x0EC.msgUpd  = 1;

        tNmRxDebugMuxData0x0EC.DebugMuxData1	= (pmsg->dat.DebugMuxData1_H<<8) + pmsg->dat.DebugMuxData1_L;
        tNmRxDebugMuxData0x0EC.DebugMuxData2    = (pmsg->dat.DebugMuxData2_H<<8) + pmsg->dat.DebugMuxData2_L;
        tNmRxDebugMuxData0x0EC.DebugMuxData3    = (pmsg->dat.DebugMuxData3_H<<8) + pmsg->dat.DebugMuxData3_L;
        tNmRxDebugMuxData0x0EC.DebugMuxData4    = (pmsg->dat.DebugMuxData4_H<<8) + pmsg->dat.DebugMuxData4_L;
    }
    else
    {
        tNmRxDebugMuxData0x0EC.msgMiss = 1;
    }
}
void NM_CanRxMessageAnalysis0x0F0(uint16 *pdat)
{
    IL_OFFCAR_BFI_FBL_0x0F0_U *pmsg;
    if(pdat!=NULL)
    {
        pmsg =(IL_OFFCAR_BFI_FBL_0x0F0_U *) pdat;
        tNmRxOffcarBfiFbl0x0F0.msgMiss = 0;
        tNmRxOffcarBfiFbl0x0F0.msgNever= 0;
        tNmRxOffcarBfiFbl0x0F0.msgUpd  = 1;

        tNmRxOffcarBfiFbl0x0F0.OFFCAR_BFI_booload_tx_Byte0 = pmsg->dat.OFFCAR_BFI_booload_tx_Byte0;
        tNmRxOffcarBfiFbl0x0F0.OFFCAR_BFI_booload_tx_Byte1 = pmsg->dat.OFFCAR_BFI_booload_tx_Byte1;
        tNmRxOffcarBfiFbl0x0F0.OFFCAR_BFI_booload_tx_Byte2 = pmsg->dat.OFFCAR_BFI_booload_tx_Byte2;
        tNmRxOffcarBfiFbl0x0F0.OFFCAR_BFI_booload_tx_Byte3 = pmsg->dat.OFFCAR_BFI_booload_tx_Byte3;
        tNmRxOffcarBfiFbl0x0F0.OFFCAR_BFI_booload_tx_Byte4 = pmsg->dat.OFFCAR_BFI_booload_tx_Byte4;
        tNmRxOffcarBfiFbl0x0F0.OFFCAR_BFI_booload_tx_Byte5 = pmsg->dat.OFFCAR_BFI_booload_tx_Byte5;
        tNmRxOffcarBfiFbl0x0F0.OFFCAR_BFI_booload_tx_Byte6 = pmsg->dat.OFFCAR_BFI_booload_tx_Byte6;
        tNmRxOffcarBfiFbl0x0F0.OFFCAR_BFI_booload_tx_Byte7 = pmsg->dat.OFFCAR_BFI_booload_tx_Byte7;
    }
    else
    {
        tNmRxOffcarBfiFbl0x0F0.msgMiss = 1;
    }
}
void NM_InitSendData(void)
{
    memset(&tNmTxDrvMcuVcu1_0xCFF0008,0,sizeof(tNmTxDrvMcuVcu1_0xCFF0008));
	memset(&tNmTxDrvMcuVcu2_0xCFF0108,0,sizeof(tNmTxDrvMcuVcu2_0xCFF0108));
	memset(&tNmTxDrvMcuVcu3_0xCFF0208,0,sizeof(tNmTxDrvMcuVcu3_0xCFF0208));
	memset(&tNmTxDrvMcuVcu4_0xCFF0308,0,sizeof(tNmTxDrvMcuVcu4_0xCFF0308));
    memset(&tNmTxLiftMcuVcu1_0xCFF0009,0,sizeof(tNmTxLiftMcuVcu1_0xCFF0009));
	memset(&tNmTxLiftMcuVcu2_0xCFF0109,0,sizeof(tNmTxLiftMcuVcu2_0xCFF0109));
	memset(&tNmTxLiftMcuVcu3_0xCFF0209,0,sizeof(tNmTxLiftMcuVcu3_0xCFF0209));
	memset(&tNmTxLiftMcuVcu4_0xCFF0309,0,sizeof(tNmTxLiftMcuVcu4_0xCFF0309));	

    memset(&tNmTxFbiDebugValue0x016,0,sizeof(tNmTxFbiDebugValue0x016));
    memset(&tNmTxFbiDriveFb0x020,0,sizeof(tNmTxFbiDriveFb0x020));
    memset(&tNmTxLtsUdUqAbs0x022,0,sizeof(tNmTxLtsUdUqAbs0x022));
    memset(&tNmTxBfiDriveLimit0x024,0,sizeof(tNmTxBfiDriveLimit0x024));
    memset(&tNmTxBfiCrossCheck0x030,0,sizeof(tNmTxBfiCrossCheck0x030));
    memset(&tNmTxBfiErrorFlag0x060,0,sizeof(tNmTxBfiErrorFlag0x060));
    memset(&tNmTxBfiTemp1_0x0A0,0,sizeof(tNmTxBfiTemp1_0x0A0));
    memset(&tNmTxBfiTemp2_0x0A4,0,sizeof(tNmTxBfiTemp2_0x0A4));
    memset(&tNmTxBfiTemp3_0x0A8,0,sizeof(tNmTxBfiTemp3_0x0A8));
    memset(&tNmTxBfiXcp0x0E4,0,sizeof(tNmTxBfiXcp0x0E4));
    memset(&tNmTxBfiDebugSysFb0x110,0,sizeof(tNmTxBfiDebugSysFb0x110));
    memset(&tNmTxBfiDebugCurrent0x120,0,sizeof(tNmTxBfiDebugCurrent0x120));
    memset(&tNmTxBfiVersionInfo0x170,0,sizeof(tNmTxBfiVersionInfo0x170));

}
