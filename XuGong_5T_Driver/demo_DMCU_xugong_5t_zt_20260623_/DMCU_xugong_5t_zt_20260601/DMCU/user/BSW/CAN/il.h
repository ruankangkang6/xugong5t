#ifndef __IL_H__
#define __IL_H__
#include "def.h"

typedef struct
{
	uint8 msgUpd;
	uint16 msgCnt;
}MSG_RX_STATE_T;

typedef struct
{
	uint32 msgID;
	uint16 maxTi;
	uint16  *pmsg;
	void   (*msgFun)(uint16 *pmsg);

}MSG_RX_LIST_T;

typedef struct
{
	uint32 msgID;
	uint16 sndTi;
	uint16 *pmsg;
	void   (*msgFun)(void);
	uint8  *pmsgUpd;
}MSG_TX_LIST_T;

/*=====================CAN 1 Rx Message====================*/
typedef struct
{
	uint16 VCU_DriveMCU_Enable:1;
	uint16 VCU_DriveMCU_ReqMode:4;
	uint16 VCU_DriveMCU_Seat3s:1;
	uint16 VCU_DriveMCU_Safebelt:1;
	uint16 VCU_DriveMCU_HParkHold:1;
	uint16 VCU_DriveMCU_ReqTorq_L:8;
	uint16 VCU_DriveMCU_ReqTorq_H:8;
	uint16 VCU_DriveMCU_ReqSpd_L:8;
	uint16 VCU_DriveMCU_ReqSpd_H:8;
	uint16 VCU_DriveMCU_AccSignal:4;
	uint16 VCU_DriveMCU_BrakeSignal:4;
	uint16 VCU_DriveMCU_GearSignal:8;
	uint16 VCU_DriveMCU_RollBackActiveTime:4;
	uint16 DriveCounter_L3:4;	
}IL_VCU_DRVMCU1_0xCFF08EF_T;
typedef union
{
	uint16 byte[4];
	IL_VCU_DRVMCU1_0xCFF08EF_T dat;	
}IL_VCU_DRVMCU1_0xCFF08EF_U;
extern IL_VCU_DRVMCU1_0xCFF08EF_U uIlRxVcuDRVMCU1_0xCFF08EF;
typedef struct
{
	uint16 VCU_DriveMCU_MaxSpdLimit;
	uint16 VCU_DriveMCU_MinSpdLimit;
	uint16 VCU_DriveMCU_PosSpdGradient;
	uint16 unused6:8;
	uint16 unused7:4;
	uint16 LifeCounter_L4:4;
}IL_VCU_LiftMCU0xCFF18EF_T;
typedef union
{
	uint16 byte[4];
	IL_VCU_LiftMCU0xCFF18EF_T dat;	
}IL_VCU_DRVMCU2_0xCFF18EF_U;
extern IL_VCU_DRVMCU2_0xCFF18EF_U uIlRxVcuDrvMCU2_0xCFF18EF;
typedef struct
{
    uint16 VCU_DriveMCU_MaxTorqLimit;
    uint16 VCU_DriveMCU_MinTorqLimit;
    uint16 VCU_DriveMCU_NegSpdGradient;
    uint16 unused6:8;
    uint16 unused7:4;
    uint16 LifeCounter_L5:4;
}IL_VCU_DRVMCU3_0xCFF28EF_T;
typedef union
{
    uint16 byte[4];
    IL_VCU_DRVMCU3_0xCFF28EF_T dat;
}IL_VCU_DRVMCU3_0xCFF28EF_U;
extern IL_VCU_DRVMCU3_0xCFF28EF_U uIlRxVcuDrvMcu3_0xCFF28EF;

typedef struct
{
	uint16 VCU_LiftMCU_Enable:1;
	uint16 VCU_LiftMCU_ReqMode:4;
	uint16 unused0_5:3;	
	uint16 VCU_LiftMCU_ReqTorq_L:8;
	uint16 VCU_LiftMCU_ReqTorq_H:8;
	uint16 VCU_LiftMCU_ReqSpd_L:8;
	uint16 VCU_LiftMCU_ReqSpd_H:8;
	uint16 VCU_LiftMCU_GearSignal:4;
	uint16 VCU_LiftMCU_BrakeSignal:4;
	uint16 unused6:8;
	uint16 unused7:4;
	uint16 DriveCounter_L3:4;	
}IL_VCU_LiftMCU1_0xCFF09EF_T;
typedef union
{
	uint16 byte[4];
	IL_VCU_LiftMCU1_0xCFF09EF_T dat;	
}IL_VCU_LiftMCU1_0xCFF09EF_U;
extern IL_VCU_LiftMCU1_0xCFF09EF_U uIlRxVcuDRVMCU1_0xCFF09EF;
typedef struct
{
	uint16 VCU_LiftMCU_MaxSpdLimit;
	uint16 VCU_LiftMCU_MinSpdLimit;
	uint16 VCU_LiftMCU_PosSpdGradient;
	uint16 unused6:8;
	uint16 unused7:4;
	uint16 DriveCounter_L4:4;	
}IL_VCU_LiftMCU0xCFF19EF_T;
typedef union
{
	uint16 byte[4];
	IL_VCU_LiftMCU0xCFF19EF_T dat;	
}IL_VCU_LiftMCU2_0xCFF19EF_U;
extern IL_VCU_LiftMCU2_0xCFF19EF_U uIlRxVcuDrvMCU2_0xCFF19EF;
typedef struct
{
    uint16 VCU_LiftMCU_MaxTorqLimit;
    uint16 VCU_LiftMCU_MinTorqLimit;
    uint16 VCU_LiftMCU_NegSpdGradient;
    uint16 unused6:8;
    uint16 unused7:4;
    uint16 DriveCounter_L5:4;
}IL_VCU_LiftMCU3_0xCFF29EF_T;
typedef union
{
    uint16 byte[4];
    IL_VCU_LiftMCU3_0xCFF29EF_T dat;
}IL_VCU_LiftMCU3_0xCFF29EF_U;
extern IL_VCU_LiftMCU3_0xCFF29EF_U uIlRxVcuDrvMcu3_0xCFF29EF;

/*=====================CAN 1 Tx Message=====================*/
typedef struct
{
	uint16 DriveMCU_CurrentHV;
	uint16 DriveMCU_OutputTorq;
	uint16 DriveMCU_Speed;
	uint16 DriveMCU_State:4; 
	uint16 unused6_5:4;
	uint16 unused7_0:4;
	uint16 LifeCounter_L1:4;
}IL_DRVMCU_VCU1_0xCFF0008_T;
typedef union
{
	uint16 byte[4];
	IL_DRVMCU_VCU1_0xCFF0008_T dat;	
}IL_DRVMCU_VCU1_0xCFF0008_U;
extern IL_DRVMCU_VCU1_0xCFF0008_U uIlTxDrvMcuVcu1_0xCFF0008;
typedef struct
{
	uint16 LiftMCU_CurrentHV; 
	uint16 LiftMCU_OutputTorq;
	uint16 LiftMCU_Speed; 
	uint16 LiftMCU_State:4;
	uint16 unused6_4:4;
	uint16 unused7_0:4;
	uint16 LifeCounter_L1:4;	
}IL_LiftMCU_VCU1_0xCFF0009_T;
typedef union
{
	uint16 byte[4];
	IL_LiftMCU_VCU1_0xCFF0009_T dat;	
}IL_LiftMCU_VCU1_0xCFF0009_U;
extern IL_LiftMCU_VCU1_0xCFF0009_U uIlTxLiftMcuVcu1_0xCFF0009;
typedef struct
{
	uint16 LiftMCU_MaxTorq;	
	uint16 LiftMCU_MinTorq;
	uint16 LiftMCU_MotorTemp:8;
	uint16 LiftMCU_IgbtTemp:8;
	uint16 LiftMCU_EnvTemp:8;	
	uint16 unused7_0:4;
	uint16 LifeCounter_L2:4;
}IL_LiftMCU_VCU2_0xCFF0109_T;
typedef union
{
	uint16 byte[4];
	IL_LiftMCU_VCU2_0xCFF0109_T dat;
}IL_LiftMCU_VCU2_0xCFF0109_U;
extern IL_LiftMCU_VCU2_0xCFF0109_U uIlTxLiftMcuVcu2_0xCFF0109;

typedef struct
{
	uint16 LiftMCU_VoltageHV;
	uint16 LiftMCU_VoltageLV:8; 
	uint16 LiftMCU_FaultLevel:4;
	uint16 LiftMCU_IgbtEnaFeedBack:1;
	uint16 LiftMCU_ShutdownReq:1;	
	uint16 unused3_6:2;
	uint16 LiftMCU_FaultCode; 
	uint16 LiftMCU_PhaseCurrent;
}IL_LiftMCU_VCU3_0xCFF0209_T;
typedef union
{
	uint16 byte[4];
	IL_LiftMCU_VCU3_0xCFF0209_T dat;	
}IL_LiftMCU_VCU3_0xCFF0209_U;
extern IL_LiftMCU_VCU3_0xCFF0209_U uIlTxLiftMcuVcu3_0xCFF0209;
typedef struct
{
    uint16 SWV_PartSNum:6;
	uint16 SWV_Kind:2;
	uint16 unused1_0:3;
	uint16 SWV_HardwareNum:5;
	uint16 SWV_SoftwarNum:8;
	uint16 SWV_MaxPowerMotor:8;
	uint16 SWV_SoftwareYear:8;
	uint16 unused5_0:4;
	uint16 SWV_SoftwareMonth:4;
	uint16 unused6_0:4;
	uint16 SWV_SoftwareDay:4;
	uint16 unused7:8;
}IL_LiftMCU_VCU4_0xCFF0309_T;
typedef union
{
	uint16 byte[4];
	IL_LiftMCU_VCU4_0xCFF0309_T dat;
}IL_LiftMCU_VCU4_0xCFF0309_U;
extern IL_LiftMCU_VCU4_0xCFF0309_U uIlTxLiftMcuVcu4_0xCFF0209;

typedef struct
{
	uint16 DriveMCU_MaxTorq;	
	uint16 DriveMCU_MinTorq;	
	uint16 DriveMCU_MotorTemp:8; 
	uint16 DriveMCU_IgbtTemp:8;	
	uint16 DriveMCU_EnvTemp:8;
	uint16 DriveMCU_RollBackActive:4;
	uint16 DriveCounter_L2:4;	
}IL_DRVMCU_VCU2_0xCFF0108_T;
typedef union
{
	uint16 byte[4];
	IL_DRVMCU_VCU2_0xCFF0108_T dat;	
}IL_DRVMCU_VCU2_0xCFF0108_U;
extern IL_DRVMCU_VCU2_0xCFF0108_U uIlTxDrvMcuVcu2_0xCFF0108;
typedef struct
{
	uint16 DriveMCU_VoltageHV;
	uint16 DriveMCU_VoltageLV:8;
	uint16 DriveMCU_FaultLevel:4;
	uint16 DriveMCU_IgbtEnaFeedBack:1;
	uint16 DriveMCU_ShutdownReq:1;
	uint16 unused3_6:2;
	uint16 DriveMCU_FaultCode;
	uint16 DriveMCU_PhaseCurrent;	
}IL_DRVMCU_VCU3_0xCFF0208_T;
typedef union
{
	uint16 byte[4];
	IL_DRVMCU_VCU3_0xCFF0208_T dat;	
}IL_DRVMCU_VCU3_0xCFF0208_U;
extern IL_DRVMCU_VCU3_0xCFF0208_U uIlTxDrvMcuVcu3_0xCFF0208;
typedef struct
{
	uint16 DriveMCU1_SWV_PartSNum:6;
	uint16 DriveMCU1_SWV_Kind:2;
	uint16 unused1_0:3;
	uint16 DriveMCU1_SWV_HardwareNum:5;
	uint16 DriveMCU1_SWV_SoftwarNum:8;
	uint16 DriveMCU1_SWV_MaxPowerMotor:8;
	uint16 DriveMCU1_SWV_SoftwareYear:8;
	uint16 unused5_0:4;
	uint16 DriveMCU1_SWV_SoftwareMonth:4;
	uint16 unused6_0:4;
	uint16 DriveMCU1_SWV_SoftwareDay:4;
	uint16 unused7:8;
}IL_DRVMCU_VCU4_0xCFF0308_T;
typedef union
{
	uint16 byte[4];
	IL_DRVMCU_VCU4_0xCFF0308_T dat;	
}IL_DRVMCU_VCU4_0xCFF0308_U;
extern IL_DRVMCU_VCU4_0xCFF0308_U uIlTxDrvMcuVcu4_0xCFF0308;

typedef struct
{
	uint16 DriveMCU1_WorkHour_L:8;
	uint16 DriveMCU1_WorkHour_M:8;
	uint16 DriveMCU1_WorkHour_H:8;
}IL_DRVMCU_VCU5_0xCFF0508_T;
typedef union
{
	uint16 byte[4];
	IL_DRVMCU_VCU5_0xCFF0508_T dat;	
}IL_DRVMCU_VCU5_0xCFF0508_U;
extern IL_DRVMCU_VCU5_0xCFF0508_U uIlTxDrvMcuVcu5_0xCFF0508;

/*=====================CAN 2 Rx Message=====================*/
/* Receive Message :0x010 mux1*/
typedef struct
{
    uint16 PCU_BFI_cmd_torque_H:8;
	uint16 PCU_BFI_cmd_torque_L:8;
    uint16 PCU_BFI_cmd_theta_H:8;
	uint16 PCU_BFI_cmd_theta_L:8;
    uint16 unused4:8;
    uint16 PCU_BFI_discharge_inverter_REQ:1;
    uint16 PCU_LTS_angle_calibrate_REQ:1;
    uint16 PCU_LTS_ControlSwitch:1;
    uint16 PCU_BFI_cmd_direction_reference:1;
    uint16 unused5:2;
    uint16 PCU_BFI_Weak_Mode_cmd:2;/*=========D???¦Ì?D?o?========*/
    uint16 COUNTER:4;
    uint16 PCU_BFI_cmd_drive_mode_MUX:3;
    uint16 PCU_BFI_enable_inverter_REQ:1;
    uint16 CRC:8;
}IL_TST_MSG1_0x010_T;
/* Receive Message :0x010 */
typedef struct
{
    uint16 PCU_BFI_cmd_speed_H:8;
	uint16 PCU_BFI_cmd_speed_L:8;
    uint16 PCU_BFI_cmd_theta_H:8;
	uint16 PCU_BFI_cmd_theta_L:8;
    uint16 unused4:8;
    uint16 PCU_BFI_discharge_inverter_REQ:1;
    uint16 PCU_LTS_angle_calibrate_REQ:1;
    uint16 PCU_LTS_ControlSwitch:1;
    uint16 PCU_BFI_cmd_direction_reference:1;
    uint16 unused5:2;
    uint16 PCU_BFI_Weak_Mode_cmd:2;/*=========D???¦Ì?D?o?========*/
    uint16 COUNTER:4;
    uint16 PCU_BFI_cmd_drive_mode_MUX:3;
    uint16 PCU_BFI_enable_inverter_REQ:1;
    uint16 CRC:8;
}IL_TST_MSG2_0x010_T;
/* Receive Message :0x010 mux3*/
typedef struct
{
   uint16 PCU_BFI_cmd_is_H:8;
   uint16 PCU_BFI_cmd_is_L:8;
   uint16 PCU_BFI_cmd_theta_H:8;
   uint16 PCU_BFI_cmd_theta_L:8;
   uint16 unused4:8;
   uint16 PCU_BFI_discharge_inverter_REQ:1;
   uint16 PCU_LTS_angle_calibrate_REQ:1;
   uint16 PCU_LTS_ControlSwitch:1;
   uint16 PCU_BFI_cmd_direction_reference:1;
    uint16 unused5:2;
    uint16 PCU_BFI_Weak_Mode_cmd:2;/*=========D???¦Ì?D?o?========*/
   uint16 COUNTER:4;
   uint16 PCU_BFI_cmd_drive_mode_MUX:3;
   uint16 PCU_BFI_enable_inverter_REQ:1;
   uint16 CRC:8;
}IL_TST_MSG3_0x010_T;
typedef union
{
	uint16 byte[4];
	IL_TST_MSG1_0x010_T dat1;
	IL_TST_MSG2_0x010_T dat2;
	IL_TST_MSG3_0x010_T dat3;	
}IL_PCU_BFI_DRV_CMD_0x010_U;
extern IL_PCU_BFI_DRV_CMD_0x010_U uIlRxPcuBfiDrvCmd0x010;
/* Receive Message :0x014*/
typedef struct
{
    uint16 PCU_BFI_allFault_clr_REQ:1;
    uint16 unused0:7;
    uint16 unused1:8;
    uint16 unused2:8;
    uint16 unused3:8;
    uint16 unused4:8;
    uint16 unused5:8;
    uint16 COUNTER:4;
    uint16 unused6:4;
    uint16 CRC:8;
}IL_PCU_BFI_DRV_ERR_0x014_T;
typedef union
{
	uint16 byte[4];
	IL_PCU_BFI_DRV_ERR_0x014_T dat;	
}IL_PCU_BFI_DRV_ERR_0x014_U;
extern IL_PCU_BFI_DRV_ERR_0x014_U uIlRxPcuBfiDrvErr0x014;

/* Receive Message :0x015 */
typedef struct
{
    uint16 DebugValue1_angleoffset_H:4;
    uint16 unused0:4;
    uint16 DebugValue1_angleoffset_L:8;
    uint16 DebugValue2_FWLoop_Ki_H:8;
    uint16 DebugValue3_FWLoop_Kp_H:6;
    uint16 DebugValue2_FWLoop_Ki_L:2;
    uint16 DebugValue4_SpdLoop_Ki_H:4;
    uint16 DebugValue3_FWLoop_Kp_L:4;
    uint16 DebugValue5_SpdLoop_Kp_H:2;
    uint16 DebugValue4_SpdLoop_Ki_L:6;
    uint16 DebugValue5_SpdLoop_Kp_L:8;
    uint16 CRC_0x15:8;
}IL_BFI_DEBUG_VALUE_0x015_T;
typedef union
{
	uint16 byte[4];
	IL_BFI_DEBUG_VALUE_0x015_T dat;
}IL_BFI_DEBUG_VALUE_0x015_U;
extern IL_BFI_DEBUG_VALUE_0x015_U uIlRxBfiDebugVal0x015;
/* Receive Message :0x023 */
typedef struct
{
    uint16 LTS_param_Kp_id_H:8;
    uint16 LTS_param_Ki_id_H:2;
    uint16 LTS_param_Kp_id_L:6;
    uint16 LTS_param_Ki_id_M:8;
    uint16 LTS_param_Kp_iq_H:4;
    uint16 LTS_param_Ki_id_L:4;
    uint16 LTS_param_Kp_iq_M:8;
    uint16 LTS_param_Ki_iq_H:6;
    uint16 LTS_param_Kp_iq_L:2;
    uint16 LTS_param_Ki_iq_L:8;
    uint16 CRC:8;
}IL_LTS_DEBUG_VALUE_0x023_T;
typedef union
{
    uint16 byte[4];
    IL_LTS_DEBUG_VALUE_0x023_T dat;
}IL_LTS_DEBUG_VALUE_0x023_U;
extern IL_LTS_DEBUG_VALUE_0x023_U uIlRxLtsDebugValue0x023;
/* Receive Message :0x025 */
typedef struct
{
    uint16 Protect_cpu_over_temp:8;
    uint16 Protect_swModule_over_temp:8;
    uint16 Protect_motor_1_over_temp:8;
    uint16 Protect_ctrl_board_over_temp:8;
    uint16 Protect_drive_board_over_temp:8;
    uint16 unused5:8;
    uint16 unused6:8;
    uint16 CRC:8;
}IL_LTS_DEBUG_VALUE_0x025_T;
typedef union
{
    uint16 byte[4];
    IL_LTS_DEBUG_VALUE_0x025_T dat;
}IL_LTS_DEBUG_VALUE_0x025_U;
extern IL_LTS_DEBUG_VALUE_0x025_U uIlRxLtsDebugValue0x025;
/* Receive Message :0x026 */
typedef struct
{
    uint16 LTS_param_Ld_H:8;
    uint16 LTS_param_Lq_H:6;
    uint16 LTS_param_Ld_L:2;
    uint16 LTS_param_Phi_H:4;
    uint16 LTS_param_Lq_L:4;
    uint16 LTS_param_Rs_H:2;
    uint16 LTS_param_Phi_L:6;
    uint16 LTS_param_Rs_L:8;
    uint16 LTS_param_PWM_freq_H:8;
    uint16 LTS_param_PWM_freq_L:8;
    uint16 CRC:8;
}IL_LTS_DEBUG_VALUE_0x026_T;
typedef union
{
    uint16 byte[4];
    IL_LTS_DEBUG_VALUE_0x026_T dat;
}IL_LTS_DEBUG_VALUE_0x026_U;
extern IL_LTS_DEBUG_VALUE_0x026_U uIlRxLtsDebugValue0x026;

/* Receive Message :0x027 */
typedef struct
{
    uint16 Protect_under_voltage_value_H:8;
    uint16 Protect_over_voltage_value_H:5;
    uint16 Protect_under_voltage_value_L:3;
    uint16 Protect_over_current_value_H:2;
    uint16 Protect_over_voltage_value_L:6;
    uint16 Protect_over_current_value_M:8;
    uint16 unused4:7;
    uint16 Protect_over_current_value_L:1;
    uint16 unused5:8;
    uint16 unused6:8;
    uint16 CRC:8;
}IL_LTS_DEBUG_VALUE_0x027_T;
typedef union
{
    uint16 byte[4];
    IL_LTS_DEBUG_VALUE_0x027_T dat;
}IL_LTS_DEBUG_VALUE_0x027_U;
extern IL_LTS_DEBUG_VALUE_0x027_U uIlRxLtsDebugValue0x027;

/* Receive Message :0x0E0 */
typedef struct
{
    uint16 OFFCAR_BFI_XCP_tx_Byte7:8;
    uint16 OFFCAR_BFI_XCP_tx_Byte6:8;
    uint16 OFFCAR_BFI_XCP_tx_Byte5:8;
    uint16 OFFCAR_BFI_XCP_tx_Byte4:8;
    uint16 OFFCAR_BFI_XCP_tx_Byte3:8;
    uint16 OFFCAR_BFI_XCP_tx_Byte2:8;
    uint16 OFFCAR_BFI_XCP_tx_Byte1:8;
    uint16 OFFCAR_BFI_XCP_tx_Byte0:8;
}IL_OFFCAR_BFI_XCP_0x0E0_T;
typedef union
{
    uint16 byte[4];
    IL_OFFCAR_BFI_XCP_0x0E0_T dat;
}IL_OFFCAR_BFI_XCP_0x0E0_U;
extern IL_OFFCAR_BFI_XCP_0x0E0_U uIlRxOffcarBfiXcp0x0E0;
/* Receive Message :0x0EC */
typedef struct
{
    uint16 DebugMuxData1_H:8;
    uint16 DebugMuxData1_L:8;
    uint16 DebugMuxData2_H:8;
    uint16 DebugMuxData2_L:8;
    uint16 DebugMuxData3_H:8;
    uint16 DebugMuxData3_L:8;
    uint16 DebugMuxData4_H:8;
    uint16 DebugMuxData4_L:8;
}IL_DEBUG_MUX_DATA_0x0EC_T;
typedef union
{
    uint16 byte[4];
    IL_DEBUG_MUX_DATA_0x0EC_T dat;
}IL_DEBUG_MUX_DATA_0x0EC_U;
extern IL_DEBUG_MUX_DATA_0x0EC_U uIlRxDebugMuxData0x0EC;
/* Receive Message :0x0F0 */
typedef struct
{
    uint16 OFFCAR_BFI_booload_tx_Byte7:8;
    uint16 OFFCAR_BFI_booload_tx_Byte6:8;
    uint16 OFFCAR_BFI_booload_tx_Byte5:8;
    uint16 OFFCAR_BFI_booload_tx_Byte4:8;
    uint16 OFFCAR_BFI_booload_tx_Byte3:8;
    uint16 OFFCAR_BFI_booload_tx_Byte2:8;
    uint16 OFFCAR_BFI_booload_tx_Byte1:8;
    uint16 OFFCAR_BFI_booload_tx_Byte0:8;
}IL_OFFCAR_BFI_FBL_0x0F0_T;
typedef union
{
    uint16 byte[4];
    IL_OFFCAR_BFI_FBL_0x0F0_T dat;
}IL_OFFCAR_BFI_FBL_0x0F0_U;
extern IL_OFFCAR_BFI_FBL_0x0F0_U uIlRxOffcarBfiFbl0x0F0;
/*=====================CAN 2 Tx Message=====================*/
/* Transmit Message :0x016 */
typedef struct
{
    uint16 Debug_value_Rx_1_maxCurrA_H:8;
    uint16 Debug_value_Rx_2_maxCurrB_H:5;
    uint16 Debug_value_Rx_1_maxCurrA_L:3;
    uint16 Debug_value_Rx_3_maxCurrC_H:2;
    uint16 Debug_value_Rx_2_maxCurrB_L:6;
    uint16 Debug_value_Rx_3_maxCurrC_M:8;
    uint16 Debug_value_Rx_4_H:7;
    uint16 Debug_value_Rx_3_maxCurrC_L:1;
    uint16 Debug_value_Rx_5_H:4;
    uint16 Debug_value_Rx_4_L:4;
    uint16 Debug_value_Rx_6_H:2;
    uint16 Debug_value_Rx_5_L:6;
    uint16 Debug_value_Rx_6_L:8;
}IL_FBI_DEBUG_VALUE_0x016_T;
typedef union
{
    uint16 byte[4];
    IL_FBI_DEBUG_VALUE_0x016_T dat;
}IL_FBI_DEBUG_VALUE_0x016_U;
extern IL_FBI_DEBUG_VALUE_0x016_U uIlTxFbiDebugValue0x016;

/* Transmit Message :0x020 */
typedef struct
{
    uint16 BFI_torque_measured_H:8;
    uint16 BFI_torque_measured_L:8;
    uint16 BFI_speed_measured_H:8;
    uint16 BFI_speed_measured_L:8;
    uint16 BFI_state_ISM:8;
    uint16 BFI_inverter_discharge_ST:1;
    uint16 BFI_ignition_ST:1;
    uint16 BFI_direction_reference_ST:1;
    uint16 unused5:3;
    uint16 PCU_BFI_Weak_Mode_ST:2;/*=========D???¦Ì?D?o?========*/
    uint16 COUNTER:4;
    uint16 BFI_drive_mode_ST:3;
    uint16 BFI_enable_inverter_ST:1;
    uint16 CRC:8;
}IL_FBI_DRIVE_FB_0x020_T;
typedef union
{
    uint16 byte[4];
    IL_FBI_DRIVE_FB_0x020_T dat;
}IL_FBI_DRIVE_FB_0x020_U;
extern IL_FBI_DRIVE_FB_0x020_U uIlTxFbiDriveFb0x020;

/* Transmit Message :0x022 */
typedef struct
{
	uint16 Ud_Fef_H:8;
    uint16 Ud_Fef_L:8;
    uint16 Uq_Fef_H:8;
    uint16 Uq_Fef_L:8;
    uint16 Ud_Ref_H:8;
    uint16 Ud_Ref_L:8;
    uint16 Uq_Ref_H:8;
    uint16 Uq_Ref_L:8;
}IL_LTS_UD_UQ_OBS_0x022_T;
typedef union
{
    uint16 byte[4];
    IL_LTS_UD_UQ_OBS_0x022_T dat;
}IL_LTS_UD_UQ_OBS_0x022_U;
extern IL_LTS_UD_UQ_OBS_0x022_U uIlTxLtsUdUqAbs0x022;

/* Transmit Message :0x024 */
typedef struct
{
    uint16 BFI_torque_pos_LIM_H:8;
    uint16 BFI_torque_neg_LIM_H:2;
    uint16 BFI_torque_pos_LIM_L:6;
    uint16 BFI_torque_neg_LIM_M:8;
    uint16 LTS_modul_ratio_H:4;
    uint16 BFI_torque_neg_LIM_L:4;
    uint16 LTS_modul_ratio_L:8;
    uint16 LTS_angle_offset_H:8;
    uint16 COUNTER:4;
    uint16 LTS_angle_offset_L:4;
    uint16 CRC:8;
}IL_BFI_DRIVE_LIMIT_0x024_T;
typedef union
{
    uint16 byte[4];
    IL_BFI_DRIVE_LIMIT_0x024_T dat;
}IL_BFI_DRIVE_LIMIT_0x024_U;
extern IL_BFI_DRIVE_LIMIT_0x024_U uIlTxBfiDriveLimit0x024;

/* Transmit Message :0x030 */
typedef struct
{
    uint16 BFI_voltage_DC_bus_H:7;
    uint16 unused0:1;
    uint16 BFI_voltage_DC_bus_L:8;
    uint16 BFI_current_DC_bus_H:8;
    uint16 BFI_current_DC_bus_L:8;
    uint16 unused4:8;
    uint16 unused5:8;
    uint16 COUNTER:4;
    uint16 unused6:4;
    uint16 CRC:8;
}IL_BFI_CROSS_CHECK_0x030_T;
typedef union
{
    uint16 byte[4];
    IL_BFI_CROSS_CHECK_0x030_T dat;
}IL_BFI_CROSS_CHECK_0x030_U;
extern IL_BFI_CROSS_CHECK_0x030_U uIlTxBfiCrossCheck0x030;

/* Transmit Message :0x060 */
typedef struct
{
    uint16 BFI_bus_undervoltage_ERR:1;
    uint16 BFI_bus_overvoltage_ERR:1;
    uint16 BFI_current_sensor_ERR:1;
    uint16 BFI_phase_overcurrent_ERR:1;
    uint16 BFI_module_short_circut_ERR:1;
    uint16 BFI_overspeed_ERR:1;
    uint16 BFI_direction_lockout_ERR:1;
    uint16 BFI_torque_lockout_ERR:1;
    uint16 BFI_system_overtemp_ERR:1;
    uint16 BFI_board_overtemp_ERR:1;
    uint16 BFI_module_overtemp_ERR:1;
    uint16 BFI_motor_overtemp_ERR:1;
    uint16 BFI_caps_discharge_timeout_ERR:1;
    uint16 BFI_caps_charge_timeout_ERR:1;
    uint16 BFI_board_undervoltage_ERR:1;
    uint16 BFI_board_overvoltage_ERR:1;
    uint16 BFI_resolver_ERR:1;
    uint16 BFI_SBC_ERR:1;
    uint16 BFI_ignition_ERR:1;
    uint16 BFI_CAN_TxError_ERR:1;
    uint16 BFI_CAN_timeout_ERR:1;
    uint16 BFI_CAN_CRC_ERR:1;
    uint16 BFI_CAN_counter_ERR:1;
    uint16 BFI_CAN_sequence_ERR:1;
    uint16 BFI_hardware_desatfault_ERR:1;
    uint16 BFI_hardware_overvoltage_ERR:1;
    uint16 BFI_hardware_overcurrent_ERR:1;
    uint16 BFI_foc_timing_ERR:1;
    uint16 BFI_foc_data_ERR:1;
    uint16 BFI_temp_sensor_ERR:1;
    uint16 BFI_setup_service_ERR:1;
    uint16 BFI_MRAM_ERR:1;
    uint16 unused4:3;
    uint16 BFI_can_timeout_ERR:1;
    uint16 BFI_LFADCM_ERR:1;
    uint16 BFI_over_currentoffset_C_ERR:1;
    uint16 BFI_over_currentoffset_B_ERR:1;
    uint16 BFI_over_currentoffset_A_ERR:1;
    uint16 unused5:8;
    uint16 COUNTER:4;
    uint16 BFI_RES_DOS:1;
    uint16 unused6:3;
    uint16 CRC:8;
}IL_BFI_ERROR_FLAG_0x060_T;
typedef union
{
    uint16 byte[4];
    IL_BFI_ERROR_FLAG_0x060_T dat;
}IL_BFI_ERROR_FLAG_0x060_U;
extern IL_BFI_ERROR_FLAG_0x060_U uIlTxBfiErrorFlag0x060;
/* Transmit Message :0x0A0 */
typedef struct
{
    uint16 BFI_temp_cpu_H:8;
    uint16 BFI_temp_IGBT_A_H:6;
    uint16 BFI_temp_cpu_L:2;
    uint16 BFI_temp_IGBT_B_H:4;
    uint16 BFI_temp_IGBT_A_L:4;
    uint16 BFI_temp_IGBT_C_H:2;
    uint16 BFI_temp_IGBT_B_L:6;
    uint16 BFI_temp_IGBT_C_L:8;
    uint16 BFI_temp_motor_1_H:8;
    uint16 COUNTER:4;
    uint16 unused6:2;
    uint16 BFI_temp_motor_1_L:2;
    uint16 CRC:8;
}IL_BFI_TEMP_1_0x0A0_T;
typedef union
{
    uint16 byte[4];
    IL_BFI_TEMP_1_0x0A0_T dat;
}IL_BFI_TEMP_1_0x0A0_U;
extern IL_BFI_TEMP_1_0x0A0_U uIlTxBfiTemp1_0x0A0;
/* Transmit Message :0x0A4 */
typedef struct
{
    uint16 BFI_temp_control_board_H:8;
    uint16 BFI_temp_drive_board_H:6;
    uint16 BFI_temp_control_board_L:2;
    uint16 unused2:4;
    uint16 BFI_temp_drive_board_L:4;
    uint16 unused3:8;
    uint16 unused4:8;
    uint16 unused5:8;
    uint16 COUNTER:4;
    uint16 unused6:4;
    uint16 CRC:8;
}IL_BFI_TEMP_2_0x0A4_T;
typedef union
{
    uint16 byte[4];
    IL_BFI_TEMP_2_0x0A4_T dat;
}IL_BFI_TEMP_2_0x0A4_U;
extern IL_BFI_TEMP_2_0x0A4_U uIlTxBfiTemp2_0x0A4;
/* Transmit Message :0x0A8 */
typedef struct
{
    uint16 BFI_temp_coldplate_1_H:4;
    uint16 unused0:4;
    uint16 unused1:2;
    uint16 BFI_temp_coldplate_1_L:6;
    uint16 BFI_temp_coldplate_2_H:4;
    uint16 unused2:4;
    uint16 unused3:2;
    uint16 BFI_temp_coldplate_2_L:6;
    uint16 BFI_temp_air_H:4;
    uint16 unused4:4;
    uint16 unused5:2;
    uint16 BFI_temp_air_L:6;
    uint16 COUNTER:4;
    uint16 unused6:4;
    uint16 CRC:8;
}IL_BFI_TEMP_3_0x0A8_T;
typedef union
{
    uint16 byte[4];
    IL_BFI_TEMP_3_0x0A8_T dat;
}IL_BFI_TEMP_3_0x0A8_U;
extern IL_BFI_TEMP_3_0x0A8_U uIlTxBfiTemp3_0x0A8;
/* Transmit Message :0x0E4 */
typedef struct
{
    uint16 BFI_XCP_rx_Byte7:8;
    uint16 BFI_XCP_rx_Byte6:8;
    uint16 BFI_XCP_rx_Byte5:8;
    uint16 BFI_XCP_rx_Byte4:8;
    uint16 BFI_XCP_rx_Byte3:8;
    uint16 BFI_XCP_rx_Byte2:8;
    uint16 BFI_XCP_rx_Byte1:8;
    uint16 BFI_XCP_rx_Byte0:8;
}IL_BFI_XCP_0x0E4_T;
typedef union
{
    uint16 byte[4];
    IL_BFI_XCP_0x0E4_T dat;
}IL_BFI_XCP_0x0E4_U;
extern IL_BFI_XCP_0x0E4_U uIlTxBfiXcp0x0E4;

/* Transmit Message :0x0F4 */
typedef struct
{
    uint16 BFI_swVersionData8:8;
    uint16 BFI_swVersionData7:8;
    uint16 BFI_swVersionData6:8;
    uint16 BFI_swVersionData5:8;
    uint16 BFI_swVersionData4:8;
    uint16 BFI_swVersionData3:8;
    uint16 BFI_swVersionData2:8;
    uint16 BFI_swVersionData1:8;
}IL_BFI_SW_VER_0x0F4_T;
typedef union
{
    uint16 byte[4];
    IL_BFI_SW_VER_0x0F4_T dat;
}IL_BFI_SW_VER_0x0F4_U;
extern IL_BFI_SW_VER_0x0F4_U uIlTxBfiSwVer0x0F4;

/* Transmit Message :0x110 */
typedef struct
{
    uint16 BFI_current_phase_A_H:8;
    uint16 BFI_current_phase_B_H:1;
    uint16 BFI_current_phase_A_L:7;
    uint16 BFI_current_phase_B_M:8;
    uint16 BFI_current_phase_C_H:2;
    uint16 BFI_current_phase_B_L:6;
    uint16 BFI_current_phase_C_M:8;
    uint16 BFI_angle_measured_H:3;
    uint16 BFI_current_phase_C_L:5;
    uint16 BFI_angle_measured_M:8;
    uint16 BFI_utilisation_ST:7;
    uint16 BFI_angle_measured_L:1;
}IL_BFI_DEBUG_SYS_FB_0x110_T;
typedef union
{
    uint16 byte[4];
    IL_BFI_DEBUG_SYS_FB_0x110_T dat;
}IL_BFI_DEBUG_SYS_FB_0x110_U;
extern IL_BFI_DEBUG_SYS_FB_0x110_U uIlTxBfiDebugSysFb0x110;
/* Transmit Message :0x120 */
typedef struct
{
    uint16 BFI_current_id_commanded_H:8;
    uint16 BFI_current_id_commanded_L:8;
    uint16 BFI_current_iq_commanded_H:8;
    uint16 BFI_current_iq_commanded_L:8;
    uint16 BFI_current_id_measured_H:8;
    uint16 BFI_current_id_measured_L:8;
    uint16 BFI_current_iq_measured_H:8;
    uint16 BFI_current_iq_measured_L:8;
}IL_BFI_DEBUG_CURRENT_0x120_T;
typedef union
{
    uint16 byte[4];
    IL_BFI_DEBUG_CURRENT_0x120_T dat;
}IL_BFI_DEBUG_CURRENT_0x120_U;
extern IL_BFI_DEBUG_CURRENT_0x120_U uIlTxBfiDebugCurrent0x120;
/* Transmit Message :0x170 */
typedef struct
{
    uint16 unused0:5;
    uint16 BFI_BL_version_dev:1;
    uint16 BFI_version_info_MUX:2;
    uint16 BFI_version_info_serial_number_Byte5:8;
    uint16 BFI_version_info_serial_number_Byte4:8;
    uint16 BFI_version_info_serial_number_Byte3:8;
    uint16 BFI_version_info_serial_number_Byte2:8;
    uint16 BFI_version_info_serial_number_Byte1:8;
    uint16 BFI_version_info_serial_number_Byte0:8;
    uint16 BFI_dbc_version:8;
}IL_BFI_VERSION_INFO_0x170_T;
typedef union
{
    uint16 byte[4];
    IL_BFI_VERSION_INFO_0x170_T dat;
}IL_BFI_VERSION_INFO_0x170_U;
extern IL_BFI_VERSION_INFO_0x170_U uIlTxBfiVersionInfo0x170;

extern const MSG_RX_LIST_T Can1RxMsgList[];
extern const MSG_TX_LIST_T Can1TxMsgList[];

extern void IL_InitTask(void);
extern void IL_MainTask(void);
extern void IL_Can1MessageRxHandle(uint32 can_id, uint8 *pmsg);
extern void IL_Can2MessageRxHandle(uint32 can_id, uint8 *pmsg);
extern void IL_Can1MessageTxProgress(void);
extern void IL_Can2MessageTxProgress(void);
extern void IL_Can1SendMessageToBus(void);
extern void IL_Can2SendMessageToBus(void);
extern uint16 IL_GetCan1TxMsgNum(void);
extern uint16 IL_GetCan1RxMsgNum(void);
#endif
