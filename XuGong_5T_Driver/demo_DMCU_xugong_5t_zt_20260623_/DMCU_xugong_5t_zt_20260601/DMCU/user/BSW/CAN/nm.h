
#ifndef __NM_H__
#define __NM_H__
#include "def.h"
/*===============================CAN1 TX==============================*/
typedef struct
{
	uint16 msgMiss;
	uint16 msgUpd;
	uint16 msgNever;

	float DriveMCU_CurrentHV;
    int16 DriveMCU_OutputTorq;
    int16 DriveMCU_Speed;
    uint16 DriveMCU_State;
}NM_DRVMCU_VCU1_0xCFF0008_T;
extern NM_DRVMCU_VCU1_0xCFF0008_T tNmTxDrvMcuVcu1_0xCFF0008;
typedef struct
{
    uint16 msgMiss;
    uint16 msgUpd;
    uint16 msgNever;

	float LiftMCU_CurrentHV; 
	int16 LiftMCU_OutputTorq;
	int16 LiftMCU_Speed; 
	uint16 LiftMCU_State;
	uint16 LifeCounter_D1_2;	
}NM_LiftMCU_VCU1_0xCFF0009_T;
extern NM_LiftMCU_VCU1_0xCFF0009_T tNmTxLiftMcuVcu1_0xCFF0009;
typedef struct
{
    uint16 msgMiss;
    uint16 msgUpd;
    uint16 msgNever;

	int16 LiftMCU_MaxTorq;	
	int16 LiftMCU_MinTorq;
	int16 LiftMCU_MotorTemp;
	int16 LiftMCU_IgbtTemp;
	int16 LiftMCU_EnvTemp;	
}NM_LiftMCU_VCU2_0xCFF0109_T;
extern NM_LiftMCU_VCU2_0xCFF0109_T  tNmTxLiftMcuVcu2_0xCFF0109;
typedef struct
{
    uint16 msgMiss;
    uint16 msgUpd;
    uint16 msgNever;

	int16 LiftMCU_VoltageHV;
	int16 LiftMCU_VoltageLV; 
	uint16 LiftMCU_FaultLevel;
	uint16 LiftMCU_IgbtEnaFeedBack;
	uint16 LiftMCU_ShutdownReq;	
	uint16 LiftMCU_FaultCode; 
	uint16 LiftMCU_PhaseCurrent;
}NM_LiftMCU_VCU3_0xCFF0209_T;
extern NM_LiftMCU_VCU3_0xCFF0209_T tNmTxLiftMcuVcu3_0xCFF0209;
typedef struct
{
    uint16 msgMiss;
    uint16 msgUpd;
    uint16 msgNever;

	uint16 SWV_Kind;
	uint16 SWV_PartSNum;
	uint16 SWV_HardwareNum;
	uint16 SWV_SoftwarNum;
	uint16 SWV_MaxPowerMotor;
	uint16 SWV_SoftwareYear;
	uint16 SWV_SoftwareMonth;
	uint16 SWV_SoftwareDay;
}NM_LiftMCU_VCU4_0xCFF0309_T;
extern NM_LiftMCU_VCU4_0xCFF0309_T tNmTxLiftMcuVcu4_0xCFF0309;

typedef struct
{
	uint16 msgMiss;
	uint16 msgUpd;
	uint16 msgNever;

	int16 DriveMCU_MaxTorq;
	int16 DriveMCU_MinTorq;
	int16 DriveMCU_MotorTemp;
	int16 DriveMCU_IgbtTemp;
	int16 DriveMCU_EnvTemp;
	uint16 DriveMCU_RollBackActive;
}NM_DRVMCU_VCU2_0xCFF0108_T;
extern NM_DRVMCU_VCU2_0xCFF0108_T tNmTxDrvMcuVcu2_0xCFF0108;
typedef struct
{
	uint16 msgMiss;
	uint16 msgUpd;
	uint16 msgNever;

	float  DriveMCU_VoltageHV;
	uint16 DriveMCU_VoltageLV;
	uint16 DriveMCU_FaultLevel;
	uint16 DriveMCU_IgbtEnaFeedBack;
	uint16 DriveMCU_ShutdownReq;
	uint16 DriveMCU_FaultCode;
	uint16 DriveMCU_PhaseCurrent;
}NM_DRVMCU_VCU3_0xCFF0208_T;
extern NM_DRVMCU_VCU3_0xCFF0208_T tNmTxDrvMcuVcu3_0xCFF0208;
typedef struct
{
	uint16 msgMiss;
	uint16 msgUpd;
	uint16 msgNever;

	uint16 DriveMCU1_SWV_PartSNum;
	uint16 DriveMCU1_SWV_Kind;
	uint16 DriveMCU1_SWV_HardwareNum;
	uint16 DriveMCU1_SWV_SoftwarNum;
	uint16 DriveMCU1_SWV_MaxPowerMotor;
	uint16 DriveMCU1_SWV_SoftwareYear;
	uint16 DriveMCU1_SWV_SoftwareMonth;
	uint16 DriveMCU1_SWV_SoftwareDay;	
}NM_DRVMCU_VCU4_0xCFF0308_T;
extern NM_DRVMCU_VCU4_0xCFF0308_T tNmTxDrvMcuVcu4_0xCFF0308;
typedef struct
{
	uint16 msgMiss;
	uint16 msgUpd;
	uint16 msgNever;

	uint32 DriveMCU1_WorkHour;
}NM_DRVMCU1_VCU5_0xCFF0508_T;
extern NM_DRVMCU1_VCU5_0xCFF0508_T tNmTxDrvMcu1Vcu5_0xCFF0508;

/*===============================CAN1 RX==============================*/
typedef struct
{
	uint16 msgMiss;
	uint16 msgUpd;
	uint16 msgNever;

	uint16 VCU_DriveMCU_Enable;
	uint16 VCU_DriveMCU_ReqMode;
	uint16 VCU_DriveMCU_Seat3s;
	uint16 VCU_DriveMCU_Safebelt;
	uint16 VCU_DriveMCU_HParkHold;
	int16  VCU_DriveMCU_ReqTorq;
	int16  VCU_DriveMCU_ReqSpd;
	uint16 VCU_DriveMCU_GearSignal;
	uint16 VCU_DriveMCU_BrakeSignal;
    uint16 VCU_DriveMCU_AccSignal;
    uint16 VCU_DriveMCU_RollBackActiveTime;
}NM_VCU_DRVMCU1_0xCFF08EF_T;
extern NM_VCU_DRVMCU1_0xCFF08EF_T tNmRxVcuDrvMcu1_0xCFF08EF;
extern void NM_CanRxMessageAnalysis0xCFF08EF(uint16 *pdat);

typedef struct
{
 	uint16 msgMiss;
	uint16 msgUpd;
	uint16 msgNever;

	int16 VCU_DriveMCU_MaxSpdLimit;
	int16 VCU_DriveMCU_MinSpdLimit;
	uint16 VCU_DriveMCU_PosSpdGradient;
}NM_VCU_DRVMCU2_0xCFF18EF_T;
extern NM_VCU_DRVMCU2_0xCFF18EF_T tNmRxVcuDrvMcu2_0xCFF18EF;
extern void NM_CanRxMessageAnalysis0xCFF18EF(uint16 *pdat);

typedef struct
{
    uint16 msgMiss;
    uint16 msgUpd;
    uint16 msgNever;

    int16 VCU_DriveMCU_MaxTorqLimit;
    int16 VCU_DriveMCU_MinTorqLimit;
    uint16 VCU_DriveMCU_NegSpdGradient;
}NM_VCU_DRVMCU3_0xCFF28EF_T;
extern NM_VCU_DRVMCU3_0xCFF28EF_T tNmRxVcuDrvMcu3_0xCFF28EF;
extern void NM_CanRxMessageAnalysis0xCFF28EF(uint16 *pdat);

typedef struct
{
	uint16 msgMiss;
	uint16 msgUpd;
	uint16 msgNever;

	uint16 VCU_LiftMCU_Enable;
	uint16 VCU_LiftMCU_ReqMode;
	int16  VCU_LiftMCU_ReqTorq;	
	int16  VCU_LiftMCU_ReqSpd;
	uint16 VCU_LiftMCU_GearSignal;
	uint16 VCU_LiftMCU_BrakeSignal;
}NM_VCU_LiftMCU1_0xCFF09EF_T;
extern NM_VCU_LiftMCU1_0xCFF09EF_T tNmRxVcuLiftMcu1_0xCFF09EF;
extern void NM_CanRxMessageAnalysis0xCFF09EF(uint16 *pdat);
typedef struct
{
 	uint16 msgMiss;
	uint16 msgUpd;
	uint16 msgNever;

	int16 VCU_LiftMCU_MaxSpdLimit;
	int16 VCU_LiftMCU_MinSpdLimit;
	uint16 VCU_LiftMCU_PosSpdGradient;
}NM_VCU_LiftMCU2_0xCFF19EF_T;
extern NM_VCU_LiftMCU2_0xCFF19EF_T tNmRxVcuLiftMcu2_0xCFF19EF;
extern void NM_CanRxMessageAnalysis0xCFF19EF(uint16 *pdat);

typedef struct
{
    uint16 msgMiss;
    uint16 msgUpd;
    uint16 msgNever;

    int16 VCU_LiftMCU_MaxTorqLimit;
    int16 VCU_LiftMCU_MinTorqLimit;
    uint16 VCU_LiftMCU_NegSpdGradient;
}NM_VCU_LiftMCU3_0xCFF29EF_T;
extern NM_VCU_LiftMCU3_0xCFF29EF_T tNmRxVcuLiftMcu3_0xCFF29EF;
extern void NM_CanRxMessageAnalysis0xCFF29EF(uint16 *pdat);

/*===============================CAN2 RX==============================*/
typedef struct
{
	uint16 msgMiss;
	uint16 msgUpd;
	uint16 msgNever;

	int16 PCU_BFI_cmd_speed;
	int16 PCU_BFI_cmd_theta;
	int16 PCU_BFI_cmd_torque;
	int16 PCU_BFI_cmd_is;
	
	uint16 PCU_BFI_discharge_inverter_REQ;
	uint16 PCU_LTS_angle_calibrate_REQ;
	uint16 PCU_LTS_ControlSwitch;
	uint16 PCU_BFI_cmd_drive_mode_MUX;
	uint16 PCU_BFI_cmd_direction_reference;
	uint16 PCU_BFI_enable_inverter_REQ;
	//TODO:???車豕?∩??㏒那?
	uint16 PCU_BFI_Weak_Mode_cmd;
}NM_PCU_BFI_DRV_CMD_0x010_T;
extern NM_PCU_BFI_DRV_CMD_0x010_T tNmRxPcuBfiDrvCmd0x010;
extern void NM_CanRxMessageAnalysis0x010(uint16 *pdat);

typedef struct
{
    uint16 msgMiss;
    uint16 msgUpd;
    uint16 msgNever;

    uint16 PCU_BFI_allFault_clr_REQ;
}NM_PCU_BFI_DRV_ERR_0x014_T;
extern NM_PCU_BFI_DRV_ERR_0x014_T tNmRxPcuBfiDrvErr0x014;
extern void NM_CanRxMessageAnalysis0x014(uint16 *pdat);

typedef struct
{
	uint16 msgMiss;
	uint16 msgUpd;
	uint16 msgNever;
		
    uint16 DebugValue1_angleoffset;
    uint16 DebugValue2_FWLoop_Ki;
    uint16 DebugValue3_FWLoop_Kp;
    uint16 DebugValue4_SpdLoop_Ki;
    uint16 DebugValue5_SpdLoop_Kp;
    uint16 CRC_0x15;
}NM_BFI_DEBUG_VALUE_0x015_T;
extern NM_BFI_DEBUG_VALUE_0x015_T tNmRxBfiDebugValue0x015;
extern void NM_CanRxMessageAnalysis0x015(uint16 *pdat);

typedef struct
{
    uint16 msgMiss;
    uint16 msgUpd;
    uint16 msgNever;

    uint16 LTS_param_Kp_id;
    uint32 LTS_param_Ki_id;
    uint32 LTS_param_Kp_iq;
    uint16 LTS_param_Ki_iq;
}NM_LTS_DEBUG_VALUE_0x023_T;
extern NM_LTS_DEBUG_VALUE_0x023_T tNmRxLtsDebugValue0x023;
extern void NM_CanRxMessageAnalysis0x023(uint16 *pdat);
typedef struct
{
	uint16 msgMiss;
    uint16 msgUpd;
    uint16 msgNever;
	
    uint16 Protect_cpu_over_temp;
    uint16 Protect_swModule_over_temp;
    uint16 Protect_motor_1_over_temp;
    uint16 Protect_ctrl_board_over_temp;
    uint16 Protect_drive_board_over_temp;
}NM_LTS_DEBUG_VALUE_0x025_T;
extern NM_LTS_DEBUG_VALUE_0x025_T tNmRxLtsDebugValue0x025;
extern void NM_CanRxMessageAnalysis0x025(uint16 *pdat);

typedef struct
{
	uint16 msgMiss;
	uint16 msgUpd;
	uint16 msgNever;

    uint16 LTS_param_Ld;
    uint16 LTS_param_Lq;
    uint16 LTS_param_Phi;
    uint16 LTS_param_Rs;
    uint16 LTS_param_PWM_freq;
}NM_LTS_DEBUG_VALUE_0x026_T;
extern NM_LTS_DEBUG_VALUE_0x026_T tNmRxLtsDebugValue0x026;
extern void NM_CanRxMessageAnalysis0x026(uint16 *pdat);
/* Receive Message :0x027 */
typedef struct
{
    uint16 msgMiss;
    uint16 msgUpd;
    uint16 msgNever;

    uint16 Protect_under_voltage_value;
    uint16 Protect_over_voltage_value;
    uint16 Protect_over_current_value;
}NM_LTS_DEBUG_VALUE_0x027_T;
extern NM_LTS_DEBUG_VALUE_0x027_T tNmRxLtsDebugValue0x027;
extern void NM_CanRxMessageAnalysis0x027(uint16 *pdat);

typedef struct
{
    uint8 msgMiss;
    uint8 msgUpd;
    uint8 msgNever;

    uint16 OFFCAR_BFI_XCP_tx_Byte7;
    uint16 OFFCAR_BFI_XCP_tx_Byte6;
    uint16 OFFCAR_BFI_XCP_tx_Byte5;
    uint16 OFFCAR_BFI_XCP_tx_Byte4;
    uint16 OFFCAR_BFI_XCP_tx_Byte3;
    uint16 OFFCAR_BFI_XCP_tx_Byte2;
    uint16 OFFCAR_BFI_XCP_tx_Byte1;
    uint16 OFFCAR_BFI_XCP_tx_Byte0;
}NM_OFFCAR_BFI_XCP_0x0E0_T;
extern NM_OFFCAR_BFI_XCP_0x0E0_T tNmRxOffcarBfiXcp0x0E0;
extern void NM_CanRxMessageAnalysis0x0E0(uint16 *pdat);

typedef struct
{
	uint8 msgMiss;
	uint8 msgUpd;
	uint8 msgNever;
		
    uint16 DebugMuxData1;
    uint16 DebugMuxData2;
    uint16 DebugMuxData3;   
    uint16 DebugMuxData4;
}NM_DEBUG_MUX_DATA_0x0EC_T;
extern NM_DEBUG_MUX_DATA_0x0EC_T tNmRxDebugMuxData0x0EC;
extern void NM_CanRxMessageAnalysis0x0EC(uint16 *pdat);

typedef struct
{
    uint8 msgMiss;
    uint8 msgUpd;
    uint8 msgNever;

    uint16 OFFCAR_BFI_booload_tx_Byte7;
    uint16 OFFCAR_BFI_booload_tx_Byte6;
    uint16 OFFCAR_BFI_booload_tx_Byte5;
    uint16 OFFCAR_BFI_booload_tx_Byte4;
    uint16 OFFCAR_BFI_booload_tx_Byte3;
    uint16 OFFCAR_BFI_booload_tx_Byte2;
    uint16 OFFCAR_BFI_booload_tx_Byte1;
    uint16 OFFCAR_BFI_booload_tx_Byte0;
}NM_OFFCAR_BFI_FBL_0x0F0_T;
extern NM_OFFCAR_BFI_FBL_0x0F0_T tNmRxOffcarBfiFbl0x0F0;
extern void NM_CanRxMessageAnalysis0x0F0(uint16 *pdat);
/*=====================CAN 2 Tx Message=====================*/
typedef struct
{
    uint8 msgMiss;
    uint8 msgUpd;
    uint8 msgNever;

    int16 Debug_value_Rx_1_maxCurrA;
    int16 Debug_value_Rx_2_maxCurrB;
    int16 Debug_value_Rx_3_maxCurrC;
    int16 Debug_value_Rx_4;
    int16 Debug_value_Rx_5;
    int16 Debug_value_Rx_6;
}NM_FBI_DEBUG_VALUE_0x016_T;
extern NM_FBI_DEBUG_VALUE_0x016_T tNmTxFbiDebugValue0x016;
typedef struct
{
    uint8 msgMiss;
    uint8 msgUpd;
    uint8 msgNever;

    int16 BFI_torque_measured;
    int16 BFI_speed_measured;
    uint16 BFI_state_ISM;
    uint16 BFI_inverter_discharge_ST;
    uint16 BFI_ignition_ST;
    uint16 BFI_drive_mode_ST;
    uint16 BFI_direction_reference_ST;
    uint16 BFI_enable_inverter_ST;
    //TODO:???車豕?∩??㏒那?
    uint8 PCU_BFI_Weak_Mode_ST;
}NM_FBI_DRIVE_FB_0x020_T;
extern NM_FBI_DRIVE_FB_0x020_T tNmTxFbiDriveFb0x020;

typedef struct
{
    uint8 msgMiss;
    uint8 msgUpd;
    uint8 msgNever;

    float Ud_Fef;
    float Uq_Fef;
    float Ud_Ref;
    float Uq_Ref;
}NM_LTS_UD_UQ_OBS_0x022_T;
extern NM_LTS_UD_UQ_OBS_0x022_T tNmTxLtsUdUqAbs0x022;

typedef struct
{
    uint8 msgMiss;
    uint8 msgUpd;
    uint8 msgNever;

    int16 BFI_torque_pos_LIM;
    int32 BFI_torque_neg_LIM;
    uint16 LTS_modul_ratio;
    uint16 LTS_angle_offset;
}NM_BFI_DRIVE_LIMIT_0x024_T;
extern NM_BFI_DRIVE_LIMIT_0x024_T tNmTxBfiDriveLimit0x024;

typedef struct
{
    uint8 msgMiss;
    uint8 msgUpd;
    uint8 msgNever;

    int16 BFI_voltage_DC_bus;
    int16 BFI_current_DC_bus;
}NM_BFI_CROSS_CHECK_0x030_T;
extern NM_BFI_CROSS_CHECK_0x030_T tNmTxBfiCrossCheck0x030;

typedef struct
{
    uint8 msgMiss;
    uint8 msgUpd;
    uint8 msgNever;

    uint16 BFI_bus_undervoltage_ERR;
    uint16 BFI_bus_overvoltage_ERR;
    uint16 BFI_current_sensor_ERR;
    uint16 BFI_phase_overcurrent_ERR;
    uint16 BFI_module_short_circut_ERR;
    uint16 BFI_overspeed_ERR;
    uint16 BFI_direction_lockout_ERR;
    uint16 BFI_torque_lockout_ERR;
    uint16 BFI_system_overtemp_ERR;
    uint16 BFI_board_overtemp_ERR;
    uint16 BFI_module_overtemp_ERR;
    uint16 BFI_motor_overtemp_ERR;
    uint16 BFI_caps_discharge_timeout_ERR;
    uint16 BFI_caps_charge_timeout_ERR;
    uint16 BFI_board_undervoltage_ERR;
    uint16 BFI_board_overvoltage_ERR;

    uint16 BFI_resolver_ERR;
    uint16 BFI_SBC_ERR;
    uint16 BFI_ignition_ERR;
    uint16 BFI_CAN_TxError_ERR;
    uint16 BFI_CAN_timeout_ERR;
    uint16 BFI_CAN_CRC_ERR;
    uint16 BFI_CAN_counter_ERR;
    uint16 BFI_CAN_sequence_ERR;
    uint16 BFI_hardware_desatfault_ERR;
    uint16 BFI_hardware_overvoltage_ERR;
    uint16 BFI_hardware_overcurrent_ERR;
    uint16 BFI_foc_timing_ERR;
    uint16 BFI_foc_data_ERR;
    uint16 BFI_temp_sensor_ERR;
    uint16 BFI_setup_service_ERR;
    uint16 BFI_MRAM_ERR;

    uint16 BFI_can_timeout_ERR;
    uint16 BFI_LFADCM_ERR;
    uint16 BFI_over_currentoffset_C_ERR;
    uint16 BFI_over_currentoffset_B_ERR;
    uint16 BFI_over_currentoffset_A_ERR;
    uint16 BFI_RES_DOS;
}NM_BFI_ERROR_FLAG_0x060_T;
extern NM_BFI_ERROR_FLAG_0x060_T tNmTxBfiErrorFlag0x060;

typedef struct
{
    uint8 msgMiss;
    uint8 msgUpd;
    uint8 msgNever;

    int16 BFI_temp_cpu;
    int16 BFI_temp_IGBT_A;
    int16 BFI_temp_IGBT_B;
    int16 BFI_temp_IGBT_C;
    int16 BFI_temp_motor_1;
}NM_BFI_TEMP_1_0x0A0_T;
extern NM_BFI_TEMP_1_0x0A0_T tNmTxBfiTemp1_0x0A0;

typedef struct
{
    uint8 msgMiss;
    uint8 msgUpd;
    uint8 msgNever;

    uint16 BFI_temp_control_board;
    uint16 BFI_temp_drive_board;
}NM_BFI_TEMP_2_0x0A4_T;
extern NM_BFI_TEMP_2_0x0A4_T tNmTxBfiTemp2_0x0A4;

typedef struct
{
    uint8 msgMiss;
    uint8 msgUpd;
    uint8 msgNever;

    uint16 BFI_temp_coldplate_1;
    uint16 BFI_temp_coldplate_2;
    uint16 BFI_temp_air;
}NM_BFI_TEMP_3_0x0A8_T;
extern NM_BFI_TEMP_3_0x0A8_T tNmTxBfiTemp3_0x0A8;

typedef struct
{
    uint8 msgMiss;
    uint8 msgUpd;
    uint8 msgNever;

    uint16 BFI_XCP_rx_Byte7:8;
    uint16 BFI_XCP_rx_Byte6:8;
    uint16 BFI_XCP_rx_Byte5:8;
    uint16 BFI_XCP_rx_Byte4:8;
    uint16 BFI_XCP_rx_Byte3:8;
    uint16 BFI_XCP_rx_Byte2:8;
    uint16 BFI_XCP_rx_Byte1:8;
    uint16 BFI_XCP_rx_Byte0:8;
}NM_BFI_XCP_0x0E4_T;
extern NM_BFI_XCP_0x0E4_T tNmTxBfiXcp0x0E4;

typedef struct
{
    uint8 msgMiss;
    uint8 msgUpd;
    uint8 msgNever;
	
    uint16 BFI_swVersionData8;
    uint16 BFI_swVersionData7;
    uint16 BFI_swVersionData6;
    uint16 BFI_swVersionData5;
    uint16 BFI_swVersionData4;
    uint16 BFI_swVersionData3;
    uint16 BFI_swVersionData2;
    uint16 BFI_swVersionData1;
}NM_BFI_SW_VER_0x0F4_T;
extern NM_BFI_SW_VER_0x0F4_T tNmTxBfiSwVer0x0F4;

typedef struct
{
    uint8 msgMiss;
    uint8 msgUpd;
    uint8 msgNever;

    uint16 BFI_utilisation_ST;
    int16 BFI_current_phase_A;
    int32 BFI_current_phase_B;
    int32 BFI_current_phase_C;
    uint32 BFI_angle_measured;
}NM_BFI_DEBUG_SYS_FB_0x110_T;
extern NM_BFI_DEBUG_SYS_FB_0x110_T tNmTxBfiDebugSysFb0x110;
typedef struct
{
    uint8 msgMiss;
    uint8 msgUpd;
    uint8 msgNever;

    int16 BFI_current_id_commanded;
    int16 BFI_current_iq_commanded;
    int16 BFI_current_id_measured;
    int16 BFI_current_iq_measured;
}NM_BFI_DEBUG_CURRENT_0x120_T;
extern NM_BFI_DEBUG_CURRENT_0x120_T tNmTxBfiDebugCurrent0x120;
/* Transmit Message :0x170 */
typedef struct
{
    uint8 msgMiss;
    uint8 msgUpd;
    uint8 msgNever;

    uint16 BFI_BL_version_dev;
    uint16 BFI_version_info_MUX;
    uint16 BFI_version_info_serial_number_Byte5;
    uint16 BFI_version_info_serial_number_Byte4;
    uint16 BFI_version_info_serial_number_Byte3;
    uint16 BFI_version_info_serial_number_Byte2;
    uint16 BFI_version_info_serial_number_Byte1;
    uint16 BFI_version_info_serial_number_Byte0;
    uint16 BFI_dbc_version;
}NM_BFI_VERSION_INFO_0x170_T;
extern NM_BFI_VERSION_INFO_0x170_T tNmTxBfiVersionInfo0x170;

extern void NM_InitSendData(void);
#endif
