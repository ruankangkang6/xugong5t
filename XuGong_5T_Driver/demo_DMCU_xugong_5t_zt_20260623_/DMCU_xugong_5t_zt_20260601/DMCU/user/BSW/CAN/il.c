#include <string.h>
#include "def.h"
#include "can.h"
#include "uds.h"
#include "il.h"
#include "nm.h"
/*==========================CAN1 TX=========================*/
#if USER_MOTOR_TYPE	== MOTOR_TYPE_DRIVE
IL_DRVMCU_VCU1_0xCFF0008_U uIlTxDrvMcuVcu1_0xCFF0008;
IL_DRVMCU_VCU2_0xCFF0108_U uIlTxDrvMcuVcu2_0xCFF0108;
IL_DRVMCU_VCU3_0xCFF0208_U uIlTxDrvMcuVcu3_0xCFF0208;
IL_DRVMCU_VCU4_0xCFF0308_U uIlTxDrvMcuVcu4_0xCFF0308;
#elif USER_MOTOR_TYPE	== MOTOR_TYPE_LIFT
IL_LiftMCU_VCU1_0xCFF0009_U uIlTxLiftMcuVcu1_0xCFF0009;
IL_LiftMCU_VCU2_0xCFF0109_U uIlTxLiftMcuVcu2_0xCFF0109;
IL_LiftMCU_VCU3_0xCFF0209_U uIlTxLiftMcuVcu3_0xCFF0209;
IL_LiftMCU_VCU4_0xCFF0309_U uIlTxLiftMcuVcu4_0xCFF0309;
#else
IL_DRVMCU_VCU5_0xCFF0508_U uIlTxDrvMcu1Vcu5_0xCFF0508;
#endif
/*==========================CAN1 RX=========================*/
#if USER_MOTOR_TYPE	== MOTOR_TYPE_DRIVE
IL_VCU_DRVMCU1_0xCFF08EF_U uIlRxVcuDrvMcu1_0xCFF08EF;
IL_VCU_DRVMCU2_0xCFF18EF_U uIlRxVcuDrvMcu2_0xCFF18EF;
IL_VCU_DRVMCU3_0xCFF28EF_U uIlRxVcuDrvMcu3_0xCFF28EF;
#elif USER_MOTOR_TYPE	== MOTOR_TYPE_LIFT
IL_VCU_LiftMCU1_0xCFF09EF_U uIlRxVcuLiftMcu1_0xCFF09EF;
IL_VCU_LiftMCU2_0xCFF19EF_U uIlRxVcuLiftMcu2_0xCFF19EF;
IL_VCU_LiftMCU3_0xCFF29EF_U uIlRxVcuLiftMcu3_0xCFF29EF;
#else
#endif
/*==========================CAN2 TX=========================*/
IL_FBI_DEBUG_VALUE_0x016_U  uIlTxFbiDebugValue0x016;
IL_FBI_DRIVE_FB_0x020_U     uIlTxFbiDriveFb0x020;
IL_LTS_UD_UQ_OBS_0x022_U    uIlTxLtsUdUqAbs0x022;
IL_BFI_DRIVE_LIMIT_0x024_U  uIlTxBfiDriveLimit0x024;
IL_BFI_CROSS_CHECK_0x030_U  uIlTxBfiCrossCheck0x030;
IL_BFI_ERROR_FLAG_0x060_U   uIlTxBfiErrorFlag0x060;
IL_BFI_TEMP_1_0x0A0_U       uIlTxBfiTemp1_0x0A0;
IL_BFI_TEMP_2_0x0A4_U       uIlTxBfiTemp2_0x0A4;
IL_BFI_TEMP_3_0x0A8_U       uIlTxBfiTemp3_0x0A8;
IL_BFI_XCP_0x0E4_U          uIlTxBfiXcp0x0E4;
IL_BFI_SW_VER_0x0F4_U 		uIlTxBfiSwVer0x0F4;
IL_BFI_DEBUG_SYS_FB_0x110_U uIlTxBfiDebugSysFb0x110;
IL_BFI_DEBUG_CURRENT_0x120_U uIlTxBfiDebugCurrent0x120;
IL_BFI_VERSION_INFO_0x170_U uIlTxBfiVersionInfo0x170;
/*==========================CAN2 RX=========================*/
IL_PCU_BFI_DRV_CMD_0x010_U uIlRxPcuBfiDrvCmd0x010;
IL_PCU_BFI_DRV_ERR_0x014_U uIlRxPcuBfiDrvErr0x014;
IL_BFI_DEBUG_VALUE_0x015_U uIlRxBfiDebugVal0x015;
IL_LTS_DEBUG_VALUE_0x023_U uIlRxLtsDebugValue0x023;
IL_LTS_DEBUG_VALUE_0x025_U uIlRxLtsDebugValue0x025;
IL_LTS_DEBUG_VALUE_0x026_U uIlRxLtsDebugValue0x026;
IL_LTS_DEBUG_VALUE_0x027_U uIlRxLtsDebugValue0x027;
IL_OFFCAR_BFI_XCP_0x0E0_U  uIlRxOffcarBfiXcp0x0E0;
IL_DEBUG_MUX_DATA_0x0EC_U  uIlRxDebugMuxData0x0EC;
IL_OFFCAR_BFI_FBL_0x0F0_U  uIlRxOffcarBfiFbl0x0F0;

uint16 Can1TxMsgNum;
uint16 Can1RxMsgNum;
uint16 Can2TxMsgNum;
uint16 Can2RxMsgNum;

void IL_FillSendMessage0x016(void);
void IL_FillSendMessage0x020(void);
void IL_FillSendMessage0x022(void);
void IL_FillSendMessage0x024(void);
void IL_FillSendMessage0x030(void);
void IL_FillSendMessage0x060(void);
void IL_FillSendMessage0x0A0(void);
void IL_FillSendMessage0x0A4(void);
void IL_FillSendMessage0x0A8(void);
void IL_FillSendMessage0x0E4(void);
void IL_FillSendMessage0x0F4(void);
void IL_FillSendMessage0x110(void);
void IL_FillSendMessage0x120(void);
void IL_FillSendMessage0x170(void);
void IL_FillSendMessage0xCFF0008(void);
void IL_FillSendMessage0xCFF0009(void);
void IL_FillSendMessage0xCFF0109(void);
void IL_FillSendMessage0xCFF0209(void);
void IL_FillSendMessage0xCFF0309(void);

void IL_FillSendMessage0xCFF0108(void);
void IL_FillSendMessage0xCFF0208(void);
void IL_FillSendMessage0xCFF0308(void);
void IL_FillSendMessage0xCFF0508(void);

/***************CAN1 Rx Message***************/
const MSG_RX_LIST_T Can1RxMsgList[]={
#if USER_MOTOR_TYPE	== MOTOR_TYPE_DRIVE
		{0xCFF08EF, 10*5,(uint8 *)&uIlRxVcuDrvMcu1_0xCFF08EF,   &NM_CanRxMessageAnalysis0xCFF08EF},
		{0xCFF18EF, 50*5,(uint8 *)&uIlRxVcuDrvMcu2_0xCFF18EF,   &NM_CanRxMessageAnalysis0xCFF18EF},
		{0xCFF28EF, 50*5,(uint8 *)&uIlRxVcuDrvMcu3_0xCFF28EF,   &NM_CanRxMessageAnalysis0xCFF28EF},
#elif USER_MOTOR_TYPE	== MOTOR_TYPE_LIFT
		{0xCFF09EF, 10*5,(uint8 *)&uIlRxVcuLiftMcu1_0xCFF09EF,   &NM_CanRxMessageAnalysis0xCFF09EF},
        {0xCFF19EF, 50*5,(uint8 *)&uIlRxVcuLiftMcu2_0xCFF19EF,   &NM_CanRxMessageAnalysis0xCFF19EF},
        {0xCFF29EF, 50*5,(uint8 *)&uIlRxVcuLiftMcu3_0xCFF29EF,   &NM_CanRxMessageAnalysis0xCFF29EF},
#endif		
};
MSG_RX_STATE_T Can1RxMsgSta[sizeof(Can1RxMsgList)/sizeof(MSG_RX_LIST_T)];
/***************CAN1 Tx Message***************/
const MSG_TX_LIST_T Can1TxMsgList[]={
#if USER_MOTOR_TYPE	== MOTOR_TYPE_DRIVE
        {0xCFF0008,  10,(uint8 *)&uIlTxDrvMcuVcu1_0xCFF0008,  &IL_FillSendMessage0xCFF0008, &tNmTxDrvMcuVcu1_0xCFF0008.msgUpd},
        {0xCFF0108,  50,(uint8 *)&uIlTxDrvMcuVcu2_0xCFF0108,  &IL_FillSendMessage0xCFF0108, &tNmTxDrvMcuVcu2_0xCFF0108.msgUpd},
        {0xCFF0208,  50,(uint8 *)&uIlTxDrvMcuVcu3_0xCFF0208,  &IL_FillSendMessage0xCFF0208, &tNmTxDrvMcuVcu3_0xCFF0208.msgUpd},
        {0xCFF0308,1000,(uint8 *)&uIlTxDrvMcuVcu4_0xCFF0308,  &IL_FillSendMessage0xCFF0308, &tNmTxDrvMcuVcu4_0xCFF0308.msgUpd},
#elif USER_MOTOR_TYPE== MOTOR_TYPE_LIFT
        {0xCFF0009,  10,(uint8 *)&uIlTxLiftMcuVcu1_0xCFF0009, &IL_FillSendMessage0xCFF0009, &tNmTxLiftMcuVcu1_0xCFF0009.msgUpd},
        {0xCFF0109,  50,(uint8 *)&uIlTxLiftMcuVcu2_0xCFF0109, &IL_FillSendMessage0xCFF0109, &tNmTxLiftMcuVcu2_0xCFF0109.msgUpd},
        {0xCFF0209,  50,(uint8 *)&uIlTxLiftMcuVcu3_0xCFF0209, &IL_FillSendMessage0xCFF0209, &tNmTxLiftMcuVcu3_0xCFF0209.msgUpd},
        {0xCFF0309,1000,(uint8 *)&uIlTxLiftMcuVcu4_0xCFF0309, &IL_FillSendMessage0xCFF0309, &tNmTxLiftMcuVcu4_0xCFF0309.msgUpd},
#else
        {0xCFF0508,1000,(uint8 *)&uIlTxDrvMcu1Vcu5_0xCFF0508, &IL_FillSendMessage0xCFF0508, &tNmTxDrvMcu1Vcu5_0xCFF0508.msgUpd},
#endif        
};
uint16 Can1TxMsgSta[sizeof(Can1TxMsgList)/sizeof(MSG_TX_LIST_T)];

/***************CAN2 Rx Message***************/
const MSG_RX_LIST_T Can2RxMsgList[]={
        {0x010,  10*5,(uint8 *)&uIlRxPcuBfiDrvCmd0x010,   &NM_CanRxMessageAnalysis0x010},
		{0x014,     0,(uint8 *)&uIlRxPcuBfiDrvErr0x014,   &NM_CanRxMessageAnalysis0x014},
		{0x015,     0,(uint8 *)&uIlRxBfiDebugVal0x015,    &NM_CanRxMessageAnalysis0x015},
		{0x023,     0,(uint8 *)&uIlRxLtsDebugValue0x023,  &NM_CanRxMessageAnalysis0x023},
		{0x025,     0,(uint8 *)&uIlRxLtsDebugValue0x025,  &NM_CanRxMessageAnalysis0x025},
		{0x026,     0,(uint8 *)&uIlRxLtsDebugValue0x026,  &NM_CanRxMessageAnalysis0x026},
		{0x027,     0,(uint8 *)&uIlRxLtsDebugValue0x027,  &NM_CanRxMessageAnalysis0x027},
		{0x0E0,     0,(uint8 *)&uIlRxOffcarBfiXcp0x0E0,   &NM_CanRxMessageAnalysis0x0E0},
		{0x0EC,     0,(uint8 *)&uIlRxDebugMuxData0x0EC,   &NM_CanRxMessageAnalysis0x0EC},
		{0x0F0,     0,(uint8 *)&uIlRxOffcarBfiFbl0x0F0,   &NM_CanRxMessageAnalysis0x0F0},
};
MSG_RX_STATE_T Can2RxMsgSta[sizeof(Can2RxMsgList)/sizeof(MSG_RX_LIST_T)];
/***************CAN2 Tx Message***************/
const MSG_TX_LIST_T Can2TxMsgList[]={\
        {0x016,  10,(uint8 *)&uIlTxFbiDebugValue0x016, &IL_FillSendMessage0x016, &tNmTxFbiDebugValue0x016.msgUpd},
        {0x020,  10,(uint8 *)&uIlTxFbiDriveFb0x020,    &IL_FillSendMessage0x020, &tNmTxFbiDriveFb0x020.msgUpd},
        {0x022,  10,(uint8 *)&uIlTxLtsUdUqAbs0x022,    &IL_FillSendMessage0x022, &tNmTxLtsUdUqAbs0x022.msgUpd},
        {0x024,1000,(uint8 *)&uIlTxBfiDriveLimit0x024, &IL_FillSendMessage0x024, &tNmTxBfiDriveLimit0x024.msgUpd},
        {0x030,  10,(uint8 *)&uIlTxBfiCrossCheck0x030, &IL_FillSendMessage0x030, &tNmTxBfiCrossCheck0x030.msgUpd},
        {0x060, 500,(uint8 *)&uIlTxBfiErrorFlag0x060,  &IL_FillSendMessage0x060, &tNmTxBfiErrorFlag0x060.msgUpd},
        {0x0A0, 100,(uint8 *)&uIlTxBfiTemp1_0x0A0,     &IL_FillSendMessage0x0A0, &tNmTxBfiTemp1_0x0A0.msgUpd},
        {0x0A4, 100,(uint8 *)&uIlTxBfiTemp2_0x0A4,     &IL_FillSendMessage0x0A4, &tNmTxBfiTemp2_0x0A4.msgUpd},
        {0x0A8, 100,(uint8 *)&uIlTxBfiTemp3_0x0A8,     &IL_FillSendMessage0x0A8, &tNmTxBfiTemp3_0x0A8.msgUpd},
        {0x0E4,1000,(uint8 *)&uIlTxBfiXcp0x0E4,        &IL_FillSendMessage0x0E4, &tNmTxBfiXcp0x0E4.msgUpd},
        {0x0F4,1000,(uint8 *)&uIlTxBfiSwVer0x0F4,      &IL_FillSendMessage0x0F4, &tNmTxBfiSwVer0x0F4.msgUpd},
        {0x110,  10,(uint8 *)&uIlTxBfiDebugSysFb0x110, &IL_FillSendMessage0x110, &tNmTxBfiDebugSysFb0x110.msgUpd},
        {0x120,  10,(uint8 *)&uIlTxBfiDebugCurrent0x120,&IL_FillSendMessage0x120,&tNmTxBfiDebugCurrent0x120.msgUpd},
        {0x170,1000,(uint8 *)&uIlTxBfiVersionInfo0x170,&IL_FillSendMessage0x170, &tNmTxBfiVersionInfo0x170.msgUpd},
};
uint16 Can2TxMsgSta[sizeof(Can2TxMsgList)/sizeof(MSG_TX_LIST_T)];

void IL_FillSendMessage0x016(void)
{
    uIlTxFbiDebugValue0x016.dat.Debug_value_Rx_1_maxCurrA_H = (tNmTxFbiDebugValue0x016.Debug_value_Rx_1_maxCurrA>>3)&0x00FF;
    uIlTxFbiDebugValue0x016.dat.Debug_value_Rx_1_maxCurrA_L = (tNmTxFbiDebugValue0x016.Debug_value_Rx_1_maxCurrA>>0)&0x0007;
    uIlTxFbiDebugValue0x016.dat.Debug_value_Rx_2_maxCurrB_H = (tNmTxFbiDebugValue0x016.Debug_value_Rx_2_maxCurrB>>6)&0x001F;
    uIlTxFbiDebugValue0x016.dat.Debug_value_Rx_2_maxCurrB_L = (tNmTxFbiDebugValue0x016.Debug_value_Rx_2_maxCurrB>>0)&0x003F;
    uIlTxFbiDebugValue0x016.dat.Debug_value_Rx_3_maxCurrC_H = (tNmTxFbiDebugValue0x016.Debug_value_Rx_3_maxCurrC>>9)&0x0003;
    uIlTxFbiDebugValue0x016.dat.Debug_value_Rx_3_maxCurrC_M = (tNmTxFbiDebugValue0x016.Debug_value_Rx_3_maxCurrC>>1)&0x00FF;
    uIlTxFbiDebugValue0x016.dat.Debug_value_Rx_3_maxCurrC_L = (tNmTxFbiDebugValue0x016.Debug_value_Rx_3_maxCurrC>>0)&0x0001;
    uIlTxFbiDebugValue0x016.dat.Debug_value_Rx_4_H = (tNmTxFbiDebugValue0x016.Debug_value_Rx_4>>4)&0x007F;
    uIlTxFbiDebugValue0x016.dat.Debug_value_Rx_4_L = (tNmTxFbiDebugValue0x016.Debug_value_Rx_4>>0)&0x000F;
    uIlTxFbiDebugValue0x016.dat.Debug_value_Rx_5_H = (tNmTxFbiDebugValue0x016.Debug_value_Rx_5>>6)&0x000F;
    uIlTxFbiDebugValue0x016.dat.Debug_value_Rx_5_L = (tNmTxFbiDebugValue0x016.Debug_value_Rx_5>>0)&0x003F;
    uIlTxFbiDebugValue0x016.dat.Debug_value_Rx_6_H = (tNmTxFbiDebugValue0x016.Debug_value_Rx_6>>8)&0x0003;
    uIlTxFbiDebugValue0x016.dat.Debug_value_Rx_6_L = (tNmTxFbiDebugValue0x016.Debug_value_Rx_6>>0)&0x00FF;
}
void IL_FillSendMessage0x020(void)
{
    uIlTxFbiDriveFb0x020.dat.BFI_torque_measured_H = (tNmTxFbiDriveFb0x020.BFI_torque_measured>>8)&0x00FF;
    uIlTxFbiDriveFb0x020.dat.BFI_torque_measured_L = (tNmTxFbiDriveFb0x020.BFI_torque_measured>>0)&0x00FF;
    uIlTxFbiDriveFb0x020.dat.BFI_speed_measured_H  = (tNmTxFbiDriveFb0x020.BFI_speed_measured>>8)&0x00FF;
    uIlTxFbiDriveFb0x020.dat.BFI_speed_measured_L  = (tNmTxFbiDriveFb0x020.BFI_speed_measured>>0)&0x00FF;
    uIlTxFbiDriveFb0x020.dat.BFI_state_ISM         = tNmTxFbiDriveFb0x020.BFI_state_ISM;
    uIlTxFbiDriveFb0x020.dat.BFI_inverter_discharge_ST  = tNmTxFbiDriveFb0x020.BFI_inverter_discharge_ST;
    uIlTxFbiDriveFb0x020.dat.BFI_ignition_ST            = tNmTxFbiDriveFb0x020.BFI_ignition_ST;
    uIlTxFbiDriveFb0x020.dat.BFI_drive_mode_ST          = tNmTxFbiDriveFb0x020.BFI_drive_mode_ST;
    uIlTxFbiDriveFb0x020.dat.BFI_direction_reference_ST = tNmTxFbiDriveFb0x020.BFI_direction_reference_ST;
    uIlTxFbiDriveFb0x020.dat.BFI_enable_inverter_ST     = tNmTxFbiDriveFb0x020.BFI_enable_inverter_ST;
    uIlTxFbiDriveFb0x020.dat.COUNTER++;
    uIlTxFbiDriveFb0x020.dat.PCU_BFI_Weak_Mode_ST     = tNmTxFbiDriveFb0x020.PCU_BFI_Weak_Mode_ST;
}
void IL_FillSendMessage0x022(void)
{
    int16 temp_val;
    temp_val = tNmTxLtsUdUqAbs0x022.Ud_Fef * 10;
    uIlTxLtsUdUqAbs0x022.dat.Ud_Fef_H = (temp_val>>8)&0x00FF;
    uIlTxLtsUdUqAbs0x022.dat.Ud_Fef_L = (temp_val>>0)&0x00FF;
    temp_val = tNmTxLtsUdUqAbs0x022.Ud_Ref * 10;
    uIlTxLtsUdUqAbs0x022.dat.Ud_Ref_H = (temp_val>>8)&0x00FF;
    uIlTxLtsUdUqAbs0x022.dat.Ud_Ref_L = (temp_val>>0)&0x00FF;
    temp_val = tNmTxLtsUdUqAbs0x022.Uq_Fef * 10;
    uIlTxLtsUdUqAbs0x022.dat.Uq_Fef_H = (temp_val>>8)&0x00FF;
    uIlTxLtsUdUqAbs0x022.dat.Uq_Fef_L = (temp_val>>0)&0x00FF;
    temp_val = tNmTxLtsUdUqAbs0x022.Uq_Ref * 10;
    uIlTxLtsUdUqAbs0x022.dat.Uq_Ref_H = (temp_val>>8)&0x00FF;
    uIlTxLtsUdUqAbs0x022.dat.Uq_Ref_L = (temp_val>>0)&0x00FF;
}
void IL_FillSendMessage0x024(void)
{
    uIlTxBfiDriveLimit0x024.dat.BFI_torque_neg_LIM_H = (tNmTxBfiDriveLimit0x024.BFI_torque_neg_LIM>>12)&0x0003;
    uIlTxBfiDriveLimit0x024.dat.BFI_torque_neg_LIM_M = (tNmTxBfiDriveLimit0x024.BFI_torque_neg_LIM>>4)&0x00FF;
    uIlTxBfiDriveLimit0x024.dat.BFI_torque_neg_LIM_L = (tNmTxBfiDriveLimit0x024.BFI_torque_neg_LIM>>0)&0x000F;
    uIlTxBfiDriveLimit0x024.dat.BFI_torque_pos_LIM_H = (tNmTxBfiDriveLimit0x024.BFI_torque_pos_LIM>>6)&0x00FF;
    uIlTxBfiDriveLimit0x024.dat.BFI_torque_pos_LIM_L = (tNmTxBfiDriveLimit0x024.BFI_torque_pos_LIM>>0)&0x003F;

    uIlTxBfiDriveLimit0x024.dat.LTS_modul_ratio_H   = (tNmTxBfiDriveLimit0x024.LTS_modul_ratio>>8)&0x000F;
    uIlTxBfiDriveLimit0x024.dat.LTS_modul_ratio_L   = (tNmTxBfiDriveLimit0x024.LTS_modul_ratio>>0)&0x00FF;
    uIlTxBfiDriveLimit0x024.dat.LTS_angle_offset_H  = (tNmTxBfiDriveLimit0x024.LTS_angle_offset>>4)&0x00FF;
    uIlTxBfiDriveLimit0x024.dat.LTS_angle_offset_L  = (tNmTxBfiDriveLimit0x024.LTS_angle_offset>>0)&0x000F;
}
void IL_FillSendMessage0x030(void)
{
    uIlTxBfiCrossCheck0x030.dat.BFI_current_DC_bus_H = (tNmTxBfiCrossCheck0x030.BFI_current_DC_bus>>8)&0x00FF;
    uIlTxBfiCrossCheck0x030.dat.BFI_current_DC_bus_L = (tNmTxBfiCrossCheck0x030.BFI_current_DC_bus>>0)&0x00FF;
    uIlTxBfiCrossCheck0x030.dat.BFI_voltage_DC_bus_H = (tNmTxBfiCrossCheck0x030.BFI_voltage_DC_bus>>8)&0x007F;
    uIlTxBfiCrossCheck0x030.dat.BFI_voltage_DC_bus_L = (tNmTxBfiCrossCheck0x030.BFI_voltage_DC_bus>>0)&0x00FF;
    uIlTxBfiCrossCheck0x030.dat.COUNTER++;
}
void IL_FillSendMessage0x060(void)
{
    uIlTxBfiErrorFlag0x060.dat.BFI_bus_undervoltage_ERR = tNmTxBfiErrorFlag0x060.BFI_bus_undervoltage_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_bus_overvoltage_ERR = tNmTxBfiErrorFlag0x060.BFI_bus_overvoltage_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_current_sensor_ERR = tNmTxBfiErrorFlag0x060.BFI_current_sensor_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_phase_overcurrent_ERR = tNmTxBfiErrorFlag0x060.BFI_phase_overcurrent_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_module_short_circut_ERR = tNmTxBfiErrorFlag0x060.BFI_module_short_circut_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_overspeed_ERR = tNmTxBfiErrorFlag0x060.BFI_overspeed_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_direction_lockout_ERR = tNmTxBfiErrorFlag0x060.BFI_direction_lockout_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_torque_lockout_ERR = tNmTxBfiErrorFlag0x060.BFI_torque_lockout_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_system_overtemp_ERR = tNmTxBfiErrorFlag0x060.BFI_system_overtemp_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_board_overtemp_ERR = tNmTxBfiErrorFlag0x060.BFI_board_overtemp_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_module_overtemp_ERR = tNmTxBfiErrorFlag0x060.BFI_module_overtemp_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_motor_overtemp_ERR = tNmTxBfiErrorFlag0x060.BFI_motor_overtemp_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_caps_discharge_timeout_ERR = tNmTxBfiErrorFlag0x060.BFI_caps_discharge_timeout_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_caps_charge_timeout_ERR = tNmTxBfiErrorFlag0x060.BFI_caps_charge_timeout_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_board_undervoltage_ERR = tNmTxBfiErrorFlag0x060.BFI_board_undervoltage_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_board_overvoltage_ERR = tNmTxBfiErrorFlag0x060.BFI_board_overvoltage_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_resolver_ERR = tNmTxBfiErrorFlag0x060.BFI_resolver_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_SBC_ERR = tNmTxBfiErrorFlag0x060.BFI_SBC_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_ignition_ERR = tNmTxBfiErrorFlag0x060.BFI_ignition_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_CAN_TxError_ERR = tNmTxBfiErrorFlag0x060.BFI_CAN_TxError_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_CAN_timeout_ERR = tNmTxBfiErrorFlag0x060.BFI_CAN_timeout_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_CAN_CRC_ERR = tNmTxBfiErrorFlag0x060.BFI_CAN_CRC_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_CAN_counter_ERR = tNmTxBfiErrorFlag0x060.BFI_CAN_counter_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_CAN_sequence_ERR = tNmTxBfiErrorFlag0x060.BFI_CAN_sequence_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_hardware_desatfault_ERR = tNmTxBfiErrorFlag0x060.BFI_hardware_desatfault_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_hardware_overvoltage_ERR = tNmTxBfiErrorFlag0x060.BFI_hardware_overvoltage_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_hardware_overcurrent_ERR = tNmTxBfiErrorFlag0x060.BFI_hardware_overcurrent_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_foc_timing_ERR = tNmTxBfiErrorFlag0x060.BFI_foc_timing_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_foc_data_ERR = tNmTxBfiErrorFlag0x060.BFI_foc_data_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_temp_sensor_ERR = tNmTxBfiErrorFlag0x060.BFI_temp_sensor_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_setup_service_ERR = tNmTxBfiErrorFlag0x060.BFI_setup_service_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_MRAM_ERR = tNmTxBfiErrorFlag0x060.BFI_MRAM_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_can_timeout_ERR = tNmTxBfiErrorFlag0x060.BFI_can_timeout_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_LFADCM_ERR = tNmTxBfiErrorFlag0x060.BFI_LFADCM_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_over_currentoffset_C_ERR = tNmTxBfiErrorFlag0x060.BFI_over_currentoffset_C_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_over_currentoffset_B_ERR = tNmTxBfiErrorFlag0x060.BFI_over_currentoffset_B_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_over_currentoffset_A_ERR = tNmTxBfiErrorFlag0x060.BFI_over_currentoffset_A_ERR;
    uIlTxBfiErrorFlag0x060.dat.BFI_RES_DOS = tNmTxBfiErrorFlag0x060.BFI_RES_DOS;
    uIlTxBfiErrorFlag0x060.dat.COUNTER++;
}

void IL_FillSendMessage0x0A0(void)
{
    uIlTxBfiTemp1_0x0A0.dat.BFI_temp_cpu_H    = (tNmTxBfiTemp1_0x0A0.BFI_temp_cpu>>2)&0x00FF;
    uIlTxBfiTemp1_0x0A0.dat.BFI_temp_cpu_L    = (tNmTxBfiTemp1_0x0A0.BFI_temp_cpu>>0)&0x0003;
    uIlTxBfiTemp1_0x0A0.dat.BFI_temp_IGBT_A_H = (tNmTxBfiTemp1_0x0A0.BFI_temp_IGBT_A>>4)&0x003F;
    uIlTxBfiTemp1_0x0A0.dat.BFI_temp_IGBT_A_L = (tNmTxBfiTemp1_0x0A0.BFI_temp_IGBT_A>>0)&0x000F;
    uIlTxBfiTemp1_0x0A0.dat.BFI_temp_IGBT_B_H = (tNmTxBfiTemp1_0x0A0.BFI_temp_IGBT_B>>6)&0x000F;
    uIlTxBfiTemp1_0x0A0.dat.BFI_temp_IGBT_B_L = (tNmTxBfiTemp1_0x0A0.BFI_temp_IGBT_B>>0)&0x003F;
    uIlTxBfiTemp1_0x0A0.dat.BFI_temp_IGBT_C_H = (tNmTxBfiTemp1_0x0A0.BFI_temp_IGBT_C>>8)&0x0003;
    uIlTxBfiTemp1_0x0A0.dat.BFI_temp_IGBT_C_L = (tNmTxBfiTemp1_0x0A0.BFI_temp_IGBT_C>>0)&0x00FF;
    uIlTxBfiTemp1_0x0A0.dat.BFI_temp_motor_1_H= (tNmTxBfiTemp1_0x0A0.BFI_temp_motor_1>>2)&0x00FF;
    uIlTxBfiTemp1_0x0A0.dat.BFI_temp_motor_1_L= (tNmTxBfiTemp1_0x0A0.BFI_temp_motor_1>>0)&0x0003;
    uIlTxBfiTemp1_0x0A0.dat.COUNTER++;
}
void IL_FillSendMessage0x0A4(void)
{
    uIlTxBfiTemp2_0x0A4.dat.BFI_temp_control_board_H    = (tNmTxBfiTemp2_0x0A4.BFI_temp_control_board>>2)&0x00FF;
    uIlTxBfiTemp2_0x0A4.dat.BFI_temp_control_board_L    = (tNmTxBfiTemp2_0x0A4.BFI_temp_control_board>>0)&0x0003;
    uIlTxBfiTemp2_0x0A4.dat.BFI_temp_drive_board_H    = (tNmTxBfiTemp2_0x0A4.BFI_temp_drive_board>>4)&0x003F;
    uIlTxBfiTemp2_0x0A4.dat.BFI_temp_drive_board_L    = (tNmTxBfiTemp2_0x0A4.BFI_temp_drive_board>>0)&0x000F;
    uIlTxBfiTemp2_0x0A4.dat.COUNTER++;
}
void IL_FillSendMessage0x0A8(void)
{
    uIlTxBfiTemp3_0x0A8.dat.BFI_temp_coldplate_1_H  = (tNmTxBfiTemp3_0x0A8.BFI_temp_coldplate_1>>6)&0x000F;
    uIlTxBfiTemp3_0x0A8.dat.BFI_temp_coldplate_1_L  = (tNmTxBfiTemp3_0x0A8.BFI_temp_coldplate_1>>0)&0x003F;
    uIlTxBfiTemp3_0x0A8.dat.BFI_temp_coldplate_2_H  = (tNmTxBfiTemp3_0x0A8.BFI_temp_coldplate_2>>6)&0x000F;
    uIlTxBfiTemp3_0x0A8.dat.BFI_temp_coldplate_2_L  = (tNmTxBfiTemp3_0x0A8.BFI_temp_coldplate_2>>0)&0x003F;
    uIlTxBfiTemp3_0x0A8.dat.BFI_temp_air_H          = (tNmTxBfiTemp3_0x0A8.BFI_temp_air>>6)&0x000F;
    uIlTxBfiTemp3_0x0A8.dat.BFI_temp_air_L          = (tNmTxBfiTemp3_0x0A8.BFI_temp_air>>0)&0x003F;
    uIlTxBfiTemp3_0x0A8.dat.COUNTER++;
}
void IL_FillSendMessage0x0E4(void)
{
    uIlTxBfiXcp0x0E4.dat.BFI_XCP_rx_Byte0  = tNmTxBfiXcp0x0E4.BFI_XCP_rx_Byte0;
    uIlTxBfiXcp0x0E4.dat.BFI_XCP_rx_Byte1  = tNmTxBfiXcp0x0E4.BFI_XCP_rx_Byte1;
    uIlTxBfiXcp0x0E4.dat.BFI_XCP_rx_Byte2  = tNmTxBfiXcp0x0E4.BFI_XCP_rx_Byte2;
    uIlTxBfiXcp0x0E4.dat.BFI_XCP_rx_Byte3  = tNmTxBfiXcp0x0E4.BFI_XCP_rx_Byte3;
    uIlTxBfiXcp0x0E4.dat.BFI_XCP_rx_Byte4  = tNmTxBfiXcp0x0E4.BFI_XCP_rx_Byte4;
    uIlTxBfiXcp0x0E4.dat.BFI_XCP_rx_Byte5  = tNmTxBfiXcp0x0E4.BFI_XCP_rx_Byte5;
    uIlTxBfiXcp0x0E4.dat.BFI_XCP_rx_Byte6  = tNmTxBfiXcp0x0E4.BFI_XCP_rx_Byte6;
    uIlTxBfiXcp0x0E4.dat.BFI_XCP_rx_Byte7  = tNmTxBfiXcp0x0E4.BFI_XCP_rx_Byte7;
}
void IL_FillSendMessage0x0F4(void)
{
    uIlTxBfiSwVer0x0F4.dat.BFI_swVersionData1  = tNmTxBfiSwVer0x0F4.BFI_swVersionData1;
    uIlTxBfiSwVer0x0F4.dat.BFI_swVersionData2  = tNmTxBfiSwVer0x0F4.BFI_swVersionData2;
    uIlTxBfiSwVer0x0F4.dat.BFI_swVersionData3  = tNmTxBfiSwVer0x0F4.BFI_swVersionData3;
    uIlTxBfiSwVer0x0F4.dat.BFI_swVersionData4  = tNmTxBfiSwVer0x0F4.BFI_swVersionData4;
    uIlTxBfiSwVer0x0F4.dat.BFI_swVersionData5  = tNmTxBfiSwVer0x0F4.BFI_swVersionData5;
    uIlTxBfiSwVer0x0F4.dat.BFI_swVersionData6  = tNmTxBfiSwVer0x0F4.BFI_swVersionData6;
    uIlTxBfiSwVer0x0F4.dat.BFI_swVersionData7  = tNmTxBfiSwVer0x0F4.BFI_swVersionData7;
    uIlTxBfiSwVer0x0F4.dat.BFI_swVersionData8  = tNmTxBfiSwVer0x0F4.BFI_swVersionData8;
}

void IL_FillSendMessage0x110(void)
{
    uIlTxBfiDebugSysFb0x110.dat.BFI_angle_measured_H  = (tNmTxBfiDebugSysFb0x110.BFI_angle_measured>>9)&0x0007F;
    uIlTxBfiDebugSysFb0x110.dat.BFI_angle_measured_M  = (tNmTxBfiDebugSysFb0x110.BFI_angle_measured>>1)&0x00FF;
    uIlTxBfiDebugSysFb0x110.dat.BFI_angle_measured_L  = (tNmTxBfiDebugSysFb0x110.BFI_angle_measured>>0)&0x0001;
    uIlTxBfiDebugSysFb0x110.dat.BFI_current_phase_A_H = (tNmTxBfiDebugSysFb0x110.BFI_current_phase_A>>7)&0x00FF;
    uIlTxBfiDebugSysFb0x110.dat.BFI_current_phase_A_L = (tNmTxBfiDebugSysFb0x110.BFI_current_phase_A>>0)&0x007F;
    uIlTxBfiDebugSysFb0x110.dat.BFI_current_phase_B_H = (tNmTxBfiDebugSysFb0x110.BFI_current_phase_B>>14)&0x0001;
    uIlTxBfiDebugSysFb0x110.dat.BFI_current_phase_B_M = (tNmTxBfiDebugSysFb0x110.BFI_current_phase_B>>6)&0x00FF;
    uIlTxBfiDebugSysFb0x110.dat.BFI_current_phase_B_L = (tNmTxBfiDebugSysFb0x110.BFI_current_phase_B>>0)&0x003F;
    uIlTxBfiDebugSysFb0x110.dat.BFI_current_phase_C_H = (tNmTxBfiDebugSysFb0x110.BFI_current_phase_C>>13)&0x0003;
    uIlTxBfiDebugSysFb0x110.dat.BFI_current_phase_C_M = (tNmTxBfiDebugSysFb0x110.BFI_current_phase_C>>5)&0x00FF;
    uIlTxBfiDebugSysFb0x110.dat.BFI_current_phase_C_L = (tNmTxBfiDebugSysFb0x110.BFI_current_phase_C>>0)&0x001F;
    uIlTxBfiDebugSysFb0x110.dat.BFI_utilisation_ST    = tNmTxBfiDebugSysFb0x110.BFI_utilisation_ST&0x007F;
}
void IL_FillSendMessage0x120(void)
{
    uIlTxBfiDebugCurrent0x120.dat.BFI_current_id_commanded_H = (tNmTxBfiDebugCurrent0x120.BFI_current_id_commanded>>8)&0x00FF;
    uIlTxBfiDebugCurrent0x120.dat.BFI_current_id_commanded_L = (tNmTxBfiDebugCurrent0x120.BFI_current_id_commanded>>0)&0x00FF;
    uIlTxBfiDebugCurrent0x120.dat.BFI_current_id_measured_H = (tNmTxBfiDebugCurrent0x120.BFI_current_id_measured>>8)&0x00FF;
    uIlTxBfiDebugCurrent0x120.dat.BFI_current_id_measured_L = (tNmTxBfiDebugCurrent0x120.BFI_current_id_measured>>0)&0x00FF;
    uIlTxBfiDebugCurrent0x120.dat.BFI_current_iq_commanded_H = (tNmTxBfiDebugCurrent0x120.BFI_current_iq_commanded>>8)&0x00FF;
    uIlTxBfiDebugCurrent0x120.dat.BFI_current_iq_commanded_L = (tNmTxBfiDebugCurrent0x120.BFI_current_iq_commanded>>0)&0x00FF;
    uIlTxBfiDebugCurrent0x120.dat.BFI_current_iq_measured_H = (tNmTxBfiDebugCurrent0x120.BFI_current_iq_measured>>8)&0x00FF;
    uIlTxBfiDebugCurrent0x120.dat.BFI_current_iq_measured_L = (tNmTxBfiDebugCurrent0x120.BFI_current_iq_measured>>0)&0x00FF;
}
void IL_FillSendMessage0x170(void)
{
    tNmTxBfiVersionInfo0x170.BFI_BL_version_dev = 0;
    tNmTxBfiVersionInfo0x170.BFI_version_info_MUX=1;
    tNmTxBfiVersionInfo0x170.BFI_version_info_serial_number_Byte5=PLATFORM_CODE;
    tNmTxBfiVersionInfo0x170.BFI_version_info_serial_number_Byte4=VERSION_TYPE;
    tNmTxBfiVersionInfo0x170.BFI_version_info_serial_number_Byte3=PUBLISH_VER;
    tNmTxBfiVersionInfo0x170.BFI_version_info_serial_number_Byte2=DEBUG_VER;
    tNmTxBfiVersionInfo0x170.BFI_version_info_serial_number_Byte1=0;
    tNmTxBfiVersionInfo0x170.BFI_version_info_serial_number_Byte0=0;
    tNmTxBfiVersionInfo0x170.BFI_dbc_version=0;

    uIlTxBfiVersionInfo0x170.dat.BFI_BL_version_dev = tNmTxBfiVersionInfo0x170.BFI_BL_version_dev;
    uIlTxBfiVersionInfo0x170.dat.BFI_dbc_version = tNmTxBfiVersionInfo0x170.BFI_dbc_version;
    uIlTxBfiVersionInfo0x170.dat.BFI_version_info_MUX = tNmTxBfiVersionInfo0x170.BFI_version_info_MUX;
    uIlTxBfiVersionInfo0x170.dat.BFI_version_info_serial_number_Byte0 = tNmTxBfiVersionInfo0x170.BFI_version_info_serial_number_Byte0;
    uIlTxBfiVersionInfo0x170.dat.BFI_version_info_serial_number_Byte1 = tNmTxBfiVersionInfo0x170.BFI_version_info_serial_number_Byte1;
    uIlTxBfiVersionInfo0x170.dat.BFI_version_info_serial_number_Byte2 = tNmTxBfiVersionInfo0x170.BFI_version_info_serial_number_Byte2;
    uIlTxBfiVersionInfo0x170.dat.BFI_version_info_serial_number_Byte3 = tNmTxBfiVersionInfo0x170.BFI_version_info_serial_number_Byte3;
    uIlTxBfiVersionInfo0x170.dat.BFI_version_info_serial_number_Byte4 = tNmTxBfiVersionInfo0x170.BFI_version_info_serial_number_Byte4;
    uIlTxBfiVersionInfo0x170.dat.BFI_version_info_serial_number_Byte5 = tNmTxBfiVersionInfo0x170.BFI_version_info_serial_number_Byte5;
}
#if USER_MOTOR_TYPE == MOTOR_TYPE_DRIVE
void IL_FillSendMessage0xCFF0008(void)
{
    uIlTxDrvMcuVcu1_0xCFF0008.dat.DriveMCU_CurrentHV    = (tNmTxDrvMcuVcu1_0xCFF0008.DriveMCU_CurrentHV *10) + 10000;
    uIlTxDrvMcuVcu1_0xCFF0008.dat.DriveMCU_OutputTorq = tNmTxDrvMcuVcu1_0xCFF0008.DriveMCU_OutputTorq + 1023;
    uIlTxDrvMcuVcu1_0xCFF0008.dat.DriveMCU_Speed        = tNmTxDrvMcuVcu1_0xCFF0008.DriveMCU_Speed + 32767;
    uIlTxDrvMcuVcu1_0xCFF0008.dat.DriveMCU_State        = tNmTxDrvMcuVcu1_0xCFF0008.DriveMCU_State;

    uIlTxDrvMcuVcu1_0xCFF0008.dat.LifeCounter_L1++;
}
void IL_FillSendMessage0xCFF0108(void)
{
    uIlTxDrvMcuVcu2_0xCFF0108.dat.DriveMCU_MinTorq  = tNmTxDrvMcuVcu2_0xCFF0108.DriveMCU_MinTorq + 1023;
    uIlTxDrvMcuVcu2_0xCFF0108.dat.DriveMCU_MaxTorq  = tNmTxDrvMcuVcu2_0xCFF0108.DriveMCU_MaxTorq + 1023;
    uIlTxDrvMcuVcu2_0xCFF0108.dat.DriveMCU_MotorTemp    = tNmTxDrvMcuVcu2_0xCFF0108.DriveMCU_MotorTemp + 40;
    uIlTxDrvMcuVcu2_0xCFF0108.dat.DriveMCU_IgbtTemp     = tNmTxDrvMcuVcu2_0xCFF0108.DriveMCU_IgbtTemp + 40;
    uIlTxDrvMcuVcu2_0xCFF0108.dat.DriveMCU_EnvTemp  = tNmTxDrvMcuVcu2_0xCFF0108.DriveMCU_EnvTemp + 40;
    uIlTxDrvMcuVcu2_0xCFF0108.dat.DriveMCU_RollBackActive = tNmTxDrvMcuVcu2_0xCFF0108.DriveMCU_RollBackActive;
    uIlTxDrvMcuVcu2_0xCFF0108.dat.DriveCounter_L2++;
}
void IL_FillSendMessage0xCFF0208(void)
{
    uIlTxDrvMcuVcu3_0xCFF0208.dat.DriveMCU_VoltageHV        = (tNmTxDrvMcuVcu3_0xCFF0208.DriveMCU_VoltageHV * 10) + 10000;
    uIlTxDrvMcuVcu3_0xCFF0208.dat.DriveMCU_VoltageLV        = tNmTxDrvMcuVcu3_0xCFF0208.DriveMCU_VoltageLV * 2;
    uIlTxDrvMcuVcu3_0xCFF0208.dat.DriveMCU_FaultCode        = tNmTxDrvMcuVcu3_0xCFF0208.DriveMCU_FaultCode;
    uIlTxDrvMcuVcu3_0xCFF0208.dat.DriveMCU_FaultLevel   = tNmTxDrvMcuVcu3_0xCFF0208.DriveMCU_FaultLevel;
    uIlTxDrvMcuVcu3_0xCFF0208.dat.DriveMCU_IgbtEnaFeedBack= tNmTxDrvMcuVcu3_0xCFF0208.DriveMCU_IgbtEnaFeedBack;
    uIlTxDrvMcuVcu3_0xCFF0208.dat.DriveMCU_PhaseCurrent     = tNmTxDrvMcuVcu3_0xCFF0208.DriveMCU_PhaseCurrent;
    uIlTxDrvMcuVcu3_0xCFF0208.dat.DriveMCU_ShutdownReq  = tNmTxDrvMcuVcu3_0xCFF0208.DriveMCU_ShutdownReq;
}
void IL_FillSendMessage0xCFF0308(void)
{
    uIlTxDrvMcuVcu4_0xCFF0308.dat.DriveMCU1_SWV_HardwareNum  = tNmTxDrvMcuVcu4_0xCFF0308.DriveMCU1_SWV_HardwareNum;
    uIlTxDrvMcuVcu4_0xCFF0308.dat.DriveMCU1_SWV_Kind         = tNmTxDrvMcuVcu4_0xCFF0308.DriveMCU1_SWV_Kind;
    uIlTxDrvMcuVcu4_0xCFF0308.dat.DriveMCU1_SWV_MaxPowerMotor= tNmTxDrvMcuVcu4_0xCFF0308.DriveMCU1_SWV_MaxPowerMotor;
    uIlTxDrvMcuVcu4_0xCFF0308.dat.DriveMCU1_SWV_PartSNum     = tNmTxDrvMcuVcu4_0xCFF0308.DriveMCU1_SWV_PartSNum;
    uIlTxDrvMcuVcu4_0xCFF0308.dat.DriveMCU1_SWV_SoftwareDay  = tNmTxDrvMcuVcu4_0xCFF0308.DriveMCU1_SWV_SoftwareDay;
    uIlTxDrvMcuVcu4_0xCFF0308.dat.DriveMCU1_SWV_SoftwareMonth= tNmTxDrvMcuVcu4_0xCFF0308.DriveMCU1_SWV_SoftwareMonth;
    uIlTxDrvMcuVcu4_0xCFF0308.dat.DriveMCU1_SWV_SoftwareYear = tNmTxDrvMcuVcu4_0xCFF0308.DriveMCU1_SWV_SoftwareYear;
    uIlTxDrvMcuVcu4_0xCFF0308.dat.DriveMCU1_SWV_SoftwarNum   = tNmTxDrvMcuVcu4_0xCFF0308.DriveMCU1_SWV_SoftwarNum;
}
#elif USER_MOTOR_TYPE == MOTOR_TYPE_LIFT
void IL_FillSendMessage0xCFF0009(void)
{
	uIlTxLiftMcuVcu1_0xCFF0009.dat.LiftMCU_CurrentHV 	= (tNmTxLiftMcuVcu1_0xCFF0009.LiftMCU_CurrentHV * 10) + 10000;
	uIlTxLiftMcuVcu1_0xCFF0009.dat.LiftMCU_OutputTorq  = tNmTxLiftMcuVcu1_0xCFF0009.LiftMCU_OutputTorq + 1023;
	uIlTxLiftMcuVcu1_0xCFF0009.dat.LiftMCU_Speed 	    = tNmTxLiftMcuVcu1_0xCFF0009.LiftMCU_Speed + 32767;
	uIlTxLiftMcuVcu1_0xCFF0009.dat.LiftMCU_State 	    = tNmTxLiftMcuVcu1_0xCFF0009.LiftMCU_State;
	
	uIlTxLiftMcuVcu1_0xCFF0009.dat.LifeCounter_L1++;
}
void IL_FillSendMessage0xCFF0109(void)
{
    uIlTxLiftMcuVcu2_0xCFF0109.dat.LiftMCU_EnvTemp  = tNmTxLiftMcuVcu2_0xCFF0109.LiftMCU_EnvTemp + 40;
    uIlTxLiftMcuVcu2_0xCFF0109.dat.LiftMCU_IgbtTemp  = tNmTxLiftMcuVcu2_0xCFF0109.LiftMCU_IgbtTemp + 40;
    uIlTxLiftMcuVcu2_0xCFF0109.dat.LiftMCU_MotorTemp  = tNmTxLiftMcuVcu2_0xCFF0109.LiftMCU_MotorTemp + 40;
    uIlTxLiftMcuVcu2_0xCFF0109.dat.LiftMCU_MaxTorq  = tNmTxLiftMcuVcu2_0xCFF0109.LiftMCU_MaxTorq + 1023;
    uIlTxLiftMcuVcu2_0xCFF0109.dat.LiftMCU_MinTorq  = tNmTxLiftMcuVcu2_0xCFF0109.LiftMCU_MinTorq + 1023;

    uIlTxLiftMcuVcu2_0xCFF0109.dat.LifeCounter_L2++;
}
void IL_FillSendMessage0xCFF0209(void)
{
    uIlTxLiftMcuVcu3_0xCFF0209.dat.LiftMCU_VoltageHV  = (tNmTxLiftMcuVcu3_0xCFF0209.LiftMCU_VoltageHV * 10) + 10000;
    uIlTxLiftMcuVcu3_0xCFF0209.dat.LiftMCU_VoltageLV  = tNmTxLiftMcuVcu3_0xCFF0209.LiftMCU_VoltageLV * 2;
    uIlTxLiftMcuVcu3_0xCFF0209.dat.LiftMCU_FaultCode  = tNmTxLiftMcuVcu3_0xCFF0209.LiftMCU_FaultCode;
    uIlTxLiftMcuVcu3_0xCFF0209.dat.LiftMCU_FaultLevel  = tNmTxLiftMcuVcu3_0xCFF0209.LiftMCU_FaultLevel;
    uIlTxLiftMcuVcu3_0xCFF0209.dat.LiftMCU_IgbtEnaFeedBack = tNmTxLiftMcuVcu3_0xCFF0209.LiftMCU_IgbtEnaFeedBack;
    uIlTxLiftMcuVcu3_0xCFF0209.dat.LiftMCU_PhaseCurrent  = tNmTxLiftMcuVcu3_0xCFF0209.LiftMCU_PhaseCurrent;
    uIlTxLiftMcuVcu3_0xCFF0209.dat.LiftMCU_ShutdownReq  = tNmTxLiftMcuVcu3_0xCFF0209.LiftMCU_ShutdownReq;
}
void IL_FillSendMessage0xCFF0309(void)
{
    uIlTxLiftMcuVcu4_0xCFF0309.dat.SWV_HardwareNum  = tNmTxLiftMcuVcu4_0xCFF0309.SWV_HardwareNum;
    uIlTxLiftMcuVcu4_0xCFF0309.dat.SWV_SoftwareDay  = tNmTxLiftMcuVcu4_0xCFF0309.SWV_SoftwareDay;
    uIlTxLiftMcuVcu4_0xCFF0309.dat.SWV_Kind         = tNmTxLiftMcuVcu4_0xCFF0309.SWV_Kind;
    uIlTxLiftMcuVcu4_0xCFF0309.dat.SWV_MaxPowerMotor= tNmTxLiftMcuVcu4_0xCFF0309.SWV_MaxPowerMotor;
    uIlTxLiftMcuVcu4_0xCFF0309.dat.SWV_PartSNum     = tNmTxLiftMcuVcu4_0xCFF0309.SWV_PartSNum;
    uIlTxLiftMcuVcu4_0xCFF0309.dat.SWV_SoftwarNum   = tNmTxLiftMcuVcu4_0xCFF0309.SWV_SoftwarNum;
    uIlTxLiftMcuVcu4_0xCFF0309.dat.SWV_SoftwareMonth= tNmTxLiftMcuVcu4_0xCFF0309.SWV_SoftwareMonth;
    uIlTxLiftMcuVcu4_0xCFF0309.dat.SWV_SoftwareYear = tNmTxLiftMcuVcu4_0xCFF0309.SWV_SoftwareYear;
}

#endif
#if 0
void IL_FillSendMessage0xCFF0508(void)
{
	uIlTxDrvMcu1Vcu5_0xCFF0508.dat.DriveMCU1_WorkHour_H  = (tNmTxDrvMcu1Vcu5_0xCFF0508.DriveMCU1_WorkHour>>16)&0x00FF;
	uIlTxDrvMcu1Vcu5_0xCFF0508.dat.DriveMCU1_WorkHour_M  = (tNmTxDrvMcu1Vcu5_0xCFF0508.DriveMCU1_WorkHour>>8)&0x00FF;
	uIlTxDrvMcu1Vcu5_0xCFF0508.dat.DriveMCU1_WorkHour_L  = (tNmTxDrvMcu1Vcu5_0xCFF0508.DriveMCU1_WorkHour>>0)&0x00FF;
}
#endif


void IL_Can1MessageRxHandle(uint32 can_id, uint16 *pmsg)
{
	uint16 i,j;
	for(i=0;i<Can1RxMsgNum;i++)
	{
		if(can_id==Can1RxMsgList[i].msgID)
		{
			Can1RxMsgSta[i].msgUpd = 1;
			for(j=0;j<4;j++)
			{
				Can1RxMsgList[i].pmsg[j] = pmsg[j];
			}
			break;
		}
	}
}
void IL_Can1SendMessageProgress(void)
{
	uint16 i;
	for(i=0;i<Can1TxMsgNum;i++)
	{
		Can1TxMsgSta[i]+=5;
		if(Can1TxMsgList[i].sndTi==0)	//event frame
		{
			if(*(Can1TxMsgList[i].pmsgUpd)==1)
			{
				if(Can1TxMsgList[i].msgFun!=NULL)
				{
					Can1TxMsgList[i].msgFun();
				}
			}
		}
		else if(Can1TxMsgSta[i]>=Can1TxMsgList[i].sndTi)
		{
			Can1TxMsgSta[i] = 0;
			if(Can1TxMsgList[i].msgFun!=NULL)
			{
				Can1TxMsgList[i].msgFun();
				*(Can1TxMsgList[i].pmsgUpd) = 1;
			}
		}
		else if(Can1TxMsgList[i].sndTi==0xFFFF)
		{

		}
	}
}
void IL_Can1SendMessageToBus(void)
{
	uint16 i;
	for(i=0;i<Can1TxMsgNum;i++)
	{
		if(*(Can1TxMsgList[i].pmsgUpd)==1)
		{
			CAN_CanaSendMessage(Can1TxMsgList[i].msgID,Can1TxMsgList[i].pmsg,8);
            *(Can1TxMsgList[i].pmsgUpd) = 0;
            break;
		}
	}
}
void IL_Can1ReceiveMessageProggress(void)
{
	uint16 i;
	for(i=0;i<Can1RxMsgNum;i++)
	{
		Can1RxMsgSta[i].msgCnt+=5;
		if(Can1RxMsgSta[i].msgUpd==1)
		{
			Can1RxMsgSta[i].msgCnt = 0;
			if(Can1RxMsgList[i].msgFun!=NULL)
			{
				Can1RxMsgList[i].msgFun(Can1RxMsgList[i].pmsg);
			}
			Can1RxMsgSta[i].msgUpd = 0;
		}
		else
		{
			if(Can1RxMsgSta[i].msgCnt>=Can1RxMsgList[i].maxTi)
			{
			    Can1RxMsgSta[i].msgCnt = 0;
				if(Can1RxMsgList[i].msgFun!=NULL)
				{
					Can1RxMsgList[i].msgFun(NULL);
				}
			}
		}
	}
}
void IL_Can2MessageRxHandle(uint32 can_id, uint16 *pmsg)
{
	uint16 i,j;
	for(i=0;i<Can2RxMsgNum;i++)
	{
		if(can_id==Can2RxMsgList[i].msgID)
		{
			Can2RxMsgSta[i].msgUpd = 1;
			for(j=0;j<4;j++)
			{
				Can2RxMsgList[i].pmsg[j] = pmsg[j];
			}
			//break;
		}
	}
}

void IL_Can2SendMessageProgress(void)
{
	uint16 i;

	for(i=0;i<Can2TxMsgNum;i++)
	{
		Can2TxMsgSta[i]+=5;
		if(Can2TxMsgList[i].sndTi==0)	//event frame
		{
			if(*(Can2TxMsgList[i].pmsgUpd)==1)
			{
				if(Can2TxMsgList[i].msgFun!=NULL)
				{
					Can2TxMsgList[i].msgFun();
				}
			}
		}
		else if(Can2TxMsgSta[i]>=Can2TxMsgList[i].sndTi)	//cycle frame
		{
			Can2TxMsgSta[i] = 0;
			if(Can2TxMsgList[i].msgFun!=NULL)
			{
				Can2TxMsgList[i].msgFun();
				*(Can2TxMsgList[i].pmsgUpd) = 1;
			}
		}
		else 
		{

		}
	}
}
void IL_Can2SendMessageToBus(void)
{
	uint16 i;
	for(i=0;i<Can2TxMsgNum;i++)
	{
		if(*(Can2TxMsgList[i].pmsgUpd)==1)
		{
			CAN_CanbSendMessage(Can2TxMsgList[i].msgID,Can2TxMsgList[i].pmsg,8);
			*(Can2TxMsgList[i].pmsgUpd) = 0;
			break;
		}
	}
}
void IL_Can2ReceiveMessageProggress(void)
{
	uint16 i;
	for(i=0;i<Can2RxMsgNum;i++)
	{
		Can2RxMsgSta[i].msgCnt+=5;
		if(Can2RxMsgSta[i].msgUpd==1)
		{
			Can2RxMsgSta[i].msgCnt = 0;
			if(Can2RxMsgList[i].msgFun!=NULL)
			{
				Can2RxMsgList[i].msgFun(Can2RxMsgList[i].pmsg);
			}
			Can2RxMsgSta[i].msgUpd = 0;
		}
		else
		{
			if(Can2RxMsgSta[i].msgCnt>=Can2RxMsgList[i].maxTi)
			{
				if(Can2RxMsgList[i].msgFun!=NULL)
				{
					Can2RxMsgList[i].msgFun(NULL);
				}
			}
		}

	}
}
uint16 IL_GetCan1TxMsgNum(void)
{
    return sizeof(Can1TxMsgList) / sizeof(MSG_TX_LIST_T);
}
uint16 IL_GetCan1RxMsgNum(void)
{
    return sizeof(Can1RxMsgList) / sizeof(MSG_RX_LIST_T);
}

void IL_InitTask(void)
{
	Can1TxMsgNum = IL_GetCan1TxMsgNum();
	Can1RxMsgNum = IL_GetCan1RxMsgNum();
	Can2TxMsgNum = sizeof(Can2TxMsgList) / sizeof(MSG_TX_LIST_T);
	Can2RxMsgNum = sizeof(Can2RxMsgList) / sizeof(MSG_RX_LIST_T);

	NM_InitSendData();
}

void IL_MainTask(void)
{

	IL_Can1ReceiveMessageProggress();
	IL_Can2ReceiveMessageProggress();
	if(tUdsSrv.msgSendDisable==0)
	{
		IL_Can1SendMessageProgress();
		IL_Can2SendMessageProgress();
	}

}
