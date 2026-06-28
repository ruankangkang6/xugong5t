/*
 * mdl_sw_timer_task.c
 *
 *  Created on: 20250805
 *      Author: vboxuser
 */

#include "math.h"
#include "mdl_sw_timer_task.h"
#include "timerDelay.h"
#include "motor_main.h"
#include "foc.h"
#include "hcm.h"
#include "mdl_ism.h"
#include "mdl_can.h"
#include "mdl_curr_mon.h"
#include "mdl_temp.h"
#include "mdl_errorCtrl.h"
#include "bsp_res_ad2s1210.h"
#include "freq_adjust.h"
#include "drive_motor_ctrl.h"
#include "mdl_car.h"

#include "uds.h"
#include "tp.h"
#include "il.h"
#include "nm.h"
#include "nvm.h"
#include "SoftScope.h"
#include "xcp.h"

#define MDL_SW_TIMER_TASK_CAN_BSW_PRD         (5000U)
#define MDL_SW_TIMER_TASK_CAN_FILL_SIGNAL_PRD (5000U)
#define MDL_SW_TIMER_TASK_CAN_READ_SIGNAL_PRD (5000U)
#define MDL_SW_TIMER_TASK_NVM_BSW_PRD 		  (10000U)

#define MDL_SW_TIMER_TASK_FREQ_ADJUST_PRD (10000U)

uint16 test27 = 0;
void mdl_sw_timer_task_can_bsw(void);
void mdl_sw_timer_task_nvm_bsw(void);

void mdl_sw_timer_task_can_writeTxSignal(void);
void mdl_sw_timer_task_can_readRxSignal(void);
void mdl_sw_timer_task_FreqAdjust(void);
void mdl_sw_timer_task_can_UdsMessage(void);
void Motor_outPut_DebugValue(void);
void MCU_DebugValueRead(void);


#pragma CODE_SECTION(mdl_sw_timer_task, ".TI.ramfunc");
void mdl_sw_timer_task(void)
{
    mdl_sw_timer_task_can_bsw();
//
    mdl_sw_timer_task_can_writeTxSignal();

    mdl_sw_timer_task_can_readRxSignal();

    mdl_sw_timer_task_FreqAdjust();

    mdl_sw_timer_task_can_UdsMessage();
	mdl_sw_timer_task_nvm_bsw();
}
void mdl_sw_timer_task_nvm_bsw(void)
{
    static uint32 startTime = 0;
    static uint16 step = 0;
    ERR_E err = ERR_OK;

    switch (step)
    {
    case 0://初始化
        startTime = ExtDep_TimerCounter_Get();

        step = 1;
        break;
    
    case 1:
        if (TRUE == TimeDealy_STM_checkTimeout(startTime, MDL_SW_TIMER_TASK_NVM_BSW_PRD, &err))
        {
            startTime = ExtDep_TimerCounter_Get();
			NVM_MainTask();
        }
        break;
    default:
        break;
    }
}
void mdl_sw_timer_task_can_bsw(void)
{
    static uint32 startTime = 0;
    static uint16 step = 0;
    ERR_E err = ERR_OK;

    switch (step)
    {
    case 0://初始化
        startTime = ExtDep_TimerCounter_Get();

        TP_InitTask();
        step = 1;
        break;
    
    case 1:
        if (TRUE == TimeDealy_STM_checkTimeout(startTime, MDL_SW_TIMER_TASK_CAN_BSW_PRD, &err))
        {
        	startTime = ExtDep_TimerCounter_Get();
            //CanIL_vMainFunction();//5ms

            IL_MainTask();
//            GpioDataRegs.GPATOGGLE.bit.GPIO23 = 1;
//            GpioDataRegs.GPATOGGLE.bit.GPIO18 = 1;
        }
        TP_MainTask();
        break;
    default:
        break;
    }
}

#pragma CODE_SECTION(mdl_sw_timer_task_can_writeTxSignal, ".TI.ramfunc");
void mdl_sw_timer_task_can_writeTxSignal(void)
{
    static uint32 startTime = 0;
    static uint16 step = 0;
    ERR_E err = ERR_OK;

    switch (step)
    {
    case 0://初始化
        startTime = ExtDep_TimerCounter_Get();

        step = 1;
        break;
    
    case 1:
        if (TRUE == TimeDealy_STM_checkTimeout(startTime, MDL_SW_TIMER_TASK_CAN_FILL_SIGNAL_PRD, &err))
        {
            Motor_outPut_DebugValue();//5ms

            startTime = ExtDep_TimerCounter_Get();
        }
        break;
    default:
        break;
    }
}

#pragma CODE_SECTION(mdl_sw_timer_task_can_readRxSignal, ".TI.ramfunc");
void mdl_sw_timer_task_can_readRxSignal(void)
{
    static uint32 startTime = 0;
    static uint16 step = 0;
    ERR_E err = ERR_OK;

    switch (step)
    {
    case 0://初始化
        startTime = ExtDep_TimerCounter_Get();

        step = 1;
        break;
    
    case 1:
        if (TRUE == TimeDealy_STM_checkTimeout(startTime, MDL_SW_TIMER_TASK_CAN_READ_SIGNAL_PRD, &err))
        {
            MCU_DebugValueRead();//5ms

            startTime = ExtDep_TimerCounter_Get();
        }
        break;
    default:
        break;
    }
}

#pragma CODE_SECTION(mdl_sw_timer_task_can_UdsMessage, ".TI.ramfunc");
void mdl_sw_timer_task_can_UdsMessage(void)
{
    static uint32 startTime = 0;
    static uint16 step = 0;
    ERR_E err = ERR_OK;

    switch (step)
    {
    case 0://初始化
        startTime = ExtDep_TimerCounter_Get();
        UDS_InitTask();
        step = 1;
        break;

    case 1:
        if (TRUE == TimeDealy_STM_checkTimeout(startTime, MDL_SW_TIMER_TASK_CAN_READ_SIGNAL_PRD, &err))
        {
            UDS_MainTask();//5ms

            startTime = ExtDep_TimerCounter_Get();
        }
        XCP_MainTask();
        break;
    default:
        break;
    }
}
/*********************************************************************************************************//**
 * @brief Function used to output motor control variable and parameter.
 *************************************************************************************************************
 * @param  [out]           *err - pointer to error handling parameter
 * @return No return value.
 *************************************************************************************************************
 * @exception 
 *************************************************************************************************************
 * @author
 * @date   2019-07-23
 *************************************************************************************************************/
extern uint8 FILED_WEAKEN_FLAG;
extern uint16 initFlag;
extern FOC_handle_S   FOC_mHandle;
extern uint16 ISMtimeout;
extern uint16 early;
extern uint16 clearFlag;
extern Uint16 spiFIFOtest;
extern float gSpeedCmd;
extern float32 spdCmd;
extern float32 SpeedCmdLoopPreUsed;
extern int Flag[4];
extern uint16 stepTorque;
extern uint16 lockFlag[3];
extern int vcuFlag[6];
extern float32 torque_cmd;
extern sint16 SpdNegFlag;

int read_idx = 0;
int total_points = 0;
int count = 0;
int SoftScopeRunningState = 0;
int CountTemp = 0;

void Motor_outPut_DebugValue(void)
{
    FOC_feedback_S *focFedBack_temp;
    CURR_VT_MON_LOG *currMon_temp;
    MtrTemp_Switch* MtrTemp_State;
    ERR_E tempErrLocal;
//    boolean dirCmd_ref = 0;
    uint32 errarray = 0;
    HCM_calib_errs_U    currCalibErrs;

    errarray = getErrArrayAll();

    focFedBack_temp = FOC_getFeedbackPointer();
    currMon_temp = MDL_CURR_outPutValue();
    MtrTemp_State = MDL_MtrTempSwitch_Feedback();
    currCalibErrs = HCM_getCurrCalibErrors();

//    #if MDL_CAR_IN_USE == TRUE
//    dirCmd_ref = FOC_getdirection();
//    #endif

//    MotorLock_State *pMotorLock;
//    pMotorLock = MDL_motor_lock_getMotorLockPointer();

//	tNmTxBfiDebugCurrent0x120.BFI_current_id_commanded = ((sint16) (focFedBack_temp->idRef * BFI_CURRENT_ID_COMMANDED_FACTR_MULT));
//	tNmTxBfiDebugCurrent0x120.BFI_current_iq_commanded = ((sint16) (focFedBack_temp->iqRef * BFI_CURRENT_IQ_COMMANDED_FACTR_MULT));
//	tNmTxBfiDebugCurrent0x120.BFI_current_id_measured  = (sint16) (focFedBack_temp->idMeas * BFI_CURRENT_ID_MEASURED_FACTR_MULT);
//    tNmTxBfiDebugCurrent0x120.BFI_current_iq_measured  = (sint16) (focFedBack_temp->iqMeas * BFI_CURRENT_IQ_MEASURED_FACTR_MULT);


	tNmTxBfiDebugCurrent0x120.BFI_current_id_commanded = ((sint16) (HiProCurloopStuct.ID.RefFinal * BFI_CURRENT_ID_COMMANDED_FACTR_MULT));
	tNmTxBfiDebugCurrent0x120.BFI_current_iq_commanded = ((sint16) (HiProCurloopStuct.IQ.RefFinal * BFI_CURRENT_IQ_COMMANDED_FACTR_MULT));
	tNmTxBfiDebugCurrent0x120.BFI_current_id_measured  = (sint16) (HiProCurloopStuct.ID.Fdb * BFI_CURRENT_ID_MEASURED_FACTR_MULT);
    tNmTxBfiDebugCurrent0x120.BFI_current_iq_measured  = (sint16) (HiProCurloopStuct.IQ.Fdb * BFI_CURRENT_IQ_MEASURED_FACTR_MULT);


    tNmTxBfiCrossCheck0x030.BFI_current_DC_bus = (sint16) (focFedBack_temp->iDc * BFI_CURRENT_DC_BUS_FACTR_MULT);
    tNmTxBfiCrossCheck0x030.BFI_voltage_DC_bus = (uint16) (focFedBack_temp->vDc * BFI_VOLTAGE_DC_BUS_FACTR_MULT);
    tNmTxBfiDebugSysFb0x110.BFI_angle_measured = (uint16) (/*focFedBack_temp->angle*/0.01f * 1.0f/CtrlPeriod * BFI_ANGLE_MEASURED_FACTR_MULT);
//    tNmTxBfiDebugSysFb0x110.BFI_current_phase_A = ((sint16) (HiProCurloopStuct.AutoFluxWeakenPara.ModulationRatioRaw * 100.0 * BFI_CURRENT_PHASE_B_FACTR_MULT));//(focFedBack_temp->iA * BFI_CURRENT_PHASE_A_FACTR_MULT));
//    tNmTxBfiDebugSysFb0x110.BFI_current_phase_B = ((sint16) (HiProCurloopStuct.ID.FdbFil * BFI_CURRENT_PHASE_B_FACTR_MULT));
//    tNmTxBfiDebugSysFb0x110.BFI_current_phase_C = ((sint16) (HiProCurloopStuct.IQ.FdbFil * BFI_CURRENT_PHASE_C_FACTR_MULT));
//    tNmTxBfiDebugSysFb0x110.BFI_current_phase_A = (sint16) (vcuFlag[0] * BFI_CURRENT_PHASE_A_FACTR_MULT);
//    tNmTxBfiDebugSysFb0x110.BFI_current_phase_B = (sint16) (vcuFlag[1] * BFI_CURRENT_PHASE_B_FACTR_MULT);
//    tNmTxBfiDebugSysFb0x110.BFI_current_phase_C = (sint16) (MDL_TEMP_getTemp(MDL_TEMP_sensor_KSI,&errLocal) * BFI_CURRENT_PHASE_C_FACTR_MULT);

    tNmTxBfiDebugSysFb0x110.BFI_utilisation_ST = 0;

//    tNmTxFbiDebugValue0x016.Debug_value_Rx_1_maxCurrA((sint16) currMon_temp->maxCurrentA);
//    tNmTxFbiDebugValue0x016.Debug_value_Rx_1_maxCurrA(initFlag);
//    tNmTxFbiDebugValue0x016.Debug_value_Rx_1_maxCurrA = stepTorque;
//    tNmTxFbiDebugValue0x016.Debug_value_Rx_1_maxCurrA(FOC_mHandle.Parameter.PwmFreq );
//    tNmTxFbiDebugValue0x016.Debug_value_Rx_1_maxCurrA(FOC_mHandle.controlValues.module_ratio_cal);
//    tNmTxFbiDebugValue0x016.Debug_value_Rx_1_maxCurrA(MDL_ERRCTRL_getSysFault());
//    tNmTxFbiDebugValue0x016.Debug_value_Rx_1_maxCurrA(G_FaultReg);
//    tNmTxFbiDebugValue0x016.Debug_value_Rx_1_maxCurrA(Motor_DebugInOut.DebugIn.CurrentFltThres_Ena);
//    tNmTxFbiDebugValue0x016.Debug_value_Rx_2_maxCurrB((sint16) currMon_temp->maxCurrentB);
//    tNmTxFbiDebugValue0x016.Debug_value_Rx_3_maxCurrC((sint16) currMon_temp->maxCurrentC);
//    tNmTxFbiDebugValue0x016.Debug_value_Rx_2_maxCurrB((sint16) (errarray & 0x7FF));
//    tNmTxFbiDebugValue0x016.Debug_value_Rx_2_maxCurrB = (sint16) (spiFIFOtest & 0x7FF);

//    CanIL_vSetDebug_value_Rx_3_maxCurrC(Motor_DebugInOut.DebugIn.CurrentFltThres_Ena);


    // 3. 数据导出
    if (g_scope.mode == MODE_STOPPED && SoftScopeRunningState == 0) {
        read_idx = Scope_GetReadStartIndex();
        total_points = PRE_TRIGGER_LEN + POST_TRIGGER_LEN;
        count = 0;
        SoftScopeRunningState = 1;
        CountTemp = 0;
    }




    //运行中，获取并发送数组数据
    if(SoftScopeRunningState == 1){

    	CountTemp++;
    	if(CountTemp > 1){

            //计算点数，全部发后重置
            if(count < total_points){
                count++;

        		CountTemp = 0;

    			// 从起始点顺序读取
    			tNmTxFbiDebugValue0x016.Debug_value_Rx_1_maxCurrA = g_scope.buffer[0][read_idx];
    			tNmTxFbiDebugValue0x016.Debug_value_Rx_2_maxCurrB = g_scope.buffer[1][read_idx];
    			tNmTxFbiDebugValue0x016.Debug_value_Rx_3_maxCurrC = g_scope.buffer[2][read_idx];
    			tNmTxFbiDebugValue0x016.Debug_value_Rx_4 = g_scope.buffer[3][read_idx];
    			tNmTxFbiDebugValue0x016.Debug_value_Rx_5 = g_scope.buffer[4][read_idx] * 0.5f;
    			tNmTxFbiDebugValue0x016.Debug_value_Rx_6 = g_scope.buffer[5][read_idx] * 0.5f;

//    			tNmTxFbiDebugValue0x016.msgUpd = 1;

    			tNmTxBfiDebugSysFb0x110.BFI_current_phase_A = ((sint16) (g_scope.buffer[6][read_idx] * BFI_CURRENT_PHASE_B_FACTR_MULT));
    			tNmTxBfiDebugSysFb0x110.BFI_current_phase_B = ((sint16) (g_scope.buffer[7][read_idx] * BFI_CURRENT_PHASE_B_FACTR_MULT));
//    			tNmTxBfiDebugSysFb0x110.BFI_current_phase_C = ((sint16) (g_scope.buffer[8][read_idx] * BFI_CURRENT_PHASE_C_FACTR_MULT));

    			//更新下个索引
    			read_idx = (read_idx + 1) % SCOPE_MAX_LENGTH;

            }
            else{

                //重置示波器
                read_idx = 0;
                count = 0;
                SoftScopeRunningState = 0;
                trigger4scope = 0;
                Scope_SetMode(MODE_WAIT_TRIGGER);

            }
    	}
    }
    else{
//


//        tNmTxFbiDebugValue0x016.Debug_value_Rx_1_maxCurrA = taskcount4;
//        tNmTxFbiDebugValue0x016.Debug_value_Rx_2_maxCurrB = 0;
//        tNmTxFbiDebugValue0x016.Debug_value_Rx_3_maxCurrC = 0;
//        tNmTxFbiDebugValue0x016.Debug_value_Rx_4 = 0;
//        tNmTxFbiDebugValue0x016.Debug_value_Rx_5 = 0;
//        tNmTxFbiDebugValue0x016.Debug_value_Rx_6 = 0;
//
//		tNmTxBfiDebugSysFb0x110.BFI_current_phase_A = ((sint16) (taskcount1 * BFI_CURRENT_PHASE_B_FACTR_MULT));
//		tNmTxBfiDebugSysFb0x110.BFI_current_phase_B = ((sint16) (taskcount2 * BFI_CURRENT_PHASE_B_FACTR_MULT));
//		tNmTxBfiDebugSysFb0x110.BFI_current_phase_C = ((sint16) (taskcount3 * BFI_CURRENT_PHASE_C_FACTR_MULT));

        tNmTxFbiDebugValue0x016.Debug_value_Rx_1_maxCurrA = 0;
        tNmTxFbiDebugValue0x016.Debug_value_Rx_2_maxCurrB = 0;
        tNmTxFbiDebugValue0x016.Debug_value_Rx_3_maxCurrC = 0;
        tNmTxFbiDebugValue0x016.Debug_value_Rx_4 = 0;
        tNmTxFbiDebugValue0x016.Debug_value_Rx_5 = 0;
        tNmTxFbiDebugValue0x016.Debug_value_Rx_6 = 0;

        tNmTxBfiDebugSysFb0x110.BFI_current_phase_A = ((sint16) (0 * BFI_CURRENT_PHASE_B_FACTR_MULT));
        tNmTxBfiDebugSysFb0x110.BFI_current_phase_B = ((sint16) (0 * BFI_CURRENT_PHASE_B_FACTR_MULT));

    }
    tNmTxBfiDebugSysFb0x110.BFI_current_phase_C = ((sint16) (mdl_ForkliftCtrl.speedCommandRef * 0.1 * BFI_CURRENT_PHASE_C_FACTR_MULT));


    tNmTxFbiDriveFb0x020.BFI_direction_reference_ST = focFedBack_temp->direction;
    tNmTxFbiDriveFb0x020.BFI_drive_mode_ST = focFedBack_temp->mode;
    tNmTxFbiDriveFb0x020.BFI_enable_inverter_ST = focFedBack_temp->enabled;
    tNmTxFbiDriveFb0x020.BFI_ignition_ST = MDL_ISM_getIgnStatus();
    tNmTxFbiDriveFb0x020.BFI_inverter_discharge_ST = MDL_ISM_getDischargeStatus();
    tNmTxFbiDriveFb0x020.BFI_speed_measured = (sint16) (focFedBack_temp->speedToVCURpm);
    tNmTxFbiDriveFb0x020.BFI_state_ISM = MDL_ISM_getState();

    tNmTxFbiDriveFb0x020.BFI_torque_measured = (sint16) (Get_TorqueOut() * BFI_TORQUE_MEASURED_FACTR_MULT);
    //TODO:增加反馈的弱磁模式
    tNmTxFbiDriveFb0x020.PCU_BFI_Weak_Mode_ST = focFedBack_temp->fieldWeakenMode;

    tNmTxBfiDriveLimit0x024.BFI_torque_neg_LIM = (sint16) (focFedBack_temp->negTorqueLimit * BFI_TORQUE_NEG_LIM_FACTR_MULT);
    tNmTxBfiDriveLimit0x024.BFI_torque_pos_LIM = (sint16) (focFedBack_temp->posTorqueLimit * BFI_TORQUE_POS_LIM_FACTR_MULT);

    tNmTxBfiDriveLimit0x024.LTS_angle_offset = focFedBack_temp->angleoffset_fb;
    tNmTxBfiDriveLimit0x024.LTS_modul_ratio = (uint16) (focFedBack_temp->modulationRatio * BFI_MODUL_RATIO_FACTR_MULT);

    tNmTxBfiErrorFlag0x060.BFI_torque_lockout_ERR = 0;
    tNmTxBfiErrorFlag0x060.BFI_direction_lockout_ERR = 0;
    
    // Motor_DebugInOut.DebugOut.AngleMea = FILED_WEAKEN_FLAG;//(uint16) focFedBack_temp->overMod_sector_limVolt;//(uint16) focFedBack_temp->angle; focFedBack_temp->deathsector
    
    
    
    // Motor_DebugInOut.DebugOut.UalphaCom_5th = (sint8) focFedBack_temp->Ualpha_5th_com_FB;
    // Motor_DebugInOut.DebugOut.UbetaCom_5th = (sint8) focFedBack_temp->Ubeta_5th_com_FB;
    // Motor_DebugInOut.DebugOut.UalphaCom_7th = (sint8) focFedBack_temp->Ualpha_7th_com_FB;
    // Motor_DebugInOut.DebugOut.UbetaCom_7th = (sint8) focFedBack_temp->Ubeta_7th_com_FB;
    
    // Motor_DebugInOut.DebugOut.DriveMode_ST = (focFedBack_temp->mode == 4)?3:focFedBack_temp->mode;

    
    // #if MDL_CAR_IN_USE == TRUE
    // Motor_DebugInOut.DebugOut.TorqueMea = (dirCmd_ref == 0)?(sint16) focFedBack_temp->torqueRef:-(sint16) focFedBack_temp->torqueRef;
    // #else
    // Motor_DebugInOut.DebugOut.TorqueMea = (sint16) focFedBack_temp->torqueRef;
    // #endif

    tNmTxBfiErrorFlag0x060.BFI_overspeed_ERR = MDL_ERRCTRL_getErrCollection(MDL_ERRCTRL_OverSpd);
    tNmTxBfiErrorFlag0x060.BFI_module_short_circut_ERR = 0;
    tNmTxBfiErrorFlag0x060.BFI_phase_overcurrent_ERR = MDL_ERRCTRL_getErrCollection(MDL_ERRCTRL_Software_OC);
    tNmTxBfiErrorFlag0x060.BFI_current_sensor_ERR = 0;
    tNmTxBfiErrorFlag0x060.BFI_bus_overvoltage_ERR = MDL_ERRCTRL_getErrCollection(MDL_ERRCTRL_Software_OV) || focFedBack_temp->focErr.B.dcOvervoltage;
    tNmTxBfiErrorFlag0x060.BFI_bus_undervoltage_ERR = MDL_ERRCTRL_getErrCollection(MDL_ERRCTRL_Software_UV) || focFedBack_temp->focErr.B.dcUndervoltage;
    
    tNmTxBfiErrorFlag0x060.BFI_board_overvoltage_ERR = 0;
    tNmTxBfiErrorFlag0x060.BFI_board_undervoltage_ERR = 0;

    tNmTxBfiErrorFlag0x060.BFI_caps_charge_timeout_ERR = 0;
    tNmTxBfiErrorFlag0x060.BFI_caps_discharge_timeout_ERR = 0;

    tNmTxBfiErrorFlag0x060.BFI_motor_overtemp_ERR = MDL_ERRCTRL_getErrCollection(MDL_ERRCTRL_MotorOverTemperature);
    tNmTxBfiErrorFlag0x060.BFI_module_overtemp_ERR = MDL_ERRCTRL_getErrCollection(MDL_ERRCTRL_InvOverTemperature);
    
    tNmTxBfiErrorFlag0x060.BFI_board_overtemp_ERR = 0;
    tNmTxBfiErrorFlag0x060.BFI_system_overtemp_ERR = 0;
    
    tNmTxBfiErrorFlag0x060.BFI_CAN_sequence_ERR = 0;
    tNmTxBfiErrorFlag0x060.BFI_CAN_counter_ERR = 0;
    tNmTxBfiErrorFlag0x060.BFI_CAN_CRC_ERR = 0;
    tNmTxBfiErrorFlag0x060.BFI_can_timeout_ERR = 0;
    
    tNmTxBfiErrorFlag0x060.BFI_ignition_ERR = 0;
    
//    tNmTxBfiErrorFlag0x060.BFI_SBC_ERR = 0;
    tNmTxBfiErrorFlag0x060.BFI_SBC_ERR = getWarmStartFlg();

//    tNmTxBfiErrorFlag0x060.BFI_resolver_ERR = MDL_ERRCTRL_getErrCollection(MDL_ERRCTRL_ResolverVolt);
    tNmTxBfiErrorFlag0x060.BFI_resolver_ERR = focFedBack_temp->focErr.B.resolverHwFault;

//    tNmTxBfiErrorFlag0x060.BFI_MRAM_ERR = 0;
    tNmTxBfiErrorFlag0x060.BFI_MRAM_ERR = early;

    tNmTxBfiErrorFlag0x060.BFI_setup_service_ERR = Get_NVM_parameter_St();

    tNmTxBfiErrorFlag0x060.BFI_temp_sensor_ERR = MDL_ERRCTRL_getErrCollection(MDL_ERRCTRL_TempSensorFault);
    
    tNmTxBfiErrorFlag0x060.BFI_foc_data_ERR = (focFedBack_temp->focErr.B.currentFresh || focFedBack_temp->focErr.B.currentMeasurement || \
                                                                    focFedBack_temp->focErr.B.voltageFresh);
    
    tNmTxBfiErrorFlag0x060.BFI_foc_timing_ERR = focFedBack_temp->focErr.B.controlTiming || focFedBack_temp->focErr.B.currentTiming;
    

    tNmTxBfiErrorFlag0x060.BFI_hardware_overcurrent_ERR = MDL_ERRCTRL_getErrCollection(MDL_ERRCTRL_Hard_OC);
    tNmTxBfiErrorFlag0x060.BFI_hardware_overvoltage_ERR = MDL_ERRCTRL_getErrCollection(MDL_ERRCTRL_Hard_OV);
    tNmTxBfiErrorFlag0x060.BFI_hardware_desatfault_ERR = MDL_ERRCTRL_getErrCollection(MDL_ERRCTRL_DesaturationFault);
    
    tNmTxBfiErrorFlag0x060.BFI_over_currentoffset_A_ERR = currCalibErrs.B.iA_OverOffsets;
    tNmTxBfiErrorFlag0x060.BFI_over_currentoffset_B_ERR = currCalibErrs.B.iB_OverOffsets;
    tNmTxBfiErrorFlag0x060.BFI_over_currentoffset_C_ERR = currCalibErrs.B.iC_OverOffsets;
    
    tNmTxBfiErrorFlag0x060.BFI_LFADCM_ERR = 0;
    
    tNmTxBfiTemp1_0x0A0.BFI_temp_cpu= 0;

    tNmTxBfiTemp1_0x0A0.BFI_temp_IGBT_A = (MDL_TEMP_getTemp(MDL_TEMP_sensor_IGBT_A,&tempErrLocal) - BFI_TEMP_SW_OFFSET);
    tNmTxBfiTemp1_0x0A0.BFI_temp_IGBT_B = (MDL_TEMP_getTemp(MDL_TEMP_sensor_IGBT_B,&tempErrLocal) - BFI_TEMP_SW_OFFSET);
    tNmTxBfiTemp1_0x0A0.BFI_temp_IGBT_C = (MDL_TEMP_getTemp(MDL_TEMP_sensor_IGBT_C,&tempErrLocal) - BFI_TEMP_SW_OFFSET);
    tNmTxBfiTemp1_0x0A0.BFI_temp_motor_1 = MtrTemp_State->MtrTemp_Out - BFI_TEMP_MOTOR_OFFSET;

    tNmTxBfiTemp2_0x0A4.BFI_temp_control_board = (MDL_TEMP_getTemp(MDL_TEMP_sensor_CTLB_TEMP,&tempErrLocal) - BFI_TEMP_CTRL_BOARD_OFFSET);
    tNmTxBfiTemp2_0x0A4.BFI_temp_drive_board = 0;
	
    tNmTxBfiTemp3_0x0A8.BFI_temp_air = 0;
    tNmTxBfiTemp3_0x0A8.BFI_temp_coldplate_1 = 0;
    tNmTxBfiTemp3_0x0A8.BFI_temp_coldplate_2 = 0;
    
    static uint16 loopCnt1 = 0;

    loopCnt1++;
/********************************************************** */
// 软件用途
// 51 临时测试软件
// 52 零位标定软件（跑空载电机、标定角度延时）
// 53 角度延时验证软件
// 54 电流 map 标定软件
// 55 电感老化软件
// 56 扭矩验证软件
// 57 出货软件
/************************************************************* */
    if (loopCnt1 % 300 == 0)
    {
        tNmTxBfiSwVer0x0F4.BFI_swVersionData1 = 'X';
        tNmTxBfiSwVer0x0F4.BFI_swVersionData2 = 'U';
        tNmTxBfiSwVer0x0F4.BFI_swVersionData3 = 'G';
        tNmTxBfiSwVer0x0F4.BFI_swVersionData4 = 'F';
        tNmTxBfiSwVer0x0F4.BFI_swVersionData5 = 'L';
        tNmTxBfiSwVer0x0F4.BFI_swVersionData6 = '5';
        tNmTxBfiSwVer0x0F4.BFI_swVersionData7 = '0';
        tNmTxBfiSwVer0x0F4.BFI_swVersionData8 = 'A';
    }
    else
    {
        #if (SOFTWARE_PURPOSE == 51)
            tNmTxBfiSwVer0x0F4.BFI_swVersionData1 = MOTOR_NUM;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData2 = 'A';
            tNmTxBfiSwVer0x0F4.BFI_swVersionData3 = SOFTWARE_PURPOSE;

            uint16 SequenceNumber = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData4 = (SequenceNumber & 0xFF00) >> 8;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData5 = (SequenceNumber & 0x00FF);
            tNmTxBfiSwVer0x0F4.BFI_swVersionData6 = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData7 = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData8 = 0;
        #elif (SOFTWARE_PURPOSE == 52)
            tNmTxBfiSwVer0x0F4.BFI_swVersionData1 = MOTOR_NUM;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData2 = 'A';
            tNmTxBfiSwVer0x0F4.BFI_swVersionData3 = SOFTWARE_PURPOSE;

            uint16 SequenceNumber = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData4 = (SequenceNumber & 0xFF00) >> 8;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData5 = (SequenceNumber & 0x00FF);
            tNmTxBfiSwVer0x0F4.BFI_swVersionData6 = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData7 = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData8 = 0;
        #elif (SOFTWARE_PURPOSE == 53)
            tNmTxBfiSwVer0x0F4.BFI_swVersionData1 = MOTOR_NUM;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData2 = 'A';
            tNmTxBfiSwVer0x0F4.BFI_swVersionData3 = SOFTWARE_PURPOSE;

            uint16 SequenceNumber = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData4 = (SequenceNumber & 0xFF00) >> 8;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData5 = (SequenceNumber & 0x00FF);
            tNmTxBfiSwVer0x0F4.BFI_swVersionData6 = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData7 = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData8 = 0;
        #elif (SOFTWARE_PURPOSE == 54)
            tNmTxBfiSwVer0x0F4.BFI_swVersionData1 = MOTOR_NUM;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData2 = 'A';
            tNmTxBfiSwVer0x0F4.BFI_swVersionData3 = SOFTWARE_PURPOSE;

            uint16 SequenceNumber = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData4 = (SequenceNumber & 0xFF00) >> 8;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData5 = (SequenceNumber & 0x00FF);
            tNmTxBfiSwVer0x0F4.BFI_swVersionData6 = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData7 = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData8 = 0;
        #elif (SOFTWARE_PURPOSE == 55)
            tNmTxBfiSwVer0x0F4.BFI_swVersionData1 = MOTOR_NUM;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData2 = 'A';
            tNmTxBfiSwVer0x0F4.BFI_swVersionData3 = SOFTWARE_PURPOSE;

            uint16 SequenceNumber = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData4 = (SequenceNumber & 0xFF00) >> 8;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData5 = (SequenceNumber & 0x00FF);
            tNmTxBfiSwVer0x0F4.BFI_swVersionData6 = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData7 = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData8 = 0;
        #elif (SOFTWARE_PURPOSE == 56)
            tNmTxBfiSwVer0x0F4.BFI_swVersionData1 = MOTOR_NUM;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData2 = 'A';
            tNmTxBfiSwVer0x0F4.BFI_swVersionData3 = SOFTWARE_PURPOSE;

            uint16 SequenceNumber = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData4 = (SequenceNumber & 0xFF00) >> 8;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData5 = (SequenceNumber & 0x00FF);
            tNmTxBfiSwVer0x0F4.BFI_swVersionData6 = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData7 = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData8 = 0;
        #elif (SOFTWARE_PURPOSE == 57)
            tNmTxBfiSwVer0x0F4.BFI_swVersionData1 = MOTOR_NUM;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData2 = 'A';
            tNmTxBfiSwVer0x0F4.BFI_swVersionData3 = SOFTWARE_PURPOSE;

            uint16 SequenceNumber = 1;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData4 = (SequenceNumber & 0xFF00) >> 8;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData5 = (SequenceNumber & 0x00FF);
            tNmTxBfiSwVer0x0F4.BFI_swVersionData6 = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData7 = 0;
            tNmTxBfiSwVer0x0F4.BFI_swVersionData8 = 0;
        #endif
    }
    
    
    // Motor_DebugInOut.DebugOut.Sw_Platform = 0;
    tNmTxLtsUdUqAbs0x022.Ud_Fef = HiProCurloopStuct.ID.VoFil;
    tNmTxLtsUdUqAbs0x022.Ud_Ref = HiProCurloopStuct.ID.Vo;
    tNmTxLtsUdUqAbs0x022.Uq_Fef = HiProCurloopStuct.IQ.VoFil;
    tNmTxLtsUdUqAbs0x022.Uq_Ref = HiProCurloopStuct.IQ.Vo;

    ///////////////////////////////////
    /*   MCU to VCU   */
    /////////////////////////////////
    tNmTxDrvMcuVcu1_0xCFF0008.DriveMCU_CurrentHV = focFedBack_temp->iDc;
    tNmTxDrvMcuVcu1_0xCFF0008.DriveMCU_OutputTorq = -focFedBack_temp->torqueRef;
    tNmTxDrvMcuVcu1_0xCFF0008.DriveMCU_Speed = -focFedBack_temp->speedToVCURpm;

    MDL_ISM_state_E state = MDL_ISM_getState();

    // 新增：VCU 请求主动放电时，直接向上报状态6，不走ISM放电路径
    if (tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_ReqMode == MDL_CAR_MOTOR_MODE_ACTIVE_DISCHARGE)
    {
        tNmTxDrvMcuVcu1_0xCFF0008.DriveMCU_State = MOTOR_CTRL_ACT_DISCHARGE_FINISH;  // = 6
    }
    else
    {
            switch(state)
            {
                case MDL_ISM_state_START:
                    tNmTxDrvMcuVcu1_0xCFF0008.DriveMCU_State = MOTOR_CTRL_INIT;
                    break;
                case MDL_ISM_state_READY:
                    tNmTxDrvMcuVcu1_0xCFF0008.DriveMCU_State = MOTOR_CTRL_STANDBY;
                    break;
                case MDL_ISM_state_RUN:
                    tNmTxDrvMcuVcu1_0xCFF0008.DriveMCU_State = MOTOR_CTRL_SPEED_CTRL;//默认转速控制
                    if (focFedBack_temp->mode == FOC_driveMode_TORQUE)
                    {
                        tNmTxDrvMcuVcu1_0xCFF0008.DriveMCU_State = MOTOR_CTRL_TORQUE_CTRL;
                    }
                    break;
                case MDL_ISM_state_SHUT_DOWN:
                    tNmTxDrvMcuVcu1_0xCFF0008.DriveMCU_State = MOTOR_CTRL_ACT_DISCHARGE_FINISH;
                    break;
                case MDL_ISM_state_FAULT:
                    tNmTxDrvMcuVcu1_0xCFF0008.DriveMCU_State = MOTOR_CTRL_FAILURE;
                    break;
            }

    }

    tNmTxDrvMcuVcu2_0xCFF0108.DriveMCU_MaxTorq = focFedBack_temp->posTorqueLimit;
    tNmTxDrvMcuVcu2_0xCFF0108.DriveMCU_MinTorq = focFedBack_temp->negTorqueLimit;
    tNmTxDrvMcuVcu2_0xCFF0108.DriveMCU_MotorTemp = MtrTemp_State->MtrTemp_Out;
    tNmTxDrvMcuVcu2_0xCFF0108.DriveMCU_IgbtTemp = MDL_TEMP_getTemp(MDL_TEMP_sensor_IGBT_A,&tempErrLocal);
    tNmTxDrvMcuVcu2_0xCFF0108.DriveMCU_EnvTemp = MDL_TEMP_getTemp(MDL_TEMP_sensor_CTLB_TEMP,&tempErrLocal);

    static uint16 loopCnt = 0;

    loopCnt++;
    if (loopCnt % 200 == 0)//1秒
    {
        tNmTxDrvMcuVcu3_0xCFF0208.DriveMCU_FaultCode = getErrorCode();
        tNmTxDrvMcuVcu3_0xCFF0208.DriveMCU_FaultLevel = getErrorLevel();
    }

    tNmTxDrvMcuVcu3_0xCFF0208.DriveMCU_VoltageHV = focFedBack_temp->vDc;
    tNmTxDrvMcuVcu3_0xCFF0208.DriveMCU_VoltageLV = MDL_TEMP_getTemp(MDL_TEMP_sensor_P_KL30,&tempErrLocal);
    tNmTxDrvMcuVcu3_0xCFF0208.DriveMCU_IgbtEnaFeedBack = focFedBack_temp->enabled;
    tNmTxDrvMcuVcu3_0xCFF0208.DriveMCU_ShutdownReq = 0;

    float32 idid = focFedBack_temp->idMeas * focFedBack_temp->idMeas;
    float32 iqiq = focFedBack_temp->iqMeas * focFedBack_temp->iqMeas;
    tNmTxDrvMcuVcu3_0xCFF0208.DriveMCU_PhaseCurrent = (uint16)(sqrtf(idid + iqiq));

    tNmTxDrvMcuVcu4_0xCFF0308.DriveMCU1_SWV_PartSNum = 4;
    tNmTxDrvMcuVcu4_0xCFF0308.DriveMCU1_SWV_Kind = 1;
    tNmTxDrvMcuVcu4_0xCFF0308.DriveMCU1_SWV_HardwareNum = 1;
    tNmTxDrvMcuVcu4_0xCFF0308.DriveMCU1_SWV_SoftwarNum = 1;
    tNmTxDrvMcuVcu4_0xCFF0308.DriveMCU1_SWV_MaxPowerMotor = 35;
    tNmTxDrvMcuVcu4_0xCFF0308.DriveMCU1_SWV_SoftwareYear = 25;
    tNmTxDrvMcuVcu4_0xCFF0308.DriveMCU1_SWV_SoftwareMonth = 11;
    tNmTxDrvMcuVcu4_0xCFF0308.DriveMCU1_SWV_SoftwareDay = 7;
}

#pragma CODE_SECTION(MCU_DebugValueRead, ".TI.ramfunc");
void MCU_DebugValueRead(void)
{
    /* Local Data Declaration */
	MDL_param_set_S debugParam = { 0 };
	/*PROTECTED REGION ID(UserVariables :MCU_DebugValue_10ms_Core2_func) ENABLED START */
	/* Start of user variable defintions - Do not remove this comment  */
	/* End of user variable defintions - Do not remove this comment  */
	/*PROTECTED REGION END */

	if (tNmRxLtsDebugValue0x023.msgUpd==1)
	{
        debugParam.kpki_CC.B.Kp_id = tNmRxLtsDebugValue0x023.LTS_param_Kp_id;
        debugParam.kpki_CC.B.Ki_id = tNmRxLtsDebugValue0x023.LTS_param_Ki_id;
        debugParam.kpki_CC.B.Kp_iq = tNmRxLtsDebugValue0x023.LTS_param_Kp_iq;
        debugParam.kpki_CC.B.Ki_iq = tNmRxLtsDebugValue0x023.LTS_param_Ki_iq;

        Motor_DebugInOut.DebugIn.Kpi_CurLoop_Ena = 1;
        tNmRxLtsDebugValue0x023.msgUpd = 0;
	}

	if (tNmRxLtsDebugValue0x027.msgUpd==1)
	{
        debugParam.overCurrVolt_Value.B.underVoltage = tNmRxLtsDebugValue0x027.Protect_under_voltage_value;
        debugParam.overCurrVolt_Value.B.overVoltage = tNmRxLtsDebugValue0x027.Protect_over_voltage_value;
        debugParam.overCurrVolt_Value.B.overCurrent = tNmRxLtsDebugValue0x027.Protect_over_current_value;

        Motor_DebugInOut.DebugIn.CurrentFltThres_Ena = 1;
        tNmRxLtsDebugValue0x027.msgUpd = 0;
    }

	if (tNmRxLtsDebugValue0x025.msgUpd==1)
    {
        debugParam.overTemp_Value.B.cpu_overTemp = tNmRxLtsDebugValue0x025.Protect_cpu_over_temp;
        debugParam.overTemp_Value.B.swMoudule_overTemp =tNmRxLtsDebugValue0x025.Protect_swModule_over_temp;
        debugParam.overTemp_Value.B.motor_overTemp1 = tNmRxLtsDebugValue0x025.Protect_motor_1_over_temp;
        debugParam.overTemp_Value.B.ctrlBoard_overTemp =tNmRxLtsDebugValue0x025.Protect_ctrl_board_over_temp;
        debugParam.overTemp_Value.B.driveBoard_overTemp = tNmRxLtsDebugValue0x025.Protect_drive_board_over_temp;

        Motor_DebugInOut.DebugIn.MtrTempFltThres_Ena = 1;
        tNmRxLtsDebugValue0x025.msgUpd = 0;
    }

	if (tNmRxLtsDebugValue0x026.msgUpd==1)
    {
        debugParam.motor_Param.B.Ld = tNmRxLtsDebugValue0x026.LTS_param_Ld;
        debugParam.motor_Param.B.Lq = tNmRxLtsDebugValue0x026.LTS_param_Lq;
        debugParam.motor_Param.B.Phi = tNmRxLtsDebugValue0x026.LTS_param_Phi;
        debugParam.motor_Param.B.Rs = tNmRxLtsDebugValue0x026.LTS_param_Rs;
        debugParam.motor_Param.B.PwmFreq = tNmRxLtsDebugValue0x026.LTS_param_PWM_freq;

        Motor_DebugInOut.DebugIn.MotorPara_Ena = 1;
        tNmRxLtsDebugValue0x026.msgUpd = 0;
    }

	if (tNmRxBfiDebugValue0x015.msgUpd==1)
    {
        debugParam.debugValue_Rx.C.Debug_value1 = tNmRxBfiDebugValue0x015.DebugValue1_angleoffset;			//零位
        debugParam.debugValue_Rx.C.Debug_value2 = tNmRxBfiDebugValue0x015.DebugValue2_FWLoop_Ki;			//电压弱磁环ki
        debugParam.debugValue_Rx.C.Debug_value3 = tNmRxBfiDebugValue0x015.DebugValue3_FWLoop_Kp;			//电压弱磁环kp
        debugParam.debugValue_Rx.C.Debug_value4 = tNmRxBfiDebugValue0x015.DebugValue4_SpdLoop_Ki;			//转速环ki
        debugParam.debugValue_Rx.C.Debug_value5 = tNmRxBfiDebugValue0x015.DebugValue5_SpdLoop_Kp;			//转速环kp

        Motor_DebugInOut.DebugIn.Kpi_SpdLoop_Ena = 1;
        tNmRxBfiDebugValue0x015.msgUpd = 0;
    }
	
	if (tNmRxDebugMuxData0x0EC.msgUpd==1)
    {
        debugParam.DebugMuxData.B.DebugMuxData1 = tNmRxDebugMuxData0x0EC.DebugMuxData1;
        debugParam.DebugMuxData.B.DebugMuxData2 = tNmRxDebugMuxData0x0EC.DebugMuxData2;
        debugParam.DebugMuxData.B.DebugMuxData3 = tNmRxDebugMuxData0x0EC.DebugMuxData3;
        debugParam.DebugMuxData.B.DebugMuxData4 = tNmRxDebugMuxData0x0EC.DebugMuxData4;

        Motor_DebugInOut.DebugIn.DebugMuxData_Ena = 1;
        tNmRxDebugMuxData0x0EC.msgUpd = 0;
    }

    //谐波注入参数
	// debugParam.HarmInJect_SetValue.B.Set_Us_5th_Ena  = Debug_HJ_5th_Ena_RP;
	// debugParam.HarmInJect_SetValue.B.Set_Us_5th      = Debug_HJ_Us5th_Set_RP;
	// debugParam.HarmInJect_SetValue.B.Set_UsTheta_5th = Debug_HJ_Us5th_theta_RP;
	// debugParam.HarmInJect_SetValue.B.Set_Us_7th_Ena  = Debug_HJ_7th_Ena_RP;
	// debugParam.HarmInJect_SetValue.B.Set_Us_7th      = Debug_HJ_Us7th_Set_RP;
	// debugParam.HarmInJect_SetValue.B.Set_UsTheta_7th = Debug_HJ_Us7th_theta_RP;

	// debugParam.AntiShock_Value.B.Manual_Ena_m  = Debug_Antishock_Ena_RP;
	// debugParam.AntiShock_Value.B.Gain_Set_m = Debug_Antishock_Gain_RP;
	// debugParam.AntiShock_Value.B.TrqLmt_Set_m = Debug_TrqLmt_RP;
	// debugParam.AntiShock_Value.B.Filter_Method_m = Debug_Antishock_FilterMethod_RP;	
	// debugParam.AntiShock_Value.B.Fs_Set_m = Antishock_HPF_Fs_RP;
	// debugParam.AntiShock_Value.B.R_Set_m = Debug_Antishock_KalMan_R_RP;

	MDL_Debug_GetParam(&debugParam);
	// Motor_outPut_DebugValue();
    
	// Motor_vehicleOutPut();
}

void mdl_sw_timer_task_FreqAdjust(void)
{
#if FREQ_ADJUST_ENABLE == TRUE

    static uint32 startTime = 0;
    static uint16 step = 0;
    ERR_E err = ERR_OK;

    switch (step)
    {
    case 0://初始化
        startTime = ExtDep_TimerCounter_Get();

        step = 1;
        break;

    case 1:
        if (TRUE == TimeDealy_STM_checkTimeout(startTime, MDL_SW_TIMER_TASK_FREQ_ADJUST_PRD, &err))
        {
            startTime = ExtDep_TimerCounter_Get();
            //变载频
            Freq_Adjust();
        }
        break;
    default:
        break;
    }

#endif
}
