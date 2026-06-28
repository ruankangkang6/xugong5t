/*****************************************************************************************************//*
 * @file     mdl_caps_charge_monitor.c                                                                  *
 * @author                                                                                           *
 * @brief    Capacitors charge and discharge monitoring.                                                *
 *           The inverter capacitors are charged by the PDU and discharged by the BFI.                  *
 *           Before inverter operation, the capacitors must be in steady state (VHV, PP <= VHV, PP max) *
 *           and between the VHV operating ranges before t_charge times out. This module monitors that  *
 *           such behavior is correct.                                                                  *
 *           Before shut-down, capacitors must be discharged actively by the inverter.                  *
 *           Capacitors discharge is also monitored by this module.                                     *
 ********************************************************************************************************
                                                                                                        *
 ********************************************************************************************************/

/*********************************************************************************************************
 *                       INCLUDE FILES                                                                   *
 ********************************************************************************************************/
#include "mdl_caps_charge_monitor.h"
//#include "Reg_eSys_STM.h"
#include "function.h"
#include "timerDelay.h"
#include "mdl_ism.h"
#include "utils.h"
#include "foc.h"
#include "mdl_applicationDevErr.h"

/*********************************************************************************************************
 *                       PRIVATE DEFINES
 ********************************************************************************************************/
#define MDL_CAPS_MON_DC_BUS_CHARGE_SAMPLES_N            100U//100
#define MDL_CAPS_MON_CHARGE_TIMEOUT_US                  2000000UL
#define MDL_CAPS_MON_V_HV_MIN                           25.0F   //25
#define MDL_CAPS_MON_VARIANCE_MAX_V2                    30.0F
#define MDL_CAPS_MON_PEAK_VOLTAGE_MAX_V                 5.0F
#define MDL_CAPS_MON_RATED_V_HV                         400.0F
#define MDL_CAPS_MON_DISCHARGE_TIMEOUT_US               1000000UL//泄放时间先按1s来算
#define MDL_CAPS_MON_CAPACITORS_CAPACITANCE_UF          1000.0F
#define MDL_CAPS_MON_EXPECTED_DISCHARGE_CURRENT_A       ((float32) ((MDL_CAPS_MON_RATED_V_HV) \
                                                        * (MDL_CAPS_MON_CAPACITORS_CAPACITANCE_UF / 1000000.0F) \
                                                        / ((float32) MDL_CAPS_MON_DISCHARGE_TIMEOUT_US / 1000000.0F)))
#define MDL_CAPS_MON_EXPECTED_DISCHARGE_RATE_V_PER_S    ((float32) (MDL_CAPS_MON_EXPECTED_DISCHARGE_CURRENT_A \
                                                        / (MDL_CAPS_MON_CAPACITORS_CAPACITANCE_UF / 1000000.0F)))//MDL_CAPS_MON_CAPACITORS_CAPACITANCE_UF
#define MDL_CAPS_MON_DISCHARGE_TOLERANCE_POS_V_PER_S    MDL_CAPS_MON_EXPECTED_DISCHARGE_RATE_V_PER_S + 100.0F//20.0F
#define MDL_CAPS_MON_DISCHARGE_TOLERANCE_NEG_V_PER_S    MDL_CAPS_MON_EXPECTED_DISCHARGE_RATE_V_PER_S - 100.0F//20.0F

#define MDL_CAPS_MON_DISCHARGE_ID_CURRENT               50.0f
#define MDL_CAPS_MON_DISCHARGE_ID_CURRENT_SLOPE         3.0f
#define MDL_CAPS_MON_DISCHARGE_ID_CURRENT_MAX           70.0f
#define MDL_CAPS_MON_DISCHARGE_ID_CURRENT_MIN           0
#define MDL_CAPS_ID_CURRENT_THREHOLD_JUMP_TO_MON        MDL_CAPS_MON_DISCHARGE_ID_CURRENT * 0.95f
#define MDL_CAPS_ID_CURRENT_THREHOLD_TO_MIN             MDL_CAPS_MON_DISCHARGE_ID_CURRENT * 0.05f

#define MDL_CAPS_ID_CURRENT_FAILURRE_TRY_NUMBER         3

/*********************************************************************************************************
 *                       PRIVATE DATA TYPES
 ********************************************************************************************************/
typedef enum MDL_CAPS_MON_chargeMonitorStateMachine_ENUM{
    MDL_CAPS_MON_chargeMonitorStateMachine_start        = 0U,
    MDL_CAPS_MON_chargeMonitorStateMachine_waiting      = 1U,
    MDL_CAPS_MON_chargeMonitorStateMachine_sampling     = 2U,
    MDL_CAPS_MON_chargeMonitorStateMachine_calculating  = 3U,
    MDL_CAPS_MON_chargeMonitorStateMachine_failure      = 4U,
    MDL_CAPS_MON_chargeMonitorStateMachine_success      = 5U
}MDL_CAPS_MON_chargeMonitorStateMachine_E;

typedef enum MDL_CAPS_MON_dischargeMonitorStateMachine_ENUM{
    MDL_CAPS_MON_dischargeMonitorStateMachine_start         = 0U,
    MDL_CAPS_MON_dischargeMonitorStateMachine_wait          = 2U,
    MDL_CAPS_MON_dischargeMonitorStateMachine_monitoring    = 3U,
    MDL_CAPS_MON_dischargeMonitorStateMachine_failure       = 4U,
    MDL_CAPS_MON_dischargeMonitorStateMachine_success       = 5U
}MDL_CAPS_MON_dischargeMonitorStateMachine_E;

/*********************************************************************************************************
 *                       PRIVATE VARIABLES
 ********************************************************************************************************/
static uint32 chargeMonitorStartTime = 0U;
static float32 dcBusSample[MDL_CAPS_MON_DC_BUS_CHARGE_SAMPLES_N] = { 0 };
static uint8 dcBusSampleCounter = 0U;
static MDL_CAPS_MON_chargeMonitorStateMachine_E chargeMonitorState = MDL_CAPS_MON_chargeMonitorStateMachine_start;

/*********************************************************************************************************
 *                       GLOBAL VARIABLES DEFINITION
 ********************************************************************************************************/
uint32 MDL_CAP_MON_dischargeMonTime = 0;

/*********************************************************************************************************
 *                       PRIVATE FUNCTIONS DECLARATION
 ********************************************************************************************************/
uint8 MDL_CAPS_MON_peakValuesCheck (void);
//float32 MDL_CAPS_MON_dischargeSlopeCalculator (
//        float32 dcBusVoltageOld,
//        float32 dcBusVoltageNew,
//        uint32 timestampOld,
//        uint32 timestampNew);
/*********************************************************************************************************
 *                       PUBLIC FUNCTIONS DEFINITION
 ********************************************************************************************************/
/*****************************************************************************************************//**
 * @brief  Capacitors charge monitor
 *         This function must be called by the ISM when in WAIT state.
 *         All vehicle high-voltage components must be charged in less than t_CHARGE_MAX (~2 seconds).
 *         After t_CHARGE_MAX, the voltage in the capacitors must be larger than V_HV_MIN and V_HV must
 *         be stable: peak-to-peak voltage of the samples must be lower than V_HV_PP_MAX.
 *         This function will check peaks in MDL_CAPS_MON_DC_BUS_CHARGE_SAMPLES_N (100) samples.
 *         ISM will wait for confirmation or failure of capacitors charge status to change to READY state.
 *         If the charge fails (timeout or out of boundaries) the ISM will change to SYSTEM FAULT.
 *********************************************************************************************************
 * @param  [out]        *outErr - unexpected state
 * @return state of the charge monitor
 *********************************************************************************************************
 * @author 
 * @date   2019-03-15
 ********************************************************************************************************/
MDL_CAPS_MON_chargeStatus_E MDL_CAPS_MON_monitorCapacitorsCharge (ERR_E *err)
{
    ERR_E error = ERR_OK;
    ERR_E error_local = ERR_OK;
    float32 dcBusMeasurement;
    static MDL_CAPS_MON_chargeStatus_E chargeStatus = MDL_CAPS_MON_chargeStatus_monitoring;
    static uint16 sample_failure_time = 0;
    static uint16 cal_failure_time = 0;

    // 充电监测状态机
    switch (chargeMonitorState)
    {
        case MDL_CAPS_MON_chargeMonitorStateMachine_start:
            // 存储计数器
            chargeMonitorStartTime = ExtDep_TimerCounter_Get();
            chargeMonitorState = MDL_CAPS_MON_chargeMonitorStateMachine_waiting;
            chargeStatus = MDL_CAPS_MON_chargeStatus_monitoring;
            break;

        case MDL_CAPS_MON_chargeMonitorStateMachine_waiting:
            // 等待MDL_CAPS_MON_CHARGE_TIMEOUT_US
            if(TimeDealy_STM_checkTimeout(chargeMonitorStartTime,MDL_CAPS_MON_CHARGE_TIMEOUT_US,&error_local) == TRUE)
            {
                chargeMonitorState = MDL_CAPS_MON_chargeMonitorStateMachine_sampling;
            }
            chargeStatus = MDL_CAPS_MON_chargeStatus_monitoring;
            break;

        case MDL_CAPS_MON_chargeMonitorStateMachine_sampling:
            dcBusMeasurement = FOC_getLowDCVoltage();
            if(dcBusMeasurement >= MDL_CAPS_MON_V_HV_MIN)//25V
            {
                // 均值
                dcBusSample[dcBusSampleCounter] = dcBusMeasurement;
                dcBusSampleCounter++;
                chargeStatus = MDL_CAPS_MON_chargeStatus_monitoring;
            }
            else
            {
                // 采样电压小于 MDL_CAPS_MON_V_HV_MIN, 报充电故障
                chargeStatus = MDL_CAPS_MON_chargeStatus_failure;
                chargeMonitorState = MDL_CAPS_MON_chargeMonitorStateMachine_failure;
                sample_failure_time ++;
            }
            // 采集100个点
            if(dcBusSampleCounter >= MDL_CAPS_MON_DC_BUS_CHARGE_SAMPLES_N)
            {
                // 清除采样计数
                dcBusSampleCounter = 0;
                chargeMonitorState = MDL_CAPS_MON_chargeMonitorStateMachine_calculating;
            }
            break;

        case MDL_CAPS_MON_chargeMonitorStateMachine_calculating:
            // 检测幅值
            if(MDL_CAPS_MON_peakValuesCheck() == TRUE)
            {
                chargeMonitorState = MDL_CAPS_MON_chargeMonitorStateMachine_success;
                chargeStatus = MDL_CAPS_MON_chargeStatus_success;
            }
            else
            {
                chargeMonitorState = MDL_CAPS_MON_chargeMonitorStateMachine_failure;
                chargeStatus = MDL_CAPS_MON_chargeStatus_failure;
                cal_failure_time++;
            }
            break;

        case MDL_CAPS_MON_chargeMonitorStateMachine_success:
            // 保持
            break;

        case MDL_CAPS_MON_chargeMonitorStateMachine_failure:
            //在控制器母线电压监测失败后，需要回到采样状态不断的监测电压
            chargeMonitorState = MDL_CAPS_MON_chargeMonitorStateMachine_sampling;
            dcBusSampleCounter = 0;
            break;

        default:
            chargeMonitorState = MDL_CAPS_MON_chargeMonitorStateMachine_failure;
            chargeStatus = MDL_CAPS_MON_chargeStatus_failure;
            error = ERR_INVALID_ARG;
            break;
    }

    if(err != NULL_PTR)
    {
        *err = error;
    }

    return chargeStatus;
}

/*****************************************************************************************************//**
 * @brief  Capacitor discharge monitor
 *         This function must be called by ISM when the status is DISCHARGE.
 *         This function must run in parallel with capacitors Active Discharge.
 *         ISM goes to DISCHARGE after PCU_BFI_discharge_inverter_REQ command is received.
 *         The BFI capacitors must be discharged after 10 seconds (TBD) if V_HV is 750 V. This information
 *         defines a discharge rate that depends on the capacitance value of the capacitors bank.
 *         The monitor works until V_HV is lower than V_HV_MIN. If the discharge of the capacitors follows
 *         the expected discharge rate (voltage stays within the expected discharge limits), the
 *         function will return success.
 *         If the voltage ever reaches the limits, the function will return failure.
 *         Capacitors discharge must be monitored to be inside the discharge limit, therefore,
 *         this monitor checks if the discharge is faster or slower than expected.
 *         Discharge command received implies that DC Bus is disconnected from the battery by PDU.
 *         ISM waits for confirmation of discharge to go to SHUT-DOWN state.
 *********************************************************************************************************
 * @param  [out]        *outErr - unexpected state
 * @return state of the discharge monitor
 *********************************************************************************************************
 * @author 
 * @date   2019-03-18
 ********************************************************************************************************/
static MDL_CAPS_MON_dischargeMonitorStateMachine_E dischargeMonitorState =
            MDL_CAPS_MON_dischargeMonitorStateMachine_start;
//初始化foc_cmd
static FOC_driveCmd_S newCmd = {
       .id = 0.0f,
       .iq = 0.0f,
       .direction = FALSE,
       .enable = FALSE,
       .speed = 0.0f,
       .angleAlign = FALSE,
       .direction = FALSE,
       .mode = FOC_driveMode_DISABLED
};

//添加一个函数，避免放电过程中，钥匙重开，导致放电中断，为下次放电准备条件
void MDL_CAPS_resetDischarge(void)
{
    dischargeMonitorState = MDL_CAPS_MON_dischargeMonitorStateMachine_start;
    //初始化foc_cmd
    newCmd.id = 0.0f;
    newCmd.iq = 0.0f;
    newCmd.direction = FALSE;
    newCmd.enable = FALSE;
    newCmd.speed = 0.0f;
    newCmd.angleAlign = FALSE;
    newCmd.direction = FALSE;
    newCmd.mode = FOC_driveMode_DISABLED;
}

MDL_CAPS_MON_dischargeStatus_E MDL_CAPS_MON_monitorCapacitorsDischarge (ERR_E *err)
{

    static uint32 dischargeMonitorTimeOld = 0U;
    static uint32 dischargeMonitorTimeNew = 0U;
    static float32 dcBusDischargeVoltageValueOld = 0.0F;
    static float32 dcBusDischargeVoltageValueNew = 0.0F;
    MDL_CAPS_MON_dischargeStatus_E dischargeStatus = MDL_CAPS_MON_dischargeStatus_monitoring;
    static float32 dischargeSlope;
    float32 dischargeSlopeDelta;
    float32 id_ref;
    static float32 id_out = 0;
    static uint8 discharge_slow_time = 0;
    static uint8 discharge_fast_time = 0;

    ERR_E error_local = ERR_OK;
    boolean dischargeOverTime = FALSE;
    static uint8 dischargeFailureCnt = 0;

    switch(dischargeMonitorState) {
        case MDL_CAPS_MON_dischargeMonitorStateMachine_start:
            // store first call time
            dischargeMonitorTimeOld = ExtDep_TimerCounter_Get();
            // store starting voltage
            dcBusDischargeVoltageValueNew = FOC_getLowDCVoltage();
            newCmd.enable = TRUE;
            newCmd.mode = FOC_driveMode_DISABLED;
            if(dcBusDischargeVoltageValueNew > (MDL_CAPS_MON_V_HV_MIN+5))
            {
                dischargeMonitorState = MDL_CAPS_MON_dischargeMonitorStateMachine_wait;
            }
            else
            {
                error_local = ERR_VOLTAGE_DISCHARGE_VOLTAGE_TOO_LOW;
                dischargeMonitorState = MDL_CAPS_MON_dischargeMonitorStateMachine_failure;
            }
            break;

        case MDL_CAPS_MON_dischargeMonitorStateMachine_wait:
            //更新指令，将电流、扭矩、转速指令清0，保留开波
            //发送电流指令,标定值
            id_ref = MDL_CAPS_MON_DISCHARGE_ID_CURRENT;
            id_out = MDL_ISM_ramp_float(id_ref,id_out,MDL_CAPS_MON_DISCHARGE_ID_CURRENT_SLOPE,MDL_CAPS_MON_DISCHARGE_ID_CURRENT_MIN, \
            MDL_CAPS_MON_DISCHARGE_ID_CURRENT_MAX);
            newCmd.id = id_out;
            newCmd.mode = FOC_driveMode_CURRENT;
            if(newCmd.id > MDL_CAPS_ID_CURRENT_THREHOLD_JUMP_TO_MON)
            {
                dischargeMonitorState = MDL_CAPS_MON_dischargeMonitorStateMachine_monitoring;
            }
            break;

        case MDL_CAPS_MON_dischargeMonitorStateMachine_monitoring:
            // obtain new DC Bus value
            dcBusDischargeVoltageValueNew = FOC_getLowDCVoltage();

            if(dcBusDischargeVoltageValueNew <= MDL_CAPS_MON_V_HV_MIN)
            {
                dischargeMonitorTimeNew = ExtDep_TimerCounter_Get();

                //增计数
//                if (dischargeMonitorTimeNew <= dischargeMonitorTimeOld)
//                {
//                    MDL_CAP_MON_dischargeMonTime = 0xFFFFFFFFUL - (dischargeMonitorTimeOld - dischargeMonitorTimeNew);
//                }
//                else
//                {
//                    MDL_CAP_MON_dischargeMonTime = dischargeMonitorTimeNew - dischargeMonitorTimeOld;
//                }

                //减计数
                if (dischargeMonitorTimeNew <= dischargeMonitorTimeOld)
                {
                    MDL_CAP_MON_dischargeMonTime = dischargeMonitorTimeOld - dischargeMonitorTimeNew;
                }
                else
                {
                    MDL_CAP_MON_dischargeMonTime = 0xFFFFFFFFUL - dischargeMonitorTimeNew + dischargeMonitorTimeOld;
                }
                // success
                dischargeMonitorState = MDL_CAPS_MON_dischargeMonitorStateMachine_success;
            }
            else
            {
                //此时观测泄放是否超时
                dischargeOverTime = TimeDealy_STM_checkTimeout(dischargeMonitorTimeOld,3000000,&error_local);
                if(dischargeOverTime == TRUE)
                {
                    dischargeMonitorState = MDL_CAPS_MON_dischargeMonitorStateMachine_failure;
                    error_local = ERR_VOLTAGE_DISCHARGE_OVER_TIME;
                }
            }
            break;

        case MDL_CAPS_MON_dischargeMonitorStateMachine_success:
            // keep the state machine in success
            // there are no "discharges" after the last one
            //关波
            dischargeFailureCnt = 0;
            id_ref = 0.0f;
            id_out = MDL_ISM_ramp_float(id_ref,id_out,MDL_CAPS_MON_DISCHARGE_ID_CURRENT_SLOPE,MDL_CAPS_MON_DISCHARGE_ID_CURRENT_MIN, \
            MDL_CAPS_MON_DISCHARGE_ID_CURRENT_MAX);
            newCmd.id = id_out;
            if(id_out <= MDL_CAPS_ID_CURRENT_THREHOLD_TO_MIN)
            {
                newCmd.enable = FALSE;
                newCmd.mode = FOC_driveMode_DISABLED;
                dischargeStatus = MDL_CAPS_MON_dischargeStatus_success;
            }
            break;

        case MDL_CAPS_MON_dischargeMonitorStateMachine_failure:
            // keep the state machine in failure
            // fault clearing mechanism must call "discharge monitor reset"
            id_ref = 0.0f;
            id_out = MDL_ISM_ramp_float(id_ref,id_out,MDL_CAPS_MON_DISCHARGE_ID_CURRENT_SLOPE,MDL_CAPS_MON_DISCHARGE_ID_CURRENT_MIN, \
            MDL_CAPS_MON_DISCHARGE_ID_CURRENT_MAX);
            newCmd.id = id_out;
            if(id_out <= MDL_CAPS_ID_CURRENT_THREHOLD_TO_MIN)
            {
                newCmd.enable = FALSE;
                newCmd.mode = FOC_driveMode_DISABLED;
                
                //连续3次泄放失败，则保持失效
                if(dischargeFailureCnt >= MDL_CAPS_ID_CURRENT_FAILURRE_TRY_NUMBER)
                {
                    dischargeFailureCnt = MDL_CAPS_ID_CURRENT_FAILURRE_TRY_NUMBER;
                    dischargeMonitorState = MDL_CAPS_MON_dischargeMonitorStateMachine_failure;
                    dischargeStatus = MDL_CAPS_MON_dischargeStatus_failure;
                    error_local = ERR_VOLTAGE_DISCHARGE_FAILURE;                    
                }
                else
                {
                    dischargeFailureCnt++;
                    dischargeMonitorState = MDL_CAPS_MON_dischargeMonitorStateMachine_start;
                }
            }
            break;

        default:
            dischargeMonitorState = MDL_CAPS_MON_dischargeMonitorStateMachine_failure;
            dischargeStatus = MDL_CAPS_MON_dischargeStatus_failure;
            break;
    }

    //更新指令
    FOC_setCommand(newCmd);
    MDL_appDevErrIn(AppErr_Mdl_Discharge,error_local);
    if(err != NULL_PTR)
    {
        *err = error_local;
    }

    return dischargeStatus;
}

/*****************************************************************************************************//**
 * @brief  Charge monitor reset
 *         Resets all variables and states to be able to monitor charge again
 *********************************************************************************************************
 * @return nothing
 *********************************************************************************************************
 * @author arturo.arreola
 * @date   2019-03-18
 ********************************************************************************************************/
void MDL_CAPS_MON_resetChargeMonitor (void) {
    uint8 i;
    chargeMonitorStartTime = 0;
    for (i = 0; i < MDL_CAPS_MON_DC_BUS_CHARGE_SAMPLES_N; i++) {
        dcBusSample[i] = 0.0f;
    }
    dcBusSampleCounter = 0;
    chargeMonitorState = MDL_CAPS_MON_chargeMonitorStateMachine_start;
}

/*********************************************************************************************************
 *                       PRIVATE FUNCTIONS DEFINITION
 ********************************************************************************************************/

/*****************************************************************************************************//**
 * @brief  DC Bus peak values check
 *********************************************************************************************************
 * @return DC Bus peak values test check
 *********************************************************************************************************
 * @author 
 * @date   2019-03-19
 ********************************************************************************************************/
uint8 MDL_CAPS_MON_peakValuesCheck (void)
{
    float32 dcBusAverage;
    float32 dcBusSum = 0.0F;
    float32 dcBusDelta;
    uint8 testCheck;
    uint8 i;

    // 计算均值
    for(i = 0; i < MDL_CAPS_MON_DC_BUS_CHARGE_SAMPLES_N; i++)
    {
        dcBusSum += dcBusSample[i];
    }
    dcBusAverage = (dcBusSum) / ((float32) MDL_CAPS_MON_DC_BUS_CHARGE_SAMPLES_N);

    for (i = 0; i < MDL_CAPS_MON_DC_BUS_CHARGE_SAMPLES_N; i++)
    {
        // 计算偏差
        dcBusDelta = dcBusSample[i] - dcBusAverage;
        if (dcBusDelta < 0.0F)
        {
            if (dcBusDelta > (-MDL_CAPS_MON_PEAK_VOLTAGE_MAX_V))
            {
                testCheck = TRUE;
            }
            else
            {
                testCheck = FALSE;
            }
        }
        else if (dcBusDelta > 0.0F)
        {
            if (dcBusDelta < MDL_CAPS_MON_PEAK_VOLTAGE_MAX_V)
            {
                testCheck = TRUE;
            }
            else
            {
                testCheck = FALSE;
            }
        }
        else
        {
            // if 0, then OK
            testCheck = TRUE;
        }

        if (testCheck == FALSE)
        {
            break;
        }
    }

    return testCheck;
}

/*****************************************************************************************************//**
 * @brief  Capacitors discharge slope calculator
 *********************************************************************************************************
 * @param  [in]          dcBusVoltageOld - previous DC Bus voltage value.
 * @param  [in]          dcBusVoltageNew - new DC voltage value.
 * @param  [in]          timestampOld - previous time-stamp (us).
 * @param  [in]          timestampNew - new time-stamp (us).
 * @return discharge slope (positive value)
 *********************************************************************************************************
 * @author arturo.arreola
 * @date   2019-03-18
 ********************************************************************************************************/
//float32 MDL_CAPS_MON_dischargeSlopeCalculator (
//        float32 dcBusVoltageOld,
//        float32 dcBusVoltageNew,
//        uint32 timestampOld,
//        uint32 timestampNew)
//{
//
//    float32 dcBusVoltageDelta;
//    float32 timestampDelta;
//    float32 dischargeSlope;
//    float32 timeDiffrenence;
//
//    if(timestampNew < timestampOld)
//    {
//        timeDiffrenence = (float32)(STM_CNT_MAX_VALUE - (timestampOld - timestampNew));
//
//    }
//    else
//    {
//        timeDiffrenence = (float32)(timestampNew - timestampOld);
//    }
//
//    // slope calculation
//    dcBusVoltageDelta = dcBusVoltageOld - dcBusVoltageNew;
//    timestampDelta = timeDiffrenence / (1000000.0F);//(((float32) timestampNew) - ((float32) timestampOld))
//    dischargeSlope = dcBusVoltageDelta / timestampDelta;
//
//    return dischargeSlope;
//}


/*********************************************************************************************************
 *                       END OF FILE
 ********************************************************************************************************/
