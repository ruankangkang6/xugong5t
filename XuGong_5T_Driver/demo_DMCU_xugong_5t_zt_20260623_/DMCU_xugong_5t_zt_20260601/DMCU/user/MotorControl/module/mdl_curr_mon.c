/*****************************************************************************************************//*
 * @file     mdl_curr_mon.c                                                                             *
 * @author                                                                                            *
 * @brief    Current monitor module that checks for over-current and current leakage on the phases.     *
 ********************************************************************************************************
                                                                                                        *
 ********************************************************************************************************/

/*********************************************************************************************************
 *                       INCLUDE FILES
 ********************************************************************************************************/
#include "mdl_curr_mon.h"  
#include "cfg_motor.h"
#include "mdl_errorCtrl.h"
#include "mdl_applicationDevErr.h"
#include <math.h>

/*********************************************************************************************************
 *                       PRIVATE DEFINES
 ********************************************************************************************************/
//#define HCM_AMP_MAX 999.78
/*********************************************************************************************************
 *                       PRIVATE DATA TYPES
 ********************************************************************************************************/

/*********************************************************************************************************
 *                       PRIVATE VARIABLES
 ********************************************************************************************************/
//logging structure that stores current maximals in order to help predict the leakage tolerance and
//over-current threshold
CURR_VT_MON_LOG MDL_CURR_MON_log = {0};
MDL_CURR_ERRS_U MDL_CURR_errs = {0};

/*********************************************************************************************************
 *                       GLOBAL VARIABLES DEFINITION
 ********************************************************************************************************/

/*********************************************************************************************************
 *                       PRIVATE FUNCTIONS DECLARATION
 ********************************************************************************************************/
static void MDL_CURR_MON_checkCurrentSum(const CTRL_io_S *driveValues, ERR_E *err);
static void MDL_CURR_MON_checkOvercurrent(FOC_handle_S *handle, ERR_E *err);
static void MDL_CURR_Cal_RMS(FOC_handle_S *handle);

/*********************************************************************************************************
 *                       PUBLIC FUNCTIONS DEFINITION
 ********************************************************************************************************/
/*****************************************************************************************************//**
 * @brief  Check if there is any current leakage or over-current on the phases. If any is detected, error
 *         flags will be set in the handle.
 *
 * @param  [in, out]    *handle - handle to the field oriented control
 * @param  [out]        *err - error handling parameter.
 * @return Nothing.
 * @exception ERR_FAIL - current leakage or over-current occurred.
 *
 * @author 
 * @date   2018-08-23
 ********************************************************************************************************/
#pragma CODE_SECTION(MDL_CURR_MON_checkPhaseCurrents, ".TI.ramfunc");
void MDL_CURR_MON_checkPhaseCurrents(FOC_handle_S *handle, ERR_E *err)
{
    ERR_E error = ERR_OK;
    boolean errorEncountered = FALSE;
    boolean initialCalibFinished;
    boolean phaseOvercurrent;

    //零漂标定完成
    if(handle->currentsCalibrate_finished == TRUE)
    {
        //检查漏电流
        MDL_CURR_MON_checkCurrentSum(&handle->controlValues, &error);

        if(error != ERR_OK)
        {
            MDL_CURR_errs.B.currentLeakage_mon = TRUE;
            errorEncountered = TRUE;
        }
    }

    MDL_CURR_MON_checkOvercurrent(handle, &error);

    if(error == ERR_FAIL)
    {
        phaseOvercurrent = TRUE;
        errorEncountered = TRUE;
    }

    //计算电流有效值
    //MDL_CURR_Cal_RMS(handle);

    //过流或零漂标定未完成，则清0
    initialCalibFinished = handle->currentsCalibrate_finished;
    // if((initialCalibFinished != FALSE) || (phaseOvercurrent != FALSE))
    // {
    //     MDL_CURR_MON_log.maxCurrentA = 0.0f;
    //     MDL_CURR_MON_log.maxCurrentB = 0.0f;
    //     MDL_CURR_MON_log.maxCurrentC = 0.0f;
    // }

    if(err != NULL_PTR)
    {
        if(errorEncountered == TRUE)
        {
            *err = ERR_FAIL;
            MDL_appDevErrIn(AppErr_Mdl_CurrMon, ERR_FAIL);
        }
        else
        {
            *err = ERR_OK;
        }
    }
}

/*********************************************************************************************************
 *                       PRIVATE FUNCTIONS DEFINITION
 ********************************************************************************************************/
/*****************************************************************************************************//**
 * @brief  Checks if there is current leakage by checking the current sum.
 *
 * @param  [in]         *driveValues - drive values structure that contains currents to be checked.
 * @param  [out]        *err - error handling parameter.
 * @return Nothing.
 * @exception ERR_FAIL - the current leakage is greater than the currentLeakTolerance.
 *
 * @author 
 * @date   2018-08-24
 ********************************************************************************************************/
#pragma CODE_SECTION(MDL_CURR_MON_checkCurrentSum, ".TI.ramfunc");
static void MDL_CURR_MON_checkCurrentSum(const CTRL_io_S *driveValues, ERR_E *err)
{
    float32 phaseA = driveValues->is_meas_a;
    float32 phaseB = driveValues->is_meas_b;
    float32 phaseC = driveValues->is_meas_c;
    const float32 currentLeakTolerance = CFG_HCM_MAX_CURRENT * CFG_CURR_MON_LEAKAGE_FACT;  //  HCM_AMP_MAX
    float32 currentSum;
    float32 currentLeakage;

    currentSum = phaseA + phaseB + phaseC;
    currentLeakage = (currentSum >= 0.0f) ? currentSum : -currentSum;
    if(currentLeakage > currentLeakTolerance)
    {
        *err = ERR_FAIL;
    }
    else
    {
        *err = ERR_OK;
    }
    if(currentLeakage > MDL_CURR_MON_log.maxLeakage)
    {
        MDL_CURR_MON_log.maxLeakage = currentLeakage;
    }
}

/*****************************************************************************************************//**
 * @brief  Checks if there is over-current on any of the phases.
 *
 * @param  [in]         *driveValues - drive values structure that contains currents to be checked.
 * @param  [out]        *err - error handling parameter.
 * @return Nothing.
 * @exception ERR_FAIL - the current on at least one phase is greater than the overcurrentThreshold.
 *
 * @author 
 * @date   2018-08-24
 ********************************************************************************************************/
#pragma CODE_SECTION(MDL_CURR_MON_checkOvercurrent, ".TI.ramfunc");
static void MDL_CURR_MON_checkOvercurrent(FOC_handle_S *handle, ERR_E *err)
{
    CTRL_io_S *driveValues;

    driveValues = &(handle->controlValues);

    float32 phaseA = driveValues->is_meas_a;
    float32 phaseB = driveValues->is_meas_b;
    float32 phaseC = driveValues->is_meas_c;
    //float32 overcurrentThreshold = CFG_CURR_MON_OVERCURRENT;

    //软件过流阈值
    float32 overcurrentThreshold = (float32)handle->Parameter.overCurrentValue;

    //软件过流延时
    static uint8 overCurrentA_counter = 0u;
    static uint8 overCurrentB_counter = 0u;
    static uint8 overCurrentC_counter = 0u;

    //进行电流滤波
//    phaseA = CTRL_fltUpdate(phaseA, &Acurrent_flt);
//    phaseB = CTRL_fltUpdate(phaseB, &Bcurrent_flt);
//    phaseC = CTRL_fltUpdate(phaseC, &Ccurrent_flt);

    //电流绝对值
    float32 absPhaseA = (phaseA >= 0.0f) ? phaseA : -phaseA;
    float32 absPhaseB = (phaseB >= 0.0f) ? phaseB : -phaseB;
    float32 absPhaseC = (phaseC >= 0.0f) ? phaseC : -phaseC;

    *err = ERR_OK;

    /*********************************************************************************************************
     *                      PHASE A
     ********************************************************************************************************/

    //check for overcurrent
    if(absPhaseA > overcurrentThreshold) 
    {
        *err = ERR_FAIL;

        //软件过流延时3个FOC周期
        if(overCurrentA_counter >= OVER_CURRVOLT_DELAY)
        {
            MDL_CURR_errs.B.phaseOvercurrentA_mon = TRUE;
        }
        else
        {
            overCurrentA_counter++;
        }
    }
    else
    {
        //一直不过流或者过压不到3个周期则计数清零，保证连续3次过流才报软件过流故障
        overCurrentA_counter = 0;
    }
    //record the maximal current
    if(absPhaseA > MDL_CURR_MON_log.maxCurrentA)
    {
        MDL_CURR_MON_log.maxCurrentA = absPhaseA;
    }

    /*********************************************************************************************************
     *                      PHASE B
     ********************************************************************************************************/
    #if CFG_CURRENT_HALL_TYPE == 0
    //check for overcurrent
    if(absPhaseB > overcurrentThreshold)
    {
        *err = ERR_FAIL;
        //软件过流延时3个FOC周期
        if(overCurrentB_counter >= OVER_CURRVOLT_DELAY)
        {
            MDL_CURR_errs.B.phaseOvercurrentB_mon = TRUE;
        }
        else
        {
            overCurrentB_counter++;
        }
    }
    else
    {
        //一直不过流或者过压不到3个周期则计数清零，保证连续3次过流才报软件过流故障
        overCurrentB_counter = 0;
    }
    #else
    MDL_CURR_errs.B.phaseOvercurrentB_mon = FALSE;
    #endif
    //record the maximal current
    if(absPhaseB > MDL_CURR_MON_log.maxCurrentB)
    {
        MDL_CURR_MON_log.maxCurrentB = absPhaseB;
    }

    /*********************************************************************************************************
     *                      PHASE C
     ********************************************************************************************************/
    //check for overcurrent
    if(absPhaseC > overcurrentThreshold)
    {
        *err = ERR_FAIL;
        //软件过流延时3个FOC周期
        if(overCurrentC_counter >= OVER_CURRVOLT_DELAY)
        {
            MDL_CURR_errs.B.phaseOvercurrentC_mon = TRUE;
        }
        else
        {
            overCurrentC_counter++;
        }
    }
    else
    {
        //一直不过流或者过压不到3个周期则计数清零，保证连续3次过流才报软件过流故障
        overCurrentC_counter = 0;
    }
    //record the maximal current
    if(absPhaseC > MDL_CURR_MON_log.maxCurrentC)
    {
        MDL_CURR_MON_log.maxCurrentC = absPhaseC;
    }
}

/*****************************************************************************************************//**
 * @brief  计算ABC三相电流的有效值
 *
 * @param  [in]
 * @param  [out]
 * @return Nothing.
 * @exception ERR_FAIL
 *
 * @author 
 * @date   2020-03-27
 ********************************************************************************************************/
static void MDL_CURR_Cal_RMS(FOC_handle_S *handle)
{

    static uint16 i =0;
    static float32 iaSum;
    static float32 ibSum;
    static float32 icSum;

    float32 ia = handle->controlValues.is_meas_a;
    float32 ib = handle->controlValues.is_meas_b;
    float32 ic = handle->controlValues.is_meas_c;

    iaSum += ia * ia;
    ibSum += ib * ib;
    icSum += ic * ic;
    i++;

    if(i >= 1000)
    {
        handle->iaRMS = sqrtf(iaSum * 0.001);
        handle->ibRMS = sqrtf(ibSum * 0.001);
        handle->icRMS = sqrtf(icSum * 0.001);
        i     = 0;
        iaSum = 0;
        ibSum = 0;
        icSum = 0;
    }
    else
    {

    }
}

/*****************************************************************************************************//**
 * @brief  输出电流记录结构体指针
 *
 * @param  [in]
 * @param  [out]
 * @return Nothing.
 * @exception ERR_FAIL
 *
 * @author 
 * @date   2020-03-27
 ********************************************************************************************************/
CURR_VT_MON_LOG * MDL_CURR_outPutValue(void)
{
    return &MDL_CURR_MON_log;
}

/*********************************************************************************************************
 *                       END OF FILE
 ********************************************************************************************************/
