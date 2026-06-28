/*********************************************************************************************************//*
* @file    mdl_errorCtrl.c                                                                                  *
* @authors                                                                                               *
* @brief   Err control source file.                                                                         *
*************************************************************************************************************
                                                                                                            *
*************************************************************************************************************/

/*************************************************************************************************************
 *                                  INCLUDE FILES
 ************************************************************************************************************/
#include "mdl_errorCtrl.h"
#include "mdl_motor_lock.h"
#include "foc.h"
#include "hcm.h"
#include "mdl_temp.h"
#include "motor_main.h"
/*************************************************************************************************************
 *                                  PRIVATE DEFINES
 ************************************************************************************************************/
//#define ERR_LIST_CNT 18

/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES
 ************************************************************************************************************/


/*************************************************************************************************************
 *                                  PRIVATE VARIABLES
 ************************************************************************************************************/


/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION
 ************************************************************************************************************/
uint8 minDeratingFactor = 100;
boolean MDL_errCtrl_SystemFault = FALSE;
float32 allError[MDL_ERRCTRL_SUM] = {0};
/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DEFINITION
 ************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief   单个故障处理机制.
 *************************************************************************************************************
 * @param  [in]        *Single_error_control   - single_error
 * @param  [out]
 * @return No return value.
 *************************************************************************************************************
 * @exception ERR_NULL_PTR - NULL PTR argument passed
 *************************************************************************************************************
 * @author 
 * @date   2019-06-03
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_ERRCTRL_singleHandle, ".TI.ramfunc");
void MDL_ERRCTRL_singleHandle(Single_error_control *single_error,float32 value_handle)
{
    MDL_ERRCTRL_state_E stage_temp;
    MDL_ERRCTRL_state_E stage_togo_temp;
    MDL_ERRCTRL_error_E error;
    sint16             warning_temp;
    sint16              derating_temp;
    sint16              zerotrq_temp;
    sint16             over_temp;
    sint16              derating_percent_temp;
    sint16              under_temp;
//  sint8               zero_trq_temp;

    stage_temp = single_error->stage;
    stage_togo_temp = single_error->stage_togo;
    warning_temp = single_error->warning_level;
    derating_temp = single_error->derating_level;
    zerotrq_temp = single_error->zerotrq_level;
    over_temp = single_error->over_level;
    under_temp = single_error->ubder_level;
    derating_percent_temp = single_error->derating_percent;
//  zero_trq_temp = single_error->zero_handle_trq;
    if(single_error->directCmdFlg == FALSE)
    {//0,1,2,3,4:正常态,报警,降额,零扭矩,关波
        if(stage_temp == MDL_ERRCTRL_state_SHUTDOWN)
        {
            single_error->stage_togo = MDL_ERRCTRL_state_SHUTDOWN;
        }
        else
        {
            if(single_error->ascending_flag == TRUE)//升序，warning值最小
            {
                if(value_handle < warning_temp)
                {
                    stage_togo_temp = MDL_ERRCTRL_state_NORM;
                }
                else if(value_handle < derating_temp)
                {
                    if(single_error->warning_enable == TRUE)
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_WARN;
                    }
                    else
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_NORM;
                    }
                }
                else if(value_handle < zerotrq_temp)
                {
                    if(single_error->derating_enable == TRUE)
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_DERATING;
                    }
                    else if(single_error->warning_enable == TRUE)
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_WARN;
                    }
                    else
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_NORM;
                    }
                }
                else if(value_handle < over_temp)
                {
                    if(single_error->zerotrq_enable == TRUE)
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_ZEROTRQ;
                    }
                    else if(single_error->derating_enable == TRUE)
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_DERATING;
                    }
                    else if(single_error->warning_enable == TRUE)
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_WARN;
                    }
                    else
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_NORM;
                    }
                }
                else
                {
                    stage_togo_temp = MDL_ERRCTRL_state_SHUTDOWN;
                }
            }
            else
            {
                if(value_handle > warning_temp)
                {
                    stage_togo_temp = MDL_ERRCTRL_state_NORM;
                }
                else if(value_handle > derating_temp)
                {
                    if(single_error->warning_enable == TRUE)
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_WARN;
                    }
                    else
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_NORM;
                    }
                }
                else if(value_handle > zerotrq_temp)
                {
                    if(single_error->derating_enable == TRUE)
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_DERATING;
                    }
                    else if(single_error->warning_enable == TRUE)
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_WARN;
                    }
                    else
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_NORM;
                    }
                }
                else if(value_handle > under_temp)
                {
                    if(single_error->zerotrq_enable == TRUE)
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_ZEROTRQ;
                    }
                    else if(single_error->derating_enable == TRUE)
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_DERATING;
                    }
                    else if(single_error->warning_enable == TRUE)
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_WARN;
                    }
                    else
                    {
                        stage_togo_temp = MDL_ERRCTRL_state_NORM;
                    }
                }
                else
                {
                    stage_togo_temp = MDL_ERRCTRL_state_SHUTDOWN;
                }
            }
        }

        //根据stage_togo 来确定执行的语句
        switch(stage_togo_temp)
        {
            case MDL_ERRCTRL_state_NORM:
                //恢复降额点
                derating_percent_temp = 100;

                single_error->warning_flag = FALSE;

                single_error->closepwm_flag = FALSE;

                single_error->derating_flag = FALSE;

                single_error->zerotrq_flag = FALSE;

                stage_temp = MDL_ERRCTRL_state_NORM;
                break;

            case MDL_ERRCTRL_state_WARN:
                if(single_error->warning_enable == TRUE)
                {
                    single_error->warning_flag = TRUE;

                    //恢复降额点
                    derating_percent_temp = 100;

                    stage_temp = MDL_ERRCTRL_state_WARN;

                    single_error->closepwm_flag = FALSE;

                    single_error->derating_flag = FALSE;

                    single_error->zerotrq_flag = FALSE;

                }
                else
                {
                    single_error->warning_flag = FALSE;

                    error = MDL_ERRCTRL_error_stage;
                }
                break;

            case MDL_ERRCTRL_state_DERATING:
                //降额
                if(single_error->derating_enable == TRUE)
                {
                    single_error->derating_flag = TRUE;

                    //算降额点
                    derating_percent_temp = (uint8)((float32)(single_error->zerotrq_level - value_handle)   //fp64_t
                            *100/(single_error->zerotrq_level - single_error->derating_level));

                    stage_temp = MDL_ERRCTRL_state_DERATING;

                    single_error->closepwm_flag = FALSE;

                    single_error->zerotrq_flag = FALSE;

                    single_error->warning_flag = FALSE;

                }
                else
                {
                    single_error->derating_flag = FALSE;

                    error = MDL_ERRCTRL_error_stage;
                }
                break;

            case MDL_ERRCTRL_state_ZEROTRQ:
                //零扭矩
                if(single_error->zerotrq_enable == TRUE)
                {
                    single_error->zerotrq_flag = TRUE;

                    //算降额点
                    derating_percent_temp = 0;

                    stage_temp = MDL_ERRCTRL_state_ZEROTRQ;

                    single_error->closepwm_flag = FALSE;

                    single_error->warning_flag = FALSE;

                    single_error->derating_flag = FALSE;

                }
                else
                {
                    single_error->zerotrq_flag = FALSE;

                    error = MDL_ERRCTRL_error_stage;
                }
                break;

            case MDL_ERRCTRL_state_SHUTDOWN:
                //关波
                if(single_error->closepwm_enable == TRUE)
                {
                    single_error->closepwm_flag = TRUE;

                    //算降额点
                    derating_percent_temp = 0;

                    stage_temp = MDL_ERRCTRL_state_SHUTDOWN;

                    single_error->warning_flag = FALSE;

                    single_error->derating_flag = FALSE;

                    single_error->zerotrq_flag = FALSE;

                }
                else
                {
                    single_error->closepwm_flag = FALSE;

                    error = MDL_ERRCTRL_error_stage;
                }
                break;

            default:
                single_error->stage = MDL_ERRCTRL_state_SHUTDOWN;
        }

        single_error->stage = stage_temp;
        single_error->stage_togo = stage_togo_temp;
        single_error->derating_percent = derating_percent_temp;
        single_error->error_state = error;
    }
    else////数字量，可以直接关管
    {
        single_error->closepwm_flag = (uint8) value_handle;

        if(single_error->closepwm_flag == TRUE)
        {
            single_error->stage = MDL_ERRCTRL_state_SHUTDOWN;
            single_error->derating_percent = 0;
        }
    }

}


#pragma CODE_SECTION(getAllError, ".TI.ramfunc");
void getAllError(void)
{
    FOC_feedback_S * foc_FeedBack;
	HCM_calib_errs_U * hcmErr;
	ERR_E tempErrLocal;

    FOC_subHandle();
    foc_FeedBack = FOC_getFeedbackPointer();
	hcmErr = Get_hcmErrPointer();

    allError[MDL_ERRCTRL_Hard_OC] = (foc_FeedBack->hardErr.B.Hd_OC_U_m || foc_FeedBack->hardErr.B.Hd_OC_V_m || \
				foc_FeedBack->hardErr.B.Hd_OC_W_m);
    allError[MDL_ERRCTRL_Hard_OV] = foc_FeedBack->hardErr.B.HardwareOV;
    allError[MDL_ERRCTRL_DesaturationFault] = foc_FeedBack->hardErr.B.ModuleFault;
    allError[MDL_ERRCTRL_Software_OC] = foc_FeedBack->focErr.B.phaseOvercurrentA || foc_FeedBack->focErr.B.phaseOvercurrentB \
							|| foc_FeedBack->focErr.B.phaseOvercurrentC;
    allError[MDL_ERRCTRL_Software_OV] = (foc_FeedBack->focErr.B.dcOvervoltage);
    allError[MDL_ERRCTRL_Software_UV] = (foc_FeedBack->focErr.B.dcUndervoltage);
    allError[MDL_ERRCTRL_LowVolt_UV] = 10;//根据阈值暂定
    allError[MDL_ERRCTRL_ResolverFault] = foc_FeedBack->focErr.B.resolverHwFault;
    allError[MDL_ERRCTRL_CurrMonFault] = ((hcmErr->B.iA_OverOffsets) || (hcmErr->B.iB_OverOffsets) || (hcmErr->B.iC_OverOffsets));
    allError[MDL_ERRCTRL_MotorOverTemperature] = valueOut[MDL_TEMP_sensor_MOTOR_Max];//FH_MotorTempMax_RP
    allError[MDL_ERRCTRL_InvOverTemperature] = valueOut[MDL_TEMP_sensor_IGBT_Max];//FH_IGBTTempMax_RP
    allError[MDL_ERRCTRL_OverSpd] = foc_FeedBack->focErr.B.overSpeed;
    allError[MDL_ERRCTRL_CanFault] = (ECanaRegs.CANES.bit.BO || ECanaRegs.CANES.bit.EP);//
    allError[MDL_ERRCTRL_PhaseLack] = 0;
    allError[MDL_ERRCTRL_ResolverVolt] = foc_FeedBack->focErr.B.resolverHwFault;
    allError[MDL_ERRCTRL_SBC] = 0;
    allError[MDL_ERRCTRL_HallPower] = 0;
    allError[MDL_ERRCTRL_TempSensorFault] = 0;
    allError[MDL_ERRCTRL_CtrlBoardOverTemperature] = MDL_TEMP_getTemp(MDL_TEMP_sensor_CTLB_TEMP,&tempErrLocal);
    
    // allError[MDL_ERRCTRL_MotorTempSwitchFault_L2H] = MtrTemp_Fault->SwitchFault_L2H;
    // allError[MDL_ERRCTRL_MotorTempSwitchFault_H2L] = MtrTemp_Fault->SwitchFault_H2L;
}

/*********************************************************************************************************//**
 * @brief   处理各个故障.
 *************************************************************************************************************
 * @param  [in]        *Single_error_control   - single_error
 * @param  [out]
 * @return No return value.
 *************************************************************************************************************
 * @exception 
 *************************************************************************************************************
 * @author 
 * @date   2019-06-03
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_ERRCTRL_errHandle, ".TI.ramfunc");
void MDL_ERRCTRL_errHandle(void)
{
    float32 value = 0.0f;
    boolean pwmRuningFlag;
    uint8 i;       

    float32 * value_handle;

    getAllError();

    value_handle = allError;

    pwmRuningFlag = FOC_getPwmRuningFlag();

    for ( i = 0; i < MDL_ERRCTRL_SUM; i++)
    {
//        if(i == MDL_ERRCTRL_Software_UV)
//        {
//            //调试
//            // if(pwmRuningFlag == TRUE)
//            // {
//            //  value = value_handle[i];
//            //  MDL_ERRCTRL_singleHandle(Error_list_cfg[i], value);
//            // }
//        }
//        else
//        {
            value = value_handle[i];
            MDL_ERRCTRL_singleHandle(Error_list_cfg[i], value);
//        }
        //若有故障出现，则全局变量故障标志位置1
        if(Error_list_cfg[i]->closepwm_flag == 1)
        {
            MDL_errCtrl_SystemFault = TRUE;
        }

    }

    MDL_ERRCTRL_calDeratingFactor();
}

/*********************************************************************************************************//**
 * @brief   得到各个故障处理下降额参数.
 *************************************************************************************************************
 * @param  [in]        *Single_error_control   - single_error
 * @param  [out]
 * @return No return value.
 *************************************************************************************************************
 * @exception 
 *************************************************************************************************************
 * @author 
 * @date   2019-06-03
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_ERRCTRL_calDeratingFactor, ".TI.ramfunc");
void MDL_ERRCTRL_calDeratingFactor(void)
{
    uint8 i;
    uint8 min_derating_factor = 100;
//    uint8 MotorLock_DrtFactor = 100;
//    uint8 climbFail_DrtFactor = 100;

//    MotorLock_DrtFactor = Get_MtrLock_DrtFactor();
//    climbFail_DrtFactor = getClimbFailDrtFactor();

    for( i = 0; i < MDL_ERRCTRL_SUM; i++)
    {
        if(min_derating_factor > Error_list_cfg[i]->derating_percent)
        {
            min_derating_factor = Error_list_cfg[i]->derating_percent;
        }
        else
        {
            ;
        }
    }

//    if (MotorLock_DrtFactor < min_derating_factor)
//    {
//        min_derating_factor = MotorLock_DrtFactor;
//    }
//
//    if (climbFail_DrtFactor < min_derating_factor)
//    {
//        min_derating_factor = climbFail_DrtFactor;
//    }

    minDeratingFactor =  min_derating_factor;

}

/*********************************************************************************************************//**
 * @brief   得到上位机的参数.
 *************************************************************************************************************
 * @param  [in]        *MDL_param_set_S   - ParamSet
 * @param  [out]
 * @return No return value.
 *************************************************************************************************************
 * @exception ERR_NULL_PTR - NULL PTR argument passed
 *************************************************************************************************************
 * @author 
 * @date   2019-06-03
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_ERRCTRL_getDebugParam, ".TI.ramfunc");
void MDL_ERRCTRL_getDebugParam(MDL_param_set_S * ParamSet)
{
     if(Motor_DebugInOut.DebugIn.CurrentFltThres_Ena)
     {
        Error_list_cfg[MDL_ERRCTRL_Software_OC]->over_level = ParamSet->overCurrVolt_Value.B.overCurrent;
        Error_list_cfg[MDL_ERRCTRL_Software_OV]->over_level = ParamSet->overCurrVolt_Value.B.overVoltage;
        Error_list_cfg[MDL_ERRCTRL_Software_UV]->ubder_level = ParamSet->overCurrVolt_Value.B.underVoltage;

        Motor_DebugInOut.DebugIn.CurrentFltThres_Ena = 0;
     }

     if (Motor_DebugInOut.DebugIn.MtrTempFltThres_Ena)
     {
        Error_list_cfg[MDL_ERRCTRL_MotorOverTemperature]->over_level = ParamSet->overTemp_Value.B.motor_overTemp1;
        Error_list_cfg[MDL_ERRCTRL_InvOverTemperature]->over_level = ParamSet->overTemp_Value.B.swMoudule_overTemp;

        Motor_DebugInOut.DebugIn.MtrTempFltThres_Ena = 0;
     }

}

/*********************************************************************************************************//**
 * @brief   清除各个故障位.
 *************************************************************************************************************
 * @param  [in]        *Single_error_control   - single_error
 * @param  [out]
 * @return No return value.
 *************************************************************************************************************
 * @exception 
 *************************************************************************************************************
 * @author 
 * @date   2019-06-03
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_ERRCTRL_clearAllFault, ".TI.ramfunc");
void MDL_ERRCTRL_clearAllFault(void)
{
    uint8 i;

    for( i = 0; i < MDL_ERRCTRL_SUM; i++)
    {
        Error_list_cfg[i]->closepwm_flag = FALSE;
        Error_list_cfg[i]->warning_flag = FALSE;
        Error_list_cfg[i]->derating_flag = FALSE;
        Error_list_cfg[i]->zerotrq_flag = FALSE;
        Error_list_cfg[i]->error_state = MDL_ERRCTRL_error_NONE;
        Error_list_cfg[i]->derating_percent = 100;
        Error_list_cfg[i]->stage = MDL_ERRCTRL_state_NORM;
        Error_list_cfg[i]->stage_togo = MDL_ERRCTRL_state_NORM;
    }
    MDL_errCtrl_SystemFault = FALSE;

}

/*********************************************************************************************************//**
 * @brief   得到各个故障处理下降额参数.
 *************************************************************************************************************
 * @param  [in]        void
 * @param  [out]
 * @return No return value.
 *************************************************************************************************************
 * @exception 
 *************************************************************************************************************
 * @author 
 * @date   2019-06-03
 ************************************************************************************************************/
uint8 MDL_ERRCTRL_getDeratingFactor(void)
{
    return minDeratingFactor;
}

/*********************************************************************************************************//**
 * @brief   得到某个故障关波标志位.
 *************************************************************************************************************
 * @param  [in]        void
 * @param  [out]
 * @return No return value.
 *************************************************************************************************************
 * @exception 
 *************************************************************************************************************
 * @author 
 * @date   2019-06-03
 ************************************************************************************************************/
uint8 MDL_ERRCTRL_getErrCollection(MDL_ERR_DISTRIBUTR_E err)
{
    return Error_list_cfg[err]->closepwm_flag;
}

/*********************************************************************************************************//**
 * @brief   得到系统故障标志位.
 *************************************************************************************************************
 * @param  [in]        void
 * @param  [out]
 * @return No return value.
 *************************************************************************************************************
 * @exception 
 *************************************************************************************************************
 * @author 
 * @date   2019-06-03
 ************************************************************************************************************/
boolean MDL_ERRCTRL_getSysFault(void)
{
    return MDL_errCtrl_SystemFault;
}

uint32 getErrArrayAll(void)
{
    uint32 i = 0;
    uint32 rtn = 0;

    for (i=0;i<MDL_ERRCTRL_SUM;i++)
    {
        if (Error_list_cfg[i]->closepwm_flag == 1)
        {
            rtn |= (1 << i);
        }
    }

    return rtn;
}

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DEFINITION
 ************************************************************************************************************/


/*************************************************************************************************************
 *                                  END OF FILE
 ************************************************************************************************************/
