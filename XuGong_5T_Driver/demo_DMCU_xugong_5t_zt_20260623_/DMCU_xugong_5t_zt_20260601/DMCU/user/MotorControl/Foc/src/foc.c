/*********************************************************************************************************//**
 * @file    foc.c                                                                                            *
 * @authors                                                                                                *
 * @brief   Field-Oriented Control (FOC) source file.                                                        *
 *************************************************************************************************************
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "boardinterface.h"

#include <string.h>
#include "foc.h"
//#include "gate_drive.h"
#include "hcm.h"
#include "mse.h"
#include "cfg_motor.h"
#include "utils.h"
#include "timerDelay.h"
#include "mdl_curr_mon.h"
#include "mse.h"
#include "control.h"
#include "mdl_errorCtrl.h"
#include "drive_motor_ctrl.h"
#include "mdl_test.h"
#include "mdl_angle_calspdloop.h"
//#include "Rte_CDD_SWC.h"
#include "pi_parameter.h"
#include "mdl_applicationDevErr.h"
#include "function.h"
//#include "SchM_motorCtrl.h"
#include "freq_adjust.h"
//#include "CDD_Gtm.h"
#include "cfg_bsp_res.h"
#include "motor_main.h"
#include "mdl_antishock.h"
#include "mdl_ism.h"

#include "nvm.h"
/*************************************************************************************************************
 *                                  PRIVATE DEFINES                                                          *
 *************************************************************************************************************/
#define FOC_SAFE_PWM_DUTY_CYCLE    (0.5f)   //!< Safe value of PWM duty cycle for the motor control

/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES                                                       *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE VARIABLES                                                        *
 *************************************************************************************************************/
static  FOC_driveCmd_S FOC_defCmd    = { 0 };
static       boolean         FOC_mActive   = FALSE;
       FOC_handle_S   FOC_mHandle   = { 0 };
static       FOC_err_U      FOC_mErrors   = { 0 };
//static       boolean         OverSpeed_error = FALSE;
static       FOC_hdwareDetect_err_U FOC_hardwareDetect_errors = {.R=0}; 
static       sint16  calibration_delay_counts = 0;
static       ERR_E FOC_initErr_E = ERR_OK;
static       uint16 PositionRdc = 0;
static       boolean            FOC_initFlashFlag = FALSE;

uint16 initFlag = 0;
/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION                                              *
 *************************************************************************************************************/
FOC_feedback_S FOC_mFeedback = { 0 };

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION                                            *
 *************************************************************************************************************/
static void FOC_handleAngle(void);
static void FOC_handleCurrents(void);
static void FOC_handleDCVoltage(void); 
static void FOC_handleSpeed(void);
static void FOC_handleThrottle(void);
static void FOC_algorithm(void); 
static void FOC_handleMotor(void);
static void FOC_updateFeedback(void);
static void FOC_updateControlParam(void);
/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DEFINITION                                              *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief Function used to initialise Field-Oriented Control.
 *************************************************************************************************************
 * @param  [out]           *err    - pointer to error handling parameter
 * @return No return value.
 *************************************************************************************************************
 * @exception ERR_NULL - pointer to one of the input arguments is NULL
 *************************************************************************************************************
 * @author
 * @date   2017-04-02
 ************************************************************************************************************/
void FOC_init(ERR_E *err)
{
    ERR_E         errLocal = ERR_OK;

    NULL_CHECK1(errLocal, err);

    if (errLocal == ERR_OK)
    {
        if (FOC_initFlashFlag == TRUE)
        {
            errLocal = ERR_ALREADY_INITIALIZED;
        }
        else
        {
            ;
        }
    }
    else
    {
        ;
    }

    if (errLocal == ERR_OK)
    {
        memset(&FOC_mHandle, 0, sizeof(FOC_handle_S));
        memset(&FOC_defCmd, 0, sizeof(FOC_driveCmd_S));
        memset(&FOC_mErrors, 0, sizeof(FOC_err_U));
        memset(&FOC_hardwareDetect_errors, 0, sizeof(FOC_hdwareDetect_err_U));
        memset(&FOC_mFeedback, 0, sizeof(FOC_feedback_S));

        hwFaultInit();

        driveMotorInit();

        /* --------------------- *
         *   SET HANDLE VALUES   *
         * --------------------- */
        FOC_mHandle.state = FOC_state_NORMAL;
        FOC_mHandle.command = FOC_defCmd;

        //默认占空比0.5
        FOC_mHandle.controlValues.d1 = FOC_SAFE_PWM_DUTY_CYCLE;
        FOC_mHandle.controlValues.d2 = FOC_SAFE_PWM_DUTY_CYCLE;
        FOC_mHandle.controlValues.d3 = FOC_SAFE_PWM_DUTY_CYCLE;

        //默认扭矩限制
        FOC_mHandle.posTorqueLimit = CFG_MOTOR_T_MAX;
        FOC_mHandle.negTorqueLimit = -CFG_MOTOR_T_MAX;

        /* ------------------------------ *
         *    PREPARE CONTROL ALGORITHM   *
         * ------------------------------ */
         //PI控制器初始化
        PI_init();
        //初始化转速滤波器
        MSE_lpInit();
        //低通滤波初始化
        MDL_LOWPASS_FLT_init();
        //零飘初始化
        HCM_prepareCalibration();
        //FOC参数初始化
        //FOC_mHandle.Parameter.angleOffset = CFG_MOTROR_ANGLE_OFFSET;
        FOC_mHandle.Parameter.angleOffset = ptMotPara->angleOffset;
        FOC_mHandle.Parameter.overVoltageValue = CFG_DC_OVER_VOLTAGE;
        FOC_mHandle.Parameter.underVoltageValue = CFG_DC_UNDER_VOLTAGE;
        FOC_mHandle.Parameter.overCurrentValue = CFG_CURR_MON_OVERCURRENT;

        FOC_mHandle.Parameter.Ts = CFG_CTRL_TS;
        FOC_mHandle.Parameter.Rs = CFG_MOTOR_RS;
        FOC_mHandle.Parameter.Ld = CFG_MOTOR_LD;
        FOC_mHandle.Parameter.Lq = CFG_MOTOR_LQ;
        FOC_mHandle.Parameter.Phi = CFG_MOTOR_PHI;
        FOC_mHandle.Parameter.MotorZP = CFG_MOTOR_ZP;
        FOC_mHandle.Parameter.PwmFreq = CFG_PWM_FREQUENCY;
        FOC_mHandle.Parameter.kp_sl = motorRPM_pi.A;
        FOC_mHandle.Parameter.ki_sl = motorRPM_pi.B;
        FOC_mHandle.Parameter.kp_fw = f_w_pi.A;
        FOC_mHandle.Parameter.ki_fw = f_w_pi.B;
        FOC_mHandle.Parameter.idkp_cl = i_d_pi.A;
        FOC_mHandle.Parameter.idki_cl = i_d_pi.B;
        FOC_mHandle.Parameter.iqkp_cl = i_q_pi.A;
        FOC_mHandle.Parameter.iqki_cl = i_q_pi.B; 
        //增加过零点补偿值
        FOC_mHandle.Parameter.uszerocom = 0.0f;
        //增加频率
        FOC_mHandle.controlValues.frequencyRequest = CFG_PWM_FREQUENCY;
        //增加谐波注入参数
        FOC_mHandle.Parameter.HJ_Para.HJ_5th_Ena = FALSE;
        FOC_mHandle.Parameter.HJ_Para.HJ_7th_Ena = FALSE;
        FOC_mHandle.Parameter.HJ_Para.Us_5th = 0;
        FOC_mHandle.Parameter.HJ_Para.UsTheta_5th = 0;
        FOC_mHandle.Parameter.HJ_Para.Us_7th = 0;
        FOC_mHandle.Parameter.HJ_Para.UsTheta_7th = 0; 
        //增加防抖功能参数
        FOC_mHandle.Parameter.Antishock_Para.Manual_SetEna = FALSE;
        FOC_mHandle.Parameter.Antishock_Para.HPF_SetEna = FALSE;
        FOC_mHandle.Parameter.Antishock_Para.KalMan_SetEna = FALSE;
        FOC_mHandle.Parameter.Antishock_Para.GainLmt_Set = 0.0F;
        FOC_mHandle.Parameter.Antishock_Para.TrqLmt_Set  = 0.0F;
        FOC_mHandle.Parameter.Antishock_Para.Filter_Method = 1u;
        FOC_mHandle.Parameter.Antishock_Para.Fs_Set = 0.0f;
        FOC_mHandle.Parameter.Antishock_Para.R_Set = 0.0f;
        //初始化调制系数
        FOC_mHandle.controlValues.module_ratio_cal = 955;
        FOC_initErr_E = errLocal;

        initFlag = 1;
    }
    else
    {
        ;
    }

    if (err != NULL_PTR)
    {
        *err = errLocal;
    }
    return;
}

/*********************************************************************************************************//**
 * @brief Function used to stop FOC operation and clear the drive command.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-22
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_stop, ".TI.ramfunc");
void FOC_stop(void)
{
    // 进入临界区，优先关波
//    SchM_Enter_MotorCtrl_EXCLUSIVE_AREA_00();
    SchM_disableIRQs();
    //FOC_mHandle.command.enable = FALSE;
    FOC_mHandle.command = FOC_defCmd;
//    SchM_Exit_MotorCtrl_EXCLUSIVE_AREA_00();
    SchM_enableIRQs();
}

/*********************************************************************************************************//**
 * @brief clear drive command.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-22
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_getClearDrvCmd, ".TI.ramfunc");
FOC_driveCmd_S FOC_getClearDrvCmd(void)
{
    return FOC_defCmd;
}

/*********************************************************************************************************//**
 * @brief   This is a callback function for the CTU's Master Reload Signal ISR.
 * @details It is called at the beginning of every PWM cycle and it requests angle information from RTD chip.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-07-01
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_startHandler, ".TI.ramfunc");
void FOC_startHandler(void)
{
    //TODO 暂时屏蔽
    //e_ResolverHandle_Err errResolverLocal = Resolver_No_Err;
    BSP_RES_AD2S1210_err_E errRes;
    uint8 faultState;
    static uint8 cnt = 0;
    static uint8 focErrcnt = 0;
    
    if(focErrcnt > 1)
    {
        focErrcnt = 2;
        //FOC算法未完整执行
        if(FOC_mActive != FALSE)
        {
            FOC_mErrors.B.controlTiming = TRUE;
        }
    }
    else
    {
        focErrcnt++;
    }

    FOC_mActive = TRUE;
    //清掉标志位
    FOC_mHandle.currentsStored = FALSE;
    FOC_mHandle.angleStored    = FALSE;
    //TODO 暂时屏蔽
    //读取角度
    //errResolverLocal = Au6805_SpiGet_PositionValue(&PositionRdc);
//    PositionRdc = BSP_RES_AD2S1210_angleRequest(&BSP_RES_AD2S1210_device, &errRes);
    BSP_RES_AD2S1210_angleRequest(&BSP_RES_AD2S1210_device, &errRes);
    //faultState = BSP_RES_AD2S1210_getFaultState();
    // if(cnt >= 0)
    // {
    //     cnt = 0;
    //     BSP_RES_AD2S1210_decideFaultState();
    // }
    // else
    // {
    //     cnt ++;
    // }
    MSE_lpModify();

    //TODO 暂时屏蔽
    // if(errResolverLocal == Resolver_No_Err)
    // {
    //     FOC_mHandle.angleRequested = TRUE;
    // }
    // else if(errResolverLocal == Resolver_Err_ReadOverTime)
    // {
    //     FOC_mErrors.B.resolverRequest = TRUE;
    // }
    // else if(errResolverLocal == Resolver_Err_Hw)
    // {
    //     FOC_mErrors.B.resolverHwFault = TRUE;
    // }
    // else
    // {
    //  FOC_mErrors.B.resolverSysFault = TRUE;
    // }
}

/*********************************************************************************************************//**
 * @brief   This function handles current measurement data for the control algorithm.
 * @details It executes as a callback of the CTU FIFO interrupt when all current measurements are ready and
 *          stored in the CTU FIFO.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2017-04-02
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_measurementHandler, ".TI.ramfunc");
void FOC_measurementHandler(void)
{
    ERR_E  errLocal;

    if(FOC_mActive != FALSE)
    {
        // 更新电流采样值
        HCM_update(&errLocal);

        if(errLocal == ERR_OK)
        {
            FOC_mHandle.currentsStored = TRUE;
        }
        else
        {
            FOC_mErrors.B.currentMeasurement = TRUE;
        }
    }
    else
    {
        FOC_mHandle.currentsStored = FALSE;

    }
}

/*********************************************************************************************************//**
 * @brief   This is the main FOC handler.
 * @details It executes when all data required for the FOC algorithm is ready.
 *          Also, this is a callback function for CTU Trigger 1 interrupt which is triggered a predefined
 *          amount of time after MRS event. For details, see CTU driver configuration.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2017-04-02
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_mainHandler, ".TI.ramfunc");

FOC_hdwareDetect_err_U HardwareFaultGlobal = {0};
void FOC_mainHandler(void)
{
    //中断计数
    G_FocIsrCnt++;

    // Safety check
    if(FOC_mActive != FALSE)
    {
        // Refresh angle value
        FOC_handleAngle();

        // Refresh current phase values
        FOC_handleCurrents();

        // Hard-code DC Bus voltage
        FOC_handleDCVoltage();

        // Update speed estimation
        FOC_handleSpeed();

        // Update throttle value
        FOC_handleThrottle();

        //FOC算法
        FOC_algorithm();

        //硬件检测的故障PIN
        //TODO:depracted
        HardwareFaultGlobal = FOC_get_hardwareDetect_Errors();

        // Enable/disable PWM and MOSFET drivers
        FOC_handleMotor();

        // Update feedback data 
        //TODO:depracted
        //FOC_updateFeedback();

        // Mark the finish of this control cycle
        FOC_mActive = FALSE;

    }
    else
    {
        // Should not occur
    }
}


/*********************************************************************************************************//**
 * @brief 功能：得到状态机扭矩指令，并进行降额、限幅  derating and limitation
 *************************************************************************************************************
 * @return Motor torque command.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2020-09-17
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_getAdaptTorqueCmd, ".TI.ramfunc");
float32 FOC_getAdaptTorqueCmd(void)
{
    float32 torqueIn = 0.0f;//输入扭矩指令
    
    float32 TrqLmt_Fnl = 0.0f;
    float32 torqueAdapt = 0.0f;//最终输出扭矩指令
    float32 deratingPercent = 1.0f;
    //基于指令限制限幅
     torqueIn = Dynamic_Saturation(FOC_mHandle.command.torque, FOC_mHandle.posTorqueLimit, FOC_mHandle.negTorqueLimit);

//    // // calculate current reference using torque reference input from the drive command
//     deratingPercent = 0.01f * MDL_ERRCTRL_getDeratingFactor();
//     TrqLmt_Fnl = deratingPercent * getTorqueLimitFnl();
//     torqueIn = Dynamic_Saturation(torqueIn, TrqLmt_Fnl, -TrqLmt_Fnl);//基于外特性限幅
    
    // FOC_mFeedback.trqRef_BF_Damp  = torqueIn; //防抖开启之前的扭矩指令

    //调试
//    torqueAdapt = FOC_mHandle.command.torque;
     torqueAdapt = torqueIn;

    #ifdef ENABLE_ANTI_SHOCK
    float32 trq_cmp;
    static boolean cmp_flag = FALSE;
    //450~550rpm
    if(FOC_mFeedback.speedToVCU < 23.5619f)
    {
        cmp_flag = TRUE;
    }
    else if(FOC_mFeedback.speedToVCU > 28.7979f)
    {
        cmp_flag = FALSE;
    }
    else
    {
        ;
    }

    if(cmp_flag == TRUE)
    {
        trq_cmp = MDL_ANTI_SHOCK_HANDLE(&FOC_mHandle.Parameter);
    }
    else
    {
        trq_cmp = 0.0f;
        //清掉pi缓存
        CTRL_piReset(&anti_shock_pi);
    }

    torqueIn = torqueIn + trq_cmp;
    #endif

    // Trim torque value if it is larger than MAX torque
    if(torqueAdapt > CFG_MOTOR_T_MAX)
    {
        torqueAdapt = CFG_MOTOR_T_MAX;
    }
    if(torqueAdapt < -CFG_MOTOR_T_MAX)
    {
        torqueAdapt = -CFG_MOTOR_T_MAX;
    }
    FOC_mFeedback.trqRef_Fnl = torqueAdapt;

    return torqueAdapt;
}

/*********************************************************************************************************//**
 * @brief   Function used to update FOC parameter.
 * @details New command is updated by using the critical section to avoid possible data incoherence in
 *          main FOC ISR.
 *************************************************************************************************************
 * @param  [in]            newCmd - new FOC command
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-21
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_setDebugParam, ".TI.ramfunc");
void FOC_setDebugParam(MDL_param_set_S * ParamSet)
{

    // SchM_Enter_MotorCtrl_EXCLUSIVE_AREA_00();
    SchM_disableIRQs();
    
     if (Motor_DebugInOut.DebugIn.Kpi_SpdLoop_Ena)//与上位机统一
     {
        FOC_mHandle.Parameter.angleOffset = ParamSet->debugValue_Rx.C.Debug_value1;         //旋变零位调节
//        FOC_mHandle.controlValues.timeThetaDelayCal= ParamSet->debugValue_Rx.C.Debug_value1;
//        FOC_mHandle.controlValues.module_ratio_cal= ParamSet->debugValue_Rx.C.Debug_value1;
        //电压弱磁环kp和ki
        FOC_mHandle.Parameter.ki_fw = ParamSet->debugValue_Rx.C.Debug_value2 * 0.00001;     //0~1024 0~0.01024  精度0.00001
        FOC_mHandle.Parameter.kp_fw = ParamSet->debugValue_Rx.C.Debug_value3 * 0.01;        //0~1024 0~10.24 精度0.01
        //转速环kp和ki
        FOC_mHandle.Parameter.ki_sl = ParamSet->debugValue_Rx.C.Debug_value4 * 0.0001;     //0~1024 0~0.01024  精度0.00001
        //FOC_mHandle.controlValues.timeThetaDelayCal= ParamSet->debugValue_Rx.C.Debug_value5;
        FOC_mHandle.Parameter.kp_sl = ParamSet->debugValue_Rx.C.Debug_value5 * 0.001;     //0~1024 0~1.024 精度0.001

        Motor_DebugInOut.DebugIn.Kpi_SpdLoop_Ena = 0;
        FOC_mHandle.Parameter.CtrlKpKi_SCFW_SetFlag = TRUE;
     }
    
     if(Motor_DebugInOut.DebugIn.Kpi_CurLoop_Ena)//电流环kp和ki
     {
        FOC_mHandle.Parameter.idkp_cl = (float32)ParamSet->kpki_CC.B.Kp_id * 0.0001;   //0~16384 0~1.6384   精度0.0001   原始KP-0.0644   可以精确到第二个4那一位
        FOC_mHandle.Parameter.idki_cl = (float32)ParamSet->kpki_CC.B.Ki_id * 0.000001; //0~16384 0~0.016384 精度0.000001 原始KI-0.000195 可以精确到5那一位
        FOC_mHandle.Parameter.iqkp_cl = (float32)ParamSet->kpki_CC.B.Kp_iq * 0.0001;   //0~16384 0~1.6384   精度0.0001   原始KP-0.0644   可以精确到第二个4那一位
        FOC_mHandle.Parameter.iqki_cl = (float32)ParamSet->kpki_CC.B.Ki_iq * 0.000001; //0~16384 0~0.016384 精度0.000001 原始KI-0.000077 可以精确到第二个7那一位

        Motor_DebugInOut.DebugIn.Kpi_CurLoop_Ena = 0;
        FOC_mHandle.Parameter.CtrlKpKi_CC_SetFlag = TRUE;
     }
    
     if(Motor_DebugInOut.DebugIn.CurrentFltThres_Ena)//欠压过压过流
     {
        FOC_mHandle.Parameter.underVoltageValue = (uint16)(ParamSet->overCurrVolt_Value.B.underVoltage);
        FOC_mHandle.Parameter.overVoltageValue  = (uint16)(ParamSet->overCurrVolt_Value.B.overVoltage );
        FOC_mHandle.Parameter.overCurrentValue  = (uint16)(ParamSet->overCurrVolt_Value.B.overCurrent );

        Motor_DebugInOut.DebugIn.CurrentFltThres_Ena = 0;
        FOC_mHandle.Parameter.CtrlOverCurrVoltValue_SetFlag = TRUE;
     }

     if(Motor_DebugInOut.DebugIn.MotorPara_Ena)//电机参数
     {
        FOC_mHandle.Parameter.Ld       = (float32)ParamSet->motor_Param.B.Ld  * 0.00001; //0~1024 0~0.01024  精度0.00001即10uH 上位机除以10下发最后1位舍掉
        FOC_mHandle.Parameter.Lq       = (float32)ParamSet->motor_Param.B.Lq  * 0.00001; //0~1024 0~0.01024  精度0.00001即10uH 上位机除以10下发最后1位舍掉
        FOC_mHandle.Parameter.Phi      = (float32)ParamSet->motor_Param.B.Phi * 0.001;   //精度0.01  上位机放大1000倍下发
        FOC_mHandle.Parameter.Rs       = (float32)ParamSet->motor_Param.B.Rs  * 0.0001;  //精度0.1mΩ 上位机放大10倍下发
        FOC_mHandle.Parameter.PwmFreq  = (float32)ParamSet->motor_Param.B.PwmFreq ;      //0~65535   精度1HZ
        FreqIn = FOC_mHandle.Parameter.PwmFreq;

        Motor_DebugInOut.DebugIn.MotorPara_Ena = 0;
        FOC_mHandle.Parameter.CtrlMotorParam_SetFlag = TRUE;
     }
    
     if(Motor_DebugInOut.DebugIn.HJ5th_Ena)//谐波注入参数
     {
        FOC_mHandle.Parameter.HJ_Para.HJ_5th_Ena  = ParamSet->HarmInJect_SetValue.B.Set_Us_5th_Ena;
        FOC_mHandle.Parameter.HJ_Para.Us_5th      = ParamSet->HarmInJect_SetValue.B.Set_Us_5th;
        FOC_mHandle.Parameter.HJ_Para.UsTheta_5th = ParamSet->HarmInJect_SetValue.B.Set_UsTheta_5th;

        Motor_DebugInOut.DebugIn.HJ5th_Ena = 0;
        FOC_mHandle.Parameter.Ctrl5th_HarInj_SetFlag = TRUE;
     }

     if(Motor_DebugInOut.DebugIn.HJ7th_Ena)//谐波注入参数
     {
        //HJ参数传入---
        FOC_mHandle.Parameter.HJ_Para.HJ_7th_Ena  = ParamSet->HarmInJect_SetValue.B.Set_Us_7th_Ena;
        FOC_mHandle.Parameter.HJ_Para.Us_7th = ParamSet->HarmInJect_SetValue.B.Set_Us_7th;
        FOC_mHandle.Parameter.HJ_Para.UsTheta_7th = ParamSet->HarmInJect_SetValue.B.Set_UsTheta_7th;

        Motor_DebugInOut.DebugIn.HJ7th_Ena = 0;
        FOC_mHandle.Parameter.Ctrl7th_HarInj_SetFlag = TRUE;
     }

     if (Motor_DebugInOut.DebugIn.DebugMuxData_Ena == 1)
     {
         FOC_mHandle.controlValues.timeThetaDelayCal = (float32)((sint16)ParamSet->DebugMuxData.B.DebugMuxData1);

         Motor_DebugInOut.DebugIn.DebugMuxData_Ena = 0;
     }
    //主动防抖参数输入---
//    FOC_mHandle.Parameter.Antishock_Para.Manual_SetEna = ParamSet->AntiShock_Value.B.Manual_Ena;
//    FOC_mHandle.Parameter.Antishock_Para.HPF_SetEna = ParamSet->AntiShock_Value.B.HPF_Ena;
//    FOC_mHandle.Parameter.Antishock_Para.KalMan_SetEna = ParamSet->AntiShock_Value.B.KalMan_Ena;
//    FOC_mHandle.Parameter.Antishock_Para.Filter_Method = ParamSet->AntiShock_Value.B.Filter_Method;
//    FOC_mHandle.Parameter.Antishock_Para.GainLmt_Set = ParamSet->AntiShock_Value.B.GainLmt_Set;
//    FOC_mHandle.Parameter.Antishock_Para.TrqLmt_Set = ParamSet->AntiShock_Value.B.TrqLmt_Set;
//    FOC_mHandle.Parameter.Antishock_Para.Fs_Set = ParamSet->AntiShock_Value.B.Fs_Set;
//    FOC_mHandle.Parameter.Antishock_Para.R_Set = ParamSet->AntiShock_Value.B.R_Set;
    //增加零点钳位电压
//    FOC_mHandle.Parameter.uszerocom = ParamSet->debugValue_Rx.C.Debug_value2 * 0.01; //0~1024 0~10.24v
//    change_flag = 1;
    // SchM_Exit_MotorCtrl_EXCLUSIVE_AREA_00();
    SchM_enableIRQs();
}

/*********************************************************************************************************//**
 * @brief   Function used to update FOC command.
 * @details New command is updated by using the critical section to avoid possible data incoherence in
 *          main FOC ISR.
 *************************************************************************************************************
 * @param  [in]            newCmd - new FOC command
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-21
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_setCommand, ".TI.ramfunc");
void FOC_setCommand(FOC_driveCmd_S newCmd)
{
//    SchM_Enter_MotorCtrl_EXCLUSIVE_AREA_00();
    SchM_disableIRQs();
    FOC_mHandle.command = newCmd;
//    SchM_Exit_MotorCtrl_EXCLUSIVE_AREA_00();
    SchM_enableIRQs();
}

/*********************************************************************************************************//**
 * @brief Function used to request currents calibration.
 *************************************************************************************************************
 * @param  [in]            variable - variable to calibrate, see ::FOC_calibrate_E
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-23
 ************************************************************************************************************/
void FOC_calibrate(FOC_calibrate_E variable)
{
//    if(variable == FOC_calibrate_CURRENTS)
//    {
//  //      FOC_mHandle.currentsCalibrate_Request = TRUE;
//    }
//    else if(variable == FOC_calibrate_ANGLE)
//    {
//        FOC_mHandle.angleCalib_request = TRUE;
//    }
//    else
//    {
//        // Should not occur
//    }
}

/*********************************************************************************************************//**
 * @brief Function used to request currents calibration.
 *************************************************************************************************************
 * @param  [in]            variable - variable to calibrate, see ::FOC_calibrate_E
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-23
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_current_calibrate, ".TI.ramfunc");
void FOC_current_calibrate(void)
{
    // 关管且低转数状态下，延时后持续进行电流offset计算
    if((FOC_mHandle.speedEstimate < CFG_currentcalibration_SPEED)&&\
       (FOC_mHandle.speedEstimate > -CFG_currentcalibration_SPEED))
    {
        //延时1ms，避免电流上电毛刺及关管时刻电流
        if(calibration_delay_counts >= 10)
        {
            calibration_delay_counts = 10;
            FOC_mHandle.currentsCalibrate_finished = HCM_doCalibration();
        }
        else
        {
            calibration_delay_counts ++;
        }
    }
    else
    {

    }
}

/*********************************************************************************************************//**
 * @brief Function used to check if currents calibration is finished.
 *************************************************************************************************************
 * @param  [in]    variable - variable to calibrate, see ::FOC_calibrate_E
 * @return         TRUE if finished, FALSE if still active.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-23
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_calibration_check, ".TI.ramfunc");
boolean FOC_calibration_check(FOC_calibrate_E variable)
{
    boolean finished = FALSE;

    if(variable == FOC_calibrate_CURRENTS)
    {
        finished = (FOC_mHandle.currentsCalibrate_finished == TRUE) ? TRUE : FALSE;
    }
    else if(variable == FOC_calibrate_ANGLE)
    {
        finished = (FOC_mHandle.angleCalibrate_finished == TRUE) ? TRUE : FALSE;
    }
    else
    {
        // Should not occur
    }

    return finished;
}

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DEFINITION                                             *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief Function used to handle hardware fault.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2017-04-02
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_get_hardwareDetect_Errors, ".TI.ramfunc");
FOC_hdwareDetect_err_U FOC_get_hardwareDetect_Errors(void)
{
    //硬件故障,驱动芯片故障、欠压，硬件过流、过压、开盖、互锁
    uint8 FAULT_H, FAULT_L,UVLO_H, UVLO_L, Hd_OC_U, Hd_OC_V,Hd_OC_W ,Hd_OV,Open_Case,Hv_Lock;

    FaultDiag_GetState_FAULT_H(&FAULT_H);
    FaultDiag_GetState_FAULT_L(&FAULT_L);
    FaultDiag_GetState_UVLO_H(&UVLO_H);
    FaultDiag_GetState_UVLO_L(&UVLO_L);
    FaultDiag_GetFault_OC_Uphase(&Hd_OC_U);
    FaultDiag_GetFault_OC_Vphase(&Hd_OC_V);
    FaultDiag_GetFault_OC_Wphase(&Hd_OC_W);
    FaultDiag_GetFault_OV(&Hd_OV);

    //开关管错误信号
    FOC_hardwareDetect_errors.B.Fault_H_m = FAULT_H;
    FOC_hardwareDetect_errors.B.Fault_L_m = FAULT_L;
    //开关管欠压信号
    FOC_hardwareDetect_errors.B.UVLO_H_m = UVLO_H;
    FOC_hardwareDetect_errors.B.UVLO_L_m = UVLO_L;
    //过流过压信号
    FOC_hardwareDetect_errors.B.Hd_OC_U_m = Hd_OC_U;
    FOC_hardwareDetect_errors.B.Hd_OC_V_m = Hd_OC_V;
    FOC_hardwareDetect_errors.B.Hd_OC_W_m = Hd_OC_W;
    FOC_hardwareDetect_errors.B.HardwareOV = Hd_OV;
    FOC_hardwareDetect_errors.B.OpenCase = 0; 
    FOC_hardwareDetect_errors.B.HvLock = 0; 
    FOC_hardwareDetect_errors.B.ModuleFault = FAULT_H || FAULT_L || \
                                                UVLO_H || UVLO_L;

    return FOC_hardwareDetect_errors;
}

/*********************************************************************************************************//**
 * @brief Function used to clear all foc error.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2017-04-02
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_clearError, ".TI.ramfunc");
void FOC_clearError(void)
{
    FOC_mErrors.R = 0;
    MDL_CURR_errs.R = 0;                //清掉软件过流故障源
    FOC_hardwareDetect_errors.R = 0; //清掉硬件过流过压驱动故障源
    HCM_calibration_clearError();       //清掉零飘故障源
    //OverSpeed_error = FALSE;          //清掉超速故障
}

/*********************************************************************************************************//**
 * @brief Function foc mainfunction.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2017-04-02
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_subHandle, ".TI.ramfunc");
void FOC_subHandle(void)
{
    uint8 modeTemmp = FOC_driveMode_DISABLED;

    modeTemmp = FOC_mHandle.command.mode;
    // Check if RTD chip reported error
    if(G_FaultReg != 0)
    {
        BSP_RES_AD2S1210_decideFaultState();
    }
    FOC_UdUqOut_Filt();
//    PI_currentPar_set(modeTemmp);
    FOC_get_hardwareDetect_Errors();
    FOC_updateFeedback();
}

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DEFINITION                                             *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief Function used to handle angle information from the main FOC handler.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2017-04-02
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_handleAngle, ".TI.ramfunc");
static void FOC_handleAngle(void)
{
//    uint16       resFault = FALSE;
    uint16             angle;
    BSP_RES_AD2S1210_err_E errRes;
    //int32_t                anglevar;
    //static boolean        getResolverflag = FALSE;

    //标定模式下，才能进行角度补偿
    uint32 angle_offset = FOC_mHandle.Parameter.angleOffset;

    //后续需分开标定
    //angle_offset = Get_Angle_OffsetOut();

    // // Check if RTD chip reported error
    // if(G_FaultReg != 0)
    // {
    //     BSP_RES_AD2S1210_decideFaultState();
    // }

    //得到角度值
    angle = BSP_RES_AD2S1210_getAngle(&BSP_RES_AD2S1210_device, &errRes);

    //粗标零位
    if(FOC_mHandle.command.angleAlign == TRUE)
    {
        //旋变零位标定模式下，旋变零位补偿角度清零；
        angle_offset = 0;

        #ifdef AUTO_ZERO_POINT_CAL_SPD_LOOP
        //粗略辨识后加入到算法中
        if(roughEstimateFinishFlag == 1)
        {
            angle_offset = angleOffsetRoughEstimate;//2089 angleOffsetRoughEstimate
        }
        else
        {;}
        #endif

    }
    else
    {
        //非旋变零位标定模式，正常赋值
        angle_offset = FOC_mHandle.Parameter.angleOffset;

//          if(FOC_mHandle.angleCalibrate_finished == TRUE)
//          {
//              angle_offset = angleOffsetBuffer;
//          }
//          else
//          {}
    }

    angle = (angle - angle_offset) & 0x0FFFu;
    FOC_mHandle.controlValues.th_m = angle;
//    FOC_mHandle.controlValues.th_m_ref = angle;

    if(AD2S1210_faultReg_U.resErr != 0)
    {
        FOC_mErrors.B.resolverHwFault = TRUE;
    }
}

/*********************************************************************************************************//**
 * @brief Function used to handle current phase values information. Called from the main FOC handler.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2017-04-02
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_handleCurrents, ".TI.ramfunc");
static void FOC_handleCurrents(void)
{
    ERR_E  errLocal;
    float32 currents[CFG_PHASE_COUNT];

    if(FOC_mHandle.currentsStored != FALSE)
    {
        // 电流赋值
        HCM_getAmpereValues(currents, &errLocal);

        if(errLocal == ERR_OK)
        {
            FOC_mHandle.controlValues.is_meas_a = currents[CFG_PHASE_A];
            FOC_mHandle.controlValues.is_meas_b = currents[CFG_PHASE_B];
            FOC_mHandle.controlValues.is_meas_c = currents[CFG_PHASE_C];

            //电流过流和漏电流检测
            MDL_CURR_MON_checkPhaseCurrents(&FOC_mHandle, &errLocal);

            //FOC_mErrors.B.currentLeakage    = MDL_CURR_errs.B.currentLeakage_mon;
            FOC_mErrors.B.phaseOvercurrentA = MDL_CURR_errs.B.phaseOvercurrentA_mon;
            FOC_mErrors.B.phaseOvercurrentB = MDL_CURR_errs.B.phaseOvercurrentB_mon;
            FOC_mErrors.B.phaseOvercurrentC = MDL_CURR_errs.B.phaseOvercurrentC_mon;

            if ((FOC_mErrors.B.phaseOvercurrentA != 0)||    \
                (FOC_mErrors.B.phaseOvercurrentB != 0)||    \
                (FOC_mErrors.B.phaseOvercurrentC != 0))
            {
                FOC_mHandle.command.enable = FALSE;
//                FOC_stop();
                GATE_DRIVE_disable();
                GATE_DRIVE_pwmOff();
            }
            else
            {
                ;
            }
        }
        else
        {
            FOC_mErrors.B.currentFresh = TRUE;
        }
    }
    else
    {
        FOC_mErrors.B.currentTiming = TRUE;
    }
}

/*********************************************************************************************************//**
 * @brief 电压处理  电压值、采样更新标志位、过压、欠压故障
 *************************************************************************************************************
 * @return 无返回值
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2020-05-22
 ************************************************************************************************************/
//extern uint16 getdcvolt;
#pragma CODE_SECTION(FOC_handleDCVoltage, ".TI.ramfunc");
static void FOC_handleDCVoltage(void)
{
    ERR_E     errLocal;
    float32    dcvoltage = 0.0f;
    float32    lowdcvoltage = 0.0f;
    float32 over_dcvoltageThreshold  = (float32)FOC_mHandle.Parameter.overVoltageValue ;
    float32 under_dcvoltageThreshold = (float32)FOC_mHandle.Parameter.underVoltageValue ;
    static uint8 overVoltage_counter = 0;
    static uint8 underVoltage_counter = 0;

    //得到电压
    Get_DCVoltage(&dcvoltage, &errLocal);

    if(errLocal == ERR_OK)  
    {
        //用于查表
        lowdcvoltage = MDL_LOWPASS_FLT_Update(dcvoltage, &v_lowdc_flt);
        FOC_mHandle.controlValues.v_lowdc = lowdcvoltage;

        //用于计算FOC及弱磁，
        dcvoltage = MDL_LOWPASS_FLT_Update(dcvoltage, &v_dc_flt);
        FOC_mHandle.controlValues.v_dc = dcvoltage;
        //调试
        //FOC_mHandle.controlValues.v_dc = 380;
        //过压欠压故障保护处理
        //MDL_ERRCTRL_singleHandle(&OverVoltage,lowdcvoltage);
        //判断过压故障
        if(dcvoltage > over_dcvoltageThreshold)
        {
            //软件延时3个FOC周期
            if(overVoltage_counter >= OVER_CURRVOLT_DELAY)
            {
                FOC_mErrors.B.dcOvervoltage = TRUE;
            }
            else
            {
                overVoltage_counter++;
            }
        }
        else
        {
            //一直不过压或者过压不到3个周期则计数清零，保证连续3次过压才报软件过压故障
            overVoltage_counter = 0;
        }

        //调试过压控制
        //MDL_ERRCTRL_singleHandle(&OverVoltage,dcvoltage);

        //判断欠压故障
        if((dcvoltage < under_dcvoltageThreshold) && (MDL_ISM_getState() == MDL_ISM_state_RUN))
        {
            //软件延时3个FOC周期
            if (underVoltage_counter >= OVER_CURRVOLT_DELAY)
            {
                //调试
                FOC_mErrors.B.dcUndervoltage = TRUE;
            }
            else
            {
                underVoltage_counter++;
            }
        }
        else
        {
            //一直不过压或者过压不到3个周期则计数清零，保证连续3次过压才报软件欠压故障
            underVoltage_counter = 0;
        }

        //电压过压立即关波  FOC_mErrors有18个故障0x3FFFF
        if((FOC_mErrors.B.dcOvervoltage != 0)||     \
            (FOC_mErrors.B.dcUndervoltage != 0))
        {
            FOC_mHandle.command.enable = FALSE;
            GATE_DRIVE_disable();
            GATE_DRIVE_pwmOff();
        }
        else
        {
            ;
        }

    }
    else
    {
        FOC_mErrors.B.voltageFresh = TRUE;
    }

}
/*********************************************************************************************************//**
 * @brief Function used to update the new speed value. Called from the main FOC handler.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2017-04-02
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_handleSpeed, ".TI.ramfunc");
static void FOC_handleSpeed(void)
{
//    static uint8 spddlaycnt = 0;
    float32 speedEstimate = 0.0f;
    static uint16 spdErrCnt = 0;

    //标定零位无需计算转速
//  if(FOC_mHandle.command.angleAlign == FALSE)
//  {
    //抑制整车上电出现转速突变
//    if(spddlaycnt >=50)
//    {
        //实时转速，未滤波
        speedEstimate     = MSE_thetaUpdate((float32) FOC_mHandle.controlValues.th_m) /
                                            ((float32) CFG_RESOLVER_POLE_PAIRS);   //rad/s
//        spddlaycnt = 53;
        FOC_mHandle.speedRealTimeRpm = speedEstimate*RPS_TO_RPM;
        //增加快慢转速滤波
        //快转速滤波 10ms
        FOC_mHandle.speedEstimate = MSE_lpUpdate(speedEstimate,&lp);
        //慢转速滤波 330ms
        FOC_mHandle.speedLowLpEstimate = MSE_lpUpdate(speedEstimate,&lp_lowspd);
        //慢转速滤波 100ms
        FOC_mHandle.speedMidLowLpEstimate = MSE_lpUpdate(speedEstimate,&lp_midslowspd);

//    }
//    else
//    {
//        spddlaycnt++;
//        FOC_mHandle.speedEstimate = 0.0f;
//        FOC_mHandle.speedLowLpEstimate = 0.0f;
//        FOC_mHandle.speedMidLowLpEstimate = 0.0f;
//    }
//  }
//  else
//  {
//      ;
//  }

    //机械角速度
    FOC_mHandle.controlValues.w_m  =  FOC_mHandle.speedEstimate ;           //rad/s
    FOC_mHandle.controlValues.w_m_slow = FOC_mHandle.speedLowLpEstimate;
    FOC_mHandle.controlValues.spd_slow = FOC_mHandle.speedLowLpEstimate*RPS_TO_RPM;
    //超速处理
    if((FOC_mHandle.speedEstimate > CFG_MOTOR_SPEED_LIMIT) || (FOC_mHandle.speedEstimate < -CFG_MOTOR_SPEED_LIMIT))
    {
        //OverSpeed_error = TRUE;
        if(spdErrCnt >= 5000)
        {
            spdErrCnt = 5000;
            FOC_mErrors.B.overSpeed = TRUE;
        }
        else
        {
            spdErrCnt++;
        }
        
    }
    else
    {
        spdErrCnt = 0;
        //已由故障处理机制处理，200ms延时，若在延时时间之内故障消失，则认为无故障，可避免旋变角度采样毛刺
        //OverSpeed_error = FALSE;
        //FOC_mErrors.B.overSpeed = FALSE;
    }
}

/*********************************************************************************************************//**
 * @brief Function used to handle throttle value. Called from the main FOC handler.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2017-04-02
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_handleThrottle, ".TI.ramfunc");
static void FOC_handleThrottle(void)
{
    /* --------------------- *
     *        DISABLED       *
     * --------------------- */
    if(FOC_mHandle.command.mode == (uint8) FOC_driveMode_DISABLED)
    {
        // Set torque reference to zero
        FOC_mHandle.controlValues.is_ref_q = 0.0f;
        FOC_mHandle.controlValues.is_ref_d = 0.0f;
    }
    /* --------------------- *
     *      TORQUE MODE      *
     * --------------------- */
    // Calculate throttle value using command message torque reference
    else if(FOC_mHandle.command.mode == (uint8) FOC_driveMode_TORQUE)
    {
        float32 iq_in;
        float32 id_in;
        float32 current_step = 1.0f;//100.0f;
        iq_in = FOC_mHandle.command.iq;
        id_in = FOC_mHandle.command.id;
        
        // FOC_mHandle.controlValues.is_ref_q = FOC_mHandle.command.iq;
        // FOC_mHandle.controlValues.is_ref_d = FOC_mHandle.command.id;
        FOC_mHandle.controlValues.is_ref_q = MDL_ISM_ramp_float(iq_in,FOC_mHandle.controlValues.is_ref_q,current_step,-CFG_is_Max,CFG_is_Max);
        FOC_mHandle.controlValues.is_ref_d = MDL_ISM_ramp_float(id_in,FOC_mHandle.controlValues.is_ref_d,current_step,-CFG_is_Max,CFG_is_Max);
    }
    /* --------------------- *
     *     CURRENT MODE      *
     * --------------------- */
    else if(FOC_mHandle.command.mode == (uint8) FOC_driveMode_CURRENT)
    {
        FOC_mHandle.controlValues.is_ref_q = FOC_mHandle.command.iq;
        FOC_mHandle.controlValues.is_ref_d = FOC_mHandle.command.id;

        FOC_mHandle.controlValues.is_refSum = FOC_mHandle.command.is;
        FOC_mHandle.controlValues.thetaCmd = FOC_mHandle.command.thetaCmd;

        //TODO:增加弱磁模式
        FOC_mHandle.controlValues.fieldWeaken_mode = FOC_mHandle.command.fieldWeakenMode;

        #ifdef AUTO_ZERO_POINT_CAL
        if(FOC_mHandle.command.angleAlign == TRUE)
        {
            MDL_ANGLE_CAL_outPutCtrl_S * autoCalAngleOutPut;
            //自动标定零位
            autoCalAngleOutPut = MDL_ANGLE_CAL_offsetDet();

            FOC_mHandle.controlValues.is_ref_d = autoCalAngleOutPut->is_ref_d;
            FOC_mHandle.controlValues.is_ref_q = autoCalAngleOutPut->is_ref_q;

            FOC_mHandle.command.th_m_autoCalZero = autoCalAngleOutPut->th_m;
            FOC_mHandle.command.w_m_autoCalZero = autoCalAngleOutPut->w_m;

            FOC_mHandle.controlValues.th_m = FOC_mHandle.command.th_m_autoCalZero;
            FOC_mHandle.controlValues.w_m = FOC_mHandle.command.w_m_autoCalZero;

            FOC_mHandle.angleCalibrate_finished = autoCalAngleOutPut->calibrateFinish;
        }
        else
        {
            ;
        }

        //脱档标零位，此时指令全部归零
        if(FOC_mHandle.angleCalibrate_finished == TRUE)
        {
            FOC_mHandle.controlValues.w_m = 0;
            FOC_mHandle.controlValues.is_ref_d = 0;
            FOC_mHandle.controlValues.is_ref_q = 0;
        }
        else
        {;}

        #endif

        #ifdef AUTO_ZERO_POINT_CAL_SPD_LOOP
        if(FOC_mHandle.command.angleAlign == TRUE)
        {
            //粗略估算出零位之后，不需要对角度值进行处理
            if(spdLoopEstimateStartFlag == 0)
            {
                FOC_mHandle.controlValues.th_m = FOC_mHandle.command.th_m_autoCalZero;
                FOC_mHandle.controlValues.w_m = FOC_mHandle.command.w_m_autoCalZero;
            }
            else
            {;}

        }
        else
        {
            if(FOC_mHandle.command.enterEstimateFlag == TRUE)
            {
                FOC_mHandle.controlValues.is_ref_q = 0.0f;
                FOC_mHandle.controlValues.is_ref_d = 0.0f;
                FOC_mHandle.controlValues.w_m = 0.0f;
            }
            else
            {;}
        }

        //脱档标零位，此时指令全部归零
        if(FOC_mHandle.command.angleOffsetFlag == TRUE)
        {
            FOC_mHandle.controlValues.w_m = 0;
            FOC_mHandle.controlValues.is_ref_d = 0;
            FOC_mHandle.controlValues.is_ref_q = 0;
        }
        else
        {;}

        #endif

        #ifdef AUTO_MOTOR_PARAMETER_CAL
        //进行控制变量赋值

        #endif

        #ifdef ENABLE_OPEN_LOOP
        //进行控制变量赋值
        if(temp_ctrl.mode == 0)
        {
            FOC_mHandle.controlValues.is_ref_q = temp_ctrl.iq_req;
            FOC_mHandle.controlValues.is_ref_d = temp_ctrl.id_req;
        }
        else
        {
            FOC_mHandle.controlValues.is_ref_q = temp_ctrl.uq_req;
            FOC_mHandle.controlValues.is_ref_d = temp_ctrl.ud_req;
        }

        FOC_mHandle.controlValues.th_m = temp_ctrl.thm_req;
        FOC_mHandle.controlValues.w_m = 0.0f;

        #endif

    }
    /* --------------------- *
     *      SPEED MODE       *
     * --------------------- */
    else if(FOC_mHandle.command.mode == (uint8) FOC_driveMode_SPEED)
    {
        // Not supported
        FOC_mHandle.controlValues.speed_ref = FOC_mHandle.command.speed;
        FOC_mHandle.controlValues.is_ref_q  = FOC_mHandle.command.iq;
        FOC_mHandle.controlValues.is_ref_d  = FOC_mHandle.command.id;
    }
    else if(FOC_mHandle.command.mode == (uint8) FOC_driveMode_AGING)
    {
        FOC_mHandle.controlValues.is_ref_q = FOC_mHandle.command.iq;
        FOC_mHandle.controlValues.is_ref_d = FOC_mHandle.command.id;
    }
    else
    {
        // Should not occur
    }

}

/*********************************************************************************************************//**
 * @brief   Function to run foc.
 * @details
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-23
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_algorithm, ".TI.ramfunc");
static void FOC_algorithm(void)
{
    //更新控制台参数
    FOC_updateControlParam();
    //更新标定参数
    PI_getCtrlParam(&FOC_mHandle.Parameter,&FOC_mHandle.controlValues);
    //控制算法
    CTRL_main(&FOC_mHandle.controlValues);
}

/*********************************************************************************************************//**
 * @brief   Function to update controlle param.
 * @details
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-23
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_updateControlParam, ".TI.ramfunc");
static void FOC_updateControlParam(void)
{
    //控制台参数
    FOC_mHandle.controlValues.ctrl_mode = FOC_mHandle.command.mode;

    // if((FOC_mHandle.Parameter.Ctrl5th_HarInj_SetFlag))
    // {
    //     FOC_mHandle.Parameter.Ctrl5th_HarInj_SetFlag = FALSE;
    //     FOC_mHandle.controlValues.HJ_Para.HJ_5th_Ena = FOC_mHandle.Parameter.HJ_Para.HJ_5th_Ena;//将谐波注入控制参数传给控制结构体
    //     FOC_mHandle.controlValues.HJ_Para.Us_5th = FOC_mHandle.Parameter.HJ_Para.Us_5th;
    //     FOC_mHandle.controlValues.HJ_Para.UsTheta_5th = FOC_mHandle.Parameter.HJ_Para.UsTheta_5th;

    // }
    // else
    // {;}

    // if((FOC_mHandle.Parameter.Ctrl7th_HarInj_SetFlag))
    // {
    //     FOC_mHandle.Parameter.Ctrl7th_HarInj_SetFlag = FALSE;
    //     FOC_mHandle.controlValues.HJ_Para.HJ_7th_Ena = FOC_mHandle.Parameter.HJ_Para.HJ_7th_Ena;//将谐波注入控制参数传给控制结构体
    //     FOC_mHandle.controlValues.HJ_Para.Us_7th = FOC_mHandle.Parameter.HJ_Para.Us_7th;
    //     FOC_mHandle.controlValues.HJ_Para.UsTheta_7th = FOC_mHandle.Parameter.HJ_Para.UsTheta_7th;

    // }
    // else
    // {;}

    //更新旋变零位粗标标志位到controlValues  标志位为1则将FOC电角度设0
    FOC_mHandle.controlValues.angleAlign_flag = FOC_mHandle.command.angleAlign;

}

/*********************************************************************************************************//**
 * @brief   Function used to handle FOC state. Called from the main FOC handler.
 * @details Handles calibration requests.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-23
 ************************************************************************************************************/

//        /* Calibrate angle. */
//        case FOC_state_CALIBRATE_ANGLE :
//
//          //if(calibrationAngleActive == FALSE)
//          //{
//              //标定角度
//              //MDL_ANGLE_CAL_offsetDet();
//
//          //}
//          //else
//          //{
//              //检验角度标定是否完成
//
//          //}
//
//            break;


/*********************************************************************************************************//**
 * @brief Function used to handle motor enable/disable. Called from the main FOC handler.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2017-04-02
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_handleMotor, ".TI.ramfunc");
static void FOC_handleMotor(void)
{
    static uint8 ShortCircuitCounter = 0;
    static float duty_cycle_out = 0.5f;//0.5f
	float duty_cycle_final = 1.0f;
	float duty_cycle_rate = 0.0015f;//0.0005f 0015f

    static boolean  shortcircuitflag = FALSE;
    static boolean set_flag = FALSE;
    static boolean resetPICtrlFlag = FALSE;
    uint8 cddSwc_swAscFlag = FALSE;
    uint8 cddSwc_swFwFlag = FALSE;
    uint8 cddSwc_hdAscFlag = FALSE;
    ERR_E errLocal = ERR_OK;
    Freq_Adjust_Param_FeedBack_S freqChangeFb;

    //得到触发故障短路、开路标志位
   FaultDiag_GetState_SoftwareASC(&cddSwc_swAscFlag);
   FaultDiag_GetState_FW(&cddSwc_swFwFlag);
   FaultDiag_GetState_HardwareASC(&cddSwc_hdAscFlag);
    /* --------------------- *
     *      ENABLE MOTOR     *
     * --------------------- */
    #if 0
    FOC_mHandle.controlValues.d1 = 0.50f;//0.97f
    FOC_mHandle.controlValues.d2 = 0.60f;//0.97f
    FOC_mHandle.controlValues.d3 = 0.70f;//0.97f

    PWM_UVW_SetDuty(FOC_mHandle.controlValues.d1,
                        FOC_mHandle.controlValues.d2,
                        FOC_mHandle.controlValues.d3);

    GATE_DRIVE_enable();
    GATE_DRIVE_pwmOn();

//    MCU_PWM_setPWMDutyIndependent();
//    PWM_UVW_SetAsc_H();
    #endif

    #if 1
    //正常开关，无故障运行
    //调试
    // if((FOC_mHandle.command.enable != FALSE) && (FOC_mErrors.R == 0u) &&    \
    //     (cddSwc_swAscFlag == FALSE) && (cddSwc_swFwFlag == FALSE) &&        \
    //     (cddSwc_hdAscFlag == FALSE))
    if((FOC_mHandle.command.enable != FALSE) && (FOC_mErrors.R == 0u) &&    \
        (FOC_hardwareDetect_errors.R == 0u))
    {
        #ifdef AUTO_MOTOR_PARAMETER_CAL
        FOC_mHandle.controlValues.d1 = FOC_mHandle.command.d1_cal;
        FOC_mHandle.controlValues.d2 = FOC_mHandle.command.d2_cal;
        FOC_mHandle.controlValues.d3 = FOC_mHandle.command.d3_cal;
        #endif

        //变载频控制
        freqChangeFb = Freq_Change();
        FOC_mHandle.FreqchangeFlag = freqChangeFb.freqchangeFlag_m;
        FOC_mHandle.controlValues.frequencyRequest = freqChangeFb.frequencyRequest_m;

//        调试
//         FOC_mHandle.controlValues.d1 = 0.5f;
//         FOC_mHandle.controlValues.d2 = 0.5f;
//         FOC_mHandle.controlValues.d3 = 0.5f;

        PWM_UVW_SetDuty(FOC_mHandle.controlValues.d1,
                            FOC_mHandle.controlValues.d2,
                            FOC_mHandle.controlValues.d3);

    //    if(set_flag == FALSE)
    //    {
    //        CDD_Gtm_UVW_SetDeadTime(CFG_PWM_DEADTIME_COUNT);
    //        set_flag = TRUE;
    //    }
    //    else
    //    {
    //        ;
    //    }

        GATE_DRIVE_pwmOn();
        GATE_DRIVE_enable();
        FOC_mHandle.motorEnabled = TRUE;
        FOC_mHandle.OpenCircuitFlag = FALSE;
        FOC_mHandle.ShortCircuitFlag = FALSE;
        calibration_delay_counts = 0;

        if(resetPICtrlFlag == FALSE)
        {
            PI_reset();
            resetPICtrlFlag = TRUE;
        }
        else
        {
            ;
        }
    }
    else  //DISABLE MOTOR
    {
        set_flag = FALSE;
        resetPICtrlFlag = FALSE;
        // if ((cddSwc_swAscFlag == FALSE) && (cddSwc_swFwFlag == FALSE) && \
        //     (cddSwc_hdAscFlag == FALSE))
        if(ShortCircuitCounter <= 3)//3
        {
            ShortCircuitCounter++;

            GATE_DRIVE_pwmOff();
            GATE_DRIVE_disable();

            // MCU_PWM_setPWMDutyIndependent();//已经关管

            // // Set safe duty cycles
            // //调试，关波的时候占空比信息不变
            // FOC_mHandle.controlValues.d1 = FOC_SAFE_PWM_DUTY_CYCLE;
            // FOC_mHandle.controlValues.d2 = FOC_SAFE_PWM_DUTY_CYCLE;
            // FOC_mHandle.controlValues.d3 = FOC_SAFE_PWM_DUTY_CYCLE;

            // PWM_UVW_SetDuty(FOC_mHandle.controlValues.d1,
            //                            FOC_mHandle.controlValues.d2,
            //                            FOC_mHandle.controlValues.d3);
        }
        else
        {
            //转速保护绝对值
            if ((FOC_mHandle.speedEstimate > CFG_SHORTCIRCUIT_SPEED) || \
                (FOC_mHandle.speedEstimate < -CFG_SHORTCIRCUIT_SPEED))
            {
                shortcircuitflag = TRUE;
            }
            else if ((FOC_mHandle.speedEstimate < CFG_OPENCIRCUIT_SPEED) && \
                (FOC_mHandle.speedEstimate > -CFG_OPENCIRCUIT_SPEED))
            {
                shortcircuitflag = FALSE;
            }
            else
            {
                ;
            }

            if (shortcircuitflag == FALSE)
            {
                // 关波  不需要ASC
//                Gtm_UVW_SetFW();
                GATE_DRIVE_disable();
                GATE_DRIVE_pwmOff();
                FOC_mHandle.OpenCircuitFlag = TRUE;
                FOC_mHandle.ShortCircuitFlag = FALSE;
            }
            else
            {

                duty_cycle_out = MDL_CTRL_ramp(duty_cycle_final, duty_cycle_out, duty_cycle_rate);

                FOC_mHandle.controlValues.d1 = duty_cycle_out;
                FOC_mHandle.controlValues.d2 = duty_cycle_out;
                FOC_mHandle.controlValues.d3 = duty_cycle_out;

                //上桥驱动有故障,下桥驱动没有故障
                if (((FOC_hardwareDetect_errors.B.Fault_H_m == 1u) || (FOC_hardwareDetect_errors.B.UVLO_H_m == 1u)) && \
                    (FOC_hardwareDetect_errors.B.Fault_L_m == 0u) && (FOC_hardwareDetect_errors.B.UVLO_L_m == 0u))
                {
                    MCU_PWM_setPWMDutyIndependent();
                    PWM_UVW_SetAsc_L();

                    PWM_UVW_SetDuty(FOC_mHandle.controlValues.d1,
                                       FOC_mHandle.controlValues.d2,
                                       FOC_mHandle.controlValues.d3);


                    GATE_DRIVE_enable();
                    FOC_mHandle.OpenCircuitFlag = FALSE;
                    FOC_mHandle.ShortCircuitFlag = TRUE;
                }
                else if ((FOC_hardwareDetect_errors.B.Fault_H_m == 0u) && (FOC_hardwareDetect_errors.B.UVLO_H_m == 0u) && \
                        ((FOC_hardwareDetect_errors.B.Fault_L_m == 1u) || (FOC_hardwareDetect_errors.B.UVLO_L_m == 1u)))
                {
                    MCU_PWM_setPWMDutyIndependent();
                    PWM_UVW_SetAsc_H();

                    PWM_UVW_SetDuty(FOC_mHandle.controlValues.d1,
                                       FOC_mHandle.controlValues.d2,
                                       FOC_mHandle.controlValues.d3);


                    GATE_DRIVE_enable();
                    FOC_mHandle.OpenCircuitFlag = FALSE;
                    FOC_mHandle.ShortCircuitFlag = TRUE;
                }
                else
                {
                    GATE_DRIVE_disable();
                    GATE_DRIVE_pwmOff();
                    FOC_mHandle.OpenCircuitFlag = TRUE;
                    FOC_mHandle.ShortCircuitFlag = FALSE;
                }  
            }
        }
        // else
        // {
        //     if (cddSwc_swFwFlag == TRUE)
        //     {
        //         FOC_mHandle.OpenCircuitFlag = TRUE;
        //         shortcircuitflag = FALSE;
        //     }
        //     else if ((cddSwc_swAscFlag == TRUE) || (cddSwc_hdAscFlag == TRUE))
        //     {
        //         FOC_mHandle.ShortCircuitFlag = TRUE;
        //         shortcircuitflag = TRUE;
        //     }
        //     else
        //     {
        //         ;
        //     }
        // }

        // Reset control algorithm data
        if(resetPICtrlFlag == FALSE)
        {
            PI_reset();
            resetPICtrlFlag = TRUE;
        }
        else
        {
            ;
        }

        FOC_mHandle.motorEnabled = FALSE;
        //只有在开路进行电流offset计算
        if(shortcircuitflag == FALSE)
        {
            FOC_current_calibrate();
        }
        else
        {
            ;
        }
        if(FOC_mErrors.R != 0u)
        {
            //登记故障
            MDL_appDevErrIn(AppErr_FOC, ERR_FAIL);
        }

    }
    #endif
}

/*********************************************************************************************************//**
 * @brief Function used to update system feedback data.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2018-08-23
 ************************************************************************************************************/
extern uint16 angleOffsetBuffer;
#pragma CODE_SECTION(FOC_updateFeedback, ".TI.ramfunc");
static void FOC_updateFeedback(void)
{
    FOC_mFeedback.enabled   = FOC_mHandle.motorEnabled;
    FOC_mFeedback.mode      = FOC_mHandle.command.mode;
    FOC_mFeedback.speed     = FOC_mHandle.speedEstimate;  
    FOC_mFeedback.midSlowSpeed = FOC_mHandle.speedMidLowLpEstimate;
    FOC_mFeedback.speedToVCU= FOC_mHandle.speedLowLpEstimate;
    FOC_mFeedback.speedToVCURpm= FOC_mHandle.speedLowLpEstimate*RPS_TO_RPM;
    FOC_mFeedback.direction = (FOC_mFeedback.speedToVCURpm>=0.0f) ? 0 : 1;                      //反馈实时转速方向 0 正转，1 负转
    FOC_mFeedback.angle     = (float32) (FOC_mHandle.controlValues.th_m)* ANGLE_IN_DEGREES;     //旋变实际角度，单位°
    FOC_mFeedback.thm       = FOC_mHandle.controlValues.th_m_ref;
    // 更新扭矩
    FOC_mFeedback.posTorqueLimit = FOC_mHandle.posTorqueLimit;
    FOC_mFeedback.negTorqueLimit = FOC_mHandle.negTorqueLimit;
    FOC_mFeedback.torqueRef = FOC_mHandle.command.torque;
    FOC_mFeedback.torqueDirect = FOC_mHandle.command.torqueDirectCmd;
    // 更新电流
    FOC_mFeedback.idRef  = FOC_mHandle.controlValues.is_ref_d_observe;
    FOC_mFeedback.iqRef  = FOC_mHandle.controlValues.is_ref_q_observe;
    FOC_mFeedback.idMeas = FOC_mHandle.controlValues.is_meas_d_flt;//FOC_mHandle.controlValues.is_meas_d;
    FOC_mFeedback.iqMeas = FOC_mHandle.controlValues.is_meas_q_flt;//FOC_mHandle.controlValues.is_meas_q;
    //观测d轴弱磁电流
    FOC_mFeedback.fieldWeakening_id = FOC_mHandle.controlValues.field_weakening_id;
    FOC_mFeedback.modulationRatio   = (FOC_mHandle.controlValues.modul_ratio_observ)*0.1f;//modul_ratio_observ
    //TODO:增加反馈弱磁模式
    FOC_mFeedback.fieldWeakenMode = FOC_mHandle.controlValues.fieldWeaken_mode;

    // 更新相电流
    FOC_mFeedback.iA  = FOC_mHandle.controlValues.is_meas_a;
    FOC_mFeedback.iB  = FOC_mHandle.controlValues.is_meas_b;
    FOC_mFeedback.iC  = FOC_mHandle.controlValues.is_meas_c;
    FOC_mFeedback.iMax = getMaxOfThree_fp32(FOC_mFeedback.iA, FOC_mFeedback.iB, FOC_mFeedback.iC);
    FOC_mFeedback.iDc = FOC_mHandle.controlValues.i_dc;

    FOC_mFeedback.vDc = FOC_mHandle.controlValues.v_dc;
    FOC_mFeedback.slowvDc = FOC_mHandle.controlValues.v_lowdc;
    FOC_mFeedback.dutycycleA = FOC_mHandle.controlValues.d1;
    FOC_mFeedback.dutycycleB = FOC_mHandle.controlValues.d2;
    FOC_mFeedback.dutycycleC = FOC_mHandle.controlValues.d3;
    FOC_mFeedback.udPI  = FOC_mHandle.controlValues.ud_pi;                                      //PI输出电压
    FOC_mFeedback.uqPI  = FOC_mHandle.controlValues.uq_pi;
    FOC_mFeedback.udFF = FOC_mHandle.controlValues.ud_ff;                                       //前馈电压
    FOC_mFeedback.uqFF = FOC_mHandle.controlValues.uq_ff;
    FOC_mFeedback.udRef = FOC_mHandle.controlValues.ud_ref_observe;                             //给定电压
    FOC_mFeedback.uqRef = FOC_mHandle.controlValues.uq_ref_observe;
    // FOC_mFeedback.udRef = FOC_mHandle.controlValues.ud_ref_observe*10;                       //给定电压
    //FOC_mFeedback.uqRef = FOC_mHandle.controlValues.uq_ref_observe*10;
    FOC_mFeedback.deathComVoltAlpha = FOC_mHandle.controlValues.uaphacom;
    FOC_mFeedback.deathComVoltBeta = FOC_mHandle.controlValues.ubetacom;
    FOC_mFeedback.deathsector = FOC_mHandle.controlValues.deathsector;
    FOC_mFeedback.svmsector = FOC_mHandle.controlValues.svmsector;
    FOC_mFeedback.openCircuit = FOC_mHandle.OpenCircuitFlag;
    FOC_mFeedback.shortCircuit = FOC_mHandle.ShortCircuitFlag;
    FOC_mFeedback.hardErr = FOC_hardwareDetect_errors;
    FOC_mFeedback.focErr = FOC_mErrors;

   //Add  Harmonic Injection Feedback values 
    FOC_mFeedback.Ualpha_5th_com_FB = FOC_mHandle.controlValues.HJ_Para.Ualpha_5th_com;
    FOC_mFeedback.Ubeta_5th_com_FB = FOC_mHandle.controlValues.HJ_Para.Ubeta_5th_com;
    FOC_mFeedback.Ualpha_7th_com_FB = FOC_mHandle.controlValues.HJ_Para.Ualpha_7th_com;
    FOC_mFeedback.Ubeta_7th_com_FB = FOC_mHandle.controlValues.HJ_Para.Ubeta_7th_com; 

    //过调制区
    FOC_mFeedback.overMod_sector = FOC_mHandle.controlValues.OverMdSec;
    FOC_mFeedback.overMod_sector_limVolt = FOC_mHandle.controlValues.OverMdSec_limVolt;

    if(FOC_mHandle.command.angleAlign == FALSE)
    {
        //非旋变零位标定模式下，正常发送旋变零位补偿角度
        FOC_mFeedback.angleoffset_fb = angleOffsetBuffer;
    }
    else
    {
        //旋变零位标定模式下，发送0-4095实际旋变角度，用于观测原始旋变角度
        FOC_mFeedback.angleoffset_fb = FOC_mHandle.controlValues.th_m_ref;
    }

}

/*********************************************************************************************************//**
 * @brief Function used to get the FOC feedback of the FOC handle structure.
 * @note  This function needs to be called from a critical section because FOC feedback structure is being
 *        modified every control cycle!
 *************************************************************************************************************
 * @return FOC feedback structure.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-26
 ************************************************************************************************************/
FOC_feedback_S FOC_getFeedback(void)
{
    return FOC_mFeedback;
}

/*********************************************************************************************************//**
 * @brief Function used to get the FOC Err.
 *************************************************************************************************************
 * @return FOC feedback structure.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-26
 ************************************************************************************************************/
boolean FOC_getSysErr(void)
{
   return ((FOC_mFeedback.focErr.R != 0) || (FOC_mFeedback.focErr.R != 0));
}

/*********************************************************************************************************//**
 * @brief Function used to get the FOC feedback pointer of the FOC handle structure.
 * @note  This function needs to be called from a critical section because FOC feedback structure is being
 *        modified every control cycle!
 *************************************************************************************************************
 * @return FOC feedback structure.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-26
 ************************************************************************************************************/
FOC_feedback_S* FOC_getFeedbackPointer(void)
{
    return &FOC_mFeedback;
}

/*********************************************************************************************************//**
 * @brief Function used to get foc control value .
 *************************************************************************************************************
 * @return control value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-21
 ************************************************************************************************************/
//返回控制量的指针
CTRL_io_S* FOC_getCtrlPointer(void)
{
    return &FOC_mHandle.controlValues;
}

/*********************************************************************************************************//**
 * @brief Function used to get motor speed.
 *************************************************************************************************************
 * @return Motor speed.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-21
 ************************************************************************************************************/
float32 FOC_getSpeed(void)
{
    return FOC_mHandle.speedEstimate;
}

float32 FOC_getSpdRealTime(void)
{
    return FOC_mHandle.speedRealTimeRpm;
}
/*********************************************************************************************************//**
 * @brief Function used to get motor middle slow speed.
 *************************************************************************************************************
 * @return Motor speed.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-21
 ************************************************************************************************************/
float32 FOC_getMidSlowSpeed(void)
{
    return FOC_mHandle.speedMidLowLpEstimate;
}

/*********************************************************************************************************//**
 * @brief Function used to get motor slow speed.
 *************************************************************************************************************
 * @return Motor speed.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-21
 ************************************************************************************************************/
float32 FOC_getSlowSpeed(void)
{
    return FOC_mHandle.speedLowLpEstimate;
}

/*********************************************************************************************************//**
 * @brief Function used to get dc volatge.
 *************************************************************************************************************
 * @return Motor speed.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-21
 ************************************************************************************************************/
float32 FOC_getDCVoltage(void)
{
    return FOC_mHandle.controlValues.v_dc;
}

/*********************************************************************************************************//**
 * @brief Function used to get slow dc volatge.
 *************************************************************************************************************
 * @return Motor speed.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-21
 ************************************************************************************************************/
float32 FOC_getLowDCVoltage(void)
{
    return FOC_mHandle.controlValues.v_lowdc;
}

/*********************************************************************************************************//**
 * @brief Function used to get motor running direction.
 *************************************************************************************************************
 * @return Motor speed.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-21
 ************************************************************************************************************/
boolean FOC_getdirection(void)
{
    return FOC_mHandle.command.direction;
}

/*********************************************************************************************************//**
 * @brief Function used to get FOC errors.
 *************************************************************************************************************
 * @return FOC internal errors.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2019-08-01
 ************************************************************************************************************/
FOC_err_U FOC_getErrors(void)
{
    return FOC_mErrors;
}

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DEFINITION                                             *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief Function used to return over speed fault.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2017-04-02
 ************************************************************************************************************/
// boolean FOC_getOverSpeedError(void)
// {
//     return OverSpeed_error;
// }

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DEFINITION                                             *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief 返回载频标志位.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2017-04-02
 ************************************************************************************************************/
boolean FOC_getFreqFlag(void)
{
    return FOC_mHandle.FreqchangeFlag;
}

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DEFINITION                                             *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief 设置载频标志位.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2017-04-02
 ************************************************************************************************************/
void FOC_setFreqFlag(boolean flag)
{
   FOC_mHandle.FreqchangeFlag = flag;
}

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DEFINITION                                             *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief 得到实际开波标志位标志位.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2017-04-02
 ************************************************************************************************************/
boolean FOC_getPwmRuningFlag(void)
{
   return FOC_mHandle.motorEnabled;
}

/*********************************************************************************************************//**
 * @brief 对Ud和Uq输出进行低通滤波.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2017-04-02
 ************************************************************************************************************/
#pragma CODE_SECTION(FOC_UdUqOut_Filt, ".TI.ramfunc");
void FOC_UdUqOut_Filt(void)
{
    FOC_mHandle.controlValues.ud_ref_observe = MDL_LOWPASS_FLT_Update(FOC_mHandle.controlValues.ud_ref,&udOut_flt);
    FOC_mHandle.controlValues.uq_ref_observe = MDL_LOWPASS_FLT_Update(FOC_mHandle.controlValues.uq_ref,&uqOut_flt);
}

/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
