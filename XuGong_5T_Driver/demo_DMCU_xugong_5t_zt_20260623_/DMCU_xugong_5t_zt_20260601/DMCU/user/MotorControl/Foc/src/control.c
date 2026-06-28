/*********************************************************************************************************//**
 * @file    control.c                                                                                        *                                                                                  *
 * @brief   Motor control algorithm source file.                                                             *
 *************************************************************************************************************                                                                               *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "control.h"
#include "cfg_motor.h"
#include <math.h>
#include "mdl_lowpass_flt.h"
#include "death_time_compensate.h"
#include "foc.h"
#include "theta_Compensate.h"
#include "pi_parameter.h"
#include "function.h"
#include "field_weaken.h"
#include "spd_loop.h"
//#include "Harmonic_Injection.h"
#include "over_modulation.h"
#include "look_up_table.h"
#include "timerDelay.h"


#include "SoftScope.h"
#include "mdl_ism.h"
#include "freq_adjust.h"
#include "xcp.h"

extern FOC_handle_S   FOC_mHandle;
extern float32 CtrlPeriod;
/*************************************************************************************************************
 *                                  PRIVATE DEFINES                                                          *
 *************************************************************************************************************/
/* --------------------- -------- *
 *     CONTROL CONFIGURATION      *
 * ------------------------------ */
#define TEST_MOCK_DUTYCYCLES    (FALSE)

/* Macro to bypass speed controller.
 * If defined, the ref input parameter defines a motor torque command, i.e.,
 * q-axis current command, whereas the d-axis current command is set to 0.
 * NOTE: Comment out this macro if YOU WANT TO USE speed controller.
 */
#define CTRL_BYPASS_SPEED_CONTROLLER FALSE

/* Macro to bypass current controllers.
 * If defined, the ref input parameter defines a q-axis voltage command,
 * whereas the d-axis voltage command is set to 0.
 * NOTE: Comment out this macro if YOU WANT TO USE the current controllers.
 */
//#define CTRL_BYPASS_CURRENT_CONTROLLERS

/* Space-vector modulation type.
 * Exactly one of the following macros MUST be UNCOMMENTED.
 * If multiple macros are uncommented, then the first defined space-modulation type will be used.
 */
//#define CTRL_CONSTANT_ZERO_VECTOR_V0
//#define CTRL_CONSTANT_ZERO_VECTOR_V7
//#define CTRL_ALTERNATING_ZERO_VECTOR_V7
//#define CTRL_ALTERNATING_ZERO_VECTOR_V0
#define CTRL_CPWM_ENABLE TRUE
#define CTRL_DPWM_ENABLE FALSE
#define CTRL_DPWM_LOW_SPD_THRESHOLD 5000.0f             //5000.0f
#define CTRL_DPWM_HIGH_SPD_THRESHOLD 6000.0f            //6000.0f

//死区补偿使能标志以及补偿转速阈值
#define DEATH_TIME_COMP_ENABLE TRUE
#define DEATH_TIME_COMP_ENABLE_CURRENT_THRSHOLD 5
#define DEATH_TIME_COMP_DISABLE_CURRENT_THRSHOLD 2
#define DEATH_TIME_COMP_HIGH_SPD_THRSHOLD 3500.0f
#define DEATH_TIME_COMP_SLOW_SPD_THRSHOLD 3000.0f

//弱磁标定95标志位
#define FIELD_WEAKEN_95_ENABLE FALSE//FALSE   TRUE

//PARK变换方法
#define PARK_TRANSFORM_METHOD_Iab   0
#define PARK_TRANSFORM_METHOD_Ibc   1
#define PARK_TRANSFORM_METHOD_Iac   2
#define PARK_TRANSFORM_METHOD_Iabc  3
#define PARK_TRANSFORM_METHOD       PARK_TRANSFORM_METHOD_Iac

//谐波补偿标志位
#define HARMONIC_COMPENSATE_ENABLE TRUE

//交叉解耦电阻系数
#define CURRENT_PI_RESISTOR_FACTOR 120//50 100 200 90 120

//使能角度补偿
#define THETA_COMPENSATE_ENABLE TRUE

//1.5Ts角度补偿
#define THETA_COMPENSATE_1POINT5_TS_ENABLE TRUE

//过调制时间补偿法
#define OVER_MODULATION_TIME_METHOD FALSE

//过调制电压补偿法
#define OVER_MODULATION_VOLTAGE_METHOD TRUE

////前馈减弱
#define FEEDFORWARD_ATTENUATION_ENABLE FALSE
#define SPEED_RPM_UNDERLIMIT    (8000)
#define SPEED_RPM_UPLIMIT       (9000)
#define WE_UNDER_LIMIT   (SPEED_RPM_UNDERLIMIT * CTRL_ZP/RPS_TO_RPM)
#define WE_UP_LIMIT      (SPEED_RPM_UPLIMIT * CTRL_ZP/RPS_TO_RPM)
#define WE_UPLIMIT_USED_FACTOR      (0.8f)

/* --------------------- -------- *
 *          LOOKUP TABLE          *
 * ------------------------------ */
/* Lookup table size is set based on the resolver output.
 * The resolver outputs angle in range 0-4095, which determines the mechanical 0-2PI angle range.
 * Electrical position is equal to mechanical position times number of pole pairs ZP (see CTRL_ZP).
 *
 * If lookup table size is 1024, then the resolver angle first needs to be scaled
 * down by a factor of 4, and that angle should be multiplied by ZP.
 * In other words, if the lookup table size is 1024,
 * resolver angle can directly be used as an index for the lookup table.
 *
 * Electrical angle overflow should also be considered.
 * The electrical angle will be in range 0-4095. However, that covers 4 full waves.
 * Since lookup tables are given only for one full wave, the lookup table index
 * is given as ANGLE % LUT_SIZE.
 * Since lookup table size is a power of number 2, instead of using modulo operation which takes too many CPU
 * cycles, the bitwise AND operation with appropriate mask will produce the same result.
 */

#define CTRL_TRIG_LUT_MASK      (0x03FFu)                  //!< Mask to address angle overflow
#define CTRL_TRIG_LUT_DEG60     ((float32) 170.666666667)  //!< 1024/6
#define CTRL_TRIG_LUT_DEG30     ((float32) 85.3333333333)  //!< 1024/12

#define CTRL_TRIG_LUT_MASK_4095  (0x0FFFu)                  //!< Mask to address angle overflow
#define CTRL_TRIG_LUT_DEG60_4095 ((float32) 682.66666667)   //!< 4096/6
#define CTRL_TRIG_LUT_DEG30_4095 ((float32) 341.33333333)   //!< 4096/12

#define CTRL_AGING_THETA_STEP 20
// Load lookup table from .txt file.
// First column should be the sine wave; second column should be the cosine wave.
/* PRQA S 3218 1 # Defined globally to improve program design and readability. */

/* PRQA S 3453 2 # These two macros are used to read LUT table, no need for function usage. */

//! Ratio between the motor pole pairs and resolver poles

/* These values are introduced to avoid a glitch in the HW (isolator) where small PWM pulses cause
 * unpredictable behaviour.
 */
//! If wanted duty cycle is greater than this value, duty cycle will be set to 1.0 instead 0.98 1.0.
#define CTRL_CRIT_DUTY_MAX    (0.99f)//(0.99f)
//! If wanted duty cycle is smaller than this value, duty cycle will be set to 0 instead 0.02 0.0.
#define CTRL_CRIT_DUTY_MIN    (0.01f)//(0.01f)

AngleAlign_S angleAlign = {
   .angleAlignStartTime = 0,
   .angleAlignstep = 0,
   .angleAlignThetaTemp = 0,
   .angleAlignth_m_ref = 0
};
#define ANGLE_ALIGN_PRD_0d5s (500000U)
#define ANGLE_ALIGN_PRD_3s (3000000U)
uint16 angleThetaTemp = 0;
/*************************************************************************************************************
 *                                  PRIVATE VARIABLES                                                        *
 *************************************************************************************************************/
// Global data holder for Commanded and Measured current vectors
CTRL_vectors_S CTRL_currentVectors = { 0 };

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION                                              *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION                                            *
 *************************************************************************************************************/
static void CTRL_handleForbiddenDutyCycles(CTRL_io_S *io);
static void CTRL_angleAlign(CTRL_io_S *io);
/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DEFINITION                                              *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief Function which performs motor control algorithm.
 *************************************************************************************************************
 * @param  [in]            *io - pointer to control I/O structure
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   1970-01-01
 ************************************************************************************************************/
#pragma CODE_SECTION(CTRL_main, ".TI.ramfunc");
void CTRL_main(CTRL_io_S *io)
{
//    static float32 vs_ref_alpha = 0;
//    static float32 vs_ref_beta = 0;

    static float32 modulationRatio = 0;
    //死区补偿后调制系数
    //static float32 modulationRatioAfterDeath = 0;
    static uint8 deathCompensateFlag = 0;

    static uint32 th_e_aging = 0;

    #if(TEST_MOCK_DUTYCYCLES == TRUE)
    static volatile float32 Debug_dutyCycle = 0.8;
    static volatile boolean Debug_run       = TRUE;
    #endif

// MECHANICAL TO ELECTRICAL QUANTITIES TRANSFORMATION
// Electrical quantities (speed, angle) are ZP times faster than mechanical
// quantities, where ZP is the number of pole pairs of the machine which is
// a constant integer value.
// If mechanical speed measurement is not available, the io->w_m variable
// must be set to 0! In that case the control algorithm will not be able
// to calculate feed-forward control terms, but the control should be able
// to work nevertheless with lower performance.
// Mechanical position is an integer number in range 0-4095, denoting the
// 0-2PI range. This integer value is directly used as an input to sine and
// cosine wave lookup tables.

//    float32 w_e = io->w_m * CTRL_ZP / CFG_RESOLVER_POLE_PAIRS;

    float32 w_e = io->w_m * CTRL_ZP;                    //机械角速度转换成电角速度
    float32 w_e_slow = io->w_m_slow * CTRL_ZP;
    float32 spd_slowAbs = io->spd_slow;
    spd_slowAbs = Get_Abs_Value(spd_slowAbs);
    //uint32 th_e = CTRL_GET_EL_ANGLE(io->th_m);
    uint32 th_e = io->th_m * CTRL_ZPRES_RATIO;

    #if THETA_COMPENSATE_ENABLE == TRUE
        float32 timeDelayCom = 0.0f;
        //io->timeThetaDelayCal = 0;
        io->timeThetaDelayCal = GetLineValue(Drive_AngleDelay_Com,io->spd_slow,Drive_AngleDelay_Com_Length);
        if(io->timeThetaDelayCal <= -1000.0f)
        {
            io->timeThetaDelayCal = -1000.0f;
        }
        else if(io->timeThetaDelayCal >= 1000.0f)
        {
            io->timeThetaDelayCal = 1000.0f;
        }
        else{;}
        timeDelayCom = io->timeThetaDelayCal * 0.1f;
        th_e = ThetaCmp(w_e,timeDelayCom,th_e);
    #else
        float32 timeDelayCom = 0.0f;

        timeDelayCom = io->timeThetaDelayCal * 0.1f;
        th_e = ThetaCmp(w_e,timeDelayCom,th_e);
    #endif

    io->th_E_final = th_e;
//    //旋变零位粗标,保留作为手动标定零位
//    if(io->angleAlign_flag == TRUE)
//    {
//        th_e = 0;
//        w_e  = 0;
//    }
//    else
//    {
//        ;
//    }

    if (io->angleAlign_flag == TRUE)
    {
        CTRL_angleAlign(io);

        th_e = angleAlign.angleAlignThetaTemp;
        w_e  = 0;
    }
    else
        angleAlign.angleAlignstep = 0;

  if(io->ctrl_mode == FOC_driveMode_AGING)
  {
      th_e_aging += CTRL_AGING_THETA_STEP;

      th_e_aging = th_e_aging & CTRL_ANGLE_RESOLUTION_4095;
      th_e = th_e_aging;
  }

//==========================================================================//
//--- MECHANICAL SPEED CONTROL ---------------------------------------------//
//--------------------------------------------------------------------------//
// Input to the controller is the mechanical speed tracking error, and the
// output is the motor torque command. Torque command is later used to set
// the d- and q-axis current command.
// This controller can be bypassed by defining a macro
//      CTRL_BYPASS_SPEED_CONTROLLER
// If the controller is bypassed, the io->ref variable directly defines the
// q-axis current command, whereas the d-axis current command is set to 0.
//==========================================================================//
    #if CTRL_BYPASS_SPEED_CONTROLLER == TRUE
    if(io->ctrl_mode == FOC_driveMode_SPEED)
    {
        Spd_loopUsingIdIq(io);
    }
    else
    {
        ;
    }
    #endif

    //==========================================================================//
    //--- CURRENT CONTROL ------------------------------------------------------//
    //--------------------------------------------------------------------------//
    // There are two controllers, one for d- and one for q-axis current. Output
    // of the two controllers is d- and q-axis voltage command, respectively.
    // The dq-axis voltage commands are later used by space-vector modulation
    // algorithm to calculate PWM duty cycles.
    // This controller can be bypassed by defining a macro
    //      CTRL_BYPASS_CURRENT_CONTROLLERS
    // If the controllers are bypassed, the io->ref variable directly defines the
    // q-axis voltage command, whereas the d-axis voltage command is set to 0.
    //--------------------------------------------------------------------------//

    #if FIELD_WEAKEN_95_ENABLE == TRUE
    //TODO:电流模式且弱磁模式为1时，才进入弱磁模式
	if(io->ctrl_mode == FOC_driveMode_CURRENT)
  //  if((io->ctrl_mode == FOC_driveMode_CURRENT)&&(io->fieldWeaken_mode == 1))
    {
       Field_weakenHandle(io);
    }
    else
    {
        ;
    }
    #endif

    io->is_ref_d_observe = io->is_ref_d;
    io->is_ref_q_observe = io->is_ref_q;

    uint32 th_e_index = th_e & CTRL_ANGLE_RESOLUTION_4095;
    // Trigonometry for RRF transformation
    float32 sin_th_e = CTRL_SIN_LUT_4096(th_e_index);
    float32 cos_th_e = CTRL_COS_LUT_4096(th_e_index);

    // uint32 th_e_index = (th_e >> 2)&(CTRL_ANGLE_RESOLUTION);
    // // Trigonometry for RRF transformation
    // float32 sin_th_e = CTRL_SIN_LUT(th_e_index);
    // float32 cos_th_e = CTRL_COS_LUT(th_e_index);

    io->cos_value = cos_th_e;
    io->sin_value = sin_th_e;

    // Transform phase current measurements from static circuit to RRF
    // Amplitude-invariant Clarke transformation + Park transformation
    #if PARK_TRANSFORM_METHOD == PARK_TRANSFORM_METHOD_Iab
    //clark变换  只用ia和ib
    float32 is_meas_alpha = io->is_meas_a;
    float32 is_meas_beta  = CTRL_SQRT3BY3 * (io->is_meas_a + 2*io->is_meas_b);      // temporary variable
    #elif PARK_TRANSFORM_METHOD == PARK_TRANSFORM_METHOD_Ibc
    //clark变换  只用ib和ic
    float32 is_meas_alpha = -(io->is_meas_b+io->is_meas_c);
    float32 is_meas_beta  = CTRL_SQRT3BY3 * (io->is_meas_b - io->is_meas_c);        // temporary variable
    #elif PARK_TRANSFORM_METHOD == PARK_TRANSFORM_METHOD_Iac
    //clark变换  只用ia和ic
    float32 is_meas_alpha = io->is_meas_a;
    float32 is_meas_beta  = -CTRL_SQRT3BY3 * (io->is_meas_a + 2*io->is_meas_c);     // temporary variable

//    float32 is_meas_alpha = 0;
//    float32 is_meas_beta  = 0;     // temporary variable
    #elif PARK_TRANSFORM_METHOD == PARK_TRANSFORM_METHOD_Iabc
    //clark变换  ia、ib、ic全用
    float32 is_meas_alpha = (CTRL_2BY3 * io->is_meas_a) - (CTRL_1BY3 * (io->is_meas_b + io->is_meas_c));
    float32 is_meas_beta  = CTRL_SQRT3BY3 * (io->is_meas_b - io->is_meas_c);
    #endif

    io->is_meas_alpha = is_meas_alpha;
    io->is_meas_beta = is_meas_beta;

    //park变换
    io->is_meas_d = (+is_meas_alpha * cos_th_e) + (is_meas_beta * sin_th_e);
    io->is_meas_q = (-is_meas_alpha * sin_th_e) + (is_meas_beta * cos_th_e);

    //IdIq实际电流滤波
    float32 is_meas_d_flt = MDL_LOWPASS_FLT_Update(io->is_meas_d, &i_d_flt);
    float32 is_meas_q_flt = MDL_LOWPASS_FLT_Update(io->is_meas_q, &i_q_flt);
    io->is_meas_d_flt = is_meas_d_flt;
    io->is_meas_q_flt = is_meas_q_flt;


    float WeForCurLoop = 0.0f;

    if((FOC_mHandle.command.mode != (uint8) FOC_driveMode_DISABLED) || GetEnableState() != FALSE)
    {
        HiProCurloopStuct.ID.Ref = io->is_ref_d;
        HiProCurloopStuct.IQ.Ref = io->is_ref_q;
        HiProCurloopStuct.ID.Fdb = io->is_meas_d;
        HiProCurloopStuct.IQ.Fdb = io->is_meas_q;

        WeForCurLoop = w_e;
    }
    else
    {
        HiProCurloopStuct.ID.Ref = 0;
        HiProCurloopStuct.IQ.Ref = 0;
        HiProCurloopStuct.ID.Fdb = io->is_meas_d;
        HiProCurloopStuct.IQ.Fdb = io->is_meas_q;

        HiProCurloopStuct.ID.Vo = 0;
        HiProCurloopStuct.IQ.Vo = 0;

        WeForCurLoop = 0;
    }

    static float  WeLpf = 0;
    static float CtrlPeriodZ = 0;
    static uint16 FreqInZ = 0;

    WeLpf += (6.283f * CtrlPeriod * 20.0f) * (w_e - WeLpf);

    FreqInZ = FreqIn;
    CtrlPeriodZ = CtrlPeriod;

    float freqTemp = 0.0f;
    float RpmLpf = WeLpf * (15.0f/6.283f);
    freqTemp =  VariableCarrierFreq(RpmLpf , 100.0f, 250.0f, 3000.0f, 10000.0f);
    FreqIn = (uint16)freqTemp;
    CtrlPeriod = 1.0f/((float32)FreqIn);


    HighPerformanceCurrentLoopPI(&HiProCurloopStuct ,WeForCurLoop,io->v_dc,CtrlPeriod);


//    static float IqRefZ = 0;
//    if(((IqRefZ - FOC_mHandle.command.iq) > 10) || ((IqRefZ - FOC_mHandle.command.iq) < -10))
//    {
//        trigger4scope = 1;
//    }
//    IqRefZ = FOC_mHandle.command.iq;


/*
    timecount++;
    if(timecount > 15000)
    {
        timecount = 0;
        trigger4scope = 1;
    }
*/

    int16 freqErr = (int16)FreqInZ - (int16)FreqIn;

    if((freqErr> 2000) || (freqErr < -2000))
    {
        trigger4scope = 1;
    }



    static int coun4check_times = 0;
    float sample_data_temp[SCOPE_CHANNELS] = {0,0,0,0,0,0};

    coun4check_times++;
	if(coun4check_times > 100)
		coun4check_times = 0;

    sample_data_temp[0] = HiProCurloopStuct.ID.Fdb;
    sample_data_temp[1] = HiProCurloopStuct.IQ.Fdb;
    sample_data_temp[2] = HiProCurloopStuct.ID.Vo;
    sample_data_temp[3] = HiProCurloopStuct.IQ.Vo;
    sample_data_temp[4] = HiProCurloopStuct.ID.RefFinal;
    sample_data_temp[5] = HiProCurloopStuct.IQ.RefFinal;

    sample_data_temp[6] = io->is_meas_a;
    sample_data_temp[7] = FreqIn * 0.01f;//HiProCurloopStuct.AutoFluxWeakenPara.ModulationRatio * 100;
//    sample_data_temp[8] = - io->is_meas_a - io->is_meas_b;
    sample_data_temp[8] = RpmLpf * 0.1f;//HiProCurloopStuct.AutoFluxWeakenPara.ModulationRatioRaw * 100;

    Scope_Update(sample_data_temp, trigger4scope);


    // Feed-forward terms to compensate motor model nonlinearity
    // Note that to be able to use this, motor parameters need
    // to be known (LD, LQ, PHI), as well as the motor speed and
    // current measurements.

    //==========================================================================//
    //--- SPACE-VECTOR MODULATION ----------------------------------------------//
    //--------------------------------------------------------------------------//
    // The space-vector modulation (SVM) is used to calculate PWM duty cycles
    // based on the stator voltage command position in complex plane.
    // There are six possible sectors, each sector spanning over 60??? range.
    // Each sector is defined by two active switching vectors, and by one zero
    // switching vector. The goal is to determine the sector where is the stator
    // voltage command currently positioned, and to calculate ON-time for each
    // switching vector.
    //--------------------------------------------------------------------------//

    // Transform stator voltage command from RRF to SRF
    // Inverse Park transformation
    // The [alpha,beta] vector fully defines the stator voltage
    // voltage command position in a complex plane.

    #if THETA_COMPENSATE_1POINT5_TS_ENABLE == TRUE
    io->timeThetaDelayCal_1point5Ts = 150;


    float compTs = (1.0f * CtrlPeriodZ) + (0.5f * CtrlPeriod);

    io->th_m_Com_1point5 = compensate_angle_to_cnt( CtrlPeriod,compTs, WeForCurLoop, th_e * (6.283f/4096.0f));
//    io->th_m_Com_1point5 = ThetaCmp(w_e,io->timeThetaDelayCal_1point5Ts,th_e);

    // uint32 th_e_Com_1point5 = (io->th_m_Com_1point5 >> 2)&(CTRL_ANGLE_RESOLUTION);
    // //uint32 th_e_Com_1point5 = CTRL_GET_EL_ANGLE(io->th_m_Com_1point5);
    // float32 sin_th_e_Com_1point5 = CTRL_SIN_LUT(th_e_Com_1point5);
    // float32 cos_th_e_Com_1point5 = CTRL_COS_LUT(th_e_Com_1point5);

    uint32 th_e_Com_1point5 = io->th_m_Com_1point5 & CTRL_ANGLE_RESOLUTION_4095;
    float32 sin_th_e_Com_1point5 = CTRL_SIN_LUT_4096(th_e_Com_1point5);
    float32 cos_th_e_Com_1point5 = CTRL_COS_LUT_4096(th_e_Com_1point5);
    
    io->cos_value = cos_th_e_Com_1point5;
    io->sin_value = sin_th_e_Com_1point5;
//    float32 vs_ref_alpha = (vs_ref_d * cos_th_e_Com_1point5) - (vs_ref_q * sin_th_e_Com_1point5);
//    float32 vs_ref_beta  = (vs_ref_d * sin_th_e_Com_1point5) + (vs_ref_q * cos_th_e_Com_1point5);
    //    HiProCurloopStuct.ID.Vo;
    //    HiProCurloopStuct.IQ.Vo;
    float32 vs_ref_alpha = (HiProCurloopStuct.ID.Vo * cos_th_e_Com_1point5) - (HiProCurloopStuct.IQ.Vo * sin_th_e_Com_1point5);
    float32 vs_ref_beta  = (HiProCurloopStuct.ID.Vo * sin_th_e_Com_1point5) + (HiProCurloopStuct.IQ.Vo * cos_th_e_Com_1point5);
    #else
    float32 vs_ref_alpha = (vs_ref_d * cos_th_e) - (vs_ref_q * sin_th_e);
    float32 vs_ref_beta  = (vs_ref_d * sin_th_e) + (vs_ref_q * cos_th_e);
    #endif

    //死区时间补偿
    #if DEATH_TIME_COMP_ENABLE == TRUE
    float32 iq_ref_abs = Get_Abs_Value(io->is_ref_q);
    //在扭矩模式或者电流模式下
    //在扭矩模式、速度模式或者电流模式、老化模式下
    if(((io->ctrl_mode == FOC_driveMode_TORQUE)||(io->ctrl_mode == FOC_driveMode_SPEED)||(io->ctrl_mode == FOC_driveMode_CURRENT)||(io->ctrl_mode == FOC_driveMode_AGING))&&(io->angleAlign_flag == FALSE))
    {
        if(spd_slowAbs < DEATH_TIME_COMP_SLOW_SPD_THRSHOLD)
        {
            //0电流不补偿
            if(iq_ref_abs > DEATH_TIME_COMP_ENABLE_CURRENT_THRSHOLD)
            {
                deathCompensateFlag = 1;
            }
            else if(iq_ref_abs < DEATH_TIME_COMP_DISABLE_CURRENT_THRSHOLD)
            {
                deathCompensateFlag = 0;
            }
            else
            {;}
        }
        else if(spd_slowAbs > DEATH_TIME_COMP_HIGH_SPD_THRSHOLD)
        {
            deathCompensateFlag = 0;//0
        }
        else{;}

        if(deathCompensateFlag == 1)
        {
            DEATH_time_compensate(io);
        }
        else
        {
            io->uaphacom = 0.0f;
            io->ubetacom = 0.0f;
        }

        vs_ref_alpha += io->uaphacom;
        vs_ref_beta += io->ubetacom;
    }
    else
    {
        ;
    }
    #endif

    #if HARMONIC_COMPENSATE_ENABLE == FALSE
    if (io->ctrl_mode == FOC_driveMode_TORQUE)
    {
        Fcn_Harmon_Injection(io);
        vs_ref_alpha += io->HJ_Para.Ualpha_5th_com + io->HJ_Para.Ualpha_7th_com;
        vs_ref_beta += io->HJ_Para.Ubeta_5th_com + io->HJ_Para.Ubeta_7th_com;  
    }
    else
    {
        RBA_DIAGLIB_MEMSET(((uint8*)&(io->HJ_Para)), 0, sizeof(Harmonic_InJect_S));
    }
    #endif

    #if THETA_COMPENSATE_1POINT5_TS_ENABLE == TRUE
    io->ud_ref    = vs_ref_alpha*cos_th_e_Com_1point5 + vs_ref_beta*sin_th_e_Com_1point5;
    io->uq_ref    = -vs_ref_alpha*sin_th_e_Com_1point5 + vs_ref_beta*cos_th_e_Com_1point5;
    #else 
    io->ud_ref    = vs_ref_alpha*cos_th_e + vs_ref_beta*sin_th_e;
    io->uq_ref    = -vs_ref_alpha*sin_th_e + vs_ref_beta*cos_th_e;
    #endif

    // Transform Cartesian to Polar coordinate system
    // The [alpha,beta] vector defines coordinates in Cartesian system
    // IMPORTANT NOTE: For now we are using the atan2 function from math.h library,
    // which might not be numerically efficient. We will see if we are going to
    // implement our own atan2 function.
    // The atan2 returns angle in range from -PI to +PI. We need to transform this angle
    // first to 0-2PI range, and then to scale this to 0-1023 range. We also need to make
    // sure that the angle does not go outside of the 0-1023 range.
//    float32   vs_ref_mag   = sqrtf(powf(vs_ref_alpha, 2.0f) + powf(vs_ref_beta, 2.0f));
    float alphaTemp = vs_ref_alpha * vs_ref_alpha;
    float betaTemp = vs_ref_beta * vs_ref_beta;
    float32   vs_ref_mag   = sqrtf(alphaTemp + betaTemp);

    io->voltageRefMag = vs_ref_mag;
    // float32   vs_oberve = sqrtf(powf(vd_observ, 2.0f) + powf(vq_observ, 2.0f));

    //计算有功功率
    float32 power = vs_ref_alpha*is_meas_alpha + vs_ref_beta*is_meas_beta;
    io->power_observ = MDL_LOWPASS_FLT_Update(power, &power_flt);
    io->i_dc = io->power_observ / io->v_dc;
//    //调试
//    vs_ref_beta = 8;
//    vs_ref_alpha = 8;
    //float32   vs_ref_mag_after_death   = sqrtf(powf(vs_ref_alpha, 2.0f) + powf(vs_ref_beta, 2.0f));
    /* PRQA S 4395 1 # 'Floating' calculation needs cast to 'unsigned' value. */
    uint32 vs_ref_angle = ((uint32) ((atan2f(vs_ref_beta, vs_ref_alpha) + CTRL_2PI) *
                        ((float32) CTRL_TRIG_LUT_SIZE_4096 / CTRL_2PI))) & (uint32) CTRL_TRIG_LUT_MASK_4095;

    // uint32 vs_ref_angle = ((uint32) ((atan2f(vs_ref_beta, vs_ref_alpha) + CTRL_2PI) *
    //                                     ((float32) CTRL_TRIG_LUT_SIZE / CTRL_2PI))) &
    //                     (uint32) CTRL_TRIG_LUT_MASK;

    // Detect sector of vs_ref vector - the result must be in range 0-5
    // Check rounding error!!!
    /* PRQA S 4395 1 # 'Floating' calculation needs cast to 'unsigned' value. */
    uint32 svm_sector = (uint32) ((float32) vs_ref_angle / CTRL_TRIG_LUT_DEG60_4095);
    uint32 dpwm_sector = (uint32) ((float32) vs_ref_angle / CTRL_TRIG_LUT_DEG30_4095);

    // uint32 svm_sector = (uint32) ((float32) vs_ref_angle / CTRL_TRIG_LUT_DEG60);
    // uint32 dpwm_sector = (uint32) ((float32) vs_ref_angle / CTRL_TRIG_LUT_DEG30);

    io->svmsector = svm_sector;
    io->dpwmsector = dpwm_sector;
    // Calculate angle relative to the sector start angle
    // Check rounding error!!!
    /* PRQA S 4395 1 # 'Floating' calculation needs cast to 'unsigned' value. */
    uint32 svm_angle = vs_ref_angle - (uint32) ((float32) svm_sector * CTRL_TRIG_LUT_DEG60_4095);

    // uint32 svm_angle = vs_ref_angle - (uint32) ((float32) svm_sector * CTRL_TRIG_LUT_DEG60);

    // Trigonometry for the SVM angle
    float32 sin_svm_angle = CTRL_SIN_LUT_4096(svm_angle);
    float32 cos_svm_angle = CTRL_COS_LUT_4096(svm_angle);

    // float32 sin_svm_angle = CTRL_SIN_LUT(svm_angle);
    // float32 cos_svm_angle = CTRL_COS_LUT(svm_angle);

    io->sin_svm_angle_m = sin_svm_angle;
    io->cos_svm_angle_m = cos_svm_angle;

    // Limit the voltage amplitude
    // Theoretical limit for the stator voltage sine wave amplitude
    float32 vs_ref_mag_lim = (CTRL_2BY3 * io->v_dc) / (cos_svm_angle + (CTRL_SQRT3BY3 * sin_svm_angle));
    io->voltageRefLimit = vs_ref_mag_lim;
    //内切圆电压极限幅值，算调制比
    float32 vs_ref_mag_lim_Inscribed_circle = CTRL_SQRT3BY3 * io->v_dc;
    io->voltageMagLiner = vs_ref_mag_lim_Inscribed_circle;
    float32 vs_ref_mag_lim_max = CTRL_2BY3 * io->v_dc;
    io->voltageMagMax = vs_ref_mag_lim_max;
    float32 vs_ref_mag_lim_zon1 = CTRL_1POINT05 * CTRL_SQRT3BY3 * io->v_dc;
    io->voltageZone1MagMax = vs_ref_mag_lim_zon1;

    #if OVER_MODULATION_VOLTAGE_METHOD == TRUE
    //零位标定
    if((io->angleAlign_flag == TRUE) && (vs_ref_mag > vs_ref_mag_lim))
    {
        vs_ref_mag = vs_ref_mag_lim;
    }
    else
    {
        ;
    }

    //扭矩或电流模式下进行过调制
    if((io->ctrl_mode == FOC_driveMode_TORQUE) || (io->ctrl_mode == FOC_driveMode_CURRENT) ||
                            (io->ctrl_mode == FOC_driveMode_SPEED))
    {
        // if(vs_ref_mag > vs_ref_mag_lim)
        // {
        //     vs_ref_mag = vs_ref_mag_lim;
        // }
        // else
        // {
        //     ;
        // }

        VoltageLimit_OverModulation(io);
        sin_svm_angle = io->sin_svm_angle_m;
        cos_svm_angle = io->cos_svm_angle_m;
        vs_ref_mag = io->voltageRefMag;
    }
    else
    {
        ;
    }
    #endif

    modulationRatio = vs_ref_mag / vs_ref_mag_lim_Inscribed_circle * 1000; //io->Field_Weakening_id
    //快滤波调制系数
    //io->modul_ratio = MDL_LOWPASS_FLT_Update(modulationRatio, &modulRatio_flt);               //1000HZ
    //慢滤波调制系数，可作为弱磁控制使用
    io->modul_ratio_observ = MDL_LOWPASS_FLT_Update(modulationRatio, &modulRatio_flt_observ);   //10HZ

    // Calculate temporary variable used to calculate vector ON times
    // If DC link voltage is 0 V, the inverter will be disabled by setting the null vector ON time to 100%
    float32 svm_time = (io->v_dc <= 0.0f) ? 0.0f : (CTRL_SQRT3 * vs_ref_mag / io->v_dc);

    // Calculate ON times for vectors that span the sector
    float32 T1 = svm_time * ((CTRL_SQRT3BY2 * cos_svm_angle) - (CTRL_1BY2 * sin_svm_angle)); // sin(60-fi)
    float32 T2 = svm_time * sin_svm_angle;
    
    #if OVER_MODULATION_TIME_METHOD == TRUE
    OverModulation_time overTime_S;
    overTime_S = TimeLimit_OverModulation(T1,T2);
    T1 = overTime_S.time1;
    T2 = overTime_S.time2;
    io->T1_overMod = T1;
    io->T2_overMod = T2;
    io->OverMdSec = overTime_S.overModdulationSector;
    #endif
    float32 T0 = 1.0f - T1 - T2;

    // Limit vector ON time
    // Active vectors can not be ON for more than 100% of the period,
    // and zero vector can not be ON for less than 0% of the time.
    if (T0 < 0.0f) { T0 = 0.0f; } // <= 0% ?
    if (T1 > 1.0f) { T1 = 1.0f; } // >= 100% ?
    if (T2 > 1.0f) { T2 = 1.0f; } // >= 100% ?

    #if CTRL_CPWM_ENABLE == TRUE
    // Half of the zero-vector ON time
    // space-vector modulation type
    float32 T0BY2 = CTRL_1BY2 * T0;
    #endif

    #if CTRL_DPWM_ENABLE == TRUE
    // Half of the zero-vector ON time
    // space-vector modulation type
    static CTRL_DPWM_E dpwm_method = CTRL_DPWM_CPWM;
    if(spd_slowAbs > CTRL_DPWM_HIGH_SPD_THRESHOLD)
    {
        dpwm_method = CTRL_DPWM_DPWM1;//CTRL_DPWM_DPWM1
    }
    else if(spd_slowAbs < CTRL_DPWM_LOW_SPD_THRESHOLD)
    {
        dpwm_method = CTRL_DPWM_CPWM;//CTRL_DPWM_CPWM
    }
    else{;}
    
    float32 T_V0 = 0.0f;
    float32 T_V7_sec0 = 0.0f;
    float32 T_V7_sec1 = 0.0f;
    float32 T_V7_sec2 = 0.0f;
    float32 T_V7_sec3 = 0.0f;
    float32 T_V7_sec4 = 0.0f;
    float32 T_V7_sec5 = 0.0f;
    float32 T_V7_sec6 = 0.0f;
    float32 T_V7_sec7 = 0.0f;
    float32 T_V7_sec8 = 0.0f;
    float32 T_V7_sec9 = 0.0f;
    float32 T_V7_sec10 = 0.0f;
    float32 T_V7_sec11 = 0.0f;
    float32 T_temp = 0.0f;

    if(dpwm_method == CTRL_DPWM_DPWMmin)//DPWMmin
    {
        T_V7_sec0 = T0;
        T_V7_sec1 = T0;
        T_V7_sec2 = T0;
        T_V7_sec3 = T0;
        T_V7_sec4 = T0;
        T_V7_sec5 = T0;
        T_V7_sec6 = T0;
        T_V7_sec7 = T0;
        T_V7_sec8 = T0;
        T_V7_sec9 = T0;
        T_V7_sec10 = T0;
        T_V7_sec11 = T0;
    }
    else if(dpwm_method == CTRL_DPWM_DPWMmax)//DPWMmax
    {
        T_V7_sec0 = CTRL_0_NUMBER;
        T_V7_sec1 = CTRL_0_NUMBER;
        T_V7_sec2 = CTRL_0_NUMBER;
        T_V7_sec3 = CTRL_0_NUMBER;
        T_V7_sec4 = CTRL_0_NUMBER;
        T_V7_sec5 = CTRL_0_NUMBER;
        T_V7_sec6 = CTRL_0_NUMBER;
        T_V7_sec7 = CTRL_0_NUMBER;
        T_V7_sec8 = CTRL_0_NUMBER;
        T_V7_sec9 = CTRL_0_NUMBER;
        T_V7_sec10 = CTRL_0_NUMBER;
        T_V7_sec11 = CTRL_0_NUMBER;
    }
    else if(dpwm_method == CTRL_DPWM_DPWM0)//DPWM0
    {
        T_V7_sec0 = T0;
        T_V7_sec1 = T0;
        T_V7_sec2 = CTRL_0_NUMBER;
        T_V7_sec3 = CTRL_0_NUMBER;
        T_V7_sec4 = T0;
        T_V7_sec5 = T0;
        T_V7_sec6 = CTRL_0_NUMBER;
        T_V7_sec7 = CTRL_0_NUMBER;
        T_V7_sec8 = T0;
        T_V7_sec9 = T0;
        T_V7_sec10 = CTRL_0_NUMBER;
        T_V7_sec11 = CTRL_0_NUMBER;
    }
    else if(dpwm_method == CTRL_DPWM_DPWM2)//DPWM2
    {
        T_V7_sec0 = CTRL_0_NUMBER;
        T_V7_sec1 = CTRL_0_NUMBER;
        T_V7_sec2 = T0;
        T_V7_sec3 = T0;
        T_V7_sec4 = CTRL_0_NUMBER;
        T_V7_sec5 = CTRL_0_NUMBER;
        T_V7_sec6 = T0;
        T_V7_sec7 = T0;
        T_V7_sec8 = CTRL_0_NUMBER;
        T_V7_sec9 = CTRL_0_NUMBER;
        T_V7_sec10 = T0;
        T_V7_sec11 = T0;
    }
    else if(dpwm_method == CTRL_DPWM_DPWM1)//DPWM1
    {
        T_V7_sec0 = CTRL_0_NUMBER;
        T_V7_sec1 = T0;
        T_V7_sec2 = T0;
        T_V7_sec3 = CTRL_0_NUMBER;
        T_V7_sec4 = CTRL_0_NUMBER;
        T_V7_sec5 = T0;
        T_V7_sec6 = T0;
        T_V7_sec7 = CTRL_0_NUMBER;
        T_V7_sec8 = CTRL_0_NUMBER;
        T_V7_sec9 = T0;
        T_V7_sec10 = T0;
        T_V7_sec11 = CTRL_0_NUMBER;
    }
    else if(dpwm_method == CTRL_DPWM_DPWM3)//DPWM3
    {
        T_V7_sec0 = T0;
        T_V7_sec1 = CTRL_0_NUMBER;
        T_V7_sec2 = CTRL_0_NUMBER;
        T_V7_sec3 = T0;
        T_V7_sec4 = T0;
        T_V7_sec5 = CTRL_0_NUMBER;
        T_V7_sec6 = CTRL_0_NUMBER;
        T_V7_sec7 = T0;
        T_V7_sec8 = T0;
        T_V7_sec9 = CTRL_0_NUMBER;
        T_V7_sec10 = CTRL_0_NUMBER;
        T_V7_sec11 = T0;
    }
    else if(dpwm_method == CTRL_DPWM_CPWM)//CPWM
    {
        T_temp = CTRL_1BY2 * T0;
        T_V7_sec0 = T_temp;
        T_V7_sec1 = T_temp;
        T_V7_sec2 = T_temp;
        T_V7_sec3 = T_temp;
        T_V7_sec4 = T_temp;
        T_V7_sec5 = T_temp;
        T_V7_sec6 = T_temp;
        T_V7_sec7 = T_temp;
        T_V7_sec8 = T_temp;
        T_V7_sec9 = T_temp;
        T_V7_sec10 = T_temp;
        T_V7_sec11 = T_temp;
    }
    else
    {
        while(1) {;}
    }

    #endif

    // Space-vector modulation table to calculate duty cycles
    // See: Peter Pinewski, "Understanding Space Vector Modulation", EDN Products Edition, March 7, 1996

    #if CTRL_CPWM_ENABLE == TRUE
    switch(svm_sector)
    {
        case 0 :
            io->d1 = T1 + T2 + T0BY2;
            io->d2 = T2 + T0BY2;
            io->d3 = T0BY2;
            break;
        case 1 :
            io->d1 = T1 + T0BY2;
            io->d2 = T1 + T2 + T0BY2;
            io->d3 = T0BY2;
            break;
        case 2 :
            io->d1 = T0BY2;
            io->d2 = T1 + T2 + T0BY2;
            io->d3 = T2 + T0BY2;
            break;
        case 3 :
            io->d1 = T0BY2;
            io->d2 = T1 + T0BY2;
            io->d3 = T1 + T2 + T0BY2;
            break;
        case 4 :
            io->d1 = T2 + T0BY2;
            io->d2 = T0BY2;
            io->d3 = T1 + T2 + T0BY2;
            break;
        case 5 :
            io->d1 = T1 + T2 + T0BY2;
            io->d2 = T0BY2;
            io->d3 = T1 + T0BY2;
            break;
        // Error
        default :
            io->d1 = 0.0f;
            io->d2 = 0.0f;
            io->d3 = 0.0f;
            break;
    }
    #elif CTRL_DPWM_ENABLE == TRUE
    //DPWMmin
    switch(dpwm_sector)
    {
        case 0 :
            io->d1 = T1 + T2 + T_V7_sec0;
            io->d2 = T2 + T_V7_sec0;
            io->d3 = T_V7_sec0;//0.0f
            break;
        case 1 :
            io->d1 = T1 + T2 + T_V7_sec1;
            io->d2 = T2 + T_V7_sec1;
            io->d3 = T_V7_sec1;//0.0f
            break;
        case 2 :
            io->d1 = T1 + T_V7_sec2;
            io->d2 = T1 + T2 + T_V7_sec2;
            io->d3 = T_V7_sec2;//0.0f
            break;
        case 3 :
            io->d1 = T1 + T_V7_sec3;
            io->d2 = T1 + T2 + T_V7_sec3;
            io->d3 = T_V7_sec3;//0.0f
            break;
        case 4 :
            io->d1 = T_V7_sec4;//0.0f
            io->d2 = T1 + T2 + T_V7_sec4;
            io->d3 = T2 + T_V7_sec4;
            break;
        case 5 :
            io->d1 = T_V7_sec5;//0.0f
            io->d2 = T1 + T2 + T_V7_sec5;
            io->d3 = T2 + T_V7_sec5;
            break;
        case 6 :
            io->d1 = T_V7_sec6;
            io->d2 = T1 + T_V7_sec6;
            io->d3 = T1 + T2 + T_V7_sec6;
            break;
        case 7 :
            io->d1 = T_V7_sec7;
            io->d2 = T1 + T_V7_sec7;
            io->d3 = T1 + T2 + T_V7_sec7;
            break;
        case 8 :
            io->d1 = T2 + T_V7_sec8;
            io->d2 = T_V7_sec8;//0.0f
            io->d3 = T1 + T2 + T_V7_sec8;
            break;
        case 9 :
            io->d1 = T2 + T_V7_sec9;
            io->d2 = T_V7_sec9;//0.0f
            io->d3 = T1 + T2 + T_V7_sec9;
            break;
        case 10 :
            io->d1 = T1 + T2 + T_V7_sec10;
            io->d2 = T_V7_sec10;//0.0f
            io->d3 = T1 + T_V7_sec10;
            break;
        case 11 :
            io->d1 = T1 + T2 + T_V7_sec11;
            io->d2 = T_V7_sec11;//0.0f
            io->d3 = T1 + T_V7_sec11;
            break;
        // Error
        default :
            io->d1 = 0.0f;
            io->d2 = 0.0f;
            io->d3 = 0.0f;
            break;
    }
    #else
    #error "Space-vector modulation type is not specified."
    #endif

    #if (TEST_MOCK_DUTYCYCLES == TRUE)
    io->d1 = Debug_dutyCycle;
    io->d2 = Debug_dutyCycle;
    io->d3 = Debug_dutyCycle;
    if(Debug_run == TRUE) {
        Debug_dutyCycle += 0.00005f;
    }

    if(Debug_dutyCycle > 1.0f) {
        Debug_dutyCycle -= 1.0f;
    }
    #endif

    // Handle the glitch in the isolator where short PWM duty cycles have unpredictable behaviour
    CTRL_handleForbiddenDutyCycles(io);

#if HCM_U_W_PHASE_INVERSE == TRUE
    float32 temp = 0;

    temp = io->d1;
    io->d1 = io->d3;
    io->d3 = temp;
#endif

    // Update global vectors structure
    CTRL_currentVectors.is_meas_d = io->is_meas_d;
    CTRL_currentVectors.is_meas_q = io->is_meas_q;
    CTRL_currentVectors.is_ref_d  = io->is_ref_d;
    CTRL_currentVectors.is_ref_q  = io->is_ref_q;
}

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DEFINITION                                             *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief Function used to correct the highest and lowest allowed PWM duty cycle values.
 *************************************************************************************************************
 * @param  [in/out]        *io - pointer to control I/O structure
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   1970-01-01
 ************************************************************************************************************/
#pragma CODE_SECTION(CTRL_handleForbiddenDutyCycles, ".TI.ramfunc");
static void CTRL_handleForbiddenDutyCycles(CTRL_io_S *io)
{
    float32 duty_max;
    float32 duty_min;
    duty_max = CTRL_CRIT_DUTY_MAX;
    duty_min = CTRL_CRIT_DUTY_MIN;
    
    if(io->OverMdSec_limVolt == OverModulation_sector_TWO)
    {
        duty_max = 0.97f;
        duty_min = 0.03f;
    }
    else
    {
        ;
    }
    
    if(io->d1 > duty_max)
    {
        io->d1 = 1.0f;
    }
    else if(io->d1 < duty_min)
    {
        io->d1 = 0.0f;
    }
    else
    {
        // Nothing to do here...
    }

    if(io->d2 > duty_max)
    {
        io->d2 = 1.0f;
    }
    else if(io->d2 < duty_min)
    {
        io->d2 = 0.0f;
    }
    else
    {
        // Nothing to do here...
    }

    if(io->d3 > duty_max)
    {
        io->d3 = 1.0f;
    }
    else if(io->d3 < duty_min)
    {
        io->d3 = 0.0f;
    }
    else
    {
        // Nothing to do here...
    }
}

static void CTRL_angleAlign(CTRL_io_S *io)
{
    ERR_E err = ERR_OK;

    switch(angleAlign.angleAlignstep)
    {
    case 0:
        io->th_m_ref = 0;

        angleAlign.angleAlignStartTime = ExtDep_TimerCounter_Get();
        angleAlign.angleAlignThetaTemp = 0;//0°
        angleAlign.angleAlignth_m_ref = 0;
        angleAlign.angleAlignstep = 1;
        break;

    case 1:
        //0° 持续时间到
        if (TRUE == TimeDealy_STM_checkTimeout(angleAlign.angleAlignStartTime, ANGLE_ALIGN_PRD_3s, &err))
        {
            angleAlign.angleAlignThetaTemp += 30;

            angleAlign.angleAlignStartTime = ExtDep_TimerCounter_Get();
            angleAlign.angleAlignstep = 2;
        }
        break;

    case 2:
        if (TRUE == TimeDealy_STM_checkTimeout(angleAlign.angleAlignStartTime, ANGLE_ALIGN_PRD_0d5s, &err))
        {
            if (angleAlign.angleAlignThetaTemp >= 100)
            {
                angleAlign.angleAlignThetaTemp -= 30;
                angleAlign.angleAlignstep = 3;
            }
            else
            {
                angleAlign.angleAlignThetaTemp += 10;
            }

            angleAlign.angleAlignStartTime = ExtDep_TimerCounter_Get();
        }
        break;

    case 3:
        if (TRUE == TimeDealy_STM_checkTimeout(angleAlign.angleAlignStartTime, ANGLE_ALIGN_PRD_0d5s, &err))
        {
            if (angleAlign.angleAlignThetaTemp == 0)
            {
                angleAlign.angleAlignstep = 4;
            }
            else
            {
                angleAlign.angleAlignThetaTemp -= 10;
            }

            angleAlign.angleAlignStartTime = ExtDep_TimerCounter_Get();
        }
        break;

    case 4:
        if (TRUE == TimeDealy_STM_checkTimeout(angleAlign.angleAlignStartTime, ANGLE_ALIGN_PRD_3s, &err))
        {
            angleAlign.angleAlignth_m_ref += io->th_m;

            angleAlign.angleAlignstep = 5;

            angleAlign.angleAlignThetaTemp = 4096 - 10;

            angleAlign.angleAlignStartTime = ExtDep_TimerCounter_Get();
        }
        break;

    case 5:
        if (TRUE == TimeDealy_STM_checkTimeout(angleAlign.angleAlignStartTime, ANGLE_ALIGN_PRD_0d5s, &err))
        {
            if (angleAlign.angleAlignThetaTemp > 3996)
            {
                angleAlign.angleAlignThetaTemp -= 10;
            }
            else
            {
                angleAlign.angleAlignThetaTemp += 30;
                angleAlign.angleAlignstep = 6;
            }

            angleAlign.angleAlignStartTime = ExtDep_TimerCounter_Get();
        }
        break;

    case 6:
        if (TRUE == TimeDealy_STM_checkTimeout(angleAlign.angleAlignStartTime, ANGLE_ALIGN_PRD_0d5s, &err))
        {
            if (angleAlign.angleAlignThetaTemp == 4096)
            {
                angleAlign.angleAlignThetaTemp = 0;
                angleAlign.angleAlignstep = 7;
            }
            else
            {
                angleAlign.angleAlignThetaTemp += 10;
            }

            angleAlign.angleAlignStartTime = ExtDep_TimerCounter_Get();
        }
        break;

    case 7:
        if (TRUE == TimeDealy_STM_checkTimeout(angleAlign.angleAlignStartTime, ANGLE_ALIGN_PRD_3s, &err))
        {
            angleAlign.angleAlignth_m_ref += io->th_m;

            angleAlign.angleAlignstep = 8;

            angleAlign.angleAlignStartTime = ExtDep_TimerCounter_Get();
        }
        break;
    case 8:
        io->th_m_ref = angleAlign.angleAlignth_m_ref >> 1;
        angleAlign.angleAlignstep = 9;
        break;

    case 9:
        break;
    }
}

/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/



