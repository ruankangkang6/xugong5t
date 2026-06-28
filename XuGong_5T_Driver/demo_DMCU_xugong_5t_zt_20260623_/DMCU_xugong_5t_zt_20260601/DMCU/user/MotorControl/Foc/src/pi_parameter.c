
/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "pi_parameter.h"
#include "control.h"
#include "cfg_motor.h"
#include "function.h"
#include <math.h>
#include "foc.h"
#include "mdl_ism.h"
#include "mdl_temp.h"

#include "nvm.h"
/*************************************************************************************************************
*                                  PRIVATE DEFINES                                                          *
*************************************************************************************************************/
#define RANGE_10BIT 1023
#define CTRL_KE             (1.5f * CFG_MOTOR_ZP * CFG_MOTOR_PHI) //!< Current to torque coefficient
#define CTRL_JE             (CFG_MOTOR_JM / CFG_MOTOR_ZP)         //!< Motor inertia (electrical)
#define CTRL_TP1            (CFG_MOTOR_LQ / CFG_MOTOR_RS / 10.0f) //!< Inner control loop time constant
#define CTRL_SA             ((float32) 4)                         //!< Symmetrical optimum parameter

#define CTRL_PI_PARAM_MOTOR_TEMPER_MODE_CURRENT FALSE
/*************************************************************************************************************
*                                  PRIVATE DATA TYPES                                                       *
*************************************************************************************************************/

/*************************************************************************************************************
*                                  PRIVATE VARIABLES                                                        *
*************************************************************************************************************/

/*************************************************************************************************************
*                                  GLOBAL VARIABLES DEFINITION                                              *
*************************************************************************************************************/
// PI controller structure
CTRL_pi_S motorRPM_pi;                   //转速控制PI
CTRL_pi_S anti_shock_pi;
CTRL_pi_S spd_anti_slide_pi;        //防溜坡转速控制PI
CTRL_pi_S w_m_angleoffset_pi;
CTRL_pi_S i_q_filter_pi;
CTRL_pi_S sw_pll_pi;
CTRL_pi_S i_d_pi;
CTRL_pi_S i_q_pi;
CTRL_pi_S f_w_pi;
CTRL_pi_S fw_fa_pi;                 //超前角弱磁PI

//! System sample time
float32   CTRL_TS = CFG_CTRL_TS;
float32   CTRL_RS = CFG_MOTOR_RS;
float32   CTRL_LD = CFG_MOTOR_LD;
float32   CTRL_LQ = CFG_MOTOR_LQ;
float32   CTRL_PHI = CFG_MOTOR_PHI;
uint8     CTRL_ZP = CFG_MOTOR_ZP;
float32   CTRL_JM = CFG_MOTOR_JM;
float32   CTRL_TS_1000 = 0.001f;

/*************************************************************************************************************
*                                  PRIVATE FUNCTIONS DECLARATION                                            *
*************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief Id和Iq的KP和KI线性PI参数.
 *************************************************************************************************************
 * @param  [void]
 * @return No return value.
 * @timing 1ms
 *************************************************************************************************************
 * @exception
 *************************************************************************************************************
 * @author
 * @date   2019-05-13
 *************************************************************************************************************/
void PI_currentPar_set(uint8 mode)
{
    static float32 id_pi_a_60 = 0.0f;
    static float32 id_pi_b_60 = 0.0f;
    static float32 iq_pi_a_60 = 0.0f;
    static float32 iq_pi_b_60 = 0.0f;
    static float32 id_pi_a_150 = 0.0f;
    static float32 id_pi_b_150 = 0.0f;
    static float32 iq_pi_a_150 = 0.0f;
    static float32 iq_pi_b_150 = 0.0f;
    static float32 id_pi_a_out = 0.0f;
    static float32 id_pi_b_out = 0.0f;
    static float32 iq_pi_a_out = 0.0f;
    static float32 iq_pi_b_out = 0.0f;
    float32 i_d_pi_A_ramp = 0.03f;//0.03
    float32 i_d_pi_B_ramp = 0.0003f;//0.0003
    float32 i_q_pi_A_ramp = 0.03f;
    float32 i_q_pi_B_ramp = 0.0003f;
    float32 i_d_pi_A_step_in = 0.0f;
    float32 i_d_pi_B_step_in = 0.0f;
    float32 i_q_pi_A_step_in = 0.0f;
    float32 i_q_pi_B_step_in = 0.0f;

    float32 parameter_150To60 = 0.5f;                           //标定值
    static boolean enterNoTorModeFirstFlag = TRUE;
    sint16 motorTemperature;
    ERR_E errLocal = ERR_OK;

    motorTemperature = MDL_TEMP_getTemp(MDL_TEMP_sensor_MOTOR,&errLocal);
    if(mode == FOC_driveMode_TORQUE)
    {
        //id和iq的KP和KI参数设置,根据实际扭矩阶跃或者电流标定得到
        //对id和iq PI 重新赋值,经验公式A = 13.14*rs B = 0.1314*Ld(Lq)/rs
        i_d_pi.A = 0.4599f;
        i_d_pi.B = 0.004277f;
        i_q_pi.A = 0.4598f;
        i_q_pi.B = 0.00423f;
        enterNoTorModeFirstFlag = TRUE;
    }
    else
    {
        #if CTRL_PI_PARAM_MOTOR_TEMPER_MODE_CURRENT == TRUE
        if(enterNoTorModeFirstFlag == TRUE)
        {
            //根据温度的变化，电机的参数会有变化，为加强稳定性，对参数进行处理
            PI_updateParam(&i_d_pi);
            PI_updateParam(&i_q_pi);
            id_pi_a_60 = i_d_pi.A;
            id_pi_b_60 = i_d_pi.B;
            iq_pi_a_60 = i_q_pi.A;
            iq_pi_b_60 = i_q_pi.B;

            id_pi_a_150 = id_pi_a_60*parameter_150To60;
            id_pi_b_150 = id_pi_b_60*parameter_150To60;
            iq_pi_a_150 = iq_pi_a_60*parameter_150To60;
            iq_pi_b_150 = iq_pi_b_60*parameter_150To60;

            enterNoTorModeFirstFlag = FALSE;
        }
        else
        {;}

        if(motorTemperature > 60)
        {
            i_d_pi_B_step_in = id_pi_b_60 + (float32)(motorTemperature - 60)*((id_pi_b_150 - id_pi_b_60)/(150-60));
            i_q_pi_B_step_in = iq_pi_b_60 + (float32)(motorTemperature - 60)*((iq_pi_b_150 - iq_pi_b_60)/(150-60));

        }
        else if(motorTemperature < 50)
        {
            i_d_pi_B_step_in = id_pi_b_60;
            i_q_pi_B_step_in = iq_pi_b_60;
        }
        else
        {;}

        i_d_pi.A = MDL_CTRL_ramp(i_d_pi_A_step_in, i_d_pi.A, i_d_pi_A_ramp);
        i_d_pi.B = MDL_CTRL_ramp(i_d_pi_B_step_in, i_d_pi.B, i_d_pi_B_ramp);
        i_q_pi.A = MDL_CTRL_ramp(i_q_pi_A_step_in, i_q_pi.A, i_q_pi_A_ramp);
        i_q_pi.B = MDL_CTRL_ramp(i_q_pi_B_step_in, i_q_pi.B, i_q_pi_B_ramp);

        #else
        if(enterNoTorModeFirstFlag == TRUE)
        {
            PI_updateParam(&i_d_pi);
            PI_updateParam(&i_q_pi);
            enterNoTorModeFirstFlag = FALSE;
        }
        else
        {;}
        #endif
    }
}

/*********************************************************************************************************//**
 * @brief 线性PI参数计算.
 *************************************************************************************************************
 * @param  [void]
 * @param  [in] w_m_copy:转速
 * @param  [in] is_ref_q_copy:参考iq电流
 * @return No return value.
 * @timing 1ms
 *************************************************************************************************************
 * @exception
 *************************************************************************************************************
 * @author
 * @date   2019-05-13
 *************************************************************************************************************/
void PI_currentPar_cal(float32 *w_m_copy, float32 *is_ref_q_copy)
{
    static uint16 piChangeCnt = 0;
    static float32 i_d_pi_A = 0.266f;
    static float32 i_d_pi_B = 0.001464f;
    static float32 i_q_pi_A = 0.2663f;
    static float32 i_q_pi_B = 0.000771f;
    float32 w_m_temp = 0.0f;
    float32 is_ref_q_temp = 0.0f;
    //100ms到达指令值
    float32 i_d_pi_A_ramp = 0.03f;//0.03
    float32 i_d_pi_B_ramp = 0.0003f;//0.0003
    float32 i_q_pi_A_ramp = 0.03f;
    float32 i_q_pi_B_ramp = 0.0003f;

    //赋值
    w_m_temp = *w_m_copy;
    is_ref_q_temp = *is_ref_q_copy;

    if (piChangeCnt >= 5)//
    {
        //上车电流环PI
        sint16 speedRPM = (sint16)(w_m_temp * 30.0f / CTRL_PI);

        speedRPM = (speedRPM >= 0) ? speedRPM : -speedRPM;

        piChangeCnt = 0;

        //驱动滞环2800~3000RPM 滞环6800~700RPM
        if (is_ref_q_temp < -10.0f)
        {
            if (speedRPM >= 5000)
            {
                i_d_pi_A = 1.3;
                i_d_pi_B = 0.013;
                i_q_pi_A = 1.3;
                i_q_pi_B = 0.013;
            }
            else if ((speedRPM <= 4800) && (speedRPM >= 4000))
            {
                i_d_pi_A = 0.9;//0.8 1.2 1.1 0.9 0.8
                i_d_pi_B = 0.009;// 0.012 0.011
                i_q_pi_A = 1.1;
                i_q_pi_B = 0.011;
            }
            else if ((speedRPM <= 3800) && (speedRPM >= 3000))
            {
                i_d_pi_A = 0.7;
                i_d_pi_B = 0.007;
                i_q_pi_A = 0.7;
                i_q_pi_B = 0.007;
            }
            else if (speedRPM <= 2800)
            {
                i_d_pi_A = 0.266f;
                i_d_pi_B = 0.001464f;
                i_q_pi_A = 0.2663f;
                i_q_pi_B = 0.000771f;
            }
            else
            {
                ;
            }

        }
        //发电状态立即切换
        else if (is_ref_q_temp > -0.1f)
        {
            //发电滞环2800~3000RPM ,3800~4000rpm,4800~5000rpm
            if (speedRPM >= 5000)
            {
                i_d_pi_A = 1.0;
                i_d_pi_B = 0.01;
                i_q_pi_A = 1.0;
                i_q_pi_B = 0.01;
            }
            else if ((speedRPM <= 4800) && (speedRPM >= 4000))
            {
                i_d_pi_A = 0.8;
                i_d_pi_B = 0.008;
                i_q_pi_A = 0.8;
                i_q_pi_B = 0.008;
            }
            else if ((speedRPM <= 3800) && (speedRPM >= 3000))
            {
                i_d_pi_A = 0.5;
                i_d_pi_B = 0.005;
                i_q_pi_A = 0.5;
                i_q_pi_B = 0.005;

            }
            else if (speedRPM <= 2800)
            {
                i_d_pi_A = 0.266f;
                i_d_pi_B = 0.001464f;
                i_q_pi_A = 0.2663f;
                i_q_pi_B = 0.000771f;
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

        i_d_pi.A = MDL_CTRL_ramp(i_d_pi_A, i_d_pi.A, i_d_pi_A_ramp);
        i_d_pi.B = MDL_CTRL_ramp(i_d_pi_B, i_d_pi.B, i_d_pi_B_ramp);
        i_q_pi.A = MDL_CTRL_ramp(i_q_pi_A, i_q_pi.A, i_q_pi_A_ramp);
        i_q_pi.B = MDL_CTRL_ramp(i_q_pi_B, i_q_pi.B, i_q_pi_B_ramp);

    }
    else
    {
        piChangeCnt++;
    }
}

/*********************************************************************************************************//**
 * @brief Calculate parameters for digital realization of a PI controller.
 *************************************************************************************************************
 * @param  [in/out]       *controller - pointer to PI controller structure
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   1970-01-01
 ************************************************************************************************************/
#pragma CODE_SECTION(PI_updateParam, ".TI.ramfunc");
void PI_updateParam(CTRL_pi_S *controller)
{
    // Update PI controller parameters
    controller->B = (controller->KP * controller->TS / controller->TI);
    controller->A = (controller->KP - (0.5f * controller->B));
    // Reset digital PI controller states
    PI_ctrlReset(controller);
}

/*********************************************************************************************************//**
 * @brief Reset digital PI controller states.
 *************************************************************************************************************
 * @param  [in/out]        *controller - pointer to PI controller structure
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   1970-01-01
 ************************************************************************************************************/
#pragma CODE_SECTION(PI_ctrlReset, ".TI.ramfunc");
void PI_ctrlReset(CTRL_pi_S *controller)
{
    // Reset PI controller states
    controller->e1 = 0.0f;
    controller->u1 = 0.0f;
}

/*********************************************************************************************************//**
 * @brief Digital realization of a PI controller.
 *************************************************************************************************************
 * @param  [in]         e0         - error signal value
 * @param  [in/out]    *controller - pointer to PI controller structure
 * @return              Control action.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   1970-01-01
 ************************************************************************************************************/
#pragma CODE_SECTION(PI_update, ".TI.ramfunc");
float32 PI_update(float32 e0, CTRL_pi_S *controller)
{
    // Calculate control action
    float32 u0 = (controller->A * (e0 - controller->e1)) + (controller->B * controller->e1) + controller->u1;

    // Controller anti-wind-up
    if (u0 >= controller->UHI)
    {
        u0 = controller->UHI;
    }
    if (u0 <= controller->ULO)
    {
        u0 = controller->ULO;
    }

    // Update states
    controller->e1 = e0;
    controller->u1 = u0;

    // Return control action
    return u0;
}

/*********************************************************************************************************//**
 * @brief Function used to reset control algorithm data.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   1970-01-01
 ************************************************************************************************************/
#pragma CODE_SECTION(PI_reset, ".TI.ramfunc");
void PI_reset(void)
{
    PI_ctrlReset(&motorRPM_pi);
    PI_ctrlReset(&anti_shock_pi);
    PI_ctrlReset(&spd_anti_slide_pi);
    PI_ctrlReset(&i_d_pi);
    PI_ctrlReset(&i_q_pi);
    PI_ctrlReset(&f_w_pi);
    PI_ctrlReset(&w_m_angleoffset_pi);
    PI_ctrlReset(&fw_fa_pi);

}

#pragma CODE_SECTION(PI_ParamInit, ".TI.ramfunc");
void PI_ParamInit(void)
{
    // Motor (mechanical) speed
    // in:  motor mechanical speed tracking error
    // out: torque reference
    motorRPM_pi.KP = (2.0f*(CTRL_JM / CTRL_TP1) / (CTRL_SA * CTRL_KE));
    motorRPM_pi.TI = ((CTRL_SA * CTRL_SA) * CTRL_TP1);
    motorRPM_pi.TS = CTRL_TS;
    motorRPM_pi.ULO = -CFG_MOTOR_T_MAX;//-450.0f
    motorRPM_pi.UHI = CFG_MOTOR_T_MAX;//+450.0f

    //防溜坡PI调节
    spd_anti_slide_pi.KP = (2.0f*(CTRL_JM / CTRL_TP1) / (CTRL_SA * CTRL_KE));
    spd_anti_slide_pi.TI = ((CTRL_SA * CTRL_SA) * CTRL_TP1);
    spd_anti_slide_pi.TS = CTRL_TS;
    spd_anti_slide_pi.ULO = -3500.0f;//-450.0f
    spd_anti_slide_pi.UHI = +3500.0f;//+450.0f

    //输出电流
    w_m_angleoffset_pi.KP = (2.0f*(CTRL_JM / CTRL_TP1) / (CTRL_SA * CTRL_KE));
    w_m_angleoffset_pi.TI = ((CTRL_SA * CTRL_SA) * CTRL_TP1);
    w_m_angleoffset_pi.TS = CTRL_TS_1000;
    w_m_angleoffset_pi.ULO = -50.0f;//-450.0f
    w_m_angleoffset_pi.UHI = +50.0f;//+450.0f

    //加入防抖PI参数
    anti_shock_pi.KP = (2.0f*(CTRL_JM / CTRL_TP1) / (CTRL_SA * CTRL_KE));
    anti_shock_pi.TI = ((CTRL_SA * CTRL_SA) * CTRL_TP1);
    anti_shock_pi.TS = CTRL_TS;
    anti_shock_pi.ULO = -10.0f;//-450.0f
    anti_shock_pi.UHI = +10.0f;//+450.0f

    //d轴电流
    i_d_pi.KP = (10.0f * CTRL_RS);
    i_d_pi.TI = (CTRL_LD / CTRL_RS);
    i_d_pi.TS = CTRL_TS;
    i_d_pi.ULO = -CFG_V_DC_MAX;
    i_d_pi.UHI = +CFG_V_DC_MAX;

    ////q轴电流
    i_q_pi.KP = (10.0f * CTRL_RS);
    i_q_pi.TI = (CTRL_LQ / CTRL_RS);
    i_q_pi.TS = CTRL_TS;
    i_q_pi.ULO = -CFG_V_DC_MAX;
    i_q_pi.UHI = +CFG_V_DC_MAX;

    //输出零位补偿值
    i_q_filter_pi.KP = (10.0f * CTRL_RS);
    i_q_filter_pi.TI = (CTRL_LQ / CTRL_RS);
    i_q_filter_pi.TS = CTRL_TS_1000;
    i_q_filter_pi.ULO = -10;//旋变10个码值
    i_q_filter_pi.UHI = +10;

    //弱磁PI
    f_w_pi.KP = (28.0f * CTRL_RS);
    f_w_pi.TI = (CTRL_LD / CTRL_RS);
    f_w_pi.TS = CTRL_TS;
    f_w_pi.ULO = -CFG_Field_Weakening_id_threshold;//-CFG_Field_Weakening_id_threshold,-50
    f_w_pi.UHI = 0;//CFG_Field_Weakening_id_threshold,50

    //超前角弱磁PI
    fw_fa_pi.KP = (28.0f * CTRL_RS);
    fw_fa_pi.TI = (CTRL_LD / CTRL_RS);
    fw_fa_pi.TS = CTRL_TS;
    fw_fa_pi.ULO = -8190;   // 32767/4
    fw_fa_pi.UHI = 0;

    //锁相环PI
    sw_pll_pi.KP = (10.0f * CTRL_RS);
    sw_pll_pi.TI = (CTRL_LD / CTRL_RS);
    sw_pll_pi.TS = CTRL_TS;
    sw_pll_pi.ULO = -5027.0f;    //输出rad/s 旋变角速度
    sw_pll_pi.UHI = 5027.0f;
}
/*********************************************************************************************************//**
 * @brief Function used to initialise control algorithm data.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   1970-01-01
 ************************************************************************************************************/
#pragma CODE_SECTION(PI_init, ".TI.ramfunc");
void PI_init(void)
{
    #if 0
    // Motor (mechanical) speed
    // in:  motor mechanical speed tracking error
    // out: torque reference
    motorRPM_pi = (CTRL_pi_S) {
        .KP = (2.0f*(CTRL_JM / CTRL_TP1) / (CTRL_SA * CTRL_KE)),
//            .TI = (powf(CTRL_SA, 2.0f) * CTRL_TP1),
            .TI = ((CTRL_SA * CTRL_SA) * CTRL_TP1),
            .TS = CTRL_TS,
            .ULO = -450.0f,//-450.0f
            .UHI = +450.0f//+450.0f
    };
    //防溜坡PI调节
    spd_anti_slide_pi = (CTRL_pi_S) {
        .KP = (2.0f*(CTRL_JM / CTRL_TP1) / (CTRL_SA * CTRL_KE)),
//            .TI = (powf(CTRL_SA, 2.0f) * CTRL_TP1),
            .TI = ((CTRL_SA * CTRL_SA) * CTRL_TP1),
            .TS = CTRL_TS,
            .ULO = -3500.0f,//-450.0f
            .UHI = +3500.0f//+450.0f
    };
    //输出电流
    w_m_angleoffset_pi = (CTRL_pi_S) {
        .KP = (2.0f*(CTRL_JM / CTRL_TP1) / (CTRL_SA * CTRL_KE)),
//            .TI = (powf(CTRL_SA, 2.0f) * CTRL_TP1),
            .TI = ((CTRL_SA * CTRL_SA) * CTRL_TP1),
            .TS = CTRL_TS_1000,
            .ULO = -50.0f,//-450.0f
            .UHI = +50.0f//+450.0f
    };

    //加入防抖PI参数
    anti_shock_pi = (CTRL_pi_S) {
        .KP = (2.0f*(CTRL_JM / CTRL_TP1) / (CTRL_SA * CTRL_KE)),
//            .TI = (powf(CTRL_SA, 2.0f) * CTRL_TP1),
            .TI = ((CTRL_SA * CTRL_SA) * CTRL_TP1),
            .TS = CTRL_TS,
            .ULO = -10.0f,//-450.0f
            .UHI = +10.0f//+450.0f
    };

    //d轴电流
    i_d_pi = (CTRL_pi_S)
    {
        .KP = (10.0f * CTRL_RS),
            .TI = (CTRL_LD / CTRL_RS),
            .TS = CTRL_TS,
            .ULO = -CFG_V_DC_MAX,
            .UHI = +CFG_V_DC_MAX
    };

    ////q轴电流
    i_q_pi = (CTRL_pi_S)
    {
        .KP = (10.0f * CTRL_RS),
            .TI = (CTRL_LQ / CTRL_RS),
            .TS = CTRL_TS,
            .ULO = -CFG_V_DC_MAX,
            .UHI = +CFG_V_DC_MAX
    };

    //输出零位补偿值
    i_q_filter_pi = (CTRL_pi_S)
    {
        .KP = (10.0f * CTRL_RS),
            .TI = (CTRL_LQ / CTRL_RS),
            .TS = CTRL_TS_1000,
            .ULO = -10,//旋变10个码值
            .UHI = +10
    };

    //弱磁PI
    f_w_pi = (CTRL_pi_S)
    {
        .KP = (28.0f * CTRL_RS),
            .TI = (CTRL_LD / CTRL_RS),
            .TS = CTRL_TS,
            .ULO = -CFG_Field_Weakening_id_threshold,//-CFG_Field_Weakening_id_threshold,-50
            .UHI = 0//CFG_Field_Weakening_id_threshold,50
    };

    //超前角弱磁PI
    fw_fa_pi = (CTRL_pi_S)
    {
        .KP = (28.0f * CTRL_RS),
            .TI = (CTRL_LD / CTRL_RS),
            .TS = CTRL_TS,
            .ULO = -8190,   // 32767/4
            .UHI = 0
    };

    //锁相环PI
    sw_pll_pi = (CTRL_pi_S)
    {
        .KP = (10.0f * CTRL_RS),
            .TI = (CTRL_LD / CTRL_RS),
            .TS = CTRL_TS,
            .ULO = -5027.0f,    //输出rad/s 旋变角速度
            .UHI = 5027.0f,
    };
#endif

    PI_ParamInit();

    // Initialize PI controller parameters
    PI_updateParam(&motorRPM_pi);
    motorRPM_pi.A = ptMotPara->kpLoSpd;
    motorRPM_pi.B = ptMotPara->KiLoSpd;

    PI_updateParam(&anti_shock_pi);
    PI_updateParam(&spd_anti_slide_pi);
    //w_m_pi.B = w_m_pi.B * 2;
    PI_updateParam(&i_d_pi);
    PI_updateParam(&i_q_pi);
    PI_updateParam(&f_w_pi);
    PI_updateParam(&w_m_angleoffset_pi);
    PI_updateParam(&i_q_filter_pi);
    //弱磁环只要积分
    //f_w_pi.A = 0.0f;
    PI_updateParam(&sw_pll_pi);
    PI_updateParam(&fw_fa_pi);

    CTRL_TS = CFG_CTRL_TS;
    CTRL_RS = CFG_MOTOR_RS;
    CTRL_LD = CFG_MOTOR_LD;
    CTRL_LQ = CFG_MOTOR_LQ;
    CTRL_PHI = CFG_MOTOR_PHI;
    CTRL_ZP = CFG_MOTOR_ZP;
}

/*********************************************************************************************************//**
 * @brief Function used to get control parameter.
 *************************************************************************************************************
 * @param  [in]
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   1970-01-01
 ************************************************************************************************************/
#pragma CODE_SECTION(PI_getCtrlParam, ".TI.ramfunc");
void PI_getCtrlParam(void * param1, void * param2)
{
    Ctrl_ParamSet_S * ctrlParam = (Ctrl_ParamSet_S *) param1;
    CTRL_io_S * io              = (CTRL_io_S *) param2;

    //电机参数赋值
    if (ctrlParam->CtrlMotorParam_SetFlag == TRUE)
    {
        //! System sample time
        CTRL_TS = 1.0f / (float32)(ctrlParam->PwmFreq);
        CTRL_RS = ctrlParam->Rs;
        CTRL_LD = ctrlParam->Ld;
        CTRL_LQ = ctrlParam->Lq;
        CTRL_PHI = ctrlParam->Phi;
        //CTRL_ZP  = 1/io->Parameter.;
        //CTRL_JM  = 1/io->Parameter.;

        ctrlParam->CtrlMotorParam_SetFlag = FALSE; //复位
    }
    else
    {
        ;
    }

    //电流环参数
    if (ctrlParam->CtrlKpKi_CC_SetFlag == TRUE)
    {
        i_d_pi.A = ctrlParam->idkp_cl;
        i_d_pi.B = ctrlParam->idki_cl;
        i_q_pi.A = ctrlParam->iqkp_cl;
        i_q_pi.B = ctrlParam->iqki_cl;

        ctrlParam->CtrlKpKi_CC_SetFlag = FALSE; //复位
    }
    else
    {
        ;
    }

    //速度环参数，弱磁环参数
    if (ctrlParam->CtrlKpKi_SCFW_SetFlag == TRUE)
    {
        motorRPM_pi.A = ctrlParam->kp_sl;
        motorRPM_pi.B = ctrlParam->ki_sl;
        f_w_pi.A = ctrlParam->kp_fw;
        f_w_pi.B = ctrlParam->ki_fw;
//        io->deathComp = ctrlParam->uszerocom;

        ctrlParam->CtrlKpKi_SCFW_SetFlag = FALSE; //复位
    }
    else
    {

    }

}

/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
