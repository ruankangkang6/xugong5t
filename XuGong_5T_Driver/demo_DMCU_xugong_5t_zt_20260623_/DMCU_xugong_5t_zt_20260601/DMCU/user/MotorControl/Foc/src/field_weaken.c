/*
 * field_weaken.c
 *
 *  Created on: 2021年8月30日
 *      Author: admin
 */

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "field_weaken.h"
#include "pi_parameter.h"
#include "function.h"
#include "control.h"
#include <math.h>
#include "function.h"
#include "cfg_motor.h"
#include "mdl_ism.h"

/*************************************************************************************************************
 *                                  PRIVATE DEFINES                                                          *
 *************************************************************************************************************/
#define FIELD_WEAKEN_PI FALSE                               //PI方法
#define FIELD_WEAKEN_APPROXMATE TRUE                        //逐渐逼近 好
#define FIELD_WEAKEN_FORWARD_ANGLE FALSE                    //超前角弱磁 可以
#define FIELD_WEAKEN_FORWARD_ANGLE_APPROXMATE FALSE         //逐渐逼近超前角弱磁
#define FIELD_WEAKEN_CURRENT_STEP_FACTOR 0.04f/710.f        //电流步进因子，利用最大电流值来计算电流步进值 710/0.04f 565/0.02f
/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES                                                       *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE VARIABLES                                                        *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION                                              *
 *************************************************************************************************************/


/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION                                            *
 *************************************************************************************************************/


/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DEFINITION                                              *
 *************************************************************************************************************/
/*********************************************************************************************************//**
* @brief 弱磁环处理.
*************************************************************************************************************
* @param  [out] ThetaCmp 补偿后的电角度值
* @param  [in] SpeedRadFb rad/s TimeGap us theta electrical angle [0 1023]
* @return No return value.
*************************************************************************************************************
* @exception
*************************************************************************************************************
* @author
* @date   2019-05-13
*************************************************************************************************************/
uint8 FILED_WEAKEN_FLAG = 0;
#pragma CODE_SECTION(Field_weakenHandle, ".TI.ramfunc");
void Field_weakenHandle(void* controlValue)
{
    CTRL_io_S * ctrlParam = (CTRL_io_S *)controlValue;
    static boolean field_weak_flag = FALSE;
    boolean field_weak_resetFlag = FALSE;
    float32 field_weak_id = 0.0f;
    sint32 field_weak_factor = 950;//0.95
    static sint32 field_weak_factor_out = 950;//0.95
    float32 field_weak_factor_float = 0.95;
    uint16 field_weak_factor_step = 1;
    sint32 field_weak_factor_lowLimit = 950;
    sint32 field_weak_factor_highLimit = 1150;

    float32 iFW_margin = (1 / CTRL_SQRT3) * field_weak_factor_float;//0.95
    float32 modul_ratio_temp = 0.0f;
    float32 field_weakening_id_temp = 0.0f;
    float32 v_dc_temp = 0.0f;
    float32 ud_ref_temp = 0.0f;
    float32 uq_ref_temp = 0.0f;
    float32 us_ref_temp = 0.0f;
    float32 is_ref_d_temp = 0.0f;
    float32 is_ref_q_temp = 0.0f;
    float32 is_ref_sum = 0.0f;
    float32 is_ref_squareSum = 0.0f;
    static uint8 enter_cnt = 0;
    static uint8 leave_cnt = 0;
    uint8 enter_cnt_trsh = 5;
    uint8 leave_cnt_trsh = 20;//5
    static float32 id_ref_enter = 0.0f;
    uint8 id_filedWeaken_stepNum = 100;
    float32 id_filedWeaken_step = 0.0f;
    static float32 id_ref_sumBuffer = 0.0f;
    uint16 modul_ratio_EnterThre = 970;//970
    uint16 modul_ratio_LeaveThre = 930;//930
    float32 debouce_factor = 0.0115f;

    modul_ratio_temp = ctrlParam->modul_ratio_observ;
    field_weakening_id_temp = ctrlParam->field_weakening_id;
    v_dc_temp = ctrlParam->v_dc;
    ud_ref_temp = ctrlParam->ud_ref;
    uq_ref_temp = ctrlParam->uq_ref;
    us_ref_temp = ctrlParam->voltageRefMag;
    //is_ref_d_temp = ctrlParam->uq_ref;
    is_ref_d_temp = ctrlParam->is_ref_d;
    is_ref_q_temp = ctrlParam->is_ref_q;
    field_weak_factor = ctrlParam->module_ratio_cal;

    if(field_weak_factor > 1150)
    {
        field_weak_factor = 1150;
    }
    else if(field_weak_factor < 950)
    {
        field_weak_factor = 950;
    }
    else {;}
    field_weak_factor_out = MDL_ISM_ramp(field_weak_factor,field_weak_factor_out,field_weak_factor_step,field_weak_factor_lowLimit,field_weak_factor_highLimit);
    modul_ratio_EnterThre = field_weak_factor_out + 20;
    modul_ratio_LeaveThre = field_weak_factor_out - 20;
    field_weak_factor_float = (float32)field_weak_factor_out * 0.001f;
    iFW_margin = (1 / CTRL_SQRT3) * field_weak_factor_float;

    is_ref_squareSum = ctrlParam->is_ref_d * ctrlParam->is_ref_d + ctrlParam->is_ref_q * ctrlParam->is_ref_q;
    is_ref_sum = sqrt(is_ref_squareSum);
    //弱磁滞环
    if (modul_ratio_temp <= modul_ratio_LeaveThre)
    {
        enter_cnt = 0;
        if(leave_cnt > leave_cnt_trsh)//5
        {
            field_weak_flag = FALSE;
            FILED_WEAKEN_FLAG = FALSE;
        }
        else
        {
            leave_cnt++;
        }
    }
    else if (modul_ratio_temp >= modul_ratio_EnterThre)
    {
        leave_cnt = 0;
        if(enter_cnt > enter_cnt_trsh)
        {
            field_weak_flag = TRUE;
            FILED_WEAKEN_FLAG = TRUE;
            id_ref_enter = is_ref_d_temp;
        }
        else
        {
            enter_cnt++;
        }
    }
    else
    {
        ;
    }

    if (FILED_WEAKEN_FLAG == TRUE)//field_weak_flag
    {
        //弱磁
        float32 field_weak_VoltRef = v_dc_temp * iFW_margin;
        //float32 field_weak_Voltfdb = sqrt(ud_ref_temp * ud_ref_temp + uq_ref_temp * uq_ref_temp);
        float32 field_weak_Voltfdb = us_ref_temp;
    #if FIELD_WEAKEN_PI == TRUE
        f_w_pi.A = 0.0f;
        f_w_pi.B = 0.01f;
        CTRL_PI_UPDATE(f_w_pi, field_weak_VoltRef, field_weak_Voltfdb, field_weak_id);
        //id_filedWeaken_step = field_weak_id/id_filedWeaken_stepNum;
        //id_filedWeaken_step = id_filedWeaken_step < -2.0f ? -2.0f : id_filedWeaken_step;
        //TODO :THINK
        //id_ref_sumBuffer += id_filedWeaken_step;
        id_ref_sumBuffer = field_weak_id;
        //135-179,最多给定0.2915倍，弱磁阶段需给定135度角，然后自调节
        // if(id_ref_sumBuffer < -0.2915f*is_ref_sum)
        // {
        //  id_ref_sumBuffer = -0.2915f*is_ref_sum;
        // }
        if(id_ref_sumBuffer < -is_ref_sum)
        {
            id_ref_sumBuffer = -is_ref_sum;
        }
        else if(id_ref_sumBuffer > 0.0f)
        {
            id_ref_sumBuffer = 0.0f;
        }
        else{;}
        is_ref_d_temp = is_ref_d_temp + id_ref_sumBuffer;
    #endif

    #if FIELD_WEAKEN_FORWARD_ANGLE == TRUE
        float32 is_sum = 0.0f;
        sint16 theta = 0;
        sint16 field_weak_theta = 0;
        sint16 table_index = 0;
        sint32 SinTheta = 0;        // sin值
        sint32 CosTheta = 0;        // cos值

        is_sum = ctrlParam->is_refSum;
        is_sum = is_ref_sum;
        theta = ctrlParam->thetaCmd;
        fw_fa_pi.A = 0.0f;
        fw_fa_pi.B = 2.0f;//0.01f 100 200 10.0f 2.0fbest
        CTRL_PI_UPDATE(fw_fa_pi, field_weak_VoltRef, field_weak_Voltfdb, field_weak_theta);
        theta -= field_weak_theta;
        if(theta > 16383)//180
        {
            theta = 16383;
        }
        else if(theta < 8192)//90
        {
            theta = 8192;
        }
        else{;}
        table_index = theta >> 5;
        SinTheta = CTRL_SIN_LUT_FIX_POINT(table_index);
        CosTheta = CTRL_COS_LUT_FIC_POINT(table_index);
        is_ref_q_temp = (float32)((sint32)is_sum * SinTheta >> 15);
        is_ref_d_temp = (float32)((sint32)is_sum * CosTheta >> 15);

    #endif

    //135°-179，也就是0.707 - 0.9985 0.2915 100等分，0.002915 * imax。加入700A step=2
    #if FIELD_WEAKEN_APPROXMATE == TRUE
        uint32 id_approximaStepNum = 100;//100;
        float32 id_approximaStep = 0.04;//步长需调 0.02 0.01
        float32 value_cos179 = 0.9985f;
        float32 value_cos135 = 0.707f;
        float32 value_cos90 = 0.0f;
        float32 value_debounce = 0.0f;

        id_approximaStep = CFG_is_Max*FIELD_WEAKEN_CURRENT_STEP_FACTOR;
        id_approximaStepNum = ((value_cos179 - value_cos135)*CFG_is_Max)/id_approximaStep;//((value_cos179 - value_cos135)*is_ref_sum)/id_approximaStep;
        float32  id_step = (-value_cos179*is_ref_sum - is_ref_d_temp)/id_approximaStepNum;
        //debouce_factor = ((is_ref_sum/200) > 1.0f)?0.0115:(0.00575*(1+is_ref_sum/200));
        debouce_factor = 0.0115;
        value_debounce = v_dc_temp* (1 / CTRL_SQRT3) * debouce_factor;//1.15*0.01
        if((field_weak_VoltRef-field_weak_Voltfdb)>value_debounce)
        {
            id_ref_sumBuffer = id_ref_sumBuffer - id_step;
        }
        else if((field_weak_VoltRef-field_weak_Voltfdb)<-value_debounce)
        {
            id_ref_sumBuffer = id_ref_sumBuffer + id_step;
        }
        else
        {
            ;
        }
        if(id_ref_sumBuffer < -is_ref_sum)
        {
            id_ref_sumBuffer = -is_ref_sum;
        }
        else if(id_ref_sumBuffer > 0.0f)
        {
            id_ref_sumBuffer = 0.0f;
        }
        else{;}
        is_ref_d_temp = is_ref_d_temp + id_ref_sumBuffer;
    #endif

    #if FIELD_WEAKEN_FORWARD_ANGLE_APPROXMATE == TRUE
        uint16 theta_approximaStepNum = 100;
        float32 theta_approximaStep = 0.91;//步长0.1°，1ms 1度 9.1 91
        float32 value_179 = 16292.0f;//(179/180)*16383
        float32 value_135 = 12287.0f;//(135/180)*16383
        float32 value_90 = 8191.5f;//(90/180)*16383
        float32 value_debounce = 0.0f;
        static float32 theta_ref_sumBuffer = 0.0f;
        float32 is_sum = 0.0f;
        sint16 theta = 0;
        sint16 table_index = 0;
        sint32 SinTheta = 0;        // sin值
        sint32 CosTheta = 0;        // cos值

        is_sum = ctrlParam->is_refSum;
        is_sum = is_ref_sum;
        theta = ctrlParam->thetaCmd;

        theta_approximaStepNum = ((value_179 - value_135))/theta_approximaStep;
        float32  theta_step = ((value_179 - theta))/theta_approximaStepNum;
        value_debounce = v_dc_temp* (1 / CTRL_SQRT3) * 0.0115;//1.15*0.01
        if((field_weak_VoltRef-field_weak_Voltfdb)>value_debounce)
        {
            theta_ref_sumBuffer = theta_ref_sumBuffer - theta_step;
        }
        else if((field_weak_VoltRef-field_weak_Voltfdb)<-value_debounce)
        {
            theta_ref_sumBuffer = theta_ref_sumBuffer + theta_step;
        }
        else
        {
            ;
        }
        theta = theta + theta_ref_sumBuffer;
        if(theta > 16383)//180
        {
            theta = 16383;
        }
        else if(theta < 8192)//90
        {
            theta = 8192;
        }
        else{;}
        table_index = theta >> 5;
        SinTheta = CTRL_SIN_LUT_FIX_POINT(table_index);
        CosTheta = CTRL_COS_LUT_FIC_POINT(table_index);
        is_ref_q_temp = (float32)((sint32)is_sum * SinTheta >> 15);
        is_ref_d_temp = (float32)((sint32)is_sum * CosTheta >> 15);
    #endif

        is_ref_d_temp = (is_ref_d_temp) > 0.0 ? 0.0 : is_ref_d_temp;
        //一般弱磁阶段最大弱磁角度不会真的到180，比初始角度大
        if(is_ref_d_temp <= -1.0f*is_ref_sum)//179° -0.9985
        {
            is_ref_d_temp = -1.0f*is_ref_sum;
        }
        else if(is_ref_d_temp >= id_ref_enter)
        {
            is_ref_d_temp = id_ref_enter;
        }
        else
        {;}

        if (field_weak_resetFlag == FALSE)
        {
            field_weak_resetFlag = TRUE; //只执行一次，退出弱磁后，pi所有参数清零
        }
    }
    else
    {
        if (field_weak_resetFlag == TRUE)
        {
            // 复位PI控制器
            PI_ctrlReset(&f_w_pi);

            field_weak_resetFlag = FALSE;
        }
        else
        {
            ;
        }
    }

    if((is_ref_d_temp <= -is_ref_sum))
    {
        is_ref_d_temp = -is_ref_sum;
        is_ref_q_temp = 0.0f;
    }
    else
    {
        is_ref_q_temp = sqrt(is_ref_sum * is_ref_sum - is_ref_d_temp * is_ref_d_temp);
        is_ref_q_temp = (ctrlParam->is_ref_q > 0.0f) ? is_ref_q_temp : -is_ref_q_temp;//ctrlParam->is_ref_q ctrlParam->is_refSum
    }

    field_weakening_id_temp = field_weak_id * 10;               //观测使用
    ctrlParam->field_weakening_id = field_weakening_id_temp;
    //ctrlParam->uq_ref = is_ref_d_temp;
    ctrlParam->is_ref_d = is_ref_d_temp;
    ctrlParam->is_ref_q = is_ref_q_temp;

}
