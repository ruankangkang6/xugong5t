/*********************************************************************************************************//*
 * @file    mdl_lowpass_flt.c                                                                               *
 * @author                                                                                                *
 * @brief   Module low passfilter file.                                                                     *
 ************************************************************************************************************/


/*************************************************************************************************************
 *                                  INCLUDE FILES
 ************************************************************************************************************/

#include "mdl_lowpass_flt.h"
#include "control.h"
#include "function.h"

/*************************************************************************************************************
 *                                  PRIVATE DEFINES
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE VARIABLES
 ************************************************************************************************************/
MDL_LOWPASS_FLT_S i_d_flt, i_q_flt;
MDL_LOWPASS_FLT_S i_q_angleoffset_flt;
MDL_LOWPASS_FLT_S v_dc_flt;
MDL_LOWPASS_FLT_S v_lowdc_flt;
MDL_LOWPASS_FLT_S module_temp_A_flt;
MDL_LOWPASS_FLT_S module_temp_B_flt;
MDL_LOWPASS_FLT_S module_temp_C_flt;
MDL_LOWPASS_FLT_S motor_temp_1_flt;
MDL_LOWPASS_FLT_S motor_temp_2_flt;
MDL_LOWPASS_FLT_S modulRatio_flt;       //调制百分比
MDL_LOWPASS_FLT_S modulRatio_flt_observ;//调制百分比
MDL_LOWPASS_FLT_S Voltage_MUX_OUT_ADC_flt;
MDL_LOWPASS_FLT_S Voltage_P_KL30_flt;
MDL_LOWPASS_FLT_S Voltage_VCC_13V_flt;
MDL_LOWPASS_FLT_S Voltage_VCCA_flt;
MDL_LOWPASS_FLT_S Voltage_VAUX_flt;
MDL_LOWPASS_FLT_S i_a_flt;
MDL_LOWPASS_FLT_S i_b_flt;
MDL_LOWPASS_FLT_S i_c_flt;
MDL_LOWPASS_FLT_S udOut_flt;
MDL_LOWPASS_FLT_S uqOut_flt;
MDL_LOWPASS_FLT_S power_flt;//调制百分比

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION
 ************************************************************************************************************/
extern uint16 FreqIn;
extern float32 CtrlPeriod;

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DEFINITION
 ************************************************************************************************************/

/*********************************************************************************************************//**
 * @brief Reset digital filter states.
 *************************************************************************************************************
 * @param  [in/out]        *filter - pointer to digital filter structure
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author marko.gulin
 * @date   1970-01-01
 ************************************************************************************************************/
void MDL_LOWPASS_FLT_Reset(MDL_LOWPASS_FLT_S *filter)
{
    // Reset digital filter states
    filter->u1 = 0.0f;
    filter->y1 = 0.0f;
}

/*********************************************************************************************************//**
 * @brief Calculate parameters for digital realization of a digital filter.
 *************************************************************************************************************
 * @param  [in/out]        *filter - pointer to digital filter structure
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author marko.gulin
 * @date   1970-01-01
 ************************************************************************************************************/
void MDL_LOWPASS_FLT_Param(MDL_LOWPASS_FLT_S *filter)
{
    // Update digital filter parameter
    //filter->KY = expf(-filter->WF * filter->TS);
    //filter->KU = filter->K * (1.0f - filter->KY);

    //低通滤波算法更改
    float32 WcTs=filter->WF * filter->TS;

    filter->KU = WcTs / (1.0f + WcTs);
    filter->KY = 1.0f - filter->KU;

    // Reset digital filter states
    MDL_LOWPASS_FLT_Reset(filter);
}

/*********************************************************************************************************//**
 * @brief Calculate parameters for digital realization of a digital filter in new way.
 *************************************************************************************************************
 * @param  [in/out]        *filter - pointer to digital filter structure
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author marko.gulin
 * @date   1970-01-01
 ************************************************************************************************************/
void MDL_LOWPASS_FLT_ParamNew(MDL_LOWPASS_FLT_S *filter)
{
    // Update digital filter parameter
    float32 fBuffer=filter->fc + filter->fs;

    filter->KU = filter->fc / fBuffer;
    filter->KY = 1.0f - filter->KU;

    // Reset digital filter states
    MDL_LOWPASS_FLT_Reset(filter);
}

/*********************************************************************************************************//**
 * @brief Digital realization of a first-order digital filter.
 *************************************************************************************************************
 * @param  [in]         u0     - parameter 1
 * @param  [in/out]    *filter - pointer to digital filter structure
 * @return              Filtered value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author marko.gulin
 * @date   1970-01-01
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_LOWPASS_FLT_Update, ".TI.ramfunc");
float32 MDL_LOWPASS_FLT_Update(float32 u0, MDL_LOWPASS_FLT_S *filter)
{
    // Update states
    filter->u1 = u0;

    // Update digital filter
    float32 y0 = (filter->KU * filter->u1) + (filter->KY * filter->y1);

    filter->y1 = y0;

    // Return filtered value
    return y0;
}

/*********************************************************************************************************//**
 * @brief 滤波实体初始化.
 *************************************************************************************************************
 * @param  [out]    none
 * @param  [in] none
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author 
 * @date   
 ************************************************************************************************************/
void MDL_LOWPASS_FLT_init(void)
{
    //static boolean VDC_initialized = FALSE;
    static boolean temp_initialized = FALSE;
    static boolean Current_initialized = FALSE;

    // 初始化滤波器
    v_dc_flt = (MDL_LOWPASS_FLT_S)
    {
        .K  = 1.0f,
        .WF = CTRL_2PI * 100.0f,  //截止频率原来是2000.0f
        .TS = lOWPASS_TS
    };
    MDL_LOWPASS_FLT_Param(&v_dc_flt);

    //增加慢电压滤波
    v_lowdc_flt = (MDL_LOWPASS_FLT_S)
    {
        .K  = 1.0f,
        .WF = CTRL_2PI * 3.0f,  //截止频率333ms
        .TS = lOWPASS_TS
    };
    MDL_LOWPASS_FLT_Param(&v_lowdc_flt);

    //用于弱磁控制
    modulRatio_flt = (MDL_LOWPASS_FLT_S)  //调制比
    {
        .K  = 1.0f,
        .WF = CTRL_2PI * 1000.0f,
        .TS = lOWPASS_TS,
    };
    MDL_LOWPASS_FLT_Param(&modulRatio_flt);

    //用于界面观测
    modulRatio_flt_observ = (MDL_LOWPASS_FLT_S)  //调制比
    {
        .K  = 1.0f,
        .WF = CTRL_2PI * 10.0f,//100.0f 50 30 10.0f
        .TS = lOWPASS_TS,
    };
    MDL_LOWPASS_FLT_Param(&modulRatio_flt_observ);

    // DQ filter
    i_d_flt = (MDL_LOWPASS_FLT_S)
    {
        .K  = 1.0f,
        .WF = CTRL_2PI * 10.0f,    //3000.0f
        .TS = lOWPASS_TS
    };
    MDL_LOWPASS_FLT_Param(&i_d_flt);

    i_q_flt = (MDL_LOWPASS_FLT_S)
    {
        .K  = 1.0f,
        .WF = CTRL_2PI * 10.0f,    //3000.0f
        .TS = lOWPASS_TS
    };
    MDL_LOWPASS_FLT_Param(&i_q_flt);

    //增加零位辨识iq滤波实体
    i_q_angleoffset_flt= (MDL_LOWPASS_FLT_S)
    {
        .K  = 1.0f,
        .WF = CTRL_2PI * 10.0f,  //100.0f
        .TS = lOWPASS_TS
    };
    MDL_LOWPASS_FLT_Param(&i_q_angleoffset_flt);

    //低压采样低通滤波
    Voltage_MUX_OUT_ADC_flt = (MDL_LOWPASS_FLT_S)
    {
        .K  = 1.0f,
        .WF = CTRL_2PI * 10.0f,
        .TS = lOWPASS_TS,
    };
    MDL_LOWPASS_FLT_Param(&Voltage_MUX_OUT_ADC_flt);

    Voltage_P_KL30_flt = (MDL_LOWPASS_FLT_S)
    {
        .K  = 1.0f,
        .WF = CTRL_2PI * 10.0f,
        .TS = lOWPASS_TS,
    };
    MDL_LOWPASS_FLT_Param(&Voltage_P_KL30_flt);

    Voltage_VCC_13V_flt = (MDL_LOWPASS_FLT_S)
    {
        .K  = 1.0f,
        .WF = CTRL_2PI * 10.0f,
        .TS = lOWPASS_TS,
    };
    MDL_LOWPASS_FLT_Param(&Voltage_VCC_13V_flt);

    Voltage_VCCA_flt = (MDL_LOWPASS_FLT_S)
    {
        .K  = 1.0f,
        .WF = CTRL_2PI * 10.0f,
        .TS = lOWPASS_TS,
    };
    MDL_LOWPASS_FLT_Param(&Voltage_VCCA_flt);

    Voltage_VAUX_flt = (MDL_LOWPASS_FLT_S)
    {
        .K  = 1.0f,
        .WF = CTRL_2PI * 10.0f,
        .TS = lOWPASS_TS,
    };
    MDL_LOWPASS_FLT_Param(&Voltage_VAUX_flt);

    udOut_flt = (MDL_LOWPASS_FLT_S)
    {
        .K  = 1.0f,
        .WF = CTRL_2PI * 10.0f,
        .TS = FOC_MAIN_HANDLE_TS,
    };
    MDL_LOWPASS_FLT_Param(&udOut_flt);

    uqOut_flt = (MDL_LOWPASS_FLT_S)
    {
        .K  = 1.0f,
        .WF = CTRL_2PI * 10.0f,
        .TS = FOC_MAIN_HANDLE_TS,
    };
    MDL_LOWPASS_FLT_Param(&uqOut_flt);

    //用于界面观测
    power_flt = (MDL_LOWPASS_FLT_S)  //调制比
    {
        .K  = 1.0f,
        .WF = CTRL_2PI * 10.0f,//100.0f 50 30 10.0f
        .TS = lOWPASS_TS,
    };
    MDL_LOWPASS_FLT_Param(&power_flt);

    //温度低通滤波
    if(temp_initialized == FALSE)
    {
        module_temp_A_flt = (MDL_LOWPASS_FLT_S)
        {
            .K  = 1.0f,
            .WF = CTRL_2PI * 2.0f,//2.0f
            .TS = lOWPASS_TS,//lOWPASS_TS
            .fs = MDL_TEMP_HAND_FRE,
            .fc = 50.0f,//100.0f
        };
        MDL_LOWPASS_FLT_ParamNew(&module_temp_A_flt);

        module_temp_B_flt = (MDL_LOWPASS_FLT_S)
        {
            .K  = 1.0f,
            .WF = CTRL_2PI * 2.0f,//2.0f
            .TS = lOWPASS_TS,//lOWPASS_TS
            .fs = MDL_TEMP_HAND_FRE,
            .fc = 50.0f,//100.0f
        };
        MDL_LOWPASS_FLT_ParamNew(&module_temp_B_flt);

        module_temp_C_flt = (MDL_LOWPASS_FLT_S)
        {
            .K  = 1.0f,
            .WF = CTRL_2PI * 2.0f,//2.0f
            .TS = lOWPASS_TS,//lOWPASS_TS
            .fs = MDL_TEMP_HAND_FRE,
            .fc = 50.0f,//100.0f
        };
        MDL_LOWPASS_FLT_ParamNew(&module_temp_C_flt);

        motor_temp_1_flt = (MDL_LOWPASS_FLT_S)
        {
            .K  = 1.0f,
            .WF = CTRL_2PI * 2.0f,//2.0f
            .TS = lOWPASS_TS,//lOWPASS_TS
            .fs = MDL_TEMP_HAND_FRE,
            .fc = 100.0f,//10.0f
        };
        MDL_LOWPASS_FLT_ParamNew(&motor_temp_1_flt);

        motor_temp_2_flt = (MDL_LOWPASS_FLT_S)
        {
            .K  = 1.0f,
            .WF = CTRL_2PI * 2.0f,//2.0f
            .TS = lOWPASS_TS,//lOWPASS_TS
            .fs = MDL_TEMP_HAND_FRE,
            .fc = 100.0f,//10.0f
        };
        MDL_LOWPASS_FLT_ParamNew(&motor_temp_2_flt);

        temp_initialized = TRUE;
    }

    if(Current_initialized == FALSE)
    {
        Current_initialized = TRUE;

        i_a_flt = (MDL_LOWPASS_FLT_S)
        {
            .K  = 1.0f,
            .WF = CTRL_2PI * 100.0f,//1000
            .TS = lOWPASS_TS,
        };
        MDL_LOWPASS_FLT_Param(&i_a_flt);

        i_b_flt = (MDL_LOWPASS_FLT_S)
        {
            .K  = 1.0f,
            .WF = CTRL_2PI * 1000.0f,
            .TS = lOWPASS_TS,
        };
        MDL_LOWPASS_FLT_Param(&i_b_flt);

        i_c_flt = (MDL_LOWPASS_FLT_S)
        {
            .K  = 1.0f,
            .WF = CTRL_2PI * 1000.0f,
            .TS = lOWPASS_TS,
        };
        MDL_LOWPASS_FLT_Param(&i_c_flt);
    }
}

/*********************************************************************************************************//**
 * @brief 滤波实体参数重置.
 *************************************************************************************************************
 * @param  [in]         u0     - parameter 1
 * @param  [in/out]    *filter - pointer to digital filter structure
 * @return              Filtered value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author marko.gulin
 * @date   1970-01-01
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_LOWPASS_FLT_ParamChange, ".TI.ramfunc");
void MDL_LOWPASS_FLT_ParamChange(MDL_LOWPASS_FLT_S *filter)
{
    float32 WcTs=filter->WF * filter->TS;

    filter->KU = WcTs / (1.0f + WcTs);
    filter->KY = 1.0f - filter->KU;

}

/*********************************************************************************************************//**
 * @brief Id和Iq滤波实体参数重置.
 *************************************************************************************************************
 * @param  [in]         u0     - parameter 1
 * @param  [in/out]    *filter - pointer to digital filter structure
 * @return              Filtered value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author marko.gulin
 * @date   1970-01-01
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_LOWPASS_FLT_ParamIdIqChange, ".TI.ramfunc");
void MDL_LOWPASS_FLT_ParamIdIqChange(void)
{
    i_d_flt.WF = CTRL_2PI * (float32)(FreqIn) * 0.3f;
    i_d_flt.TS = CtrlPeriod;
    MDL_LOWPASS_FLT_ParamChange(&i_d_flt);

    i_q_flt.WF = CTRL_2PI * (float32)(FreqIn) * 0.3f;
    i_q_flt.TS = CtrlPeriod;
    MDL_LOWPASS_FLT_ParamChange(&i_q_flt);

}

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DEFINITION
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  END OF FILE
 ************************************************************************************************************/
