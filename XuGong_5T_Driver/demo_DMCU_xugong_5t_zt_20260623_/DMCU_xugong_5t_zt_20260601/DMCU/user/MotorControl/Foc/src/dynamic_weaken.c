/*********************************************************************************************************//**
 * dynamic_weaken.c                                                                                        *  
 * Created on: 2024.08.30
 * Author:
/*************************************************************************************************************

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "dynamic_weaken.h"
#include <math.h>
#include "function.h"
#include "cfg_motor.h"
#include "foc.h"

/**********************************************************************************************
 *                                  PRIVATE DEFINES                                                          *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES                                                       *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE VARIABLES                                                        *
 *************************************************************************************************************/
static boolean CALI_Dynamic_Weaken_Enable = FALSE;//调试阶段不开启
static uint8 CALI_Dynamic_Weaken_ModulRatio_UpThreshold = 970u;
static uint8 CALI_Dynamic_Weaken_ModulRatio_DownThreshold = 930u;
static float32 CALI_Dynamic_Weaken_Enter_Ki = 0.005f;
static float32 CALI_Dynamic_Weaken_Exit_Ki  = 0.001f;
static float32 CALI_Dynamic_Weaken_Factor_Threshold = 1.2f;
static float32 CALI_Dynamic_Weaken_UsRef_LPF_Factor = 0.1f;
static uint8 CALI_Dynamic_Weaken_ExitDelayThreshold = 10u;
static Dynamic_Weaken_State Dynamic_Weaken_Monitor = 
{
    .Dynamic_Weaken_Flag = TRUE,
    .Dynamic_Weaken_Factor = 1.0f

};

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION                                              *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION                                            *
 *************************************************************************************************************/
static boolean Dynamic_Weaken_Flag_Judge(CTRL_io_S* FOC_Param);
static float32 Dynamic_Weaken_Factor_Calcu(CTRL_io_S* FOC_Param);

/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DEFINITION                                              *
 *************************************************************************************************************/
/*********************************************************************************************************//**
* @brief 弱磁环处理,用于转速及扭矩模式下
*************************************************************************************************************
* @param  [out] Dynamic_Weaken_Factor
* @param  [in] Us_Ref 
* @param  [in] Udc 
* @return 
*************************************************************************************************************
*************************************************************************************************************/
void Dynamic_Weaken_Handle(void)
{
    float32 Udc = 0.0f;
    float32 Modul_ratio = 0.0f;
    CTRL_io_S* FOC_Ctrl;
    FOC_Ctrl= FOC_getCtrlPointer();

    if (CALI_Dynamic_Weaken_Enable)
    {
        Dynamic_Weaken_Monitor.Dynamic_Weaken_Flag   = Dynamic_Weaken_Flag_Judge(FOC_Ctrl);;
        Dynamic_Weaken_Monitor.Dynamic_Weaken_Factor = Dynamic_Weaken_Factor_Calcu(FOC_Ctrl);
    }
    else
    {
        Dynamic_Weaken_Monitor.Dynamic_Weaken_Factor = 1.0f;
    }
}

//标志位判断
boolean Dynamic_Weaken_Flag_Judge(CTRL_io_S* FOC_Param)
{
    float32 Udc = 0.0f;
    float32 Modul_ratio = 0.0f;
    static boolean Dynamic_Weaken_Flag = FALSE;
    static boolean Dynamic_Weaken_Flag_Last = FALSE;
    static boolean Dynamic_Weaken_Flag_Fnl = FALSE;
    static uint8   Exit_DelayCnt = 0;

    Udc = FOC_Param->v_dc;
    Modul_ratio = FOC_Param->modul_ratio;//精度1/1000

    if (Modul_ratio >= CALI_Dynamic_Weaken_ModulRatio_UpThreshold) //进入区间
    {
        Dynamic_Weaken_Flag = TRUE;
    }
    else
    {
        Dynamic_Weaken_Flag = ((Modul_ratio > CALI_Dynamic_Weaken_ModulRatio_DownThreshold) && Dynamic_Weaken_Flag_Last);//退出区间
    }
    Dynamic_Weaken_Flag_Last = Dynamic_Weaken_Flag;

    // Exit Delay
    if (Dynamic_Weaken_Flag)
    {
        Dynamic_Weaken_Flag_Fnl = TRUE;
        Exit_DelayCnt = 0;
    }
    else
    {
        if (Exit_DelayCnt >= CALI_Dynamic_Weaken_ExitDelayThreshold)
        {
            Dynamic_Weaken_Flag_Fnl = FALSE;
            Exit_DelayCnt = 0;
        }
        else
        {
            Exit_DelayCnt ++;
        }
    }

    return Dynamic_Weaken_Flag_Fnl;
}

//弱磁系数计算
float32 Dynamic_Weaken_Factor_Calcu(CTRL_io_S* FOC_Param)
{
    float32 Us_ref = 0.0f;
    float32 Udc = 0.0f;
    static float32 Dynamic_Weaken_Factor = 1.0f;
    static float32 Dynamic_Weaken_Factor_Last = 1.0f;
    float32 Us_delta = 0.0f;//增量
    float32 Us_OutPut = 0.0f;
    float32 Us_OutPut_Last = 0.0f;

    Us_ref = FOC_Param->voltageRefMag;//最终参考Us
    Udc = FOC_Param->v_dc;
    
    //LPF
    Us_OutPut = CALI_Dynamic_Weaken_UsRef_LPF_Factor*(Us_ref) + (1.0f-CALI_Dynamic_Weaken_UsRef_LPF_Factor)*Us_OutPut_Last;
    Us_OutPut_Last = Us_OutPut;

    //进入区间
    if (Dynamic_Weaken_Monitor.Dynamic_Weaken_Flag)
    {
        Us_delta = Us_OutPut - Udc * CTRL_SQRT3BY3 * CALI_Dynamic_Weaken_ModulRatio_UpThreshold *0.001f;
        if (Us_delta < 0.0f)
        {
            Us_delta = 0.0f;
        }

        //限幅
        Dynamic_Weaken_Factor = Dynamic_Weaken_Factor_Last + CALI_Dynamic_Weaken_Enter_Ki * Us_delta;//系数累积

        if (Dynamic_Weaken_Factor > CALI_Dynamic_Weaken_Factor_Threshold)
        {
            Dynamic_Weaken_Factor = CALI_Dynamic_Weaken_Factor_Threshold;
        }
        else if (Dynamic_Weaken_Factor < 1.0f)
        {
            Dynamic_Weaken_Factor = 1.0f;
        }
        else
        {
            ;
        }
    }
    //退出区间
    else
    {
       if (Dynamic_Weaken_Factor_Last > 1.0f)//递减
       {
            Dynamic_Weaken_Factor = Dynamic_Weaken_Factor_Last - CALI_Dynamic_Weaken_Exit_Ki;
       }
       else
       {
            Dynamic_Weaken_Factor = Dynamic_Weaken_Factor_Last;
       }
    }
    
    Dynamic_Weaken_Factor_Last = Dynamic_Weaken_Factor;

    return Dynamic_Weaken_Factor;
}

//返回动态弱磁系数
float32 Get_Dynamic_Weaken_Factor(void)
{
    return Dynamic_Weaken_Monitor.Dynamic_Weaken_Factor;

}
