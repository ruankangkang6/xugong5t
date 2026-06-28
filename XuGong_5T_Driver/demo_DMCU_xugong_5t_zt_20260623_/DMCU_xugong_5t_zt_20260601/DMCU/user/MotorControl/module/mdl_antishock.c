/*********************************************************************************************************//**
  * @file    mdl_antishock.c                                                                                          *
  * @author                                                                                               *
  * @brief   Antishock source file.
  * @date    2024.5.31                                                                    *
  *************************************************************************************************************
                                                                                                              *
  ************************************************************************************************************/

/*************************************************************************************************************
 *                                  INCLUDE FILES
 ************************************************************************************************************/
#include "mdl_antishock.h"
#include "function.h"
#include "foc.h"
#include "utils.h"
/*************************************************************************************************************
 *                                  PRIVATE DEFINES
 ************************************************************************************************************/
#define Antishock_Table_Row         (12U)
#define Antishock_Table_Column      (11U)
#define Antishock_HPF_Row           (12U)
#define Antishock_KMF_Row           (12U)
#define AntiShock_GainLmt           (float32)(1.0f)
#define AntiShock_TrqLmt            (float32)(10.0f)
#define AntiShock_SpdErrLmt         (float32)(30.0f)
#define AntiShock_TrqRamp_Ena       (FALSE)
#define AntiShock_TrqRamp_Step      (float32)(3.0f)
#define Antishock_MtrSpd_LPF_Factor (float32)(0.005f)

/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE VARIABLES
 ************************************************************************************************************/
static const float32 Antishock_Ts = 0.001F;
static const LookUpTable_S Antishock_ConstN ={(Antishock_Table_Row-1), (Antishock_Table_Column-1)};

//高通滤波
static float32 CALI_AntiShock_MtrSpd_HPF_AxisX[Antishock_HPF_Row] = {1000.0F, 2000.0F,3000.0F, 4000.0F, 5000.0F, 6000.0F, 7000.0F, 8000.0F, 9000.0F, 10000.0F, 11000.0F, 12000.0F}; 
static float32 CALI_AntiShock_CutOff_Frequency_HPF_AxisY[Antishock_HPF_Row] = {30.0F, 30.0F, 30.0F, 30.0F, 30.0F, 30.0F, 30.0F, 30.0F, 30.0F, 30.0F, 30.0F, 30.0F };//HPF 各转速截止频率

//KalMan滤波
static float32 CALI_AntiShock_MtrSpd_KMF_AxisX[Antishock_KMF_Row] = {1000.0F, 2000.0F, 3000.0F, 4000.0F, 5000.0F, 6000.0F, 7000.0F, 8000.0F, 9000.0F, 10000.0F, 11000.0F, 12000.0F};
static float32 CALI_AntiShock_Factor_R_KMF_AxisY[Antishock_KMF_Row] = {0.1F, 0.1F, 0.1F, 0.1F, 0.1F, 0.1F, 0.1F, 0.1F, 0.1F, 0.1F, 0.1F, 0.1F};//各转速Q值

static float32 CALI_AntiShock_MtrSpd_AxisY[Antishock_Table_Row] = {1000.0F, 2000.0F, 3000.0F, 4000.0F, 5000.0F, 6000.0F, 7000.0F, 8000.0F, 9000.0F, 10000.0F, 11000.0F, 12000.0F};
static float32 CALI_AntiShock_TrqRef_AxisX[Antishock_Table_Column] = {0.0F, 10.0F, 20.0F, 30.0F, 40.0F, 50.0F, 60.0F, 70.0F, 80.0F, 90.0F, 100.0F };
static float32 CALI_AntiShock_Gain_Table[Antishock_Table_Row * Antishock_Table_Column] = {0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 
0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 
0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 
0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 
0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F, 0.5F};
static float32 CALI_AntiShock_TrqLmt_Table[Antishock_Table_Row * Antishock_Table_Column] = {10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 
10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 
10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 
10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F,
10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F,
10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F};

static KalMan_Filter_S Antishock_SpdFilter = 
{
    .X = 0,
    .P = 0,
    .Input = 0,
    .K = 0,
    .Q = 1,
    .R = 0.1, //需标定参数
    .Output = 0

};

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION
 ************************************************************************************************************/
/* static float32 ANTI_SHOCK_2nd_BPF_Offline(void);*/
static float32 ANTI_SHOCK_HPF_1stOrder(Ctrl_ParamSet_S *Cmd);
static float32 ANTI_SHOCK_KalMan_1stOrder(Ctrl_ParamSet_S *Cmd);
static float32 ANTI_SHOCK_SpdErr_Cal(Ctrl_ParamSet_S *Cmd);
static float32 ANTI_SHOCK_TrqRamped(float32 TrqCmd, float32 TrqCompen);
/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DEFINITION
 ************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief                                                                                    *
 * @details                                                                                                  *
 *************************************************************************************************************
 * @param  [in]                                                          *
 * @return AntiShock_TrqOut.                                                                                  *
 *************************************************************************************************************
 * @exception No exceptions.                                                                                 *
 *************************************************************************************************************
 * @author                                                                                               *
 * @date    2024-05-31                                                                                      *
 *************************************************************************************************************/
float32 MDL_ANTI_SHOCK_HANDLE(Ctrl_ParamSet_S *Cmd)
{
    float32 MtrSpd_Filt = 0.0f;
    float32 MtrSpd_Filt_abs = 0.0f;
    float32 TrqRef = 0.0f;
    float32 TrqRef_abs = 0.0f;
    float32 Spd_Err = 0.0f;
    float32 Trq_Compen = 0.0f;
    float32 TrqRef_Fnl = 0.0f;

    Ctrl_ParamSet_S *Param = {0};
    Param = Cmd;

    MtrSpd_Filt = FOC_getSlowSpeed();
    MtrSpd_Filt_abs = Get_Abs_Value(MtrSpd_Filt * RPS_TO_RPM);
    TrqRef = FOC_mFeedback.trqRef_BF_Damp;//防抖前的扭矩指令
    TrqRef_abs = Get_Abs_Value(FOC_mFeedback.trqRef_BF_Damp);

   if (Param->Antishock_Para.Manual_SetEna)
   {
        Param->Antishock_Para.GainLmt_Set = Cmd->Antishock_Para.GainLmt_Set;
        Param->Antishock_Para.TrqLmt_Set = Cmd->Antishock_Para.TrqLmt_Set;
   }

   #ifdef Antishock_Post_Debug
   else
   {
        Param->Antishock_Para.GainLmt_Set = lookup_Table_Degree2(MtrSpd_Filt_abs, TrqRef_abs, ((const float32 *)&(CALI_AntiShock_MtrSpd_AxisY[0])), \
        ((const float32 *)&(CALI_AntiShock_TrqRef_AxisX[0])), ((const float32 *)&(CALI_AntiShock_Gain_Table[0])),\
        Antishock_ConstN.pooled, Antishock_Table_Row);
        Param->Antishock_Para.TrqLmt_Set = lookup_Table_Degree2(MtrSpd_Filt_abs, TrqRef_abs, ((const float32 *)&(CALI_AntiShock_MtrSpd_AxisY[0])), \
        ((const float32 *)&(CALI_AntiShock_TrqRef_AxisX[0])), ((const float32 *)&(CALI_AntiShock_TrqLmt_Table[0])),\
        Antishock_ConstN.pooled, Antishock_Table_Row);
   }
   #endif

   //限幅
    Param->Antishock_Para.GainLmt_Set = Dynamic_Saturation(Param->Antishock_Para.GainLmt_Set, AntiShock_GainLmt, 0);
    Param->Antishock_Para.TrqLmt_Set  = Dynamic_Saturation(Param->Antishock_Para.TrqLmt_Set, AntiShock_TrqLmt, 0);
   
   //转速差获取及限幅
    Spd_Err = ANTI_SHOCK_SpdErr_Cal(Param);
    Spd_Err = Dynamic_Saturation(Spd_Err, AntiShock_SpdErrLmt, -AntiShock_SpdErrLmt);

    //扭矩补偿获取及限幅
    Trq_Compen = Spd_Err * Param->Antishock_Para.GainLmt_Set;//转速差*增益
    Trq_Compen = Dynamic_Saturation(Trq_Compen, Param->Antishock_Para.TrqLmt_Set, -Param->Antishock_Para.TrqLmt_Set);

    TrqRef_Fnl = ANTI_SHOCK_TrqRamped(TrqRef,Trq_Compen);//最终输出斜坡处理

    return TrqRef_Fnl;
}

//转速差提取
float32 ANTI_SHOCK_SpdErr_Cal(Ctrl_ParamSet_S *Cmd)
{
    float32 SpdErr = 0.0f;

    switch (Cmd->Antishock_Para.Filter_Method)
    {
        case  HPF_1stOrder:
        SpdErr = ANTI_SHOCK_HPF_1stOrder(Cmd);//一阶高通滤波
        break;

        case  KalMan_1stOrder:
        SpdErr = ANTI_SHOCK_KalMan_1stOrder(Cmd);//1阶卡尔曼滤波
        break;

        default:
        SpdErr = 0.0f;
        break;

    }

    return SpdErr;
}

//高通滤波获取转速差
float32 ANTI_SHOCK_HPF_1stOrder(Ctrl_ParamSet_S *Cmd)
{
    float32 SpdErr = 0.0f; //转速差
    float32 static SpdErr_Last = 0.0f; //上一时刻转速差
    float32 MtrSpd =  0.0f;//实时转速未滤波
    float32 MtrSpd_Filt = 0.0f;//低通滤波后的转速
    float32 static MtrSpd_Filt_Last = 0.0f;//上一时刻低通滤波后的转速
    float32 Fs = 0.0f; //截止频率
    float32 N = 0.0f;//HPF参数D
    float32 D = 0.0f;//HPF参数N

    MtrSpd = RPS_TO_RPM * FOC_getSpeed();
    MtrSpd_Filt = Antishock_MtrSpd_LPF_Factor*(MtrSpd-MtrSpd_Filt_Last) + MtrSpd_Filt_Last;//1阶低通滤波
    
    if (Cmd->Antishock_Para.HPF_SetEna)
    {
        Fs = Cmd->Antishock_Para.Fs_Set;
    }
    else
    {
        Fs = lookup_Table_Degree1(MtrSpd_Filt, ((const float32 *) &(CALI_AntiShock_MtrSpd_HPF_AxisX[0])), \
        ((const float32 *) &(CALI_AntiShock_CutOff_Frequency_HPF_AxisY[0])), Antishock_HPF_Row-1);
    }
    
    N = (1/(1+PI_VALUE*Fs*Antishock_Ts));
    D = (1-PI_VALUE*Fs*Antishock_Ts)/(1+PI_VALUE*Fs*Antishock_Ts);

    SpdErr = (MtrSpd_Filt - MtrSpd_Filt_Last) * N + D * SpdErr_Last;
    MtrSpd_Filt_Last = MtrSpd_Filt;
    SpdErr_Last = SpdErr;

    return SpdErr;
}

//一阶卡尔曼滤波
float32 ANTI_SHOCK_KalMan_1stOrder(Ctrl_ParamSet_S *Cmd)
{
    float32 SpdErr = 0.0f; //转速差
    float32 MtrSpd_Filt = FOC_getSlowSpeed() * RPS_TO_RPM;

    Antishock_SpdFilter.Input = MtrSpd_Filt;

    if (Cmd->Antishock_Para.KalMan_SetEna)
    {
       Antishock_SpdFilter.R = Cmd->Antishock_Para.R_Set;
    }
    else
    {
        Antishock_SpdFilter.R = lookup_Table_Degree1(MtrSpd_Filt, ((const float32 *) &(CALI_AntiShock_MtrSpd_KMF_AxisX[0])), \
        ((const float32 *) &(CALI_AntiShock_Factor_R_KMF_AxisY[0])), Antishock_KMF_Row-1);
    }

    Antishock_SpdFilter.X[1] = Antishock_SpdFilter.X[2];
    Antishock_SpdFilter.P[1] = Antishock_SpdFilter.P[2] + Antishock_SpdFilter.Q;
    
    //判断分母是否为0
    if((Antishock_SpdFilter.P[1] + Antishock_SpdFilter.R) == 0.0f)
    {
        Antishock_SpdFilter.K = 1.0f;
    }
    else
    {
        Antishock_SpdFilter.K = Antishock_SpdFilter.P[1]/(Antishock_SpdFilter.P[1] + Antishock_SpdFilter.R);
    }

    //计算状态矩阵
    Antishock_SpdFilter.X[0] = Antishock_SpdFilter.X[1] + Antishock_SpdFilter.K * (Antishock_SpdFilter.Input - Antishock_SpdFilter.X[1]);
    Antishock_SpdFilter.P[0] = (1- Antishock_SpdFilter.K) * Antishock_SpdFilter.P[1];

    //状态更新
    Antishock_SpdFilter.X[2] = Antishock_SpdFilter.X[0];
    Antishock_SpdFilter.P[2] = Antishock_SpdFilter.P[0];
    Antishock_SpdFilter.Output = Antishock_SpdFilter.X[0];

    SpdErr = MtrSpd_Filt - Antishock_SpdFilter.Output; 
    
    return SpdErr;
}

//最终输出扭矩斜坡
float32 ANTI_SHOCK_TrqRamped(float32 TrqCmd, float32 TrqCompen)
{
    float32 AntiShock_Fnl = 0.0f;//经过防抖处理后最终输出扭矩
    static float32 TrqRmped_Last = 0.0f;//上一时刻经过防抖ramped后最终输出扭矩

    if (AntiShock_TrqRamp_Ena)
    {
        AntiShock_Fnl = Dynamic_Saturation((TrqCmd-TrqCompen-TrqRmped_Last),AntiShock_TrqRamp_Step, -AntiShock_TrqRamp_Step) + TrqRmped_Last;
        TrqRmped_Last = AntiShock_Fnl;
    }
    else
    {
        AntiShock_Fnl = TrqCmd-TrqCompen;
    }

    return AntiShock_Fnl;
}

/*
//二阶带通滤波获取转速差----Matlab中设计巴特沃兹二阶带通滤波器
//暂时按照5-15Hz设计
float32 ANTI_SHOCK_2nd_BPF_Offline(void)
{
    float32 MtrSpd_Filt = 0.0f;
    float32 static Delay_State_1 = 0.0f;
    float32 static Delay_State_2 = 0.0f;
    float32 Sum = 0.0f;
    float32 Spd_Err = 0.0f;

    MtrSpd_Filt = FOC_getSlowSpeed() * RPS_TO_RPM;

    Sum = (0.0450350046F * MtrSpd_Filt - (-1.90615833F) * Delay_State_1) - 0.90993F * Delay_State_2;
    Spd_Err = Sum - Delay_State_2-MtrSpd_Filt;
    Delay_State_2 = Delay_State_1;
    Delay_State_1 = Sum;

    return Spd_Err;
}
 */

/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
