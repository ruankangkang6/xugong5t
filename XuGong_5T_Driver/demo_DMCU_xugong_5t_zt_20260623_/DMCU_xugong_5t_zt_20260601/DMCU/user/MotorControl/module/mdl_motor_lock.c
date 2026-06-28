/*********************************************************************************************************//**
  * @file    mdl_motor_lock.c                                                                                         *
  * @author                                                                                               *
  * @brief   Motor_lock source file.
  * @date    2024.3.18                                                                    *
  *************************************************************************************************************
                                                                                                              *
  ************************************************************************************************************/

/*************************************************************************************************************
 *                                  INCLUDE FILES
 ************************************************************************************************************/
#include "mdl_motor_lock.h"
#include "function.h"
#include "foc.h"
#include "utils.h"
#include "cfg_motor.h"
/*************************************************************************************************************
 *                                  PRIVATE DEFINES
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE VARIABLES
 ************************************************************************************************************/
static float32 Lock_MtrSpd_Threshold     = 80.0F;  /*堵转转速阈值*/
static float32 Lock_MtrSpd_ECThreshold   = 120.0F; /*堵转转速恢复阈值*/
static float32 Lock_TrqRef_Threshold     = 0.6*CFG_MOTOR_T_MAX; /*堵转扭矩阈值*/
static float32 Lock_TrqRef_ECThreshold   = 0.4*CFG_MOTOR_T_MAX; /*堵转扭矩恢复阈值*/
static float32 Lock_MtrTemp_ECThreshold  = 100.0F; /*堵转电机温度恢复阈值*/
static float32 Lock_IgbtTemp_ECThreshold = 70.0F;  /*堵转IGBT温度恢复阈值*/
static uint16 Lock_Timer_ECThreshold     = 10000U;  /* LockExit TimeThreshold  = 5s */
static uint16 Lock_Timer_Threshold       = 10000U;  /* LockTime_Threshold = 5s */
static float32 DrtFactor_Timer_Threshold = 1000U;   /* 500ms */
static MotorLock_State  MotorLock_Monitor = 
{
    .Status       = FALSE,
    .Status_Last  = FALSE,
    .DrtFactor    = (float32)(1.0f),
    .MotorLock_EC_Reset = TRUE,
    .freqAdjustFlag = FALSE //降载频标志位
};
uint16 lockFlag[3] = {0,0,0};
/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION
 ************************************************************************************************************/
static void MtrLock_Status_Judge(System_Temp* TempSum);
static void MtrLock_DrtFactor_Calcu(void);

/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DEFINITION
 ************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief                                                                                    *
 * @details                                                                                                  *
 *************************************************************************************************************
 * @param  [in]                                                          *
 * @return MotorLock Status & DrtFactor.                                                                                  *
 *************************************************************************************************************
 * @exception No exceptions.                                                                                 *
 *************************************************************************************************************
 * @author                                                                                                   *
 * @date   2024-05-31                                                                                      *
 *************************************************************************************************************/
void MDL_MotorLock_HANDLE(System_Temp* TempSum)
{
   System_Temp * TempSumSet;
   TempSumSet = TempSum;
   MtrLock_Status_Judge(TempSumSet);
   MtrLock_DrtFactor_Calcu();

   lockFlag[0] = MotorLock_Monitor.Status;
   lockFlag[1] = (uint16)MotorLock_Monitor.DrtFactor*100;
   return ;
}

float32 dataspd = 0;
float32 datatrq = 0;
//堵转状态判断函数
static void MtrLock_Status_Judge(System_Temp* TempSumSet)
{
   static sint16  Cnt1 = 0; //进入堵转计时器
   static uint16  Cnt2 = 0; //退出堵转计时器
   static boolean MtrSpd_LockSts = FALSE;
   static boolean MtrSpd_LockSts_Last = FALSE;
   static boolean TrqRef_LockSts = FALSE;
   static boolean TrqRef_LockSts_Last = FALSE;
   static boolean Mtr_LockSts = FALSE;
   static boolean Mtr_LockSts_Last = FALSE;

   float32 Speed_slow = 0.0f;
   float32 MtrSpd_Filt_abs = 0.0f;
   float32 torque = 0.0f;
   float32 TrqRef_Fnl_abs = 0.0f;
   
   Speed_slow = FOC_getSlowSpeed();
   MtrSpd_Filt_abs = Get_Abs_Value(Speed_slow * RPS_TO_RPM);
//   MtrSpd_Filt_abs = dataspd;
   torque = FOC_getAdaptTorqueCmd();
   TrqRef_Fnl_abs  = Get_Abs_Value(torque);
//   TrqRef_Fnl_abs = datatrq;

   //上一时刻堵转状态赋值
   Mtr_LockSts_Last = Mtr_LockSts;

   //堵转转速标志位
   if (MtrSpd_Filt_abs <= Lock_MtrSpd_Threshold) 
   {
        MtrSpd_LockSts = TRUE;
   } 
   else 
   {
        MtrSpd_LockSts = ((MtrSpd_Filt_abs < Lock_MtrSpd_ECThreshold) && MtrSpd_LockSts_Last);
   }
    MtrSpd_LockSts_Last = MtrSpd_LockSts;

   //堵转扭矩标志位
    if (TrqRef_Fnl_abs >= Lock_TrqRef_Threshold) 
    {
        TrqRef_LockSts = TRUE;
    }
    else
    {
        TrqRef_LockSts = ((TrqRef_Fnl_abs > Lock_TrqRef_ECThreshold) && TrqRef_LockSts_Last);
    }
    TrqRef_LockSts_Last = TrqRef_LockSts;

    lockFlag[2] = TrqRef_LockSts;
    //进入堵转判断
    if (!MotorLock_Monitor.Status_Last)
    {
        if (MtrSpd_LockSts && TrqRef_LockSts) //同时满足
        {
            Cnt1 =  Cnt1 + 1;
            MotorLock_Monitor.freqAdjustFlag = TRUE;
        }
        else if (!MtrSpd_LockSts) //堵转转速标志位不成立
        {
            Cnt1 = 0;
            MotorLock_Monitor.freqAdjustFlag = FALSE;
        }
        else//堵转转速标志位成立而堵转扭矩标志位不成立
        {
            Cnt1 = Cnt1 - 1;
            if (Cnt1 <= 0)
            {
                Cnt1 = 0;
            }
            MotorLock_Monitor.freqAdjustFlag = FALSE;
        }

        if (Cnt1 >= Lock_Timer_Threshold)
        {
            Mtr_LockSts = TRUE;
            Cnt1 = Lock_Timer_Threshold;
        }
    }
    else//退出堵转状态
    {
        if (MtrSpd_LockSts && TrqRef_LockSts)
        {
           Cnt2 = 0;
        }
        //退出堵转条件判断
        //1、电机温度、IGBT温度都小于阈值   且
        //2、速度很低且扭矩很小   或   //3、速度升起，不论扭矩大小
        else if (((TempSumSet->Motor_Temp < Lock_MtrTemp_ECThreshold) && (TempSumSet->IGBT_Temp < Lock_IgbtTemp_ECThreshold))
                &&(((TrqRef_LockSts == FALSE) &&(MtrSpd_LockSts == TRUE)) || (MtrSpd_LockSts == FALSE)))
        {
            Cnt2 = Cnt2 + 1;
            if (Cnt2 > Lock_Timer_ECThreshold)
            {
                Mtr_LockSts = FALSE;
                Cnt1 = 0;
                Cnt2 = 0;

                MotorLock_Monitor.freqAdjustFlag = FALSE;
            }
        }
        else
        {
            Cnt2 = 0;
        }
    }

    //给结构体赋值
    MotorLock_Monitor.Status = Mtr_LockSts;
    MotorLock_Monitor.Status_Last = Mtr_LockSts_Last;
}

//堵转降额系数计算函数
static void MtrLock_DrtFactor_Calcu(void)
{
   static uint16   Cnt3 = 0;//降额系数计时器
   static uint16   Cnt4 = 0;//降额系数恢复计时器
   static boolean  LockEC_Flag = FALSE; //进入恢复过程标志位
   static boolean  LockEC_Flag_Last = FALSE;//上一时刻进入恢复过程标志位
   static boolean  MotorLock_EC_Reset = FALSE;//降额恢复控制标志位
   static float32  DrtFactor = 1.0f;
   
    LockEC_Flag = (MotorLock_EC_Reset && (((MotorLock_Monitor.Status_Last) && (!MotorLock_Monitor.Status)) || LockEC_Flag_Last));//下降沿锁存

    if (MotorLock_Monitor.Status)//降额过程
    {
        Cnt4 = 0;
        Cnt3 = Cnt3 + 1;
        if (Cnt3 >= DrtFactor_Timer_Threshold)
        {
          Cnt3 = DrtFactor_Timer_Threshold;
        }

        DrtFactor = (float32)(1 - (Cnt3/DrtFactor_Timer_Threshold));//线性递减
        MotorLock_EC_Reset = TRUE; //降额过程保持TRUE
    }
    else if (LockEC_Flag)//恢复过程
    {
        Cnt3 = 0;
        Cnt4 = Cnt4 + 1;
        if (Cnt4 >= DrtFactor_Timer_Threshold)
        {
            Cnt4 = DrtFactor_Timer_Threshold;
        }

        DrtFactor = (float32)(Cnt4/DrtFactor_Timer_Threshold);//线性递增
        if (Cnt4 == DrtFactor_Timer_Threshold)
        {
            MotorLock_EC_Reset = FALSE;//恢复过程置FALSE
        }
    }
    else//正常过程
    {
        DrtFactor = 1.0F;
    }

    //降额系数限幅
    DrtFactor = Dynamic_Saturation(DrtFactor, 1.0f, 0.0f);

    LockEC_Flag_Last = LockEC_Flag;
    //结构体赋值
    MotorLock_Monitor.MotorLock_EC_Reset = MotorLock_EC_Reset;
    MotorLock_Monitor.DrtFactor = DrtFactor;

}

//返回堵转降额系数
uint8 Get_MtrLock_DrtFactor(void)
{
    return (uint8)(100 * MotorLock_Monitor.DrtFactor);//后续降额处理单位为100

}

MotorLock_State *MDL_motor_lock_getMotorLockPointer(void)
{
    return &MotorLock_Monitor;
}
/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
