/*
 * freq_adjust.c
 *
 *  Created on: 2021年8月11日
 *      Author: admin
 */

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "foc.h"
#include "utils.h"
#include "look_up_table.h"
#include "function.h"
#include "freq_adjust.h"
#include "cfg_motor.h"
#include "mse.h"
#include "drive_motor_ctrl.h"
#include "boardinterface.h"
#include "mdl_motor_lock.h"

/*************************************************************************************************************
 *                                  PRIVATE DEFINES                                                          *
 *************************************************************************************************************/
//#define DEBUF_LINERA
#define DEBUG_TABLE

#define BAND_SPEED 200
/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES                                                       *
 *************************************************************************************************************/


/*************************************************************************************************************
 *                                  PRIVATE VARIABLES                                                        *
 *************************************************************************************************************/


/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION                                              *
 *************************************************************************************************************/
uint16 FreqIn = CFG_PWM_FREQUENCY;
uint8 change_flag = 0;
float32 CtrlPeriod = ((float32) (1.0f / ((float32) CFG_PWM_FREQUENCY)));
/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION                                            *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief 根据转速(电流)来查找载波频率.
 *************************************************************************************************************
 * @param  [out] none
 * @param  [in] none
 * @return No return value.
 *************************************************************************************************************
 * @exception 
 *************************************************************************************************************
 * @author 
 * @date   2017-04-02
 ************************************************************************************************************/
uint16 freq_out = CFG_PWM_FREQUENCY/100;
void Freq_Adjust(void)
{
    float32  speed_slow = 0.0f;
    uint16 speed_abs = 0;
    boolean   freq_change_flag = FALSE;
    static uint16 freq = 100;
//    static uint16 freq_out = CFG_PWM_FREQUENCY/100;
    static uint16 freq_outLast = CFG_PWM_FREQUENCY/100;
    static uint8 index = 0;
    sint16 torqueOut = 0;

    MotorLock_State *pMotorLock;

    uint8 i;

    torqueOut = Get_TorqueOut();

    speed_slow = FOC_getSlowSpeed();
    speed_slow = speed_slow * RPS_TO_RPM;//单位RPM
    speed_abs = (speed_slow>0.0f) ? (uint16)speed_slow : (uint16)(-speed_slow);


    if (speed_abs < 400)
    {
//        if (fabs(torqueOut) > 300)
            freq = 25;
//        else if (fabs(torqueOut) < 250)
//        {
//            freq = 100;
//        }
    }
    else if (speed_abs > 500)
    {
        if (speed_abs > 4000)
            freq = 100;
        else if (speed_abs < 3600)
        {
            freq = 80;
        }
    }
    else
    {
        ;
    }

    

#if 0
    //调试
//  speed_abs = 4200;
    change_flag = 1;

    if(speed_abs <= (Drive_Freq[0][0] - BAND_SPEED))//if(speed_abs < (Drive_Freq[0][0]+BAND_SPEED))
    {
        freq = Drive_Freq[0][1];
        index = 0;
    }
    else if(speed_abs >= (Drive_Freq[Freq_Length-1][0]))
    {
        freq = Drive_Freq[Freq_Length-1][1];
        index = Freq_Length - 1;
    }
    else
    {
        for( i=1; i < Freq_Length-1; i++)
        {
            if((speed_abs >= (Drive_Freq[i][0]))&&
                (speed_abs < (Drive_Freq[i+1][0]-BAND_SPEED)))
            {
                freq = Drive_Freq[i][1];
                index = i;
                break;
            }
        }
    }
#endif

#if 0
    //只针对堵转降载频，不根据速度降载频
    pMotorLock = MDL_motor_lock_getMotorLockPointer();
    if (pMotorLock->freqAdjustFlag)
//    if (lockdata)
    {
        freq = 40;
    }
    else
    {
        freq = 100;
    }
#endif

    freq_out = MDL_ISM_ramp(freq,freq_out,10,25,100);  // 10ms运行周期，一个周期降400，200ms内降8k到2k

    if (freq_out != freq_outLast)
    {
        change_flag = 1;
    }
    freq_outLast = freq_out;

//    //精度：0.01
//    FreqIn = freq_out * 100;
//    CtrlPeriod = 1.0f/((float32)FreqIn);
    //转速滤波参数计算
    MSE_lpModify();
    //Id和Iq参数计算
    MDL_LOWPASS_FLT_ParamIdIqChange();

    return;
}

/*********************************************************************************************************//**
 * @brief 根据输入频率调整载波频率.
 *************************************************************************************************************
 * @param  [out] none
 * @param  [in] none
 * @return No return value.
 *************************************************************************************************************
 * @exception 
 *************************************************************************************************************
 * @author 
 * @date   2017-04-02
 ************************************************************************************************************/
Freq_Adjust_Param_FeedBack_S Freq_Change(void)
{
    Freq_Adjust_Param_FeedBack_S feedBackValue = { 0 };
//    if(change_flag == 1)
    {
        PWM_UVW_SetFreq(FreqIn);
        change_flag = 0;
        //载频设置
        feedBackValue.freqchangeFlag_m = TRUE;
        feedBackValue.frequencyRequest_m = FreqIn;
    }
//    else
//    {
//        feedBackValue.freqchangeFlag_m = FALSE;
//    }
    return feedBackValue;
}

