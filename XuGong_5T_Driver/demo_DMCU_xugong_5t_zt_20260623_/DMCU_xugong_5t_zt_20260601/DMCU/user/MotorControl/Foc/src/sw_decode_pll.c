/*********************************************************************************************************//**
 * @file    sw_decode_pll.c                                                                                  *
 * @authors                                                                                                  *
 * @brief   Software decode Pll source file.                                                                 *
 *************************************************************************************************************
 * @page misra_violations MISRA-C:2012 violations                                                            *
 *                                                                                                           *
 * @section sw_decode_pll_c sw_decode_pll.c                                                                  *
 * Violates MISRA 2012 Advisory Dir 4.9, A function should be used in preference to a function-like          *
 * macro where they are interchangeable.                                                                     *
 * @li A function could probably be used instead of this function-like macro.                                *
 *     (PRQA QAC Message 3453)                                                                               *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "cfg_motor.h"
#include "control.h"
#include "sw_decode_pll.h"
#include "pi_parameter.h"
#include "function.h"

/*************************************************************************************************************
 *                                  PRIVATE DEFINES                                                          *
 *************************************************************************************************************/
//后续对表格进行统一
// Load lookup table from .txt file.
// First column should be the sine wave; second column should be the cosine wave.
/* PRQA S 3218 1 # Defined globally to improve program design and readability. */

/* PRQA S 3453 2 # These two macros are used to read LUT table, no need for function usage. */

/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES                                                       *
 *************************************************************************************************************/
#define SW_DECODE_PLL_FREQUENCY                     10000
#define SW_DECODE_PLL_PERIOD                        1/(float32)SW_DECODE_PLL_FREQUENCY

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
 * @brief Function used to resolver software decode.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   1970-01-01
 ************************************************************************************************************/
SwDecodePll_Out SWDecode_PLL(float32 cosValue,float32 sinValue)
{
    static float32 theta_predict = 0.0f;                                //输出的预测角度值，rad，旋变角度
    static uint16 theta_buffer = 0;
    static uint16 theta_10bit = 0;                                      //10位的角度值
    static float32 thetaPredictStepOut = 0.0f;                          //预测转速单周期角度步进值
    static float32 thetaPredictOut = 0.0f;                              //预测角度输出
    float32 phaseDetectorInputx = 0.0f;                                 //鉴相器输入
    float32 phaseDetectorInputy = 0.0f;                                 //鉴相器输入
    float32 phaseDetectorInput = 0.0f;                                  //鉴相器输入
    float32 cosPredictThetaValue = 0.0f;                                //预测角度cos值
    float32 sinPredictThetaValue = 0.0f;                                //预测角度sin值
    float32 thetaPredictSpdOut = 0.0f;                                  //预测输出的角速度 rad/s
    SwDecodePll_Out swDecodeOut = {0};

    theta_predict = (theta_predict > 0.000f) ? theta_predict:theta_predict+DOUBLE_PI_VALUE;

    theta_buffer = CTRL_RAD_TO_12BIT(theta_predict);                //12位的角度值，根据需求可改变

    theta_10bit = (theta_buffer >> 2)&(0x3FF);                  //将12位转换为10位

    sinPredictThetaValue = CTRL_SIN_LUT(theta_10bit);                   //查表得到sin值

    cosPredictThetaValue = CTRL_COS_LUT(theta_10bit);                   //查表得到cos值

    phaseDetectorInputx = sinValue * cosPredictThetaValue;

    phaseDetectorInputy = cosValue * sinPredictThetaValue;

    //防溢出
//  phaseDetectorInput = phaseDetectorInputx - phaseDetectorInputy;
    phaseDetectorInput = phaseDetectorInputy - phaseDetectorInputx;

    CTRL_PI_UPDATE(sw_pll_pi,0.000f,phaseDetectorInput,thetaPredictSpdOut);

    thetaPredictStepOut = thetaPredictSpdOut * SW_DECODE_PLL_PERIOD;    //rad

    thetaPredictOut += thetaPredictStepOut;
    //考虑滤波

    if(thetaPredictOut > DOUBLE_PI_VALUE)
    {
        thetaPredictOut -= DOUBLE_PI_VALUE;
    }
    else if(thetaPredictOut < -DOUBLE_PI_VALUE)
    {
        thetaPredictOut += DOUBLE_PI_VALUE;
    }
    else
    {
        ;
    }

    theta_predict = thetaPredictOut;

    swDecodeOut.w_rads = thetaPredictSpdOut;
    swDecodeOut.theta = CTRL_RAD_TO_12BIT(thetaPredictOut);

    return swDecodeOut;
}

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DEFINITION                                             *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
