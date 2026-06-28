/*****************************************************************************************************//*
 * @file     mdl_anti_slide_slope.h                                                                     *
 * @author                                                                                           *
 * @brief    mdl_anti_slide_slope file                                                                  *
 ********************************************************************************************************
*
********************************************************************************************************/
#ifndef APP_MODULES_MDL_ANTI_SLIDE_SLOPE_H_
#define APP_MODULES_MDL_ANTI_SLIDE_SLOPE_H_

/*********************************************************************************************************
 *                       INCLUDE FILES
 ********************************************************************************************************/
#include "Data_Types.h"

/*********************************************************************************************************
 *                                  DEFINES                                                              *
 *********************************************************************************************************/
#define MDL_ANTI_SLIDE_SLOPE_ENABLE FALSE

/*********************************************************************************************************
 *                       CONSTANTS
 ********************************************************************************************************/



/*********************************************************************************************************
 *                       DATA STRUCTURES
 ********************************************************************************************************/
//防溜坡状态机
typedef enum MDL_ANTI_SLIDE_SLOPE_stateMachine_ENUM
{
    MdlAntiSlideSlopeISMIdle = 0,
    MdlAntiSlideSlopeISMCarFunctionStaJudge,                            //整车静态或者怠速判断
    MdlAntiSlideSlopeISMStaticJudge,                                    //静态防溜坡判断
    MdlAntiSlideSlopeISMIdlingJudge,                                    //怠速防溜坡判断
    MdlAntiSlideSlopeISMHandling,                                       //防溜坡处理
    MdlAntiSlideSlopeISMStop,                                           //结束，停止防溜坡判断

} MDL_ANTI_SLIDE_SLOPE_stateMachine_E;

//防溜坡模式状态
typedef enum MDL_ANTI_SLIDE_SLOPE_modeState_ENUM
{
    MdlAntiSlideSlopeModeNoEnter = 0,                                   //未进入防溜坡模式
    MdlAntiSlideSlopeModeStatic,                                        //进入静态防溜坡模式
    MdlAntiSlideSlopeModeIdling,                                        //进入怠速防溜坡判断

} MDL_ANTI_SLIDE_SLOPE_modeState_E;

//定义了整车档位信号，根据实际档位定义
typedef enum MDL_CAR_GEAR_ENUM
{
    //  MDL_CAR_GEAR_Neutral,               //N档
    MDL_CAR_GEAR_Drive,                     //D档
    MDL_CAR_GEAR_Reverse                    //R档

} MDL_CAR_GEAR_E;

//整车运行状态
typedef enum MDL_CAR_FUNCTION_STATE_ENUM
{
    MDL_CAR_FUNCTION_STATE_STATIC,          //静态
    MDL_CAR_FUNCTION_STATE_IDLING,          //怠速

} MDL_CAR_FUNCTION_STATE_E;

//定义整车输入硬件信号
typedef struct MDL_CAR_INPUT_SIGNAL_STRUCT {
    MDL_CAR_GEAR_E gearSignal;              //档位信号
    MDL_CAR_FUNCTION_STATE_E carState;      //整车运行状态
    uint8 brakeDepth;                       //刹车深度
    uint8 throttleDepth;                    //油门深度

} MDL_CAR_INPUT_SIGNAL_S;

//防溜坡处理结构体
typedef struct MDL_Anti_Slide_Slope_Handle_STRUCT {
    MDL_ANTI_SLIDE_SLOPE_stateMachine_E stateSlideSlopeMachine;
    MDL_CAR_INPUT_SIGNAL_S              carInputSig;                    //整车输入信号结构体
    MDL_ANTI_SLIDE_SLOPE_modeState_E    antiSlideSlopeMode;             //进入的防溜坡模式
    float32 spdFedBack;                                                 //当前反馈转速
    float32 spdFedBackPrevious;                                         //上一周期反馈转速
    float32  spdSlideSlopeRef;                                          //防溜坡目标转速
    float32  antiSlideSLopeTrqRef;                                      //防溜坡输出扭矩，可能是转速环输出扭矩或者vcu的扭矩 分辨率0.1NM
    boolean  pwmEnable;                                                 //PWM使能状态
    uint8 direction;                                                    //转速方向 0 正转 1 负转
    uint8 directionCmd;                                             //档位对应的方向指令 D档 0 R档 1
    float32  trqRef;                                                        //平滑后正在执行的扭矩
    float32  trqRefDirect;                                              //VCU给定的直接扭矩
    float32  trqOnEnterSlideSlope;                                      //进入防溜坡处理前一周期的扭矩
    uint8 staticDGearCnt;                                               //D档进入静态防溜坡计数器
    uint8 staticRGearCnt;                                               //R档进入静态防溜坡计数器

} MDL_Anti_Slide_Slope_Handle_S;

//防溜坡输出结构体
/*typedef struct MDL_Anti_Slide_Slope_outPutCtrl_STRUCT {


} MDL_Anti_Slide_Slope_outPutCtrl_S;*/


/*********************************************************************************************************
 *                       GLOBAL AND STATIC VARIABLES
 ********************************************************************************************************/


/*********************************************************************************************************
 *                       PUBLIC FUNCTION PROTOTYPES
 ********************************************************************************************************/
float32 MDL_ANTI_Slide_Slope_Handle(void);


#endif /* APP_MODULES_MDL_ANTI_SLIDE_SLOPE_H_ */

/*********************************************************************************************************
 *                       END OF FILE
 ********************************************************************************************************/
