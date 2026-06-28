/*********************************************************************************************************//**
 * @file   cfg_mdl_error_distrubute_ctrl.h                                                                   *
 * @author                                                                                                   *
 * @brief  err handle configuration header file.                                                             *
 *************************************************************************************************************
*
**************************************************************************************************************/                                                                                           

#ifndef CFG_MDL_ERROR_DISTRUBUTE_CTRL_H
#define CFG_MDL_ERROR_DISTRUBUTE_CTRL_H

/*************************************************************************************************************
 *                                INCLUDE FILES                                                              *
 *************************************************************************************************************/
#include "Data_Types.h"

/*************************************************************************************************************
*                                   DEFINES                                                                  *
*************************************************************************************************************/

/*************************************************************************************************************
*                                  ENUMERATIONS                                                             *
*************************************************************************************************************/
//! Application-specific enumeration
typedef enum MDL_ERRCTRL_state_ENUM
{
    MDL_ERRCTRL_state_NORM = 0u,                //正常状态
    MDL_ERRCTRL_state_WARN,                     //报警状态
    MDL_ERRCTRL_state_DERATING,                 //降额状态
    MDL_ERRCTRL_state_ZEROTRQ,                  //零扭矩状态
    MDL_ERRCTRL_state_SHUTDOWN,                 //关闭状态
    MDL_ERRCTRL_state_COUNT

} MDL_ERRCTRL_state_E;

typedef enum MDL_ERRCTRL_error_TYPE
{
    MDL_ERRCTRL_error_NONE,
    MDL_ERRCTRL_error_stage,

} MDL_ERRCTRL_error_E;

typedef enum MDL_ERRCTRL_Dist_ENUM
{
    MDL_ERRCTRL_Hard_OC,                    //硬件过流
    MDL_ERRCTRL_Hard_OV,                    //硬件过压
    MDL_ERRCTRL_DesaturationFault,          //欠饱和
    MDL_ERRCTRL_Software_OC,                //软件过流
    MDL_ERRCTRL_Software_OV,                //软件过压
    MDL_ERRCTRL_Software_UV,                //软件欠压
    MDL_ERRCTRL_LowVolt_UV,                 //低压欠压
    MDL_ERRCTRL_ResolverFault,              //旋变故障
    MDL_ERRCTRL_CurrMonFault,               //电流检测异常故障
    MDL_ERRCTRL_MotorOverTemperature,       //电机过温故障
    MDL_ERRCTRL_InvOverTemperature,         //控制器过温故障
    MDL_ERRCTRL_OverSpd,                    //控制器超速故障
    MDL_ERRCTRL_CanFault,                   //CAN故障
    MDL_ERRCTRL_PhaseLack,                  //缺相故障
    MDL_ERRCTRL_ResolverVolt,               //旋变电源故障
    MDL_ERRCTRL_SBC,                        //SBC故障
    MDL_ERRCTRL_HallPower,                  //霍尔电源故障
    MDL_ERRCTRL_TempSensorFault,            //温度传感器故障
    MDL_ERRCTRL_CtrlBoardOverTemperature,            //控制板故障
    MDL_ERRCTRL_SUM                         //故障总数

} MDL_ERR_DISTRIBUTR_E;

/*************************************************************************************************************
*                                      UNIONS                                                               *
*************************************************************************************************************/

/*************************************************************************************************************
*                                  DATA STRUCTURES                                                           *
*************************************************************************************************************/
typedef struct ERROR_distribute_handle_STRUCT
{
    //直接标志位控制，只记录故障并开波指令
    uint8 directCmdFlg;                         //直接开关波指令
    //使能开关
    uint8 warning_enable;                       //错误报警使能
    uint8 zerotrq_enable;                       //零扭矩使能
    uint8 derating_enable;                      //降额使能
    uint8 closepwm_enable;                      //默认使能

    //标志
    uint8 warning_flag;                         //报警标志位
    uint8 zerotrq_flag;                         //零扭矩标志位
    uint8 derating_flag;                        //降额标志位
    uint8 closepwm_flag;                        //关波标志位

    //状态
    MDL_ERRCTRL_state_E stage;                  //错误状态
    MDL_ERRCTRL_state_E stage_togo;             //错误状态待跳转

    //阈值
    sint16 warning_level;                       //报警阈值
    sint16 derating_level;                      //降额阈值
    sint16 zerotrq_level;                       //零扭矩阈值
    sint16 over_level;                          //过阈值
    sint16 ubder_level;                         //欠阈值

    //降额值
    uint8 derating_percent;                     //降额比例

    //判断方向
    uint8 ascending_flag;                       //阈值方向

    //零扭矩状态下扭矩
    sint8 zero_handle_trq;                      //零扭矩状态下所出扭矩

    MDL_ERRCTRL_error_E error_state;            //错误处理机错误
} Single_error_control;

/*************************************************************************************************************
*                                  GLOBAL VARIABLES DECLARATION
************************************************************************************************************/
extern Single_error_control HardOverCurrent;
extern Single_error_control HardOverVoltage;
extern Single_error_control DesaturationFault;
extern Single_error_control SoftWareOverCurrent;
extern Single_error_control OverVoltage;
extern Single_error_control UnderVoltage;
extern Single_error_control LowUnderVoltage;
extern Single_error_control ResolverFault;
extern Single_error_control CurrentMonFault;

extern Single_error_control MotorOverTempFault;
extern Single_error_control InverterOverTempFault;
extern Single_error_control OverSpdFault;
extern Single_error_control CANFault;
extern Single_error_control PhaseLackFault;
extern Single_error_control ResolverVoltageFault;
extern Single_error_control SBCFault;
extern Single_error_control HallPowerFault;
extern Single_error_control TempSensorFault;

extern Single_error_control CtrlBoardTempFault;

extern Single_error_control * Error_list_cfg[MDL_ERRCTRL_SUM];

/*************************************************************************************************************
*                                  PUBLIC FUNCTIONS DECLARATION                                             *
*************************************************************************************************************/

#endif // #ifndef CFG_MDL_ERROR_DISTRUBUTE_CTRL_H

/*************************************************************************************************************
*                                  END OF FILE                                                              *
*************************************************************************************************************/
