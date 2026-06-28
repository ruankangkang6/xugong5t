/*********************************************************************************************************//**
* @file   cfg_mdl_errorCtrl.c                                                                                    *
* @author                                                                                                   *
* @brief  error handle configuration source file.                                                     *
*************************************************************************************************************
                                                                                                            *
*************************************************************************************************************/

/*************************************************************************************************************
*                                         INCLUDE FILES                                                      *
*************************************************************************************************************/
#include "cfg_mdl_errorCtrl.h"

/*************************************************************************************************************
*                                        PRIVATE DEFINES                                                     *
*************************************************************************************************************/


/*************************************************************************************************************
*                                       PRIVATE VARIABLES                                                    *
*************************************************************************************************************/


/*************************************************************************************************************
*                                   GLOBAL VARIABLES DEFINITION
************************************************************************************************************/
//硬件过流
Single_error_control HardOverCurrent =
{
    .directCmdFlg = TRUE,           //数字量，可以直接关管
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                    //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = FALSE,
    .derating_enable = FALSE,
    .zerotrq_enable = FALSE,
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 0,
    .derating_level = 0,
    .zerotrq_level = 0,
    .over_level = 0,
    .ubder_level = 0,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//硬件过压
Single_error_control HardOverVoltage =
{
    .directCmdFlg = TRUE,
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                    //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = FALSE,
    .derating_enable = FALSE,
    .zerotrq_enable = FALSE,
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 0,
    .derating_level = 0,
    .zerotrq_level = 0,
    .over_level = 0,
    .ubder_level = 0,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//欠饱和故障
Single_error_control DesaturationFault =
{
    .directCmdFlg = TRUE,
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                    //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = FALSE,
    .derating_enable = FALSE,
    .zerotrq_enable = FALSE,
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 0,
    .derating_level = 0,
    .zerotrq_level = 0,
    .over_level = 0,
    .ubder_level = 0,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//软件过流故障
Single_error_control SoftWareOverCurrent =
{
    .directCmdFlg = TRUE,
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                    //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = FALSE,
    .derating_enable = FALSE,
    .zerotrq_enable = FALSE,
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 0,
    .derating_level = 0,
    .zerotrq_level = 0,
    .over_level = 0,
    .ubder_level = 0,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//软件过压故障
Single_error_control OverVoltage =
{
    .directCmdFlg = TRUE,
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                    //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = TRUE,
    .derating_enable = TRUE,
    .zerotrq_enable = TRUE,
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 140,
    .derating_level = 150,
    .zerotrq_level = 190,
    .over_level = 600,
    .ubder_level = 0,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//软件欠压故障
Single_error_control UnderVoltage =
{
    .directCmdFlg = TRUE,
    .ascending_flag = FALSE,            //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                        //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = TRUE,
    .derating_enable = TRUE,
    .zerotrq_enable = TRUE,
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 300,
    .derating_level = 280,
    .zerotrq_level = 260,
    .over_level = 0,
    .ubder_level = 240,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//低压欠压故障
Single_error_control LowUnderVoltage =
{
    .directCmdFlg = FALSE,
    .ascending_flag = FALSE,            //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                        //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = TRUE,
    .derating_enable = FALSE,
    .zerotrq_enable = FALSE,
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 9,
    .derating_level = 999,
    .zerotrq_level = 999,
    .over_level = 999,
    .ubder_level = 6,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//旋变故障
Single_error_control ResolverFault =
{
    .directCmdFlg = TRUE,
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                        //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = FALSE,
    .derating_enable = FALSE,
    .zerotrq_enable = FALSE,
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 0,
    .derating_level = 0,
    .zerotrq_level = 0,
    .over_level = 0,
    .ubder_level = 0,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//电流检测异常故障-零漂
Single_error_control CurrentMonFault =
{
    .directCmdFlg = TRUE,
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                        //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = FALSE,
    .derating_enable = FALSE,
    .zerotrq_enable = FALSE,
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 0,
    .derating_level = 0,
    .zerotrq_level = 0,
    .over_level = 40,
    .ubder_level = 0,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//电机过温故障
Single_error_control MotorOverTempFault =
{
    .directCmdFlg = FALSE,
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                        //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = TRUE,        //TRUE
    .derating_enable = TRUE,       //TRUE
    .zerotrq_enable = TRUE,        //TRUE
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 130,    //100   //90
    .derating_level = 140,   //120   //91
    .zerotrq_level = 145,    //130   //92
    .over_level = 146,       //140   //95
    .ubder_level = 0,

/*    //阈值
    .warning_level = 70,    //100   //90
    .derating_level = 75,   //120   //91
    .zerotrq_level = 79,    //130   //92
    .over_level = 80,       //140   //95
    .ubder_level = 0,*/

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//控制器过温故障-IGBT过温
Single_error_control InverterOverTempFault =
{
    .directCmdFlg = FALSE,
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                        //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = TRUE,
    .derating_enable = TRUE,
    .zerotrq_enable = TRUE,
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 84,//85
    .derating_level = 85,//95
    .zerotrq_level = 90,//105
    .over_level = 95,//110
    .ubder_level = 0,


/*    //阈值
    .warning_level = 54,//85
    .derating_level = 55,//95
    .zerotrq_level = 60,//105
    .over_level = 65,//110
    .ubder_level = 0,*/

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//控制器超速故障
Single_error_control OverSpdFault =
{
    .directCmdFlg = TRUE,
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                        //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = TRUE,
    .derating_enable = TRUE,
    .zerotrq_enable = TRUE,
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 11500,
    .derating_level = 11700,
    .zerotrq_level = 11800,
    .over_level = 11900,
    .ubder_level = 0,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//CAN故障
Single_error_control CANFault =
{
    .directCmdFlg = TRUE,
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                        //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = FALSE,
    .derating_enable = FALSE,
    .zerotrq_enable = FALSE,
    .closepwm_enable = FALSE, //TRUE

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 0,
    .derating_level = 0,
    .zerotrq_level = 0,
    .over_level = 0,
    .ubder_level = 0,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//缺相故障
Single_error_control PhaseLackFault =
{
    .directCmdFlg = TRUE,
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                    //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = FALSE,
    .derating_enable = FALSE,
    .zerotrq_enable = FALSE,
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 0,
    .derating_level = 0,
    .zerotrq_level = 0,
    .over_level = 0,
    .ubder_level = 0,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//旋变5v故障
Single_error_control ResolverVoltageFault =
{
    .directCmdFlg = TRUE,
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                    //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = FALSE,
    .derating_enable = FALSE,
    .zerotrq_enable = FALSE,
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 0,
    .derating_level = 0,
    .zerotrq_level = 0,
    .over_level = 0,
    .ubder_level = 0,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//SBC故障
Single_error_control SBCFault =
{
    .directCmdFlg = TRUE,
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                    //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = FALSE,
    .derating_enable = FALSE,
    .zerotrq_enable = FALSE,
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 0,
    .derating_level = 0,
    .zerotrq_level = 0,
    .over_level = 0,
    .ubder_level = 0,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//HALL电源故障
Single_error_control HallPowerFault =
{
    .directCmdFlg = TRUE,
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                    //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = FALSE,
    .derating_enable = FALSE,
    .zerotrq_enable = FALSE,
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 0,
    .derating_level = 0,
    .zerotrq_level = 0,
    .over_level = 0,
    .ubder_level = 0,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

//温度传感器故障
Single_error_control TempSensorFault =
{
    .directCmdFlg = TRUE,
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                    //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = FALSE,
    .derating_enable = FALSE,
    .zerotrq_enable = FALSE,
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 0,
    .derating_level = 0,
    .zerotrq_level = 0,
    .over_level = 0,
    .ubder_level = 0,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};


//控制板过温故障
Single_error_control CtrlBoardTempFault =
{
    .directCmdFlg = FALSE,
    .ascending_flag = TRUE,         //阈值设置，若ascending_flag为TRUE，不使能则设阈值为0，若ascending_flag
                                        //为FALSE,不使能则设阈值为999
    //使能
    .warning_enable = TRUE,        //TRUE
    .derating_enable = TRUE,       //TRUE
    .zerotrq_enable = TRUE,        //TRUE
    .closepwm_enable = TRUE,

    //标志位
    .warning_flag = FALSE,
    .derating_flag = FALSE,
    .zerotrq_flag = FALSE,
    .closepwm_flag = FALSE,

    //阈值
    .warning_level = 90,    //100   //90
    .derating_level = 95,   //120   //91
    .zerotrq_level = 98,    //130   //92
    .over_level = 100,       //140   //95
    .ubder_level = 0,

    //降额系数
    .derating_percent = 100,

    //错误状态
    .stage = MDL_ERRCTRL_state_NORM,
    .stage_togo = MDL_ERRCTRL_state_NORM,

    //零扭矩状态所出扭矩
    .zero_handle_trq = 0,
};

Single_error_control * Error_list_cfg[MDL_ERRCTRL_SUM] =
{
        &HardOverCurrent,
        &HardOverVoltage,
        &DesaturationFault,
        &SoftWareOverCurrent,
        &OverVoltage,
        &UnderVoltage,
        &LowUnderVoltage,
        &ResolverFault,
        &CurrentMonFault,
        &MotorOverTempFault,
        &InverterOverTempFault,
        &OverSpdFault,
        &CANFault,
        &PhaseLackFault,
        &ResolverVoltageFault,
        &SBCFault,
        &HallPowerFault,
        &TempSensorFault,
        &CtrlBoardTempFault,
};


/*************************************************************************************************************
*                                         END OF FILE                                                        *
*************************************************************************************************************/
