/*****************************************************************************************************//**
 * @file     mdl_car.h
 * @author
 * @brief    mdl_car header file
 ********************************************************************************************************/
#ifndef APP_MODULES_MDL_CAR_H_
#define APP_MODULES_MDL_CAR_H_
/*********************************************************************************************************
 *                       INCLUDE FILES
 ********************************************************************************************************/
#include "Data_Types.h"
#include "nm.h"
#include "pi_parameter.h"
#include "mdl_errorCtrl.h"
#include "foc.h"
#include "mdl_ism.h"
#include "mdl_motor_lock.h"
/*********************************************************************************************************
 *                       PRIVATE DEFINES
 ********************************************************************************************************/
#define MOTOR_ANTICLOCKWISE_CAR_FORWARD     (1)
#define MOTOR_CLOCKWISE_CAR_FORWARD         (-1)
#define CAR_FORWARD (MOTOR_CLOCKWISE_CAR_FORWARD)

#define MDL_CAR_IN_USE TRUE
/*********************************************************************************************************
 *                       DATA STRUCTURES
 ********************************************************************************************************/
typedef enum MDL_CAR_MOTOR_CTRL_STATE_ENUM
{
    MOTOR_CTRL_INIT,
    MOTOR_CTRL_STANDBY,
    MOTOR_CTRL_TORQUE_CTRL,
    MOTOR_CTRL_SPEED_CTRL,
    MOTOR_CTRL_FAILURE = 5,
    MOTOR_CTRL_ACT_DISCHARGE_FINISH,
}MDL_CAR_MOTOR_CTRL_STATE_E;

//驱动电机模式请求
typedef enum MDL_CAR_MOTOR_MODE_ENUM
{
    MDL_CAR_MOTOR_MODE_NO_OPERATION = 1,            //无操作
    MDL_CAR_MOTOR_MODE_TORQUE_MODE,             //扭矩模式
//    MDL_CAR_MOTOR_MODE_ZERO_TORQUE_MODE,        //零扭矩模式
    MDL_CAR_MOTOR_MODE_SPEED_MODE,              //转速模式
//    MDL_CAR_MOTOR_MODE_BRAKE_MODE,              //刹车模式
//    MDL_CAR_MOTOR_MODE_DRIVE_MODE,              //驱动模式
    MDL_CAR_MOTOR_MODE_FAILURE = 5,             //故障停机
    MDL_CAR_MOTOR_MODE_ACTIVE_DISCHARGE = 6         //主动放电模式

} MDL_CAR_MOTOR_MODE_E;

//ABS工作状态
typedef enum MDL_CAR_MOTOR_ABSWorks_ENUM
{
    MDL_CAR_MOTOR_ABSWorks_NOT_ACTIVATED,       //ABS未激活
    MDL_CAR_MOTOR_ABSWorks_ACTIVATED,           //ABS已激活
    MDL_CAR_MOTOR_ABSWorks_IGNORE,              //忽略
    MDL_CAR_MOTOR_ABSWorks_RESERVED             //预留

} MDL_CAR_MOTOR_ABSWorks_E;

//档位状态
typedef enum MDL_CAR_MOTOR_GearSts_ENUM
{
    MDL_CAR_MOTOR_DRVING_MODE = 1,                //D档
    MDL_CAR_MOTOR_NETURAL_MODE,                 //N档
    MDL_CAR_MOTOR_REVERSE_MODE,                 //R档

//    MDL_CAR_MOTOR_LOW_MODE,                     //L档
//    MDL_CAR_MOTOR_PARK_MODE,                    //P档

} MDL_CAR_MOTOR_GearSts_ENUM;

//钥匙信号状态
typedef enum MDL_CAR_MOTOR_KeyPosition_ENUM
{
    MDL_CAR_MOTOR_KeyPosition_OFF,              //off
    MDL_CAR_MOTOR_KeyPosition_ON,               //ON
    MDL_CAR_MOTOR_KeyPosition_START,            //START
    MDL_CAR_MOTOR_KeyPosition_ON_MODE_MISSING   //on档异常丢失

} MDL_CAR_MOTOR_KeyPosition_E;

//上下电允许指令
typedef enum MDL_CAR_MOTOR_PwrOffAllow_ENUM
{
    MDL_CAR_MOTOR_PwrOffAllow_IGNORE_JUDGE,             //忽略判断
    MDL_CAR_MOTOR_PwrOffAllow_ALLOW_MAIN_RELAY,         //允许主负上电
    MDL_CAR_MOTOR_PwrOffAllow_DIS_MAIN_RELAY,           //断主负下电
    MDL_CAR_MOTOR_PwrOffAllow_RESERVED,                 //预留

} MDL_CAR_MOTOR_PwrOffAllow_E;

//限功等级
typedef enum MDL_CAR_MOTOR_LmtPwrLevel_ENUM
{
    MDL_CAR_MOTOR_LmtPwrLevel_ONE_LEVEL=1,              //一档限功
    MDL_CAR_MOTOR_LmtPwrLevel_TWO_LEVEL=2,              //二档限功
    MDL_CAR_MOTOR_LmtPwrLevel_THREE_LEVEL=4,            //三档限功
    MDL_CAR_MOTOR_LmtPwrLevel_FOUR_LEVEL=5,             //四档限功
    MDL_CAR_MOTOR_LmtPwrLevel_FIVE_LEVEL=7,             //五档限功

} MDL_CAR_MOTOR_LmtPwrLevel_E;

//驱动电机状态
typedef enum MDL_CAR_MOTOR_PowerSt_ENUM
{
    MDL_CAR_MOTOR_powerConsumptionSt=1,             //耗电
    MDL_CAR_MOTOR_powerGenerationSt=2,              //发电
    MDL_CAR_MOTOR_shutDown=3,                       //关闭状态
    MDL_CAR_MOTOR_readySt=4,                        //准备状态

} MDL_CAR_MOTOR_PowerSt_E;

//MCU主动放电状态
typedef enum MDL_CAR_MOTOR_DischaSt_ENUM
{
    MDL_CAR_MOTOR_dischargeOngoing=0,               //泄放中
    MDL_CAR_MOTOR_dischargeSuccess=1,               //放电成功
    MDL_CAR_MOTOR_dischargeFailure=2,               //放电失败
    MDL_CAR_MOTOR_dischargeNoWork=3,                //无效

} MDL_CAR_MOTOR_DischaSt_E;

//接收的0x314消息
typedef struct MDL_CAR_V5V7_0x314Rx_MESSAGE_STRUCT
{
    sint16  VCU_MotorTorReq;                    //驱动电机扭矩请求 -3000~3000
    sint16  VCU_MotorSpdReq;                    //驱动电机转速请求 -12000~12000
    uint8  VCU_AccPosition;                     //油门深度 0~100
    MDL_CAR_MOTOR_MODE_E  VCU_MotorWorkModReq;  //驱动电机模式请求
    boolean  VCU_MCUEnCmd;                      //MCU使能控制 0：不使能 1：使能
    boolean  VCU_HandBrkSts;                    //手刹 0：非法 1：合法
    boolean  VCU_BrkSts;                        //刹车 0：非法 1：合法
    MDL_CAR_MOTOR_ABSWorks_E VCU_ABSWorkSts;    //ABS工作状态
    MDL_CAR_MOTOR_GearSts_ENUM VCU_GearSts;     //档位
    boolean VCU_ActiveDischg;                   //主动泄放 0：:无效 1：有效
    uint8 VCU_Life;                             //VCU生命计数
} MDL_CAR_V5V7_0x314Rx_MESSAGE_S;

//接收的0x315消息
typedef struct MDL_CAR_V5V7_0x315Rx_MESSAGE_STRUCT
{
    MDL_CAR_MOTOR_KeyPosition_E  VCU_KeyPosition;                   //钥匙信号状态
    MDL_CAR_MOTOR_PwrOffAllow_E  VCU_PwrOffAllow;                   //上下电允许指令
    boolean  VCU_DCDCEnableOut;                                     //DCDC使能 0：停机 1：启动
    boolean  VCU_ReadyLamp;                                         //Ready 0：Ready灭:1：Ready亮
    boolean  VCU_QuickChargeRelayCmd;                               //快充接触器指令 0:快充接触器断开 1：快充接触器闭合
    boolean  VCU_SlowChargeRelayCmd;                                //慢充接触器指令  0:慢充接触器断开 1:慢充接触器闭合
    boolean  VCU_DefrostRelayCmd;                                   //电除霜接触器指令   0:电除霜接触器断开 1:电除霜接触器闭合
    boolean  VCU_AuxMainPosRelayCmd;                                //辅助回路主接触器指令   0:辅助回路主接触器断开 1:辅助回路主接触器闭合
    boolean  VCU_StuMainPosRelayCmd;                                //上装回路主接触器指令    0:上装回路主接触器断开 1:上装回路主接触器闭合
    MDL_CAR_MOTOR_LmtPwrLevel_E VCU_LmtPwrLevel;                    //限功等级
    boolean  VCU_MainPosRelayCmd;                                   //主正接触器指令     0:主正断开 1:主正闭合
    boolean  VCU_SLowChargeUnlock;                                  //慢充解锁信号     0:慢充解锁信号无效 1:慢充解锁信号有效

} MDL_CAR_V5V7_0x315Rx_MESSAGE_S;

/* 叉车控制输入 */
typedef struct
{
    uint16 gear;
    sint16 speedCmdFromVCU;
    float32 speedFb;
    uint8 footBreakSignal;
    uint8 handBrakeSignal;
    sint8 SpdNegFlag;
} ForkliftCtrlIn_S;

/* TD 微分器 */
typedef struct
{
    float32 r;
    float32 h;
    float32 v1;
    float32 v2;
}TD_S;

/* 叉车运行状态枚举 */
typedef enum
{
    STATE_NORMAL_RUN,         /* 普通运行 */
    STATE_HOLD_SLOPE,         /* 驻坡 */
    STATE_SLIDE_CTRL,         /* 自动溜坡（150rpm 受控） */
    STATE_MOTOR_LOCKED,       /* 堵转 */
    STATE_OVERLOAD,         /* 过载 */
} ForkliftState_E;

/* 堵转/超载判断结果枚举 */
typedef enum
{
    NORMAL,
    STALL,
    OVERLOAD
} CHECK_RESULT_E;

/* 堵转处理阶段枚举 */
typedef enum
{
    STALL_STAGE_CHECK,         /* 堵转检查阶段 */
    STALL_STAGE_TRQ_WEAKEN,     /* 衰减一点扭矩，看看车速反应，判断是平地还是坡道堵转 */
    STALL_STAGE_SLIDE_CTRL,     /* 坡道堵转，然后进入溜坡 */
    STALL_STAGE_FLAT_TRQ_CLEAR,     /* 平地堵转，然后进入清零扭矩 */
} StallStage_E;

// 过载处理阶段枚举
typedef enum
{
    OVERLOAD_STAGE_CHECK,           /* 过载检查阶段 */
    OVERLOAD_STAGE_HOLD_SLOPE,      /* 第二阶段：驻坡 */
    OVERLOAD_STAGE_SLIDE,           /* 第三阶段：溜坡 */
} OverloadStage_E;

/* 手刹处理阶段枚举 */
typedef enum
{
    HAND_BRAKE_IDLE,             /* 空闲状态 */
    HAND_BRAKE_SPEED_DEC,       /* 减速阶段（降转速） */
    HAND_BRAKE_TORQUE_DEC,      /* 保持阶段（降扭矩） */
    HAND_BRAKE_DONE              /* 完成阶段（扭矩已降到0） */
} HandBrakeStage_E;

/* 叉车控制系统结构体 */
typedef struct ForkliftCtrl_STRUCT
{
    /* 当前状态 */
    ForkliftState_E currentState;

    /* TD微分器 */
    TD_S speedCmdTD;

    /* 输入信号 */
    uint16 gear;
    sint16 speedCommandFromVCU;
    sint16 speedCommandFromVCUZ;
    sint32 speedCommandStepOut;
    float32 speedCommandAfterStep;        /* 斜坡之后速度指令 (rpm) */
    float32 speedCommandProfileGeneration;       /* 速度指令 (rpm) 曲线规划 */
    float32 speedCommandRef;       /* 速度指令 (rpm) 最终输入PI控制器 */
    float32 speedFeedback;       /* 速度反馈 (rpm) */
    uint8 footBrakeSignal;       /* 脚刹信号 (0:无效, 1:有效) */
    uint8 handBrakeSignal;       /* 手刹信号 (0:无效, 1:有效) */
    sint8 SpdNegFlag;

    /* 转速指令step */
    uint16 speedStep;

    // 扭矩上下限
    float32 trqMin;
    float32 trqMax;

    // 速度上下限 * 10
    sint32 speedMin;
    sint32 speedMax;

    /* 输出 */
    uint8 rpmPIRunFlag;          /* 速度PI控制器是否需要运行 (1:需要, 0:不需要) */
    sint8 rpmPIResetErr1Flag;        /* 在转速指令跳变时复位err1 */
    float32 torqueOut;          /* 扭矩输出 (Nm) */

    /* 切换档位 */
    uint16 gearZ;
    uint16 gearChangeFlag;
    uint16 gearChangeIntervalThreshold;        /* 档位切换间隔时间阈值 (ms) */
    uint16 gearChangeTimeCount;

    /* 坡道控制参数 */
    sint16 slopeHoldTime;       /* 驻车保持时间 (ms) */
    float32 slopeHoldTorque;     /* 驻坡扭矩阈值 (Nm) */
    sint16 slopeExitTime;       /* 退出驻车保持时间 (s) */
    float32 slopeExitTorque;     /* 退出驻坡扭矩 (Nm) */

    /* 堵转/超载检测参数 */
    float32 stall_OverLoad_SpeedThreshold1;         /* 速度阈值1 (rpm) */
    float32 stall_OverLoad_SpeedThreshold2;         /* 速度阈值1 (rpm) */
    float32 stall_OverLoad_SpeedThreshold3;         /* 速度阈值1 (rpm) */
    float32 stall_OverLoad_EnterTorqueThreshold;            /* 进入堵转扭矩阈值 (Nm) */
    float32 stall_OverLoad_ExitTorqueThreshold;            /* 退出堵转扭矩阈值 (Nm) */
    sint16 stallDetectTimeThreshold;        /* 堵转检测时间 (ms) */
    sint16 stallFlatZeroTorqueTimeThreshold;         /* 堵转平地0扭矩时间 (ms) */
    float32 stallTorqueSave;            /* 堵转扭矩保存 */

    sint16 stallTorqueWeakenTimeThreshold;   /* 堵转保护第一阶段扭矩衰减时间 (ms) */
    float32 stallTorqueWeakenCheckSpeed;     /* 堵转保护第一阶段扭矩衰减时，检测速度 */
    float32 stallTorqueWeakenValue1;     /* 堵转保护第一阶段扭矩衰减时，检测速度 */
    float32 stallTorqueWeakenValue2;     /* 堵转保护第二阶段(平地阶段)扭矩衰减时，检测速度 */
    sint16 stallSlopeExitTimerCount;              /* 退出堵转溜坡计时器 (ms) */
    int stallSlideDirection;                /* 溜坡方向标志 (1:正向, -1:反向, 0:无) */
    uint8 stallSlideExitFlag;               /* 退出溜坡标志 (1:满足退出条件, 0:不满足) */
    float32 stallSlideControlSpeed;           /* 堵转溜坡控制速度 (rpm) */

    /* 堵转处理状态 */
    StallStage_E stallStage;
    sint16 stallTimerCount;            /* 堵转模块计时器 (ms) */

    /* 超载检测参数 */
    OverloadStage_E overloadStage;
    float32 overloadSpeedCmdThreshold;   /* 超载速度指令阈值 (rpm) */
    float32 overloadSpeedDiffThreshold;  /* 超载速度偏差阈值 (rpm) */
    float32 overloadTorqueThreshold;   /* 超载扭矩阈值 (nm) */
    sint16 overloadDetectTime;          /* 超载检测时间 (ms) */
    sint16 overloadSlopeHoldTime;            /* 超载驻坡保持时间 (ms) */
    int overloadSlideDirection;                /* 溜坡方向标志 (1:正向, -1:反向, 0:无) */
    sint16 overloadSlopeExitTimerCount;              /* 退出堵转溜坡计时器 (ms) */
    uint8 overloadSlideExitFlag;               /* 退出溜坡标志 (1:满足退出条件, 0:不满足) */
    sint16 overloadTimeCount;              /* 超载模块计时器 (ms) */
    uint8 overloadFlag;                  /* 超载标志 (1:满足超载条件, 0:不满足) */

    /* 驻坡状态变量 */
    sint16 slopeHoldTimerCount;              /* 驻坡保持计时器 (ms) */
    sint16 slopeExitTimerCount;              /* 退出驻坡计时器 (ms) */
    int slideDirection;                /* 溜坡方向标志 (1:正向, -1:反向, 0:无) */
    uint8 slideExitFlag;               /* 退出溜坡标志 (1:满足退出条件, 0:不满足) */

    /* 自动溜坡参数 */
    float32 slideControlSpeed;           /* 溜坡控制速度 (rpm) */

    /* 手刹处理状态 */
    HandBrakeStage_E handBrakeStage;    /* 手刹处理阶段 */
    float32 handBrakeTorqueSave;         /* 手刹闭合时保存的扭矩值 */

} ForkliftCtrl_S;

/* API函数声明 */

/**
 * @brief 初始化叉车控制系统
 * @param ctrl 叉车控制系统指针
 */
void ForkliftCtrl_Init(ForkliftCtrl_S *ctrl);

/**
 * @brief 更新输入信号
 * @param ctrl 叉车控制系统指针
 * @param input
 */
void ForkliftCtrl_UpdateInputs(ForkliftCtrl_S *ctrl, ForkliftCtrlIn_S *input);

/**
 * @brief 执行控制周期（1ms调用一次）
 * @param ctrl 叉车控制系统指针
 */
void ForkliftCtrl_ControlCycle(CTRL_pi_S* p, ForkliftCtrl_S *ctrl,ForkliftCtrlIn_S *input);


typedef enum MOTOR_CTRL_ALL_ERROR_FAULT_ENUM
{
    MOTOR_CTRL_Software_OC,                //软件过流
    MOTOR_CTRL_Hard_OC,                    //硬件过流
    MOTOR_CTRL_IGBT_DRIVER_UV,          //驱动欠压
    MOTOR_CTRL_LowVolt_UV,                 //低压欠压
    MOTOR_CTRL_Software_OV,                //软件过压
    MOTOR_CTRL_ResolverFault,              //旋变故障
    MOTOR_CTRL_CurrentLeakage,              //漏电流故障、缺相故障
    MOTOR_CTRL_Software_UV,                //软件欠压
    MOTOR_CTRL_CurrMonFault,               //电流检测异常故障 电流零漂故障
    MOTOR_CTRL_DischargeFault,              //主动放电故障
    MOTOR_CTRL_Hard_OV,                    //硬件过压

    MOTOR_CTRL_MotorOverTemperature,       //电机过温故障
    MOTOR_CTRL_MotorOverTemperatureWarn,       //电机过温预警
    MOTOR_CTRL_InvOverTemperature,         //控制器过温故障
    MOTOR_CTRL_InvOverTemperatureWarn,      //控制器过温预警
    MOTOR_CTRL_OverLoad,              //过载故障
    MOTOR_CTRL_IgbtJunctionOTwarn,              //IGBT结温报警
    MOTOR_CTRL_IgbtJunctionOT,              //IGBT结温故障
    MOTOR_CTRL_MotorTempBrake,          //电机温度传感器故障

    MOTOR_CTRL_CAN2InitFault,              //初始化故障
    MOTOR_CTRL_CAN2SendTimeOut,              //发送超时故障
    MOTOR_CTRL_EEPROM_Fault,              //eeprom读写故障
    MOTOR_CTRL_CAN2ReceiveTimeOut,              //接收超时故障
    MOTOR_CTRL_CAN2BusOff,              //Busoff故障

    MOTOR_CTRL_AlarmOperateOrder,
    MOTOR_CTRL_AlarmHighSpeedStop,
    MOTOR_CTRL_AlarmHighSpeedDir,
    MOTOR_CTRL_AlarmHighTorqueStop,

    MOTOR_CTRL_OverSpd,                    //控制器超速故障

    MOTOR_CTRL_PowerModuleFault,           // 功率模块故障

    MOTOR_CTRL_ERROR_FAULT_SUM                         //故障总数

} MOTOR_CTRL_ALL_ERROR_FAULT_E;

typedef enum MOTOR_CTRL_ALL_ERROR_WARN_ENUM
{

    MOTOR_CTRL_CtrlBoardOverTemperatureWarn,              //控制板过温预警
    MOTOR_CTRL_ERROR_WARN_SUM                         //故障总数

} MOTOR_CTRL_ALL_ERROR_WARN_E;

//定义故障等级枚举
typedef enum MDL_ERRCTRL_error_LEVEL {
    MDL_ERRCTRL_error_LEVEL_0,
    MDL_ERRCTRL_error_LEVEL_1,
    MDL_ERRCTRL_error_LEVEL_2,
    MDL_ERRCTRL_error_LEVEL_3,
} MDL_ERRCTRL_error_LEVEL_E;

//定义故障码枚举
typedef enum MDL_ERRCTRL_error_CODE {

      MDL_ERRCTRL_error_CODE_NONE,
      MDL_ERRCTRL_error_CODE_PowerModuleFault = 101,  //功率模块故障
      MDL_ERRCTRL_error_CODE_OverOffsets = 102,  //自检故障，零漂故障
      MDL_ERRCTRL_error_CODE_ResolverFault = 109,//旋变故障109
      MDL_ERRCTRL_error_CODE_Hardware_OV = 108,//29母线过压
      MDL_ERRCTRL_error_CODE_OverSpeed = 107,//77超速故障
      MDL_ERRCTRL_error_CODE_Hardware_OC = 105,//2母线过流
      MDL_ERRCTRL_error_CODE_LowVolt_UV = 103,//4母线欠压
      MDL_ERRCTRL_error_CODE_MotorOverTemperature = 104,//70电机过温
      MDL_ERRCTRL_error_CODE_InvOverTemperature = 106,//65功率板过温
      MDL_ERRCTRL_error_CODE_CAN2Fault = 110, //36    未做can故障
//102 电流零漂故障
//101  驱动故障


//    MDL_ERRCTRL_error_CODE_NONE,
//    MDL_ERRCTRL_error_CODE_Software_OC = 1,
//    MDL_ERRCTRL_error_CODE_Hardware_OC = 2,
//    MDL_ERRCTRL_error_CODE_IgbtDriver_UV = 3,
//    MDL_ERRCTRL_error_CODE_LowVolt_UV = 4,
//    MDL_ERRCTRL_error_CODE_Software_OV = 5,
//    MDL_ERRCTRL_error_CODE_ResolverFault = 109,//7
//    MDL_ERRCTRL_error_CODE_CurrentLeakage = 8,
//    MDL_ERRCTRL_error_CODE_Software_UV = 10,
//    MDL_ERRCTRL_error_CODE_OverOffsets = 11,
//    MDL_ERRCTRL_error_CODE_DischargeFault = 17,
//    MDL_ERRCTRL_error_CODE_Hardware_OV = 108,//29
//    MDL_ERRCTRL_error_CODE_CAN2InitFault = 36,
//    MDL_ERRCTRL_error_CODE_CAN2SendTimeOut = 37,
//    MDL_ERRCTRL_error_CODE_EEPROM_Fault = 40,
//    MDL_ERRCTRL_error_CODE_CAN2ReceiveTimeOut = 41,
//    MDL_ERRCTRL_error_CODE_CAN2BusOff = 45,
//    MDL_ERRCTRL_error_CODE_InvOverTemperatureWarn = 64,
//    MDL_ERRCTRL_error_CODE_InvOverTemperature = 65,
//    MDL_ERRCTRL_error_CODE_OverLoad = 66,
//    MDL_ERRCTRL_error_CODE_IgbtJunctionOTWarn = 67,
//    MDL_ERRCTRL_error_CODE_IgbtJunctionOT = 68,
//    MDL_ERRCTRL_error_CODE_MotorOverTemperatureWarn = 69,
//    MDL_ERRCTRL_error_CODE_MotorOverTemperature = 70,
//    MDL_ERRCTRL_error_CODE_MotorTempBrake = 72,
//    MDL_ERRCTRL_error_CODE_AlarmOperateOrder = 73,
//    MDL_ERRCTRL_error_CODE_AlarmHighSpeedStop = 74,
//    MDL_ERRCTRL_error_CODE_AlarmHighSpeedDir = 75,
//    MDL_ERRCTRL_error_CODE_AlarmHighTorqueStop = 76,
//    MDL_ERRCTRL_error_CODE_OverSpeed = 107,//77

}MDL_ERRCTRL_error_CODE_E;


/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION                                              *
 *************************************************************************************************************/
extern ForkliftCtrl_S mdl_ForkliftCtrl;
extern uint8 allErrorFaultCode[MOTOR_CTRL_ERROR_FAULT_SUM];
extern uint8 allErrorFaultLevel[MOTOR_CTRL_ERROR_FAULT_SUM];


extern void PreSpeedLoopForForkLift(CTRL_pi_S* p, float32* ref, float32* fdb,sint16 *SpdNegFlag);
extern void SpeedLoopForForkLift(CTRL_pi_S* p, float32* ref, float32* fdb, float32* trqOut);
extern MDL_ERRCTRL_error_CODE_E getErrorCode(void);
extern MDL_ERRCTRL_error_LEVEL_E getErrorLevel(void);


typedef struct {
    float b0, b1, b2;    // 分子系数
    float a1, a2;        // 分母系数
    float x_prev1;       // 前一个输入
    float x_prev2;       // 前两个输入
    float y_prev1;       // 前一个输出
    float y_prev2;       // 前两个输出
} NotchFilter;

extern void MDL_ForkliftCtrl_FaultWarnInit(void);
extern void MDL_ForkliftCtrl_Init(void);
extern void initNotchFilter(NotchFilter* filter, float centerFreq, float sampleRate, float Q);
extern void clearNotchFilter(NotchFilter* filter);
extern float processNotchFilter(NotchFilter* filter, float input);

#endif /* APP_MODULES_MDL_CAR_H_ */
