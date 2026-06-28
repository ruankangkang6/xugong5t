/*********************************************************************************************************//**
 * @file    foc.h                                                                                            *
 * @authors                                                                                                *
 * @brief   Field-Oriented Control (FOC) header file.                                                        *
 *************************************************************************************************************

 *************************************************************************************************************/

#ifndef FOC_H_
#define FOC_H_

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "Data_Types.h"
#include "ctrl_errors.h"
#include "mdl_debug_param.h"
#include "mdl_lowpass_flt.h"
#include "control.h"
#include "mdl_test.h"

/*************************************************************************************************************
 *                                  DEFINES                                                                  *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  ENUMERATIONS                                                             *
 *************************************************************************************************************/
//! FOC drive mode enumeration
typedef enum FOC_driveMode_ENUM
{
    FOC_driveMode_DISABLED      = 0u,       //!< disabled mode
    FOC_driveMode_TORQUE        = 1u,       //!< torque mode
    FOC_driveMode_SPEED         = 2u,       //!< speed mode - not supported at the moment!
    FOC_driveMode_CURRENT       = 3u,       //!< is theta current mode
    FOC_driveMode_AGING   = 4u        //!< 电感老化
} FOC_driveMode_E;

//! FOC drive direction enumeration
typedef enum FOC_driveDir_ENUM
{
    FOC_driveDir_FORWARD = 0u,         //!< forward direction
    FOC_driveDir_REVERSE = 1u          //!< reverse direction
} FOC_driveDir_E;

//! FOC internal state enumeration - used to differentiate between motor control operation and calibration
typedef enum FOC_state_ENUM
{
    FOC_state_NORMAL = 0u,             //!< state in which motor control is performed
    FOC_state_CALIBRATE_CURRENTS,      //!< state in which current calibration is done
    FOC_state_CALIBRATE_ANGLE          //!< state in which angle calibration is done
} FOC_state_E;

//! FOC enumeration used to request one of possible calibration options
typedef enum FOC_calibrate_ENUM
{
    FOC_calibrate_CURRENTS = 0u,       //!< current calibration request
    FOC_calibrate_ANGLE                //!< angle calibration request
} FOC_calibrate_E;

/*************************************************************************************************************
 *                                  UNIONS                                                                   *
 *************************************************************************************************************/
//! FOC errors union
typedef union FOC_err_UNION
{
    uint32 R;
    struct
    {
        uint32 controlTiming      : 1;
        uint32 unknownState       : 1;

        uint32 resolverHwFault    : 1;  //!<旋变硬件错误
        uint32 resolverRequest    : 1;  //!<请求旋变超时
        uint32 resolverSysFault   : 1;  //!<旋变系统故障

        uint32 currentMeasurement : 1;
        uint32 currentTiming      : 1;
        uint32 currentFresh       : 1;
        uint32 voltageFresh       : 1;    //!<电压更新故障标志位故障

        uint32 phaseOvercurrentA  : 1;    //!<A相过流
        uint32 phaseOvercurrentB  : 1;    //!<B相过流
        uint32 phaseOvercurrentC  : 1;    //!<C相过流
        uint32 currentLeakage     : 1;    //!<漏电流
        uint32 dcOvervoltage      : 1;    //!<直流母线过压
        uint32 dcUndervoltage     : 1;    //!<直流母线欠压
        uint32 overSpeed          : 1;    //!<超速故障

        uint32                    : 16;
    } B;
} FOC_err_U;

//硬件检测到的故障  低电平表示故障
typedef union FOC_hdwareDetect_err_UNION
{
    uint32 R;
    struct
    {
        uint32 Fault_H_m        : 1; //!<高有效
        uint32 Fault_L_m        : 1; //!<高有效
        uint32 UVLO_H_m         : 1; //!<高有效
        uint32 UVLO_L_m         : 1; //!<高有效
        uint32 Hd_OC_U_m        : 1; //!<高有效
        uint32 Hd_OC_V_m        : 1; //!<高有效
        uint32 Hd_OC_W_m        : 1; //!<高有效
        uint32 HardwareOV       : 1; //!<高有效
        uint32 OpenCase         : 1; //!<高有效
        uint32 HvLock           : 1; //!<高有效
        uint32 ModuleFault      : 1; //!<高有效
        uint32                  : 21;

    } B;
} FOC_hdwareDetect_err_U;

//! FOC feedback structure
typedef struct FOC_feedback_STRUCT
{
    boolean  enabled;                   //!< 逆变器使能标志位
    uint8 mode;                         //!< 模式反馈
    uint8 direction;                    //!< 速度方向反馈
    float32  speed;                     //!< 反馈转速 rad/s
    float32  midSlowSpeed;              //!< 中慢滤波反馈转速 in rad/s
    float32  speedToVCU;                //!< 慢滤波反馈转速 in rad/s
    float32  speedToVCURpm;             //!< 反馈转速 rpm
    float32  angle;                     //!< 反馈角度 degrees
    uint32   thm;                       //!< 机械角度 degree
    float32  posTorqueLimit;            //!< 正极限扭矩
    float32  negTorqueLimit;            //!< 负极限扭矩
    float32  torqueRef;                 //!< 参考扭矩
    float32  speedRef;                  //!< 参考速度
    sint16 torqueDirect;                //!< can信息中的直接扭矩指令
    float32  trqRef_BF_Damp;            //叠加防抖前的扭矩指令
    float32  trqRef_Fnl;                //叠加防抖后的扭矩指令
    float32  idRef;                     //!< 反馈的参考id指令
    float32  iqRef;                     //!< 反馈的参考iq指令
    float32  idMeas;                    //!< 测试id电流
    float32  iqMeas;                    //!< 测试iq电流
    float32  iA;                        //!< A相电流反馈
    float32  iB;                        //!< B相电流反馈
    float32  iC;                        //!< C相电流反馈
    float32  iMax;                      //!< 三相电流最大值反馈
    float32  fieldWeakening_id;         //!< 弱磁环输出电流反馈
    float32  modulationRatio;           //!< 调制度反馈
    float32  iDc;                       //!< DC电流反馈
    float32  vDc;                       //!< DC电压反馈
    float32  slowvDc;                   //!< 慢滤波DC电压反馈
    float32  dutycycleA;                //!< A相占空比
    float32  dutycycleB;                //!< B相占空比
    float32  dutycycleC;                //!< C相占空比
    float32  udPI;                      //!< PI输出Ud
    float32  uqPI;                      //!< PI输出Uq
    float32  udFF;                      //!< 前馈Ud
    float32  uqFF;                      //!< 前馈Uq
    float32  udRef;                     //!< 参考Ud
    float32  uqRef;                     //!< 参考Uq
    uint16 angleoffset_fb;              //!< 零位反馈
    float32 deathComVoltAlpha;          //!< 死区补偿ualpha反馈
    float32 deathComVoltBeta;           //!< 死区补偿ubeta反馈
    uint8 deathsector;                  //!< 死区补偿计算扇区
    uint8 svmsector;                    //!< svpwm计算扇区
    uint8 openCircuit;                  //!< 开路标志位
    uint8 shortCircuit;                 //!< 短路标志位
    FOC_hdwareDetect_err_U hardErr;    //!< 硬件故障标志位
    FOC_err_U focErr;                  //!< FOC故障标志位
    float32  Ualpha_5th_com_FB;         //5th谐波注入alpha轴补偿值反馈
    float32  Ubeta_5th_com_FB;          //5th谐波注入beta轴补偿值反馈
    float32  Ualpha_7th_com_FB;         //7th谐波注入alpha轴补偿值反馈
    float32  Ubeta_7th_com_FB;          //7th谐波注入beta轴补偿值反馈
    uint8 overMod_sector;               //过调制区
    uint8 overMod_sector_limVolt;       //过调制区
    //TODO:增加弱磁模式
    uint8 fieldWeakenMode;
} FOC_feedback_S;

//! FOC drive command structure
typedef struct FOC_driveCmd_STRUCT
{
    boolean  enable;                    //!< 使能开波指令
    uint8 mode;                         //!< 驱动模式指令
    boolean  direction;                 //!< 驱动方向指令,0 positive 1 negative
    float32  torque;                    //!< 扭矩指令
    sint16  torqueDirectCmd;             //!< 直接指令信息，没有斜坡
    float32  speed;                     //!< 转速指令
    float32  iq;                        //!< iq电流指令
    float32  id;                        //!< id电流指令
    float32  is;                        //!< is电流指令
    sint16 thetaCmd;                    //!< 标定的角度
    boolean  angleAlign;                //!< 加入旋变零位标定

    uint32 th_m_autoCalZero;            //!< 机械位置信息 {0..4095},经过零位补偿后旋变采样值
    float32   w_m_autoCalZero;          //!< 机械角速度 (rad/s)
    boolean  angleOffsetFlag;           //!< 角度辨识标志位
    boolean   enterEstimateFlag;        //!< 进入辨识标志位
    //TODO:进入弱磁模式
    uint8 fieldWeakenMode;

#ifdef AUTO_MOTOR_PARAMETER_CAL
    //计算电阻所用参数
    float32 d1_cal;
    float32 d2_cal;
    float32 d3_cal;
    //计算电感所用参数
    float32 ud_ref;             //输出ud
    float32 uq_ref;             //输出uq
    float32   w_m;              //!< Mechanical speed measurement (rad/s)
    uint32 th_m_init;           //角度初始值
    uint32 th_m_out;            //角度设定值
    float32 angle_step;         //角度步进值
    boolean already_inited;     //初始化标志位
#endif

} FOC_driveCmd_S;

//! FOC处理
typedef struct FOC_handle_STRUCT
{
    boolean          motorEnabled;                  //!< 使能开波标志位
    boolean          angleRequested;                //!< 请求角度标志位
    boolean          angleStored;                   //!< 角度接收更新标志位
//    boolean          angleCalib_request;          //!< 零位标定请求
    boolean          angleCalibrate_finished;       //!< 旋变零位校准完成标志位
    boolean          currentsStored;                //!< 电流更新标志位
//  boolean          currentsCalibrate_Request;     //!< 电流零漂标定请求
    boolean         currentsCalibrate_finished;     //!< 电流校准完成标志位
    float32          posTorqueLimit;                //!< 扭矩正极值
    float32          negTorqueLimit;                //!< 扭矩负极值
    float32          speedRealTimeRpm;                 //实时速度，未滤波
    float32          speedEstimate;                 //!< 转速
    float32          speedLowLpEstimate;            //!< 慢滤波转速，给vcu
    float32          speedMidLowLpEstimate;         //!< 慢滤波转速，给查表用
    FOC_state_E     state;                          //!< FOC的状态
    FOC_driveCmd_S  command;                        //!< FOC 指令
    CTRL_io_S       controlValues;                  //!< FOC控制参数
    Ctrl_ParamSet_S Parameter;                      //!< 上位机下发的参数
    boolean          ShortCircuitFlag;              //!< 短路标志位
    boolean          OpenCircuitFlag;               //!< 开路标志位
    float32          iaRMS;                         //!< A相电流有效值
    float32          ibRMS;                         //!< B相电流有效值
    float32          icRMS;                         //!< C相电流有效值
    boolean          FreqchangeFlag;                //!< 变载频有效标志位

} FOC_handle_S;

/*************************************************************************************************************
 *                                  DATA TYPES                                                               *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DECLARATION                                             *
 *************************************************************************************************************/
//extern FOC_err_U         FOC_mErrors;
extern FOC_feedback_S    FOC_mFeedback;
//extern FOC_hdwareDetect_err_U   hardwareDetect_errors;
extern MDL_TestOpenLoop_Ctrl_S temp_ctrl;
//extern MDL_ANGLE_CAL_commutationAngle_S commutationAngleStruct;
extern uint16 angleOffsetBuffer;
extern uint16 angleOffsetRoughEstimate;
extern uint8 roughEstimateFinishFlag;
extern uint8 spdLoopEstimateStartFlag;
extern uint16 G_FocIsrCnt;

extern uint16 FreqIn;
extern uint8 change_flag;

extern FOC_handle_S   FOC_mHandle;

extern FOC_hdwareDetect_err_U HardwareFaultGlobal;
/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DECLARATION                                             *
 *************************************************************************************************************/
void FOC_init(ERR_E *err);
void FOC_stop(void);
void FOC_startHandler(void);
void FOC_measurementHandler(void);
void FOC_mainHandler(void);
void FOC_setCommand(FOC_driveCmd_S newCmd);
void FOC_setDebugParam(MDL_param_set_S *ParamSet);
void FOC_calibrate(FOC_calibrate_E variable);
void FOC_current_calibrate(void);
void FOC_clearError(void);
void FOC_setFreqFlag(boolean flag);
void FOC_subHandle(void);
FOC_feedback_S FOC_getFeedback(void);
FOC_feedback_S* FOC_getFeedbackPointer(void);
CTRL_io_S* FOC_getCtrlPointer(void);
float32 FOC_getSpdRealTime(void);
float32 FOC_getSpeed(void);
float32 FOC_getMidSlowSpeed(void);
float32 FOC_getSlowSpeed(void);
float32 FOC_getDCVoltage(void);
float32 FOC_getLowDCVoltage(void);
boolean FOC_getdirection(void);
float32 FOC_getAdaptTorqueCmd(void);
boolean FOC_calibration_check(FOC_calibrate_E variable);
FOC_err_U FOC_getErrors(void);
FOC_hdwareDetect_err_U FOC_get_hardwareDetect_Errors(void);
boolean FOC_getOverSpeedError(void);
boolean FOC_getFreqFlag(void);
boolean FOC_getPwmRuningFlag(void);
FOC_driveCmd_S FOC_getClearDrvCmd(void);
boolean FOC_getSysErr(void);
void FOC_UdUqOut_Filt(void);
#endif // #ifndef FOC_H_

/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
