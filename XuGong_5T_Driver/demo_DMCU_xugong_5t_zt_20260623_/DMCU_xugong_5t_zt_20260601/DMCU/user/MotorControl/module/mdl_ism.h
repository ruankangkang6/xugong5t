/*********************************************************************************************************//**
 * @file    mdl_ism.h                                                                                        *
 * @authors                                                                                                  *
 * @brief   Inverter State Machine (ISM) header file.                                                        *
 *************************************************************************************************************
                                                                                                             *
 ************************************************************************************************************/

#ifndef MDL_ISM_H_
#define MDL_ISM_H_

#define Ignition_DebugMode

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "Data_Types.h"
#include "ctrl_errors.h"
#include "mdl_car.h"
#include "mdl_caps_charge_monitor.h"

/*************************************************************************************************************
 *                                  DEFINES                                                                  *
 *************************************************************************************************************/
#define TORQUE_PRECISION        10
#define CMD_TORQUE_FACTR_DIV    (0.1f)

/*************************************************************************************************************
 *                                  ENUMERATIONS                                                             *
 *************************************************************************************************************/
//! ISM state enumeration
typedef enum MDL_ISM_state_ENUM
{
    MDL_ISM_state_START = 1u,    //!< Default state after power-on
    MDL_ISM_state_WAIT,          //!< Wait
    MDL_ISM_state_READY,         //!< Ready
    MDL_ISM_state_SETUP,         //!< State which handles OFFCAR requests (XCP, BL, Angle Calibration)
    MDL_ISM_state_RUN,           //!< Inverter running
    MDL_ISM_state_LOCKOUT,       //!< Inverter is in the lockout
    MDL_ISM_state_DISCHARGE,     //!< Discharge capacitors bank
    MDL_ISM_state_SHUT_DOWN,     //!< Inverter will turn itself off - all the power supplies
    MDL_ISM_state_FAULT,         //!< Fault

    MDL_ISM_state_COUNT          //!< Number of possible states
} MDL_ISM_state_E;

/*************************************************************************************************************
 *                                  UNIONS                                                                   *
 *************************************************************************************************************/
//! ISM state error union
typedef union MDL_ISM_errState_UNION
{
    uint32 R;
    struct
    {
        uint32 start     : 1;
        uint32 wait      : 1;
        uint32 ready     : 1;
        uint32 run       : 1;
        uint32 setup     : 1;
        uint32 lockout   : 1;
        uint32 discharge : 1;
        uint32 shutdown  : 1;
        uint32           : 24;
    } B;
} MDL_ISM_errState_U;

//! ISM event error union
typedef union MDL_ISM_errEvent_UNION
{
    uint32 R;

    struct
    {
        uint32 ignitionSequence                         : 1; //!< ignition sequence is wrong
        uint32 sysFaultActive                           : 1; //!< error module reports that the system fault is active
        uint32 initTimeout                              : 1; //!< initialisation error was not handled
        uint32 earlyEnable                              : 1; //!< Inverter enable request was received
        uint32 dischargeTimeOut                         : 1; //!< Discharge timeout error was not handled 
        uint32 voltageDischargeVoltageTooLow            : 1; //!< Discharge voltage is too low
        uint32 voltageDischargeFailure                  : 1; //!< Discharge failure 
        uint32                                          : 25;
    } B;
} MDL_ISM_errEvent_U;

/*************************************************************************************************************
 *                                  DATA STRUCTURES                                                          *
 *************************************************************************************************************/
//! ISM error structure
typedef struct MDL_ISM_err_STRUCT
{
    MDL_ISM_errState_U state;                      //!< state errors
    MDL_ISM_errEvent_U event;                      //!< event errors
} MDL_ISM_err_S;

//ISM 调试CAN命令
typedef struct MDL_ISM_cmds_STRUCT
{
    sint16  cmdTorque;                  
    sint16  cmdSpeed;                   
    sint16  cmdIs;
    sint16  cmdTheta;
    sint16  idCmd;
    sint16  iqCmd;
    boolean ControlSwitch         ; //!< 0表示上位机控制，对应调试CAN     1表示VCU控制，对应整车CAN
    boolean AngleAlign            ; //!< 电机零位对齐请求
    boolean dischargeInverter_REQ ; //!< 主动放电请求
    boolean enableInverter_REQ    ; //!< 使能逆变器请求
    boolean cmdDirectionReference ; //!< 电机方向参考，意思是：车往前走，正扭矩时，电机是正转还是反转
    uint8 cmdDriveMode_MUX        ; //!< 驱动模式
    //TODO:增加弱磁模式
    uint8 cmdFieldWeakenMode      ; //!< 弱磁模式，0:退出，1:进入
} MDL_ISM_cmds_S;

//ISM 控制命令接收
typedef struct MDL_ISM_RxFromSwcCmd_STRUCT
{
    MDL_ISM_cmds_S                      driveCmd_m;
//    MDL_CAR_V5V7_0x314Rx_MESSAGE_S      car314RxCmd_m;
//    MDL_CAR_V5V7_0x315Rx_MESSAGE_S      car315RxCmd_m;
    uint8                               errClrCmd_m;
} MDL_ISM_RxFromSwcCmd_S;

//! ISM handle structure
typedef struct MDL_ISM_handle_STRUCT
{
    uint32                      initTimeoutVal;         //!< ISM initialisation MAX time
    uint8                       direction;              //!< 电机方向
//  boolean                      calibrationActive;         //!< if TRUE, calibration is in progress
    boolean                      currCalib_result;      //!< FOC电流零漂差校准结果
    boolean                      angleCalib_request;    //!< 角度校准请求
    boolean                      angleCalib_Finished;    //!< 角度校准完成
//    boolean                     ismInitFinishFlag;      //!< ISM初始化完成
    MDL_ISM_cmds_S              driveCmd;               //!< ISM 驱动命令
    uint8                       errorClearCmd;          //!< 清除故障命令

} MDL_ISM_handle_S;

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DECLARATION                                             *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DECLARATION                                             *
 *************************************************************************************************************/
void MDL_ISM_init(ERR_E * err);
void get_ismCmdRx(void);
void MDL_ISM_handler(void);//void MDL_ISM_handler(MDL_ISM_RxFromSwcCmd_S *param);
MDL_ISM_err_S   MDL_ISM_getErrors(void);
MDL_ISM_state_E MDL_ISM_getState(void);
boolean          MDL_ISM_getIgnStatus(void);
boolean          MDL_ISM_getDischargeStatus(void);
void MDL_ISM_ClearLockOut(void);
void MDL_ISM_ClearIgnition(void);
void MDL_ISM_ClearErr(void);
sint16 MDL_ISM_ramp(sint16 in, sint16 out, uint16 step, sint32 lowerLimit, sint32 uperLimit);
sint16 MDL_ISM_TorqueRamp(sint16 in, sint16 out, uint16 step, sint32 lowerLimit, sint32 uperLimit);
float32 MDL_ISM_ramp_float(float32 in, float32 out, float32 step, float32 lowerLimit, float32 uperLimit);
sint32 MDL_ISM_ramp_32bit(sint32 in, sint32 out, uint32 step, sint32 lowerLimit, sint32 uperLimit);
void MDL_ISM_setIgnition(boolean in);
MDL_CAPS_MON_dischargeStatus_E MDL_ISM_getDischargeSt(void);


extern boolean GetEnableState();

#endif // #ifndef MDL_ISM_H_

/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
