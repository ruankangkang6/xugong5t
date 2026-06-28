/*********************************************************************************************************//**
 * @file   motor_main.h                                                                                      *
 * @author                                                                                                   *
 * @brief  motor control application header file.                                                            *
 *************************************************************************************************************                                                                                    *
 * Everything clear here. \o/                                                                                *
 *************************************************************************************************************/

#ifndef MOTOR_MAIN_H
#define MOTOR_MAIN_H

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "Data_Types.h"
#include "mdl_car.h"

/*************************************************************************************************************
 *                                  DEFINES                                                                  *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  ENUMERATIONS                                                             *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  DATA STRUCTURES                                                          *
 *************************************************************************************************************/
 //! 调试输入接口，后续整车接口可类似
typedef struct MOTOR_DebugIn_STRUCT
{
//    uint16 angle_calibrate;                 //电机零位标定指令
//    uint16 angleoffset;                     //电机零位标定量

    uint8 MotorPara_Ena;                    //电机参数使能
//    uint16 motor_Ld;                        //电机d轴电感
//    uint16 motor_Lq;                        //电机q轴电感
//    uint16 motor_Phi;                       //电机转子磁链
//    uint16 motor_Rs;                        //电机电阻
//    uint16 motor_PwmFreq;                   //PWM开关频率

    uint8 Kpi_CurLoop_Ena;                  //电流环使能
    uint8 Kpi_FWLoop_Ena;                   //弱磁环使能
    uint8 Kpi_SpdLoop_Ena;                  //转速环使能
//    uint16 FWLoop_Ki;                       //弱磁环KI
//    uint16 FWLoop_Kp;                       //弱磁环Kp
//    uint16 SpdLoop_Ki;                      //转速环环KI
//    uint16 SpdLoop_Kp;                      //转速环环Kp
//    uint16 Id_Ki;                           //Id电流环ki
//    uint16 Id_Kp;                           //Id电流环kp
//    uint16 Iq_Ki;                           //Iq电流环ki
//    uint16 Iq_Kp;                           //Iq电流环kp

    uint8 HJ5th_Ena;                        //5次谐波使能
    uint8 HJ7th_Ena;                        //5次谐波使能
//    uint8 HJ5th_Us_Set;                     //5次谐波us设置
//    uint16 HJ5th_UsTheta_Set;               //5次谐波theta设置
//    uint8 HJ7th_Us_Set;                     //7次谐波us设置
//    uint16 HJ7th_UsTheta_Set;               //7次谐波theta设置

//    uint8 Cpu_OverTemp;                     //CPU过温值
//    uint8 CtrlBoard_OverTemp;               //控制板过温值
//    uint8 DrvBoard_OverTemp;                //驱动板过温值
//    uint8 Motor_OverTemp;                   //驱动板过温值
//    uint8 Module_OverTemp;                  //IGBT模块过温值

//    uint16 OverCurrent;                     //过流值
//    uint16 OverVoltage;                     //过压值
//    uint16 UnderVoltage;                    //欠压值

    uint8 CurrentFltThres_Ena;              //电流故障使能
    uint8 IgbtTempFltThres_Ena;             //IGBT过温故障使能
    uint8 MtrTempFltThres_Ena;              //电机过温故障使能
    uint8 VoltageFltThres_Ena;              //电压故障使能

//    uint8 DirectionCmd;                     //电机方向指令
//    uint8 DischargeInverter;                //泄放指令
//    uint8 EnableInverter;                   //使能开波指令
//    uint8 ControlSwitch;                    //控制切换指令

//    uint16 MCU_User_Cmd1;                   //用户指令1
//    uint16 MCU_User_Cmd2;                   //用户指令2
//    uint8 DriveMode_Mux;                    //用户模式选择

//    uint8 ErrClrCmd;                        //故障清除指令
//    uint8 BootLoad_rx0;                     //boot接收数据
//    uint8 BootLoad_rx1;                     //boot接收数据
//    uint8 BootLoad_rx2;                     //boot接收数据
//    uint8 BootLoad_rx3;                     //boot接收数据
//    uint8 BootLoad_rx4;                     //boot接收数据
//    uint8 BootLoad_rx5;                     //boot接收数据
//    uint8 BootLoad_rx6;                     //boot接收数据
//    uint8 BootLoad_rx7;                     //boot接收数据

    uint8 DebugMuxData_Ena;

} MOTOR_DebugIn_S;

typedef union /*__attribute__((__packed__))*/ MOTOR_errorFlags_UNION
{
    uint64 R;
    struct {
        uint64 MCU_torqueLockout_ERR :1;                                //!< Torque lockout error flag.
        uint64 MCU_directionLockout_ERR :1;                             //!< Direction lockout error flag.
        uint64 MCU_overspeed_ERR :1;                                    //!< Motor overspeed error flag.
        uint64 MCU_moduleShortCircut_ERR :1;                            //!< Switching module short circuit error flag.
        uint64 MCU_phaseOvercurrent_ERR :1;                             //!< Motor phase overcurrent error flag.
        uint64 MCU_currentSensor_ERR :1;                                //!< Current sensor failure error flag.
        uint64 MCU_busOvervoltage_ERR :1;                               //!< High-voltage bus overvoltage error flag.
        uint64 MCU_busUndervoltage_ERR :1;                              //!< High-voltage bus undervoltage error flag.
        uint64 MCU_boardOvervoltage_ERR :1;                             //!< Low-voltage power supply (VBB) overvoltage error flag.
        uint64 MCU_boardUndervoltage_ERR :1;                            //!< Low-voltage power supply (VBB) undervoltage error flag.
        uint64 MCU_capsChargeTimeout_ERR :1;                            //!< Capacitors charge timeout error flag.
        uint64 MCU_capsDischargeTimeout_ERR :1;                         //!< Capacitors discharge timeout error flag.
        uint64 MCU_motorOvertemp_ERR :1;                                //!< Motor overtemperature error flag.
        uint64 MCU_moduleOvertemp_ERR :1;                               //!< Switching module overtemperature error flag.
        uint64 MCU_boardOvertemp_ERR :1;                                //!< Control board overtemperature error flag.
        uint64 MCU_systemOvertemp_ERR :1;                               //!< Inverter internal overtemperature error flag.
        uint64 MCU_CAN_sequence_ERR :1;                                 //!< CAN Message sequence incoherence error flag.
        uint64 MCU_CAN_counter_ERR :1;                                  //!< CAN message counter error flag.
        uint64 MCU_CAN_CRC_ERR :1;                                      //!< CAN message CRC error flag.
        uint64 MCU_CAN_timeout_ERR :1;                                  //!< CAN message not received timeout error flag.
        uint64 MCU_CAN_txError_ERR :1;                                  //!<
        uint64 MCU_ignition_ERR :1;                                     //!< IGNITION signal error flag.
        uint64 MCU_SBC_ERR :1;                                          //!< SBC detected error flag.
        uint64 MCU_resolver_ERR :1;                                     //!< Resolver interface detected error flag.
        uint64 MCU_MRAM_ERR :1;                                         //!< MRAM error flag.
        uint64 MCU_setupService_ERR :1;                                 //!< UDS/XCP/Bootloader error flag.
        uint64 MCU_tempSensor_ERR :1;                                   //!< 温度传感器故障
        uint64 MCU_focData_ERR :1;                                      //!< FOC数据没按时采集错误
        uint64 MCU_focTiming_ERR :1;                                    //!< FOC控制、电流电压采样、旋变读取没按照时间准时执行错误
        uint64 MCU_hardwareOC_ERR :1;                                   //!< 硬件过流.
        uint64 MCU_hardwareOV_ERR :1;                                   //!< 硬件过压.
        uint64 MCU_desatFault_ERR :1;                                   //!< 驱动欠饱和.
        uint64 MCU_overCurrOffset_A_ERR :1;                             //!< A相零漂故障.
        uint64 MCU_overCurrOffset_B_ERR :1;                             //!< B相零漂故障.
        uint64 MCU_overCurrOffset_C_ERR :1;                             //!< C相零漂故障.
        uint64 MCU_LFADCM_ERR :1;                                       //!< 低频采样
        uint64 :28;
    } B;
} MOTOR_errorFlags_U;

 //! 调试输出接口，后续整车接口可类似
typedef struct MOTOR_DebugOut_STRUCT
{
//    sint16 Current_DcBus;                   //直流母线电流
//    uint16 Voltage_DcBus;                   //直流母线电压
//    sint16 Current_IdCmd;                   //Id电流指令
//    sint16 Current_IdMea;                   //测得Id电流
//    sint16 Current_IqCmd;                   //Iq电流指令
//    sint16 Current_IqMea;                   //测得Iq电流
//
//    uint16 AngleMea;                        //测得电机角度
//    sint16 Current_PhaseA;                  //A相电流
//    sint16 Current_PhaseB;                  //B相电流
//    sint16 Current_PhaseC;                  //C相电流
//    uint8 utilisation_ST;                   //CPU利用率
//
//    sint16 MaxCurrentA;                     //A相最大电流
//    sint16 MaxCurrentB;                     //B相最大电流
//    sint16 MaxCurrentC;                     //C相最大电流
//
//    sint8 UalphaCom_5th;                    //5阶补偿alpha轴电压
//    sint8 UbetaCom_5th;                     //5阶补偿beta轴电压
//    sint8 UalphaCom_7th;                    //7阶补偿alpha轴电压
//    sint8 UbetaCom_7th;                     //7阶补偿beta轴电压
//
//    uint8 DirectionRef_ST;                  //返回的参考方向指令
//    uint8 DriveMode_ST;                     //返回的驱动模式指令
//    uint8 EnableInverter_ST;                //返回的使能开波指令
//    uint8 Ignition_ST;                      //返回的点火状态
//    uint8 InverterDischarge_ST;             //返回的泄放状态
//
//    sint16 SpdMea;                          //测得的转速
//    uint8 StateISM;                         //ism的状态
//    sint16 TorqueMea;                       //测得的扭矩
//
//    sint16 Torque_NegLim;                   //扭矩的负向限值
//    sint16 Torque_PosLim;                   //扭矩的正向限值
//
//    uint16 AngleOffset;                     //反馈的零位值
//    uint16 ModuleRatio;                     //调制度
//
//    MOTOR_errorFlags_U MCU_ErrCollection;   //故障合集

//    sint16 CPU_temp;                        //CPU温度
//    sint16 IGBT_A_temp;                     //A相IGBT温度
//    sint16 IGBT_B_temp;                     //B相IGBT温度
//    sint16 IGBT_C_temp;                     //C相IGBT温度
//    sint16 Motor1_temp;                     //电机1温度
//    sint16 CtrlBoard_temp;                  //控制板温度
//    sint16 DrvBoard_temp;                   //驱动板温度
//    sint16 Air_temp;                        //空气温度
//    sint16 ColdPlate1_temp;                 //冷却板1温度
//    sint16 ColdPlate2_temp;                 //冷却板2温度
//
//    uint8 FW_version_dev;
//    uint8 FW_version_major;
//    uint8 FW_version_minor;
//    uint8 FW_version_patch;
//    uint8 Sw_Platform;
//
//    sint16 Ud_Fef;                          //Ud前馈输出
//    sint16 Ud_Ref;                          //Ud参考输出
//    sint16 Uq_Fef;                          //Uq前馈输出
//    sint16 Uq_Ref;                          //Uq参考输出
//    uint8 BootLoad_tx0;                     //bootloader发送数据
//    uint8 BootLoad_tx1;                     //bootloader发送数据
//    uint8 BootLoad_tx2;                     //bootloader发送数据
//    uint8 BootLoad_tx3;                     //bootloader发送数据
//    uint8 BootLoad_tx4;                     //bootloader发送数据
//    uint8 BootLoad_tx5;                     //bootloader发送数据
//    uint8 BootLoad_tx6;                     //bootloader发送数据
//    uint8 BootLoad_tx7;                     //bootloader发送数据

} MOTOR_DebugOut_S;

 //! 整车输出接口
typedef struct VehicleOut_STRUCT
{
    //0x35A
    uint16 MCU_DCMainWireVolt_0x35A;                    //直流母线电压
    sint16 MCU_DCMainWireCurr_0x35A;                    //直流母线电流
    uint8 MCU_IntegCtrFltNum_0x35A;                     //MCU故障个数
    uint8 MCU_FltCode_0x35A;                            //MCU故障代码
    uint8 MCU_FltLevl_0x35A;                            //MCU故障等级
    uint8 MCU_Life_0x35A;                               //MCU_Life

    //0x35B
    sint16 MCU_MotorTorMax_0x35B;                       //电机最大可用转矩
    sint16 MCU_ActMotorSpd_0x35B;                       //电机转速
    sint16 MCU_ActMotorTq_0x35B;                        //电机实际转矩
    MDL_CAR_MOTOR_DischaSt_E MCU_ActiveDischrgSts_0x35B;//MCU主动放电状态
    uint8 MCU_MotorWorkMod_0x35B;                       //电机工作模式反馈
    boolean MCU_LVSts_0x35B;                            //MCU低压上电状态
    boolean MCU_EnSts_0x35B;                            //MCU使能状态
    boolean MCU_MotorTempExtreOver_0x35B;               //驱动电机过温故障
    boolean MCU_MCUTempExtreOver_0x35B;                 //MCU过温故障
    boolean MCM_Slope_Sts_0x35B;                        //驻坡状态
    uint8 MCU_Life_0x35B;                               //MCU_Life

    //0x35C
    uint8 numMtr_0x35C;                                 //驱动电机个数
    uint8 numMtrSrl_0x35C;                              //驱动电机序号
    uint8 stMtr_0x35C;                                  //驱动电机状态
    uint8 MCU_MotorTemp_0x35C;                          //驱动电机温度
    uint8 MCU_CtllerTemp_0x35C;                         //MCU温度
    uint8 MCU_Life_0x35C;                               //MCU_Life

} VehicleOut_S;

//! 整车输出接口
typedef struct VehicleIn_STRUCT
{
    sint16 VCU_MotorTorReq_0x314;                               //电机目标转矩
    sint16 VCU_MotorSpdReq_0x314;                               //电机目标转速
    uint16 VCU_AccPosition_0x314;                               //加速踏板开度
    uint8 VCU_MotorWorkModReq_0x314;                            //电机工作模式控制
    boolean VCU_MCUEnCmd_0x314;                                 //MCU使能命令
    boolean VCU_HandBrkSts_0x314;                               //手刹状态
    boolean VCU_BrkSts_0x314;                                   //制动状态
    uint8 VCU_ABSWorkSts_0x314;                                 //ABS工作状态
    uint8 VCU_GearSts_0x314;                                    //档位状态
    boolean VCU_ActiveDischg_0x314;                             //主动放电命令
    uint8 VCU_Life_0x314;                                       //VCU_Life

    uint8 VCU_KeyPosition_0x315;                                //钥匙档位
    uint8 VCU_PwrOffAllow_0x315;                                //上下电允许指令
    boolean VCU_DCDCEnableOut_0x315;                            //DCDC使能
    boolean VCU_ReadyLamp_0x315;                                //Ready
    boolean VCU_QuickChargeRelayCmd_0x315;                      //快充接触器指令
    boolean VCU_SlowChargeRelayCmd_0x315;                       //慢充接触器指令
    boolean VCU_DefrostRelayCmd_0x315;                          //电除霜接触器指令
    boolean VCU_AuxMainPosRelayCmd_0x315;                       //辅助回路主接触器指令
    boolean VCU_StuMainPosRelayCmd_0x315;                       //上装回路主接触器指令
    uint8 VCU_LmtPwrLevel_0x315;                                //限功等级
    boolean VCU_MainPosRelayCmd_0x315;                          //主正接触器指令
    boolean VCU_SLowChargeUnlock_0x315;                         //慢充解锁信号

} VehicleIn_S;

//! 调试输出接口，后续整车接口可类似
typedef struct MOTOR_DebugInOut_STRUCT
{
    MOTOR_DebugIn_S DebugIn;
    MOTOR_DebugOut_S DebugOut;
} MOTOR_DebugInOut_S;

//! 整车输入输出接口
typedef struct Vehicle_InOut_STRUCT
{
    VehicleOut_S VehicleOut;
    VehicleIn_S VehicleIn;
} Vehicle_InOut_S;

/*************************************************************************************************************
 *                                  UNIONS                                                                   *
 *************************************************************************************************************/
 //! 电机控制主函数初始化错误
typedef union /*__attribute__((__packed__))*/ MOTOR_MAIN_InitFailures_UNION
{
    uint32 R;
    struct {
        uint32 errorMon : 1;            //!< 故障管理初始化故障
        uint32 tempSenors : 1;          //!< 模拟信号初始化故障
        uint32 ism : 1;                 //!< ISM初始化故障
        uint32 : 29;
    } B;
} MOTOR_MAIN_InitFailures_U;

/*************************************************************************************************************
 *                                  DATA TYPES                                                               *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DECLARATION                                             *
 *************************************************************************************************************/
extern MOTOR_DebugInOut_S Motor_DebugInOut;
extern Vehicle_InOut_S     Vehicle_InOut;
/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DECLARATION                                             *
 *************************************************************************************************************/
void Motor_Main_init(void);
void Motor_outPut_DebugValue(void);
void Motor_vehicleOutPut(void);
void Motor_InOutPut_DebugValue_Init(void);

extern boolean getWarmStartFlg(void);

#endif 

/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
