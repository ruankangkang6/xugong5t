/*********************************************************************************************************//*
 * @file   mdl_debug_param.h                                                                                *
 * @author                                                                                                *
 * @brief  Module debug parameter header file.                                                              *
 ************************************************************************************************************
                                                                                                            *
*************************************************************************************************************/

#ifndef MDL_DEBUG_PARAM_H_
#define MDL_DEBUG_PARAM_H_

/*************************************************************************************************************
 *                                  INCLUDE FILES
 ************************************************************************************************************/
#include "Data_Types.h"

/*************************************************************************************************************
 *                                  DEFINES
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  ENUMERATIONS
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  UNIONS
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  DATA STRUCTURES
 ************************************************************************************************************/
typedef union /*__attribute__((__packed__))*/ MDL_Debug_KpKiCC_UNION
{
    uint64 R;
    struct {
        uint64 Kp_id : 16;  //D轴电流kp Kidi
        uint64 Ki_id : 16;  //D轴电流ki Kidp
        uint64 Kp_iq : 16;  //Q轴电流kp Kiqi
        uint64 Ki_iq : 16;  //Q轴电流ki Kiqp
    } B;
} MDL_Debug_KpKiCC_U;

typedef union /*__attribute__((__packed__))*/ MDL_Debug_overCurrVoltValue_UNION
{
    uint64 R;
    struct {
        uint64 underVoltage : 16;   //欠压值
        uint64 overVoltage  : 16;   //过压值
        uint64 overCurrent  : 16;   //过流值
        uint64 : 16;
    } B;
} MDL_Debug_overCurrVoltValue_U;

typedef union /*__attribute__((__packed__))*/ MDL_Debug_overTempValue_UNION {
    uint64 R;
    struct {
        uint64 cpu_overTemp         : 8;
        uint64 swMoudule_overTemp       : 8;
        uint64 motor_overTemp1      : 8;
        uint64 ctrlBoard_overTemp       : 8;
        uint64 driveBoard_overTemp  : 8;
        uint64 : 24;
    } B;
} MDL_Debug_overTempValue_U;

typedef union /*__attribute__((__packed__))*/ MDL_Debug_motorParam_UNION {
    uint64 R;
    struct {
        uint64 Ld           : 10;  //0.01~10.23  mH
        uint64 Lq           : 10;  //0.01~10.23  mH
        uint64 Phi      : 10;  //0.001~1.023
        uint64 Rs           : 10;  //0.1~102.3   mΩ
        uint64 PwmFreq  : 16;  //0~65535     hz
        uint64  : 8;
    } B;
} MDL_Debug_motorParam_U;

typedef union /*__attribute__((__packed__))*/ MDL_Debug_debugValueRx_Union {
    uint64 R;

    struct {
        uint64 Debug_value1 : 32;
        uint64 Debug_value2 : 32;
    } A;

    struct {
        uint64 Debug_value1 : 16;
        uint64 Debug_value2 : 16;
        uint64 Debug_value3 : 16;
        uint64 Debug_value4 : 16;
    } B;

    struct {
        uint64 Debug_value1 : 12; //旋变零位
        uint64 Debug_value2 : 10; //弱磁环ki
        uint64 Debug_value3 : 10; //弱磁环kp
        uint64 Debug_value4 : 10; //速度环ki
        uint64 Debug_value5 : 10; //速度环kp
        uint64 Debug_value6 : 12;
    } C;

    struct {
        uint64 Debug_value1 : 4;
        uint64 Debug_value2 : 4;
        uint64 Debug_value3 : 4;
        uint64 Debug_value4 : 4;
        uint64 Debug_value5 : 4;
        uint64 Debug_value6 : 4;
        uint64 Debug_value7 : 4;
        uint64 Debug_value8 : 4;
        uint64 Debug_value9 : 4;
        uint64 Debug_value10 : 4;
        uint64 Debug_value11 : 4;
        uint64 Debug_value12 : 4;
        uint64 Debug_value13 : 4;
        uint64 Debug_value14 : 4;
        uint64 : 8;
    } D;
} MDL_Debug_debugValueRx_U;

typedef union /*__attribute__((__packed__))*/ Debug_HarmInJect_UNION {
    uint64 R;
    struct {
        uint64 Set_Us_5th_Ena                  :1;    //5th谐波注入使能
        uint64 Set_Us_7th_Ena                  :1;    //5th谐波注入使能
        uint64 Set_Us_5th                      :6;    //5th谐波注入设定电压
        uint64 Set_UsTheta_5th                 :9;    //5th谐波注入设定角度
        uint64 Set_Us_7th                      :6;    //7th谐波注入设定电压
        uint64 Set_UsTheta_7th                 :9;    //7th谐波注入设定角度
        uint64                                 :32;

    } B;
} Debug_HarmInJect_U; 

typedef union /*__attribute__((__packed__))*/ Debug_AntiShock_UNION {
    uint64 R;
    struct {
        uint64   Manual_Ena                   :1;    //????????
        uint64   GainLmt_Set                  :4;    //?????è??
        uint64   TrqLmt_Set                   :8;    //?¤???????è??
        uint64   Filter_Method                :1;    //???¨·???????
        uint64   HPF_Ena                      :1;    //HPF?????????è??????
        uint64   Fs_Set                       :8;    //HPF?????????è??
        uint64   KalMan_Ena                   :1;    //KalMan?????è??????
        uint64   R_Set                        :8;    //KalMan????R?è??
        uint64                                :32;

    } B;
} Debug_AntiShock_U; 

typedef union /*__attribute__((__packed__))*/ Debug_MuxData_UNION {
    uint64 R;
    struct {
        uint64   DebugMuxData1                   :16;
        uint64   DebugMuxData2                   :16;
        uint64   DebugMuxData3                   :16;
        uint64   DebugMuxData4                   :16;
    } B;
} Debug_MuxData_U;

//! 调试参数
typedef struct MDL_param_set_STRUCT
{
    MDL_Debug_KpKiCC_U                kpki_CC;              //接收电流环Kp和Ki
    MDL_Debug_overCurrVoltValue_U     overCurrVolt_Value;   //过流过压参数
    MDL_Debug_overTempValue_U         overTemp_Value;       //过温参数
    MDL_Debug_motorParam_U            motor_Param;          //电机参数
    MDL_Debug_debugValueRx_U          debugValue_Rx;        //调试变量
    Debug_HarmInJect_U                HarmInJect_SetValue;  //谐波注入参数
    Debug_AntiShock_U                 AntiShock_Value;      //?÷??·???????
    Debug_MuxData_U                   DebugMuxData;

} MDL_param_set_S;

/*************************************************************************************************************
 *                                  DATA TYPES
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DECLARATION
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DECLARATION
 ************************************************************************************************************/

void MDL_Debug_GetParam(MDL_param_set_S *param);

#endif // #ifndef MDL_DEBUG_PARAM_H_

/*************************************************************************************************************
 *                                  END OF FILE
 ************************************************************************************************************/
