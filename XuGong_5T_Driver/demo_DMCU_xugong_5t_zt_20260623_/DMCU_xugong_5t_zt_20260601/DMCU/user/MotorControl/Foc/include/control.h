/*********************************************************************************************************//**
 * @file    control.h                                                                                        *
 * @authors                                                                                      *
 * @brief   Motor control algorithm header file.                                                             *
 *************************************************************************************************************
 * @page misra_violations MISRA-C:2012 violations                                                            *
 *                                                                                                           *
 * @section control_h control.h                                                                              *
 * Everything clear here. \o/                                                                                *
 *************************************************************************************************************/

#ifndef CONTROL_H_
#define CONTROL_H_

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "Data_Types.h"
#include "over_modulation.h"
/*************************************************************************************************************
 *                                  DEFINES                                                                  *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  ENUMERATIONS                                                             *
 *************************************************************************************************************/
typedef enum CTRL_DPWM_ENUM
{
    CTRL_DPWM_DPWMmin,                      //DPWMmin
    CTRL_DPWM_DPWMmax,                      //DPWMmax
    CTRL_DPWM_DPWM0,                        //DPWM0
    CTRL_DPWM_DPWM2,                        //DPWM2
    CTRL_DPWM_DPWM1,                        //DPWM1
    CTRL_DPWM_DPWM3,                        //DPWM3
    CTRL_DPWM_CPWM,                         //CPWM

} CTRL_DPWM_E;

/*************************************************************************************************************
 *                                  UNIONS                                                                   *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  DATA STRUCTURES                                                          *
 *************************************************************************************************************/
typedef struct Harmonic_InJect_Struct
{ //输入
    boolean   HJ_5th_Ena;             //5th谐波注入开启
    boolean   HJ_7th_Ena;             //7th谐波注入开启
    float32   Us_5th;                 //5th谐波注入电压
    float32   UsTheta_5th;            //5th谐波注入角度
    float32   Us_7th;                 //7th谐波注入电压
    float32   UsTheta_7th;            //7th谐波注入角度
    float32   Ualpha_5th_com;         //5th谐波注入alpha轴补偿值
    float32   Ubeta_5th_com;          //5th谐波注入beta轴补偿值
    float32   Ualpha_7th_com;         //7th谐波注入alpha轴补偿值
    float32   Ubeta_7th_com;          //7th谐波注入beta轴补偿值

}Harmonic_InJect_S;

typedef struct Antishock_Struct
{ 
    boolean   Manual_SetEna;       //防抖增益及扭矩限制手动调整开启
    float32   GainLmt_Set;         //防抖增益设置
    float32   TrqLmt_Set;          //防抖扭矩限制设置
    uint8     Filter_Method;       //滤波方式
    boolean   HPF_SetEna;          //HPF截止频率设置使能
    float32   Fs_Set;              //HPF截止频率设置
    boolean   KalMan_SetEna;       //KalMan滤波设置使能
    float32   R_Set;               //KalMan滤波参数R设置
}Antishock_S;

//界面下发的参数
typedef struct Ctrl_ParamSet_STRUCT
{
    //!< 电流环kp和kii
    float32  idkp_cl;                           //!<id电流环kp
    float32  idki_cl;                           //!<id电流环kp
    float32  iqkp_cl;                           //!<iq电流环kp
    float32  iqki_cl;                           //!<iq电流环ki
    //!< 速度环kp和ki
    float32  kp_sl;                             //!<转速环kp
    float32  ki_sl;                             //!<转速环ki
    //!< 电压弱磁环kp和ki
    float32  kp_fw;                             //!<弱磁环kp
    float32  ki_fw;                             //!<弱磁环ki
    //!< 过流、过压、欠压值
    uint16  underVoltageValue;                  //!<欠压值
    uint16  overVoltageValue;                   //!<过压值
    uint16  overCurrentValue;                   //!<过流值
    //!< 电机参数
    float32   Ld;                               //!<电感Ld值
    float32   Lq;                               //!<电感Lq值
    float32   Phi;                              //!<磁链值
    float32   Rs;                               //!<电阻值
    uint16 PwmFreq;                             //!<PWM频率
    float32   Ts;                               //!<主控周期
    uint64 MotorZP;                             //!<电机极对数
    //!< angleOffset
    uint32 angleOffset;                         //!<电机零位偏置
    //!< 参数设置标志位
    boolean  CtrlKpKi_CC_SetFlag;               //!<电流环参数设置标志位
    boolean  CtrlOverCurrVoltValue_SetFlag;     //!<过流过压欠压参数设置标志位
    boolean  CtrlMotorParam_SetFlag;            //!<电机参数设置标志位
    boolean  CtrlKpKi_SCFW_SetFlag;             //!<速度环弱磁环参数设置标志位
    boolean  Ctrl5th_HarInj_SetFlag;            //!<5次谐波注入参数设置标志位
    boolean  Ctrl7th_HarInj_SetFlag;            //!<7次谐波注入参数设置标志位
    //!< 零点钳位补偿值
    float32   uszerocom;                        //!<零点钳位补偿值
    Harmonic_InJect_S  HJ_Para;                 // 谐波注入输出参数
    Antishock_S        Antishock_Para;          // 防抖参数

} Ctrl_ParamSet_S;

//! Control main I/O structure
typedef struct CTRL_io_STRUCT
{
    float32   is_ref_d;                         //!< 参考id电流(A)
    float32   is_ref_q;                         //!< 参考iq电流(A)
    float32   is_ref_d_observe;                 //!< 供观测参考id电流(A)
    float32   is_ref_q_observe;                 //!< 供观测参考iq电流(A)
    float32   is_refSum;                        //!< 参考is电流(A)
    sint16   thetaCmd;                          //!< 角度指令
    float32   w_m;                              //!< 机械角速度 (rad/s)
    float32   w_e;                              //!< 电角速度 (rad/s)
    float32   w_m_slow;                         //!< 经过滤波后的机械角速度 (rad/s)
    float32   spd_slow;                         //!< 经过滤波后的机械转速rpm
    float32   sin_value;                        //!< sin值
    float32   cos_value;                        //!< cos值
    uint32 th_m;                                //!< {0..4095},经过零位补偿后旋变采样值
    uint32 th_m_Com_1point5;                    //!< 经过1.5T补偿后角度
    uint32 th_m_ref;                            //!< 参考角度
    uint32 th_E_final;                          //！<延时补偿后的角度
    float32   speed_ref;                        //!< 参考转速(rad/s)
    float32   is_meas_a;                        //!< A相电流值(A)
    float32   is_meas_b;                        //!< B相电流值(A)
    float32   is_meas_c;                        //!< C相电流值(A)
    float32   is_meas_alpha;                    //!< alpha电流值(A)
    float32   is_meas_beta;                     //!< beta电流值(A)
    float32   is_meas_d;                        //!< d轴电流值(A)
    float32   is_meas_q;                        //!< q轴电流值(A)
    float32   is_meas_d_flt;                    //!< d轴电流滤波值(A)
    float32   is_meas_q_flt;                    //!< q轴电流滤波值(A)
    float32   field_weakening_id;               //!< 弱磁环输出电流值(A)
    float32   ud_pi;                            //!< 电流环PI输出ud(V)
    float32   uq_pi;                            //!< 电流环PI输出uq(V)
    float32   ud_ff;                            //!< 前馈电压ud(V)
    float32   uq_ff;                            //!< 前馈电压uq(V)
    float32   ud_ref;                           //!< 参考ud(V)
    float32   uq_ref;                           //!< 参考uq(V)
    float32   ud_ref_observe;                   //!< 观测参考ud(V)
    float32   uq_ref_observe;                   //!< 观测参考uq(V)
    float32   modul_ratio;                      //!< 调制度
    float32   modul_ratio_observ;               //!< 调制度观察
    float32   v_dc;                             //!< DC 电压 (V)
    float32   v_lowdc;                          //!< 慢电压(V)
//    float32   power;                            //!< 功率
    float32   power_observ;                        //!< 滤波后功率
    float32   i_dc;                           //!< DC 电流 (A)
    float32   d1;                               //!< U相占空比
    float32   d2;                               //!< V相占空比
    float32   d3;                               //!< W相占空比
    float32   T1_overMod;                       //!< 经过过调制后的T1
    float32   T2_overMod;                       //!< 经过过调制后的T2
    OverModulation_sector_E OverMdSec;          //!< 限时间法过调制区
    OverModulation_sector_E OverMdSec_limVolt;  //!< 限电压法过调制区
    uint8  ctrl_mode;                           //!<控制模式：0:disabled mode 1:torque mode 2:speed mode 3:current mode
    boolean   angleAlign_flag;                  //!<旋变零位粗标
//    Ctrl_ParamSet_S Parameter;                //!<上位机下发的参数
    float32   uaphacom;                         //!<死区补偿ualpha
    float32   ubetacom;                         //!<死区补偿ubeta
    uint8  deathsector;                         //!<死区补偿算法算出的扇区
    uint8  svmsector;                           //!<SVPWM算出的扇区
    uint8  dpwmsector;                          //!<DPWM算出的扇区
    float32   voltageRefLimit;                  //!<过调制输出最大电压
    float32   voltageRefMag;                    //!<输出电压幅值
    float32   voltageMagLiner;                  //!<输出最大线性电压幅值，0.577倍的母线电压，100%调制度
    float32   voltageMagMax;                    //!<输出最大电压幅值，0.6667倍的母线电压，115调制度，实际输出110%
    float32   voltageZone1MagMax;               //!<输出过调制1区最大电压幅值，0.606倍的母线电压，105%调制度
    float32   sin_svm_angle_m;                  //夹角sin值
    float32   cos_svm_angle_m;                  //夹角sin值
    uint16 frequencyRequest;                    //!<主控频率
    float32   deathComp;                        //!<死区钳位电压补偿
    float32   timeThetaDelayCal;                //!<角度延时标定值
    float32   timeThetaDelayCal_1point5Ts;      //!<角度延时标定值
    float32   sin_value_1point5Ts;              //!< 补偿1.5TS发波sin值
    float32   cos_value_1point5Ts;              //!< 补偿1.5TS发波cos值
    Harmonic_InJect_S  HJ_Para;                 // 谐波注入参数
    uint16   module_ratio_cal;                  // 弱磁环调制系数标定
    //TODO:增加弱磁模式
    uint8  fieldWeaken_mode;
} CTRL_io_S;

//! Current vectors structure
typedef struct CTRL_vectors_STRUCT
{
    float32 is_meas_d;          //!< 采样Id
    float32 is_meas_q;          //!< 采样Iq
    float32 is_ref_d;           //!< 指令Id
    float32 is_ref_q;           //!< 指令Iq
} CTRL_vectors_S;

typedef struct AngleAlign_Struct
{
    uint32 angleAlignStartTime;
    uint16 angleAlignstep;
    uint32 angleAlignThetaTemp;
    uint32 angleAlignth_m_ref;
}AngleAlign_S;

/*************************************************************************************************************
 *                                  DATA TYPES                                                               *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DECLARATION                                             *
 *************************************************************************************************************/
extern CTRL_vectors_S CTRL_currentVectors;
/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DECLARATION                                             *
 *************************************************************************************************************/
void   CTRL_main(CTRL_io_S *io);
#endif // #ifndef CONTROL_H_

/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
