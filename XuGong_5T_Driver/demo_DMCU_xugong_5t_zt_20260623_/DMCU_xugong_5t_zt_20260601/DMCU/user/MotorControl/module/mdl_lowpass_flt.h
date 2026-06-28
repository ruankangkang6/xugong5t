/*********************************************************************************************************//*
 * @file   mdl_lowpass_flt.h                                                                                *
 * @author                                                                                               *
 * @brief  low pass filter header file.                                                                     *
 ************************************************************************************************************
                                                                                                            *
************************************************************************************************************/

#ifndef MDL_LOEPASS_FLT_H_
#define MDL_LOEPASS_FLT_H_

/*************************************************************************************************************
 *                                  INCLUDE FILES
 ************************************************************************************************************/
#include "Data_Types.h"
#include "cfg_motor.h"

/*************************************************************************************************************
 *                                  DEFINES
 ************************************************************************************************************/
#define lOWPASS_TS             CFG_CTRL_TS
#define FOC_MAIN_HANDLE_TS     0.001f

#define MDL_TEMP_HAND_FRE   (1000.0f)
#define MDL_ISM_HAND_FRE   (1000.0f)
/*************************************************************************************************************
 *                                  ENUMERATIONS
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  UNIONS
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  DATA STRUCTURES
 ************************************************************************************************************/

//! Digital filter  low_pass_flt
typedef struct MDL_LOWPASS_FLT_STRUCT
{
    float32 K;            //!< Filter gain
    float32 WF;           //!< Filter cutoff frequency
    float32 TS;           //!< Sample time
    float32 KU;           //!< Digital filter parameter
    float32 KY;           //!< Digital filter parameter
    float32 u1;           //!< Digital filter state (input)
    float32 y1;           //!< Digital filter state (output)
    float32 fs;          //!< sample frequency
    float32 fc;          //!< cut off frequency
} MDL_LOWPASS_FLT_S;

/*************************************************************************************************************
 *                                  DATA TYPES
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DECLARATION
 ************************************************************************************************************/
extern MDL_LOWPASS_FLT_S i_d_flt, i_q_flt;
extern MDL_LOWPASS_FLT_S v_dc_flt;
extern MDL_LOWPASS_FLT_S v_lowdc_flt;
extern MDL_LOWPASS_FLT_S module_temp_A_flt;
extern MDL_LOWPASS_FLT_S module_temp_B_flt;
extern MDL_LOWPASS_FLT_S module_temp_C_flt;
extern MDL_LOWPASS_FLT_S motor_temp_1_flt;
extern MDL_LOWPASS_FLT_S motor_temp_2_flt;
extern MDL_LOWPASS_FLT_S modulRatio_flt;            //调制百分比  用于弱磁控制
extern MDL_LOWPASS_FLT_S modulRatio_flt_observ; //调制百分比 用于观测
extern MDL_LOWPASS_FLT_S Voltage_MUX_OUT_ADC_flt;
extern MDL_LOWPASS_FLT_S Voltage_P_KL30_flt;
extern MDL_LOWPASS_FLT_S Voltage_VCC_13V_flt;
extern MDL_LOWPASS_FLT_S Voltage_VCCA_flt;
extern MDL_LOWPASS_FLT_S Voltage_VAUX_flt;
extern MDL_LOWPASS_FLT_S i_a_flt;
extern MDL_LOWPASS_FLT_S i_b_flt;
extern MDL_LOWPASS_FLT_S i_c_flt;
extern MDL_LOWPASS_FLT_S i_q_angleoffset_flt;
extern MDL_LOWPASS_FLT_S udOut_flt;
extern MDL_LOWPASS_FLT_S uqOut_flt;
extern MDL_LOWPASS_FLT_S power_flt; //调制百分比 用于观测
/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DECLARATION
 ************************************************************************************************************/
void MDL_LOWPASS_FLT_Param(MDL_LOWPASS_FLT_S *filter);
void MDL_LOWPASS_FLT_ParamNew(MDL_LOWPASS_FLT_S *filter);
void MDL_LOWPASS_FLT_Reset(MDL_LOWPASS_FLT_S *filter);
float32 MDL_LOWPASS_FLT_Update(float32 u0, MDL_LOWPASS_FLT_S *filter);
void MDL_LOWPASS_FLT_init(void);
void MDL_LOWPASS_FLT_ParamChange(MDL_LOWPASS_FLT_S *filter);
void MDL_LOWPASS_FLT_ParamIdIqChange(void);
#endif // #ifndef MDL_LOEPASS_FLT_H_

/*************************************************************************************************************
 *                                  END OF FILE
 ************************************************************************************************************/
