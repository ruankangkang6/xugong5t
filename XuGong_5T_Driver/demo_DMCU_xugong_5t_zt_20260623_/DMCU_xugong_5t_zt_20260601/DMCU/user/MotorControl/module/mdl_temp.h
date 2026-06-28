/*********************************************************************************************************//**
 * @file   mdl_temp.h                                                                                        *
 * @author                                                                                                *
 * @brief  Module temperature header file.                                                                   *
 *************************************************************************************************************
                                                                                                             *
 ************************************************************************************************************/

#ifndef MDL_TEMP_H_
#define MDL_TEMP_H_

/*************************************************************************************************************
 *                                  INCLUDE FILES
 ************************************************************************************************************/
//#include "cfg_motor.h"
//#include "Data_Types.h"
#include "ctrl_errors.h"
#include "cfg_mdl_temp.h"

/*************************************************************************************************************
 *                                  DATA TYPES
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DECLARATION
 ************************************************************************************************************/

typedef struct MtrTemp_Switch_S{
   boolean Ignition_Flag;//上电标志位
   boolean Ignition_Flag_Last;//上一时刻上电标志位
   boolean IO_Flag;//逻辑IO标志位
   boolean IO_Flag_Last;//上一时刻逻辑IO标志位
   boolean IO_RiseLatchFlag;//逻辑IO上升沿锁存标志位
   boolean IO_FallLatchFlag;//逻辑IO上升沿锁存标志位
   boolean Actual_IO_Flag;//IO实际状态
   boolean Actual_IO_Flag_Last;//上一时刻IO实际状态
   boolean Transition_Flag;
   sint16  MtrTemp1;//实时采样温度
   sint16  MtrTemp_Out;//最终输出电机温度
   sint16  MtrTemp_Out_Last;
   boolean SwitchFault_L2H;//低温至高温切换故障
   boolean SwitchFault_H2L;//高温至低温切换故障

}MtrTemp_Switch;

extern sint16 valueOut[MDL_TEMP_sensor_Max_COUNT];

/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DECLARATION
 ************************************************************************************************************/
void MDL_TEMP_init(MDL_TEMP_config_S *config, ERR_E *err);
void MDL_TEMP_handler(void);
sint16 MDL_TEMP_getTemp(MDL_TEMP_sensor_E sensorType, ERR_E *err);
MDL_TEMP_error_U MDL_TEMP_getErrors(const MDL_TEMP_handle_S *handle,
                                          MDL_TEMP_sensor_E sensorType,
                                          ERR_E *err);
void MDL_TEMP_getIGBTTempMax_Out(sint16 valueOut[]);
void MDL_TEMP_getMtrTemp_Out(sint16 valueOut[]);
MtrTemp_Switch* MDL_MtrTempSwitch_Feedback(void);

#endif // #ifndef MDL_TEMP_H_

/*************************************************************************************************************
 *                                  END OF FILE
 ************************************************************************************************************/
