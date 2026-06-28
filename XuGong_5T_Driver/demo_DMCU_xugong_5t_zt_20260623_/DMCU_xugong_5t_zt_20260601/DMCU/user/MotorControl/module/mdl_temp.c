/*********************************************************************************************************//**
 * @file    mdl_temp.c                                                                                       *
 * @author                                                                                                *
 * @brief   Module temperature source file.                                                                  *
 *************************************************************************************************************
                                                                                                             *
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  INCLUDE FILES
 ************************************************************************************************************/
#include "boardinterface.h"
#include "mdl_temp.h" 
#include <string.h>
#include "utils.h"
#include "control.h"
#include "mdl_lowpass_flt.h"
#include "mdl_errorCtrl.h"
#include "function.h"
//#include "rba_DiagLib_MemUtils.h"
//#include "gate_drive.h"
//#include "Dio.h"

/*************************************************************************************************************
 *                                  PRIVATE DEFINES
 ************************************************************************************************************/
#define MDL_TEMP_CLEAR_ALL_ERRORS             (0x00u)  //!< Clear errors constant
#define MDL_TEMP_SET_ALL_ERRORS               (0xFFu)  //!< Set errors constant
#define MDL_TEMP_ERROR_VAL_MIN                (-60)    //!< Min temperature set when error occur
#define MCU_ADC_MAX_VAL                       (4095u)
#define MCU_ADC_REF_V                         (5u)

//电机温度切换相关定义
#define MtrTemp_Switch_Enable                 (FALSE)
#define MtrTemp_Switch_DelayCnt               (20u)     //Debounce Counter
#define MtrTemp_LowToHigh                     (60u) 
#define MtrTemp_HighToLow                     (50u)
#define MtrTemp_SwitchPoint_Cal(SwitchPoint)  (SwitchPoint-CFG_MDL_TEMP_MOTOR_RangeMin)/(CFG_MDL_TEMP_MOTOR_RangeStep)//Switch Index              
#define MtrTemp_Read_DelayCnt                 (40U)
#define MtrTemp_SwitchFault_Times             (3U)

/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE VARIABLES
 ************************************************************************************************************/
static MDL_TEMP_handle_S MDL_TEMP_Handle;
static MDL_TEMP_sensorHandle_S *MDL_TEMP_sensors[MDL_TEMP_sensor_COUNT];
static uint16 MDL_TEMP_ValueStore[MDL_TEMP_sensor_COUNT];
static float32 MtrTemp_RampStep = 0.1f;//温度梯度限制
static MtrTemp_Switch MtrTemp_State;
sint16 valueOut[MDL_TEMP_sensor_Max_COUNT];
/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION
 ************************************************************************************************************/
static void    MDL_TEMP_updateValues(MDL_TEMP_sensorHandle_S *sensor, ERR_E *err);
static sint16  MDL_TEMP_linearConversion(const MDL_TEMP_conversionLinear_S *convCoef, uint16 rawAdc);
static sint16  MDL_TEMP_lookupConversion(MDL_TEMP_sensorHandle_S *sensor, uint16 rawAdc);
// static void    MDL_TEMP_recData(uint16 valueRec[]);
static uint16 MDL_TEMP_getAdcMeas(MDL_TEMP_sensor_E sensorType);
static void MDL_MotorTEMP_SwitchJudge(uint16 rawAdc);
static void MDL_MotorTEMP_SwitchHandle(void);
static boolean MDL_MotorTEMP_SwitchFaultDiagnose(boolean IO, boolean IO_Last, boolean Actual_IO);

/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DEFINITION
 ************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief   温度模块和部分低压采样初始化函数.
 * @details 初始化温度和低压采样模块
 *************************************************************************************************************
 * @param  [in]        *config - Temperature module configuration.
 * @param  [out]       *err    - Error handling parameter.
 * @return No return value.
 *************************************************************************************************************
 *************************************************************************************************************
 * @author
 * @date
 ************************************************************************************************************/
void MDL_TEMP_init(MDL_TEMP_config_S *config, ERR_E *err)
{
    ERR_E         errLocal = ERR_OK;
    uint8       sensorType;

    NULL_CHECK2(errLocal, config, err);

    if(errLocal == ERR_OK)

    {
        memset(&MDL_TEMP_Handle, 0, sizeof(MDL_TEMP_handle_S));
        memset(&MtrTemp_State, 0, sizeof(MtrTemp_Switch));

        valueOut[0] = 25;
        valueOut[1] = 25;
       
        MDL_TEMP_Handle.config = config;

        /* --------------------- *
         *      SENSORS INIT     *
         * --------------------- */
        if(errLocal == ERR_OK)
        {
            for(sensorType = 0u ; sensorType < (uint8) MDL_TEMP_sensor_COUNT; sensorType++)
            {
                MDL_TEMP_Handle.sensor[sensorType].config  = &(config->sensorConfig[sensorType]);
                MDL_TEMP_Handle.sensor[sensorType].error.R = MDL_TEMP_CLEAR_ALL_ERRORS;
                MDL_TEMP_Handle.sensor[sensorType].temp    = config->sensorConfig[sensorType].valueRange->rangeMin;
                MDL_TEMP_sensors[sensorType]       = &MDL_TEMP_Handle.sensor[sensorType];
            }
        }
        else
        {
            ;
        }
    }

    if(err != NULL_PTR)
    {
        *err = errLocal;
    }
    return;
}

/*********************************************************************************************************//**
 * @brief   接收来自SWC的数据.
 * @details 被MDL_TEMP_handler所调用.
 *************************************************************************************************************
 * @param  [in]        *param - Pointer to temperature module handler.
 * @return No return value.
 *************************************************************************************************************
 * @exception ERR_NULL_PTR       - one of the input pointers is NULL
 * @exception ERR_INVALID_CONFIG - Invalid temperature sensor conversion configuration.
 *************************************************************************************************************
 * @authors
 * @date
 ************************************************************************************************************/
// static void MDL_TEMP_recData(uint16 valueRec[])
// {
//     uint8 i;

//     for (i = 0; i < MDL_TEMP_sensor_COUNT; i++)
//     {
//         MDL_TEMP_ValueStore[i] = valueRec[i];
//     }
// }

/*********************************************************************************************************//**
 * @brief   Function for getting and converting temperature from LFADCM and updating errors.
 * @details Function is called periodically from task scheduler.
 *************************************************************************************************************
 * @param  [in]        *param - Pointer to temperature module handler.
 * @param  [out]       *err   - Error handling parameter.
 * @return No return value.
 *************************************************************************************************************
 * @exception ERR_NULL_PTR       - one of the input pointers is NULL
 * @exception ERR_INVALID_CONFIG - Invalid temperature sensor conversion configuration.
 *************************************************************************************************************
 * @authors
 * @date
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_TEMP_handler, ".TI.ramfunc");
void MDL_TEMP_handler(void)
{
    ERR_E error = ERR_OK;
    uint8 sensorType;

    // uint16 valueRec[MDL_TEMP_sensor_COUNT];
    uint16 valueTemp = 0;

#if (CFG_MOTOR_TEMP_SENS_USED_CHANLE == CFG_MOTOR_TEMP_SENS_CHANLE1)
    Get_AI_MOTOR_TEMP1(&valueTemp);
#elif (CFG_MOTOR_TEMP_SENS_USED_CHANLE == CFG_MOTOR_TEMP_SENS_CHANLE2)
    Get_AI_MOTOR_TEMP2(&valueTemp);
#endif

    MDL_TEMP_ValueStore[MDL_TEMP_sensor_MOTOR]       = valueTemp;
	MDL_TEMP_ValueStore[MDL_TEMP_sensor_MOTOR_2]     = valueTemp;//MT2接口未连接，均读取MT1接口的值;

    Get_AI_IGBT_A_TEMP(&valueTemp);
	MDL_TEMP_ValueStore[MDL_TEMP_sensor_IGBT_A]      = valueTemp;
	MDL_TEMP_ValueStore[MDL_TEMP_sensor_IGBT_B]      = valueTemp;
	MDL_TEMP_ValueStore[MDL_TEMP_sensor_IGBT_C]      = valueTemp;

	Get_AI_KL30(&valueTemp);
	MDL_TEMP_ValueStore[MDL_TEMP_sensor_P_KL30]      = valueTemp;

    Get_AI_VOLTAGE_13V(&valueTemp);
	MDL_TEMP_ValueStore[MDL_TEMP_sensor_VCC_13V]     = valueTemp;

	Get_AI_VOLTAGE_5V(&valueTemp);
	MDL_TEMP_ValueStore[MDL_TEMP_sensor_VCC_5V]     = valueTemp;

	Get_AI_CTLB_TEMP(&valueTemp);
    MDL_TEMP_ValueStore[MDL_TEMP_sensor_CTLB_TEMP]     = valueTemp;


    // MDL_TEMP_recData(valueRec);

    for(sensorType = 0u; sensorType < (uint8) MDL_TEMP_sensor_COUNT; sensorType++)
    {
        //得到实际温度
        MDL_TEMP_updateValues(&(MDL_TEMP_Handle.sensor[sensorType]), &error);
        
        //滤波需放在最终输出温度之前
        /* if(sensorType == MDL_TEMP_sensor_MOTOR)
        {
            MDL_TEMP_Handle.sensor[sensorType].temp= (sint16)MDL_LOWPASS_FLT_Update((float32)MDL_TEMP_Handle.sensor[sensorType].temp,&motor_temp_1_flt);
        } */
        //未使用
        /* if(sensorType == MDL_TEMP_sensor_MOTOR_2)
        {
            MDL_TEMP_Handle.sensor[sensorType].temp= (sint16)MDL_LOWPASS_FLT_Update((float32)MDL_TEMP_Handle.sensor[sensorType].temp,&motor_temp_2_flt);
        } */

        if(sensorType == MDL_TEMP_sensor_IGBT_A)
        {
            MDL_TEMP_Handle.sensor[sensorType].temp= (sint16)MDL_LOWPASS_FLT_Update((float32)MDL_TEMP_Handle.sensor[sensorType].temp,&module_temp_A_flt);
        }

        if(sensorType == MDL_TEMP_sensor_IGBT_B)
        {
            MDL_TEMP_Handle.sensor[sensorType].temp= (sint16)MDL_LOWPASS_FLT_Update((float32)MDL_TEMP_Handle.sensor[sensorType].temp,&module_temp_B_flt);
        }

        if(sensorType == MDL_TEMP_sensor_IGBT_C)
        {
            MDL_TEMP_Handle.sensor[sensorType].temp= (sint16)MDL_LOWPASS_FLT_Update((float32)MDL_TEMP_Handle.sensor[sensorType].temp,&module_temp_C_flt);
        }

        if(sensorType == MDL_TEMP_sensor_CTLB_TEMP)
        {
            MDL_TEMP_Handle.sensor[sensorType].temp= (sint16)MDL_LOWPASS_FLT_Update((float32)MDL_TEMP_Handle.sensor[sensorType].temp,&Voltage_MUX_OUT_ADC_flt);
        }

        if(sensorType == MDL_TEMP_sensor_P_KL30)
        {
            MDL_TEMP_Handle.sensor[sensorType].temp= (sint16)MDL_LOWPASS_FLT_Update((float32)MDL_TEMP_Handle.sensor[sensorType].temp,&Voltage_P_KL30_flt);
        }

        if(sensorType == MDL_TEMP_sensor_VCC_13V)
        {
            MDL_TEMP_Handle.sensor[sensorType].temp= (sint16)MDL_LOWPASS_FLT_Update((float32)MDL_TEMP_Handle.sensor[sensorType].temp,&Voltage_VCC_13V_flt);
        }

        if(sensorType == MDL_TEMP_sensor_VCC_5V)
        {
            MDL_TEMP_Handle.sensor[sensorType].temp= (sint16)MDL_LOWPASS_FLT_Update((float32)MDL_TEMP_Handle.sensor[sensorType].temp,&Voltage_VCCA_flt);
        }
    }

    MDL_TEMP_getMtrTemp_Out(valueOut); //输出最终的电机温度值 ，当前只有一个电机温度
    MDL_TEMP_getIGBTTempMax_Out(valueOut);//计算IGBT温度最大值

//    valueOut[0] = 25;
//    valueOut[1] = 25;
}

/*********************************************************************************************************//**
 * @brief   Gets errors from the specific temperature sensor handle.
 * @details Returns error flags for specific temperature sensor or MDL_TEMP_SET_ALL_ERRORS if there is
 *          an error in this function.
 *************************************************************************************************************
 * @param   [in]        *handle     - Pointer to the temperature module handle.
 * @param   [in]         sensorType - Type of temperature sensor for getting errors.
 * @param   [out]       *err        - Error handling parameter.
 * @return  Error flags
 *************************************************************************************************************
 * @exception ERR_INVALID_ARG - invalid sensor type
 * @exception ERR_NULL_PTR    - one of the input pointers is NULL
 *************************************************************************************************************
 * @author
 * @date
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_TEMP_getErrors, ".TI.ramfunc");
MDL_TEMP_error_U MDL_TEMP_getErrors(const MDL_TEMP_handle_S *handle,
                                          MDL_TEMP_sensor_E sensorType,
                                          ERR_E *err)
{
    MDL_TEMP_error_U errors;  
    ERR_E error = ERR_OK;
    errors.R = MDL_TEMP_SET_ALL_ERRORS;

    NULL_CHECK1(error, handle);
    INTERVAL_CHECK(error,(sint8)sensorType,0,(sint8)(MDL_TEMP_sensor_COUNT - 1));

    if(error == ERR_OK)
    {
        errors = handle->sensor[sensorType].error;
    }

    if(err != NULL_PTR)
    {
        *err = error;
    }

    return errors;
}

/*********************************************************************************************************//**
 * @brief   Function for getting temperature from the specific temperature sensor handle.
 *************************************************************************************************************
 * @param   [in]      sensorType - Type of temperature sensor for getting temperature.
 * @param   [out]    *err        - Error handling parameter.
 * @return Temperature value for given temperature sensor, on error MDL_TEMP_tempError value is set
 *************************************************************************************************************
 * @exception None.
 *************************************************************************************************************
 * @author
 * @date
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_TEMP_getTemp, ".TI.ramfunc");
sint16 MDL_TEMP_getTemp(MDL_TEMP_sensor_E sensorType, ERR_E *err)
{
    ERR_E error = ERR_OK;
    sint16 temperature = MDL_TEMP_ERROR_VAL_MIN;

    INTERVAL_CHECK(error, (sint8)sensorType, 0, (sint8)(MDL_TEMP_sensor_COUNT - 1));

    if(error == ERR_OK)
    {
        temperature = MDL_TEMP_sensors[sensorType]->temp;
    }

    if(err != NULL_PTR)
    {
        *err = error;
    }

    return temperature;
}

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DEFINITION
 ************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief   Function for updating handle value with new temperatures.
 * @details Function reads value from ADC and converts it with configured conversion function.
 *************************************************************************************************************
 * @param  [in,out]       *sensor - Specific temperature sensor handler.
 * @param  [out]          *err    - Error handling parameter.
 * @return No return value.
 *************************************************************************************************************
 * @exception ERR_INVALID_CONFIG - Invalid conversion configuration.
 *************************************************************************************************************
 * @author
 * @date
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_TEMP_updateValues, ".TI.ramfunc");
static void MDL_TEMP_updateValues(MDL_TEMP_sensorHandle_S *sensor, ERR_E *err)
{
    ERR_E error = ERR_OK;
    uint16 rawADC;
    static  uint8 Cnt1 = 0;//延时读取计时器

    NULL_CHECK1(error, sensor);
    
    if(error == ERR_OK)
    {
        rawADC = MDL_TEMP_getAdcMeas(sensor->config->sensor);
        
        #if (MtrTemp_Switch_Enable == TRUE)
        //电机温度AD值仲裁
        if (sensor->config->sensor == MDL_TEMP_sensor_MOTOR)
        {
            MDL_MotorTEMP_SwitchJudge(rawADC);//判断逻辑IO状态
            MDL_MotorTEMP_SwitchHandle();//执行IO指令并延时读取实际IO状态
            //切换故障诊断
            MtrTemp_State.SwitchFault_L2H = MDL_MotorTEMP_SwitchFaultDiagnose(MtrTemp_State.IO_Flag, MtrTemp_State.IO_Flag_Last, MtrTemp_State.Actual_IO_Flag);
            MtrTemp_State.SwitchFault_H2L = MDL_MotorTEMP_SwitchFaultDiagnose((!MtrTemp_State.IO_Flag), (!MtrTemp_State.IO_Flag_Last), (!MtrTemp_State.Actual_IO_Flag));
            MtrTemp_State.IO_Flag_Last = MtrTemp_State.IO_Flag;//上一时刻状态赋值

            //根据实际IO状态及切换故障来选择对应查表表格
            if (MtrTemp_State.SwitchFault_L2H || (!MtrTemp_State.Actual_IO_Flag))//低温切高温故障或者正常运行为低电平时
            {
                sensor->config->sensorType->conversion.lookup.table = CFG_MDL_TEMP_NTCLookup1;
            }
            else if (MtrTemp_State.SwitchFault_H2L || (MtrTemp_State.Actual_IO_Flag))//高温切低温故障或者正常运行为高电平时
            {
                sensor->config->sensorType->conversion.lookup.table = CFG_MDL_TEMP_NTCLookup2;
            }
            else
            {
                ;
            }
        }
        #endif

        if(sensor->config->sensorType->type == MDL_TEMP_conversionType_LINEAR)
        {
            sensor->temp = MDL_TEMP_linearConversion(&(sensor->config->sensorType->conversion.linear), rawADC);
        }
        else if(sensor->config->sensorType->type== MDL_TEMP_conversionType_LOOKUP)
        {
            sensor->temp = MDL_TEMP_lookupConversion(sensor, rawADC);
        }
        else
        {
            error = ERR_INVALID_CONFIG;
        }
    }

    if(err != NULL_PTR)
    {
        *err = error;
    }

}

/*********************************************************************************************************//**
 * @brief   Convert the raw ADC data to temperature of a particular sensor where conversion is linear.
 *************************************************************************************************************
 * @param  [in]   convCoef - Conversion coefficients for specific sensor
 * @param  [in]   rawAdc   - Raw data which corresponds to the voltage readout on the sensor.
 * @return Temperature in Celsius degrees.
 *************************************************************************************************************
 * @exception None.
 *************************************************************************************************************
 * @author
 * @date
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_TEMP_linearConversion, ".TI.ramfunc");
static sint16 MDL_TEMP_linearConversion(const MDL_TEMP_conversionLinear_S *convCoef, uint16 rawAdc)
{
    float32 temp;

    /*temp = (((float32) rawAdc) * (convCoef->sensitivity) *
           (((float32) MCU_ADC_REF_V) / ((float32) MCU_ADC_MAX_VAL))) + (convCoef->tempAt0V);*/


    temp = ((float32) rawAdc) * (convCoef->sensitivity) + (convCoef->tempAt0V);
    //round the temperature
    return (sint16)((temp + 0.5));

}

/*********************************************************************************************************//**
 * @brief  Convert the raw ADC data to temperature of a particular sensor where conversion is based on
 *         a lookup table.
 *************************************************************************************************************
 * @param  [in]   *sensor - specific temperature sensor handler
 * @param  [in]    rawAdc - Raw data which corresponds to the voltage readout on the sensor.
 * @return Temperature in Celsius degrees.
 *************************************************************************************************************
 * @exception None.
 *************************************************************************************************************
 * @author
 * @date
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_TEMP_lookupConversion, ".TI.ramfunc");
static sint16 MDL_TEMP_lookupConversion(MDL_TEMP_sensorHandle_S *sensor, uint16 rawAdc)
{
    boolean ascending; // Used to track if input voltage is increasing with temperature.
                      // Used for table search and short/open circuit detection.
    boolean pullUp;    // Used to track if sensor is connected to a pull-up or pull-down.
                      // Used for short/open circuit detection.

    MDL_TEMP_sensor_S *tempSensor = sensor->config->sensorType;

    uint16 *lookupTable = tempSensor->conversion.lookup.table;
    uint8   size        = tempSensor->conversion.lookup.size;
    uint8   step        = tempSensor->conversion.lookup.step;
    sint16   minimalTemp = tempSensor->conversion.lookup.min;
    sint16   maxTemp = tempSensor->conversion.lookup.max;
    uint8   firstIndex  = 0u;
    uint8   lastIndex   = size - 1u;
    uint8   i           = 0u;
    sint16   diff;
    //sint16   temperature = MDL_TEMP_ERROR_VAL_MIN;
    sint16   temperature = 0;
    float temp_f;
    float temp1_f;

    ascending = (tempSensor->conversion.lookup.tableType == MDL_TEMP_tableType_RISE) ? TRUE : FALSE;
    pullUp    = (tempSensor->conversion.lookup.pullResistorType == MDL_TEMP_pullType_UP) ? TRUE : FALSE;

    //use the ascending flag to know how to search the table
    if(ascending == TRUE)
    {
        //simple search algorithm -> scroll trough look-up table to set index to first greater ADC value
        while(i <= lastIndex)
        {
            if(rawAdc < lookupTable[i])
            {
                break;
            }
            i++;
        }
    }
    else
    {
        //simple search algorithm -> scroll trough look-up table to set index to first lower ADC value
        while(i <= lastIndex)
        {
            if(rawAdc > lookupTable[i])
            {
                break;
            }
            i++;
        }
    }

    //temperature is in minimalTemp to maximalTemp range
    if((i > firstIndex) && (i <= lastIndex))
    {
        //linear approximation of relative temperature change between two values
        /* PRQA S 4394 1 # Casting to different type category is necessary for calculation */
//        diff = (sint16) ((lookupTable[i-1u] - rawAdc) * step /
//               (lookupTable[i-1u] - lookupTable[i]));

        temp_f = (sint16)(lookupTable[i-1u] - rawAdc);
        temp1_f = (sint16)(lookupTable[i-1u] - lookupTable[i]);
        temp_f = temp_f / temp1_f;
        temp_f = temp_f * step;
        diff = (sint16)temp_f;

        //add calculated temperature to first lower temperature from look-up tables
        /* PRQA S 4394 1 # Casting to different type category is necessary for calculation */
        temperature = minimalTemp + (sint16) (step * (i - 1u)) + diff;
        sensor->error.B.openCircuit = FALSE;
        sensor->error.B.shortCircuit = FALSE;
    }
    else if (i == size)
    {
        temperature = maxTemp;
        //table overflow
        if(ascending == TRUE)
        {
            if (pullUp == TRUE)
            {
                //input voltage is high with a pull-up
                sensor->error.B.openCircuit = TRUE;
                sensor->error.B.shortCircuit = FALSE;
            }
            else
            {
                //input voltage is high with a pull-down
                sensor->error.B.shortCircuit = TRUE;
                sensor->error.B.openCircuit = FALSE;
            }
        }
        else
        {
            if (pullUp == TRUE)
            {
                //input voltage is low with a pull-up
                sensor->error.B.shortCircuit = TRUE;
                sensor->error.B.openCircuit = FALSE;
            }
            else
            {
                //input voltage is low with a pull-down
                sensor->error.B.openCircuit = TRUE;
                sensor->error.B.shortCircuit = FALSE;
            }
        }
    }
    else
    {
        temperature = minimalTemp;
        //i == firstIndex --> table underflow
        if(ascending == TRUE)
        {
            if (pullUp == TRUE)
            {
                //input voltage is low with a pull-up
                sensor->error.B.shortCircuit = TRUE;
                sensor->error.B.openCircuit = FALSE;
            }
            else
            {
                //input voltage is low with a pull-down
                sensor->error.B.openCircuit = TRUE;
                sensor->error.B.shortCircuit = FALSE;
            }
        }
        else
        {
            if (pullUp == TRUE)
            {
                //input voltage is high with a pull-up
                sensor->error.B.openCircuit = TRUE;
                sensor->error.B.shortCircuit = FALSE;
            }
            else
            {
                //input voltage is high with a pull-down
                sensor->error.B.shortCircuit = TRUE;
                sensor->error.B.openCircuit = FALSE;
            }
        }
    }

    return temperature;
}

/*********************************************************************************************************//**
 * @brief Function used to get measurement data.
 *************************************************************************************************************
 * @param  [in]      sensorType - defines which measurement data to return
 * @return Latest LFADCM data.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_TEMP_getAdcMeas, ".TI.ramfunc");
static uint16 MDL_TEMP_getAdcMeas(MDL_TEMP_sensor_E sensorType)
{
     return MDL_TEMP_ValueStore[sensorType];
}

/*********************************************************************************************************//**
 * @brief Function used to get max temperature.
 *************************************************************************************************************
 * @param  [in]
 * @return
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_TEMP_getIGBTTempMax_Out, ".TI.ramfunc");
void MDL_TEMP_getIGBTTempMax_Out(sint16 valueOut[])
{
    sint16 tempIGBTA;
    sint16 tempIGBTB;
    sint16 tempIGBTC;
    sint16 tempIGBTMax;

    tempIGBTA = MDL_TEMP_Handle.sensor[MDL_TEMP_sensor_IGBT_A].temp;
    tempIGBTB = MDL_TEMP_Handle.sensor[MDL_TEMP_sensor_IGBT_B].temp;
    tempIGBTC = MDL_TEMP_Handle.sensor[MDL_TEMP_sensor_IGBT_C].temp;
    tempIGBTMax = getMaxOfThree_int16(tempIGBTA,tempIGBTB,tempIGBTC);

    valueOut[MDL_TEMP_sensor_IGBT_Max]  = tempIGBTMax;
}

/*********************************************************************************************************//**
*********************************************************************************************************//**
 * @brief Function used to Judge the MotorTemp IO_Flag.
 *************************************************************************************************************
 * @param  [in]
 * @return 
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date 20240819
 ************************************************************************************************************/
static void MDL_MotorTEMP_SwitchJudge(uint16 rawADC)
{   
    static uint8   Cnt1 = 0;//IO切换计数器
    static uint8   Cnt2 = 0;//上电切换计时器
    
    if ((MtrTemp_State.IO_Flag == FALSE) && (rawADC < CFG_MDL_TEMP_NTCLookup1[MtrTemp_SwitchPoint_Cal(MtrTemp_LowToHigh)]) \
    && (MtrTemp_State.SwitchFault_L2H == FALSE)) //低温切到高温
    {
        if (Cnt1 >= MtrTemp_Switch_DelayCnt)
        {   
            MtrTemp_State.IO_Flag = TRUE;//高电平
            MtrTemp_State.Ignition_Flag = TRUE;
            Cnt1 = 0;
        }
        else 
        {
            Cnt1 ++;
        }
    }
    else if ((Cnt2 >= MtrTemp_Switch_DelayCnt) && (MtrTemp_State.Ignition_Flag == FALSE))//一段时间后上电标志位强制置位
    { 
        MtrTemp_State.Ignition_Flag = TRUE;
        Cnt1 = 0;
    }
    else if ((MtrTemp_State.IO_Flag == TRUE) && (rawADC > CFG_MDL_TEMP_NTCLookup2[MtrTemp_SwitchPoint_Cal(MtrTemp_HighToLow)]) \
    && (MtrTemp_State.SwitchFault_H2L == FALSE)) //高温切到低温
    {
        if (Cnt1 >= MtrTemp_Switch_DelayCnt)
        {   
            MtrTemp_State.IO_Flag = FALSE;//低电平
            Cnt1 = 0;
        }
        else 
        {
            Cnt1 ++;
        }
    }
    else //正常采样
    {
        Cnt1 = 0;
        if (Cnt2 >= MtrTemp_Switch_DelayCnt)//防止溢出
        {
            Cnt2 = MtrTemp_Switch_DelayCnt;
        }
        else 
        {
            Cnt2++;
        }
    }
}

/*********************************************************************************************************//**
*********************************************************************************************************//**
 * @brief Function used to Read the Actual IO State with delay time.
 *************************************************************************************************************
 * @param  [in]
 * @return 
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date 20240819
 ************************************************************************************************************/
static void MDL_MotorTEMP_SwitchHandle(void)
{
    static uint8   ReadDelay_Cnt = 0;//延时计时器
    static boolean IO_RiseLatchFlag = FALSE;//上升沿锁存标志位
    static boolean IO_FallLatchFlag = FALSE;//下降沿锁存标志位
    static boolean IO_RiseLatchFlag_Last = FALSE;//上一时刻上升沿锁存标志位
    static boolean IO_FallLatchFlag_Last = FALSE;//上一时刻下降沿锁存标志位
    static boolean EC_Reset = TRUE;//退出锁存标志位

//    GATE_DRIVE_mtrtemp1_ctrl(MtrTemp_State.IO_Flag);//操作底层IO接口
    motorTempLowHighSwitchIO(MtrTemp_State.IO_Flag);

    //分别捕捉逻辑IO上升沿和下降沿并锁存
    IO_RiseLatchFlag = ((MtrTemp_State.IO_Flag && (!MtrTemp_State.IO_Flag_Last)) || IO_RiseLatchFlag_Last) && (EC_Reset);
    IO_FallLatchFlag = (((!MtrTemp_State.IO_Flag) && MtrTemp_State.IO_Flag_Last) || IO_FallLatchFlag_Last) && (EC_Reset);

    if (IO_RiseLatchFlag || IO_FallLatchFlag)//检测到切换指令
    { 
        if(ReadDelay_Cnt >= MtrTemp_Read_DelayCnt)//硬件测试最长约45ms切换完成,延时需大于此时间
        {
            ReadDelay_Cnt = 0;
            EC_Reset = FALSE;
//            MtrTemp_State.Actual_IO_Flag = (boolean)(Dio_ReadChannel(DioConf_DioChannel_DioChannel_DO_MT1_CTRL_1H_PE7));//读取实际IO状态
            MtrTemp_State.Actual_IO_Flag = (boolean)(motorTempSwitchIOstatus());
        }
        else 
        {   
            ReadDelay_Cnt++;
        }
    }
    else//正常过程
    {
        EC_Reset = TRUE;      
    }
    
    IO_RiseLatchFlag_Last      =  IO_RiseLatchFlag;
    IO_FallLatchFlag_Last      =  IO_FallLatchFlag;
    MtrTemp_State.IO_RiseLatchFlag  = IO_RiseLatchFlag;
    MtrTemp_State.IO_FallLatchFlag  = IO_FallLatchFlag;
}

/*********************************************************************************************************//**
 * @brief Function used to get motor temperature.
 *************************************************************************************************************
 * @param  [in]
 * @return 
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date 20240819
 ************************************************************************************************************/
#pragma CODE_SECTION(MDL_TEMP_getMtrTemp_Out, ".TI.ramfunc");
void MDL_TEMP_getMtrTemp_Out(sint16 valueOut[])
{
    sint16 tempMotor1;
    sint16 tempMotorOut;
    static sint16 tempMotorOut_Last;
    static boolean Transition_Flag_Last = FALSE; //上一时刻过渡区间标志位
    static boolean EC_Rest = TRUE; //重入标志位
    static uint8   Output_Cnt = 0;
    
    tempMotor1 = MDL_TEMP_Handle.sensor[MDL_TEMP_sensor_MOTOR].temp;

    #if (MtrTemp_Switch_Enable == TRUE)
    //过渡区间判断
    MtrTemp_State.Transition_Flag = (MtrTemp_State.IO_RiseLatchFlag || MtrTemp_State.IO_FallLatchFlag);

    if (MtrTemp_State.Ignition_Flag == FALSE)//上电判断未完成
    {
        tempMotorOut = 25;   
    }
    else//上电判断完成
    {
        if (MtrTemp_State.Transition_Flag)
        {
            tempMotorOut = tempMotorOut_Last;//过渡区间内保持
        }
        else
        {
            tempMotorOut = tempMotor1;
            tempMotorOut = (sint16)MDL_LOWPASS_FLT_Update((float32)tempMotorOut,&motor_temp_1_flt);//最终输出之前低通滤波
        }

       MtrTemp_State.Actual_IO_Flag_Last = MtrTemp_State.Actual_IO_Flag;
       Transition_Flag_Last = MtrTemp_State.Transition_Flag;
    }
    #else 
    {
        tempMotorOut = tempMotor1;
        tempMotorOut = (sint16)MDL_LOWPASS_FLT_Update((float32)tempMotorOut,&motor_temp_1_flt);//最终输出之前低通滤波
    }
    #endif
    
    tempMotorOut_Last = tempMotorOut;
    valueOut[MDL_TEMP_sensor_MOTOR_Max] = tempMotorOut;

    //观测用
    MtrTemp_State.MtrTemp1 = tempMotor1;
    MtrTemp_State.MtrTemp_Out = tempMotorOut;
    MtrTemp_State.MtrTemp_Out_Last = tempMotorOut_Last;
}

/*********************************************************************************************************//**
 * @brief Function used to check MtrTemp switch fault.
 *************************************************************************************************************
 * @param  [in]
 * @return 
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author 
 * @date 20240927
 ************************************************************************************************************/
static boolean MDL_MotorTEMP_SwitchFaultDiagnose(boolean IO, boolean IO_Last, boolean Actual_IO)
{
    static uint8    TimeOut_Cnt = 0;//计时器
    static boolean  Enter_Flag  = FALSE; //重入标志位
    static boolean  Fault_Flag = FALSE;//故障标志位

    if (IO && (!IO_Last))//检测到逻辑IO上升沿脉冲
    {
        Enter_Flag = TRUE;
    }
    if (Enter_Flag)
    {
        if (!Actual_IO)//实际IO还未切换完成
        {
            TimeOut_Cnt ++;
        }
        else
        {
            TimeOut_Cnt = 0;
            Enter_Flag  = FALSE;//正常状态即复位
        }
    }

    if ((TimeOut_Cnt >= (MtrTemp_Read_DelayCnt+MtrTemp_SwitchFault_Times)) && (Enter_Flag == TRUE)) //每次切换连续三次失败
    {
        Fault_Flag = TRUE;
    }
   
   return Fault_Flag;
}

//返回电机温度切换结构体指针
MtrTemp_Switch* MDL_MtrTempSwitch_Feedback(void)
{
    return &MtrTemp_State;
}
/*************************************************************************************************************
 *                                  END OF FILE
 ************************************************************************************************************/
