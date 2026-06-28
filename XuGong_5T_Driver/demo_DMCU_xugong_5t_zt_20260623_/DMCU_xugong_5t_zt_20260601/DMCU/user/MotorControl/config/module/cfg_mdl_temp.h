/*********************************************************************************************************//**
 * @file   cfg_mdl_temp.h                                                                                    *
 * @author                                                                                                   *
 * @brief  Module temperature configuration header file.                                                     *
 *************************************************************************************************************  
*
**************************************************************************************************************/                                                                                           

#ifndef CFG_MDL_TEMP_H_
#define CFG_MDL_TEMP_H_

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "Data_Types.h"

/*************************************************************************************************************
*                                  ENUMERATIONS                                                             *
*************************************************************************************************************/
typedef enum MDL_TEMP_sensor_ENUM
{
    MDL_TEMP_sensor_MOTOR = 0u,             //!< 电机温度1
    MDL_TEMP_sensor_MOTOR_2,                //!< 电机温度2
    MDL_TEMP_sensor_IGBT_A,                 //!< A  IGBT 温度
    MDL_TEMP_sensor_IGBT_B,                 //!< B  IGBT 温度
    MDL_TEMP_sensor_IGBT_C,                 //!< C  IGBT 温度
    MDL_TEMP_sensor_CTLB_TEMP,
    MDL_TEMP_sensor_P_KL30,
    MDL_TEMP_sensor_VCC_13V,
    MDL_TEMP_sensor_VCC_5V,
    MDL_TEMP_sensor_COUNT
} MDL_TEMP_sensor_E;

typedef enum MDL_TEMP_tableType_ENUM
{
    MDL_TEMP_tableType_FALL = 0u,           //!< voltage input falls with temperature
    MDL_TEMP_tableType_RISE                 //!< voltage input rises with temperature
} MDL_TEMP_tableType_E;

typedef enum MDL_TEMP_pullType_ENUM
{
    MDL_TEMP_pullType_UP = 0u,          //!< sensor connected to a pull-up
    MDL_TEMP_pullType_DOWN              //!< sensor connected to a pull-down
} MDL_TEMP_pullType_E;

typedef enum MDL_TEMP_conversionType_ENUM
{
    MDL_TEMP_conversionType_LINEAR = 0u,    //!< linear conversion type
    MDL_TEMP_conversionType_LOOKUP          //!< lookup conversion type
} MDL_TEMP_conversionType_E;

typedef enum MDL_TEMP_sensorOutMax_ENUM
{
    MDL_TEMP_sensor_MOTOR_Max,                  //电机温度最大值
    MDL_TEMP_sensor_IGBT_Max,                   //IGBT温度最大值

    MDL_TEMP_sensor_Max_COUNT
} MDL_TEMP_sensorOutMax_E;

/*************************************************************************************************************
 *                                  UNIONS
 ************************************************************************************************************/
 //! Common error structure
typedef union MDL_TEMP_error_UNION
{
    uint8 R;
    struct
    {
        uint8 : 5;
                uint8 overValue : 1;            //!<    »  ѹ  ־λ
                uint8 shortCircuit : 1;         //!<   ·
                uint8 openCircuit : 1;          //!<   ·
    } B;
} MDL_TEMP_error_U;

/*************************************************************************************************************
 *                                  DATA STRUCTURES
 ************************************************************************************************************/
typedef struct MDL_TEMP_conversionLinear_STRUCT
{
    float32 sensitivity;                    //!<    Լ   -б
    float32 tempAt0V;                       //!<    Լ   -ƫ
} MDL_TEMP_conversionLinear_S;

typedef struct MDL_TEMP_conversionLookup_STRUCT
{
    MDL_TEMP_tableType_E tableType;        //!<        ½  ı
    MDL_TEMP_pullType_E  pullResistorType; //!<
    uint16            *table;            //!      ַ
    uint8              size;             //!<    Ĵ С
    uint8              step;             //!<           ڲ
    sint16              min;              //!<     һ   ±  Ӧ
    sint16              max;              //!<       һ   ±  Ӧ
} MDL_TEMP_conversionLookup_S;

//! Temperature thresholds
typedef struct MDL_TEMP_range_STRUCT
{
    sint16 rangeMin;                      //!<   Сֵ
    sint16 rangeMax;                      //!<    ֵ
} MDL_TEMP_range_S;

typedef struct MDL_TEMP_conversion_STRUCT
{
    MDL_TEMP_conversionLinear_S linear;    //!< linear conversion parameters
    MDL_TEMP_conversionLookup_S lookup;    //!< lookup table conversion parameters
} MDL_TEMP_conversion_S;

typedef struct MDL_TEMP_sensor_STRUCT
{
    MDL_TEMP_conversionType_E type;        //!< conversion type
    MDL_TEMP_conversion_S     conversion;  //!< conversion data - interpretation depends on the conversion type
} MDL_TEMP_sensor_S;

//! Structure for handling temperature
typedef struct MDL_TEMP_sensorCfg_STRUCT
{
    MDL_TEMP_sensor_E      sensor;         //!< Sensor
    MDL_TEMP_sensor_S     *sensorType;     //!<
    MDL_TEMP_range_S      *valueRange;     //!< ֵ  Χ
} MDL_TEMP_sensorCfg_S;

typedef struct MDL_TEMP_sensorHandle_STRUCT
{
    MDL_TEMP_sensorCfg_S *config;          //!< Temperature sensor configuration structure value
    sint16               temp;            //!< Measured temperature
    MDL_TEMP_error_U      error;           //!< Error flags
} MDL_TEMP_sensorHandle_S;

//! Temperature module configuration structure
typedef struct MDL_TEMP_config_STRUCT
{
    MDL_TEMP_sensorCfg_S sensorConfig[MDL_TEMP_sensor_COUNT]; //!< Configuration array for all the handled errors.
    uint8              measCount;                           //!< Number of LFADC measurements
} MDL_TEMP_config_S;

//! Temperature module handle structure
typedef struct MDL_TEMP_handle_STRUCT
{
    MDL_TEMP_config_S       *config;
    MDL_TEMP_sensorHandle_S  sensor[MDL_TEMP_sensor_COUNT];
} MDL_TEMP_handle_S;

/*************************************************************************************************************
 *                                  DEFINES                                                                  *
 *************************************************************************************************************/
#define CFG_MDL_TEMP_MOTOR_RangeMax        (175u)
#define CFG_MDL_TEMP_MOTOR_RangeMin        (-40)
#define CFG_MDL_TEMP_MOTOR_RangeStep       (5u)
#define CFG_MDL_TEMP_IGBT_RangeMax         (175u)
#define CFG_MDL_TEMP_IGBT_RangeMin         (-40)
#define CFG_MDL_TEMP_IGBT_RangeStep        (5u)
#define CFG_MDL_TEMP_CTLB_RangeMax         (125u)
#define CFG_MDL_TEMP_CTLB_RangeMin         (-20)
#define CFG_MDL_TEMP_CTLB_RangeStep        (5u)
/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DECLARATION
 ************************************************************************************************************/
extern MDL_TEMP_config_S CFG_mdlTemp;
extern uint16 CFG_MDL_TEMP_NTCLookup1[];
extern uint16 CFG_MDL_TEMP_NTCLookup2[];
/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DECLARATION                                             *
 *************************************************************************************************************/

#endif // #ifndef CFG_MDL_TEMP_H_

/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
