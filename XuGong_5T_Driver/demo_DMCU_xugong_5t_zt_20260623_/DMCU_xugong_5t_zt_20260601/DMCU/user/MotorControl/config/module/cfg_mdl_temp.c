/*********************************************************************************************************//**
 * @file   cfg_mdl_temp.c                                                                                    *
 * @author                                                                                                   *
 * @brief  Module temperature configuration source file.                                                     *
 *************************************************************************************************************
                                                                                                             *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "cfg_mdl_temp.h"
#include "cfg_motor.h"
/*************************************************************************************************************
 *                                  PRIVATE DEFINES                                                          *
 *************************************************************************************************************/
// 模块温度传感器配置
#define CFG_MDL_TEMP_SW_MOD_SENSOR         (CFG_MDL_TEMP_sensor_NTC)                 //!< 模块温度配置
// 低电压监测配置
#define CFG_MDL_LOW_VOLTAGE_SENSOR         (CFG_MDL_Low_Voltage_IN)                   //!< 低压电压采样配置
#define CFG_MDL_VCC13V_VOLTAGE_SENSOR      (CFG_MDL_Vcc13V_Voltage_IN)                //!< Vcc13V电压采样配置
#define CFG_MDL_VCC5V_VOLTAGE_SENSOR       (CFG_MDL_Vcc5V_Voltage_IN)                   //!< Vcc5V电压采样配置
// 电机温度传感器配置
//#define CFG_MDL_TEMP_MOTOR_SENSOR1         (CFG_MDL_TEMP_sensor1_NTC)                //!< 电机温度1采样配置
#define CFG_MDL_TEMP_MOTOR_SENSOR2         (CFG_MDL_TEMP_sensor2_NTC)                //!< 电机温度2采样配置

#define CFG_MDL_TEMP_MOTOR_SENSOR1         (CFG_MDL_TEMP_sensor1_PT1000)                //!< 电机温度1采样配置

/*************************************************************************************************************
 *                                  PRIVATE VARIABLES                                                        *
 *************************************************************************************************************/

 /* --------------------------*
  *       温度传感器表格       *
  * ------------------------- */

/*-------------------控制器 IGBT温度表格---------------------*/
static uint16 CFG_MDL_TEMP_NTCLookup[]  =   
{
    // 3867, 3846, 3819, 3785, 3742, 3690, 3626,
    // 3552, 3464, 3363, 3250, 3124, 2986, 2838,
    // 2683, 2521, 2357, 2192, 2029, 1871, 1718,
    // 1572, 1435, 1307, 1188, 1078, 978, 887,
    // 804,  729,  661,  600,  545,  496,  451,
    // 411,  375,  343,  313,  287,  263,  242,
    // 223,  205

    // 3868, 3847, 3820, 3785, 3742, 3690, 3627,
    // 3552, 3464, 3364, 3250, 3124, 2986, 2839,
    // 2683, 2522, 2358, 2193, 2030, 1871, 1718,
    // 1572, 1435, 1307, 1188, 1079, 979, 887,
    // 805,  730,  662,  601,  546,  496,  452,
    // 412,  376,  343,  314,  288,  264,  242,
    // 223,  205

    //-40到175度
    3852,   3829,   3800,   3765,   3721,   3669,   3606,
    3532,   3447,   3349,   3238,   3116,   2982,   2839,
    2687,   2530,   2369,   2206,   2045,   1887,   1733,
    1587,   1447,   1316,   1195,   1083,   980,    886,
    802,    723,    654,    591,    534,    483,    437,
    396,    359,    325,    295,    269,    244,    222,
    204,    185
};

static uint16 CFG_MDL_CTLB_NTCLookup[]  =   
{
    //-20到125度
    4095,   3992,   3844,   3671,   3472,   3251,   3012,   2761,   2506,   2252,
    2007,   1775,   1561,   1365,   1189,   1034,   897,    778,    674,    585,
    508,    442,    385,    336,    294,    258,    226,    199,    176,    156
};

/*-------------------电机温度表格----------------------------*/
//调试PT100,
 uint16 CFG_MDL_TEMP_PT1000Lookup[]  =
{
//    626, 701, 777, 852, 930, 1002, 1077,
//    1152, 1226, 1300, 1375, 1449, 1522, 1596,
//    1669, 1743, 1816, 1889, 1962, 2034, 2107,
//    2179, 2251, 2323, 2395, 2466, 2538, 2609,
//    2680, 2751, 2822, 2893, 2963, 3033, 3103,
//    3174, 3243, 3313, 3383, 3452, 3521, 3590,
//    3659, 3728

     //pt1000温度表格 -40到175度
     725 ,808 ,891 ,973 ,1054 ,1135 ,1215 ,
     1294 ,1372 ,1450 ,1527 ,1604 ,1680 ,1755 ,
     1830 ,1904 ,1977 ,2050 ,2122 ,2194 ,2265 ,
     2336 ,2405 ,2475 ,2544 ,2612 ,2680 ,2747 ,
     2813 ,2880 ,2945 ,3010 ,3075 ,3139 ,3203 ,
     3266 ,3328 ,3390 ,3452 ,3513 ,3574 ,3634 ,
     3694 ,3753
};

//NTC低温段有效，每隔5°C插值---20240815更新
 uint16 CFG_MDL_TEMP_NTCLookup1[]  =
{
    // 3892, 3815, 3715, 3589, 3435, 3251, 3038,
    // 2801, 2545, 2279, 2012, 1754, 1511, 1289,
    // 1091, 918,  768,  642,  535,  446,  371,
    // 310,  259,  217,  182,  154,  130,  110,
    // 94,   80,   68,   59,   51,   44,   38,
    // 33,   29,   25,   22,   20,   17,   15,
    // 14,   12

    //V5电机 NTC低温度表格 -40到175度
    3889,   3811,   3711,   3584,   3429,   3243,   3029,
    2791,   2534,   2268,   2001,   1743,   1501,   1280,
    1082,   910,    762,    636,    530,    441,    368,
    307,    257,    215,    181,    152,    128,    109,
    93,     79,     68,     58,     50,     43,     37,
    33,     28,     25,     22,     19,     17,     15,
    13,     12
};

 //NTC高温段有效，每隔5°C插值---20240815更新
 uint16 CFG_MDL_TEMP_NTCLookup2[]  =   
 {
    // 4092, 4091, 4089, 4086, 4083, 4078, 4072,
    // 4064, 4055, 4042, 4026, 4006, 3982, 3952,
    // 3915, 3871, 3819, 3757, 3685, 3602, 3507,
    // 3400, 3282, 3152, 3013, 2864, 2709, 2549,
    // 2385, 2222, 2060, 1902, 1749, 1603, 1465,
    // 1336, 1216, 1105, 1003,  910,  826,  749,
    // 680,  617

    //V5电机 NTC高温度表格 -40到175度
    4091,   4090,   4088,   4085,   4082,   4077,   4071,
    4063,   4053,   4040,   4024,   4004,   3980,   3949,
    3913,   3868,   3815,   3753,   3680,   3596,   3501,
    3393,   3274,   3144,   3004,   2855,   2699,   2538,
    2375,   2211,   2049,   1891,   1738,   1593,   1455,
    1327,   1207,   1096,   995,    903,    819,    743,
    674,    612
 }; 



/* --------------------------*
 *       温度传感器计算      *
 * ------------------------- */

/*-------------------KL30计算---------------------*/
//，y = x * (4095/5) = 819 * x(y:mcu采样值，x为低压电压)
static MDL_TEMP_sensor_S CFG_MDL_Low_Voltage_IN =
{
    .type                               = MDL_TEMP_conversionType_LINEAR,
    .conversion.linear.sensitivity      = 0.0086827090052f,
    .conversion.linear.tempAt0V         = 0.01f
};
/*-------------------VCC13V计算---------------------*/
static MDL_TEMP_sensor_S CFG_MDL_Vcc13V_Voltage_IN =
{
    .type                               = MDL_TEMP_conversionType_LINEAR,
    .conversion.linear.sensitivity      = 0.008058017727639f,
    .conversion.linear.tempAt0V         = 0.0f
};
/*-------------------VCC5V计算---------------------*/
static MDL_TEMP_sensor_S CFG_MDL_Vcc5V_Voltage_IN =
{
    .type                               = MDL_TEMP_conversionType_LINEAR,
    .conversion.linear.sensitivity      = 0.0018315018315f,
    .conversion.linear.tempAt0V         = 0.0f
};


/*-------------------电机温度计算---------------------*/
MDL_TEMP_sensor_S CFG_MDL_TEMP_sensor1_PT1000 =
{
   .type                               = MDL_TEMP_conversionType_LOOKUP,
   .conversion.lookup.table            = CFG_MDL_TEMP_PT1000Lookup,
   .conversion.lookup.size             = sizeof(CFG_MDL_TEMP_PT1000Lookup) / sizeof(uint16),
   .conversion.lookup.step             = CFG_MDL_TEMP_MOTOR_RangeStep,
   .conversion.lookup.min              = CFG_MDL_TEMP_MOTOR_RangeMin,
   .conversion.lookup.max              = CFG_MDL_TEMP_MOTOR_RangeMax,
   .conversion.lookup.tableType        = MDL_TEMP_tableType_RISE,
   .conversion.lookup.pullResistorType = MDL_TEMP_pullType_UP
};

 MDL_TEMP_sensor_S CFG_MDL_TEMP_sensor1_NTC =
{
    .type                               = MDL_TEMP_conversionType_LOOKUP,
    .conversion.lookup.table            = CFG_MDL_TEMP_NTCLookup1,
    .conversion.lookup.size             = sizeof(CFG_MDL_TEMP_NTCLookup1) / sizeof(uint16),
    .conversion.lookup.step             = CFG_MDL_TEMP_MOTOR_RangeStep,
    .conversion.lookup.min              = CFG_MDL_TEMP_MOTOR_RangeMin,
    .conversion.lookup.max              = CFG_MDL_TEMP_MOTOR_RangeMax,
    .conversion.lookup.tableType        = MDL_TEMP_tableType_FALL,//温度反向关系 MDL_TEMP_tableType_FALL
    .conversion.lookup.pullResistorType = MDL_TEMP_pullType_UP
};
 MDL_TEMP_sensor_S CFG_MDL_TEMP_sensor2_NTC =
{
    .type                               = MDL_TEMP_conversionType_LOOKUP,
    .conversion.lookup.table            = CFG_MDL_TEMP_NTCLookup2,
    .conversion.lookup.size             = sizeof(CFG_MDL_TEMP_NTCLookup2) / sizeof(uint16), 
    .conversion.lookup.step             = CFG_MDL_TEMP_MOTOR_RangeStep,
    .conversion.lookup.min              = CFG_MDL_TEMP_MOTOR_RangeMin,
    .conversion.lookup.max              = CFG_MDL_TEMP_MOTOR_RangeMax,
    .conversion.lookup.tableType        = MDL_TEMP_tableType_FALL,//温度反向关系
    .conversion.lookup.pullResistorType = MDL_TEMP_pullType_UP
};

/*-------------------IGBT温度计算---------------------*/
static MDL_TEMP_sensor_S CFG_MDL_TEMP_sensor_NTC =
{
    .type = MDL_TEMP_conversionType_LOOKUP,
    .conversion.lookup.table = CFG_MDL_TEMP_NTCLookup,
    .conversion.lookup.size = sizeof(CFG_MDL_TEMP_NTCLookup) / sizeof(uint16),
    .conversion.lookup.step = CFG_MDL_TEMP_IGBT_RangeStep,
    .conversion.lookup.min = CFG_MDL_TEMP_IGBT_RangeMin,
    .conversion.lookup.max = CFG_MDL_TEMP_IGBT_RangeMax,
    .conversion.lookup.tableType = MDL_TEMP_tableType_FALL,
    .conversion.lookup.pullResistorType = MDL_TEMP_pullType_UP
};

/* ---------------控制板温度计算------------------ */
static MDL_TEMP_sensor_S CFG_MDL_TEMP_CTLB_SENSOR =
{
    .type = MDL_TEMP_conversionType_LOOKUP,
    .conversion.lookup.table = CFG_MDL_CTLB_NTCLookup,
    .conversion.lookup.size = sizeof(CFG_MDL_CTLB_NTCLookup) / sizeof(uint16),
    .conversion.lookup.step = CFG_MDL_TEMP_CTLB_RangeStep,
    .conversion.lookup.min = CFG_MDL_TEMP_CTLB_RangeMin,
    .conversion.lookup.max = CFG_MDL_TEMP_CTLB_RangeMax,
    .conversion.lookup.tableType = MDL_TEMP_tableType_FALL,
    .conversion.lookup.pullResistorType = MDL_TEMP_pullType_UP
};
/* --------------------- *
 *       RANGE           *
 * --------------------- */
static MDL_TEMP_range_S CFG_MDL_TEMP_swMod_Range =
{
    .rangeMin = CFG_MDL_TEMP_IGBT_RangeMin,
    .rangeMax = CFG_MDL_TEMP_IGBT_RangeMax
};

static MDL_TEMP_range_S CFG_MDL_TEMP_motor_Range =
{
    .rangeMin = CFG_MDL_TEMP_MOTOR_RangeMin,
    .rangeMax = CFG_MDL_TEMP_MOTOR_RangeMax
};

static MDL_TEMP_range_S CFG_MDL_TEMP_CTLB_Range =
{
    .rangeMin = CFG_MDL_TEMP_CTLB_RangeMin,
    .rangeMax = CFG_MDL_TEMP_CTLB_RangeMax
};

static MDL_TEMP_range_S CFG_MDL_Low_Voltage_Range =
{
    .rangeMin = 0,
    .rangeMax = 5000
};

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION
 ************************************************************************************************************/
MDL_TEMP_config_S CFG_mdlTemp =
{
    .sensorConfig =
    {
        {
            .sensor     = MDL_TEMP_sensor_MOTOR,                
            .sensorType = &CFG_MDL_TEMP_MOTOR_SENSOR1,
            .valueRange = &CFG_MDL_TEMP_motor_Range
        },

        {
            .sensor     = MDL_TEMP_sensor_MOTOR_2,
            .sensorType = &CFG_MDL_TEMP_MOTOR_SENSOR2,
            .valueRange = &CFG_MDL_TEMP_motor_Range
        },

        {
            .sensor     = MDL_TEMP_sensor_IGBT_A,              
            .sensorType = &CFG_MDL_TEMP_SW_MOD_SENSOR,
            .valueRange = &CFG_MDL_TEMP_swMod_Range
        },

        {
            .sensor     = MDL_TEMP_sensor_IGBT_B,
            .sensorType = &CFG_MDL_TEMP_SW_MOD_SENSOR,
            .valueRange = &CFG_MDL_TEMP_swMod_Range
        },

        {
            .sensor     = MDL_TEMP_sensor_IGBT_C,
            .sensorType = &CFG_MDL_TEMP_SW_MOD_SENSOR,
            .valueRange = &CFG_MDL_TEMP_swMod_Range
        },

        {
            .sensor     = MDL_TEMP_sensor_CTLB_TEMP,
            .sensorType = &CFG_MDL_TEMP_CTLB_SENSOR,
            .valueRange = &CFG_MDL_TEMP_CTLB_Range
        },

        {
            .sensor     = MDL_TEMP_sensor_P_KL30,
            .sensorType = &CFG_MDL_LOW_VOLTAGE_SENSOR,
            .valueRange = &CFG_MDL_Low_Voltage_Range
        },

        {
            .sensor     = MDL_TEMP_sensor_VCC_13V,
            .sensorType = &CFG_MDL_VCC13V_VOLTAGE_SENSOR,
            .valueRange = &CFG_MDL_Low_Voltage_Range
        },

        {
            .sensor     = MDL_TEMP_sensor_VCC_5V,
            .sensorType = &CFG_MDL_VCC5V_VOLTAGE_SENSOR,
            .valueRange = &CFG_MDL_Low_Voltage_Range
        },
    },
    .measCount  = (uint8) MDL_TEMP_sensor_COUNT
};


/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
