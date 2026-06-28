/*************************************************************************************************************
 * File: cfg_motror.h                                                                                        *
 *                                                                                                           *
 * Dir-4.9: A function should be used in preference to a function-like macro where they are interchangeable. *
 *                 *//* PRQA S 3453 EOF # Function-macro used for faster code execution. *//*                *
 * Implemented by message(s):                                                                                *
 *  A function could probably be used instead of this function-like macro.                                   *
 *************************************************************************************************************/

#ifndef CFG_MOTOR_H_
#define CFG_MOTOR_H_

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "Data_Types.h"
#include "utils.h"

/*************************************************************************************************************
 *                                  DEFINES                                                                  *
 *************************************************************************************************************/
/* --------------------- -------- *
 *       MOTOR CONFIGURATION      *
 * ------------------------------ */
#define CTRL_ANGLE_RESOLUTION          (0x03FFu)
#define CTRL_ANGLE_RESOLUTION_4095     (0x0FFFu)


#define VERION_NUM_HBYTE 1
#define VERION_NUM_LBYTE 1


#define CFG_MOTOR_RS     ((float32) 0.01625)         //!< Stator resistance
#define CFG_MOTOR_LD     ((float32) 0.0003784)       //!< Stator inductance (d-axis)
#define CFG_MOTOR_LQ     ((float32) 0.0009644)       //!< Stator inductance (q-axis)
#define CFG_MOTOR_PHI    ((float32) 0.1023)        //!< Flux induced by permanent magnets v/rads 43Vrms/1000rpm 0.1188    0.12436
#define CFG_MOTOR_ZP     ((uint8)    4)             //!< Number of pole pairs
#define CFG_MOTOR_JM     ((float32) 0.0184)         //!< Motor inertia
#define CFG_MOTOR_KT     ((float32) 0.6328)         //!< Motor torque constant
#define CFG_MOTOR_T_MAX  ((float32) 250.00)         //!< Motor torque limit (Nm) //250
#define CFG_MOTOR_SPEED_LIMIT ((float32) 888.25)       //!< Speed limit in rad/s  rpm=w/2pi*60
//#define CFG_MOTOR_SPEED_LIMIT ((float32) 100.0)       //!< Speed limit in rad/s  rpm=w/2pi*60
                                                      //11000rpm 对应1152rad/s     2000rpm对应209

#define CFG_MOTOR_TEMP_SENS_CHANLE1    (1u)
#define CFG_MOTOR_TEMP_SENS_CHANLE2    (2u)
#define CFG_MOTOR_TEMP_SENS_USED_CHANLE    (CFG_MOTOR_TEMP_SENS_CHANLE1)

#define CFG_MOTROR_ANGLE_OFFSET     336
#define CFG_CURRENT_HALL_TYPE     1                 //0表示3个HALL   1表示两个HALL A/C两相
#define CFG_RESOLVER_POLE_PAIRS    ((uint8) 4)
#define CFG_RESOLVER_INVERT_ANGLE  (FALSE)

#define HCM_U_W_PHASE_INVERSE       TRUE//TRUE


#define CTRL_ZPRES_RATIO    CFG_MOTOR_ZP / CFG_RESOLVER_POLE_PAIRS    
// resolver = 3, motor = 3, th_m * CTRL_ZPRES_RATIO / 4 = th_m
#define CTRL_GET_EL_ANGLE(theta)   (((theta * CTRL_ZPRES_RATIO) >> 2) & (CTRL_ANGLE_RESOLUTION))

//码值转换成弧度
#define CTRL_RAD_TO_12BIT(radTheta) (uint16)(((float32)radTheta * 4095)/DOUBLE_PI_VALUE)


/* --------------------- -------- *
 *    POWERSTAGE CONFIGURATION    *
 * ------------------------------ */
#define CFG_PWM_FREQUENCY         (10000u)        //!< PWM frequency in Hz
#define CFG_CTRL_TS               ((1.0f / (float32) CFG_PWM_FREQUENCY))

#define CFG_PWM_DEADTIME_COUNT    (2500u)         //!< 2500ns->2.5us
/*
    * The hall current sensor can measure +-1500A (without saturation). The gain is 1.33mV/A, which would
    * create a 1.995V of difference at 1500A. In that case 1500A corresponds to 4.495V and -1500A to 0.505V.
    * That 0.505V - 4.495V range has a linear response of voltage to the current flowing through sensors.
    * Higher currents can be measured but aren't in linear correlation.
    *
    * CFG_BFI_HCM_MAX_CURRENT is the value which would be present at 5V if the correlation was linear
    * through the whole 0 - 5V range.
    */
// #define CFG_HCM_MAX_CURRENT       (1125.0f)  //!< MAX measurable current    //900AÎª1125.0
// #define CFG_HCM_MAX_CURRENT       (1000.0f)  //!< MAX measurable current    //800AÎª1000.0
//#define CFG_HCM_MAX_CURRENT       (625.0f)  //!< MAX measurable current    //500A量程 4095对应625.0A
#define CFG_HCM_MAX_CURRENT       (750.0f)  //!< MAX measurable current    //600A量程 4095对应750.0A

/**
  * MAX voltage at the output of the PI regulator.
  * This needs to be set correctly to the power supply voltage,
  * otherwise the PI regulator anti-wind-up will not work!
  */
#define CFG_V_DC_MAX                                           ((float32) 350.0f)
//! field weaken id threshold 
#define CFG_Field_Weakening_id_threshold                       (382.0f)
//! field weaken id max 
#define CFG_Field_Weakening_id_Max                             (382.0f)
//! is max 
#define CFG_is_Max                                             (382.0f)
//! Overcurrent threshold
#define CFG_CURR_MON_OVERCURRENT                               (458.0f) //1.2倍*峰值电流

//#define CFG_CURR_MON_OVERCURRENT                               (200.0f) //1.2倍*峰值电流
//!< Current leakage threshold as a factor of HCM_MAX
#define CFG_CURR_MON_LEAKAGE_FACT                              (0.06f)
//!< Temperature errors and faults check enabled
#define CFG_TEMP_ERRORS_CHECK_EN                               (TRUE)

//软件过压阈值
#define CFG_DC_OVER_VOLTAGE                                     (420.0f)//最大电压*1.2
//软件欠压阈值
#define CFG_DC_UNDER_VOLTAGE                                    (200.0f)



// Derating mechanisms
#define CFG_SWITCHING_MODULES_TEMPERATURE_BASED_DERATING_EN    (TRUE)
#define CFG_COLDPLATE_TEMPERATURE_BASED_DERATING_EN            (TRUE)
#define CFG_MOTOR_TEMPERATURE_BASED_DERATING_EN                (TRUE)
#define CFG_CAPACITORS_TEMPERATURE_BASED_DERATING_EN           (TRUE)
#define CFG_SPEED_BASED_DERATING_EN                            (TRUE)
#define CFG_VOLTAGE_BASED_DERATING_EN                          (FALSE)

// PWM macros used for consistency across multiple modules
#define CFG_PWM_MODULE                                         (0u)
#define CFG_PWM_MASTER_SUBMODULE                               (0u)
#define CFG_PHASE_A                                            (0u)
#define CFG_PHASE_B                                            (1u)
#define CFG_PHASE_C                                            (2u)
#define CFG_PHASE_COUNT                                        (3u)

//ASC保护速度限制
#define CFG_SHORTCIRCUIT_SPEED		10000
#define CFG_OPENCIRCUIT_SPEED		10000

//电流零漂校准速度限制
#define CFG_currentcalibration_SPEED                           53	    //500rpm

//每1ms，转矩步进值
#define CFG_TORQUE_STEP_PER_MILSECOND						(30.0f)  //(300.0f)   //2.3N/1ms

#endif
/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
