/*********************************************************************************************************//**
 * @file   utils.h                                                                                           *
 * @author                                                                                   *
 * @brief  Utilities header file.                                                                            *
 *************************************************************************************************************
 * @page misra_violations MISRA-C:2012 violations                                                            *
 *                                                                                                           *
 * @section utils_h utils.h                                                                                  *
 * Violates MISRA 2012 Advisory Dir 4.9, A function should be used in preference to a function-like          *
 * macro where they are interchangeable.                                                                     *
 * @li A function could probably be used instead of this function-like macro.                                *
 *     (PRQA QAC Message 3453)                                                                               *
 *************************************************************************************************************/

#ifndef UTILS_H_
#define UTILS_H_

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "Data_Types.h"

/*************************************************************************************************************
 *                                  DEFINES                                                                  *
 *************************************************************************************************************/
// Types MAX and MIN values
#define UINT8T_VALUE_MIN            ((uint8) 0)
#define UINT8T_VALUE_MAX            ((uint8) (UINT8T_VALUE_MIN - 1))
#define UINT8T_VALUE_ONE            ((uint8) (UINT8T_VALUE_MIN + 1))
#define INT8T_VALUE_MIN             ((uint8) 0x7F)
#define INT8T_VALUE_MAX             ((uint8) 0xFF)

#define UINT16T_VALUE_MIN           ((uint16) 0)
#define UINT16T_VALUE_MAX           ((uint16) (UINT16T_VALUE_MIN - 1))
#define UINT16T_VALUE_ONE           ((uint16) (UINT16T_VALUE_MIN + 1))
#define INT16T_VALUE_MIN            ((uint16) 0x7FFF)
#define INT16T_VALUE_MAX            ((uint16) 0xFFFF)

#define UINT32T_VALUE_MIN           ((uint32) 0u)
#define UINT32T_VALUE_MAX           ((uint32)(0xFFFFFFFFu))
#define UINT32T_VALUE_ONE           ((uint32) (UINT32T_VALUE_MIN + 1))
#define INT32T_VALUE_MIN            ((uint32) 0x7FFFFFFF)
#define INT32T_VALUE_MAX            ((uint32) 0xFFFFFFFF)

#define FLOAT_VALUE_MAX             ((float32) 3.4028234664e+38)
#define FLOAT_VALUE_MIN             -FLOAT_VALUE_MAX

// Time constants
#define M_SECOND                    /1000.0f
#define U_SECOND                    /1000000.0f
#define N_SECOND                    /1000000000.0f

#define DEF_OFF                     (0u)
#define DEF_ON                      (1u)
#define DEF_NO                      (0u)
#define DEF_YES                     (1u)
#define DEF_DISABLED                (0u)
#define DEF_ENABLED                 (1u)

// Defines used by the motor control
#define PI_VALUE                    (3.1415926535897932384626433832795f)
#define DOUBLE_PI_VALUE             (6.283185307179586476925286766559f)
#define RPS_TO_RPM                  (60.0f / DOUBLE_PI_VALUE)
#define ANGLE_IN_DEGREES            (360.0f / 4095.0f)

// There is no packed struct attribute on win32, use this macro for interoperability
#ifdef _WIN32
#define packedStruct struct
#else
#define packedStruct struct __attribute__((packed))
#endif

#ifdef _WIN32
#define ALIGNED_32
#else
#define ALIGNED_32 __attribute__((aligned(32)))
#endif

#define UTILS_UINT32_BIT_MASK_VALS_NUM              (32U)
#define UTILS_UINT16_BIT_MASK_VALS_NUM              (16U)
#define UTILS_UINT8_BIT_MASK_VALS_NUM               (8U)
#define UTILS_UINT_BIT_MASK_VALS_NOT_VALID          (0U)

// Check parameter interval (borders are included)
#define INTERVAL_CHECK(ERROR, ARG, START, END)      \
        if(((ARG) < (START)) || ((ARG) > (END))) {  \
            (ERROR) = ERR_INVALID_ARG;              \
        }

// Check if 1 argument is NULL_PTR
#define NULL_CHECK1(ERROR, ARG1) \
    if(((ARG1) == NULL_PTR)) {   \
        (ERROR) = ERR_NULL_PTR;  \
    }

// Check if 2 arguments are NULL_PTR
#define NULL_CHECK2(ERROR, ARG1, ARG2)                 \
    if(((ARG1) == NULL_PTR) || ((ARG2) == NULL_PTR)) { \
        (ERROR) = ERR_NULL_PTR;                        \
    }

// Check if 3 arguments are NULL_PTR
#define NULL_CHECK3(ERROR, ARG1, ARG2, ARG3)                                   \
    if(((ARG1) == NULL_PTR) || ((ARG2) == NULL_PTR) || ((ARG3) == NULL_PTR)) { \
        (ERROR) = ERR_NULL_PTR;                                                \
    }

// Check if 4 arguments are NULL_PTR
#define NULL_CHECK4(ERROR, ARG1, ARG2, ARG3, ARG4)                                                     \
    if(((ARG1) == NULL_PTR) || ((ARG2) == NULL_PTR) || ((ARG3) == NULL_PTR) || ((ARG4) == NULL_PTR)) { \
        (ERROR) = ERR_NULL_PTR;                                                                        \
    }

/*************************************************************************************************************
 *                                  ENUMERATIONS                                                             *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  DATA STRUCTURES                                                          *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  UNIONS                                                                   *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  DATA TYPES                                                               *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DECLARATION                                             *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DECLARATION                                             *
 *************************************************************************************************************/
uint8  Utils_getBitMask8(const uint8 index);
uint16 Utils_getBitMask16(const uint8 index);
uint32 Utils_getBitMask32(const uint8 index);
uint32 Utils_getBitMask32Width(const uint8 index);
sint8   Utils_outOfRangeU(const uint32 val, const uint32 lowLimit, const uint32 highLimit);
sint8   Utils_outOfRange(const sint32 val, const sint32 lowLimit, const sint32 highLimit);
sint32  Utils_abs(const sint32 val);
uint32 Utils_getGCD(const uint32 num1, const uint32 num2);
void     Utils_reverse(uint8 *data, const uint8 dataCount);

#endif // #ifndef UTILS_H_

/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
