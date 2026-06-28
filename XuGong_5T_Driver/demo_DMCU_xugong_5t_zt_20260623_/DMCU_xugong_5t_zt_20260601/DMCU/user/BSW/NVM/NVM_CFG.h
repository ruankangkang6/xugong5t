#ifndef __NVM_CFG_H__
#define __NVM_CFG_H__


#define NVM_PAGE_SIZE    ((uint32)0x00004000)   /* FLASH Page Size */
#define NVM_START_ADDR   ((uint32)0x08008000)   /* Start @ of user Flash area */
#define NVM_END_ADDR     ((uint32)0x08010000)   /* End @ of user Flash area */


#define NVM_TRAP_FALG_A   ((uint32)0x5A55A541)
#define NVM_TRAP_FALG_B   ((uint32)0x5A55A542)
#define NVM_TRAP_FALG_C   ((uint32)0x5A55A543)
#define NVM_TRAP_FALG_D   ((uint32)0x5A55A544)

// Motor parameter index enum (consistent with MOTOR_PARA_T structure member order)
typedef enum
{
    MOTOR_PARA_ANGLE_OFFSET = 0,        // 0xFD00
    MOTOR_PARA_SPD_UP_LIMIT,            // 0xFD01
    MOTOR_PARA_SPD_UNDER_LIMIT,         // 0xFD02
    MOTOR_PARA_TRQ_UP_LIMIT,            // 0xFD03
    MOTOR_PARA_TRQ_UNDER_LIMIT,         // 0xFD04
    MOTOR_PARA_LO_SPD_CMD_FLT_COFF,     // 0xFD05
    MOTOR_PARA_HI_SPD_CMD_FLT_COFF,     // 0xFD06
    MOTOR_PARA_BRAKE_SPD_CMD_FLT_COFF,  // 0xFD07
    MOTOR_PARA_KP_KI_LO_SPD_TH,         // 0xFD08
    MOTOR_PARA_KP_KI_HI_SPD_TH,         // 0xFD09
    MOTOR_PARA_KP_LO_SPD,               // 0xFD10
    MOTOR_PARA_KI_LO_SPD,               // 0xFD11
    MOTOR_PARA_KP_HI_SPD,               // 0xFD12
    MOTOR_PARA_KI_HI_SPD,               // 0xFD13
    MOTOR_PARA_SLOPE_HOLD_TIME,         // 0xFD14
    MOTOR_PARA_SLOPE_HOLD_TRQ,          // 0xFD15
    MOTOR_PARA_SLOPE_EXIT_TIME,         // 0xFD16
    MOTOR_PARA_SLOPE_EXIT_TRQ,          // 0xFD17
    MOTOR_PARA_HAND_BRAKE_CLEAR_TRQ_TIME, // 0xFD18
    MOTOR_PARA_KF,                      // 0xFD19
    MOTOR_PARA_MAX_NUM
} MOTOR_PARA_IDX_E;

// Motor parameter configuration: default value, min value, max value
typedef struct
{
    float32 defaultVal;  // Default value
    float32 minVal;      // Minimum value
    float32 maxVal;      // Maximum value
} MOTOR_PARA_LIMIT_T;

// Motor parameter limits array (in MOTOR_PARA_T structure order)
extern const MOTOR_PARA_LIMIT_T MOTOR_PARA_LIMITS[MOTOR_PARA_MAX_NUM];

#endif

