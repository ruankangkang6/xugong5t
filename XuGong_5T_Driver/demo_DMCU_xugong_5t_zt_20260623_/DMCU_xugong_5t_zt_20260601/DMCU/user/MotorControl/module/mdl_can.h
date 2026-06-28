/*
 * mdl_can.h
 *
 *  Created on: 20250813
 *      Author: vboxuser
 */

#ifndef USER_MOTORCONTROL_MODULE_MDL_CAN_H_
#define USER_MOTORCONTROL_MODULE_MDL_CAN_H_

/*********************************************************************************************************//**
 *                                      Rimac Automobili d.o.o.                                              *
 *                                Ljubljanska 7, 10431 Sveta Nedelja                                         *
 *                                                                                                           *
 *                 (c) Copyright 2019, Rimac Automobili d.o.o., Sveta Nedelja, Croatia                       *
 *                                       All rights reserved                                                 *
 *************************************************************************************************************
 * @file   gen_BFI_can_msg_RR.h                                                                              *
 * @author DBC_extractor9000 v:3.0.3.0                                                                       *
 * @brief  gen_BFI_can_msg_RR.h header file.                                                                 *
 *************************************************************************************************************
 * @page misra_violations MISRA-C:2012 violations                                                            *
 *                                                                                                           *
 * @section GEN_BFI_CAN_MSG_RR_H_ gen_BFI_can_msg_RR.h                                                       *
 * Violates MISRA 2012 Required Rule 6.1, Bit-fields shall only be declared with an appropriate type.        *
 * @li Bit-fields in this struct/union have not been declared explicitly as unsigned or signed.              *
 *     (PRQA QAC Message 0634)                                                                               *
 * @li Bit-fields in this struct/union have been declared with types other than int, signed int, unsigned    *
 *     int or _Bool.                                                                                         *
 *     (PRQA QAC Message 0635)                                                                               *
 *                                                                                                           *
 * Violates MISRA 2012 Required Rule 1.1, The program shall contain no violations of the standard C          *
 * syntax and constraints, and shall not exceed the implementation's translation limits                      *
 * @li Width of bit-field must be no bigger than the width of an 'int'.                                      *
 *     (PRQA QAC Message 0644)                                                                               *
 *                                                                                                           *
 * Violates MISRA 2012 Advisory Rule 19.2, The union keyword should not be used.                             *
 * @li A union type specifier has been defined.                                                              *
 *     (PRQA QAC Message 0750)                                                                               *
 *************************************************************************************************************/

/*************************************************************************************************************
 * File: gen_BFI_can_msg_RR.h                                                                                *
 *                                                                                                           *
 * Rule-6.1: Bit-fields shall only be declared with an appropriate type                                      *
 *               *//* PRQA S 0634 EOF # int is by default signed.     *//*                                   *
 *               *//* PRQA S 0635 EOF # Compiler supports bit-fields. *//*                                   *
 * Implemented by message(s):                                                                                *
 * 0634 [I] Bit-fields in this struct/union have not been declared explicitly as unsigned or signed.         *
 * 0635 [E] Bit-fields in this struct/union have been declared with types other than int, signed int,        *
 *          unsigned int or _Bool.                                                                           *
 *                                                                                                           *
 * Rule-1.1: The program shall contain no violations of the standard C syntax and constraints, and shall     *
 *           not exceed the implementation's translation limits.                                             *
 *               *//* PRQA S 0644 EOF # Compiler supports bit-field members larger than 32 bits. *//*        *
 * Implemented by message(s):                                                                                *
 * 0644 [C] Width of bit-field must be no bigger than the width of an 'int'.                                 *
 *                                                                                                           *
 * Rule-19.2: The union keyword should not be used.                                                          *
 *               *//* PRQA S 0750 EOF # All union members have the same size. *//*                           *
 * Implemented by message(s):                                                                                *
 * 0750  A union type specifier has been defined.                                                            *
 *************************************************************************************************************/


/*************************************************************************************************************
 *                                  DEFINES                                                                  *
 *************************************************************************************************************/

#define CAN_FRAME_FORMATE_INTEL 0u
#define CAN_FRAME_FORMATE_MOTOROLA 1u

//! TX messages
#define CAN_TX_BFI_BOOTLOAD_RX_CAN_ID (0xF4u)
#define CAN_TX_BFI_BOOTLOAD_RX_IS_EXTENDED FALSE
#define CAN_TX_BFI_BOOTLOAD_RX_MSG_PERIOD (10u)
#define BFI_BOOLOAD_RX_FACTR_MULT (1.0f)
#define BFI_BOOLOAD_RX_FACTR_DIV (1.0f)
#define BFI_BOOLOAD_RX_OFFSET (0.0f)

#define CAN_TX_LTS_VDC_UDUQREF_CAN_ID (0x30u) //CAN_TX_BFI_CROSSCHECK_CAN_ID
#define CAN_TX_BFI_CROSSCHECK_IS_EXTENDED FALSE
#define CAN_TX_BFI_CROSSCHECK_MSG_PERIOD (10u)
#define BFI_CURRENT_DC_BUS_FACTR_MULT (10.0f)
#define BFI_CURRENT_DC_BUS_FACTR_DIV (0.1f)
#define BFI_CURRENT_DC_BUS_OFFSET (0.0f)
#define BFI_VOLTAGE_DC_BUS_FACTR_MULT (10.0f)
#define BFI_VOLTAGE_DC_BUS_FACTR_DIV (0.1f)
#define BFI_VOLTAGE_DC_BUS_OFFSET (0.0f)

#define CAN_TX_BFI_DEBUG_CURRENT_VECTORS_CAN_ID (0x120u)
#define CAN_TX_BFI_DEBUG_CURRENT_VECTORS_IS_EXTENDED FALSE
#define CAN_TX_BFI_DEBUG_CURRENT_VECTORS_MSG_PERIOD (250u)
#define BFI_CURRENT_IQ_MEASURED_FACTR_MULT (10.0f)
#define BFI_CURRENT_IQ_MEASURED_FACTR_DIV (0.1f)
#define BFI_CURRENT_IQ_MEASURED_OFFSET (0.0f)
#define BFI_CURRENT_ID_MEASURED_FACTR_MULT (10.0f)
#define BFI_CURRENT_ID_MEASURED_FACTR_DIV (0.1f)
#define BFI_CURRENT_ID_MEASURED_OFFSET (0.0f)
#define BFI_CURRENT_IQ_COMMANDED_FACTR_MULT (10.0f)
#define BFI_CURRENT_IQ_COMMANDED_FACTR_DIV (0.1f)
#define BFI_CURRENT_IQ_COMMANDED_OFFSET (0.0f)
#define BFI_CURRENT_ID_COMMANDED_FACTR_MULT (10.0f)
#define BFI_CURRENT_ID_COMMANDED_FACTR_DIV (0.1f)
#define BFI_CURRENT_ID_COMMANDED_OFFSET (0.0f)

#define CAN_TX_BFI_DEBUG_SYSTEM_FEEDBACK_CAN_ID (0x110u)
#define CAN_TX_BFI_DEBUG_SYSTEM_FEEDBACK_IS_EXTENDED FALSE
#define CAN_TX_BFI_DEBUG_SYSTEM_FEEDBACK_MSG_PERIOD (10u)
#define BFI_UTILISATION_ST_FACTR_MULT (1.0f)
#define BFI_UTILISATION_ST_FACTR_DIV (1.0f)
#define BFI_UTILISATION_ST_OFFSET (0.0f)
#define BFI_ANGLE_MEASURED_FACTR_MULT (10.0f)
#define BFI_ANGLE_MEASURED_FACTR_DIV (0.1f)
#define BFI_ANGLE_MEASURED_OFFSET (0.0f)
#define BFI_CURRENT_PHASE_C_FACTR_MULT (10.0f)
#define BFI_CURRENT_PHASE_C_FACTR_DIV (0.1f)
#define BFI_CURRENT_PHASE_C_OFFSET (0.0f)
#define BFI_CURRENT_PHASE_B_FACTR_MULT (10.0f)
#define BFI_CURRENT_PHASE_B_FACTR_DIV (0.1f)
#define BFI_CURRENT_PHASE_B_OFFSET (0.0f)
#define BFI_CURRENT_PHASE_A_FACTR_MULT (10.0f)
#define BFI_CURRENT_PHASE_A_FACTR_DIV (0.1f)
#define BFI_CURRENT_PHASE_A_OFFSET (0.0f)

#define CAN_TX_BFI_DRIVE_FEEDBACK_CAN_ID (0x20u)
#define CAN_TX_BFI_DRIVE_FEEDBACK_IS_EXTENDED FALSE
#define CAN_TX_BFI_DRIVE_FEEDBACK_MSG_PERIOD (10u)
#define BFI_IGNITION_ST_FACTR_MULT (1.0f)
#define BFI_IGNITION_ST_FACTR_DIV (1.0f)
#define BFI_IGNITION_ST_OFFSET (0.0f)
#define BFI_STATE_ISM_FACTR_MULT (1.0f)
#define BFI_STATE_ISM_FACTR_DIV (1.0f)
#define BFI_STATE_ISM_OFFSET (0.0f)
#define BFI_ENABLE_INVERTER_ST_FACTR_MULT (1.0f)
#define BFI_ENABLE_INVERTER_ST_FACTR_DIV (1.0f)
#define BFI_ENABLE_INVERTER_ST_OFFSET (0.0f)
#define BFI_INVERTER_DISCHARGE_ST_FACTR_MULT (1.0f)
#define BFI_INVERTER_DISCHARGE_ST_FACTR_DIV (1.0f)
#define BFI_INVERTER_DISCHARGE_ST_OFFSET (0.0f)
#define BFI_DRIVE_MODE_ST_FACTR_MULT (1.0f)
#define BFI_DRIVE_MODE_ST_FACTR_DIV (1.0f)
#define BFI_DRIVE_MODE_ST_OFFSET (0.0f)
#define BFI_DIRECTION_REFERENCE_ST_FACTR_MULT (1.0f)
#define BFI_DIRECTION_REFERENCE_ST_FACTR_DIV (1.0f)
#define BFI_DIRECTION_REFERENCE_ST_OFFSET (0.0f)
#define BFI_TORQUE_MEASURED_FACTR_MULT (10.0f)
#define BFI_TORQUE_MEASURED_FACTR_DIV (0.1f)
#define BFI_TORQUE_MEASURED_OFFSET (0.0f)
#define BFI_SPEED_MEASURED_FACTR_MULT (1.0f)
#define BFI_SPEED_MEASURED_FACTR_DIV (1.0f)
#define BFI_SPEED_MEASURED_OFFSET (0.0f)

#define CAN_TX_BFI_DRIVE_LIMITS_CAN_ID (0x24u)
#define CAN_TX_BFI_DRIVE_LIMITS_IS_EXTENDED FALSE
#define CAN_TX_BFI_DRIVE_LIMITS_MSG_PERIOD (100u)
#define BFI_TORQUE_POS_LIM_FACTR_MULT (10.0f)
#define BFI_TORQUE_POS_LIM_FACTR_DIV (0.1f)
#define BFI_TORQUE_POS_LIM_OFFSET (0.0f)
#define BFI_TORQUE_NEG_LIM_FACTR_MULT (10.0f)
#define BFI_TORQUE_NEG_LIM_FACTR_DIV (0.1f)
#define BFI_TORQUE_NEG_LIM_OFFSET (0.0f)
#define BFI_MODUL_RATIO_FACTR_MULT (10.0f)
#define BFI_MODUL_RATIO_FACTR_DIV (0.1f)
#define BFI_MODUL_RATIO_OFFSET (0.0f)

#define CAN_TX_BFI_ERROR_FLAGS_CAN_ID (0x60u)
#define CAN_TX_BFI_ERROR_FLAGS_IS_EXTENDED FALSE
#define CAN_TX_BFI_ERROR_FLAGS_MSG_PERIOD (10u)
#define BFI_HARDWARE_ERR_FACTR_MULT (1.0f)
#define BFI_HARDWARE_ERR_FACTR_DIV (1.0f)
#define BFI_HARDWARE_ERR_OFFSET (0.0f)
#define BFI_SETUP_SERVICE_ERR_FACTR_MULT (1.0f)
#define BFI_SETUP_SERVICE_ERR_FACTR_DIV (1.0f)
#define BFI_SETUP_SERVICE_ERR_OFFSET (0.0f)
#define BFI_IGNITION_ERR_FACTR_MULT (1.0f)
#define BFI_IGNITION_ERR_FACTR_DIV (1.0f)
#define BFI_IGNITION_ERR_OFFSET (0.0f)
#define BFI_CAN_SEQUENCE_ERR_FACTR_MULT (1.0f)
#define BFI_CAN_SEQUENCE_ERR_FACTR_DIV (1.0f)
#define BFI_CAN_SEQUENCE_ERR_OFFSET (0.0f)
#define BFI_SYSTEM_OVERTEMP_ERR_FACTR_MULT (1.0f)
#define BFI_SYSTEM_OVERTEMP_ERR_FACTR_DIV (1.0f)
#define BFI_SYSTEM_OVERTEMP_ERR_OFFSET (0.0f)
#define BFI_COLDPLATE_OVERTEMP_ERR_FACTR_MULT (1.0f)
#define BFI_COLDPLATE_OVERTEMP_ERR_FACTR_DIV (1.0f)
#define BFI_COLDPLATE_OVERTEMP_ERR_OFFSET (0.0f)
#define BFI_CAPS_DISCHARGE_TIMEOUT_ERR_FACTR_MULT (1.0f)
#define BFI_CAPS_DISCHARGE_TIMEOUT_ERR_FACTR_DIV (1.0f)
#define BFI_CAPS_DISCHARGE_TIMEOUT_ERR_OFFSET (0.0f)
#define BFI_CAPS_CHARGE_TIMEOUT_ERR_FACTR_MULT (1.0f)
#define BFI_CAPS_CHARGE_TIMEOUT_ERR_FACTR_DIV (1.0f)
#define BFI_CAPS_CHARGE_TIMEOUT_ERR_OFFSET (0.0f)
#define BFI_CAPS_OVERTEMP_ERR_FACTR_MULT (1.0f)
#define BFI_CAPS_OVERTEMP_ERR_FACTR_DIV (1.0f)
#define BFI_CAPS_OVERTEMP_ERR_OFFSET (0.0f)
#define BFI_FIRMWARE_ERR_FACTR_MULT (1.0f)
#define BFI_FIRMWARE_ERR_FACTR_DIV (1.0f)
#define BFI_FIRMWARE_ERR_OFFSET (0.0f)
#define BFI_MRAM_ERR_FACTR_MULT (1.0f)
#define BFI_MRAM_ERR_FACTR_DIV (1.0f)
#define BFI_MRAM_ERR_OFFSET (0.0f)
#define BFI_RESOLVER_ERR_FACTR_MULT (1.0f)
#define BFI_RESOLVER_ERR_FACTR_DIV (1.0f)
#define BFI_RESOLVER_ERR_OFFSET (0.0f)
#define BFI_SBC_ERR_FACTR_MULT (1.0f)
#define BFI_SBC_ERR_FACTR_DIV (1.0f)
#define BFI_SBC_ERR_OFFSET (0.0f)
#define BFI_CAN_TIMEOUT_ERR_FACTR_MULT (1.0f)
#define BFI_CAN_TIMEOUT_ERR_FACTR_DIV (1.0f)
#define BFI_CAN_TIMEOUT_ERR_OFFSET (0.0f)
#define BFI_CAN_CRC_ERR_FACTR_MULT (1.0f)
#define BFI_CAN_CRC_ERR_FACTR_DIV (1.0f)
#define BFI_CAN_CRC_ERR_OFFSET (0.0f)
#define BFI_CAN_COUNTER_ERR_FACTR_MULT (1.0f)
#define BFI_CAN_COUNTER_ERR_FACTR_DIV (1.0f)
#define BFI_CAN_COUNTER_ERR_OFFSET (0.0f)
#define BFI_MODULE_OVERTEMP_ERR_FACTR_MULT (1.0f)
#define BFI_MODULE_OVERTEMP_ERR_FACTR_DIV (1.0f)
#define BFI_MODULE_OVERTEMP_ERR_OFFSET (0.0f)
#define BFI_MOTOR_OVERTEMP_ERR_FACTR_MULT (1.0f)
#define BFI_MOTOR_OVERTEMP_ERR_FACTR_DIV (1.0f)
#define BFI_MOTOR_OVERTEMP_ERR_OFFSET (0.0f)
#define BFI_BOARD_UNDERVOLTAGE_ERR_FACTR_MULT (1.0f)
#define BFI_BOARD_UNDERVOLTAGE_ERR_FACTR_DIV (1.0f)
#define BFI_BOARD_UNDERVOLTAGE_ERR_OFFSET (0.0f)
#define BFI_BOARD_OVERVOLTAGE_ERR_FACTR_MULT (1.0f)
#define BFI_BOARD_OVERVOLTAGE_ERR_FACTR_DIV (1.0f)
#define BFI_BOARD_OVERVOLTAGE_ERR_OFFSET (0.0f)
#define BFI_BOARD_OVERTEMP_ERR_FACTR_MULT (1.0f)
#define BFI_BOARD_OVERTEMP_ERR_FACTR_DIV (1.0f)
#define BFI_BOARD_OVERTEMP_ERR_OFFSET (0.0f)
#define BFI_BUS_UNDERVOLTAGE_ERR_FACTR_MULT (1.0f)
#define BFI_BUS_UNDERVOLTAGE_ERR_FACTR_DIV (1.0f)
#define BFI_BUS_UNDERVOLTAGE_ERR_OFFSET (0.0f)
#define BFI_BUS_OVERVOLTAGE_ERR_FACTR_MULT (1.0f)
#define BFI_BUS_OVERVOLTAGE_ERR_FACTR_DIV (1.0f)
#define BFI_BUS_OVERVOLTAGE_ERR_OFFSET (0.0f)
#define BFI_CURRENT_SENSOR_ERR_FACTR_MULT (1.0f)
#define BFI_CURRENT_SENSOR_ERR_FACTR_DIV (1.0f)
#define BFI_CURRENT_SENSOR_ERR_OFFSET (0.0f)
#define BFI_PHASE_OVERCURRENT_ERR_FACTR_MULT (1.0f)
#define BFI_PHASE_OVERCURRENT_ERR_FACTR_DIV (1.0f)
#define BFI_PHASE_OVERCURRENT_ERR_OFFSET (0.0f)
#define BFI_MODULE_SHORT_CIRCUT_ERR_FACTR_MULT (1.0f)
#define BFI_MODULE_SHORT_CIRCUT_ERR_FACTR_DIV (1.0f)
#define BFI_MODULE_SHORT_CIRCUT_ERR_OFFSET (0.0f)
#define BFI_OVERSPEED_ERR_FACTR_MULT (1.0f)
#define BFI_OVERSPEED_ERR_FACTR_DIV (1.0f)
#define BFI_OVERSPEED_ERR_OFFSET (0.0f)
#define BFI_DIRECTION_LOCKOUT_ERR_FACTR_MULT (1.0f)
#define BFI_DIRECTION_LOCKOUT_ERR_FACTR_DIV (1.0f)
#define BFI_DIRECTION_LOCKOUT_ERR_OFFSET (0.0f)
#define BFI_TORQUE_LOCKOUT_ERR_FACTR_MULT (1.0f)
#define BFI_TORQUE_LOCKOUT_ERR_FACTR_DIV (1.0f)
#define BFI_TORQUE_LOCKOUT_ERR_OFFSET (0.0f)

#define CAN_TX_BFI_TEMP_1_CAN_ID (0xA0u)
#define CAN_TX_BFI_TEMP_1_IS_EXTENDED FALSE
#define CAN_TX_BFI_TEMP_1_MSG_PERIOD (100u)
//#define BFI_TEMP_CAPS_FACTR_MULT (1.0f)
//#define BFI_TEMP_CAPS_FACTR_DIV (0.1f)
//#define BFI_TEMP_CAPS_OFFSET (-59.5f)
#define BFI_TEMP_CTRL_BOARD_FACTR_MULT (1.0f)
#define BFI_TEMP_CTRL_BOARD_FACTR_DIV (0.1f)
#define BFI_TEMP_CTRL_BOARD_OFFSET (-59.5f)
#define BFI_TEMP_CPU_FACTR_MULT (1.0f)
#define BFI_TEMP_CPU_FACTR_DIV (0.1f)
#define BFI_TEMP_CPU_OFFSET (-59.5f)
#define BFI_TEMP_SW_FACTR_MULT (1.0f)
#define BFI_TEMP_SW_FACTR_DIV (1.0f)
#define BFI_TEMP_SW_OFFSET (-59.5f)
#define BFI_TEMP_MOTOR_FACTR_MULT (1.0f)
#define BFI_TEMP_MOTOR_FACTR_DIV (1.0f)
#define BFI_TEMP_MOTOR_OFFSET (-59.5f)

#define CAN_TX_BFI_TEMP_2_CAN_ID (0xA4u)
#define CAN_TX_BFI_TEMP_2_IS_EXTENDED FALSE
#define CAN_TX_BFI_TEMP_2_MSG_PERIOD (100u)
//#define BFI_TEMP_MOTOR_3_FACTR_MULT (1.0f)
//#define BFI_TEMP_MOTOR_3_FACTR_DIV (0.1f)
//#define BFI_TEMP_MOTOR_3_OFFSET (-59.5f)
#define BFI_TEMP_MOTOR_2_FACTR_MULT (1.0f)
#define BFI_TEMP_MOTOR_2_FACTR_DIV (0.1f)
#define BFI_TEMP_MOTOR_2_OFFSET (-59.5f)
#define BFI_TEMP_MOTOR_1_FACTR_MULT (1.0f)
#define BFI_TEMP_MOTOR_1_FACTR_DIV (0.1f)
#define BFI_TEMP_MOTOR_1_OFFSET (-59.5f)

#define CAN_TX_BFI_TEMP_3_CAN_ID (0xA8u)
#define CAN_TX_BFI_TEMP_3_IS_EXTENDED FALSE
#define CAN_TX_BFI_TEMP_3_MSG_PERIOD (100u)

#define CAN_TX_BFI_DEBUG_VALUE_OUT_CAN_ID (0x16u)

#define CAN_TX_BFI_PI_OUT_OBSERVER_CAN_ID (0x22u)

//#define BFI_TEMP_AIR_FACTR_MULT (1.0f)
//#define BFI_TEMP_AIR_FACTR_DIV (0.1f)
//#define BFI_TEMP_AIR_OFFSET (-59.5f)
//#define BFI_TEMP_COLDPLATE_2_FACTR_MULT (1.0f)
//#define BFI_TEMP_COLDPLATE_2_FACTR_DIV (0.1f)
//#define BFI_TEMP_COLDPLATE_2_OFFSET (-59.5f)
//#define BFI_TEMP_COLDPLATE_1_FACTR_MULT (1.0f)
//#define BFI_TEMP_COLDPLATE_1_FACTR_DIV (0.1f)
//#define BFI_TEMP_COLDPLATE_1_OFFSET (-59.5f)


#define CAN_TX_BFI_UDS_RX_CAN_ID (0xE8u)
#define CAN_TX_BFI_UDS_RX_IS_EXTENDED FALSE
#define CAN_TX_BFI_UDS_RX_MSG_PERIOD (10u)
#define BFI_UDS_RX_FACTR_MULT (1.0f)
#define BFI_UDS_RX_FACTR_DIV (1.0f)
#define BFI_UDS_RX_OFFSET (0.0f)

#define CAN_TX_BFI_VERSION_INFO_CAN_ID (0x170u)
#define CAN_TX_BFI_VERSION_INFO_IS_EXTENDED FALSE
#define CAN_TX_BFI_VERSION_INFO_MSG_PERIOD (10u)
#define BFI_DBC_VERSION_FACTR_MULT (1.0f)
#define BFI_DBC_VERSION_FACTR_DIV (1.0f)
#define BFI_DBC_VERSION_OFFSET (0.0f)
#define BFI_VERSION_INFO_SERIAL_NUMBER_FACTR_MULT (1.0f)
#define BFI_VERSION_INFO_SERIAL_NUMBER_FACTR_DIV (1.0f)
#define BFI_VERSION_INFO_SERIAL_NUMBER_OFFSET (0.0f)
#define BFI_HW_VERSION_PATCH_FACTR_MULT (1.0f)
#define BFI_HW_VERSION_PATCH_FACTR_DIV (1.0f)
#define BFI_HW_VERSION_PATCH_OFFSET (0.0f)
#define BFI_HW_VERSION_MINOR_FACTR_MULT (1.0f)
#define BFI_HW_VERSION_MINOR_FACTR_DIV (1.0f)
#define BFI_HW_VERSION_MINOR_OFFSET (0.0f)
#define BFI_HW_VERSION_MAJOR_FACTR_MULT (1.0f)
#define BFI_HW_VERSION_MAJOR_FACTR_DIV (1.0f)
#define BFI_HW_VERSION_MAJOR_OFFSET (0.0f)
#define BFI_FW_VERSION_PATCH_FACTR_MULT (1.0f)
#define BFI_FW_VERSION_PATCH_FACTR_DIV (1.0f)
#define BFI_FW_VERSION_PATCH_OFFSET (0.0f)
#define BFI_FW_VERSION_MINOR_FACTR_MULT (1.0f)
#define BFI_FW_VERSION_MINOR_FACTR_DIV (1.0f)
#define BFI_FW_VERSION_MINOR_OFFSET (0.0f)
#define BFI_FW_VERSION_MAJOR_FACTR_MULT (1.0f)
#define BFI_FW_VERSION_MAJOR_FACTR_DIV (1.0f)
#define BFI_FW_VERSION_MAJOR_OFFSET (0.0f)
#define BFI_FW_VERSION_DEV_FACTR_MULT (1.0f)
#define BFI_FW_VERSION_DEV_FACTR_DIV (1.0f)
#define BFI_FW_VERSION_DEV_OFFSET (0.0f)
#define BFI_VERSION_INFO_MUX_FACTR_MULT (1.0f)
#define BFI_VERSION_INFO_MUX_FACTR_DIV (1.0f)
#define BFI_VERSION_INFO_MUX_OFFSET (0.0f)
#define BFI_BL_VERSION_PATCH_FACTR_MULT (1.0f)
#define BFI_BL_VERSION_PATCH_FACTR_DIV (1.0f)
#define BFI_BL_VERSION_PATCH_OFFSET (0.0f)
#define BFI_BL_VERSION_MINOR_FACTR_MULT (1.0f)
#define BFI_BL_VERSION_MINOR_FACTR_DIV (1.0f)
#define BFI_BL_VERSION_MINOR_OFFSET (0.0f)
#define BFI_BL_VERSION_MAJOR_FACTR_MULT (1.0f)
#define BFI_BL_VERSION_MAJOR_FACTR_DIV (1.0f)
#define BFI_BL_VERSION_MAJOR_OFFSET (0.0f)
#define BFI_BL_VERSION_DEV_FACTR_MULT (1.0f)
#define BFI_BL_VERSION_DEV_FACTR_DIV (1.0f)
#define BFI_BL_VERSION_DEV_OFFSET (0.0f)

#define CAN_TX_BFI_XCP_RX_CAN_ID (0xE4u)
#define CAN_TX_BFI_XCP_RX_IS_EXTENDED FALSE
#define CAN_TX_BFI_XCP_RX_MSG_PERIOD (10u)
#define BFI_XCP_RX_FACTR_MULT (1.0f)
#define BFI_XCP_RX_FACTR_DIV (1.0f)
#define BFI_XCP_RX_OFFSET (0.0f)

//! RX messages
#define CAN_RX_OFFCAR_BFI_BOOTLOAD_TX_CAN_ID (0xF0u)
#define CAN_RX_OFFCAR_BFI_BOOTLOAD_TX_IS_EXTENDED FALSE
#define CAN_RX_OFFCAR_BFI_BOOTLOAD_TX_MSG_PERIOD (10u)
#define OFFCAR_BFI_BOOLOAD_TX_FACTR_MULT (1.0f)
#define OFFCAR_BFI_BOOLOAD_TX_FACTR_DIV (1.0f)
#define OFFCAR_BFI_BOOLOAD_TX_OFFSET (0.0f)

#define CAN_RX_OFFCAR_BFI_UDS_TX_CAN_ID (0xECu)
#define CAN_RX_OFFCAR_BFI_UDS_TX_IS_EXTENDED FALSE
#define CAN_RX_OFFCAR_BFI_UDS_TX_MSG_PERIOD (10u)
#define OFFCAR_BFI_UDS_TX_FACTR_MULT (1.0f)
#define OFFCAR_BFI_UDS_TX_FACTR_DIV (1.0f)
#define OFFCAR_BFI_UDS_TX_OFFSET (0.0f)

#define CAN_RX_OFFCAR_BFI_XCP_TX_CAN_ID (0xE0u)
#define CAN_RX_OFFCAR_BFI_XCP_TX_IS_EXTENDED FALSE
#define CAN_RX_OFFCAR_BFI_XCP_TX_MSG_PERIOD (10u)
#define OFFCAR_BFI_XCP_TX_FACTR_MULT (1.0f)
#define OFFCAR_BFI_XCP_TX_FACTR_DIV (1.0f)
#define OFFCAR_BFI_XCP_TX_OFFSET (0.0f)

#define CAN_RX_PCU_BFI_DRIVE_COMMAND_CAN_ID (0x10u)
#define CAN_RX_PCU_BFI_DRIVE_COMMAND_IS_EXTENDED FALSE
#define CAN_RX_PCU_BFI_DRIVE_COMMAND_MSG_PERIOD (10u)
#define PCU_BFI_ENABLE_INVERTER_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_ENABLE_INVERTER_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_ENABLE_INVERTER_REQ_OFFSET (0.0f)
#define PCU_BFI_CMD_IQ_FACTR_MULT (1.0f)
#define PCU_BFI_CMD_IQ_FACTR_DIV (1.0f)
#define PCU_BFI_CMD_IQ_OFFSET (0.0f)
#define PCU_BFI_CMD_ID_FACTR_MULT (1.0f)
#define PCU_BFI_CMD_ID_FACTR_DIV (1.0f)
#define PCU_BFI_CMD_ID_OFFSET (0.0f)
#define PCU_BFI_DISCHARGE_INVERTER_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_DISCHARGE_INVERTER_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_DISCHARGE_INVERTER_REQ_OFFSET (0.0f)
#define PCU_BFI_CMD_TORQUE_FACTR_MULT (10.0f)
#define PCU_BFI_CMD_TORQUE_FACTR_DIV (0.1f)
#define PCU_BFI_CMD_TORQUE_OFFSET (0.0f)
#define PCU_BFI_CMD_SPEED_FACTR_MULT (1.0f)
#define PCU_BFI_CMD_SPEED_FACTR_DIV (1.0f)
#define PCU_BFI_CMD_SPEED_OFFSET (0.0f)
#define PCU_BFI_CMD_DRIVE_MODE_MUX_FACTR_MULT (1.0f)
#define PCU_BFI_CMD_DRIVE_MODE_MUX_FACTR_DIV (1.0f)
#define PCU_BFI_CMD_DRIVE_MODE_MUX_OFFSET (0.0f)
#define PCU_BFI_CMD_DIRECTION_REFERENCE_FACTR_MULT (1.0f)
#define PCU_BFI_CMD_DIRECTION_REFERENCE_FACTR_DIV (1.0f)
#define PCU_BFI_CMD_DIRECTION_REFERENCE_OFFSET (0.0f)

#define CAN_RX_PCU_BFI_ERROR_FLAGS_CLEAR_CAN_ID (0x14u)
#define CAN_RX_PCU_BFI_ERROR_FLAGS_CLEAR_IS_EXTENDED FALSE
#define CAN_RX_PCU_BFI_ERROR_FLAGS_CLEAR_MSG_PERIOD (10u)
#define PCU_BFI_HARDWARE_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_HARDWARE_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_HARDWARE_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_SETUP_SERVICE_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_SETUP_SERVICE_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_SETUP_SERVICE_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_IGNITION_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_IGNITION_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_IGNITION_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_CAN_SEQUENCE_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_CAN_SEQUENCE_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_CAN_SEQUENCE_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_SYSTEM_OVERTEMP_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_SYSTEM_OVERTEMP_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_SYSTEM_OVERTEMP_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_COLDPL_OVERTEMP_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_COLDPL_OVERTEMP_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_COLDPL_OVERTEMP_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_CAPS_DISCH_TO_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_CAPS_DISCH_TO_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_CAPS_DISCH_TO_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_CAPS_CH_TO_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_CAPS_CH_TO_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_CAPS_CH_TO_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_CAPS_OVERTEMP_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_CAPS_OVERTEMP_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_CAPS_OVERTEMP_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_FIRMWARE_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_FIRMWARE_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_FIRMWARE_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_MRAM_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_MRAM_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_MRAM_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_RESOLVER_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_RESOLVER_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_RESOLVER_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_SBC_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_SBC_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_SBC_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_CAN_TIMEOUT_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_CAN_TIMEOUT_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_CAN_TIMEOUT_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_CAN_CRC_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_CAN_CRC_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_CAN_CRC_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_CAN_COUNTER_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_CAN_COUNTER_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_CAN_COUNTER_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_MDL_OVERTEMP_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_MDL_OVERTEMP_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_MDL_OVERTEMP_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_MOTOR_OVERTEMP_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_MOTOR_OVERTEMP_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_MOTOR_OVERTEMP_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_BOARD_UNDERVOLT_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_BOARD_UNDERVOLT_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_BOARD_UNDERVOLT_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_BOARD_OVERVOLT_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_BOARD_OVERVOLT_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_BOARD_OVERVOLT_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_BOARD_OVERTEMP_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_BOARD_OVERTEMP_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_BOARD_OVERTEMP_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_BUS_UNDERVOLT_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_BUS_UNDERVOLT_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_BUS_UNDERVOLT_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_BUS_OVERVOLT_CLEAR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_BUS_OVERVOLT_CLEAR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_BUS_OVERVOLT_CLEAR_REQ_OFFSET (0.0f)
#define PCU_BFI_CURRENT_SENSOR_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_CURRENT_SENSOR_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_CURRENT_SENSOR_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_PH_OVERCURRENT_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_PH_OVERCURRENT_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_PH_OVERCURRENT_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_MDL_SHORT_CIRCUT_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_MDL_SHORT_CIRCUT_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_MDL_SHORT_CIRCUT_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_OVERSPEED_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_OVERSPEED_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_OVERSPEED_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_DIR_LOCKOUT_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_DIR_LOCKOUT_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_DIR_LOCKOUT_CLR_REQ_OFFSET (0.0f)
#define PCU_BFI_TORQUE_LOCKOUT_CLR_REQ_FACTR_MULT (1.0f)
#define PCU_BFI_TORQUE_LOCKOUT_CLR_REQ_FACTR_DIV (1.0f)
#define PCU_BFI_TORQUE_LOCKOUT_CLR_REQ_OFFSET (0.0f)

#define CAN_RX_PCU_BFI_DEBUG_VALUE_CAN_ID (0x15u)

#define CAN_RX_PCU_BFI_CURRENT_KPKI_CAN_ID (0x23u)

#define CAN_RX_PCU_BFI_OVER_CURRENT_VOLTAGE_CAN_ID (0x27u)

#define CAN_RX_PCU_BFI_OVER_TEMPERATURE_CAN_ID (0x25u)

#define CAN_RX_PCU_BFI_MOTOR_PARAMETERS_CAN_ID (0x26u)


#endif /* USER_MOTORCONTROL_MODULE_MDL_CAN_H_ */
