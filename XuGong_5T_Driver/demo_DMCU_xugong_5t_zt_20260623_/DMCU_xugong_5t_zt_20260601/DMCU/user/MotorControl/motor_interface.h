/*
 * motor_interface.h
 *
 *  Created on: 20250804
 *      Author: vboxuser
 */

#ifndef USER_MOTORCONTROL_MOTOR_INTERFACE_H_
#define USER_MOTORCONTROL_MOTOR_INTERFACE_H_

#include "mdl_hw_timer_task.h"
#include "mdl_sw_timer_task.h"



extern void FOC_startHandler(void);
extern void FOC_measurementHandler(void);
extern void FOC_mainHandler(void);


#endif /* USER_MOTORCONTROL_MOTOR_INTERFACE_H_ */
