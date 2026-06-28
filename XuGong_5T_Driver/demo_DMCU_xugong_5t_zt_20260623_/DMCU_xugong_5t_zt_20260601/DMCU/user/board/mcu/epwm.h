/*
 * epwm.h
 *
 *  Created on: 2025Äê6ÔÂ4ÈÕ
 *      Author: zuoan
 */

#ifndef USER_BOARDINIT_EPWM_H_
#define USER_BOARDINIT_EPWM_H_

#include "DSP28x_Project.h"

#define EPWM_INPUT_CLK 150000000

#define EPWM123_FREQ 10

#if (EPWM123_FREQ == 12)
    #define EPWM123_PRD    6250   //12kHz
#elif (EPWM123_FREQ == 10)
    #define EPWM123_PRD    7500   //10kHz
#elif (EPWM123_FREQ == 8)
    #define EPWM123_PRD    9375   //8kHz
#elif EPWM123_FREQ == 6
    #define EPWM123_PRD    12500   //6kHz
#endif

#define EPWM6_PRD (60000 - 1)   //2.5kHz

#define EPWM123_DBD    375     //2.5us

#define EPWM4_PRD_FAN 10000

#define EPWM6_CMPA (3750)//25us


extern Uint16 EPWM_isInitialised;

extern void ConfigEpwm(void);



#endif /* USER_BOARDINIT_EPWM_H_ */
