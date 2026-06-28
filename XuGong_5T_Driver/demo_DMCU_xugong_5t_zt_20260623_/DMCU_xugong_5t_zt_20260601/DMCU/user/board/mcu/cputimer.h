/*
 * cputimer.h
 *
 *  Created on: 2025Äê6ÔÂ5ÈÕ
 *      Author: zuoan
 */

#ifndef USER_BOARDINIT_CPUTIMER_H_
#define USER_BOARDINIT_CPUTIMER_H_

#include "DSP28x_Project.h"


extern Uint16 TIMER_isInitialised;

extern void ConfigTimer(void);
extern Uint16 checkTimeOut(Uint32 start,Uint32 timeout);
extern Uint32 getTimerCounter(void);



#endif /* USER_BOARDINIT_CPUTIMER_H_ */
