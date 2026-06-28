#ifndef TIMER_DELAY_H
#define TIMER_DELAY_H

#include "Data_Types.h"
//#include "Gpt.h"
//#include "Gpt_Cfg.h"
#include "ctrl_errors.h"
//#include "Gpt_Stm_LLD.h"
//#include "Reg_eSys_STM.h"

uint32 ExtDep_TimerCounter_Get(void);
boolean TimeDealy_STM_checkTimeout(uint32 startVal, uint32 timeout, ERR_E *outErr);
void StdIf_Delay(
	uint16 inTimeoutMillisec,
	uint16 inTimeoutMicrosec);
#endif
