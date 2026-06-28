#include "timerDelay.h"
#include "boardinterface.h"

#pragma CODE_SECTION(ExtDep_TimerCounter_Get, ".TI.ramfunc");
//微妙级的延时
uint32 ExtDep_TimerCounter_Get(void)
{
	//return Gpt_GetTimeElapsed(GptConf_GptChannelConfiguration_GptChannelConfiguration_STM2_CH0);//TODO GptConf_GptChannelConfiguration_GptChannelConfiguration_PIT_Delay
//	return STM_GET_COUNTER(GPT_STM_BASE_ADDR[STM_MODULE_INDEX(STM_0_CH_0)]);
    return (getTimerCounter());
}

#pragma CODE_SECTION(TimeDealy_STM_checkTimeout, ".TI.ramfunc");
//注意是递减计数
//检查设定的超时时间
boolean TimeDealy_STM_checkTimeout(uint32 startVal, uint32 timeout, ERR_E *outErr)
{
	uint32 currentVal;
	uint32 diff = 0;
	boolean   returnVal = FALSE;
	ERR_E	 errLocal;

	currentVal = ExtDep_TimerCounter_Get();
	if (outErr != NULL_PTR)
	{
		if (currentVal <= startVal)
		{
		    diff = startVal - currentVal;
//			if ((0xFFFFFFFFUL - (startVal - currentVal)) >= timeout)
//			{
//				returnVal = TRUE;
//				errLocal = ERR_TIMEOUT;
//			}
//			else
//			{
//				returnVal = FALSE;
//			}
		}
		else
		{
		    diff = 0xFFFFFFFFUL - currentVal + startVal;
//			if ((currentVal - startVal) >= timeout)
//			{
//				returnVal = TRUE;
//				errLocal = ERR_TIMEOUT;
//			}
//			else
//			{
//				returnVal = FALSE;
//			}
		}

		if (diff >= timeout)
        {
            returnVal = TRUE;
            errLocal = ERR_TIMEOUT;
        }
        else
        {
            returnVal = FALSE;
        }
	}
	else
	{
		;
	}

	if (outErr != NULL_PTR)
	{
		*outErr = errLocal;
	}
	return returnVal;
}

//延时接口，单位位us,ms
void StdIf_Delay(
	uint16 inTimeoutMillisec,
	uint16 inTimeoutMicrosec)
{
#if 0
	volatile uint32 Delay_Cnt = us * 12.44;
	while (Delay_Cnt--) {}
#endif
	/* 1MHZ Timer
	 * MAX 0xFFFFFFFF/1 us*/
	uint32 startTime = ExtDep_TimerCounter_Get();//volatile
	uint32 realTime;
	uint32 deltaTime;

	do
	{
		realTime = ExtDep_TimerCounter_Get();
		deltaTime =												\
			(realTime <= startTime) ? (startTime - realTime) :	\
			(0xFFFFFFFFUL - realTime + startTime);
	} while (deltaTime < ((inTimeoutMillisec*1000)+ inTimeoutMicrosec));
}

// //¼ì²éÉè¶¨µÄ³¬Ê±Ê±¼ä
// boolean TimeDealy_PIT_checkTimeout(uint32 startVal, uint32 timeout, ERR_E *outErr)
// {
// 	uint32 currentVal;
// 	boolean   returnVal = FALSE;
// 	ERR_E	 errLocal;
// 	uint64 timeTemp=0;
// 	uint64 timeOutTemp=0;

// 	timeOutTemp = (uint64)timeout*100;
// 	currentVal = ExtDep_TimerCounter_Get();
// 	if (outErr != NULL_PTR)
// 	{
// 		if (currentVal < startVal)
// 		{
// 			// if ((0xFFFFFFFFUL - (startVal - currentVal)) >= timeout)
// 			// {
// 			// 	returnVal = TRUE;
// 			// 	errLocal = ERR_TIMEOUT;
// 			// }
// 			// else
// 			// {
// 			// 	returnVal = FALSE;
// 			// }
// 			timeTemp = startVal-currentVal;
// 			if (timeTemp >= timeOutTemp)
// 			{
// 				returnVal = TRUE;
// 				errLocal = ERR_TIMEOUT;
// 			}
// 			else
// 			{
// 				returnVal = FALSE;
// 			}
// 		}
// 		else
// 		{
// 			// if ((currentVal - startVal) >= timeout)
// 			// {
// 			// 	returnVal = TRUE;
// 			// 	errLocal = ERR_TIMEOUT;
// 			// }
// 			// else
// 			// {
// 			// 	returnVal = FALSE;
// 			// }
// 			timeTemp = 0xFFFFFFFFUL - currentVal + startVal;
// 			if (timeTemp >= timeOutTemp)
// 			{
// 				returnVal = TRUE;
// 				errLocal = ERR_TIMEOUT;
// 			}
// 			else
// 			{
// 				returnVal = FALSE;
// 			}
// 		}
// 	}
// 	else
// 	{
// 		;
// 	}

// 	if (outErr != NULL_PTR)
// 	{
// 		*outErr = errLocal;
// 	}
// 	return returnVal;
// }

// //ÑÓÊ±½Ó¿Ú£¬µ¥Î»Î»us,ms
// void StdIf_Delay(
// 	uint16 inTimeoutMillisec,
// 	uint16 inTimeoutMicrosec)
// {
// #if 0
// 	volatile uint32 Delay_Cnt = us * 12.44;
// 	while (Delay_Cnt--) {}
// #endif
// 	/* 1MHZ Timer
// 	 * MAX 0xFFFFFFFF/1 us*/
// 	volatile uint32 startTime = ExtDep_TimerCounter_Get();
// 	volatile uint32 realTime;
// 	volatile uint32 deltaTime;
// 	uint64 timeOutTemp = 0;
// 	uint64 timeTemp0=0;
// 	uint64 timeTemp1=0;

// 	timeOutTemp=((uint64)inTimeoutMillisec*1000+inTimeoutMicrosec)*100;

// 	do
// 	{
// 		realTime = ExtDep_TimerCounter_Get();
// 		timeTemp0 = 0xFFFFFFFFUL-realTime+startTime;
// 		timeTemp1 = startTime - realTime;
// 		deltaTime =
// 			(realTime >= startTime) ? timeTemp0 :
// 			timeTemp1;
// 	} while (deltaTime < timeOutTemp);
// }







