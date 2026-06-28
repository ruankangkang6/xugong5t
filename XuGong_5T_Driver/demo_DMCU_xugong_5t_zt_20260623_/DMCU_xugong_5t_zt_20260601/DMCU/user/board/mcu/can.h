/*
 * can.h
 *
 *  Created on: 20250717
 *      Author: panovation
 */

#ifndef USER_BOARDINIT_CAN_H_
#define USER_BOARDINIT_CAN_H_

#include "Data_Types.h"

#define CAN_BRR 500

extern Uint16 CAN_isInitialised;

extern void ConfigCan(void);
extern void CAN_CanaSendMessage(const Uint32 can_id,uint8 *pbuf,Uint16 len);
extern void CAN_CanbSendMessage(const Uint32 can_id,uint8 *pbuf,Uint16 len);
#endif /* USER_BOARDINIT_CAN_H_ */
