#ifndef __DID_H__
#define __DID_H__
#include "def.h"

extern uint8 DID_ReadMotorParameter(uint16 did,uint8 *pdat);
extern uint8 DID_WriteMotorParameter(uint16 did,uint8 *pdat);
#endif
