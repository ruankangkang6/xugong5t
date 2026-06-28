#ifndef __DEF_H__
#define __DEF_H__

#ifndef NULL
#define NULL  0
#endif
#ifndef FALSE
#define FALSE 0
#endif
#ifndef TRUE
#define TRUE  1
#endif
#define AUTO_RUN 2
#define TURN_ON	 1
#define TURN_OFF 0

#include "Data_Types.h"

typedef void (*pFUN)(void);	
#define MOTOR_TYPE_DRIVE	(0u)
#define MOTOR_TYPE_LIFT		(1u)

#define USER_MOTOR_TYPE		MOTOR_TYPE_DRIVE
//=============================================================================
#define ECU_ADDRESS         (USER_MOTOR_TYPE)    //0:driver 1:pump
#define SoftType            (2u)    //2:release 5:test

#define PLATFORM_CODE       (1u)
#define VERSION_TYPE        (3u)  //map to A2 Document No.
#define PUBLISH_VER         ((SoftType*10)+ECU_ADDRESS+1)
#define DEBUG_VER           (1u)    //debug version

/********************************************************** */
// 软件用途
// 51 临时测试软件
// 52 零位标定软件（跑空载电机、标定角度延时）
// 53 角度延时验证软件
// 54 电流 map 标定软件
// 55 电感老化软件
// 56 扭矩验证软件
// 57 出货软件
/************************************************************* */
#define SOFTWARE_PURPOSE (57u)  // 具体值根据实际需求设定

#define MOTOR1 (21u)
#define MOTOR2 (22u)
#define MOTOR_NUM (MOTOR1)


#endif
