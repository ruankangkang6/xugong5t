/*
 * drive_motor_ctrl.h
 *
 *  Created on: 2020年5月22日
 *      Author: admin
 */

#ifndef APP_MODULES_DRIVE_MOTORCTRL_H_
#define APP_MODULES_DRIVE_MOTORCTRL_H_

#include "Data_Types.h"
/*根据转矩和转速计算Id和Iq的指令*/
typedef struct CalIdIq_handle_STRUCT
{
    sint16 SpeedIn ;        //电机转速输入
    sint16 TorqueIn ;       //接收系统输入扭矩
    sint16 IdObj ;          //Id目标值
    sint16 IdOut ;          //输出Id
    sint16 IqOut ;          //输出iq
    sint16 dcVoltageIn;     //母线电压

} CalIdIq_handle_S;

typedef struct MotorTrqExeInOut_STRUCT
{
    uint8 drvMode_m;        //驱动模式
    uint8 dirRef_m;         //参考方向
    sint16 speedRef_m;      //参考转速
    sint16 torqueRef_m;     //参考扭矩
    sint16 IdRefOut_m;      //输出参考Id
    sint16 IqRefOut_m;      //输出参考iq
} MotorTrqExeInOut_S;

void driveMotorInit(void);
float32 Get_MtrTrq_Lmt(void);
void CalIdIq(float32 TorqueIn, float32 SpeedIn, sint16 dcVoltageIn, boolean directionIn);
sint16 Get_IdOut(void);
sint16 Get_IqOut(void);
void Cal_AngleOffset(uint16 speed);
uint16 Get_Angle_OffsetOut(void);
sint16 Get_TorqueOut(void);
void Set_RealTrq(sint16 torque);
void MotorTrqExecute(void);

#endif /* APP_MODULES_DRIVE_MOTORCTRL_H_ */
