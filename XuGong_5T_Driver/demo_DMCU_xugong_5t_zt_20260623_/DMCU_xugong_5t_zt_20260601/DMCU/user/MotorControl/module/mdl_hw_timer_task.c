/*
 * mdl_hw_timer_task.c
 *
 *  Created on: 20250804
 *      Author: vboxuser
 */


#include "mdl_hw_timer_task.h"
#include "mdl_ism.h"
#include "mdl_temp.h"
#include "mdl_errorCtrl.h"
#include "mdl_trq_cal.h"
#include "mdl_motor_lock.h"

static uint16 taskIndex = 0;
System_Temp TempSum;

void MDL_hw_timer_task(void)
{ 
    taskIndex++;
    if (taskIndex >= HW_TIMER_TASK_NUM)
    {
        taskIndex = 0;
    }
//    GpioDataRegs.GPATOGGLE.bit.GPIO18 = 1;
    switch (taskIndex)
    {
    case 0:
//        GpioDataRegs.GPASET.bit.GPIO18 = 1;
        MDL_ISM_handler();
//        GpioDataRegs.GPACLEAR.bit.GPIO18 = 1;
        break;

    case 1:
//        GpioDataRegs.GPASET.bit.GPIO18 = 1;
        MDL_TEMP_handler();
//        GpioDataRegs.GPACLEAR.bit.GPIO18 = 1;
        break;

    case 2:       
//        GpioDataRegs.GPASET.bit.GPIO18 = 1;
        MDL_ERRCTRL_errHandle();

//        TempSum.Motor_Temp = valueOut[MDL_TEMP_sensor_MOTOR_Max];
//        TempSum.IGBT_Temp = valueOut[MDL_TEMP_sensor_IGBT_Max];
//        MDL_MotorLock_HANDLE(&TempSum);
//        GpioDataRegs.GPACLEAR.bit.GPIO18 = 1;
        break;
    
    case 3:
//        GpioDataRegs.GPASET.bit.GPIO18 = 1;
        mdl_trq_cal();
//        GpioDataRegs.GPACLEAR.bit.GPIO18 = 1;
        break;

    default:
        break;
    }
}
