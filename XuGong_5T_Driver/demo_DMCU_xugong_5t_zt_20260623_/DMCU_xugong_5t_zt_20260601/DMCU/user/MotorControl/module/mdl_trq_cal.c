/*
 * mdl_trq_cal.c
 *
 *  Created on: 20250805
 *      Author: vboxuser
 */

#include "mdl_trq_cal.h"
#include "drive_motor_ctrl.h"
#include "dynamic_weaken.h"
#include "mdl_antishock.h"
#include "foc.h"

//1ms hw timer task
#pragma CODE_SECTION(mdl_trq_cal, ".TI.ramfunc");
void mdl_trq_cal(void)
{
    static uint8 Dynamic_weaken_Cnt = 0u;
    float32 Trq_Cmd = 0.0f;
    // MotorTrqExeInOut_S mototTrqExeTemp = { 0 };
    /*PROTECTED REGION ID(UserVariables :MCU_TrqCal_1ms_Core2_func) ENABLED START */
    /* Start of user variable defintions - Do not remove this comment  */
    /* End of user variable defintions - Do not remove this comment  */
    /*PROTECTED REGION END */
//    Std_ReturnType retValue = RTE_E_OK;
    /*  -------------------------------------- Data Read -----------------------------------------  */
    // Rte_Read_RPort_CMD_dirRef_uint8(&CMD_dirRef_RP);
    // Rte_Read_RPort_CMD_speedRef_sint16(&CMD_speedRef_RP);
    // Rte_Read_RPort_CMD_torqueRef_sint16(&CMD_torqueRef_RP);
    // Rte_Read_RPort_CMD_drvMode_uint8(&CMD_drvMode_RP);

    // mototTrqExeTemp.dirRef_m    = CMD_dirRef_RP;
    // mototTrqExeTemp.speedRef_m  = CMD_speedRef_RP;
    // mototTrqExeTemp.torqueRef_m = CMD_torqueRef_RP;
    // mototTrqExeTemp.drvMode_m   = CMD_drvMode_RP;
    if (Dynamic_weaken_Cnt >= 5u)
    {
        Dynamic_Weaken_Handle();
        Dynamic_weaken_Cnt = 0u;
    }
    else
    {
        Dynamic_weaken_Cnt ++;
    }
    
//    Trq_Cmd = FOC_getAdaptTorqueCmd();

    #if ANTI_SHOCK == TRUE
    MDL_ANTI_SHOCK_HANDLE(Trq_Cmd);
    #endif 

    MotorTrqExecute();//调用电流查表函数

}

