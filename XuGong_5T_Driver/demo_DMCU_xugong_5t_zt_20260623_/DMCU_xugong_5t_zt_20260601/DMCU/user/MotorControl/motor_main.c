/*************************************************************************************************************      
 * @file     motor_main.c																					 *
 * @author   																							 *
 * @brief    motor_main source file																			 *
 *************************************************************************************************************
*																											 *
**************************************************************************************************************/

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "motor_main.h"
#include "string.h"
#include "cfg_motor.h"
#include "ctrl_errors.h"
#include "utils.h"
//#include "SchM_motorCtrl.h"
//#include "rba_DiagLib_MemUtils.h"
// MODULES
#include "mdl_temp.h"
#include "mdl_ism.h"
#include "mdl_curr_mon.h"
#include "mdl_applicationDevErr.h"
#include "mdl_errorCtrl.h"
#include "mdl_temp.h" 
#include "mdl_caps_charge_monitor.h"

//FOC
#include "foc.h"
#include "drive_motor_ctrl.h"



/*************************************************************************************************************
 *                                  PRIVATE DEFINES                                                          *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES                                                       *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE VARIABLES                                                        *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION                                              *
 *************************************************************************************************************/
MOTOR_DebugInOut_S  Motor_DebugInOut;
Vehicle_InOut_S     Vehicle_InOut;
/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION                                            *
 *************************************************************************************************************/
static void Motor_initModules(ERR_E *err);
static void Motor_initControl(ERR_E *err);

/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DEFINITION                                              *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief Function used to initialise main application.
 *************************************************************************************************************
 * @param  [in, out]       *err - pointer to ERR_E structure
 * @param  [out]           void
 * @return No return value.
 *************************************************************************************************************
 * @exception ERR_FAIL - initialisation failed
 *************************************************************************************************************
 * @authors
 * @date    2019-05-13
 *************************************************************************************************************/
void Motor_Main_init(void)
{
    ERR_E                errInit = ERR_OK;

    /* ???????¨¬?? */
//	SchM_disableIRQs();

    Motor_InOutPut_DebugValue_Init();
    
    if(errInit == ERR_OK)
    {
        /* modules初始化 */
		Motor_initModules(&errInit);
    }

    if(errInit == ERR_OK)
    {
        /* 初始化FOC. */
		Motor_initControl(&errInit);
    }

	if (errInit != ERR_OK)
	{
		MDL_appDevErrIn(AppErr_Motor_Main, errInit);
	}

    /* ?????¨¬??. */
//	SchM_enableIRQs();

    return;
}

/*********************************************************************************************************//**
 * @brief Function used to initialise all BFI application modules.
 *************************************************************************************************************
 * @param  [in, out]       *handle - pointer to BFI handle structure
 * @param  [out]           *err    - pointer to error handling parameter
 * @return No return value.
 *************************************************************************************************************
 * @exception ERR_FAIL - initialisation failed
 *************************************************************************************************************
 * @author
 * @date
 *************************************************************************************************************/
static void Motor_initModules(ERR_E *err)
{
    ERR_E                          errLocal;
	MOTOR_MAIN_InitFailures_U failedInits = { .R = 0u };

    /* 温度、低压滤波 */
    MDL_TEMP_init(&CFG_mdlTemp, &errLocal);
    if(errLocal != ERR_OK)
    {
        failedInits.B.tempSenors = TRUE;
    }

    /* 逆变器状态机初始化 */
    MDL_ISM_init(&errLocal);
    if(errLocal != ERR_OK)
    {
        failedInits.B.ism = TRUE;
    }


    MDL_ForkliftCtrl_FaultWarnInit();
    MDL_ForkliftCtrl_Init();

    if(err != NULL_PTR)
    {
        *err = errLocal;
    }
    return;
}

/*********************************************************************************************************//**
 * @brief Function used to initialise motor control modules.
 *************************************************************************************************************
 * @param  [out]           *err - pointer to error handling parameter
 * @return No return value.
 *************************************************************************************************************
 * @exception ERR_FAIL - initialisation failed
 *************************************************************************************************************
 * @author
 * @date   2019-07-23
 *************************************************************************************************************/
static void Motor_initControl(ERR_E *err)
{
    ERR_E errFoc;
    ERR_E errLocal;

    /* FOC初始化 */
    FOC_init(&errFoc);

    if(errFoc != ERR_OK)
    {
        errLocal = ERR_FAIL;
    }
    else
    {
        errLocal = ERR_OK;
    }

    if(err != NULL_PTR)
    {
        *err = errLocal;
    }
    return;
}



/*********************************************************************************************************//**
 * @brief Function used to output motor control variable and parameter.
 *************************************************************************************************************
 * @param  [out]           *err - pointer to error handling parameter
 * @return No return value.
 *************************************************************************************************************
 * @exception 
 *************************************************************************************************************
 * @author
 * @date   2019-07-23
 *************************************************************************************************************/
void Motor_vehicleOutPut(void)
{
    FOC_feedback_S *focFedBack_temp;
    CURR_VT_MON_LOG *currMon_temp;
    MtrTemp_Switch* MtrTemp_State;
    ERR_E tempErrLocal;
    MDL_CAR_MOTOR_MODE_E carMode = MDL_CAR_MOTOR_MODE_NO_OPERATION;
    MDL_CAR_MOTOR_PowerSt_E motorSt = MDL_CAR_MOTOR_shutDown;
    float32 torqMax;
    static uint8 lifeCnt_0x35A = 0;
    static uint8 lifeCnt_0x35A_timeCnt = 10;                //1´ú±í10ms
    static uint8 lifeCnt_0x35B = 0;
    static uint8 lifeCnt_0x35B_timeCnt = 1;                 //1´ú±í10ms
    static uint8 lifeCnt_0x35C = 0;
    static uint8 lifeCnt_0x35C_timeCnt = 10;                //1´ú±í10ms
    static boolean startFlag = FALSE;
    boolean dirCmd_ref = 0;
    MDL_CAPS_MON_dischargeStatus_E capsDischarged = MDL_CAPS_MON_dischargeStatus_noOperation;

    focFedBack_temp = FOC_getFeedbackPointer();
    currMon_temp = MDL_CURR_outPutValue();
    MtrTemp_State = MDL_MtrTempSwitch_Feedback();
    torqMax = Get_MtrTrq_Lmt();
//    dirCmd_ref = MDL_CAR_MotorDir_Reverse;
    capsDischarged = MDL_ISM_getDischargeSt();

    //35A???
    if(lifeCnt_0x35A_timeCnt == 0)
    {
        lifeCnt_0x35A_timeCnt = 10;
        lifeCnt_0x35A++;
    }
    else
    {
        lifeCnt_0x35A_timeCnt--;
    }

    if(lifeCnt_0x35A > 15)
    {
        lifeCnt_0x35A = 0;
    }
    else
    {;}
    //35B???
    if(lifeCnt_0x35B_timeCnt == 0)
    {
        lifeCnt_0x35B_timeCnt = 1;
        lifeCnt_0x35B++;
    }
    else
    {
        lifeCnt_0x35B_timeCnt--;
    }

    if(lifeCnt_0x35B > 15)
    {
        lifeCnt_0x35B = 0;
    }
    else
    {;}
    //35C???
    if(lifeCnt_0x35C_timeCnt == 0)
    {
        lifeCnt_0x35C_timeCnt = 10;
        lifeCnt_0x35C++;
    }
    else
    {
        lifeCnt_0x35C_timeCnt--;
    }

    if(lifeCnt_0x35C > 15)
    {
        lifeCnt_0x35C = 0;
    }
    else
    {;}
    //?????????????
    switch(focFedBack_temp->mode)
    {
        case FOC_driveMode_DISABLED:
            carMode = MDL_CAR_MOTOR_MODE_NO_OPERATION;
            break;
        case FOC_driveMode_TORQUE:
            carMode = MDL_CAR_MOTOR_MODE_TORQUE_MODE;             
            break;
        case FOC_driveMode_SPEED:
            carMode = MDL_CAR_MOTOR_MODE_SPEED_MODE;    
            break;
        default:
            carMode = MDL_CAR_MOTOR_MODE_NO_OPERATION;        
            break;
    }

    if(Vehicle_InOut.VehicleIn.VCU_KeyPosition_0x315 == MDL_CAR_MOTOR_KeyPosition_START)
    {
        startFlag = TRUE;
    }
    else
    {;}
    
    //???????????????????????????
    if(focFedBack_temp->enabled == FALSE)
    {
        motorSt = MDL_CAR_MOTOR_shutDown;
    }
    else
    {
        motorSt = MDL_CAR_MOTOR_shutDown;
        if(startFlag == TRUE)
        {
            motorSt = MDL_CAR_MOTOR_readySt;
            if(focFedBack_temp->mode == FOC_driveMode_TORQUE)
            {
                if(focFedBack_temp->torqueRef >= 0.0f)
                {
                    motorSt = MDL_CAR_MOTOR_powerConsumptionSt;
                }
                else
                {
                    motorSt = MDL_CAR_MOTOR_powerGenerationSt;
                }
            }
        }
    }

    Vehicle_InOut.VehicleOut.MCU_DCMainWireVolt_0x35A = focFedBack_temp->slowvDc;
    Vehicle_InOut.VehicleOut.MCU_DCMainWireCurr_0x35A = -((focFedBack_temp->torqueRef *        \
        focFedBack_temp->speedToVCURpm)*0.10471)/focFedBack_temp->slowvDc;                      //¸ù¾ÝÅ¤¾ØºÍ×ªËÙÖ¸ÁîÀ´´ÖÂÔ¹ÀËãÄ¸ÏßµçÁ÷
    Vehicle_InOut.VehicleOut.MCU_IntegCtrFltNum_0x35A = 0;
    Vehicle_InOut.VehicleOut.MCU_FltCode_0x35A = 0;  
    Vehicle_InOut.VehicleOut.MCU_FltLevl_0x35A = 0; 
    Vehicle_InOut.VehicleOut.MCU_Life_0x35A = lifeCnt_0x35A;

    Vehicle_InOut.VehicleOut.MCU_MotorTorMax_0x35B = torqMax;
    Vehicle_InOut.VehicleOut.MCU_ActMotorSpd_0x35B = (dirCmd_ref == 0)?(sint16) focFedBack_temp->speedToVCURpm:-(sint16) focFedBack_temp->speedToVCURpm;       //´ËÊ±Îª¸ºÏò
    Vehicle_InOut.VehicleOut.MCU_ActMotorTq_0x35B = focFedBack_temp->torqueRef;

    switch(capsDischarged)
    {
        case MDL_CAPS_MON_dischargeStatus_noOperation:
            Vehicle_InOut.VehicleOut.MCU_ActiveDischrgSts_0x35B = MDL_CAR_MOTOR_dischargeNoWork;    
            break;
        case MDL_CAPS_MON_dischargeStatus_monitoring:
            Vehicle_InOut.VehicleOut.MCU_ActiveDischrgSts_0x35B = MDL_CAR_MOTOR_dischargeOngoing;    
            break;
        case MDL_CAPS_MON_dischargeStatus_failure:
            Vehicle_InOut.VehicleOut.MCU_ActiveDischrgSts_0x35B = MDL_CAR_MOTOR_dischargeFailure;    
            break;
        case MDL_CAPS_MON_dischargeStatus_success:
            Vehicle_InOut.VehicleOut.MCU_ActiveDischrgSts_0x35B = MDL_CAR_MOTOR_dischargeSuccess;    
            break;
        default:
            Vehicle_InOut.VehicleOut.MCU_ActiveDischrgSts_0x35B = MDL_CAR_MOTOR_dischargeNoWork;
            break;
    }

    Vehicle_InOut.VehicleOut.MCU_MotorWorkMod_0x35B = carMode;
    Vehicle_InOut.VehicleOut.MCU_LVSts_0x35B = TRUE;
    Vehicle_InOut.VehicleOut.MCU_EnSts_0x35B = focFedBack_temp->enabled;
    Vehicle_InOut.VehicleOut.MCU_MotorTempExtreOver_0x35B = MDL_ERRCTRL_getErrCollection(MDL_ERRCTRL_MotorOverTemperature);
    Vehicle_InOut.VehicleOut.MCU_MCUTempExtreOver_0x35B = MDL_ERRCTRL_getErrCollection(MDL_ERRCTRL_InvOverTemperature);
    Vehicle_InOut.VehicleOut.MCM_Slope_Sts_0x35B = FALSE;
    Vehicle_InOut.VehicleOut.MCU_Life_0x35B = lifeCnt_0x35B;

    Vehicle_InOut.VehicleOut.numMtr_0x35C = 1;
    Vehicle_InOut.VehicleOut.numMtrSrl_0x35C = 1;
    Vehicle_InOut.VehicleOut.stMtr_0x35C = motorSt;
    Vehicle_InOut.VehicleOut.MCU_MotorTemp_0x35C = MtrTemp_State->MtrTemp_Out;
    Vehicle_InOut.VehicleOut.MCU_CtllerTemp_0x35C = MDL_TEMP_getTemp(MDL_TEMP_sensor_IGBT_A,&tempErrLocal);
    Vehicle_InOut.VehicleOut.MCU_Life_0x35C = lifeCnt_0x35C;

}

/*********************************************************************************************************//**
 * @brief Function used to init motor control output and input variable and parameter.
 *************************************************************************************************************
 * @param  [out]           void
 * @return No return value.
 *************************************************************************************************************
 * @exception 
 *************************************************************************************************************
 * @author
 * @date   2019-07-23
 *************************************************************************************************************/
void Motor_InOutPut_DebugValue_Init(void)
{
    //???
    memset(&Motor_DebugInOut, 0, sizeof(MOTOR_DebugInOut_S));
    memset(&Vehicle_InOut, 0, sizeof(Vehicle_InOut_S));

    //???????????????
    Vehicle_InOut.VehicleIn.VCU_GearSts_0x314 = MDL_CAR_MOTOR_NETURAL_MODE;  //????P?
}
/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
