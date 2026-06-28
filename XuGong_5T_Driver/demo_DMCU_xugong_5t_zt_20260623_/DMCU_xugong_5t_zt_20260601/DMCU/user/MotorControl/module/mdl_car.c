/*****************************************************************************************************//**
 * @file     mdl_car.c
 * @author
 * @brief    mdl_car source file
 ********************************************************************************************************/

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "mdl_car.h"
#include "utils.h"
#include "math.h"
#include "nvm.h"
#include "foc.h"
#include "drive_motor_ctrl.h"
/*************************************************************************************************************
 *                                  PRIVATE DEFINES                                                          *
 *************************************************************************************************************/

extern int vcuFlag[6];

/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES                                                       *
 *************************************************************************************************************/



/*************************************************************************************************************
 *                                  PRIVATE VARIABLES                                                        *
 *************************************************************************************************************/


/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION                                              *
 *************************************************************************************************************/
boolean MDL_CAR_MotorDir_Reverse = TRUE;

ForkliftCtrl_S mdl_ForkliftCtrl;
uint8 allErrorFaultCode[MOTOR_CTRL_ERROR_FAULT_SUM] = {0};
uint8 allErrorFaultLevel[MOTOR_CTRL_ERROR_FAULT_SUM] = {0};
uint8 allErrorWarnCode[MOTOR_CTRL_ERROR_WARN_SUM] = {0};
uint8 allErrorWarnLevel[MOTOR_CTRL_ERROR_WARN_SUM] = {0};

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION                                            *
 *************************************************************************************************************/
/* 内部辅助函数声明 */
static void ForkliftCtrl_HandleNormalRun(CTRL_pi_S* p,ForkliftCtrl_S *ctrl);
static void ForkliftCtrl_HandleHoldSlope(ForkliftCtrl_S *ctrl);
static void ForkliftCtrl_HandleSlideCtrl(ForkliftCtrl_S *ctrl);
static void ForkliftCtrl_HandleMotorLocked(CTRL_pi_S* p,ForkliftCtrl_S *ctrl);
static void ForkliftCtrl_HandleOverload(ForkliftCtrl_S *ctrl);
static uint8 ForkliftCtrl_CheckStall_OverLoadCondition(ForkliftCtrl_S *ctrl);
static uint8 ForkliftCtrl_CheckSlopeHoldCondition(ForkliftCtrl_S *ctrl);
static uint8 ForkliftCtrl_CheckSlideExitCondition(ForkliftCtrl_S *ctrl);
static void ForkliftCtrl_ProcessStallProtection(CTRL_pi_S* p,ForkliftCtrl_S *ctrl);
static uint8 ForkliftCtrl_CheckStallSlideExitCondition(ForkliftCtrl_S *ctrl);
static uint8 ForkliftCtrl_CheckOverLoadSlideExitCondition(ForkliftCtrl_S *ctrl);
static void ForkliftCtrl_RunSpeedPI(CTRL_pi_S* p,ForkliftCtrl_S *ctrl);
static void torqueLimitManage(CTRL_pi_S* p,ForkliftCtrl_S *ctrl);
static void speedCmdProfile(ForkliftCtrl_S *ctrl);

/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DEFINITION                                              *
 *************************************************************************************************************/

void MDL_ForkliftCtrl_FaultWarnInit(void)
{
    uint8 i;

    for (i=0;i<MOTOR_CTRL_ERROR_FAULT_SUM;i++)
    {
        allErrorFaultCode[i] = 0;
        allErrorFaultLevel[i] = 0;
    }

    for (i=0;i<MOTOR_CTRL_ERROR_WARN_SUM;i++)
    {
        allErrorWarnCode[i] = 0;
        allErrorWarnLevel[i] = 0;
    }
}







/**
 * @brief 初始化叉车控制系统
 */
void MDL_ForkliftCtrl_Init(void)
{
    /* 初始化状态 */
    mdl_ForkliftCtrl.currentState = STATE_NORMAL_RUN;

    /* 初始化速度TD微分器参数 */
    mdl_ForkliftCtrl.speedCmdTD.r = 50.0f;
    mdl_ForkliftCtrl.speedCmdTD.h = 0.001f;
    mdl_ForkliftCtrl.speedCmdTD.v1 = 0.0f;
    mdl_ForkliftCtrl.speedCmdTD.v2 = 0.0f;


    /* 初始化输入信号 */
    mdl_ForkliftCtrl.gear = 0;
    mdl_ForkliftCtrl.speedCommandFromVCU = 0;
    mdl_ForkliftCtrl.speedCommandFromVCUZ = 0;
    mdl_ForkliftCtrl.speedCommandStepOut = 0;
    mdl_ForkliftCtrl.speedCommandAfterStep = 0;
    mdl_ForkliftCtrl.speedCommandProfileGeneration = 0.0f;
    mdl_ForkliftCtrl.speedCommandRef = 0.0f;

    mdl_ForkliftCtrl.speedFeedback = 0.0f;
    mdl_ForkliftCtrl.footBrakeSignal = 0;
    mdl_ForkliftCtrl.handBrakeSignal = 0;

    /* 转速指令step */
    mdl_ForkliftCtrl.speedStep = 40;//25

    /* 扭矩上下限 */
    mdl_ForkliftCtrl.trqMin = 0.0f;
    mdl_ForkliftCtrl.trqMax = 0.0f;

    /* 初始化输出 */
    mdl_ForkliftCtrl.rpmPIRunFlag = 1;
    mdl_ForkliftCtrl.rpmPIResetErr1Flag = 0;
    mdl_ForkliftCtrl.torqueOut = 0.0f;

    /* 切换档位 */
    mdl_ForkliftCtrl.gearZ = 0;
    mdl_ForkliftCtrl.gearChangeFlag = 0;
    mdl_ForkliftCtrl.gearChangeIntervalThreshold = 2000;        /* 档位切换间隔时间阈值 (ms) */
    mdl_ForkliftCtrl.gearChangeTimeCount = 0;

    /* 初始化坡道控制参数 */
    mdl_ForkliftCtrl.slopeHoldTime = (sint16)(ptMotPara->slopeHoldTime) * 1000;      /* 4000ms */
    mdl_ForkliftCtrl.slopeHoldTorque = ptMotPara->slopeHoldTrq;      /* 20Nm */
    mdl_ForkliftCtrl.slopeExitTime = (sint16)(ptMotPara->slopeExitTime) * 1000;         /* 2s */
    mdl_ForkliftCtrl.slopeExitTorque = ptMotPara->slopeExitTrq;      /* 10Nm */

    /* 初始化堵转检测参数 */
    mdl_ForkliftCtrl.stall_OverLoad_SpeedThreshold1 = 150.0f;         /* 100rpm */
    mdl_ForkliftCtrl.stall_OverLoad_SpeedThreshold2 = 250.0f;         /* 100rpm */
    mdl_ForkliftCtrl.stall_OverLoad_SpeedThreshold3 = 350.0f;         /* 100rpm */
    mdl_ForkliftCtrl.stall_OverLoad_EnterTorqueThreshold = 0.8*CFG_MOTOR_T_MAX;        /* 180Nm */
    mdl_ForkliftCtrl.stall_OverLoad_ExitTorqueThreshold = 0.5*CFG_MOTOR_T_MAX;        /* 30Nm */
    mdl_ForkliftCtrl.stallDetectTimeThreshold = 3000;       /* 500ms */
    mdl_ForkliftCtrl.stallFlatZeroTorqueTimeThreshold = 6000;       /* 6000ms */
    mdl_ForkliftCtrl.stallTorqueSave = 0.0;

    mdl_ForkliftCtrl.stallTorqueWeakenTimeThreshold = 2000;
    mdl_ForkliftCtrl.stallTorqueWeakenCheckSpeed = 400;
    mdl_ForkliftCtrl.stallTorqueWeakenValue1 = 0.05;  //0.15
    mdl_ForkliftCtrl.stallTorqueWeakenValue2 = 0.5;
    mdl_ForkliftCtrl.stallSlopeExitTimerCount = 0;              /* 退出堵转溜坡计时器 (ms) */
    mdl_ForkliftCtrl.stallSlideDirection = 0;                /* 溜坡方向标志 (1:正向, -1:反向, 0:无) */
    mdl_ForkliftCtrl.stallSlideExitFlag = 0;               /* 退出溜坡标志 (1:满足退出条件, 0:不满足) */
    mdl_ForkliftCtrl.stallSlideControlSpeed = 300;       /* 堵转溜坡控制速度 (rpm) */

    /* 初始化堵转处理状态 */
    mdl_ForkliftCtrl.stallStage = STALL_STAGE_CHECK;         /* 初始为检查阶段 */
    mdl_ForkliftCtrl.stallTimerCount = 0;                    /* 初始计时器为0 */

    /* 初始化超载检测参数 */
    mdl_ForkliftCtrl.overloadStage = OVERLOAD_STAGE_CHECK;
    mdl_ForkliftCtrl.overloadSpeedCmdThreshold = 500.0f;     /* 500rpm */
    mdl_ForkliftCtrl.overloadSpeedDiffThreshold = 350.0f;    /* 200rpm */
    //mdl_ForkliftCtrl.overloadTorqueThreshold = 0.7*CFG_MOTOR_T_MAX;
    mdl_ForkliftCtrl.overloadDetectTime = 4000;          /* 5s */
    mdl_ForkliftCtrl.overloadSlopeHoldTime = 2000;       /* 3000ms */
    mdl_ForkliftCtrl.overloadSlideDirection = 0;                /* 溜坡方向标志 (1:正向, -1:反向, 0:无) */
    mdl_ForkliftCtrl.overloadSlideExitFlag = 0;
    mdl_ForkliftCtrl.overloadSlopeExitTimerCount = 0;
    mdl_ForkliftCtrl.overloadTimeCount = 0;              /* 初始计时器为0 */
    mdl_ForkliftCtrl.overloadFlag = 0;                   /* 初始无超载 */

    /* 初始化驻坡状态变量 */
    mdl_ForkliftCtrl.slopeHoldTimerCount = 0;
    mdl_ForkliftCtrl.slopeExitTimerCount = 0;
    mdl_ForkliftCtrl.slideDirection = 0;
    mdl_ForkliftCtrl.slideExitFlag = 0;

    /* 初始化自动溜坡参数 */
    mdl_ForkliftCtrl.slideControlSpeed = 150.0f;    /* 150rpm */

    /* 初始化手刹状态 */
    mdl_ForkliftCtrl.handBrakeStage = HAND_BRAKE_IDLE;
    mdl_ForkliftCtrl.handBrakeTorqueSave = 0.0f;
}

/**
 * @brief 更新输入信号
 */
void ForkliftCtrl_UpdateInputs(ForkliftCtrl_S *ctrl, ForkliftCtrlIn_S *input)
{
    /* 更新输入信号，确保在合理范围内 */
    ctrl->speedCommandFromVCU = input->speedCmdFromVCU;
    ctrl->speedFeedback = input->speedFb; /* 速度可正可负，表示正转和反转 */

    /* 确保刹车信号为0或1 */
    ctrl->footBrakeSignal = input->footBreakSignal;
    ctrl->handBrakeSignal = input->handBrakeSignal;
    ctrl->SpdNegFlag = input->SpdNegFlag;
    ctrl->gear = input->gear;
}

/**
 * @brief 速度指令TD微分器规划
 */
void ForkliftCtrl_SpeedCmdTD(ForkliftCtrl_S *ctrl)
{ 
//    float32 fh = -ctrl->speedCmdTD.r * ctrl->speedCmdTD.r * (ctrl->speedCmdTD.v1 - ctrl->speedCommandAfterStep) - 2 * ctrl->speedCmdTD.r * ctrl->speedCmdTD.v2;
//
//    ctrl->speedCmdTD.v1 += ctrl->speedCmdTD.v2 * ctrl->speedCmdTD.h;
//    ctrl->speedCmdTD.v2 += fh * ctrl->speedCmdTD.h;
//
//    ctrl->speedCommandProfileGeneration = ctrl->speedCmdTD.v1;

    //调试
    ctrl->speedCommandProfileGeneration = ctrl->speedCommandAfterStep;
//   ctrl->speedCommandProfileGeneration += 0.0035 * (ctrl->speedCommandAfterStep - ctrl->speedCommandProfileGeneration);//0.005
}
/**
 * @brief 执行控制周期（1ms调用一次）
 */
void ForkliftCtrl_ControlCycle(CTRL_pi_S* p, ForkliftCtrl_S *ctrl,ForkliftCtrlIn_S *input)
{ 
    /* 更新输入信号 */
    ForkliftCtrl_UpdateInputs(ctrl, input);

    /* 速度指令规划 */
    speedCmdProfile(ctrl);

    /* 扭矩管理 */
    torqueLimitManage(p, ctrl);

    float step =  CFG_TORQUE_STEP_PER_MILSECOND/10.0f ;

    /* 拉手刹，最终要输出0扭矩 */
    /* 手刹最高优先级 - 状态机处理 */
    switch (ctrl->handBrakeStage)
    {
        case HAND_BRAKE_IDLE:
            if (ctrl->handBrakeSignal)
            {
                /* 检测到手刹拉起，进入减速阶段 */
                ctrl->handBrakeStage = HAND_BRAKE_SPEED_DEC;
            }
            /* 手刹断开时，保持IDLE状态 */
            break;
            
        case HAND_BRAKE_SPEED_DEC:           
            if (ctrl->handBrakeSignal)
            {
                if (fabs(ctrl->speedFeedback) <= 5.0f)
                {
                    /* 速度<5rpm，保存扭矩，进入保持阶段 */
//                    ctrl->handBrakeTorqueSave = ctrl->torqueOut;
                    ctrl->rpmPIRunFlag = 0;
                    ctrl->handBrakeStage = HAND_BRAKE_TORQUE_DEC;
                }
                else
                {
                    /* 速度>=5rpm时，判断扭矩是否是电动扭矩（同向）再衰减 */
                    if (((ctrl->torqueOut > 0.0f) && (ctrl->speedFeedback > 0.0f)) ||
                            ((ctrl->torqueOut < 0.0f) && (ctrl->speedFeedback < 0.0f)))
                    {
                        /* 扭矩和速度同向（电动扭矩），按0.95系数衰减 */
                        p->u1 = p->u1 * 0.95f;
                    }
                }
            }
            else
            {
                /* 减速过程中手刹断开，回到空闲状态 */
                ctrl->handBrakeStage = HAND_BRAKE_IDLE;
            }
            break;
            
        case HAND_BRAKE_TORQUE_DEC:
            /* 清除PI控制器误差状态 */
            p->u1 = 0.0f;
            p->e1 = 0.0f;



//            if (ctrl->handBrakeSignal)
//            {
                /* 将扭矩用斜坡函数平滑到0 */
//                ctrl->torqueOut = MDL_ISM_ramp_float(0, ctrl->torqueOut, CFG_TORQUE_STEP_PER_MILSECOND,ctrl->trqMin, ctrl->trqMax);
            ctrl->torqueOut = MDL_ISM_ramp_float(0, ctrl->torqueOut, step,ctrl->trqMin, ctrl->trqMax);
                if (fabs(ctrl->torqueOut) < 0.5f)
                {
                    ctrl->handBrakeStage = HAND_BRAKE_DONE;
                }
//            }
//            else
//            {
//                /* 扭矩降为0过程中手刹断开，调用斜坡函数恢复扭矩到保存值 */
//                ctrl->torqueOut = MDL_ISM_ramp_float(ctrl->handBrakeTorqueSave, ctrl->torqueOut, CFG_TORQUE_STEP_PER_MILSECOND,ctrl->trqMin, ctrl->trqMax);
//
//                if (fabs(ctrl->torqueOut - ctrl->handBrakeTorqueSave) < 0.5f)
//                {
//                    p->u1 = ctrl->torqueOut;
//                    ctrl->rpmPIRunFlag = 1;
//                    ctrl->handBrakeStage = HAND_BRAKE_IDLE;
//                }
//            }
            break;
            
        case HAND_BRAKE_DONE:
            /* 清除PI控制器误差状态 */
            p->u1 = 0.0f;
            p->e1 = 0.0f;
            
            if (ctrl->handBrakeSignal)
            {
                /* 保持扭矩输出为0 */
                ctrl->torqueOut = 0.0f;
            }
            else
            {
                /* 完成后手刹断开，调用斜坡函数恢复扭矩到保存值 */
//                ctrl->torqueOut = MDL_ISM_ramp_float(ctrl->handBrakeTorqueSave, ctrl->torqueOut, CFG_TORQUE_STEP_PER_MILSECOND,ctrl->trqMin, ctrl->trqMax);

//                if (fabs(ctrl->torqueOut - ctrl->handBrakeTorqueSave) < 0.5f)
//                {
//                    p->u1 = ctrl->torqueOut;
                    ctrl->rpmPIRunFlag = 1;
                    ctrl->handBrakeStage = HAND_BRAKE_IDLE;
//                }
            }
            break;
    }
    
    
    // 手刹断开时，根据当前状态执行相应的处理
    if (ctrl->handBrakeSignal == 0)
    {      
        /* 根据当前状态执行相应的处理 */
        switch (ctrl->currentState)
        {
            case STATE_NORMAL_RUN:
                ForkliftCtrl_HandleNormalRun(p,ctrl);
                break;
                
            case STATE_HOLD_SLOPE:
                ForkliftCtrl_HandleHoldSlope(ctrl);
                break;
                
            case STATE_SLIDE_CTRL:
                ForkliftCtrl_HandleSlideCtrl(ctrl);
                break;
                
            case STATE_MOTOR_LOCKED:
                ForkliftCtrl_HandleMotorLocked(p,ctrl);
                break;
                
            case STATE_OVERLOAD:
                ForkliftCtrl_HandleOverload(ctrl);
                break;
        }

        if (ctrl->rpmPIRunFlag)
        {
            if (ctrl->footBrakeSignal)
            {
                if (((ctrl->torqueOut > 0.0f) && (ctrl->speedFeedback > 1.0f)) ||
                        ((ctrl->torqueOut < 0.0f) && (ctrl->speedFeedback < -1.0f)))
                {
                    /* 扭矩和速度同向（电动扭矩），按0.95系数衰减 */
                    p->u1 = p->u1 * 0.95f;
                }
            }
            // 速度环PI控制器运行
            ForkliftCtrl_RunSpeedPI(p,ctrl);
        }
        else
        {
            /* 清除PI控制器误差状态 */
            p->u1 = 0.0f;
            p->e1 = 0.0f;
            ctrl->speedCommandRef = 0;
        }
    }

    /////////////////////////////
//    vcuFlag[0] = p->e0;
    vcuFlag[0] = ctrl->stallStage;
    vcuFlag[3] = ctrl->speedCommandRef*0.01;
    vcuFlag[2] = ctrl->currentState;
    vcuFlag[4] = ctrl->stallSlideDirection;
}

#define KF      (0.4f)

#define LEAN_GEAR_TRQ   (0.2)

static void ForkliftCtrl_RunSpeedPI(CTRL_pi_S* p,ForkliftCtrl_S *ctrl)
{

    static float speedFeedbackZ = 0.0f;


    /* 速度环控制 */
    p->e0 = ctrl->speedCommandRef - ctrl->speedFeedback;


    if (ctrl->rpmPIResetErr1Flag == 1)
    {
        p->e1 = 0;
        ctrl->rpmPIResetErr1Flag = 0;
    }


    static float LEAN_GEAR_TRQ_COF = 1.0f;

    float trqabs = fabsf(p->u0);

//    if(trqabs < 3)
//    {
//        LEAN_GEAR_TRQ_COF = 0.1f;
//    }
//    else
//    {
//        LEAN_GEAR_TRQ_COF = 1.0f;
//    }



    float32 deltaOut = LEAN_GEAR_TRQ_COF * ((p->A * KF * (p->e0 - p->e1)) - ((1 - KF) *  p->A * (ctrl->speedFeedback - speedFeedbackZ)) + (p->B * p->e0));

    speedFeedbackZ = ctrl->speedFeedback;



//
//    if(trqabs < 3)
//    {
//        if (deltaOut > LEAN_GEAR_TRQ)
//            deltaOut = LEAN_GEAR_TRQ;
//        if (deltaOut < -LEAN_GEAR_TRQ)
//            deltaOut = -LEAN_GEAR_TRQ;
//    }
//    else
    {
        if (deltaOut > CFG_TORQUE_STEP_PER_MILSECOND)
            deltaOut = CFG_TORQUE_STEP_PER_MILSECOND;
        if (deltaOut < -CFG_TORQUE_STEP_PER_MILSECOND)
            deltaOut = -CFG_TORQUE_STEP_PER_MILSECOND;
    }




    p->u0 = deltaOut + p->u1;

//    p->u0 = p->A * (p->e0 - p->e1) + (p->B * p->e0) + p->u1;

    //限幅（增量PI）
    if(p->u0 >= p->UHI)
    {
        p->u0 = p->UHI;
    }
    else if(p->u0 <= p->ULO)
    {
        p->u0 = p->ULO;
    }
    else
    {
        ;
    }

    //上次误差传递
    p->e1   = p->e0;

    //上次输出传递
    p->u1   = p->u0;

    ctrl->torqueOut = p->u0;

}
/**
 * @brief 普通运行状态处理
 */
static void ForkliftCtrl_HandleNormalRun(CTRL_pi_S* p,ForkliftCtrl_S *ctrl)
{
    uint8 flag = 0;

    /* 检查是否进入堵转/超载状态 */
    flag = ForkliftCtrl_CheckStall_OverLoadCondition(ctrl);
    vcuFlag[1] = flag;
    if (flag == STALL)
    {
//        ctrl->stallTorqueSave = ctrl->torqueOut;
        /* 衰减一点扭矩，看看车速反应，判断是平地还是坡道堵转 */
        ctrl->stallStage = STALL_STAGE_TRQ_WEAKEN;

        ctrl->stallTimerCount = 0;

        ctrl->rpmPIRunFlag = 0;

        if (ctrl->torqueOut > 0.0f)
        {
            ctrl->stallSlideDirection = -1;
        }
        else
        {
            ctrl->stallSlideDirection = 1;
        }

        ctrl->currentState = STATE_MOTOR_LOCKED;
        return;
    }
    else
    {
//        /* 再次回答堵转检测阶段时，通过PI扭矩再慢慢升起 */
//        ctrl->stallReduceFactor = 1.0f;
//        ctrl->stallTorqueSave = 0;

        ctrl->stallSlideDirection = 0;
        ctrl->stallSlideExitFlag = 0;
        ctrl->stallSlopeExitTimerCount = 0;

        if (flag == OVERLOAD)
        {
            /* 超载标志设置为1 */
            ctrl->overloadFlag = 1;
            //从当前转速平滑过度到溜坡速度
            ctrl->speedCommandRef = ctrl->speedFeedback;
            ctrl->rpmPIResetErr1Flag = 1;
            ctrl->currentState = STATE_OVERLOAD;
            ctrl->overloadStage = OVERLOAD_STAGE_HOLD_SLOPE; /* 进入驻坡保持阶段 */
            return;
        }
        else
        {
            ctrl->overloadSlideDirection = 0;
            ctrl->overloadSlideExitFlag = 0;
            ctrl->overloadSlopeExitTimerCount = 0;
        }
    }



    /* 检查是否进入驻坡状态 */
    if (ForkliftCtrl_CheckSlopeHoldCondition(ctrl))
    {
        ctrl->currentState = STATE_HOLD_SLOPE;
        return;
    }
    else
    {
        ctrl->slopeHoldTimerCount = 0;
        ctrl->slideDirection = 0;
    }
}

/**
 * @brief 驻坡状态处理
 */
static void ForkliftCtrl_HandleHoldSlope(ForkliftCtrl_S *ctrl)
{
    /* 检查驻坡条件是否成立 */
    if (ForkliftCtrl_CheckSlopeHoldCondition(ctrl))
    {
        /* 驻坡条件成立，开始计时 */
        ctrl->slopeHoldTimerCount += 1;  /* 1ms周期 */
        
        /* 超过时间阈值时，根据输出的扭矩正负号，给出溜坡方向标志 */
        if (ctrl->slopeHoldTimerCount >= ctrl->slopeHoldTime)
        {
            if (ctrl->torqueOut > 0.0f)
            {
                ctrl->slideDirection = -1;  
            }
            else 
            {
                ctrl->slideDirection = 1; 
            }
            
            /* 进入自动溜坡状态 */
            ctrl->currentState = STATE_SLIDE_CTRL;
            ctrl->slopeHoldTimerCount = 0;
        }
    }
    else
    {
        /* 驻坡条件不成立，重置计时器和方向标志，返回普通模式 */
        ctrl->slopeHoldTimerCount = 0;
        ctrl->slideDirection = 0;
        ctrl->currentState = STATE_NORMAL_RUN;
    }
}

/**
 * @brief 自动溜坡状态处理
 */
static void ForkliftCtrl_HandleSlideCtrl(ForkliftCtrl_S *ctrl)
{
    float32 rampRate = (float32)(ctrl->speedStep) / 10.0f;
    float32 spdlowerLimit = (float32)(ctrl->speedMin) / 10.0f;
    float32 spdupperLimit = (float32)(ctrl->speedMax) / 10.0f;

    /* 退出溜坡前速度指令斜坡到指定值 */
    if (ctrl->slideExitFlag == 0)
    {
        /* 根据溜坡方向设置速度指令 */
        float32 slideSpd = ctrl->slideControlSpeed * ctrl->slideDirection;

        /* 使用斜坡函数将速度指令从0逐渐增加到溜坡设定速度 */
        ctrl->speedCommandRef = MDL_ISM_ramp_float(slideSpd, ctrl->speedCommandRef, rampRate,spdlowerLimit, spdupperLimit);
    }

    /* 检查是否需要退出溜坡 */
    ForkliftCtrl_CheckSlideExitCondition(ctrl);
}

/**
 * @brief 堵转状态处理
 */
static void ForkliftCtrl_HandleMotorLocked(CTRL_pi_S* p,ForkliftCtrl_S *ctrl)
{
    /* 处理堵转保护流程 */
    ForkliftCtrl_ProcessStallProtection(p,ctrl);
}

/**
 * @brief 超载故障处理
 */
static void ForkliftCtrl_HandleOverload(ForkliftCtrl_S *ctrl)
{
    float32 rampRate = (float32)(ctrl->speedStep) / 80.0f;
    float32 spdlowerLimit = (float32)(ctrl->speedMin) / 10.0f;
    float32 spdupperLimit = (float32)(ctrl->speedMax) / 10.0f;


    switch (ctrl->overloadStage)
    {
        case OVERLOAD_STAGE_HOLD_SLOPE:
            /* 第一阶段：减速到0 */
            {
                /* 设置速度指令为0 */
                ctrl->speedCommandRef = MDL_ISM_ramp_float(0, ctrl->speedCommandRef, rampRate,spdlowerLimit, spdupperLimit);
                               
                /* 检查速度是否已经接近0 */
                if (fabs(ctrl->speedFeedback) < 5.0f)
                {
                    // 增加速度反馈到0的时间计数
                    ctrl->overloadTimeCount += 1;
                    if (ctrl->overloadTimeCount >= ctrl->overloadSlopeHoldTime)
                    {
                        if (ctrl->torqueOut > 0.0f)
                        {
                            ctrl->overloadSlideDirection = -1;
                        }
                        else
                        {
                            ctrl->overloadSlideDirection = 1;
                        }

                        ctrl->overloadTimeCount = 0;
                        ctrl->overloadStage = OVERLOAD_STAGE_SLIDE;
//                        /* 速度反馈到0，进入自动溜坡阶段 */
//                        ctrl->currentState = STATE_SLIDE_CTRL;
                    }
                }
            }
            break;
            
        case OVERLOAD_STAGE_SLIDE:
            /* 退出溜坡前速度指令斜坡到指定值 */
            if (ctrl->overloadSlideExitFlag == 0)
            {
                /* 根据溜坡方向设置速度指令 借用堵转溜坡速度设置 */
                float32 slideSpd = ctrl->stallSlideControlSpeed * ctrl->overloadSlideDirection;

                /* 使用斜坡函数从当前转速平滑过度到溜坡速度逐渐过渡到溜坡设定速度 */
                ctrl->speedCommandRef = MDL_ISM_ramp_float(slideSpd, ctrl->speedCommandRef, rampRate,spdlowerLimit, spdupperLimit);
            }

            ForkliftCtrl_CheckOverLoadSlideExitCondition(ctrl);
            break;
    }
}

/**
 * @brief 检查堵转/超载条件
 * @return  0:堵转/超载都不满足
 *          1：堵转
 *          2：超载
 */
static uint8 ForkliftCtrl_CheckStall_OverLoadCondition(ForkliftCtrl_S *ctrl)
{
//    if (fabs(ctrl->torqueOut) > 480)
//        ctrl->stallDetectTimeThreshold = 500;
//    else if (fabs(ctrl->torqueOut) > 460)
//        ctrl->stallDetectTimeThreshold = 1000;
//    else if (fabs(ctrl->torqueOut) > 440)
//        ctrl->stallDetectTimeThreshold = 3000;
//    else if (fabs(ctrl->torqueOut) > 420)
//        ctrl->stallDetectTimeThreshold = 2000;
//    else
        ctrl->stallDetectTimeThreshold = 3000;


    if (fabs(ctrl->speedFeedback) < ctrl->stall_OverLoad_SpeedThreshold1)
    {
        ctrl->overloadTimeCount = 0; //超载计数清零
    }

    /* 判断堵转 */
    /* 速度低于阈值 且 扭矩高于阈值 且 踩油门 */
    if (fabs(ctrl->speedFeedback) < ctrl->stall_OverLoad_SpeedThreshold2)
    {
        if ((fabs(ctrl->torqueOut) > ctrl->stall_OverLoad_EnterTorqueThreshold)/* &&
                (fabs(ctrl->speedCommandFromVCU) > 1.0f)*/)
        {
            /* 堵转条件成立，累计检测时间 */
            ctrl->stallTimerCount += 1;

            /* 检查是否满足持续时间要求 */
            if (ctrl->stallTimerCount >= ctrl->stallDetectTimeThreshold)
            {
                ctrl->stallTimerCount = 0;
                ctrl->overloadTimeCount = 0; //超载计数清零
                return STALL;
            }
        }
        else
        {
            if (fabs(ctrl->torqueOut) < ctrl->stall_OverLoad_ExitTorqueThreshold)
            {
                ctrl->stallTimerCount = 0;
            }
        }
    }

    if (fabs(ctrl->speedFeedback) > ctrl->stall_OverLoad_SpeedThreshold3)
    {
        /* 堵转条件消失，重置检测计时器 */
        ctrl->stallTimerCount = 0;
    }
    
    if (fabs(ctrl->speedFeedback) > ctrl->stall_OverLoad_SpeedThreshold2)
    {
        /* 速度指令高于阈值 且 速度偏差大于阈值 且 输出扭矩大  且无脚刹 */
        if ((fabs(ctrl->speedCommandRef) > ctrl->overloadSpeedCmdThreshold) &&
            (fabs(ctrl->speedCommandRef - ctrl->speedFeedback) > ctrl->overloadSpeedDiffThreshold) &&
            /*(fabs(ctrl->torqueOut) > ctrl->stall_OverLoad_EnterTorqueThreshold) &&*/
            (fabs(ctrl->speedFeedback) < 2000.0f) && /* 2000rpm转速一下判断是否超载 ，高速时，由于VCU限制扭矩，导致反馈转速跟不上指令*/
            (!ctrl->footBrakeSignal))
        {
            if (fabs(ctrl->torqueOut) > ctrl->stall_OverLoad_EnterTorqueThreshold)
            {
                ctrl->overloadTimeCount++;
                /* 检查是否满足持续时间要求 */
                if (ctrl->overloadTimeCount >= ctrl->overloadDetectTime)
                {
                    ctrl->stallTimerCount = 0;
                    ctrl->overloadTimeCount = 0; //超载计数清零
                    return OVERLOAD;
                }
            }
            else
            {
                if (fabs(ctrl->torqueOut) < ctrl->stall_OverLoad_ExitTorqueThreshold)
                {
                    ctrl->overloadTimeCount = 0;
                }
            }
        }
        else
        {
            ctrl->overloadTimeCount = 0;
        }
    }

    return NORMAL;
}



/**
 * @brief 检查驻坡条件
 * @return 1:满足驻坡条件, 0:不满足
 */
static uint8 ForkliftCtrl_CheckSlopeHoldCondition(ForkliftCtrl_S *ctrl)
{
    /* 扭矩超过阈值 且 速度接近0 且 无脚刹 */
    // TODO:是否加上扭矩上限判定，避免和堵转调节一样
    if ((fabs(ctrl->torqueOut) > ctrl->slopeHoldTorque) &&
        (fabs(ctrl->speedCommandRef) < 15.0f) &&
        (fabs(ctrl->speedFeedback) < 15.0f) &&
        (!ctrl->footBrakeSignal))
    {
        return 1;
    }
    return 0;
}

/**
 * @brief 检查退出溜坡条件
 * @return 1:满足退出条件, 0:不满足
 */
static uint8 ForkliftCtrl_CheckSlideExitCondition(ForkliftCtrl_S *ctrl)
{
    /* 正向溜坡（slideDirection == 1）且正扭矩 */
    /* 或者反向溜坡（slideDirection == -1）且负扭矩 */
    /* 满足条件即开始判定出现溜坡同向扭矩，视为开始驱动，停止溜车 */
    if ((ctrl->slideDirection == 1 && ctrl->torqueOut > ctrl->slopeExitTorque) ||
        (ctrl->slideDirection == -1 && ctrl->torqueOut < -ctrl->slopeExitTorque))
    {
        /* 驱动扭矩持续，开始计时 */
        ctrl->slopeExitTimerCount += 1;

        /* 大于判定时间 */
        if (ctrl->slopeExitTimerCount >= ctrl->slopeExitTime)
        {
            ctrl->slopeExitTimerCount = ctrl->slopeExitTime;
            ctrl->slideExitFlag = 1;
//            ctrl->speedCommandRef = ctrl->speedFeedback;
        }
    }


//    else
//    {
//        /* 驱动扭矩消失，计时递减 */
//        ctrl->slopeExitTimerCount -= 5;
//        if (ctrl->slopeExitTimerCount < 0)
//        {
//            ctrl->slopeExitTimerCount = 0;
//            ctrl->slideExitFlag = 0;
//        }
//    }

//    float32 rampRate = (float32)(ctrl->speedStep) / 20.0f;
//    float32 spdlowerLimit = (float32)(ctrl->speedMin) / 10.0f;
//    float32 spdupperLimit = (float32)(ctrl->speedMax) / 10.0f;

    // 如果退出溜坡标志成立，且速度指令小于15rpm，且没有脚刹，将速度按照斜坡函数，减速到0
    if ((ctrl->slideExitFlag) && (fabs(ctrl->speedCommandProfileGeneration) < 15.0f) && (!ctrl->footBrakeSignal))
    {
        /* 扭矩模式，设置速度指令为0 */
        ctrl->speedCommandRef = 0;

        /* 将扭矩用斜坡函数平滑到0 */
//        ctrl->torqueOut = MDL_ISM_ramp_float(0, ctrl->torqueOut, CFG_TORQUE_STEP_PER_MILSECOND,ctrl->trqMin, ctrl->trqMax);
        ctrl->torqueOut = MDL_ISM_ramp_float(2.0f * (float)(ctrl->slideDirection), ctrl->torqueOut, 1,ctrl->trqMin, ctrl->trqMax);
        ctrl->rpmPIRunFlag = 0;

        //不成立怎么办？
        if (fabs(ctrl->speedFeedback) < 50.0f)//3.0f
        {
            ctrl->currentState = STATE_NORMAL_RUN;
            ctrl->slideExitFlag = 0;
            ctrl->rpmPIRunFlag = 1;
            ctrl->slopeExitTimerCount = 0;
            ctrl->slideDirection = 0;
        }
        else
        {
            ;
        }
    }
    // 如果速度指令大于30rpm，或有刹车，回到普通运行状态
    if (fabs(ctrl->speedCommandProfileGeneration) > 30.0f || ctrl->footBrakeSignal)
    {
        ctrl->currentState = STATE_NORMAL_RUN;
        ctrl->slideExitFlag = 0;
        ctrl->rpmPIRunFlag = 1;
        ctrl->slopeExitTimerCount = 0;
        ctrl->slideDirection = 0;
    }

    return ctrl->slideExitFlag;
}

/**
 * @brief 检查退出溜坡条件
 * @return 1:满足退出条件, 0:不满足
 */
static uint8 ForkliftCtrl_CheckStallSlideExitCondition(ForkliftCtrl_S *ctrl)
{
    /* 正向溜坡（slideDirection == 1）且正扭矩 */
    /* 或者反向溜坡（slideDirection == -1）且负扭矩 */
    /* 满足条件即开始判定出现溜坡同向扭矩，视为开始驱动，停止溜车 */
    if ((ctrl->stallSlideDirection == 1 && ctrl->torqueOut > ctrl->slopeExitTorque) ||
        (ctrl->stallSlideDirection == -1 && ctrl->torqueOut < -ctrl->slopeExitTorque))
    {
        /* 驱动扭矩持续，开始计时 */
        ctrl->stallSlopeExitTimerCount += 1;

        /* 大于判定时间 */
        if (ctrl->stallSlopeExitTimerCount >= ctrl->slopeExitTime)
        {
            ctrl->stallSlopeExitTimerCount = ctrl->slopeExitTime;
            ctrl->stallSlideExitFlag = 1;
//            ctrl->speedCommandRef = ctrl->speedFeedback;
        }
    }


//    else
//    {
//        /* 驱动扭矩消失，计时递减 */
//        ctrl->slopeExitTimerCount -= 5;
//        if (ctrl->slopeExitTimerCount < 0)
//        {
//            ctrl->slopeExitTimerCount = 0;
//            ctrl->slideExitFlag = 0;
//        }
//    }

//    float32 rampRate = (float32)(ctrl->speedStep) / 20.0f;
//    float32 spdlowerLimit = (float32)(ctrl->speedMin) / 10.0f;
//    float32 spdupperLimit = (float32)(ctrl->speedMax) / 10.0f;

    // 如果退出溜坡标志成立，且没有脚刹，执行0扭矩控制，直到速度讲到0，恢复到普通模式
    // 特别注意，这里不响应油门
    if ((ctrl->stallSlideExitFlag) && (fabs(ctrl->speedCommandProfileGeneration) < 15.0f) && (!ctrl->footBrakeSignal))
    {
        /* 扭矩模式，设置速度指令为0 */
        ctrl->speedCommandRef = 0;

        /* 将扭矩用斜坡函数平滑到0 */
        ctrl->torqueOut = MDL_ISM_ramp_float(0, ctrl->torqueOut, CFG_TORQUE_STEP_PER_MILSECOND,ctrl->trqMin, ctrl->trqMax);
        ctrl->rpmPIRunFlag = 0;

        /* 加上松油门之退出溜坡 */
        if ((fabs(ctrl->speedFeedback) < 3.0f))
        {
            ctrl->currentState = STATE_NORMAL_RUN;
            ctrl->stallSlideExitFlag = 0;
            ctrl->rpmPIRunFlag = 1;
            ctrl->stallSlopeExitTimerCount = 0;
            ctrl->stallSlideDirection = 0;
            ctrl->stallStage = STALL_STAGE_CHECK;


//            ctrl->rpmPIResetErr1Flag = 1;
//            p->u1 = ctrl->torqueOut;    // 从当前实际扭矩（已斜坡到 0 附近）开始
        }
    }
    // 在溜坡阶段，踩脚刹，回到普通运行状态
    // 特别注意，这里只响应倒挡油门
    if (((ctrl->gear == MDL_CAR_MOTOR_REVERSE_MODE) && (fabs(ctrl->speedCommandProfileGeneration) > 30.0f)) ||
            ctrl->footBrakeSignal)
    {
        ctrl->currentState = STATE_NORMAL_RUN;
        ctrl->stallSlideExitFlag = 0;
        ctrl->rpmPIRunFlag = 1;
        ctrl->stallSlopeExitTimerCount = 0;
        ctrl->stallSlideDirection = 0;
        ctrl->stallStage = STALL_STAGE_CHECK;
    }

    return ctrl->stallSlideExitFlag;
}

/**
 * @brief 检查退出溜坡条件
 * @return 1:满足退出条件, 0:不满足
 */
static uint8 ForkliftCtrl_CheckOverLoadSlideExitCondition(ForkliftCtrl_S *ctrl)
{
    /* 正向溜坡（slideDirection == 1）且正扭矩 */
    /* 或者反向溜坡（slideDirection == -1）且负扭矩 */
    /* 满足条件即开始判定出现溜坡同向扭矩，视为开始驱动，停止溜车 */
    if ((ctrl->overloadSlideDirection == 1 && ctrl->torqueOut > ctrl->slopeExitTorque) ||
        (ctrl->overloadSlideDirection == -1 && ctrl->torqueOut < -ctrl->slopeExitTorque))
    {
        /* 驱动扭矩持续，开始计时 */
        ctrl->overloadSlopeExitTimerCount += 1;

        /* 大于判定时间 */
        if (ctrl->overloadSlopeExitTimerCount >= ctrl->slopeExitTime)
        {
            ctrl->overloadSlopeExitTimerCount = ctrl->slopeExitTime;
            ctrl->overloadSlideExitFlag = 1;
//            ctrl->speedCommandRef = ctrl->speedFeedback;
        }
    }

    // 如果退出溜坡标志成立，且没有脚刹，执行0扭矩控制，直到速度讲到0，恢复到普通模式
    // 特别注意，这里不响应油门
    if ((ctrl->overloadSlideExitFlag) && /*(fabs(ctrl->speedCommandProfileGeneration) < 15.0f) && */(!ctrl->footBrakeSignal))
    {
        /* 扭矩模式，设置速度指令为0 */
        ctrl->speedCommandRef = 0;

        /* 将扭矩用斜坡函数平滑到0 */
        ctrl->torqueOut = MDL_ISM_ramp_float(0, ctrl->torqueOut, CFG_TORQUE_STEP_PER_MILSECOND,ctrl->trqMin, ctrl->trqMax);
        ctrl->rpmPIRunFlag = 0;

        /* 加上松油门之退出溜坡 */
        if ((fabs(ctrl->speedFeedback) < 3.0f) && (fabs(ctrl->speedCommandProfileGeneration) < 2.0f))
        {
            ctrl->currentState = STATE_NORMAL_RUN;
            ctrl->overloadSlideExitFlag = 0;
            ctrl->rpmPIRunFlag = 1;
            ctrl->overloadSlopeExitTimerCount = 0;
            ctrl->overloadTimeCount = 0;
            ctrl->overloadSlideDirection = 0;
            ctrl->overloadStage = OVERLOAD_STAGE_CHECK;
        }               
    }
    // 在溜坡阶段，踩脚刹，回到普通运行状态
    // 特别注意，这里只响应倒挡油门
    if (((ctrl->gear == MDL_CAR_MOTOR_REVERSE_MODE) && (fabs(ctrl->speedCommandProfileGeneration) > 30.0f)) ||
            ctrl->footBrakeSignal)
    {
        ctrl->currentState = STATE_NORMAL_RUN;
        ctrl->overloadSlideExitFlag = 0;
        ctrl->rpmPIRunFlag = 1;
        ctrl->overloadSlopeExitTimerCount = 0;
        ctrl->overloadTimeCount = 0;
        ctrl->overloadSlideDirection = 0;
        ctrl->overloadStage = OVERLOAD_STAGE_CHECK;
    }
    
    return ctrl->overloadSlideExitFlag;
}

/**
 * @brief 处理堵转保护流程
 */
static void ForkliftCtrl_ProcessStallProtection(CTRL_pi_S* p,ForkliftCtrl_S *ctrl)
{
    float32 rampRate = (float32)(ctrl->speedStep) / 80.0f;
    float32 spdlowerLimit = (float32)(ctrl->speedMin) / 10.0f;
    float32 spdupperLimit = (float32)(ctrl->speedMax) / 10.0f;

    switch (ctrl->stallStage)
    {
    case STALL_STAGE_TRQ_WEAKEN:
        /* 扭矩环控制 */
        ctrl->rpmPIRunFlag = 0;

        ctrl->stallTimerCount++;

        // 这里扭矩不能清太多，否则，出现回弹，把平地堵转误判成坡道堵转
        // 向扭矩绝对值减小的方向
        if (ctrl->torqueOut < 0)
        {
            ctrl->torqueOut += ctrl->stallTorqueWeakenValue1;
        }
        else if (ctrl->torqueOut > 0)
        {
            ctrl->torqueOut -= ctrl->stallTorqueWeakenValue1;
        }

        if (fabs(ctrl->torqueOut) < 1.0f)
            ctrl->torqueOut = 0;

        // 坡道堵转：减小扭矩，出现后溜
        if (fabs(ctrl->speedFeedback) > fabs(ctrl->stallTorqueWeakenCheckSpeed))
        {
            ctrl->stallTimerCount = 0;
            //从当前转速平滑过度到溜坡速度
            ctrl->speedCommandRef = ctrl->speedFeedback;
            /* 速度环控制 */
            ctrl->rpmPIRunFlag = 1;
            ctrl->rpmPIResetErr1Flag = 1;
            p->u1 = ctrl->torqueOut;
            ctrl->stallStage = STALL_STAGE_SLIDE_CTRL;
        }
        // 平地堵转
        else if (ctrl->stallTimerCount > ctrl->stallTorqueWeakenTimeThreshold)
        {
            ctrl->stallTimerCount = 0;
            ctrl->stallStage = STALL_STAGE_FLAT_TRQ_CLEAR;
        }
        break;

    case STALL_STAGE_SLIDE_CTRL:
            /* 退出溜坡前速度指令斜坡到指定值 */
            if (ctrl->stallSlideExitFlag == 0)
            {
                /* 根据溜坡方向设置速度指令 */
                float32 slideSpd = ctrl->stallSlideControlSpeed * ctrl->stallSlideDirection;

                /* 使用斜坡函数从当前转速平滑过度到溜坡速度逐渐过渡到溜坡设定速度 */
                ctrl->speedCommandRef = MDL_ISM_ramp_float(slideSpd, ctrl->speedCommandRef, rampRate,spdlowerLimit, spdupperLimit);
            }

            ForkliftCtrl_CheckStallSlideExitCondition(ctrl);
        break;

    case STALL_STAGE_FLAT_TRQ_CLEAR:
        /* 扭矩环控制 */
        ctrl->rpmPIRunFlag = 0;

        ctrl->stallTimerCount++;

        // 向扭矩绝对值减小的方向
        if (ctrl->torqueOut < 0)
        {
            ctrl->torqueOut += ctrl->stallTorqueWeakenValue2;
        }
        else if (ctrl->torqueOut > 0)
        {
            ctrl->torqueOut -= ctrl->stallTorqueWeakenValue2;
        }

        if (fabs(ctrl->torqueOut) < 1.0f)
            ctrl->torqueOut = 0;

        if (ctrl->stallTimerCount > ctrl->stallFlatZeroTorqueTimeThreshold)
        {
            ctrl->stallTimerCount = ctrl->stallFlatZeroTorqueTimeThreshold;
            if (fabs(ctrl->speedCommandProfileGeneration) < 2.0f)
            {
                ctrl->stallTimerCount = 0;
                ctrl->rpmPIRunFlag = 1;
                ctrl->stallStage = STALL_STAGE_CHECK;
                ctrl->currentState = STATE_NORMAL_RUN;
            }
        }

        // 把坡道堵转误判成平地堵转情况，也进行转速保护
        if (fabs(ctrl->speedFeedback) > fabs(ctrl->stallTorqueWeakenCheckSpeed))
        {
            ctrl->stallTimerCount = 0;
            //从当前转速平滑过度到溜坡速度
            ctrl->speedCommandRef = ctrl->speedFeedback;
            /* 速度环控制 */
            ctrl->rpmPIRunFlag = 1;
            ctrl->rpmPIResetErr1Flag = 1;
            p->u1 = ctrl->torqueOut;
            ctrl->stallStage = STALL_STAGE_SLIDE_CTRL;
        }
        break;
    }
}




/* PI 上下限值处理
2、从eeprom中读的最大扭矩限制，3、从VCU can指令接收的扭矩限制,4、通过当前转速计算电机外特性
扭矩上下限管理
*/
static void torqueLimitManage(CTRL_pi_S* p,ForkliftCtrl_S *ctrl)
{
    static float32 MaxTrqFromCAN = 0;
    static float32 MinTrqFromCAN = 0;

    //电机本体特性
    ctrl->trqMin = -CFG_MOTOR_T_MAX;
    ctrl->trqMax = CFG_MOTOR_T_MAX;

    //通过eeprom参数限制
    if (ctrl->trqMin < ptMotPara->trqUnderLimit)
        ctrl->trqMin = ptMotPara->trqUnderLimit;
    if (ctrl->trqMax > ptMotPara->trqUpLimit)
        ctrl->trqMax = ptMotPara->trqUpLimit;

    //通过VCU报文限制
    float32 torqueMax = 0;
    float32 torqueMin = 0;
    if ((tNmRxVcuDrvMcu3_0xCFF28EF.msgUpd == TRUE)&&(tNmRxVcuDrvMcu3_0xCFF28EF.msgMiss == FALSE))
    {
        // 正数
        torqueMax = (float)(tNmRxVcuDrvMcu3_0xCFF28EF.VCU_DriveMCU_MaxTorqLimit);
        // 负数
        torqueMin = (float)(tNmRxVcuDrvMcu3_0xCFF28EF.VCU_DriveMCU_MinTorqLimit);
    }

//    if (ctrl->SpdNegFlag == 0) //正转速
//    {
        MaxTrqFromCAN = 0.5 * (MaxTrqFromCAN) + 0.5 * torqueMax;
        MinTrqFromCAN = 0.5 * (MinTrqFromCAN) + 0.5 * torqueMin;
//    }
//    else
//    {
//        MaxTrqFromCAN = 0.5 * (MaxTrqFromCAN) + 0.5 * torqueR;
//        MinTrqFromCAN = 0.5 * (MinTrqFromCAN) + 0.5 * (-torqueD);
//    }

    //防止限幅反向导致控制发散
    if(MaxTrqFromCAN < 0)
        MaxTrqFromCAN = 0;
    if(MinTrqFromCAN > 0)
        MinTrqFromCAN = 0;

    if (MinTrqFromCAN > ctrl->trqMin)
    {
        ctrl->trqMin = MinTrqFromCAN;
    }

    //大于0的数据
    if (MaxTrqFromCAN < ctrl->trqMax)
    {
        ctrl->trqMax = MaxTrqFromCAN;
    }

    //通过电机外特性限制
    float32 trqLimit = Get_MtrTrq_Lmt();

    //降额
    float32 deratingPercent = 1.0f;
    deratingPercent = 0.01f * MDL_ERRCTRL_getDeratingFactor();
    trqLimit *= deratingPercent;
    
    if (trqLimit < ctrl->trqMax)
    {
        ctrl->trqMax = trqLimit;
    }

    trqLimit = -trqLimit;
    if (trqLimit > ctrl->trqMin)
    {
        ctrl->trqMin = trqLimit;
    }


    p->UHI = ctrl->trqMax;
    p->ULO = ctrl->trqMin;

//    p->UHI = 160;
//    p->ULO = -160;
}


/* 速度指令规划 */
static void speedCmdProfile(ForkliftCtrl_S *ctrl)
{
    sint32 speed_stepIn = 0;

    ctrl->speedMin = (sint32)(ptMotPara->spdUnderLimit * 10.0f);
    ctrl->speedMax = (sint32)(ptMotPara->spdUpLimit * 10.0f);
    //精度增加10倍
    speed_stepIn = (sint32)(ctrl->speedCommandFromVCU) * 10;
//    vcuFlag[0] = ctrl->speedCommandFromVCU;

    if (fabs(ctrl->speedCommandFromVCU - ctrl->speedCommandFromVCUZ) > 800)
    {
        ctrl->speedCommandStepOut = ctrl->speedCommandFromVCU * 10;
        ctrl->rpmPIResetErr1Flag = 1;
    }
    ctrl->speedCommandFromVCUZ = ctrl->speedCommandFromVCU;

    //斜坡+限幅  1000rpm/s
    ctrl->speedCommandStepOut = MDL_ISM_ramp_32bit(speed_stepIn, ctrl->speedCommandStepOut, ctrl->speedStep, ctrl->speedMin, ctrl->speedMax);
    ctrl->speedCommandAfterStep = (float32)ctrl->speedCommandStepOut * 0.1;
//    vcuFlag[1] = ctrl->speedCommandAfterStep;
    /* 速度指令TD微分器规划 */
    ForkliftCtrl_SpeedCmdTD(ctrl);

    /* 溜坡阶段，切换档位，2秒内，认为速度指令是0，造成VCU速度指令发生变化，理论上应该是0 */
    if ((ctrl->currentState == STATE_SLIDE_CTRL) ||
        (ctrl->stallStage == STALL_STAGE_SLIDE_CTRL) ||
        (ctrl->overloadStage == OVERLOAD_STAGE_SLIDE))
    {
        if ((ctrl-> gear == 0) && (ctrl->gearZ != 0))
        {
            ctrl->gearChangeFlag = 1;
            ctrl->speedCommandProfileGeneration = 0;
        }

        if (ctrl->gearChangeFlag != 0)
        {
            ctrl->gearChangeTimeCount++;

            if (ctrl->gearChangeTimeCount <= ctrl->gearChangeIntervalThreshold)
            {
                ctrl->speedCommandProfileGeneration = 0;

                if ((ctrl-> gear == 0) && (ctrl->gearZ != 0))
                {
                    ctrl->gearChangeTimeCount = 0;
                }
            }
            else
            {
                ctrl->gearChangeFlag = 0;
            }
        }
        else
        {
            ctrl->gearChangeTimeCount = 0;
        }
    }

    ctrl->gearZ = ctrl->gear;

    /* 非自动溜坡阶段，可直接赋值给执行速度指令 */
    if ((ctrl->currentState != STATE_SLIDE_CTRL) &&
        (ctrl->currentState != STATE_OVERLOAD) &&
        /*(ctrl->stallStage != STALL_STAGE_SLIDE_CTRL)*/
        (ctrl->currentState != STATE_MOTOR_LOCKED))
    {
        ctrl->speedCommandRef = ctrl->speedCommandProfileGeneration;
    }
//    vcuFlag[0] = ctrl->speedCommandRef;
}
//float32 getTorqueLimitFnl(void)
//{
//    return ctrl->trqMax;
//}


void SpeedLoopForForkLift(CTRL_pi_S* p, float32* ref, float32* fdb, float32* trqOut)
{

/* =========================================================================================================================== *
 * 自动驻坡流程判定
 *
 * 检测驻坡状态--->是否条件--->尝试清扭矩----->如果后溜车，判定为在坡道上，转速环介入直接自动闭环溜车
 *       ^            |           |
 *       |            |           |
 *       *------------*           *--------->如果不满足溜车转速，扭矩逐步降低为0
 *
 * =========================================================================================================================== */

#define     ErrSlideSpdRPM      (100)   //自动溜坡介入转速      Unit:RPM
#define     ErrSlideSpdInsTime  (50)    //自动溜坡介入时间      Unit:ms
#define     AutoSlideSpeedRPM   (150)   //最大允许溜坡转速      Unit:RPM


//转速给定低通滤波
#define     SpdLowPassCof               (0.5f)              //正常滤波系数
#define     SpdLowPassCofAutoSlide      (0.004f)            //溜坡介入系数


/* =========================================================================================================================== *
 * PDFF结构控制系数
 *
 * 范围建议取[0,1]，需要根据实际的超调量和波形进行系数选取
 * 取>1等效为        PI+前馈  (前馈系数为 Kp*(Kf - 1))
 * 取1时等效为       PI
 * 取0时等效为       IP/PDF
 * =========================================================================================================================== */

//INC_PDFF_CONTROL
//out += Kp * (Kf * (cmd - cmdZ) - (fdb - fdbZ)) + Ki * err
//WHEN KF = 1
//out += Kp * (Err - ErrZ) + Ki * err
//WHNE KF = 0
//out += Kp * ( - (fdb - fdbZ)) + Ki * err


    //折中响应速度和超调
//    float32 Kf = ptMotPara->kf;       //IMPROTANT!!!









    //观测陷波器效果

}



//匹配整车协议
sint16 getSlopeSlideState(void)
{
    sint16 rtn = 0;

   if (mdl_ForkliftCtrl.currentState == STATE_SLIDE_CTRL)
    {
        rtn = 1;
    }

    return rtn;
}

//匹配整车协议
MDL_ERRCTRL_error_LEVEL_E getErrorLevel(void)
{
    MDL_ERRCTRL_error_LEVEL_E rtn = MDL_ERRCTRL_error_LEVEL_0;
    uint16 i;

    for (i=0;i<MOTOR_CTRL_ERROR_FAULT_SUM;i++)
    {
        if (allErrorFaultLevel[i] == MDL_ERRCTRL_error_LEVEL_3)
        {
            rtn = MDL_ERRCTRL_error_LEVEL_3;
            break;
        }
    }

    if (rtn != MDL_ERRCTRL_error_LEVEL_3)
    {
        for (i=0;i<MOTOR_CTRL_ERROR_FAULT_SUM;i++)
        {
            if (allErrorFaultLevel[i] == MDL_ERRCTRL_error_LEVEL_2)
            {
                rtn = MDL_ERRCTRL_error_LEVEL_2;
                break;
            }
        }

        if (rtn != MDL_ERRCTRL_error_LEVEL_2)
        {
            for (i=0;i<MOTOR_CTRL_ERROR_FAULT_SUM;i++)
            {
                if (allErrorFaultLevel[i] == MDL_ERRCTRL_error_LEVEL_1)
                {
                    rtn = MDL_ERRCTRL_error_LEVEL_1;
                    break;
                }
            }
        }
    }

    return rtn;
}

//匹配整车协议
MDL_ERRCTRL_error_CODE_E getErrorCode(void)
{
    MDL_ERRCTRL_error_CODE_E rtn = MDL_ERRCTRL_error_CODE_NONE;

    FOC_feedback_S *focFedBack_temp;
    MDL_ISM_err_S MDL_ISM_mErrors;
//    MotorLock_State *pMotorLock;

    focFedBack_temp = FOC_getFeedbackPointer();
    MDL_ISM_mErrors = MDL_ISM_getErrors();
//    pMotorLock = MDL_motor_lock_getMotorLockPointer();

    //软件过流(复用整车协议母线过流码105)
    if (Error_list_cfg[MDL_ERRCTRL_Software_OC]->closepwm_flag)
    {
        allErrorFaultCode[MOTOR_CTRL_Software_OC] = MDL_ERRCTRL_error_CODE_Hardware_OC;
        allErrorFaultLevel[MOTOR_CTRL_Software_OC] = MDL_ERRCTRL_error_LEVEL_3;
    }
    else
    {
        allErrorFaultCode[MOTOR_CTRL_Software_OC] = MDL_ERRCTRL_error_CODE_NONE;
        allErrorFaultLevel[MOTOR_CTRL_Software_OC] = MDL_ERRCTRL_error_LEVEL_0;
    }

    //硬件过流
    if (Error_list_cfg[MDL_ERRCTRL_Hard_OC]->closepwm_flag)
    {
        allErrorFaultCode[MOTOR_CTRL_Hard_OC] = MDL_ERRCTRL_error_CODE_Hardware_OC;
        allErrorFaultLevel[MOTOR_CTRL_Hard_OC] = MDL_ERRCTRL_error_LEVEL_3;
    }
    else
    {
        allErrorFaultCode[MOTOR_CTRL_Hard_OC] = MDL_ERRCTRL_error_CODE_NONE;
        allErrorFaultLevel[MOTOR_CTRL_Hard_OC] = MDL_ERRCTRL_error_LEVEL_0;
    }


    // 功率模块故障（驱动芯片退饱和/欠压）
        if (Error_list_cfg[MDL_ERRCTRL_DesaturationFault]->closepwm_flag || (HardwareFaultGlobal.R > 0))
//    if(1)
    {
        allErrorFaultCode[MOTOR_CTRL_PowerModuleFault] = MDL_ERRCTRL_error_CODE_PowerModuleFault;
        allErrorFaultLevel[MOTOR_CTRL_PowerModuleFault] = MDL_ERRCTRL_error_LEVEL_3;
    }
    else
    {
        allErrorFaultCode[MOTOR_CTRL_PowerModuleFault] = MDL_ERRCTRL_error_CODE_NONE;
        allErrorFaultLevel[MOTOR_CTRL_PowerModuleFault] = MDL_ERRCTRL_error_LEVEL_0;
    }


    //驱动欠压故障
//    if ((focFedBack_temp->hardErr.B.UVLO_H_m == TRUE) || (focFedBack_temp->hardErr.B.UVLO_L_m == TRUE))
//    {
//        allErrorFaultCode[MOTOR_CTRL_IGBT_DRIVER_UV] = MDL_ERRCTRL_error_CODE_IgbtDriver_UV;
//        allErrorFaultLevel[MOTOR_CTRL_IGBT_DRIVER_UV] = MDL_ERRCTRL_error_LEVEL_3;
//    }
//    else
//    {
//        allErrorFaultCode[MOTOR_CTRL_IGBT_DRIVER_UV] = MDL_ERRCTRL_error_CODE_NONE;
//        allErrorFaultLevel[MOTOR_CTRL_IGBT_DRIVER_UV] = MDL_ERRCTRL_error_LEVEL_0;
//    }

    //控制电源电压过低
    if (Error_list_cfg[MDL_ERRCTRL_LowVolt_UV]->closepwm_flag)
    {
        allErrorFaultCode[MOTOR_CTRL_LowVolt_UV] = MDL_ERRCTRL_error_CODE_LowVolt_UV;
        allErrorFaultLevel[MOTOR_CTRL_LowVolt_UV] = MDL_ERRCTRL_error_LEVEL_3;
    }
    else
    {
        allErrorFaultCode[MOTOR_CTRL_LowVolt_UV] = MDL_ERRCTRL_error_CODE_NONE;
        allErrorFaultLevel[MOTOR_CTRL_LowVolt_UV] = MDL_ERRCTRL_error_LEVEL_0;
    }

    //母线软件过压(复用整车协议母线过压码108)
    if (Error_list_cfg[MDL_ERRCTRL_Software_OV]->closepwm_flag)
    {
        allErrorFaultCode[MOTOR_CTRL_Software_OV] = MDL_ERRCTRL_error_CODE_Hardware_OV;
        allErrorFaultLevel[MOTOR_CTRL_Software_OV] = MDL_ERRCTRL_error_LEVEL_3;
    }
    else
    {
        allErrorFaultCode[MOTOR_CTRL_Software_OV] = MDL_ERRCTRL_error_CODE_NONE;
        allErrorFaultLevel[MOTOR_CTRL_Software_OV] = MDL_ERRCTRL_error_LEVEL_0;
    }

    //旋变故障
    if (Error_list_cfg[MDL_ERRCTRL_ResolverFault]->closepwm_flag)
    {
        allErrorFaultCode[MOTOR_CTRL_ResolverFault] = MDL_ERRCTRL_error_CODE_ResolverFault;
        allErrorFaultLevel[MOTOR_CTRL_ResolverFault] = MDL_ERRCTRL_error_LEVEL_3;
    }
    else
    {
        allErrorFaultCode[MOTOR_CTRL_ResolverFault] = MDL_ERRCTRL_error_CODE_NONE;
        allErrorFaultLevel[MOTOR_CTRL_ResolverFault] = MDL_ERRCTRL_error_LEVEL_0;
    }

    //缺相故障
    allErrorFaultCode[MOTOR_CTRL_CurrentLeakage] = MDL_ERRCTRL_error_CODE_NONE;
    allErrorFaultLevel[MOTOR_CTRL_CurrentLeakage] = MDL_ERRCTRL_error_LEVEL_0;

    //母线软件欠压(复用整车协议母线欠压码103)
    if (Error_list_cfg[MDL_ERRCTRL_Software_UV]->closepwm_flag)
    {
        allErrorFaultCode[MOTOR_CTRL_Software_UV] = MDL_ERRCTRL_error_CODE_LowVolt_UV;
        allErrorFaultLevel[MOTOR_CTRL_Software_UV] = MDL_ERRCTRL_error_LEVEL_3;
    }
    else
    {
        allErrorFaultCode[MOTOR_CTRL_Software_UV] = MDL_ERRCTRL_error_CODE_NONE;
        allErrorFaultLevel[MOTOR_CTRL_Software_UV] = MDL_ERRCTRL_error_LEVEL_0;
    }

    //电流检测故障 零漂故障
    if (Error_list_cfg[MDL_ERRCTRL_CurrMonFault]->closepwm_flag)
//    if(1)
    {
        allErrorFaultCode[MOTOR_CTRL_CurrMonFault] = MDL_ERRCTRL_error_CODE_OverOffsets;
        allErrorFaultLevel[MOTOR_CTRL_CurrMonFault] = MDL_ERRCTRL_error_LEVEL_3;
    }
    else
    {
        allErrorFaultCode[MOTOR_CTRL_CurrMonFault] = MDL_ERRCTRL_error_CODE_NONE;
        allErrorFaultLevel[MOTOR_CTRL_CurrMonFault] = MDL_ERRCTRL_error_LEVEL_0;
    }



    //主动放电故障
//    if ((MDL_ISM_mErrors.event.B.voltageDischargeVoltageTooLow) ||
//            (MDL_ISM_mErrors.event.B.dischargeTimeOut) ||
//            (MDL_ISM_mErrors.event.B.voltageDischargeFailure))
//    {
//        allErrorFaultCode[MOTOR_CTRL_DischargeFault] = MDL_ERRCTRL_error_CODE_DischargeFault;
//        allErrorFaultLevel[MOTOR_CTRL_DischargeFault] = MDL_ERRCTRL_error_LEVEL_3;
//    }
//    else
//    {
//        allErrorFaultCode[MOTOR_CTRL_DischargeFault] = MDL_ERRCTRL_error_CODE_NONE;
//        allErrorFaultLevel[MOTOR_CTRL_DischargeFault] = MDL_ERRCTRL_error_LEVEL_0;
//    }

    //硬件过压故障
    if (Error_list_cfg[MDL_ERRCTRL_Hard_OV]->closepwm_flag)
    {
        allErrorFaultCode[MOTOR_CTRL_Hard_OV] = MDL_ERRCTRL_error_CODE_Hardware_OV;
        allErrorFaultLevel[MOTOR_CTRL_Hard_OV] = MDL_ERRCTRL_error_LEVEL_3;
    }
    else
    {
        allErrorFaultCode[MOTOR_CTRL_Hard_OV] = MDL_ERRCTRL_error_CODE_NONE;
        allErrorFaultLevel[MOTOR_CTRL_Hard_OV] = MDL_ERRCTRL_error_LEVEL_0;
    }

    //CAN2初始化故障
//    allErrorFaultCode[MOTOR_CTRL_CAN2InitFault] = MDL_ERRCTRL_error_CODE_NONE;
//    allErrorFaultLevel[MOTOR_CTRL_CAN2InitFault] = MDL_ERRCTRL_error_LEVEL_0;

    //CAN2故障
    if (Error_list_cfg[MDL_ERRCTRL_CanFault]->closepwm_flag)
    {
        allErrorFaultCode[MOTOR_CTRL_CAN2InitFault] = MDL_ERRCTRL_error_CODE_CAN2Fault;
        allErrorFaultLevel[MOTOR_CTRL_CAN2InitFault] = MDL_ERRCTRL_error_LEVEL_3;
    }
    else
    {
        allErrorFaultCode[MOTOR_CTRL_CAN2InitFault] = MDL_ERRCTRL_error_CODE_NONE;
        allErrorFaultLevel[MOTOR_CTRL_CAN2InitFault] = MDL_ERRCTRL_error_LEVEL_0;
    }

    //CAN2发送超时故障
    allErrorFaultCode[MOTOR_CTRL_CAN2SendTimeOut] = MDL_ERRCTRL_error_CODE_NONE;
    allErrorFaultLevel[MOTOR_CTRL_CAN2SendTimeOut] = MDL_ERRCTRL_error_LEVEL_0;

    //eeprom读写故障
    allErrorFaultCode[MOTOR_CTRL_EEPROM_Fault] = MDL_ERRCTRL_error_CODE_NONE;
    allErrorFaultLevel[MOTOR_CTRL_EEPROM_Fault] = MDL_ERRCTRL_error_LEVEL_0;

    //CAN2接收超时故障
    allErrorFaultCode[MOTOR_CTRL_CAN2ReceiveTimeOut] = MDL_ERRCTRL_error_CODE_NONE;
    allErrorFaultLevel[MOTOR_CTRL_CAN2ReceiveTimeOut] = MDL_ERRCTRL_error_LEVEL_0;

    //CAN2 busoff故障
    allErrorFaultCode[MOTOR_CTRL_CAN2BusOff] = MDL_ERRCTRL_error_CODE_NONE;
    allErrorFaultLevel[MOTOR_CTRL_CAN2BusOff] = MDL_ERRCTRL_error_LEVEL_0;

    //控制器NTC过温报警
    if ((Error_list_cfg[MDL_ERRCTRL_InvOverTemperature]->warning_flag) &&
                (Error_list_cfg[MDL_ERRCTRL_InvOverTemperature]->closepwm_flag == FALSE))
    {
        allErrorFaultCode[MOTOR_CTRL_InvOverTemperatureWarn] = MDL_ERRCTRL_error_CODE_InvOverTemperature;
        allErrorFaultLevel[MOTOR_CTRL_InvOverTemperatureWarn] = MDL_ERRCTRL_error_LEVEL_2;
    }
    else
    {
        allErrorFaultCode[MOTOR_CTRL_InvOverTemperatureWarn] = MDL_ERRCTRL_error_CODE_NONE;
        allErrorFaultLevel[MOTOR_CTRL_InvOverTemperatureWarn] = MDL_ERRCTRL_error_LEVEL_0;
    }

    //控制器NTC过温故障
    if (Error_list_cfg[MDL_ERRCTRL_InvOverTemperature]->closepwm_flag)
    {
        allErrorFaultCode[MOTOR_CTRL_InvOverTemperature] = MDL_ERRCTRL_error_CODE_InvOverTemperature;
        allErrorFaultLevel[MOTOR_CTRL_InvOverTemperature] = MDL_ERRCTRL_error_LEVEL_3;
    }
    else
    {
        allErrorFaultCode[MOTOR_CTRL_InvOverTemperature] = MDL_ERRCTRL_error_CODE_NONE;
        allErrorFaultLevel[MOTOR_CTRL_InvOverTemperature] = MDL_ERRCTRL_error_LEVEL_0;
    }

    //控制器过载报警
//    if (mdl_ForkliftCtrl.overloadFlag)
//    {
//        allErrorFaultCode[MOTOR_CTRL_OverLoad] = MDL_ERRCTRL_error_CODE_OverLoad;
//        allErrorFaultLevel[MOTOR_CTRL_OverLoad] = MDL_ERRCTRL_error_LEVEL_2;
//    }
//    else
//    {
//        allErrorFaultCode[MOTOR_CTRL_OverLoad] = MDL_ERRCTRL_error_CODE_NONE;
//        allErrorFaultLevel[MOTOR_CTRL_OverLoad] = MDL_ERRCTRL_error_LEVEL_0;
//    }

    //IGBT结温报警
    allErrorFaultCode[MOTOR_CTRL_IgbtJunctionOTwarn] = MDL_ERRCTRL_error_CODE_NONE;
    allErrorFaultLevel[MOTOR_CTRL_IgbtJunctionOTwarn] = MDL_ERRCTRL_error_LEVEL_0;

    //IGBT结温故障
    allErrorFaultCode[MOTOR_CTRL_IgbtJunctionOT] = MDL_ERRCTRL_error_CODE_NONE;
    allErrorFaultLevel[MOTOR_CTRL_IgbtJunctionOT] = MDL_ERRCTRL_error_LEVEL_0;

    //电机过温报警
    if ((/*(Error_list_cfg[MDL_ERRCTRL_MotorOverTemperature]->warning_flag)  ||*/
            (Error_list_cfg[MDL_ERRCTRL_MotorOverTemperature]->derating_flag)  ||
            (Error_list_cfg[MDL_ERRCTRL_MotorOverTemperature]->zerotrq_flag) )
            && (Error_list_cfg[MDL_ERRCTRL_MotorOverTemperature]->closepwm_flag == FALSE))
    {
        allErrorFaultCode[MOTOR_CTRL_MotorOverTemperatureWarn] = MDL_ERRCTRL_error_CODE_MotorOverTemperature;
        allErrorFaultLevel[MOTOR_CTRL_MotorOverTemperatureWarn] = MDL_ERRCTRL_error_LEVEL_2;
    }
    else
    {
        allErrorFaultCode[MOTOR_CTRL_MotorOverTemperatureWarn] = MDL_ERRCTRL_error_CODE_NONE;
        allErrorFaultLevel[MOTOR_CTRL_MotorOverTemperatureWarn] = MDL_ERRCTRL_error_LEVEL_0;
    }

    //电机过温故障
    if (Error_list_cfg[MDL_ERRCTRL_MotorOverTemperature]->closepwm_flag)
    {
        allErrorFaultCode[MOTOR_CTRL_MotorOverTemperature] = MDL_ERRCTRL_error_CODE_MotorOverTemperature;
        allErrorFaultLevel[MOTOR_CTRL_MotorOverTemperature] = MDL_ERRCTRL_error_LEVEL_3;
    }
    else
    {
        allErrorFaultCode[MOTOR_CTRL_MotorOverTemperature] = MDL_ERRCTRL_error_CODE_NONE;
        allErrorFaultLevel[MOTOR_CTRL_MotorOverTemperature] = MDL_ERRCTRL_error_LEVEL_0;
    }

    // 控制器超速故障
    if (Error_list_cfg[MDL_ERRCTRL_OverSpd]->closepwm_flag)
    {
        allErrorFaultCode[MOTOR_CTRL_OverSpd] = MDL_ERRCTRL_error_CODE_OverSpeed;
        allErrorFaultLevel[MOTOR_CTRL_OverSpd] = MDL_ERRCTRL_error_LEVEL_3;
    }
    else
    {
        allErrorFaultCode[MOTOR_CTRL_OverSpd] = MDL_ERRCTRL_error_CODE_NONE;
        allErrorFaultLevel[MOTOR_CTRL_OverSpd] = MDL_ERRCTRL_error_LEVEL_0;
    }


    //电机温度传感器故障
    allErrorFaultCode[MOTOR_CTRL_MotorTempBrake] = MDL_ERRCTRL_error_CODE_NONE;
    allErrorFaultLevel[MOTOR_CTRL_MotorTempBrake] = MDL_ERRCTRL_error_LEVEL_0;


    ////轮询一个故障码
    static uint16 errorCodeFaultDisplayIndex = 0;
    uint16 i;
    uint16 j;
    uint16 errorNum = 0;

    for (i=0;i<MOTOR_CTRL_ERROR_FAULT_SUM;i++)
    {
        if (allErrorFaultCode[i] != MDL_ERRCTRL_error_CODE_NONE)
        {
            errorNum++;
        }
    }

    if (errorNum == 0)
    {
        rtn = MDL_ERRCTRL_error_CODE_NONE;
    }
    else
    {
        j = errorCodeFaultDisplayIndex + 1;
        if (j >= MOTOR_CTRL_ERROR_FAULT_SUM)
            j = MOTOR_CTRL_Software_OC;

        for (i=0;i<MOTOR_CTRL_ERROR_FAULT_SUM;i++)
        {
            if (allErrorFaultCode[j] != MDL_ERRCTRL_error_CODE_NONE)
            {
                errorCodeFaultDisplayIndex = j;
                break;//找到当前故障码显示索引最近的后退出，1秒切换一个故障码
            }
            else
            {
                j++;
                if (j >= MOTOR_CTRL_ERROR_FAULT_SUM)
                    j = MOTOR_CTRL_Software_OC;
            }
        }
        rtn = (MDL_ERRCTRL_error_CODE_E)allErrorFaultCode[errorCodeFaultDisplayIndex];
    }

    return rtn;
}
/*********************************************************************************************************//**
 * @brief 控制继电器上下电.                                                             *
 *************************************************************************************************************
 * @param  [in, out]                                        *
 * @param  [in]                                       *
 * @param  [out]                                        *
 * @return No return value.                                                                                  *
 *************************************************************************************************************
                                *
 *************************************************************************************************************
 * @authors                                                                     *
 * @date    2019-05-27                                                                                       *
 *************************************************************************************************************/




