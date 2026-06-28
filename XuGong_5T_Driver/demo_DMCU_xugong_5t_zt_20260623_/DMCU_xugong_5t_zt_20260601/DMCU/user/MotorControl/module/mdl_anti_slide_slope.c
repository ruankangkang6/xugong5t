/*****************************************************************************************************//**
 * @file     mdl_anti_slide_slope.c                                                                      *
 * @author                                                                                             *
 * @brief    Anti slide slope module.                                                                    *
 *********************************************************************************************************
                                                                                                         *
 ********************************************************************************************************/

/*********************************************************************************************************
 *                       INCLUDE FILES
 ********************************************************************************************************/
#include "mdl_anti_slide_slope.h"
#include "foc.h"
#include "mdl_ism.h"
#include "pi_parameter.h"
//#include "rba_DiagLib_MemUtils.h"

/*********************************************************************************************************
 *                       PRIVATE DEFINES
 ********************************************************************************************************/
#define MDL_ANTI_SLIDE_SLOPE_ZERO_POINT_JUDGE               10                  //零点转速阈值
#define MDL_ANTI_SLIDE_SLOPE_STATIC_STATE_JUDGE             100                 //整车静态或怠速转速阈值
#define MDL_ANTI_SLIDE_SLOPE_IDLING_SPEED                   400                 //怠速车速阈值，整车怠速运行范围 rpm
//#define MDL_ANTI_SLIDE_SLOPE_THROTTLE_JUDGE                   1                   //防溜坡油门阈值
#define MDL_ANTI_SLIDE_SLOPE_IDLE_TRQ_JUDGE                 1                   //防溜坡油门扭矩阈值,判断VCU给定扭矩是否在怠速扭矩范围内
#define MDL_ANTI_SLIDE_SLOPE_STATIC_SPEED_TARGET            0                   //静态防溜坡目标转速
#define MDL_ANTI_SLIDE_SLOPE_IDLING_SPEED_TARGET            200                 //怠速防溜坡目标转速rpm
#define MDL_ANTI_SLIDE_SLOPE_IDLING_SPEED_TARGET_OFFSET     5                   //怠速防溜坡目标转速范围
#define MDL_ANTI_SLIDE_SLOPE_IDLING_SPEED_LOOP_DEVIATION    5                   //防溜坡转速环稳定判断值

#define MDL_ANTI_SLIDE_SLOPE_ACC_OR_BRAKE_ON                1                   //油门刹车有效
#define MDL_ANTI_SLIDE_SLOPE_ACC_OR_BRAKE_OFF               0                   //油门刹车无效

#define MDL_ANTI_SLIDE_SLOPE_STATIC_ENTER_COUNT             5                   //进静态防溜坡计数阈值

#define MDL_ANTI_SLIDE_SLOPE_RAMP_FACTOR                    10                  //进入扭矩斜坡的系数
#define MDL_ANTI_SLIDE_SLOPE_RAMP_STEP                      7                   //扭矩斜率
#define MDL_ANTI_SLIDE_SLOPE_UP_LIMIT                       3500                //扭矩斜率的上限值
#define MDL_ANTI_SLIDE_SLOPE_DOWN_LIMIT                     -3500               //扭矩斜率的下限值

#define MDL_ANTI_SLIDE_SLOPE_SPD_LOOP_STABLE_COUNT          1000                //转速环稳定计数器判断计数，先定1s

/*********************************************************************************************************
 *                       PRIVATE DATA TYPES
 ********************************************************************************************************/


/*********************************************************************************************************
 *                       PRIVATE VARIABLES
 ********************************************************************************************************/
MDL_Anti_Slide_Slope_Handle_S antiSlideSlopeHandle = {
            .stateSlideSlopeMachine = MdlAntiSlideSlopeISMIdle,
            .antiSlideSLopeTrqRef = 0.0f,
            .antiSlideSlopeMode = MdlAntiSlideSlopeModeNoEnter,
            .carInputSig = {0},
            .direction = 0,
            .directionCmd = 0,
            .pwmEnable = FALSE,
            .spdFedBack = 0.0f,
            .spdFedBackPrevious = 0.0f,
            .spdSlideSlopeRef = 0.0f,
            .staticDGearCnt = 0,
            .staticRGearCnt = 0,
            .trqOnEnterSlideSlope = 0.0f,
            .trqRef = 0.0f,
            .trqRefDirect = 0.0f

};

/*********************************************************************************************************
 *                       GLOBAL VARIABLES DEFINITION
 ********************************************************************************************************/
extern sint16 torquecmd;

/*********************************************************************************************************
 *                       PRIVATE FUNCTIONS DECLARATION
 ********************************************************************************************************/
void MDL_ANTI_Slide_Slope_DataFresh(void);                          //防溜坡数据更新
void MDL_ANTI_Slide_Slope_ZeroPointJudge(void);                     //防溜坡零点转速判断
void MDL_ANTI_Slide_Slope_StaticHandle(void);                       //静态防溜坡判断
void MDL_ANTI_Slide_Slope_IdlingHandle(void);                       //怠速防溜坡处理
void MDL_ANTI_Slide_Slope_Switch(void);                             //防溜坡模式切换处理
void MDL_ANTI_Slide_Slope_Stop(void);                               //停止防溜坡控制

/*********************************************************************************************************
 *                       PUBLIC FUNCTIONS DEFINITION
 ********************************************************************************************************/
/*****************************************************************************************************//**
 * @brief Anti slide slope handle
 *********************************************************************************************************
 * @param  [in, out]    MDL_Anti_Slide_Slope_outPutCtrl_S * - pointer to output for anti slide slope
 * @return nothing
 *********************************************************************************************************
 * @author 
 * @date   09/10/2018
 ********************************************************************************************************/
float32 MDL_ANTI_Slide_Slope_Handle(void)
{
    //输入数据更新
    MDL_ANTI_Slide_Slope_DataFresh();
    //默认执行VCU的扭矩
    antiSlideSlopeHandle.antiSlideSLopeTrqRef = antiSlideSlopeHandle.trqRefDirect;
    //防溜坡状态机
    switch(antiSlideSlopeHandle.stateSlideSlopeMachine)
    {
        case MdlAntiSlideSlopeISMIdle:
            antiSlideSlopeHandle.stateSlideSlopeMachine = MdlAntiSlideSlopeISMCarFunctionStaJudge;
        break;

        case MdlAntiSlideSlopeISMCarFunctionStaJudge:
            //防溜坡零点判断
            MDL_ANTI_Slide_Slope_ZeroPointJudge();
        break;

        case MdlAntiSlideSlopeISMStaticJudge:
            //静态防溜坡处理
            MDL_ANTI_Slide_Slope_StaticHandle();
        break;

        case MdlAntiSlideSlopeISMIdlingJudge:
            //怠速防溜坡判断
            MDL_ANTI_Slide_Slope_IdlingHandle();
        break;

        case MdlAntiSlideSlopeISMHandling:
            //防溜坡处理
            MDL_ANTI_Slide_Slope_Switch();
        break;

        case MdlAntiSlideSlopeISMStop:
        default:
            //不进行防溜坡
            MDL_ANTI_Slide_Slope_Stop();
        break;

    }

    //更新上一周期的转速
    antiSlideSlopeHandle.spdFedBackPrevious = antiSlideSlopeHandle.spdFedBack;

    //返回防溜坡扭矩或者VCU扭矩
    return antiSlideSlopeHandle.antiSlideSLopeTrqRef;
}

/*****************************************************************************************************//**
 * @brief Anti slide slope zero point judge
 *********************************************************************************************************
 * @param  [in, out]
 * @return nothing
 *********************************************************************************************************
 * @author
 * @date   09/10/2018
 ********************************************************************************************************/
void MDL_ANTI_Slide_Slope_ZeroPointJudge(void)
{
    //判断反馈转速是否在零点范围，若是，进入防溜坡判断，否则不进行
    if((antiSlideSlopeHandle.spdFedBack <= MDL_ANTI_SLIDE_SLOPE_ZERO_POINT_JUDGE)&&\
            (antiSlideSlopeHandle.spdFedBack >= -MDL_ANTI_SLIDE_SLOPE_ZERO_POINT_JUDGE))
    {
        antiSlideSlopeHandle.spdSlideSlopeRef = 0.0f;
        //判断整车在静态还是怠速状态
        if((antiSlideSlopeHandle.spdFedBack <= MDL_ANTI_SLIDE_SLOPE_STATIC_STATE_JUDGE)&&\
                (antiSlideSlopeHandle.spdFedBack >= -MDL_ANTI_SLIDE_SLOPE_STATIC_STATE_JUDGE))
        {
            antiSlideSlopeHandle.carInputSig.carState = MDL_CAR_FUNCTION_STATE_STATIC;
            //进入静态防溜坡判断
            antiSlideSlopeHandle.stateSlideSlopeMachine = MdlAntiSlideSlopeISMStaticJudge;

        }
        else
        {
            antiSlideSlopeHandle.carInputSig.carState = MDL_CAR_FUNCTION_STATE_IDLING;
            //进入怠速防溜坡判断
            antiSlideSlopeHandle.stateSlideSlopeMachine = MdlAntiSlideSlopeISMIdlingJudge;
        }
    }
    else
    {
        antiSlideSlopeHandle.spdSlideSlopeRef = 1.0f;
        antiSlideSlopeHandle.stateSlideSlopeMachine = MdlAntiSlideSlopeISMStop;
    }
}

/*****************************************************************************************************//**
 * @brief Anti slide slope input data fresh
 *********************************************************************************************************
 * @param  [in, out]
 * @return nothing
 *********************************************************************************************************
 * @author
 * @date   09/10/2018
 ********************************************************************************************************/
void MDL_ANTI_Slide_Slope_DataFresh(void)
{
    FOC_feedback_S* feedBack;

    feedBack = FOC_getFeedbackPointer();
    //to do 增加油门，刹车，档位信号输入

    antiSlideSlopeHandle.spdFedBack = feedBack->speedToVCURpm;          //慢转速赋值feedBack->speedToVCU
    antiSlideSlopeHandle.pwmEnable = feedBack->enabled;                 //pwm使能状态
    antiSlideSlopeHandle.direction = feedBack->direction;               //实时转速方向
//  antiSlideSlopeHandle.trqRef = feedBack->torqueDirect;               //VCU直接给定扭矩，未经过平滑
    antiSlideSlopeHandle.trqRefDirect = torquecmd;                      //VCU直接给定扭矩，未经过平滑
    antiSlideSlopeHandle.trqRef = feedBack->torqueRef;                  //正在输出的扭矩

    //档位对应方向的指令
    if(antiSlideSlopeHandle.carInputSig.gearSignal==MDL_CAR_GEAR_Drive)
    {
        antiSlideSlopeHandle.directionCmd = 0;
    }
    else if(antiSlideSlopeHandle.carInputSig.gearSignal==MDL_CAR_GEAR_Reverse)
    {
        antiSlideSlopeHandle.directionCmd = 1;
    }
    else
    {
        ;
    }

    //根据VCU给定扭矩是否在怠速扭矩范围内,确认油门深度
    if((antiSlideSlopeHandle.trqRef > MDL_ANTI_SLIDE_SLOPE_IDLE_TRQ_JUDGE)&&\
        (antiSlideSlopeHandle.trqRef < -MDL_ANTI_SLIDE_SLOPE_IDLE_TRQ_JUDGE))
    {
        //油门有效
        antiSlideSlopeHandle.carInputSig.throttleDepth = MDL_ANTI_SLIDE_SLOPE_ACC_OR_BRAKE_ON;
    }
    else
    {
        //油门无效
        antiSlideSlopeHandle.carInputSig.throttleDepth = MDL_ANTI_SLIDE_SLOPE_ACC_OR_BRAKE_OFF;
    }

}

/*****************************************************************************************************//**
 * @brief Anti slide slope static handle
 *********************************************************************************************************
 * @param  [in, out]
 * @return nothing
 *********************************************************************************************************
 * @author
 * @date   09/10/2018
 ********************************************************************************************************/
void MDL_ANTI_Slide_Slope_StaticHandle(void)
{
    //进入防溜破标志位
    boolean enterSlideSlopeFlag = FALSE;

    //PWM使能,不使能则不进行防溜坡
    if(antiSlideSlopeHandle.pwmEnable == 1)
    {
        //判断油门深度,若有油门深度，则不进行防溜坡
        if(antiSlideSlopeHandle.carInputSig.throttleDepth == MDL_ANTI_SLIDE_SLOPE_ACC_OR_BRAKE_OFF)
        {
            //判断刹车是否有效，有效，不进入防溜坡
            if(antiSlideSlopeHandle.carInputSig.brakeDepth == MDL_ANTI_SLIDE_SLOPE_ACC_OR_BRAKE_OFF)
            {
                //D档
                if(antiSlideSlopeHandle.carInputSig.gearSignal == MDL_CAR_GEAR_Drive)
                {
                    //判断车辆动作方向与档位方向是否相反
                    if((antiSlideSlopeHandle.spdFedBack - antiSlideSlopeHandle.spdFedBackPrevious) < 0.0f)
                    {
                        antiSlideSlopeHandle.staticDGearCnt ++;
                        enterSlideSlopeFlag = TRUE;
                    }
                    else
                    {
                        antiSlideSlopeHandle.staticDGearCnt = 0;
                        //不进入防溜坡
                        antiSlideSlopeHandle.antiSlideSlopeMode = MdlAntiSlideSlopeModeNoEnter;                     //防溜坡状态为不进入防溜坡
                        antiSlideSlopeHandle.stateSlideSlopeMachine = MdlAntiSlideSlopeISMStop;                     //状态机进入停止状态，不进行防溜坡

                    }
                    //计数器满足条件，进入静态防溜坡
                    if(antiSlideSlopeHandle.staticDGearCnt >= MDL_ANTI_SLIDE_SLOPE_STATIC_ENTER_COUNT)
                    {
                        enterSlideSlopeFlag = TRUE;
                        antiSlideSlopeHandle.antiSlideSlopeMode = MdlAntiSlideSlopeModeStatic;                      //防溜坡状态为静态
                        antiSlideSlopeHandle.stateSlideSlopeMachine = MdlAntiSlideSlopeISMHandling;                 //状态机进入防溜坡处理
                        antiSlideSlopeHandle.spdSlideSlopeRef = MDL_ANTI_SLIDE_SLOPE_STATIC_SPEED_TARGET;           //设置静态防溜坡目标转速
                    }
                    else
                    {
                        ;
                    }

                }
                else if(antiSlideSlopeHandle.carInputSig.gearSignal == MDL_CAR_GEAR_Reverse)
                {
                    //判断车辆动作方向与档位方向是否相反
                    if((antiSlideSlopeHandle.spdFedBack - antiSlideSlopeHandle.spdFedBackPrevious) > 0.0f)
                    {
                        antiSlideSlopeHandle.staticRGearCnt ++;
                        enterSlideSlopeFlag = TRUE;
                    }
                    else
                    {
                        antiSlideSlopeHandle.staticRGearCnt = 0;
                        //不进入防溜坡
                        antiSlideSlopeHandle.antiSlideSlopeMode = MdlAntiSlideSlopeModeNoEnter;                     //防溜坡状态为不进入防溜坡
                        antiSlideSlopeHandle.stateSlideSlopeMachine = MdlAntiSlideSlopeISMStop;                     //状态机进入停止状态，不进行防溜坡

                    }
                    //计数器满足条件，进入静态防溜坡
                    if(antiSlideSlopeHandle.staticRGearCnt >= MDL_ANTI_SLIDE_SLOPE_STATIC_ENTER_COUNT)
                    {
                        enterSlideSlopeFlag = TRUE;
                        antiSlideSlopeHandle.antiSlideSlopeMode = MdlAntiSlideSlopeModeStatic;                      //防溜坡状态为静态
                        antiSlideSlopeHandle.stateSlideSlopeMachine = MdlAntiSlideSlopeISMHandling;                 //状态机进入防溜坡处理
                        antiSlideSlopeHandle.spdSlideSlopeRef = MDL_ANTI_SLIDE_SLOPE_STATIC_SPEED_TARGET;           //设置静态防溜坡目标转速
                        antiSlideSlopeHandle.trqOnEnterSlideSlope = antiSlideSlopeHandle.trqRef;                    //设置进入防溜坡上一周期的执行扭矩
                    }
                    else
                    {
                        ;
                    }

                }
                else
                {
                    ;
                }

            }//if(antiSlideSlopeHandle.carInputSig.brakeDepth == MDL_ANTI_SLIDE_SLOPE_ACC_OR_BRAKE_OFF)
            else
            {
                ;
            }

        }//if(antiSlideSlopeHandle.carInputSig.throttleDepth == MDL_ANTI_SLIDE_SLOPE_ACC_OR_BRAKE_OFF)
        else
        {
            ;
        }

    }//if(antiSlideSlopeHandle.pwmEnable == 1)
    else
    {
        ;
    }

    if(enterSlideSlopeFlag == FALSE)
    {
        //不进入防溜坡,且跳转到停止模式
        antiSlideSlopeHandle.antiSlideSlopeMode = MdlAntiSlideSlopeModeNoEnter;
        antiSlideSlopeHandle.stateSlideSlopeMachine = MdlAntiSlideSlopeISMStop;
    }
    else
    {
        ;
    }

}

/*****************************************************************************************************//**
 * @brief Anti slide slope Idling handle
 *********************************************************************************************************
 * @param  [in, out]
 * @return nothing
 *********************************************************************************************************
 * @author
 * @date   09/10/2018
 ********************************************************************************************************/
void MDL_ANTI_Slide_Slope_IdlingHandle(void)
{
    //进入防溜破标志位
    boolean enterSlideSlopeFlag = FALSE;

    //PWM使能,不使能则不进行防溜坡
    if(antiSlideSlopeHandle.pwmEnable == 1)
    {
        //判断油门深度,若有油门深度，则不进行防溜坡
        if(antiSlideSlopeHandle.carInputSig.throttleDepth == MDL_ANTI_SLIDE_SLOPE_ACC_OR_BRAKE_OFF)
        {
            //判断刹车是否有效，有效，不进入防溜坡
            if(antiSlideSlopeHandle.carInputSig.brakeDepth == MDL_ANTI_SLIDE_SLOPE_ACC_OR_BRAKE_OFF)
            {
                //判断转速是否在怠速范围内
                if((antiSlideSlopeHandle.spdFedBack <= MDL_ANTI_SLIDE_SLOPE_IDLING_SPEED)&&\
                        (antiSlideSlopeHandle.spdFedBack >= -MDL_ANTI_SLIDE_SLOPE_IDLING_SPEED))
                {
                    //判断转速是否减小
                    if((antiSlideSlopeHandle.spdFedBack - antiSlideSlopeHandle.spdFedBackPrevious) < 0.0f)
                    {
                        if((antiSlideSlopeHandle.spdFedBack <= MDL_ANTI_SLIDE_SLOPE_IDLING_SPEED_TARGET)&&\
                                (antiSlideSlopeHandle.spdFedBack >= -MDL_ANTI_SLIDE_SLOPE_IDLING_SPEED_TARGET))
                        {
                            antiSlideSlopeHandle.antiSlideSlopeMode = MdlAntiSlideSlopeModeIdling;
                            antiSlideSlopeHandle.stateSlideSlopeMachine = MdlAntiSlideSlopeISMHandling;
                            antiSlideSlopeHandle.spdSlideSlopeRef = MDL_ANTI_SLIDE_SLOPE_IDLING_SPEED_TARGET;       //设置目标转速
                            antiSlideSlopeHandle.trqOnEnterSlideSlope = antiSlideSlopeHandle.trqRef;                //设置进入防溜坡上一周期的执行扭矩
                        }
                        else
                        {
                            ;
                        }

                        enterSlideSlopeFlag = TRUE;
                    }
                    else
                    {
                        ;
                    }

                }
                else
                {
                    ;
                }

            }//if(antiSlideSlopeHandle.carInputSig.brakeDepth == MDL_ANTI_SLIDE_SLOPE_ACC_OR_BRAKE_OFF)
            else
            {
                ;
            }

        }//if(antiSlideSlopeHandle.carInputSig.throttleDepth == MDL_ANTI_SLIDE_SLOPE_ACC_OR_BRAKE_OFF)
        else
        {
            ;
        }

    }//if(antiSlideSlopeHandle.pwmEnable == 1)
    else
    {
        ;
    }

    if(enterSlideSlopeFlag == FALSE)
    {
        //不进入防溜坡,且跳转到停止模式
        antiSlideSlopeHandle.antiSlideSlopeMode = MdlAntiSlideSlopeModeNoEnter;
        antiSlideSlopeHandle.stateSlideSlopeMachine = MdlAntiSlideSlopeISMStop;
    }
    else
    {
        ;
    }

}

/*****************************************************************************************************//**
 * @brief Anti slide slope mode switch handle
 *********************************************************************************************************
 * @param  [in, out]
 * @return nothing
 *********************************************************************************************************
 * @author
 * @date   09/10/2018
 ********************************************************************************************************/
void MDL_ANTI_Slide_Slope_Switch(void)
{
    //转速环计数器
    static uint16 antiSldSlopeSpd_cnt = 0;
    static uint16 antiSldSlopeSpdStable_cnt = 0;
//  static sint16 speedTrqStepIn = 0;
//  static sint16 speedTrqStepOut = 0;
    static boolean spdLoopStableFlag = FALSE;
    static boolean antiSlideSlopeExit = FALSE;
    float32 trqout = 0.0f;
    float32 spdSlideSlopeRef = 0.0f;
    float32 spdFedBack = 0.0f;

    spdSlideSlopeRef = antiSlideSlopeHandle.spdSlideSlopeRef;
    spdFedBack = antiSlideSlopeHandle.spdFedBack;
//  speedTrqStepOut = (sint16)(antiSlideSlopeHandle.trqOnEnterSlideSlope * MDL_ANTI_SLIDE_SLOPE_RAMP_FACTOR);

    //转速环控制
    if(antiSldSlopeSpd_cnt >= 5)//与执行周期有关 50 20 10 5 2
    {
        antiSldSlopeSpd_cnt = 0;

        CTRL_PI_UPDATE(spd_anti_slide_pi, spdSlideSlopeRef, spdFedBack, trqout);

//      speedTrqStepIn = (sint16)trqout;
        antiSlideSlopeHandle.antiSlideSLopeTrqRef = trqout;
    }
    else
    {
        antiSldSlopeSpd_cnt++;
    }

    //斜坡+限幅
    /*speedTrqStepOut = MDL_ISM_ramp(speedTrqStepIn, speedTrqStepOut, MDL_ANTI_SLIDE_SLOPE_RAMP_STEP, \
            MDL_ANTI_SLIDE_SLOPE_DOWN_LIMIT, MDL_ANTI_SLIDE_SLOPE_UP_LIMIT);*/

    //PWM使能,不使能则退出防溜坡
    if(antiSlideSlopeHandle.pwmEnable == 1)
    {
        //判断刹车是否有效，有效，退出防溜坡
        if(antiSlideSlopeHandle.carInputSig.brakeDepth == MDL_ANTI_SLIDE_SLOPE_ACC_OR_BRAKE_OFF)
        {
            //实际转速稳定在某个范围内，计数器工作，满足条件，则认为转速环已经稳定
            if(((spdSlideSlopeRef - spdFedBack) <= MDL_ANTI_SLIDE_SLOPE_IDLING_SPEED_LOOP_DEVIATION)&&\
                ((spdSlideSlopeRef - spdFedBack) >= -MDL_ANTI_SLIDE_SLOPE_IDLING_SPEED_LOOP_DEVIATION))
            {
                antiSldSlopeSpdStable_cnt ++;
            }
            else
            {
                antiSldSlopeSpdStable_cnt = 0;

                spdLoopStableFlag = FALSE;
            }
            //转速环已稳定
            if(antiSldSlopeSpdStable_cnt >= MDL_ANTI_SLIDE_SLOPE_SPD_LOOP_STABLE_COUNT)
            {
                spdLoopStableFlag = TRUE;
            }
            else
            {
                ;
            }
            //如果此时转速环稳定，则比较VCU发出的扭矩
            if(spdLoopStableFlag == TRUE)
            {
                //VCU发出的扭矩大，则执行VCU扭矩,且退出防溜坡
                if(antiSlideSlopeHandle.antiSlideSLopeTrqRef < antiSlideSlopeHandle.trqRefDirect)
                {
                    antiSlideSlopeExit = TRUE;
                }
                else
                {
                    ;
                }
            }
            else
            {
                ;
            }

        }//if(antiSlideSlopeHandle.carInputSig.brakeDepth == MDL_ANTI_SLIDE_SLOPE_ACC_OR_BRAKE_OFF)
        else
        {
            //退出防溜坡
            antiSlideSlopeExit = TRUE;
        }

    }//if(antiSlideSlopeHandle.pwmEnable == 1)
    else
    {
        //退出防溜坡
        antiSlideSlopeExit = TRUE;
    }

    //退出防溜坡模式，则清掉控制量
    if(antiSlideSlopeExit == TRUE)
    {
        antiSldSlopeSpd_cnt = 0;
        antiSldSlopeSpdStable_cnt = 0;
        spdLoopStableFlag = FALSE;
        antiSlideSlopeHandle.antiSlideSLopeTrqRef = antiSlideSlopeHandle.trqRefDirect;
        antiSlideSlopeHandle.stateSlideSlopeMachine = MdlAntiSlideSlopeISMStop;
    }
    else
    {
        ;
    }

}

/*****************************************************************************************************//**
 * @brief Anti slide slope stop
 *********************************************************************************************************
 * @param  [in, out]
 * @return nothing
 *********************************************************************************************************
 * @author
 * @date   09/10/2018
 ********************************************************************************************************/
void MDL_ANTI_Slide_Slope_Stop(void)
{
    antiSlideSlopeHandle.stateSlideSlopeMachine = MdlAntiSlideSlopeISMIdle;
    antiSlideSlopeHandle.antiSlideSLopeTrqRef = antiSlideSlopeHandle.trqRefDirect,
    antiSlideSlopeHandle.antiSlideSlopeMode = MdlAntiSlideSlopeModeNoEnter;
    (void)RBA_DIAGLIB_MEMSET(&(antiSlideSlopeHandle.carInputSig), 0, sizeof(MDL_CAR_INPUT_SIGNAL_S));
    antiSlideSlopeHandle.direction = 0;
    antiSlideSlopeHandle.directionCmd = 0;
    antiSlideSlopeHandle.pwmEnable = FALSE;
    antiSlideSlopeHandle.spdFedBack = 0.0f;
    antiSlideSlopeHandle.spdFedBackPrevious = 0.0f;
    antiSlideSlopeHandle.spdSlideSlopeRef = 0.0f;
    antiSlideSlopeHandle.staticDGearCnt = 0;
    antiSlideSlopeHandle.staticRGearCnt = 0;
    antiSlideSlopeHandle.trqOnEnterSlideSlope = 0.0f;
    antiSlideSlopeHandle.trqRef = 0.0f;
    antiSlideSlopeHandle.trqRefDirect = 0.0f;

}

