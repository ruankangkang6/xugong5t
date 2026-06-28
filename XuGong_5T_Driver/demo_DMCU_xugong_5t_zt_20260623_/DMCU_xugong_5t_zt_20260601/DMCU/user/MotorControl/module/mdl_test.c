/*********************************************************************************************************//**
  * @file    mdl_test.c                                                                                       *
  * @author                                                                                               *
  * @brief   Module test source file.                                                                         *
  *************************************************************************************************************
                                                                                                              *
  ************************************************************************************************************/


/*************************************************************************************************************
 *                                  INCLUDE FILES
 ************************************************************************************************************/
#include "mdl_test.h"
#include "freq_adjust.h"
//#include "gate_drive.h"
#include "foc.h"
/*************************************************************************************************************
 *                                  PRIVATE DEFINES
 ************************************************************************************************************/

//执行周期
#define MDL_TEST_OPENLOOP_EXECUTE_FREQ                  1000//周期1ms
//电机极对数
#define MDL_TEST_OPENLOOP_MOTOR_POLES                   4//3
//旋变精度
#define MDL_TEST_OPENLOOP_RESOLVER_RESOLUTION           4095u//
//设定电机运行速度
#define MDL_TEST_OPENLOOP_VIRTUAL_ANGLE_ROTATION_SPEED  100u //RPM  20 500
//一转所花时间
#define MDL_TEST_OPENLOOP_VIRTUAL_ANGLE_ROTATION_TIME   60.0f/(MDL_TEST_OPENLOOP_VIRTUAL_ANGLE_ROTATION_SPEED \
                                                        * MDL_TEST_OPENLOOP_MOTOR_POLES) //秒s
//一转所花费运行的周期计数
#define MDL_TEST_OPENLOOP_VIRTUAL_ANGLE_ITERATIONS      ((float32)MDL_TEST_OPENLOOP_VIRTUAL_ANGLE_ROTATION_TIME\
                                                        * MDL_TEST_OPENLOOP_EXECUTE_FREQ)
//角度增量
#define MDL_TEST_OPENLOOP_VIRTUAL_ANGLE_INCREMENT       ((float32) MDL_TEST_OPENLOOP_RESOLVER_RESOLUTION)\
                                                    / ((float32) MDL_TEST_OPENLOOP_VIRTUAL_ANGLE_ITERATIONS)
//设定运行时间
#define MDL_TEST_OPENLOOP_RUNNING_TIME                  100u // 单位s
//运行时间计数
#define MDL_TEST_OPENLOOP_RUNNING_COUNTER               MDL_TEST_OPENLOOP_RUNNING_TIME*MDL_TEST_OPENLOOP_EXECUTE_FREQ // 单位s

//电流设置
#define MDL_TEST_OPENLOOP_MAX_CURRENT                   20u //Amps 50u

#define MDL_TEST_OPENLOOP_RAMP_TIME                     1.0f //seconds

#define MDL_TEST_OPENLOOP_RAMP_COUNT_MAX                (uint32) ((MDL_TEST_OPENLOOP_RAMP_TIME\
                                                    * ((float32) MDL_TEST_OPENLOOP_EXECUTE_FREQ)))
//电流步进
#define MDL_TEST_OPENLOOP_CURRENT_ITERATOR_STEP         (float32)( ((float32) MDL_TEST_OPENLOOP_MAX_CURRENT)\
                                                        / ((float32) MDL_TEST_OPENLOOP_RAMP_COUNT_MAX))

#define MDL_IF_VF_MODE_VHOOSE                           0U  //0:IF 1:VF
/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES
 ************************************************************************************************************/


/*************************************************************************************************************
 *                                  PRIVATE VARIABLES
 ************************************************************************************************************/


/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION
 ************************************************************************************************************/
MDL_TestOpenLoop_Ctrl_S temp_ctrl = {0};

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION
 ************************************************************************************************************/


/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DEFINITION
 ************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief   V/F I/F 测试                                                                                   *
 * @details                                                                                                  *
 *************************************************************************************************************
 * @param  [in]            adcModule - ADC module index                                                      *
 * @return No return value.                                                                                  *
 *************************************************************************************************************
 * @exception No exceptions.                                                                                 *
 *************************************************************************************************************
 * @author                                                                                                   *
 * @date   2019-06-07                                                                                        *
 *************************************************************************************************************/
MDL_TestOpenLoop_Ctrl_S MDL_TEST_IfOrVfCtrl(void)
{
    static MDL_TestOpenLoop_stateMachine_E openLoopStateMachine = MdlOpenLoopCalSMIdle;
//  FOC_feedback_S focFeedBack;
    MDL_TestOpenLoop_Ctrl_S ctrl_Require;

    static float32 virtualAngleIterator = 0.0f;
    static float32 currentSet = 0.0f;
    static float32 currentSetid = 0.0f;
    static uint32 runningCntid = 0;
    static uint32 runningCnt = 0;
    static uint32 thm = 0;

//  focFeedBack = FOC_getFeedback();

    switch(openLoopStateMachine)
    {
        case MdlOpenLoopCalSMIdle:
            virtualAngleIterator = 0.0f;
            currentSet = 0.0f;
            thm = 0;
            //电流叠加
            if(currentSetid < MDL_TEST_OPENLOOP_MAX_CURRENT)
            {
                currentSetid += 0.1f;
            }
            else
            {
                currentSetid = MDL_TEST_OPENLOOP_MAX_CURRENT;

                if(runningCntid > 1000)
                {
                    //状态切换
                    openLoopStateMachine = MdlOpenLoopCalSMTResume;

                    runningCntid = 1001;
                }
                else
                {
                    runningCntid++;
                }
            }
            break;
        case MdlOpenLoopCalSMTResume:
            virtualAngleIterator = 0.0f;
            currentSet = 0.0f;
            thm = 0;
            //电流叠加
            if(currentSetid > 0)
            {
                currentSetid -= 0.1f;
            }
            else
            {
                currentSetid = 0.0f;
                //状态切换
                openLoopStateMachine = MdlOpenLoopSMRampUp;
            }
            break;
        case MdlOpenLoopSMRampUp:
            //电流叠加
            if(currentSet < MDL_TEST_OPENLOOP_MAX_CURRENT)
            {
                currentSet += MDL_TEST_OPENLOOP_CURRENT_ITERATOR_STEP;
            }
            else
            {
                currentSet = MDL_TEST_OPENLOOP_MAX_CURRENT;
                //状态切换
                openLoopStateMachine = MdlOpenLoopSMSpinning;

            }
            break;
        case MdlOpenLoopSMSpinning:
            if(runningCnt < MDL_TEST_OPENLOOP_RUNNING_COUNTER)
            {
                //角度叠加
                thm = (uint16) virtualAngleIterator;
                thm &= MDL_TEST_OPENLOOP_RESOLVER_RESOLUTION;
                //角度增量
                virtualAngleIterator += MDL_TEST_OPENLOOP_VIRTUAL_ANGLE_INCREMENT;

                if(virtualAngleIterator >= 4095.0f)
                {
                    virtualAngleIterator = 0.0f;
                }
                else
                {
                    ;
                }
                runningCnt ++;
            }
            else
            {
                runningCnt = 0;
                //状态切换
                openLoopStateMachine = MdlOpenLoopSMRampDown;
            }
            break;
        case MdlOpenLoopSMRampDown:
            //电流减
            if(currentSet > 0.0f)
            {
                currentSet -= MDL_TEST_OPENLOOP_CURRENT_ITERATOR_STEP;
            }
            else
            {
                currentSet = 0.0f;
                //状态切换
                openLoopStateMachine = MdlOpenLoopSMStopped;

            }
            break;
        case MdlOpenLoopSMStopped:

            currentSet = 0.0f;
            virtualAngleIterator = 0.0f;
            //状态保持
            openLoopStateMachine = MdlOpenLoopSMStopped;
            break;

    }

    #if MDL_IF_VF_MODE_VHOOSE == 0
    ctrl_Require.iq_req = currentSet;
    ctrl_Require.id_req = currentSetid;
    ctrl_Require.mode = 0;
    #else if MDL_IF_VF_MODE_VHOOSE == 1
    ctrl_Require.uq_req = currentSet;
    ctrl_Require.ud_req = currentSetid;
    ctrl_Require.mode = 1;
    #endif
    ctrl_Require.thm_req = thm;

    return ctrl_Require;
}
