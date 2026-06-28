/*****************************************************************************************************//**
 * @file     mdl_angle_calspdloop.c
 * @author   
 * @brief    mdl_angle_cal header file
 ********************************************************************************************************/

/*********************************************************************************************************
 *                       INCLUDE FILES
 ********************************************************************************************************/
#include "mdl_angle_calspdloop.h"
#include "pi_parameter.h"
#include "mdl_ism.h"
#include "foc.h"

/*********************************************************************************************************
 *                       PRIVATE DEFINES
 ********************************************************************************************************/
#define MDL_ANGLE_CAL_SPD_LOOP_CURRENT_ROUGH_ESTIMATE_ITERATOR_STEP 1                   // 1A/1ms
#define MDL_ANGLE_CAL_SPD_LOOP_CURRENT_ROUGH_ESTIMATE_ITERATOR_MAX  50                  // 直流制动50A
#define MDL_ANGLE_CAL_SPD_LOOP_CURRENT_ROUGH_ESTIMATE_CNT           500                 // 延时100ms进行采样
#define MDL_ANGLE_CAL_SPD_LOOP_CURRENT_ROUGH_SAMPLE_CNT             16                  // 粗略估算采样数
#define MDL_ANGLE_CAL_SPD_LOOP_CURRENT_ROUGH_SHIFTING_NUMBER        4                   // 移位数
//转速环斜率步进
#define MDL_ANGLE_CAL_SPD_LOOP_SPEED_ROUGH_ESTIMATE_ITERATOR_STEP   1
#define MDL_ANGLE_CAL_SPD_LOOP_SPEED_ROUGH_ESTIMATE                 52.359877 * 10      // 转速500rpm rad/s
#define MDL_ANGLE_CAL_SPD_LOOP_SPEED_HIGH_LIMIT_ROUGH_ESTIMATE      1000
#define MDL_ANGLE_CAL_SPD_LOOP_SPEED_ROUGH_ESTIMATE_ITERATOR_TIME   1500                // 600个周期后采集iq电流
#define MDL_ANGLE_CAL_SPD_LOOP_SPEED_ROUGH_SAMPLE_IQ_TIME           2000                // 延时60个周期后，采集1000次IQ电流，并求取平均值作为I_REF
//得到IREF后注入Id电流
#define MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_ITERATOR_STEP   1                   // 1a
#define MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_MAX             150                 // 100
#define MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_LIMIT           200                 // 200
#define MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_RAMP_TIME       200                 // 200
#define MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_DECREASE_TIME   300                 // 300
#define MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_WAIT_TIME       3000                // 200ms
//降转速环等待时间
#define MDL_ANGLE_CAL_SPD_LOOP_SPEED_DOWN_WAIT_TIME                 1000                // 1000
//电流误差计数
#define MDL_ANGLE_CAL_SPD_LOOP_SPEED_ERR_COUNT                      4000                // 4秒
//辨识总得时间不超过10s
#define MDL_ANGLE_CAL_SPD_LOOP_SPEED_IDENTIFY_TIME                  10000               // 10秒

/*********************************************************************************************************
 *                       PRIVATE DATA TYPES
 ********************************************************************************************************/


/*********************************************************************************************************
 *                       PRIVATE VARIABLES
 ********************************************************************************************************/
MDL_ANGLE_CAL_SPD_LOOP_commutationAngle_S angleOffsetHandle = {
        .stateSpdLoopMachine = MdlAngleCalSpdLoopSMIdle,
        .id_buffer = 0.0f,
        .iq_output = 0.0f,
        .resolverValue = 0,
        .resolverValueAver = 0,
        .resoverValueSum = 0,
        .spd_buffer = 0,
        .iREF = 0.0f,
        .angleOffsetIdentify = 0
};

/*********************************************************************************************************
 *                       GLOBAL VARIABLES DEFINITION
 ********************************************************************************************************/
//通讯输出辨识零位值
uint16 angleOffsetSpdLoop = 0;
//零位粗辨识
uint16 angleOffsetRoughEstimate = 0;
//零位粗辨识完成标志位
uint8 roughEstimateFinishFlag = 0;
//零位转速环辨识开始标志位
uint8 spdLoopEstimateStartFlag = 0;
//编译通过
uint16 angleOffsetBuffer = 0;
/*********************************************************************************************************
 *                       PRIVATE FUNCTIONS DECLARATION
 ********************************************************************************************************/
static void MDL_ANGLE_CAL_SPD_LOOP_rampUpId(void);
static void MDL_ANGLE_CAL_SPD_LOOP_updateCtrlValue(MDL_ANGLE_CAL_SPD_LOOP_outPutCtrl_S * ctrlValue);
static void MDL_ANGLE_CAL_SPD_LOOP_calAngleOffset(FOC_feedback_S * fbValue);
static void MDL_ANGLE_CAL_SPD_LOOP_decreaseId(void);
static void MDL_ANGLE_CAL_SPD_LOOP_sampleIq(FOC_feedback_S * fbValue);
static void MDL_ANGLE_CAL_SPD_LOOP_SpdDown(FOC_feedback_S * fbValue);
static void MDL_ANGLE_CAL_SPD_LOOP_ResetOutPut(void);

/*********************************************************************************************************
 *                       PUBLIC FUNCTIONS DEFINITION
 ********************************************************************************************************/
/*****************************************************************************************************//**
 * @brief determine commutation angle offset handle
 *********************************************************************************************************
 * @param  [in, out]    none
 * @return nothing
 *********************************************************************************************************
 * @author 
 * @date   09/10/2018
 ********************************************************************************************************/
MDL_ANGLE_CAL_SPD_LOOP_outPutCtrl_S * MDL_ANGLE_Offset_SpdLoop(void)
{
    static MDL_ANGLE_CAL_SPD_LOOP_outPutCtrl_S angleHandleOut = {0};
    FOC_feedback_S* feedBack;
    static uint16 roughEstimateCnt = 0;

    feedBack = FOC_getFeedbackPointer();

    //转速环辨识零位状态机
    switch(angleOffsetHandle.stateSpdLoopMachine)
    {
        case MdlAngleCalSpdLoopSMIdle:
            MDL_ANGLE_CAL_SPD_LOOP_ResetOutPut();
            angleOffsetHandle.stateSpdLoopMachine = MdlAngleCalSpdLoopSMRampCurrent;
        break;
        case MdlAngleCalSpdLoopSMRampCurrent:
            //增加Id电流
            MDL_ANGLE_CAL_SPD_LOOP_rampUpId();
        break;
        case MdlAngleCalSpdLoopSMRoughEstimate:
            if(roughEstimateCnt >= MDL_ANGLE_CAL_SPD_LOOP_CURRENT_ROUGH_ESTIMATE_CNT)
            {
                roughEstimateCnt = MDL_ANGLE_CAL_SPD_LOOP_CURRENT_ROUGH_ESTIMATE_CNT;

                MDL_ANGLE_CAL_SPD_LOOP_calAngleOffset(feedBack);
            }
            else
            {
                roughEstimateCnt++;
            }
        break;
        case MdlAngleCalSpdLoopSMDecreaseCurrent:
            //减小Id电流
            MDL_ANGLE_CAL_SPD_LOOP_decreaseId();
        break;
        case MdlAngleCalSpdLoopSMSpdLoop:
            MDL_ANGLE_CAL_SPD_LOOP_sampleIq(feedBack);
        break;
        case MdlAngleCalSpdLoopSMSpdLoopDown:
            MDL_ANGLE_CAL_SPD_LOOP_SpdDown(feedBack);
        break;
        case MdlAngleCalSpdLoopSMFinished:
            MDL_ANGLE_CAL_SPD_LOOP_ResetOutPut();
            angleHandleOut.calibrateFinish = TRUE;
            angleOffsetHandle.stateSpdLoopMachine = MdlAngleCalSpdLoopSMFinished;
        break;
        default:
            MDL_ANGLE_CAL_SPD_LOOP_ResetOutPut();
        break;

    }

    //更新控制值
    MDL_ANGLE_CAL_SPD_LOOP_updateCtrlValue(&angleHandleOut);

    return &angleHandleOut;
}

/*****************************************************************************************************//**
 * @brief  Ramps up current throttle reference.
 *********************************************************************************************************
 * @param  [in] none
 * @return nothing.
 *********************************************************************************************************
 * @author 
 * @date   2018-09-07
 ********************************************************************************************************/
static void MDL_ANGLE_CAL_SPD_LOOP_rampUpId(void)
{
    if((angleOffsetHandle.id_buffer + MDL_ANGLE_CAL_SPD_LOOP_CURRENT_ROUGH_ESTIMATE_ITERATOR_STEP)\
            < (float32)MDL_ANGLE_CAL_SPD_LOOP_CURRENT_ROUGH_ESTIMATE_ITERATOR_MAX)//(float32)
    {
        //ramp up current reference
        angleOffsetHandle.id_buffer += MDL_ANGLE_CAL_SPD_LOOP_CURRENT_ROUGH_ESTIMATE_ITERATOR_STEP;
    }
    else
    {
        angleOffsetHandle.id_buffer = (float32)MDL_ANGLE_CAL_SPD_LOOP_CURRENT_ROUGH_ESTIMATE_ITERATOR_MAX;
        //change state machine
        angleOffsetHandle.stateSpdLoopMachine = MdlAngleCalSpdLoopSMRoughEstimate;
    }

}

/*****************************************************************************************************//**
 * @brief  update control value.
 *********************************************************************************************************
 * @param  [in,out]         *ctrlValue - MDL_ANGLE_CAL_SPD_LOOP_outPutCtrl_S.
 * @return nothing.
 *********************************************************************************************************
 * @author 
 * @date   2018-09-07
 ********************************************************************************************************/
static void MDL_ANGLE_CAL_SPD_LOOP_updateCtrlValue(MDL_ANGLE_CAL_SPD_LOOP_outPutCtrl_S * ctrlValue)
{
    ctrlValue->is_ref_d = angleOffsetHandle.id_buffer;
    ctrlValue->is_ref_q = angleOffsetHandle.iq_output;
    ctrlValue->th_m = 0;
    ctrlValue->w_m = 0.0f;

}

/*****************************************************************************************************//**
 * @brief  measure and calculate zero point value.
 *********************************************************************************************************
 * @param  [in,out]         *fbValue - foc feedback value.
 * @return nothing.
 *********************************************************************************************************
 * @author 
 * @date   2018-09-07
 ********************************************************************************************************/
static void MDL_ANGLE_CAL_SPD_LOOP_calAngleOffset(FOC_feedback_S * fbValue)
{
    static uint16 sampleCnt = 0;

    if(sampleCnt < MDL_ANGLE_CAL_SPD_LOOP_CURRENT_ROUGH_SAMPLE_CNT)
    {
        angleOffsetHandle.resolverValue = fbValue->thm;
        angleOffsetHandle.resoverValueSum += angleOffsetHandle.resolverValue;
        sampleCnt ++;
    }
    else
    {
        angleOffsetHandle.resolverValueAver = angleOffsetHandle.resoverValueSum >> MDL_ANGLE_CAL_SPD_LOOP_CURRENT_ROUGH_SHIFTING_NUMBER;
        angleOffsetSpdLoop = angleOffsetHandle.resolverValueAver;
        angleOffsetRoughEstimate = angleOffsetHandle.resolverValueAver;
//      roughEstimateFinishFlag = 1;
        angleOffsetHandle.stateSpdLoopMachine = MdlAngleCalSpdLoopSMDecreaseCurrent;
    }

}

/*****************************************************************************************************//**
 * @brief  decrease current throttle reference to 0.
 *********************************************************************************************************
 * @param  [in,out]   none
 * @return nothing.
 *********************************************************************************************************
 * @author 
 * @date   2018-09-07
 ********************************************************************************************************/
static void MDL_ANGLE_CAL_SPD_LOOP_decreaseId(void)
{
    static uint16 delayCnt = 0;
    static uint16 delayCnt1 = 0;

    if((angleOffsetHandle.id_buffer - MDL_ANGLE_CAL_SPD_LOOP_CURRENT_ROUGH_ESTIMATE_ITERATOR_STEP)\
            > (float32)0)//(float32)
    {
        //ramp up current reference
        angleOffsetHandle.id_buffer -= MDL_ANGLE_CAL_SPD_LOOP_CURRENT_ROUGH_ESTIMATE_ITERATOR_STEP;
    }
    else
    {
        angleOffsetHandle.id_buffer = (float32)0;
        //change state machine
        //延时100周期
        if(delayCnt >= 100)
        {
            roughEstimateFinishFlag = 1;//应等待Id电流完全变0，在进行零位粗略赋值

            if(delayCnt1 >= 100)
            {
                spdLoopEstimateStartFlag = 1;
                angleOffsetHandle.stateSpdLoopMachine = MdlAngleCalSpdLoopSMSpdLoop;
            }
            else
            {
                delayCnt1++;
            }

        }
        else
        {
            delayCnt++;
        }
    }
}

/*****************************************************************************************************//**
 * @brief  speed loop to sample iq current.
 *********************************************************************************************************
 * @param  [in]         *fbValue - FOC_feedback_S.
 * @return nothing.
 *********************************************************************************************************
 * @author 
 * @date   2018-09-07
 ********************************************************************************************************/
static void MDL_ANGLE_CAL_SPD_LOOP_sampleIq(FOC_feedback_S * fbValue)
{
    static uint16 spd_out = 0;
    float32 spdPiOut;
    float32 iq_out;
    float32 angleCommunate;
    static uint16 spd_loop_cnt = 0;
    static uint16 sampleIqCnt = 0;
    static uint8 iRefSampleFlag = 0;
    static sint16 id_out;
    //w_m_angleoffset_pi.A = 1.58138,
    //w_m_angleoffset_pi.B = 0.015584
    static sint16 iq_bufferOut = 0;
    static uint16 delayCnt = 0;
    static uint16 delayCnt1 = 0;
    static float32 angleOffsetBuffer = 0.0f;
    static uint16 judgeCnt = 0;
    float32 iErr = 0.0f;
    static uint8 angleOffsetFinishFlag = 0;
    static uint8 currentRampUpFinishFlag = 0;
    static uint16 rampUpCurrentCnt = 0;
    static uint16 decreaseCurrentCnt = 0;

    spd_out = MDL_ISM_ramp(MDL_ANGLE_CAL_SPD_LOOP_SPEED_ROUGH_ESTIMATE,spd_out,MDL_ANGLE_CAL_SPD_LOOP_SPEED_ROUGH_ESTIMATE_ITERATOR_STEP,\
            -MDL_ANGLE_CAL_SPD_LOOP_SPEED_HIGH_LIMIT_ROUGH_ESTIMATE,MDL_ANGLE_CAL_SPD_LOOP_SPEED_HIGH_LIMIT_ROUGH_ESTIMATE);

    spdPiOut = (float32)spd_out * 0.1f;
//  w_m_angleoffset_pi.A = 0.5000;

    CTRL_PI_UPDATE(w_m_angleoffset_pi, spdPiOut, fbValue->midSlowSpeed, iq_out);//fbValue->speedToVCU,

//  iq_bufferOut = MDL_ISM_ramp((sint16)iq_out,iq_bufferOut,1,-50,50);

    angleOffsetHandle.iq_output = iq_out;

    angleOffsetHandle.iq_sample_filter = MDL_LOWPASS_FLT_Update(fbValue->iqMeas,&i_q_angleoffset_flt);

    if(spd_loop_cnt >= MDL_ANGLE_CAL_SPD_LOOP_SPEED_ROUGH_ESTIMATE_ITERATOR_TIME)
    {
        spd_loop_cnt = MDL_ANGLE_CAL_SPD_LOOP_SPEED_ROUGH_ESTIMATE_ITERATOR_TIME;

        if(iRefSampleFlag == 0)
        {
            if(sampleIqCnt < MDL_ANGLE_CAL_SPD_LOOP_SPEED_ROUGH_SAMPLE_IQ_TIME)
            {
                angleOffsetHandle.iq_sample_sum += angleOffsetHandle.iq_sample_filter;
                sampleIqCnt++;
            }
            else
            {
                angleOffsetHandle.iq_sample_aver = angleOffsetHandle.iq_sample_sum * 0.0005;
                angleOffsetHandle.iREF = angleOffsetHandle.iq_sample_aver;
                iRefSampleFlag = 1;
                angleOffsetBuffer = angleOffsetRoughEstimate;
                //angleOffsetHandle.stateSpdLoopMachine = MdlAngleCalSpdLoopSMSpdLoop;

            }
        }
        else
        {
            if(currentRampUpFinishFlag == 0)
            {
                //注入Id电流
                id_out = MDL_ISM_ramp(MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_MAX,id_out,MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_ITERATOR_STEP,\
                        -MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_LIMIT,MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_LIMIT);

                angleOffsetHandle.id_buffer = id_out;

                if(rampUpCurrentCnt >= MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_RAMP_TIME)
                {
                    currentRampUpFinishFlag = 1;
                    rampUpCurrentCnt = MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_RAMP_TIME;
                }
                else
                {
                    rampUpCurrentCnt++;
                }
            }
            else
            {;}

            //i_q_filter_pi.A = 0.186029
            i_q_filter_pi.A = 0.01;

            if(angleOffsetFinishFlag == 0)
            {
                if(delayCnt1>=MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_WAIT_TIME)
                {
                    CTRL_P_UPDATE(i_q_filter_pi,angleOffsetHandle.iREF,angleOffsetHandle.iq_sample_filter,angleCommunate);

                    angleOffsetBuffer += angleCommunate;

                    angleOffsetRoughEstimate = angleOffsetBuffer;

                    angleOffsetSpdLoop = angleOffsetRoughEstimate;

                    delayCnt1 = MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_WAIT_TIME;
                }
                else
                {
                    delayCnt1++;
                }
            }
            else
            {
                ;
            }

            //若angleOffsetHandle.iREF与angleOffsetHandle.iq_sample_filter误差小于0.5A 2s即可认为辨识完成
            iErr = angleOffsetHandle.iREF - angleOffsetHandle.iq_sample_filter;
            if((iErr < 0.50f)&&(iErr > -0.50f))
            {
                judgeCnt++;
            }
            else
            {
                judgeCnt = 0;
            }

            if(judgeCnt >= MDL_ANGLE_CAL_SPD_LOOP_SPEED_ERR_COUNT)
            {
                judgeCnt = MDL_ANGLE_CAL_SPD_LOOP_SPEED_ERR_COUNT;
                angleOffsetFinishFlag = 1;
            }
            else
            {;}

            if((delayCnt >= MDL_ANGLE_CAL_SPD_LOOP_SPEED_IDENTIFY_TIME)||(angleOffsetFinishFlag == 1))//if((delayCnt > 10000)||(angleOffsetFinishFlag == 1))
            {
                delayCnt = MDL_ANGLE_CAL_SPD_LOOP_SPEED_IDENTIFY_TIME;

                angleOffsetHandle.angleOffsetIdentify = angleOffsetSpdLoop;

                //降Id电流为0
                id_out = MDL_ISM_ramp(0,id_out,MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_ITERATOR_STEP,\
                        -MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_LIMIT,MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_LIMIT);

                angleOffsetHandle.id_buffer = id_out;

                if(decreaseCurrentCnt >= MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_DECREASE_TIME)
                {
                    //此时id电流降到0，需停止转速环
                    decreaseCurrentCnt = MDL_ANGLE_CAL_SPD_LOOP_SPEED_CURRENT_INJECT_DECREASE_TIME;

                    angleOffsetHandle.stateSpdLoopMachine = MdlAngleCalSpdLoopSMSpdLoopDown;

                }
                else
                {
                    decreaseCurrentCnt++;
                }

            }
            else
            {
                delayCnt++;//delayCnt++
            }
        }

    }
    else
    {
        spd_loop_cnt++;
    }
}

/*****************************************************************************************************//**
 * @brief  speed down to 0.
 *********************************************************************************************************
 * @param  [in]         *fbValue - FOC_feedback_S.
 * @return nothing.
 *********************************************************************************************************
 * @author 
 * @date   2018-09-07
 ********************************************************************************************************/
static void MDL_ANGLE_CAL_SPD_LOOP_SpdDown(FOC_feedback_S * fbValue)
{
    static uint16 spd_out = MDL_ANGLE_CAL_SPD_LOOP_SPEED_ROUGH_ESTIMATE;
    float32 spdPiOut;
    float32 iq_out;
    static uint16 spdDownCnt = 0;

    spd_out = MDL_ISM_ramp(0,spd_out,MDL_ANGLE_CAL_SPD_LOOP_SPEED_ROUGH_ESTIMATE_ITERATOR_STEP,\
            -MDL_ANGLE_CAL_SPD_LOOP_SPEED_HIGH_LIMIT_ROUGH_ESTIMATE,MDL_ANGLE_CAL_SPD_LOOP_SPEED_HIGH_LIMIT_ROUGH_ESTIMATE);

    spdPiOut = (float32)spd_out * 0.1f;
//  w_m_angleoffset_pi.A = 0.5000;

    CTRL_PI_UPDATE(w_m_angleoffset_pi, spdPiOut, fbValue->midSlowSpeed, iq_out);//fbValue->speedToVCU,

    angleOffsetHandle.iq_output = iq_out;

    if(spdDownCnt >= MDL_ANGLE_CAL_SPD_LOOP_SPEED_DOWN_WAIT_TIME)
    {
        spdDownCnt = MDL_ANGLE_CAL_SPD_LOOP_SPEED_DOWN_WAIT_TIME;

        angleOffsetHandle.stateSpdLoopMachine = MdlAngleCalSpdLoopSMFinished;
    }
    else
    {
        spdDownCnt++;
    }
}

/*****************************************************************************************************//**
 * @brief  reset angleOffsetHandle and .
 *********************************************************************************************************
 * @param  [in,out]         none.
 * @return nothing.
 *********************************************************************************************************
 * @author 
 * @date   2018-09-07
 ********************************************************************************************************/
static void MDL_ANGLE_CAL_SPD_LOOP_ResetOutPut(void)
{
    angleOffsetHandle.id_buffer = 0.0f;
    angleOffsetHandle.iq_output = 0.0f;
}

/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
















