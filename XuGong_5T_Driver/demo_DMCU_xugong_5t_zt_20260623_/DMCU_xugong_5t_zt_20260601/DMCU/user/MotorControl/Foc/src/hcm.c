/*********************************************************************************************************//**
 * @file    hcm.h                                                                                            *
 * @author                                                                                                   *
 * @brief   Hall Current Measurement (HCM) header file.                                                      *
 * @details This file provides support for 3-phase current measurement and calibration using HALL sensors.   *
 *************************************************************************************************************
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "boardinterface.h"

#include "hcm.h"
#include "cfg_motor.h"
#include "utils.h"
#include <string.h>
//#include "rba_DiagLib_MemUtils.h"
//#include "Rte_IOHwAb.h"
//#include "Reg_eSys_ADCDigv2.h"
//#include "Reg_Macros.h"
//#include "Adc.h"

/*************************************************************************************************************
 *                                  PRIVATE DEFINES                                                          *
 *************************************************************************************************************/
#define HCM_DUMMY_VALUE_INDEX     (0xFFu)
#define HCM_CURRENT_A_INDEX       (0u)
#define HCM_CURRENT_B_INDEX       (1u)
#define HCM_CURRENT_C_INDEX       (2u)

//#define HCM_PHASE_SAMPLE_COUNT    (1u)                          //!< Current sample count (6u)
#define HCM_PHASE_COUNT_EXCLUDE_MINMAX    (4u)                  //!< 除去最大值和最小值的采样数量
#define HCM_MAX_CURRENT           CFG_HCM_MAX_CURRENT           //!< MAX measurable current
#define HCM_MIN_CURRENT           (-HCM_MAX_CURRENT)           //!< MIN measurable current
#define HCM_ZERO_CURRENT          (2047.5)                     //!< Raw ADC reading that corresponds to 0A
#define HCM_DIRECTION_INVERSE       FALSE                      //!< 电流霍尔逆向

//! Macro used to transform HCM value to value in Amperes
#define HCM_VALUE_TO_AMP          (HCM_MAX_CURRENT / (float) HCM_ZERO_CURRENT)

//!大于50A报电流零飘故障
#define HCM_OVER_OFFSET_AMPVALUE  (uint16) (50.0f / HCM_VALUE_TO_AMP)

//!电压采样的参数
#define voltage_DUMMY_VALUE_INDEX     (0xFFu)
#define ADC_VCC                       (5.0f)                //!< VCC reference (Volts)
#define ADC_RES                       (4095u)               //!< External ADC resolution = 2^12
#define DC_VOL_DIV_GAIN               (0.146972369f)           //!< Voltage divider gain (V_in =  (Vdc采样/4082.715)*1000)
//#define ADC_INA_GAIN                  (1.0494f)           //!< Instrumentation amplifier gain = 1 + (49.4k / 1M) = 1.0494

/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES                                                       *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE VARIABLES                                                        *
 *************************************************************************************************************/
static HCM_phaseCurrents_S HCM_phaseCurrents = { 0 };
static HCM_calibration_S   HCM_calibration   = { 0 };
//移植电压采样代码
static DC_voltage_S        DCVoltage = { 0 };
//相电流零飘过大故障
static HCM_calib_errs_U    HCM_calibration_errs  = { 0 };
/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION                                              *
 *************************************************************************************************************/
uint16 HCM_currentASampleStore[6] = { 0u };
uint16 HCM_currentBSampleStore[6] = { 0u };
uint16 HCM_currentCSampleStore[6] = { 0u };

uint16 HCM_currentARead[6] = { 0u };
uint16 HCM_currentBRead[6] = { 0u };
uint16 HCM_currentCRead[6] = { 0u };

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION                                            *
 *************************************************************************************************************/
void HCM_storeFreshValues(const uint16 freshValues[]);

/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DEFINITION                                              *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief Function used to update the current values for the control algorithm.
 *************************************************************************************************************
 * @param  [out]           *err - pointer to error handling parameter
 * @return No return value.
 *************************************************************************************************************
 * @exception ERR_FAIL - unexpected value was processed
 *************************************************************************************************************
 * @author 
 * @date   2018-12-03
 ************************************************************************************************************/
#pragma CODE_SECTION(HCM_update, ".TI.ramfunc");
void HCM_update(ERR_E *err)
{
    ERR_E errLocal=ERR_OK;

    static uint16 currentU = 0;
    static uint16 currentV = 0;
    static uint16 currentW = 0;
    static uint16 dcVolt;
//    uint8  currentSampleCount[HCM_PHASE_COUNT] = { 0u };
    uint16 currentSampleFreash[HCM_PHASE_COUNT]   = { 0u };
//    uint32 currentSampleSum[HCM_PHASE_COUNT]   = { 0u };

    //清除电流及母线电压采样fresh标志位
    HCM_phaseCurrents.fresh = FALSE;
    DCVoltage.fresh = FALSE;

    // UVW相电流采样
    (void) SwsGet_AI_U_CUR(&currentU);
    // //currentU = (uint16)((REG_READ32(ADC_ICDRX_REG(ADC_12BIT_2_BASEADDR, 50)) & 0x0FFF));
    (void) SwsGet_AI_V_CUR(&currentV);
    // //currentV = (uint16)((REG_READ32(ADC_ICDRX_REG(ADC_12BIT_1_BASEADDR, 26)) & 0x0FFF));
    (void) SwsGet_AI_W_CUR(&currentW);
    // //currentW = (uint16)((REG_READ32(ADC_ICDRX_REG(ADC_12BIT_0_BASEADDR, 8)) & 0x0FFF));
    // //母线电压采样
    (void) SwsGet_AI_VDC_M(&dcVolt);
    // //dcVolt = (uint16)((REG_READ32(ADC_ICDRX_REG(ADC_12BIT_B0_BASEADDR, 44)) & 0x0FFF));

    // 相电流
    // uint16 currentUMax = 0;
    // uint16 currentUMin = 0;
    // uint16 currentVMax = 0;
    // uint16 currentVMin = 0;
    // uint16 currentWMax = 0;
    // uint16 currentWMin = 0;
    // for(uint8 i=0;i<HCM_PHASE_SAMPLE_COUNT;i++)
    // {
    //     //求出采样最小值和最小值
    //     currentSampleCount[HCM_CURRENT_A_INDEX] ++;
    //     currentSampleSum[HCM_CURRENT_A_INDEX] += HCM_currentASampleStore[i];
    //     // if(HCM_currentASampleStore[i] > currentUMax)
    //     // {
    //     //     currentUMax = HCM_currentASampleStore[i];
    //     // }
    //     // else{;}
    //     // if(HCM_currentASampleStore[i] < currentUMin)
    //     // {
    //     //     currentUMin = HCM_currentASampleStore[i];
    //     // }
    //     // else{;}
    //     HCM_currentASampleStore[i] =  0;

    //     currentSampleCount[HCM_CURRENT_B_INDEX] ++;
    //     currentSampleSum[HCM_CURRENT_B_INDEX] += HCM_currentBSampleStore[i];
    //     // if(HCM_currentBSampleStore[i] > currentVMax)
    //     // {
    //     //     currentVMax = HCM_currentBSampleStore[i];
    //     // }
    //     // else{;}
    //     // if(HCM_currentBSampleStore[i] < currentVMin)
    //     // {
    //     //     currentVMin = HCM_currentBSampleStore[i];
    //     // }
    //     // else{;}
    //     HCM_currentBSampleStore[i] = 0;

    //     currentSampleCount[HCM_CURRENT_C_INDEX] ++;
    //     currentSampleSum[HCM_CURRENT_C_INDEX] += HCM_currentCSampleStore[i];
    //     // if(HCM_currentCSampleStore[i] > currentWMax)
    //     // {
    //     //     currentWMax = HCM_currentCSampleStore[i];
    //     // }
    //     // else{;}
    //     // if(HCM_currentCSampleStore[i] < currentWMin)
    //     // {
    //     //     currentWMin = HCM_currentCSampleStore[i];
    //     // }
    //     // else{;}
    //     HCM_currentCSampleStore[i] = 0;
    // }

    //母线电压
    DCVoltage.raw = dcVolt;

    if(errLocal == ERR_OK)
    {
        //计算实际电压
        DCVoltage.volt                        = (float32) DCVoltage.raw * DC_VOL_DIV_GAIN;

        //计算实际电流
        // currentSampleFreash[HCM_CURRENT_A_INDEX] = (currentSampleSum[HCM_CURRENT_A_INDEX]-currentUMax-currentUMin) / HCM_PHASE_COUNT_EXCLUDE_MINMAX;
        // currentSampleFreash[HCM_CURRENT_B_INDEX] = (currentSampleSum[HCM_CURRENT_B_INDEX]-currentVMax-currentVMin) / HCM_PHASE_COUNT_EXCLUDE_MINMAX;
        // currentSampleFreash[HCM_CURRENT_C_INDEX] = (currentSampleSum[HCM_CURRENT_C_INDEX]-currentWMax-currentWMin) / HCM_PHASE_COUNT_EXCLUDE_MINMAX;

        // currentSampleFreash[HCM_CURRENT_A_INDEX] = (currentSampleSum[HCM_CURRENT_A_INDEX]) / HCM_PHASE_SAMPLE_COUNT;
        // currentSampleFreash[HCM_CURRENT_B_INDEX] = (currentSampleSum[HCM_CURRENT_B_INDEX]) / HCM_PHASE_SAMPLE_COUNT;
        // currentSampleFreash[HCM_CURRENT_C_INDEX] = (currentSampleSum[HCM_CURRENT_C_INDEX]) / HCM_PHASE_SAMPLE_COUNT;

         currentSampleFreash[HCM_CURRENT_A_INDEX] = currentU;
         currentSampleFreash[HCM_CURRENT_B_INDEX] = currentV;
         currentSampleFreash[HCM_CURRENT_C_INDEX] = currentW;

//        currentSampleFreash[HCM_CURRENT_A_INDEX] = HCM_currentASampleStore[0];
//        currentSampleFreash[HCM_CURRENT_B_INDEX] = HCM_currentBSampleStore[0];
//        currentSampleFreash[HCM_CURRENT_C_INDEX] = HCM_currentCSampleStore[0];

        HCM_storeFreshValues(currentSampleFreash);

        DCVoltage.fresh = TRUE;
    }
    else
    {
        ;
    }

    if(err != NULL_PTR)
    {
        *err = errLocal;
    }
    return;
}

/*********************************************************************************************************//**
 * @brief Function used to get current phase values in Amperes.
 *************************************************************************************************************
 * @param  [out]           *phaseVals - pointer to array in which values will be stored
 * @param  [out]           *err       - pointer to error handling parameter
 * @return No return value.
 *************************************************************************************************************
 * @exception ERR_FAIL - values are not fresh
 *************************************************************************************************************
 * @author 
 * @date   2018-12-03
 ************************************************************************************************************/
#pragma CODE_SECTION(HCM_getAmpereValues, ".TI.ramfunc");
void HCM_getAmpereValues(float32 phaseVals[], ERR_E *err)
{
    ERR_E errLocal = ERR_OK;

    NULL_CHECK1(errLocal, phaseVals);

    if(errLocal == ERR_OK)
    {
        if(HCM_phaseCurrents.fresh != FALSE)
        {
//            #if CFG_CURRENT_HALL_TYPE == 0
            phaseVals[HCM_CURRENT_A_INDEX] = HCM_phaseCurrents.ampere[HCM_CURRENT_A_INDEX];
            phaseVals[HCM_CURRENT_B_INDEX] = HCM_phaseCurrents.ampere[HCM_CURRENT_B_INDEX];
            phaseVals[HCM_CURRENT_C_INDEX] = HCM_phaseCurrents.ampere[HCM_CURRENT_C_INDEX];
//            #else
//            phaseVals[HCM_CURRENT_A_INDEX] = HCM_phaseCurrents.ampere[HCM_CURRENT_A_INDEX];
//            phaseVals[HCM_CURRENT_B_INDEX] = -(HCM_phaseCurrents.ampere[HCM_CURRENT_A_INDEX]+HCM_phaseCurrents.ampere[HCM_CURRENT_C_INDEX]);
//            phaseVals[HCM_CURRENT_C_INDEX] = HCM_phaseCurrents.ampere[HCM_CURRENT_C_INDEX];
//            #endif
        }
        else
        {
            errLocal = ERR_FAIL;
        }
    }
    else
    {
        // Error already set
    }

    if(err != NULL_PTR)
    {
        *err = errLocal;
    }
}

/*********************************************************************************************************//**
 * @brief Function used to prepare for the current calibration.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @authors hrvoje.erjavec, mateo.stanic
 * @date    2018-08-23
 ************************************************************************************************************/
void HCM_prepareCalibration(void)
{
    memset(&(HCM_calibration), 0, sizeof(HCM_calibration_S));
}

/*********************************************************************************************************//**
 * @brief Function used to perform current calibration.
 *************************************************************************************************************
 * @return TRUE if current calibration is finished, FALSE otherwise.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @authors 
 * @date    2018-08-23
 ************************************************************************************************************/
//extern bool_t GetFirstCalcurrFlag(void);
sint16 current_offdet = 0;
#pragma CODE_SECTION(HCM_doCalibration, ".TI.ramfunc");
boolean HCM_doCalibration(void)
{
    uint32 phaseAverage[HCM_PHASE_COUNT];
    boolean   finished = FALSE;

    static boolean   initvalue_flag = FALSE;
    static uint8  arrayindexA = 0;
    static uint8  arrayindexB = 0;
    static uint8  arrayindexC = 0;
    static uint32 phasecurrSlidWindowA[8] = {0};
    static uint32 phasecurrSlidWindowB[8] = {0};
    static uint32 phasecurrSlidWindowC[8] = {0};
    static uint32 sumarrayA = 0;
    static uint32 sumarrayB = 0;
    static uint32 sumarrayC = 0;
    static sint16  zerophaseA = 0;
    static sint16  zerophaseB = 0;
    static sint16  zerophaseC = 0;

    uint8 i;

   // firstflag = GetFirstCalcurrFlag();

    if(HCM_calibration.sampleCount < HCM_CALIBRATION_SAMPLES)
    {
        // Increase sample counter
        HCM_calibration.sampleCount++;

        // Increase sum for each phase
        HCM_calibration.sum[HCM_CURRENT_A_INDEX] += (uint32) HCM_phaseCurrents.raw[HCM_CURRENT_A_INDEX];
        HCM_calibration.sum[HCM_CURRENT_B_INDEX] += (uint32) HCM_phaseCurrents.raw[HCM_CURRENT_B_INDEX];
        HCM_calibration.sum[HCM_CURRENT_C_INDEX] += (uint32) HCM_phaseCurrents.raw[HCM_CURRENT_C_INDEX];

    // There is enough samples to calculate offsets
    }
    else
    {
        // Calculate the average for each phase
        phaseAverage[HCM_CURRENT_A_INDEX] = HCM_calibration.sum[HCM_CURRENT_A_INDEX] / HCM_calibration.sampleCount;
        phaseAverage[HCM_CURRENT_B_INDEX] = HCM_calibration.sum[HCM_CURRENT_B_INDEX] / HCM_calibration.sampleCount;
        phaseAverage[HCM_CURRENT_C_INDEX] = HCM_calibration.sum[HCM_CURRENT_C_INDEX] / HCM_calibration.sampleCount;

        //加入滑窗滤波
        if(initvalue_flag == FALSE)
        {
            for( i=0; i<8; i++)
            {
                phasecurrSlidWindowA[i] = phaseAverage[HCM_CURRENT_A_INDEX];
                phasecurrSlidWindowB[i] = phaseAverage[HCM_CURRENT_B_INDEX];
                phasecurrSlidWindowC[i] = phaseAverage[HCM_CURRENT_C_INDEX];
            }

            sumarrayA = phaseAverage[HCM_CURRENT_A_INDEX]*8;
            sumarrayB = phaseAverage[HCM_CURRENT_B_INDEX]*8;
            sumarrayC = phaseAverage[HCM_CURRENT_C_INDEX]*8;

            zerophaseA = phaseAverage[HCM_CURRENT_A_INDEX];
            zerophaseB = phaseAverage[HCM_CURRENT_B_INDEX];
            zerophaseC = phaseAverage[HCM_CURRENT_C_INDEX];

            initvalue_flag = TRUE;
        }
        else
        {
            sumarrayA += phaseAverage[HCM_CURRENT_A_INDEX];
            sumarrayA -= phasecurrSlidWindowA[arrayindexA];
            phasecurrSlidWindowA[arrayindexA] = phaseAverage[HCM_CURRENT_A_INDEX];
            arrayindexA++;

            if(arrayindexA>7)
            {
                arrayindexA = 0;
            }
            else
            {
                ;
            }

            sumarrayB += phaseAverage[HCM_CURRENT_B_INDEX];
            sumarrayB -= phasecurrSlidWindowB[arrayindexB];
            phasecurrSlidWindowB[arrayindexB] = phaseAverage[HCM_CURRENT_B_INDEX];
            arrayindexB++;

            if(arrayindexB>7)
            {
                arrayindexB = 0;
            }
            else
            {
                ;
            }

            sumarrayC += phaseAverage[HCM_CURRENT_C_INDEX];
            sumarrayC -= phasecurrSlidWindowC[arrayindexC];
            phasecurrSlidWindowC[arrayindexC] = phaseAverage[HCM_CURRENT_C_INDEX];
            arrayindexC++;

            if(arrayindexC>7)
            {
                arrayindexC = 0;
            }
            else
            {
                ;
            }

            zerophaseA = sumarrayA >> 3;
            zerophaseB = sumarrayB >> 3;
            zerophaseC = sumarrayC >> 3;

        }

        // Calculate and save offsets
//        HCM_calibration.offsets[HCM_CURRENT_A_INDEX] = (sint16) phaseAverage[HCM_CURRENT_A_INDEX] - HCM_ZERO_CURRENT;
//        HCM_calibration.offsets[HCM_CURRENT_B_INDEX] = (sint16) phaseAverage[HCM_CURRENT_B_INDEX] - HCM_ZERO_CURRENT;
//        HCM_calibration.offsets[HCM_CURRENT_C_INDEX] = (sint16) phaseAverage[HCM_CURRENT_C_INDEX] - HCM_ZERO_CURRENT;

        HCM_calibration.offsets[HCM_CURRENT_A_INDEX] = zerophaseA - (sint16)HCM_ZERO_CURRENT;
        HCM_calibration.offsets[HCM_CURRENT_B_INDEX] = zerophaseB - (sint16)HCM_ZERO_CURRENT;
        HCM_calibration.offsets[HCM_CURRENT_C_INDEX] = zerophaseC - (sint16)HCM_ZERO_CURRENT;
        //发送电流零漂
        current_offdet = HCM_calibration.offsets[HCM_CURRENT_A_INDEX];

        //关管且低转速下持续进行电流校准
        HCM_calibration.sum[HCM_CURRENT_A_INDEX] = 0u;
        HCM_calibration.sum[HCM_CURRENT_B_INDEX] = 0u;
        HCM_calibration.sum[HCM_CURRENT_C_INDEX] = 0u;
        HCM_calibration.sampleCount = 0u ;

        HCM_getCurrCalibErrors();

        if((HCM_calibration_errs.R & 0x07) !=0)
        {
            finished = FALSE; //状态机待在wait状态
        }
        else
        {
            finished = TRUE;
        }
    }

    return finished;
}

#pragma CODE_SECTION(HCM_getCurrCalibErrors, ".TI.ramfunc");
//零飘过大故障
HCM_calib_errs_U HCM_getCurrCalibErrors(void)
{
    #if CFG_CURRENT_HALL_TYPE == 0
    sint16 ia_0ffsets = 0;
    sint16 ib_0ffsets = 0;
    sint16 ic_0ffsets = 0;

    ia_0ffsets = HCM_calibration.offsets[HCM_CURRENT_A_INDEX];
    ib_0ffsets = HCM_calibration.offsets[HCM_CURRENT_B_INDEX];
    ic_0ffsets = HCM_calibration.offsets[HCM_CURRENT_C_INDEX];

    //取绝对值
    ia_0ffsets = (ia_0ffsets >= 0) ? ia_0ffsets : -ia_0ffsets ;
    ib_0ffsets = (ib_0ffsets >= 0) ? ib_0ffsets : -ib_0ffsets ;
    ic_0ffsets = (ic_0ffsets >= 0) ? ic_0ffsets : -ic_0ffsets ;

    //调试，屏蔽A相零漂
    HCM_calibration_errs.B.iA_OverOffsets = (ia_0ffsets >= HCM_OVER_OFFSET_AMPVALUE) ? TRUE : FALSE ;
    HCM_calibration_errs.B.iB_OverOffsets = (ib_0ffsets >= HCM_OVER_OFFSET_AMPVALUE) ? TRUE : FALSE ;
    HCM_calibration_errs.B.iC_OverOffsets = (ic_0ffsets >= HCM_OVER_OFFSET_AMPVALUE) ? TRUE : FALSE ;
    #else
    sint16 ia_0ffsets = 0;
    sint16 ic_0ffsets = 0;

    ia_0ffsets = HCM_calibration.offsets[HCM_CURRENT_A_INDEX];
    ic_0ffsets = HCM_calibration.offsets[HCM_CURRENT_C_INDEX];

    //取绝对值
    ia_0ffsets = (ia_0ffsets >= 0) ? ia_0ffsets : -ia_0ffsets ;
    ic_0ffsets = (ic_0ffsets >= 0) ? ic_0ffsets : -ic_0ffsets ;

    //根据具体霍尔来屏蔽某相
    HCM_calibration_errs.B.iA_OverOffsets = (ia_0ffsets >= HCM_OVER_OFFSET_AMPVALUE) ? TRUE : FALSE ;
    HCM_calibration_errs.B.iB_OverOffsets = FALSE ;
    HCM_calibration_errs.B.iC_OverOffsets = (ic_0ffsets >= HCM_OVER_OFFSET_AMPVALUE) ? TRUE : FALSE ;
    #endif

    return HCM_calibration_errs;
}



/*********************************************************************************************************//**
 * @brief Function used to save fresh HCM values.
 *************************************************************************************************************
 * @param  [in]            freshValues[] - pointer to array with fresh values
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author 
 * @date   2018-12-03
 ************************************************************************************************************/
#pragma CODE_SECTION(HCM_storeFreshValues, ".TI.ramfunc");
void HCM_storeFreshValues(const uint16 freshValues[])
{
    // 采样值
    HCM_phaseCurrents.raw[HCM_CURRENT_A_INDEX] = (sint16) freshValues[HCM_CURRENT_A_INDEX];
    HCM_phaseCurrents.raw[HCM_CURRENT_B_INDEX] = (sint16) freshValues[HCM_CURRENT_B_INDEX];
    HCM_phaseCurrents.raw[HCM_CURRENT_C_INDEX] = (sint16) freshValues[HCM_CURRENT_C_INDEX];

    // 电流校正后值
    HCM_phaseCurrents.compensated[HCM_CURRENT_A_INDEX] = HCM_phaseCurrents.raw[HCM_CURRENT_A_INDEX] -
                                                         HCM_calibration.offsets[HCM_CURRENT_A_INDEX];
    HCM_phaseCurrents.compensated[HCM_CURRENT_B_INDEX] = HCM_phaseCurrents.raw[HCM_CURRENT_B_INDEX] -
                                                         HCM_calibration.offsets[HCM_CURRENT_B_INDEX];
    HCM_phaseCurrents.compensated[HCM_CURRENT_C_INDEX] = HCM_phaseCurrents.raw[HCM_CURRENT_C_INDEX] -
                                                         HCM_calibration.offsets[HCM_CURRENT_C_INDEX];

    // 计算实际电流
    HCM_phaseCurrents.ampere[HCM_CURRENT_A_INDEX]  = (float32) HCM_phaseCurrents.compensated[HCM_CURRENT_A_INDEX];
    HCM_phaseCurrents.ampere[HCM_CURRENT_A_INDEX] -= (float32) HCM_ZERO_CURRENT;
    HCM_phaseCurrents.ampere[HCM_CURRENT_A_INDEX] *= HCM_VALUE_TO_AMP;

    HCM_phaseCurrents.ampere[HCM_CURRENT_C_INDEX]  = (float32) HCM_phaseCurrents.compensated[HCM_CURRENT_C_INDEX];
    HCM_phaseCurrents.ampere[HCM_CURRENT_C_INDEX] -= (float32) HCM_ZERO_CURRENT;
    HCM_phaseCurrents.ampere[HCM_CURRENT_C_INDEX] *= HCM_VALUE_TO_AMP;

#if CFG_CURRENT_HALL_TYPE == 0
    HCM_phaseCurrents.ampere[HCM_CURRENT_B_INDEX]  = (float32) HCM_phaseCurrents.compensated[HCM_CURRENT_B_INDEX];
    HCM_phaseCurrents.ampere[HCM_CURRENT_B_INDEX] -= (float32) HCM_ZERO_CURRENT;
    HCM_phaseCurrents.ampere[HCM_CURRENT_B_INDEX] *= HCM_VALUE_TO_AMP;
#else
    HCM_phaseCurrents.ampere[HCM_CURRENT_B_INDEX] = -HCM_phaseCurrents.ampere[HCM_CURRENT_A_INDEX] - HCM_phaseCurrents.ampere[HCM_CURRENT_C_INDEX];
#endif

#if HCM_DIRECTION_INVERSE==TRUE
    HCM_phaseCurrents.ampere[HCM_CURRENT_A_INDEX] = - HCM_phaseCurrents.ampere[HCM_CURRENT_A_INDEX];
    HCM_phaseCurrents.ampere[HCM_CURRENT_B_INDEX] = - HCM_phaseCurrents.ampere[HCM_CURRENT_B_INDEX];
    HCM_phaseCurrents.ampere[HCM_CURRENT_C_INDEX] = - HCM_phaseCurrents.ampere[HCM_CURRENT_C_INDEX];
#endif

#if HCM_U_W_PHASE_INVERSE == TRUE
    float32 temp = 0;

    temp = HCM_phaseCurrents.ampere[HCM_CURRENT_A_INDEX];
    HCM_phaseCurrents.ampere[HCM_CURRENT_A_INDEX] = HCM_phaseCurrents.ampere[HCM_CURRENT_C_INDEX];
    HCM_phaseCurrents.ampere[HCM_CURRENT_C_INDEX] = temp;
#endif
    // Mark that the currents are initialised
    HCM_phaseCurrents.fresh = TRUE;
}

/*********************************************************************************************************//**
 * @brief 返回母线电压采样值
 *************************************************************************************************************
 * @param  [in]            voltage 电压结构体
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2020-4-01
 ************************************************************************************************************/
#pragma CODE_SECTION(Get_DCVoltage, ".TI.ramfunc");
void Get_DCVoltage(float32 *dcvoltage_val, ERR_E *err)
{
    ERR_E errLocal = ERR_OK;

    NULL_CHECK1(errLocal, dcvoltage_val);

    if(errLocal == ERR_OK)
    {
        if(DCVoltage.fresh == TRUE)
        {
            *dcvoltage_val = DCVoltage.volt;
        }
        else
        {
            errLocal = ERR_FAIL;
        }
    }
    else
    {
        // Error already set
    }

    if(err != NULL_PTR)
    {
        *err = errLocal;
    }
}

/*********************************************************************************************************//**
 * @brief 清除电流采样错误
 *************************************************************************************************************
 * @param  [in]
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2020-4-01
 ************************************************************************************************************/
void HCM_calibration_clearError(void)
{
    HCM_calibration_errs.R = 0;
}

/*********************************************************************************************************//**
 * @brief 返回电流采样零漂
 *************************************************************************************************************
 * @param  [in]
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2020-4-01
 ************************************************************************************************************/
sint16 * Get_CurrentOffset(void)
{
    return HCM_calibration.offsets;
}

/*********************************************************************************************************//**
 * @brief 返回电流采样值
 *************************************************************************************************************
 * @param  [in]
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2020-4-01
 ************************************************************************************************************/
sint16 * Get_rawCurrent(void)
{
    return HCM_phaseCurrents.raw;
}

/*********************************************************************************************************//**
 * @brief 返回电压采样值
 *************************************************************************************************************
 * @param  [in]
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2020-4-01
 ************************************************************************************************************/
sint16 Get_rawDcVoltage(void)
{
    return DCVoltage.raw;
}

/*********************************************************************************************************//**
 * @brief 返回电流采样值
 *************************************************************************************************************
 * @param  [in]
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   2020-4-01
 ************************************************************************************************************/
HCM_calib_errs_U * Get_hcmErrPointer(void)
{
    return &HCM_calibration_errs;
}

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DEFINITION                                             *
 *************************************************************************************************************/


/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
