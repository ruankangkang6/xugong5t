/*********************************************************************************************************//**
 * @file   hcm.h                                                                                             *
 * @author                                                                                    *
 * @brief  Hall Current Measurement (HCM) header file.                                                       *
 *************************************************************************************************************
 * @page misra_violations MISRA-C:2012 violations                                                            *
 *                                                                                                           *
 * @section hcm_h hcm.h                                                                                      *
 * Everything clear here. \o/                                                                                *
 *************************************************************************************************************/

#ifndef HCM_H
#define HCM_H

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "Data_Types.h"
#include "ctrl_errors.h"

/*************************************************************************************************************
 *                                  DEFINES                                                                  *
 *************************************************************************************************************/
#define HCM_PHASE_COUNT           (3u)    //!< Number of measured current phases
#define HCM_PHASE_SAMPLE_COUNT    (4u)    //!< Number of samples per each current phase
#define HCM_CALIBRATION_SAMPLES   (256u)  //!< Number of current samples used to perform calibration

/*************************************************************************************************************
 *                                  ENUMERATIONS                                                             *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  UNIONS                                                                   *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  DATA STRUCTURES                                                          *
 *************************************************************************************************************/
//! HCM phase currents structure
typedef struct HCM_phaseCurrents_STRUCT
{
    sint16 raw[HCM_PHASE_COUNT];            //!< raw current values
    sint16 compensated[HCM_PHASE_COUNT];    //!< current values compensated
    float32  ampere[HCM_PHASE_COUNT];       //!< current values in amperes
    boolean  fresh;                         //!< indicator is the currents are fresh
} HCM_phaseCurrents_S;

//母线电压采样
typedef struct DC_VOLTAGE_STRUCT
{
    uint16 raw;                                 //!< raw voltage values
 // sint16 compensated[VOLTAGE_COUNT];          //!< voltage values compensated
    float32  volt;                             //!< voltage values in amperes
    boolean  fresh;                            //!< indicator is the voltage are fresh
} DC_voltage_S;

//HCM标定结构体
typedef struct HCM_calibration_STRUCT
{
    sint16  offsets[HCM_PHASE_COUNT];    //!< Calibration currents that hold the offset.
    uint32 sum[HCM_PHASE_COUNT];         //!< Sum of calibration currents.
    uint32 sampleCount;                  //!< Number of calibration samples.
} HCM_calibration_S;

//HCM错误结构体
typedef union HCM_calib_errs_STRUCT
{
    uint8 R;
    struct
    {
        boolean iA_OverOffsets :1;      //A相电流偏置过大
        boolean iB_OverOffsets :1;      //B相电流偏置过大
        boolean iC_OverOffsets :1;      //C相电流偏置过大

        boolean :5;
    }B;

} HCM_calib_errs_U;
/*************************************************************************************************************
 *                                  DATA TYPES                                                               *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DECLARATION                                             *
 *************************************************************************************************************/
extern uint16 HCM_currentASampleStore[6];
extern uint16 HCM_currentBSampleStore[6];
extern uint16 HCM_currentCSampleStore[6];

extern uint16 HCM_currentARead[6];
extern uint16 HCM_currentBRead[6];
extern uint16 HCM_currentCRead[6];
/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DECLARATION                                             *
 *************************************************************************************************************/
void   HCM_update(ERR_E *err);
void   HCM_getAmpereValues(float32 phaseVals[], ERR_E *err);
void Get_DCVoltage(float32 *dcvoltage_val, ERR_E *err);
void   HCM_prepareCalibration(void);
boolean HCM_doCalibration(void);
HCM_calib_errs_U HCM_getCurrCalibErrors(void);
void HCM_calibration_clearError(void);
sint16 * Get_CurrentOffset(void);
sint16 * Get_rawCurrent(void);
sint16 Get_rawDcVoltage(void);
HCM_calib_errs_U * Get_hcmErrPointer(void);

#endif // #ifndef HCM_H_

/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
