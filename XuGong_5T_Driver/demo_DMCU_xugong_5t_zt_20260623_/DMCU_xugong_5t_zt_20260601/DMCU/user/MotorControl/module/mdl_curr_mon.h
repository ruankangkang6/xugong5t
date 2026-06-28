/*****************************************************************************************************//*
 * @file     mdl_curr_mon.h																				*
 * @author   																							*
 * @brief    Current monitor module that checks for over-current and current leakage on the phases.		*
 ********************************************************************************************************
																										*
*********************************************************************************************************/

#ifndef MDL_CURR_MON_H_
#define	MDL_CURR_MON_H_

/*********************************************************************************************************
 *                       INCLUDE FILES
 ********************************************************************************************************/
#include "control.h"
#include "ctrl_errors.h"
#include "foc.h"
#include "utils.h"
/*********************************************************************************************************
 *                       CONSTANTS
 ********************************************************************************************************/
#define OVER_CURRVOLT_DELAY       (3u)
/*********************************************************************************************************
 *                       DATA STRUCTURES
 ********************************************************************************************************/
typedef struct MDL_CURR_MON_log_STRUCT
{
    float32 maxLeakage;  //!< maximal current leakage from the phases
    float32 maxCurrentA; //!< maximal current in phase A
    float32 maxCurrentB; //!< maximal current in phase B
    float32 maxCurrentC; //!< maximal current in phase C
} CURR_VT_MON_LOG;

typedef union MDL_CURR_ERRS_UNION
{
    uint8 R;
    struct
    {
        uint8 phaseOvercurrentA_mon   : 1;
        uint8 phaseOvercurrentB_mon   : 1;
        uint8 phaseOvercurrentC_mon   : 1;
        uint8 currentLeakage_mon      : 1;
        uint8                         : 4;
    } B;
} MDL_CURR_ERRS_U;

/*********************************************************************************************************
 *                       GLOBAL AND STATIC VARIABLES
 ********************************************************************************************************/
extern CURR_VT_MON_LOG  MDL_CURR_MON_log;  
extern MDL_CURR_ERRS_U  MDL_CURR_errs;
/*********************************************************************************************************
 *                       PUBLIC FUNCTION PROTOTYPES
 ********************************************************************************************************/
extern void MDL_CURR_MON_checkPhaseCurrents(FOC_handle_S *handle, ERR_E *err);
extern CURR_VT_MON_LOG * MDL_CURR_outPutValue(void);

#endif	//#ifndef MDL_CURR_MON_H_

/*********************************************************************************************************
 *                       END OF FILE
 ********************************************************************************************************/
