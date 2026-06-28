/*****************************************************************************************************//**
 * @file     mdl_caps_charge_monitor.h
 * @author
 * @brief    mdl_caps_charge_monitor header file
 ********************************************************************************************************/

#ifndef MDL_CAPS_CHARGE_MONITOR_H_
#define MDL_CAPS_CHARGE_MONITOR_H_

/*********************************************************************************************************
 *                       INCLUDE FILES
 ********************************************************************************************************/
#include "ctrl_errors.h"
#include "Data_Types.h"

/*********************************************************************************************************
 *                       CONSTANTS
 ********************************************************************************************************/

/*********************************************************************************************************
 *                       DATA STRUCTURES
 ********************************************************************************************************/
typedef enum{
    MDL_CAPS_MON_chargeStatus_monitoring  = 0u,
    MDL_CAPS_MON_chargeStatus_failure     = 1u,
    MDL_CAPS_MON_chargeStatus_success     = 2u
} MDL_CAPS_MON_chargeStatus_E;

typedef enum{
    MDL_CAPS_MON_dischargeStatus_noOperation  = 0u,
    MDL_CAPS_MON_dischargeStatus_monitoring   = 1u,
    MDL_CAPS_MON_dischargeStatus_failure      = 2u,
    MDL_CAPS_MON_dischargeStatus_success      = 3u
} MDL_CAPS_MON_dischargeStatus_E;

/*********************************************************************************************************
 *                       GLOBAL AND STATIC VARIABLES
 ********************************************************************************************************/

/*********************************************************************************************************
 *                       PUBLIC FUNCTION PROTOTYPES
 ********************************************************************************************************/
MDL_CAPS_MON_chargeStatus_E MDL_CAPS_MON_monitorCapacitorsCharge (ERR_E *err);
MDL_CAPS_MON_dischargeStatus_E MDL_CAPS_MON_monitorCapacitorsDischarge (ERR_E *err);
void MDL_CAPS_MON_resetChargeMonitor (void);
void MDL_CAPS_resetDischarge(void);

#endif	//#ifndef APP_MODULES_MDL_CAPS_CHARGE_MONITOR_H_

/*********************************************************************************************************
 *                       END OF FILE
 ********************************************************************************************************/
