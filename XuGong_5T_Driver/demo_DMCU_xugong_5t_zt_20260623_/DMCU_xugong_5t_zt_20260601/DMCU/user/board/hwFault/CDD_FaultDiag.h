/*********************************************************/
/* !Layer           : Peripheral Abstraction Layer       */
/* !Component       : CDD_FaultDiag                      */
/* !Description     : fault diagnostic                   */
/* !Target          : SPC58NN under GHS                  */
/* !Vendor          : GIICS                              */
/* !Variant         : 1.0.0                              */
/* !Author          : SJ                                 */
/* !File            : .h                                 */
/* !Scope           : Public                             */
/* Coding language  : C                                  */
/* COPYRIGHT @ 2022 GIICS - All Rights Reserved          */
/*********************************************************/

#ifndef CDD_CDD_FAULTDIAG_CDD_FAULTDIAG_H_
#define CDD_CDD_FAULTDIAG_CDD_FAULTDIAG_H_
/**********************************************************************************************************************
 *                                        INCLUDE FILES
 *  1) system and project includes
 *  2) needed interfaces from external units
 *  3) internal and external interfaces from this unit
 *********************************************************************************************************************/
#include "Data_Types.h"

/**********************************************************************************************************************
 *                              TYPEDEFS (STRUCTURES, UNIONS, ENUMS)
 *********************************************************************************************************************/
typedef enum{
	CDD_Fault_UPhaseOverCrnt = 0,
	CDD_Fault_VPhaseOverCrnt,
	CDD_Fault_WPhaseOverCrnt,
}CDD_Fault_e_PhaseOverCrnt_t;

typedef enum{
	CDD_Fault_UVLO_H = 0,
	CDD_Fault_UVLO_L,
	CDD_Fault_FAULT_H,
	CDD_Fault_FAULT_L,
}CDD_Fault_e_UVLO_FAULT_Diag_t;

typedef union
{
	uint8 R;
	struct
	{
		uint8 Reserved			:5;
		uint8 UPhaseOverCrnt	:1;
		uint8 VPhaseOverCrnt	:1;
		uint8 WPhaseOverCrnt	:1;
	}B;
}CDD_Fault_UvwPhaseOverCrnt_t;

typedef union
{
	uint8 R;
	struct
	{
		uint8 Reserved		:6;
		uint8 UVLO_H       :1;
		uint8 UVLO_L		:1;
	}B;
}CDD_Fault_UvwUVLODiag_t;

typedef union
{
	uint8 R;
	struct
	{
		uint8 Reserved		:6;
		uint8 FAULT_H       :1;
		uint8 FAULT_L		:1;
	}B;
}CDD_Fault_UvwFaultDiag_t;
/**********************************************************************************************************************
 *                                            MACROS
 *********************************************************************************************************************/
#define CDD_FAULT_UVW_PHASE_OVERCRNT_MASK	(0x07)
#define CDD_FAULT_STGAP_DIAG_MASK	(0x3F)

/**********************************************************************************************************************
 *                                    VARIABLES DECLARATION
 *********************************************************************************************************************/

/**********************************************************************************************************************
 *                                     FUNCTION PROTOTYPES
 *********************************************************************************************************************/
//extern void FaultDiag_En(boolean enable);
extern void hwFaultInit(void);

extern void FaultDiag_PhaseOverCrnt(CDD_Fault_e_PhaseOverCrnt_t Fault);
extern void FaultDiag_OverVoltage(void);
extern void Diag_UVLO_Fault(CDD_Fault_e_UVLO_FAULT_Diag_t Fault);

extern void FaultDiag_GetFault_OV(uint8* Fault);
extern void FaultDiag_GetFault_OC_Uphase(uint8* Fault);
extern void FaultDiag_GetFault_OC_Vphase(uint8* Fault);
extern void FaultDiag_GetFault_OC_Wphase(uint8* Fault);

extern void FaultDiag_GetState_UVLO_H(uint8* State);
extern void FaultDiag_GetState_UVLO_L(uint8* State);
extern void FaultDiag_GetState_FAULT_H(uint8* State);
extern void FaultDiag_GetState_FAULT_L(uint8* State);

extern void FaultDiag_GetState_FW(uint8* State);
extern void FaultDiag_GetState_SoftwareASC(uint8* State);
extern void FaultDiag_GetState_HardwareASC(uint8* State);

extern void FaultDiag_ClearAllFault(void);

#endif /* CDD_CDD_FAULTDIAG_CDD_FAULTDIAG_H_ */







