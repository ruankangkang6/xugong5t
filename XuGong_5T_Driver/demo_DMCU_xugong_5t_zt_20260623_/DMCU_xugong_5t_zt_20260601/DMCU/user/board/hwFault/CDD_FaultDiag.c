/*********************************************************/
/* !Layer           : Peripheral Abstraction Layer       */
/* !Component       : CDD_FaultDiag                      */
/* !Description     : fault diagnostic                   */
/* !Target          : SPC58NN under GHS                  */
/* !Vendor          : GIICS                              */
/* !Variant         : 1.0.0                              */
/* !Author          : SJ                                 */
/* !File            : .c                                 */
/* !Scope           : Public                             */
/* Coding language  : C                                  */
/* COPYRIGHT @ 2022 GIICS - All Rights Reserved          */
/*********************************************************/

/**********************************************************************************************************************
 *                                        INCLUDE FILES
 *  1) system and project includes
 *  2) needed interfaces from external units
 *  3) internal and external interfaces from this unit
 *********************************************************************************************************************/
#include "CDD_FaultDiag.h"
#include "boardinterface.h"
//#include "Pwm.h"
//#include "Pwm_Cfg.h"
//#include "CDD_Gtm.h"
//#include "Icu_Cfg.h"
//#include "Icu.h"
//#include "Dio.h"

/**********************************************************************************************************************
 *                         LOCAL TYPEDEFS (STRUCTURES, UNIONS, ENUMS)
 *********************************************************************************************************************/

/**********************************************************************************************************************
 *                                       LOCAL MACROS
 *********************************************************************************************************************/
#define CDD_FAULT_DIAG_ICU_CH_NUMBER    (8)
/**********************************************************************************************************************
 *                                      LOCAL CONSTANTS
 *********************************************************************************************************************/

/**********************************************************************************************************************
 *                                      LOCAL VARIABLES
 *********************************************************************************************************************/

/**********************************************************************************************************************
 *                                      GLOBAL CONSTANTS
 *********************************************************************************************************************/

/**********************************************************************************************************************
 *                                      GLOBAL VARIABLES
 *********************************************************************************************************************/
//phase over current flag, UPhase or VPhase or WPhase
boolean CDD_Fault_PhaseOverCrnt = FALSE;
CDD_Fault_UvwPhaseOverCrnt_t CDD_Fault_UvwPhaseOverCrnt;
//UVLO diag fault, H or L
boolean CDD_Fault_UVLO_FAULT_Diag = FALSE;
CDD_Fault_UvwUVLODiag_t CDD_Fault_UvwUVLODiag;
//Driver diag fault, H or L
CDD_Fault_UvwFaultDiag_t CDD_Fault_UvwFaultDiag;
//over voltage flag
boolean CDD_Fault_OverVoltage = FALSE;

//output state
boolean CDD_Flag_FW = FALSE;
boolean CDD_Flag_SoftwareASC = FALSE;
boolean CDD_Flag_HardwareASC = FALSE;

//static uint8 CDD_faultIcuConfig[CDD_FAULT_DIAG_ICU_CH_NUMBER] =
//{
//    IcuConf_IcuChannel_Icu_DPI_UC_U_OVC,
//    IcuConf_IcuChannel_Icu_DPI_UC_V_OVC,
//    IcuConf_IcuChannel_Icu_DPI_UC_W_OVC,
//    IcuConf_IcuChannel_Icu_DPI_UC_OV_VDC,
//
//    IcuConf_IcuChannel_Icu_DPI_UVLO_H,
//    IcuConf_IcuChannel_Icu_DPI_UVLO_L,
//    IcuConf_IcuChannel_Icu_DPI_FAULT_H,
//    IcuConf_IcuChannel_Icu_DPI_FAULT_L
//};

//for test
uint32 OverCurCnt_UPhase = 0;
uint32 OverCurCnt_VPhase = 0;
uint32 OverCurCnt_WPhase = 0;
/**********************************************************************************************************************
 *                                  LOCAL FUNCTION PROTOTYPES
 *********************************************************************************************************************/

/**********************************************************************************************************************
 *                                      LOCAL FUNCTIONS
 *********************************************************************************************************************/

/**********************************************************************************************************************
 *                                      GLOBAL FUNCTIONS
 *********************************************************************************************************************/

//CDD故障诊断使能TIM通道和中断
//void FaultDiag_En(boolean enable)
//{
//    uint8 i = 0;
//    if(enable)
//    {
//        //CDD_FAULT_DIAG_ICU_CH_NUMBER为16
//        for(i = 0; i < CDD_FAULT_DIAG_ICU_CH_NUMBER; i++)
//        {
//            //使能通知功能
//            Icu_EnableNotification(CDD_faultIcuConfig[i]);
//            Icu_EnableEdgeDetection(CDD_faultIcuConfig[i]);
//        }
//    }
//    else
//    {
//        for(i = 0; i < CDD_FAULT_DIAG_ICU_CH_NUMBER; i++)
//        {
//            Icu_DisableNotification(CDD_faultIcuConfig[i]);
//        }
//    }
//}

void hwFaultInit(void)
{
    CDD_Fault_UvwPhaseOverCrnt.R = 0;
    CDD_Fault_UvwUVLODiag.R = 0;
    CDD_Fault_UvwFaultDiag.R = 0;
}

//操作74HC244PW，进行封管操作，标记：新控制板可能不用
void Stgap_SetHwAsc_L1(void)
{
//    Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_UC_PWM_OE_PC3, 1);
}

//硬件过流处理
void FaultDiag_PhaseOverCrnt(CDD_Fault_e_PhaseOverCrnt_t Fault)
{
    if((CDD_Flag_SoftwareASC == FALSE) && (CDD_Flag_HardwareASC == FALSE))
    {
        //CDD_Gtm_UVW_SetAsc();
//        Gtm_UVW_SetFW();                                    //三相关波
        GATE_DRIVE_pwmOff();

        Stgap_SetHwAsc_L1();                                //软件关波
        CDD_Fault_PhaseOverCrnt = TRUE;
        CDD_Flag_SoftwareASC = TRUE;
        CDD_Flag_HardwareASC = TRUE;
        switch(Fault)
        {
        case CDD_Fault_UPhaseOverCrnt:
            CDD_Fault_UvwPhaseOverCrnt.B.UPhaseOverCrnt = 1;
            OverCurCnt_UPhase++;
            break;
        case CDD_Fault_VPhaseOverCrnt:
            CDD_Fault_UvwPhaseOverCrnt.B.VPhaseOverCrnt = 1;
            OverCurCnt_VPhase++;
            break;
        case CDD_Fault_WPhaseOverCrnt:
            CDD_Fault_UvwPhaseOverCrnt.B.WPhaseOverCrnt = 1;
            OverCurCnt_WPhase++;
            break;
        }
    }
}

//过压处理
void FaultDiag_OverVoltage(void)
{
    if((CDD_Flag_SoftwareASC == FALSE) && (CDD_Flag_HardwareASC == FALSE))
    {
        //CDD_Gtm_UVW_SetAsc();
//        Gtm_UVW_SetFW();
        GATE_DRIVE_pwmOff();

        Stgap_SetHwAsc_L1();
        CDD_Flag_SoftwareASC = TRUE;
        CDD_Flag_HardwareASC = TRUE;
        CDD_Fault_OverVoltage = TRUE;
    }
}

//驱动欠压故障处理
void Diag_UVLO_Fault(CDD_Fault_e_UVLO_FAULT_Diag_t Fault)
{
    CDD_Fault_UVLO_FAULT_Diag = TRUE;
    if(Fault % 2 == 0)//上桥欠压或驱动故障标志位
    {
        if(CDD_Flag_SoftwareASC == FALSE)
        {
            PWM_UVW_SetAsc_L();
            //CDD_Stgap_SetHwAsc_L1();
            CDD_Flag_SoftwareASC = TRUE;
            //CDD_Flag_HardwareASC = TRUE;
        }
    }
    else
    {
        if(CDD_Flag_SoftwareASC == FALSE)
        {
            PWM_UVW_SetAsc_H();
            CDD_Flag_SoftwareASC = TRUE;
        }
    }
    switch(Fault)
    {
        case CDD_Fault_UVLO_H://0
            CDD_Fault_UvwUVLODiag.B.UVLO_H = 1;
            break;
        case CDD_Fault_UVLO_L://1
            CDD_Fault_UvwUVLODiag.B.UVLO_L = 1;
            break;
        case CDD_Fault_FAULT_H://2
            CDD_Fault_UvwFaultDiag.B.FAULT_H = 1;
            break;
        case CDD_Fault_FAULT_L://3
            CDD_Fault_UvwFaultDiag.B.FAULT_L = 1;
            break;
    }
}

//得到硬件过压标志位
void FaultDiag_GetFault_OV(uint8* Fault)
{
    *Fault = CDD_Fault_OverVoltage;
}

//得到U相硬件过流标志位
void FaultDiag_GetFault_OC_Uphase(uint8* Fault)
{
    *Fault = CDD_Fault_UvwPhaseOverCrnt.B.UPhaseOverCrnt;
}

//得到V相硬件过流标志位
void FaultDiag_GetFault_OC_Vphase(uint8* Fault)
{
    *Fault = CDD_Fault_UvwPhaseOverCrnt.B.VPhaseOverCrnt;
}

//得到W相硬件过流标志位
void FaultDiag_GetFault_OC_Wphase(uint8* Fault)
{
    *Fault = CDD_Fault_UvwPhaseOverCrnt.B.WPhaseOverCrnt;
}

//六路关波的标志位
void FaultDiag_GetState_FW(uint8* State)
{
    *State = CDD_Flag_FW;
}

//软件ASC标志位
void FaultDiag_GetState_SoftwareASC(uint8* State)
{
    *State = CDD_Flag_SoftwareASC;
}

//硬件ASC标志位
void FaultDiag_GetState_HardwareASC(uint8* State)
{
    *State = CDD_Flag_HardwareASC;
}

//上桥欠压标志位
void FaultDiag_GetState_UVLO_H(uint8* State)
{
    *State = CDD_Fault_UvwUVLODiag.B.UVLO_H;
}

//下桥欠压标志位
void FaultDiag_GetState_UVLO_L(uint8* State)
{
    *State = CDD_Fault_UvwUVLODiag.B.UVLO_L;
}

//U相上桥故障标志位
void FaultDiag_GetState_FAULT_H(uint8* State)
{
    *State = CDD_Fault_UvwFaultDiag.B.FAULT_H;
}

//U相下桥故障标志位
void FaultDiag_GetState_FAULT_L(uint8* State)
{
    *State = CDD_Fault_UvwFaultDiag.B.FAULT_L;
}

#pragma CODE_SECTION(FaultDiag_ClearAllFault, ".TI.ramfunc");
//清除故障
void FaultDiag_ClearAllFault(void)
{
    CDD_Fault_UvwFaultDiag.R = 0;
    CDD_Fault_UvwUVLODiag.R = 0;
    CDD_Fault_UvwPhaseOverCrnt.R = 0;
    CDD_Flag_FW = 0;
    CDD_Flag_SoftwareASC = 0;
    CDD_Flag_HardwareASC = 0;
    CDD_Fault_OverVoltage = 0;

    enablePWMtz();
}
