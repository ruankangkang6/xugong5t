/*
 * xint.c
 *
 *  Created on: 20250726
 *      Author: vboxuser
 */


#include "DSP28x_Project.h"
#include "boardinterface.h"

Uint16 XINT_isInitialised = FALSE;

__interrupt void xint1_isr(void);//下桥驱动故障
__interrupt void xint2_isr(void);//上桥驱动故障
__interrupt void xint3_isr(void);//上桥驱动电源欠压
__interrupt void xint4_isr(void);//下桥驱动电源欠压
__interrupt void xint5_isr(void);//母线电压过压

void ConfigXint(void)
{
    XIntruptRegs.XINT1CR.bit.POLARITY = 0; //fall edge interrupt
    XIntruptRegs.XINT1CR.bit.ENABLE = 1;    // Enable XINT1

    XIntruptRegs.XINT2CR.bit.POLARITY = 0; //fall edge interrupt
    XIntruptRegs.XINT2CR.bit.ENABLE = 1;    // Enable XINT2

    XIntruptRegs.XINT3CR.bit.POLARITY = 0; //fall edge interrupt
    XIntruptRegs.XINT3CR.bit.ENABLE = 1;    // Enable XINT3

    XIntruptRegs.XINT4CR.bit.POLARITY = 0; //fall edge interrupt
    XIntruptRegs.XINT4CR.bit.ENABLE = 1;    // Enable XINT4

    XIntruptRegs.XINT5CR.bit.POLARITY = 0; //fall edge interrupt
    XIntruptRegs.XINT5CR.bit.ENABLE = 1;    // Enable XINT5

    EALLOW; // This is needed to write to EALLOW protected registers
    PieVectTable.XINT1 = &xint1_isr;
    PieVectTable.XINT2 = &xint2_isr;
    PieVectTable.XINT3 = &xint3_isr;
    PieVectTable.XINT4 = &xint4_isr;
    PieVectTable.XINT5 = &xint5_isr;
    EDIS;

    IER |= M_INT1 ;
    PieCtrlRegs.PIEIER1.bit.INTx1 = 1;
    PieCtrlRegs.PIEIER1.bit.INTx2 = 1;

    IER |= M_INT12 ;
    PieCtrlRegs.PIEIER12.bit.INTx3 = 1;
    PieCtrlRegs.PIEIER12.bit.INTx4 = 1;
    PieCtrlRegs.PIEIER12.bit.INTx5 = 1;

    XINT_isInitialised = TRUE;
}


__interrupt void xint1_isr(void)
{
    Diag_UVLO_Fault(CDD_Fault_FAULT_L);

    // Acknowledge this interrupt to get more from group 1
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

__interrupt void xint2_isr(void)
{
    Diag_UVLO_Fault(CDD_Fault_FAULT_H);

    // Acknowledge this interrupt to get more from group 1
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

__interrupt void xint3_isr(void)
{
    Diag_UVLO_Fault(CDD_Fault_UVLO_H);

    // Acknowledge this interrupt to get more from group 1
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP12;
}

__interrupt void xint4_isr(void)
{
    Diag_UVLO_Fault(CDD_Fault_UVLO_L);

    // Acknowledge this interrupt to get more from group 1
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP12;
}

__interrupt void xint5_isr(void)
{
    FaultDiag_OverVoltage();

    // Acknowledge this interrupt to get more from group 1
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP12;
}

