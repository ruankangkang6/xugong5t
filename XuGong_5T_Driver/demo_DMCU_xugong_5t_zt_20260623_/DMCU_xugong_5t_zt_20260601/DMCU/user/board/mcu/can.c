/*
 * can.c
 *
 *  Created on: 20250717
 *      Author: panovation
 */


#include "DSP28x_Project.h"
#include "can.h"
#include "DSP2833x_ECan.h"
#include "uds.h"
#include "fbl.h"
#include "tp.h"
#include "il.h"
#include "xcp.h"
__interrupt void EcanAIsr(void);
__interrupt void EcanBIsr(void);

Uint16 CAN_isInitialised = FALSE;

#define CAN_MBOX_BASE 0x6100
#define CAN_MBOX_SIZE 8

CAN_Mailbox *MailBox;
CAN_Mailbox *RxMailBox;
Uint16 CANDatabuf[8]={0};
void CAN_InitCanaInterrupt(void);
void CAN_InitCanbInterrupt(void);
void CAN_InitCanaMailBox(void);
void CAN_InitCanbMailBox(void);
void CAN_InitCana(void);
void CAN_InitCanb(void);

void ConfigCan(void)
{
    CAN_InitCana();
    CAN_InitCanaInterrupt();
    CAN_InitCanaMailBox();
    CAN_InitCanb();
    CAN_InitCanbInterrupt();
    CAN_InitCanbMailBox();
	
	EALLOW ;
	PieCtrlRegs.PIEIER9.bit.INTx6 = 1; 
	PieCtrlRegs.PIEIER9.bit.INTx8 = 1;      // Enable INT 9.6 in the PIE
	
	PieVectTable.ECAN1INTA = &EcanAIsr;
	PieVectTable.ECAN1INTB = &EcanBIsr;
	
    IER |= M_INT9;                          // Enable CPU Interrupt 9
    EDIS ;
	
	EINT;
    CAN_isInitialised = TRUE;
}
void CAN_InitCana(void)
{
    struct ECAN_REGS ECanaShadow;
    struct MBOX *pmbox;
    Uint16 i;
    EALLOW;     // EALLOW enables access to protected bits

    // Configure eCAN RX and TX pins for CAN operation using eCAN regs
    ECanaShadow.CANTIOC.all = ECanaRegs.CANTIOC.all;
    ECanaShadow.CANTIOC.bit.TXFUNC = 1;
    ECanaRegs.CANTIOC.all = ECanaShadow.CANTIOC.all;

    ECanaShadow.CANRIOC.all = ECanaRegs.CANRIOC.all;
    ECanaShadow.CANRIOC.bit.RXFUNC = 1;
    ECanaRegs.CANRIOC.all = ECanaShadow.CANRIOC.all;

    //
    // Configure eCAN for HECC mode - (reqd to access mailboxes 16 thru 31)
    // HECC mode also enables time-stamping feature
    //
    ECanaShadow.CANMC.all = ECanaRegs.CANMC.all;
    ECanaShadow.CANMC.bit.SCB = 1;
    ECanaShadow.CANMC.bit.ABO = 1;
    ECanaRegs.CANMC.all = ECanaShadow.CANMC.all;

    //
    // Initialize all bits of 'Master Control Field' to zero
    // Some bits of MSGCTRL register come up in an unknown state. For proper
    // operation, all bits (including reserved bits) of MSGCTRL must be
    // initialized to zero
    //
    pmbox = (struct MBOX *)&ECanaMboxes;
    for(i=0;i<32;i++)
    {
        pmbox->MSGCTRL.all = 0x00000000;
        pmbox++;
    }
    //
    // TAn, RMPn, GIFn bits are all zero upon reset and are cleared again
    // as a matter of precaution.
    //
    ECanaRegs.CANTA.all = 0xFFFFFFFF;       // Clear all TAn bits

    ECanaRegs.CANRMP.all = 0xFFFFFFFF;      // Clear all RMPn bits

    ECanaRegs.CANGIF0.all = 0xFFFFFFFF;     // Clear all interrupt flag bits
    ECanaRegs.CANGIF1.all = 0xFFFFFFFF;

    //
    // Configure bit timing parameters for eCANA
    //
    ECanaShadow.CANMC.all = ECanaRegs.CANMC.all;
    ECanaShadow.CANMC.bit.CCR = 1 ;            // Set CCR = 1
    ECanaRegs.CANMC.all = ECanaShadow.CANMC.all;

    ECanaShadow.CANES.all = ECanaRegs.CANES.all;

    do
    {
        ECanaShadow.CANES.all = ECanaRegs.CANES.all;
    } while(ECanaShadow.CANES.bit.CCE != 1 );   // Wait for CCE bit to be set

    ECanaShadow.CANBTC.all = 0;

    //
    // CPU_FRQ_150MHz is defined in DSP2833x_Examples.h
    //
    #if (CPU_FRQ_150MHZ)
    //
    // The following block for all 150 MHz SYSCLKOUT
    // (75 MHz CAN clock) - default. Bit rate = 1 Mbps See Note at End of File
    //
    //500kbsp
    ECanaShadow.CANBTC.bit.BRPREG = 9;
    ECanaShadow.CANBTC.bit.TSEG2REG = 5;
    ECanaShadow.CANBTC.bit.TSEG1REG = 7;
    #endif

    //
    // CPU_FRQ_100MHz is defined in DSP2833x_Examples.h
    //
    #if (CPU_FRQ_100MHZ)
    //
    // The following block is only for 100 MHz SYSCLKOUT (50 MHz CAN clock).
    // Bit rate = 1 Mbps See Note at End of File
    //
    ECanaShadow.CANATC.bit.BRPREG = 4;
    ECanaShadow.CANATC.bit.TSEG2REG = 1;
    ECanaShadow.CANATC.bit.TSEG1REG = 6;
    #endif

    ECanaShadow.CANBTC.bit.SAM = 1;
    ECanaRegs.CANBTC.all = ECanaShadow.CANBTC.all;

    ECanaShadow.CANMC.all = ECanaRegs.CANMC.all;
    ECanaShadow.CANMC.bit.CCR = 0 ;            // Set CCR = 0
    ECanaRegs.CANMC.all = ECanaShadow.CANMC.all;

    ECanaShadow.CANES.all = ECanaRegs.CANES.all;

    do
    {
        ECanaShadow.CANES.all = ECanaRegs.CANES.all;
    } while(ECanaShadow.CANES.bit.CCE != 0 );// Wait for CCE bit to be  cleared

    //
    // Disable all Mailboxes
    //
    ECanaRegs.CANME.all = 0;        // Required before writing the MSGIDs

    EDIS;
}
void CAN_InitCanb(void)
{
    struct MBOX *pmbox;
    Uint16 i;
    //
    // Create a shadow register structure for the CAN control registers. This
    // is needed, since only 32-bit access is allowed to these registers.
    // 16-bit access to these registers could potentially corrupt the register
    // contents or return false data. This is especially true while writing
    // to/reading from a bit (or group of bits) among bits 16 - 31
    //
    struct ECAN_REGS ECanbShadow;

    EALLOW;     // EALLOW enables access to protected bits

    // Configure eCAN RX and TX pins for CAN operation using eCAN regs
    ECanbShadow.CANTIOC.all = ECanbRegs.CANTIOC.all;
    ECanbShadow.CANTIOC.bit.TXFUNC = 1;
    ECanbRegs.CANTIOC.all = ECanbShadow.CANTIOC.all;
    ECanbShadow.CANRIOC.all = ECanbRegs.CANRIOC.all;
    ECanbShadow.CANRIOC.bit.RXFUNC = 1;
    ECanbRegs.CANRIOC.all = ECanbShadow.CANRIOC.all;

    //
    // Configure eCAN for HECC mode - (reqd to access mailboxes 16 thru 31)
    // HECC mode also enables time-stamping feature
    //
    ECanbShadow.CANMC.all = ECanbRegs.CANMC.all;
    ECanbShadow.CANMC.bit.SCB = 1;
    ECanbShadow.CANMC.bit.ABO = 1;
    ECanbRegs.CANMC.all = ECanbShadow.CANMC.all;

    //
    // Initialize all bits of 'Master Control Field' to zero
    // Some bits of MSGCTRL register come up in an unknown state. For proper
    // operation, all bits (including reserved bits) of MSGCTRL must be
    // initialized to zero
    //
    pmbox = ( struct MBOX *)&ECanbMboxes;
    for(i=0;i<32;i++)
    {
        pmbox->MSGCTRL.all = 0;
		pmbox->MSGID.all = 0;
        pmbox++;
    }
    //
    // TAn, RMPn, GIFn bits are all zero upon reset and are cleared again
    // as a matter of precaution.
    //
    ECanbRegs.CANTA.all = 0xFFFFFFFF;       // Clear all TAn bits

    ECanbRegs.CANRMP.all = 0xFFFFFFFF;      // Clear all RMPn bits

    ECanbRegs.CANGIF0.all = 0xFFFFFFFF;     // Clear all interrupt flag bits
    ECanbRegs.CANGIF1.all = 0xFFFFFFFF;

    //
    // Configure bit timing parameters for eCANA
    //
    ECanbShadow.CANMC.all = ECanbRegs.CANMC.all;
    ECanbShadow.CANMC.bit.CCR = 1 ;            // Set CCR = 1
    ECanbRegs.CANMC.all = ECanbShadow.CANMC.all;

    ECanbShadow.CANES.all = ECanbRegs.CANES.all;

    do
    {
        ECanbShadow.CANES.all = ECanbRegs.CANES.all;
    } while(ECanbShadow.CANES.bit.CCE != 1 );   // Wait for CCE bit to be set

    ECanbShadow.CANBTC.all = 0;

    //
    // CPU_FRQ_150MHz is defined in DSP2833x_Examples.h
    //
    #if (CPU_FRQ_150MHZ)
    //
    // The following block for all 150 MHz SYSCLKOUT
    // (75 MHz CAN clock) - default. Bit rate = 1 Mbps See Note at End of File
    //
    //500k
    ECanbShadow.CANBTC.bit.BRPREG = 9;
    ECanbShadow.CANBTC.bit.TSEG2REG = 5;
    ECanbShadow.CANBTC.bit.TSEG1REG = 7;
    #endif

    //
    // CPU_FRQ_100MHz is defined in DSP2833x_Examples.h
    //
    #if (CPU_FRQ_100MHZ)
    //
    // The following block is only for 100 MHz SYSCLKOUT (50 MHz CAN clock).
    // Bit rate = 1 Mbps See Note at End of File
    //
    ECanbShadow.CANBTC.bit.BRPREG = 4;
    ECanbShadow.CANBTC.bit.TSEG2REG = 1;
    ECanbShadow.CANBTC.bit.TSEG1REG = 6;
    #endif

    ECanbShadow.CANBTC.bit.SAM = 1;
    ECanbRegs.CANBTC.all = ECanbShadow.CANBTC.all;

    ECanbShadow.CANMC.all = ECanbRegs.CANMC.all;
    ECanbShadow.CANMC.bit.CCR = 0 ;            // Set CCR = 0
    ECanbRegs.CANMC.all = ECanbShadow.CANMC.all;

    ECanbShadow.CANES.all = ECanbRegs.CANES.all;

    do
    {
        ECanbShadow.CANES.all = ECanbRegs.CANES.all;
    } while(ECanbShadow.CANES.bit.CCE != 0 );// Wait for CCE bit to be  cleared

    //
    // Disable all Mailboxes
    //
    ECanbRegs.CANME.all = 0;        // Required before writing the MSGIDs

    EDIS;
}
//-----------------------------------------------
void CAN_InitCanaInterrupt(void)
{
    struct ECAN_REGS ECanaShadow;

    EALLOW;     // EALLOW enables access to protected bits

    //Mailbox Interrupt Level register (CANMIL) bit definitions   0 -> Int 9.5   1 -> Int 9.6
    ECanaShadow.CANMIL.all = ECanaRegs.CANMIL.all;
    ECanaShadow.CANMIL.bit.MIL0 = 1;
    ECanaShadow.CANMIL.bit.MIL1 = 1;
    ECanaShadow.CANMIL.bit.MIL2 = 1;
    ECanaShadow.CANMIL.bit.MIL3 = 1;
    ECanaShadow.CANMIL.bit.MIL4 = 1;
    ECanaShadow.CANMIL.bit.MIL5 = 1;
    ECanaShadow.CANMIL.bit.MIL6 = 1;
    ECanaShadow.CANMIL.bit.MIL7 = 1;
    ECanaShadow.CANMIL.bit.MIL8 = 1;
    ECanaShadow.CANMIL.bit.MIL9 = 1;
    ECanaShadow.CANMIL.bit.MIL10 = 1;
    ECanaShadow.CANMIL.bit.MIL11 = 1;
    ECanaShadow.CANMIL.bit.MIL12 = 1;
    ECanaShadow.CANMIL.bit.MIL13 = 1;
    ECanaShadow.CANMIL.bit.MIL14 = 1;
	ECanaShadow.CANMIL.bit.MIL15 = 1;
	
    ECanaShadow.CANMIL.bit.MIL16 = 1;
    ECanaShadow.CANMIL.bit.MIL17 = 1;
    ECanaShadow.CANMIL.bit.MIL18 = 1;
    ECanaShadow.CANMIL.bit.MIL19 = 1;
    ECanaShadow.CANMIL.bit.MIL20 = 1;
    ECanaShadow.CANMIL.bit.MIL21 = 1;
    ECanaShadow.CANMIL.bit.MIL22 = 1;
    ECanaShadow.CANMIL.bit.MIL23 = 1;
    ECanaShadow.CANMIL.bit.MIL24 = 1;
    ECanaShadow.CANMIL.bit.MIL25 = 1;
    ECanaShadow.CANMIL.bit.MIL26 = 1;
    ECanaShadow.CANMIL.bit.MIL27 = 1;
    ECanaShadow.CANMIL.bit.MIL28 = 1;
    ECanaShadow.CANMIL.bit.MIL29 = 1;
    ECanaShadow.CANMIL.bit.MIL30 = 1;
    ECanaShadow.CANMIL.bit.MIL31 = 1;
    ECanaRegs.CANMIL.all = ECanaShadow.CANMIL.all;

    //Mailbox Interrupt Mask register (CANMIM) bit definitions
    ECanaShadow.CANMIM.all = ECanaRegs.CANMIM.all;
    ECanaShadow.CANMIM.bit.MIM0 = 0;
    ECanaShadow.CANMIM.bit.MIM1 = 0;
    ECanaShadow.CANMIM.bit.MIM2 = 0;
    ECanaShadow.CANMIM.bit.MIM3 = 0;
    ECanaShadow.CANMIM.bit.MIM4 = 0;
    ECanaShadow.CANMIM.bit.MIM5 = 0;
    ECanaShadow.CANMIM.bit.MIM6 = 0;
    ECanaShadow.CANMIM.bit.MIM7 = 0;
    ECanaShadow.CANMIM.bit.MIM8 = 0;
    ECanaShadow.CANMIM.bit.MIM9 = 0;
    ECanaShadow.CANMIM.bit.MIM10 = 0;
    ECanaShadow.CANMIM.bit.MIM11 = 0;
    ECanaShadow.CANMIM.bit.MIM12 = 0;
    ECanaShadow.CANMIM.bit.MIM13 = 0;
    ECanaShadow.CANMIM.bit.MIM14 = 0;
    ECanaShadow.CANMIM.bit.MIM15 = 0;
    ECanaShadow.CANMIM.bit.MIM16 = 1;
    ECanaShadow.CANMIM.bit.MIM17 = 1;
    ECanaShadow.CANMIM.bit.MIM18 = 1;
    ECanaShadow.CANMIM.bit.MIM19 = 1;
    ECanaShadow.CANMIM.bit.MIM20 = 1;
    ECanaShadow.CANMIM.bit.MIM21 = 1;
    ECanaShadow.CANMIM.bit.MIM22 = 1;
    ECanaShadow.CANMIM.bit.MIM23 = 1;
    ECanaShadow.CANMIM.bit.MIM24 = 1;
    ECanaShadow.CANMIM.bit.MIM25 = 1;
    ECanaShadow.CANMIM.bit.MIM26 = 1;
    ECanaShadow.CANMIM.bit.MIM27 = 1;
    ECanaShadow.CANMIM.bit.MIM28 = 1;
    ECanaShadow.CANMIM.bit.MIM29 = 1;
    ECanaShadow.CANMIM.bit.MIM30 = 1;
    ECanaShadow.CANMIM.bit.MIM31 = 1;
    ECanaRegs.CANMIM.all = ECanaShadow.CANMIM.all;


    ECanaShadow.CANGIM.all = ECanaRegs.CANGIM.all;
    ECanaShadow.CANGIM.bit.GIL =0;            //Set CANGIM.GIL = 0;All global interrupts are mapped to the ECAN0INT interrupt line
                                              //Globalinterrupt level for the interrupts TCOF,WDIF,WUIF,BOIF,EPIF,RMLIF,AAIFandWLIF.
    ECanaShadow.CANGIM.bit.AAIM=1;
    ECanaShadow.CANGIM.bit.WDIM=1;
    ECanaShadow.CANGIM.bit.WUIM=1;
    ECanaShadow.CANGIM.bit.BOIM=1;
    ECanaShadow.CANGIM.bit.EPIM=1;
    ECanaShadow.CANGIM.bit.WLIM=1;


    ECanaShadow.CANGIM.bit.I1EN = 1 ;            //This bit globally enables all interrupts for the ECAN1INT line if the corresponding masks are set.
    ECanaShadow.CANGIM.bit.I0EN = 1 ;
    ECanaRegs.CANGIM.all = ECanaShadow.CANGIM.all;


//    ECanaShadow.CANMC.all = ECanaRegs.CANMC.all;
//    ECanaShadow.CANMC.bit.DBO    = 1;
//    ECanaRegs.CANMC.all = ECanaShadow.CANMC.all;

// TAn, RMPn, GIFn bits are all zero upon reset and are cleared again
//  as a matter of precaution.

    ECanaRegs.CANTA.all = 0xFFFFFFFF;   /* Clear all TAn bits */
    ECanaRegs.CANRMP.all = 0xFFFFFFFF;  /* Clear all RMPn bits */
    ECanaRegs.CANGIF0.all = 0xFFFFFFFF; /* Clear all interrupt flag bits */
    ECanaRegs.CANGIF1.all = 0xFFFFFFFF;

    EDIS;
}
//-----------------------------------------------
void CAN_InitCanbInterrupt(void)
{
    struct ECAN_REGS ECanbShadow;

    EALLOW;     // EALLOW enables access to protected bits

    //Mailbox Interrupt Level register (CANMIL) bit definitions   0 -> Int 9.5   1 -> Int 9.6
    ECanbShadow.CANMIL.all = ECanbRegs.CANMIL.all;
    ECanbShadow.CANMIL.bit.MIL0 = 1;
    ECanbShadow.CANMIL.bit.MIL1 = 1;
    ECanbShadow.CANMIL.bit.MIL2 = 1;
    ECanbShadow.CANMIL.bit.MIL3 = 1;
    ECanbShadow.CANMIL.bit.MIL4 = 1;
    ECanbShadow.CANMIL.bit.MIL5 = 1;
    ECanbShadow.CANMIL.bit.MIL6 = 1;
    ECanbShadow.CANMIL.bit.MIL7 = 1;
    ECanbShadow.CANMIL.bit.MIL8 = 1;
    ECanbShadow.CANMIL.bit.MIL9 = 1;
    ECanbShadow.CANMIL.bit.MIL10 = 1;
    ECanbShadow.CANMIL.bit.MIL11 = 1;
    ECanbShadow.CANMIL.bit.MIL12 = 1;
    ECanbShadow.CANMIL.bit.MIL13 = 1;
    ECanbShadow.CANMIL.bit.MIL14 = 1;
	ECanbShadow.CANMIL.bit.MIL15 = 1;
	
    ECanbShadow.CANMIL.bit.MIL16 = 1;
    ECanbShadow.CANMIL.bit.MIL17 = 1;
    ECanbShadow.CANMIL.bit.MIL18 = 1;
    ECanbShadow.CANMIL.bit.MIL19 = 1;
    ECanbShadow.CANMIL.bit.MIL20 = 1;
    ECanbShadow.CANMIL.bit.MIL21 = 1;
    ECanbShadow.CANMIL.bit.MIL22 = 1;
    ECanbShadow.CANMIL.bit.MIL23 = 1;
    ECanbShadow.CANMIL.bit.MIL24 = 1;
    ECanbShadow.CANMIL.bit.MIL25 = 1;
    ECanbShadow.CANMIL.bit.MIL26 = 1;
    ECanbShadow.CANMIL.bit.MIL27 = 1;
    ECanbShadow.CANMIL.bit.MIL28 = 1;
    ECanbShadow.CANMIL.bit.MIL29 = 1;
    ECanbShadow.CANMIL.bit.MIL30 = 1;
    ECanbShadow.CANMIL.bit.MIL31 = 1;
    ECanbRegs.CANMIL.all = ECanbShadow.CANMIL.all;

    //Mailbox Interrupt Mask register (CANMIM) bit definitions
    ECanbShadow.CANMIM.all = ECanbRegs.CANMIM.all;
    ECanbShadow.CANMIM.bit.MIM0 = 0;
    ECanbShadow.CANMIM.bit.MIM1 = 0;
    ECanbShadow.CANMIM.bit.MIM2 = 0;
    ECanbShadow.CANMIM.bit.MIM3 = 0;
    ECanbShadow.CANMIM.bit.MIM4 = 0;
    ECanbShadow.CANMIM.bit.MIM5 = 0;
    ECanbShadow.CANMIM.bit.MIM6 = 0;
    ECanbShadow.CANMIM.bit.MIM7 = 0;
    ECanbShadow.CANMIM.bit.MIM8 = 0;
    ECanbShadow.CANMIM.bit.MIM9 = 0;
    ECanbShadow.CANMIM.bit.MIM10 = 0;
    ECanbShadow.CANMIM.bit.MIM11 = 0;
    ECanbShadow.CANMIM.bit.MIM12 = 0;
    ECanbShadow.CANMIM.bit.MIM13 = 0;
    ECanbShadow.CANMIM.bit.MIM14 = 0;
	ECanbShadow.CANMIM.bit.MIM15 = 0;
    ECanbShadow.CANMIM.bit.MIM16 = 1;
    ECanbShadow.CANMIM.bit.MIM17 = 1;
    ECanbShadow.CANMIM.bit.MIM18 = 1;
    ECanbShadow.CANMIM.bit.MIM19 = 1;
    ECanbShadow.CANMIM.bit.MIM20 = 1;
    ECanbShadow.CANMIM.bit.MIM21 = 1;
    ECanbShadow.CANMIM.bit.MIM22 = 1;
    ECanbShadow.CANMIM.bit.MIM23 = 1;
    ECanbShadow.CANMIM.bit.MIM24 = 1;
    ECanbShadow.CANMIM.bit.MIM25 = 1;
    ECanbShadow.CANMIM.bit.MIM26 = 1;
    ECanbShadow.CANMIM.bit.MIM27 = 1;
    ECanbShadow.CANMIM.bit.MIM28 = 1;
    ECanbShadow.CANMIM.bit.MIM29 = 1;
    ECanbShadow.CANMIM.bit.MIM30 = 1;
    ECanbShadow.CANMIM.bit.MIM31 = 1;
    ECanbRegs.CANMIM.all = ECanbShadow.CANMIM.all;


    ECanbShadow.CANGIM.all = ECanbRegs.CANGIM.all;
    ECanbShadow.CANGIM.bit.GIL =0;            //Set CANGIM.GIL = 0;All global interrupts are mapped to the ECAN0INT interrupt line
                                              //Globalinterrupt level for the interrupts TCOF,WDIF,WUIF,BOIF,EPIF,RMLIF,AAIFandWLIF.
    ECanbShadow.CANGIM.bit.AAIM=1;
    ECanbShadow.CANGIM.bit.WDIM=1;
    ECanbShadow.CANGIM.bit.WUIM=1;
    ECanbShadow.CANGIM.bit.BOIM=1;
    ECanbShadow.CANGIM.bit.EPIM=1;
    ECanbShadow.CANGIM.bit.WLIM=1;


    ECanbShadow.CANGIM.bit.I1EN = 1 ;            //This bit globally enables all interrupts for the ECAN1INT line if the corresponding masks are set.
    ECanbShadow.CANGIM.bit.I0EN = 1 ;
    ECanbRegs.CANGIM.all = ECanbShadow.CANGIM.all;


//    ECanbShadow.CANMC.all = ECanbRegs.CANMC.all;
//    ECanbShadow.CANMC.bit.DBO    = 1;
//    ECanbRegs.CANMC.all = ECanbShadow.CANMC.all;

// TAn, RMPn, GIFn bits are all zero upon reset and are cleared again
//  as a matter of precaution.

    ECanbRegs.CANTA.all = 0xFFFFFFFF;   /* Clear all TAn bits */
    ECanbRegs.CANRMP.all = 0xFFFFFFFF;  /* Clear all RMPn bits */
    ECanbRegs.CANGIF0.all = 0xFFFFFFFF; /* Clear all interrupt flag bits */
    ECanbRegs.CANGIF1.all = 0xFFFFFFFF;

	EDIS;
	
    
}
void CAN_InitCanaMailBox(void)
{
    struct ECAN_REGS ECanaShadow;
    struct MBOX *pmbox;
    Uint16 i,msg_num;
    //
    // Mailboxes can be written to 16-bits or 32-bits at a time
    // Write to the MSGID field of TRANSMIT mailboxes MBOX0 - 15
    //
    pmbox = ( struct MBOX *)&ECanaMboxes;
    for(i=0;i<32;i++)
    {
		pmbox->MSGID.all = 0;
		pmbox->MDL.all = 0;
    	pmbox->MDH.all = 0;
		pmbox++;
    }
    pmbox = ( struct MBOX *)&ECanaMboxes;
    msg_num = IL_GetCan1TxMsgNum();
	for(i=0;i<msg_num;i++)
    {
		pmbox->MSGID.all = 0x80000000 | Can1TxMsgList[i].msgID;
		pmbox++;
    }
    ECanaMboxes.MBOX15.MSGID.bit.STDMSGID = UDS_RES_ADDR;

    //
    // Write to the MSGID field of RECEIVE mailboxes MBOX16 - 31
    //

	pmbox = ( struct MBOX *)&ECanaMboxes.MBOX16;
    msg_num = IL_GetCan1RxMsgNum();
	for(i=0;i<msg_num;i++)
    {
		pmbox->MSGID.all = 0x80000000 | Can1RxMsgList[i].msgID;
		pmbox++;
    }
	ECanaMboxes.MBOX30.MSGID.bit.STDMSGID = UDS_FUN_ADDR;
    ECanaMboxes.MBOX31.MSGID.bit.STDMSGID = UDS_PHY_ADDR;

    // Specify that 8 bits will be sent/received
    ECanaMboxes.MBOX0.MSGCTRL.bit.DLC = 8;
    ECanaMboxes.MBOX1.MSGCTRL.bit.DLC = 8;
    ECanaMboxes.MBOX2.MSGCTRL.bit.DLC = 8;
    ECanaMboxes.MBOX3.MSGCTRL.bit.DLC = 8;
    ECanaMboxes.MBOX4.MSGCTRL.bit.DLC = 8;
    ECanaMboxes.MBOX5.MSGCTRL.bit.DLC = 8;
    ECanaMboxes.MBOX6.MSGCTRL.bit.DLC = 8;
    ECanaMboxes.MBOX7.MSGCTRL.bit.DLC = 8;
    ECanaMboxes.MBOX8.MSGCTRL.bit.DLC = 8;
    ECanaMboxes.MBOX9.MSGCTRL.bit.DLC = 8;
    ECanaMboxes.MBOX10.MSGCTRL.bit.DLC = 8;
    ECanaMboxes.MBOX11.MSGCTRL.bit.DLC = 8;
    ECanaMboxes.MBOX12.MSGCTRL.bit.DLC = 8;
    ECanaMboxes.MBOX13.MSGCTRL.bit.DLC = 8;
    ECanaMboxes.MBOX14.MSGCTRL.bit.DLC = 8;
    ECanaMboxes.MBOX15.MSGCTRL.bit.DLC = 8;

    // Configure Mailboxes as tx or rx
    // Since this write is to the entire register (instead of a bit field)
    // a shadow register is not required.
    //
    ECanaShadow.CANMD.all = ECanaRegs.CANMD.all;

    ECanaShadow.CANMD.bit.MD0 = 0;//configure mailbox0 as TX mailbox
    ECanaShadow.CANMD.bit.MD1 = 0;//configure mailbox1 as TX mailbox
    ECanaShadow.CANMD.bit.MD2 = 0;//configure mailbox2 as TX mailbox
    ECanaShadow.CANMD.bit.MD3 = 0;//configure mailbox3 as TX mailbox
    ECanaShadow.CANMD.bit.MD4 = 0;//configure mailbox4 as TX mailbox
    ECanaShadow.CANMD.bit.MD5 = 0;//configure mailbox5 as TX mailbox
    ECanaShadow.CANMD.bit.MD6 = 0;//configure mailbox6 as TX mailbox
    ECanaShadow.CANMD.bit.MD7 = 0;//configure mailbox7 as TX mailbox
    ECanaShadow.CANMD.bit.MD8 = 0;//configure mailbox8 as TX mailbox
    ECanaShadow.CANMD.bit.MD9 = 0;//configure mailbox9 as TX mailbox
    ECanaShadow.CANMD.bit.MD10 = 0;//configure mailbox10 as TX mailbox
    ECanaShadow.CANMD.bit.MD11 = 0;//configure mailbox11 as TX mailbox
    ECanaShadow.CANMD.bit.MD12 = 0;//configure mailbox12 as TX mailbox
    ECanaShadow.CANMD.bit.MD13 = 0;//configure mailbox13 as TX mailbox
    ECanaShadow.CANMD.bit.MD14 = 0;//configure mailbox13 as TX mailbox
    ECanaShadow.CANMD.bit.MD15 = 0;//configure mailbox15 as TX mailbox

    ECanaShadow.CANMD.bit.MD16 = 1;//configure mailbox16 as RX mailbox
    ECanaShadow.CANMD.bit.MD17 = 1;//configure mailbox17 as RX mailbox
    ECanaShadow.CANMD.bit.MD18 = 1;//configure mailbox18 as RX mailbox
    ECanaShadow.CANMD.bit.MD19 = 1;//configure mailbox19 as RX mailbox
    ECanaShadow.CANMD.bit.MD20 = 1;//configure mailbox20 as RX mailbox
    ECanaShadow.CANMD.bit.MD21 = 1;//configure mailbox21 as RX mailbox
    ECanaShadow.CANMD.bit.MD22 = 1;//configure mailbox22 as RX mailbox
    ECanaShadow.CANMD.bit.MD23 = 1;//configure mailbox23 as RX mailbox
    ECanaShadow.CANMD.bit.MD24 = 1;//configure mailbox24 as RX mailbox
    ECanaShadow.CANMD.bit.MD25 = 1;//configure mailbox25 as RX mailbox
    ECanaShadow.CANMD.bit.MD26 = 1;//configure mailbox26 as RX mailbox
    ECanaShadow.CANMD.bit.MD27 = 1;//configure mailbox27 as RX mailbox
    ECanaShadow.CANMD.bit.MD28 = 1;//configure mailbox28 as RX mailbox
    ECanaShadow.CANMD.bit.MD29 = 1;//configure mailbox29 as RX mailbox
    ECanaShadow.CANMD.bit.MD30 = 1;//configure mailbox30 as RX mailbox
    ECanaShadow.CANMD.bit.MD31 = 1;//configure mailbox31 as RX mailbox
    ECanaRegs.CANMD.all = ECanaShadow.CANMD.all;

    //
    // Enable all Mailboxes
    // Since this write is to the entire register (instead of a bit field)
    // a shadow register is not required.
    //
    ECanaShadow.CANME.all = ECanaRegs.CANME.all;
    ECanaShadow.CANME.bit.ME0 = 1; //Enable mailbox0
    ECanaShadow.CANME.bit.ME1 = 1; //Enable mailbox1
    ECanaShadow.CANME.bit.ME2 = 1; //Enable mailbox2
    ECanaShadow.CANME.bit.ME3 = 1; //Enable mailbox3
    ECanaShadow.CANME.bit.ME4 = 1; //Enable mailbox4
    ECanaShadow.CANME.bit.ME5 = 1; //Enable mailbox5
    ECanaShadow.CANME.bit.ME6 = 1; //Enable mailbox6
    ECanaShadow.CANME.bit.ME7 = 1; //Enable mailbox7
    ECanaShadow.CANME.bit.ME8 = 1; //Enable mailbox8
    ECanaShadow.CANME.bit.ME9 = 1; //Enable mailbox9
    ECanaShadow.CANME.bit.ME10 = 1; //Enable mailbox10
    ECanaShadow.CANME.bit.ME11 = 1; //Enable mailbox11
    ECanaShadow.CANME.bit.ME12 = 1; //Enable mailbox12
    ECanaShadow.CANME.bit.ME13 = 1; //Enable mailbox13
    ECanaShadow.CANME.bit.ME14 = 1; //Enable mailbox14
    ECanaShadow.CANME.bit.ME15 = 1; //Enable mailbox15

    ECanaShadow.CANME.bit.ME16 = 1;//Enable mailbox16
    ECanaShadow.CANME.bit.ME17 = 1;//Enable mailbox17
    ECanaShadow.CANME.bit.ME18 = 1;//Enable mailbox18
    ECanaShadow.CANME.bit.ME19 = 1;//Enable mailbox19
    ECanaShadow.CANME.bit.ME20 = 1;//Enable mailbox20
    ECanaShadow.CANME.bit.ME21 = 1;//Enable mailbox21
    ECanaShadow.CANME.bit.ME22 = 1;//Enable mailbox22
    ECanaShadow.CANME.bit.ME23 = 1;//Enable mailbox23
    ECanaShadow.CANME.bit.ME24 = 1;//Enable mailbox24
    ECanaShadow.CANME.bit.ME25 = 1;//Enable mailbox25
    ECanaShadow.CANME.bit.ME26 = 1;//Enable mailbox26
    ECanaShadow.CANME.bit.ME27 = 1;//Enable mailbox27
    ECanaShadow.CANME.bit.ME28 = 1;//Enable mailbox28
    ECanaShadow.CANME.bit.ME29 = 1;//Enable mailbox29
    ECanaShadow.CANME.bit.ME30 = 1;//Enable mailbox30
    ECanaShadow.CANME.bit.ME31 = 1;//Enable mailbox31
    ECanaRegs.CANME.all = ECanaShadow.CANME.all;

    //
    // Since this write is to the entire register (instead of a bit field)
    // a shadow register is not required.
    //
    EALLOW;
}
void CAN_InitCanbMailBox(void)
{
    struct ECAN_REGS ECanbShadow;
	struct MBOX *pmbox;
    Uint16 i;
    //
    // Mailboxes can be written to 16-bits or 32-bits at a time
    // Write to the MSGID field of TRANSMIT mailboxes MBOX0 - 15
    //
     pmbox = ( struct MBOX *)&ECanbMboxes;
    for(i=0;i<32;i++)
    {
		pmbox->MSGID.all = 0;
		pmbox->MSGCTRL.all = 0;
		pmbox++;
    }

    ECanbMboxes.MBOX0.MSGID.bit.STDMSGID = 0x16;
    ECanbMboxes.MBOX1.MSGID.bit.STDMSGID = 0x20;
    ECanbMboxes.MBOX2.MSGID.bit.STDMSGID = 0x22;
    ECanbMboxes.MBOX3.MSGID.bit.STDMSGID = 0x24;
    ECanbMboxes.MBOX4.MSGID.bit.STDMSGID = 0x30;
    ECanbMboxes.MBOX5.MSGID.bit.STDMSGID = 0x60;
    ECanbMboxes.MBOX6.MSGID.bit.STDMSGID = 0xa0;
    ECanbMboxes.MBOX7.MSGID.bit.STDMSGID = 0xa4;
    ECanbMboxes.MBOX8.MSGID.bit.STDMSGID = 0xa8;
    ECanbMboxes.MBOX9.MSGID.bit.STDMSGID = XCP_RES_ID;
    ECanbMboxes.MBOX10.MSGID.bit.STDMSGID = 0xe8;//
    ECanbMboxes.MBOX11.MSGID.bit.STDMSGID = 0xf4;//
    ECanbMboxes.MBOX12.MSGID.bit.STDMSGID = 0x110;
    ECanbMboxes.MBOX13.MSGID.bit.STDMSGID = 0x120;
    ECanbMboxes.MBOX14.MSGID.bit.STDMSGID = 0x170;
    ECanbMboxes.MBOX15.MSGID.bit.STDMSGID = UDS_RES_ADDR;

    ECanbMboxes.MBOX16.MSGID.bit.STDMSGID = 0x27;
    ECanbMboxes.MBOX17.MSGID.bit.STDMSGID = 0x25;
    ECanbMboxes.MBOX18.MSGID.bit.STDMSGID = 0x26;
    ECanbMboxes.MBOX19.MSGID.bit.STDMSGID = 0x23;
    ECanbMboxes.MBOX20.MSGID.bit.STDMSGID = 0x14;
    ECanbMboxes.MBOX21.MSGID.bit.STDMSGID = 0xec;
    ECanbMboxes.MBOX22.MSGID.bit.STDMSGID = 0xf0;
    ECanbMboxes.MBOX23.MSGID.bit.STDMSGID = 0x15;
    ECanbMboxes.MBOX24.MSGID.bit.STDMSGID = 0x10;
    ECanbMboxes.MBOX25.MSGID.bit.STDMSGID = XCP_REQ_ID;
    ECanbMboxes.MBOX26.MSGID.bit.STDMSGID = UDS_FUN_ADDR;
    ECanbMboxes.MBOX27.MSGID.bit.STDMSGID = UDS_PHY_ADDR;
//    ECanbMboxes.MBOX28.MSGID.bit.STDMSGID = 0x108;
//    ECanbMboxes.MBOX29.MSGID.bit.STDMSGID = 0x110;
//    ECanbMboxes.MBOX30.MSGID.bit.STDMSGID = 0x112;
//    ECanbMboxes.MBOX31.MSGID.bit.STDMSGID = 0x114;

    // Specify that 8 bits will be sent/received
    ECanbMboxes.MBOX0.MSGCTRL.bit.DLC = 8;
    ECanbMboxes.MBOX1.MSGCTRL.bit.DLC = 8;
    ECanbMboxes.MBOX2.MSGCTRL.bit.DLC = 8;
    ECanbMboxes.MBOX3.MSGCTRL.bit.DLC = 8;
    ECanbMboxes.MBOX4.MSGCTRL.bit.DLC = 8;
    ECanbMboxes.MBOX5.MSGCTRL.bit.DLC = 8;
    ECanbMboxes.MBOX6.MSGCTRL.bit.DLC = 8;
    ECanbMboxes.MBOX7.MSGCTRL.bit.DLC = 8;
    ECanbMboxes.MBOX8.MSGCTRL.bit.DLC = 8;
    ECanbMboxes.MBOX9.MSGCTRL.bit.DLC = 8;
    ECanbMboxes.MBOX10.MSGCTRL.bit.DLC = 8;
    ECanbMboxes.MBOX11.MSGCTRL.bit.DLC = 8;
    ECanbMboxes.MBOX12.MSGCTRL.bit.DLC = 8;
    ECanbMboxes.MBOX13.MSGCTRL.bit.DLC = 8;
    ECanbMboxes.MBOX14.MSGCTRL.bit.DLC = 8;
    ECanbMboxes.MBOX15.MSGCTRL.bit.DLC = 8;


    // Configure Mailboxes as tx or rx
    // Since this write is to the entire register (instead of a bit field)
    // a shadow register is not required.
    //
    ECanbShadow.CANMD.all = ECanbRegs.CANMD.all;
    ECanbShadow.CANMD.bit.MD0 = 0;//configure mailbox0 as TX mailbox
    ECanbShadow.CANMD.bit.MD1 = 0;//configure mailbox1 as TX mailbox
    ECanbShadow.CANMD.bit.MD2 = 0;//configure mailbox2 as TX mailbox
    ECanbShadow.CANMD.bit.MD3 = 0;//configure mailbox3 as TX mailbox
    ECanbShadow.CANMD.bit.MD4 = 0;//configure mailbox4 as TX mailbox
    ECanbShadow.CANMD.bit.MD5 = 0;//configure mailbox5 as TX mailbox
    ECanbShadow.CANMD.bit.MD6 = 0;//configure mailbox6 as TX mailbox
    ECanbShadow.CANMD.bit.MD7 = 0;//configure mailbox7 as TX mailbox
    ECanbShadow.CANMD.bit.MD8 = 0;//configure mailbox8 as TX mailbox
    ECanbShadow.CANMD.bit.MD9 = 0;//configure mailbox9 as TX mailbox
    ECanbShadow.CANMD.bit.MD10 = 0;//configure mailbox10 as TX mailbox
    ECanbShadow.CANMD.bit.MD11 = 0;//configure mailbox11 as TX mailbox
    ECanbShadow.CANMD.bit.MD12 = 0;//configure mailbox12 as TX mailbox
    ECanbShadow.CANMD.bit.MD13 = 0;//configure mailbox13 as TX mailbox
    ECanbShadow.CANMD.bit.MD14 = 0;//configure mailbox13 as TX mailbox
    ECanbShadow.CANMD.bit.MD15 = 0;//configure mailbox15 as TX mailbox

    ECanbShadow.CANMD.bit.MD16 = 1;//configure mailbox16 as RX mailbox
    ECanbShadow.CANMD.bit.MD17 = 1;//configure mailbox17 as RX mailbox
    ECanbShadow.CANMD.bit.MD18 = 1;//configure mailbox18 as RX mailbox
    ECanbShadow.CANMD.bit.MD19 = 1;//configure mailbox19 as RX mailbox
    ECanbShadow.CANMD.bit.MD20 = 1;//configure mailbox20 as RX mailbox
    ECanbShadow.CANMD.bit.MD21 = 1;//configure mailbox21 as RX mailbox
    ECanbShadow.CANMD.bit.MD22 = 1;//configure mailbox22 as RX mailbox
    ECanbShadow.CANMD.bit.MD23 = 1;//configure mailbox23 as RX mailbox
    ECanbShadow.CANMD.bit.MD24 = 1;//configure mailbox24 as RX mailbox
    ECanbShadow.CANMD.bit.MD25 = 1;//configure mailbox25 as RX mailbox
    ECanbShadow.CANMD.bit.MD26 = 1;//configure mailbox26 as RX mailbox
    ECanbShadow.CANMD.bit.MD27 = 1;//configure mailbox27 as RX mailbox
    ECanbShadow.CANMD.bit.MD28 = 1;//configure mailbox28 as RX mailbox
    ECanbShadow.CANMD.bit.MD29 = 1;//configure mailbox29 as RX mailbox
    ECanbShadow.CANMD.bit.MD30 = 1;//configure mailbox30 as RX mailbox
    ECanbShadow.CANMD.bit.MD31 = 1;//configure mailbox31 as RX mailbox
    ECanbRegs.CANMD.all = ECanbShadow.CANMD.all;

    //
    // Enable all Mailboxes
    // Since this write is to the entire register (instead of a bit field)
    // a shadow register is not required.
    //
    ECanbShadow.CANME.all = ECanbRegs.CANME.all;
    ECanbShadow.CANME.bit.ME0 = 1; //Enable mailbox0
    ECanbShadow.CANME.bit.ME1 = 1; //Enable mailbox1
    ECanbShadow.CANME.bit.ME2 = 1; //Enable mailbox2
    ECanbShadow.CANME.bit.ME3 = 1; //Enable mailbox3
    ECanbShadow.CANME.bit.ME4 = 1; //Enable mailbox4
    ECanbShadow.CANME.bit.ME5 = 1; //Enable mailbox5
    ECanbShadow.CANME.bit.ME6 = 1; //Enable mailbox6
    ECanbShadow.CANME.bit.ME7 = 1; //Enable mailbox7
    ECanbShadow.CANME.bit.ME8 = 1; //Enable mailbox8
    ECanbShadow.CANME.bit.ME9 = 1; //Enable mailbox9
    ECanbShadow.CANME.bit.ME10 = 1; //Enable mailbox10
    ECanbShadow.CANME.bit.ME11 = 1; //Enable mailbox11
    ECanbShadow.CANME.bit.ME12 = 1; //Enable mailbox12
    ECanbShadow.CANME.bit.ME13 = 1; //Enable mailbox13
    ECanbShadow.CANME.bit.ME14 = 1; //Enable mailbox14
    ECanbShadow.CANME.bit.ME15 = 1; //Enable mailbox15

    ECanbShadow.CANME.bit.ME16 = 1;//Enable mailbox16
    ECanbShadow.CANME.bit.ME17 = 1;//Enable mailbox17
    ECanbShadow.CANME.bit.ME18 = 1;//Enable mailbox18
    ECanbShadow.CANME.bit.ME19 = 1;//Enable mailbox19
    ECanbShadow.CANME.bit.ME20 = 1;//Enable mailbox20
    ECanbShadow.CANME.bit.ME21 = 1;//Enable mailbox21
    ECanbShadow.CANME.bit.ME22 = 1;//Enable mailbox22
    ECanbShadow.CANME.bit.ME23 = 1;//Enable mailbox23
    ECanbShadow.CANME.bit.ME24 = 1;//Enable mailbox24
    ECanbShadow.CANME.bit.ME25 = 1;//Enable mailbox25
    ECanbShadow.CANME.bit.ME26 = 1;//Enable mailbox26
    ECanbShadow.CANME.bit.ME27 = 1;//Enable mailbox27
    ECanbShadow.CANME.bit.ME28 = 0;//Enable mailbox28
    ECanbShadow.CANME.bit.ME29 = 0;//Enable mailbox29
    ECanbShadow.CANME.bit.ME30 = 0;//Enable mailbox30
    ECanbShadow.CANME.bit.ME31 = 0;//Enable mailbox31
    ECanbRegs.CANME.all = ECanbShadow.CANME.all;

    //
    // Since this write is to the entire register (instead of a bit field)
    // a shadow register is not required.
    //
    EALLOW;
}

__interrupt void EcanAIsr(void)
{
    EINT ;  //打开全局中断
    ERTM ;

    struct ECAN_REGS ECanaShadow;
       //Uint32 RxDH,RxDL;
    uint8 rx_buf[8];
    uint16 can_buf[4];

    PieCtrlRegs.PIEACK.all = PIEACK_GROUP9;

    EALLOW;
    ECanaShadow.CANGIF1.all = ECanaRegs.CANGIF1.all;
    EDIS;
//接收数据
    if( (15<ECanaShadow.CANGIF1.bit.MIV1) && (ECanaShadow.CANGIF1.bit.MIV1<=29) )
    {
        RxMailBox = (CAN_Mailbox *)&ECanaMboxes.MBOX0;
        //Point to the mailbox
        RxMailBox = RxMailBox + ECanaShadow.CANGIF1.bit.MIV1;

        can_buf[0] = RxMailBox->MDL.byte.BYTE0 + (RxMailBox->MDL.byte.BYTE1<<8);
        can_buf[1] = RxMailBox->MDL.byte.BYTE2 + (RxMailBox->MDL.byte.BYTE3<<8);
        can_buf[2] = RxMailBox->MDH.byte.BYTE4 + (RxMailBox->MDH.byte.BYTE5<<8);
        can_buf[3] = RxMailBox->MDH.byte.BYTE6 + (RxMailBox->MDH.byte.BYTE7<<8);
        if(RxMailBox->MSGID.bit.IDE==0)
        {
            IL_Can1MessageRxHandle(RxMailBox->MSGID.bit.STDMSGID,can_buf);
        }
        else
        {
            IL_Can1MessageRxHandle(RxMailBox->MSGID.all&0x1FFFFFFF,can_buf);
        }
    }
    else if((ECanaShadow.CANGIF1.bit.MIV1==30)||(ECanaShadow.CANGIF1.bit.MIV1==31))
    {
    	RxMailBox = (CAN_Mailbox *)&ECanaMboxes.MBOX0;
        RxMailBox = RxMailBox + ECanaShadow.CANGIF1.bit.MIV1;
		
        rx_buf[0] = RxMailBox->MDL.byte.BYTE0;
        rx_buf[1] = RxMailBox->MDL.byte.BYTE1;
        rx_buf[2] = RxMailBox->MDL.byte.BYTE2;
        rx_buf[3] = RxMailBox->MDL.byte.BYTE3;
        rx_buf[4] = RxMailBox->MDH.byte.BYTE4;
        rx_buf[5] = RxMailBox->MDH.byte.BYTE5;
        rx_buf[6] = RxMailBox->MDH.byte.BYTE6;
        rx_buf[7] = RxMailBox->MDH.byte.BYTE7;
        TP_Can1ReceiveMessageHandler(RxMailBox->MSGID.bit.STDMSGID,rx_buf);
    }
    ECanaRegs.CANTA.all   = 0xFFFFFFFF;
    ECanaRegs.CANRMP.all  = 0xFFFFFFFF; /* Clear all RMPn bits */
    ECanaRegs.CANGIF0.all = 0xFFFFFFFF; /* Clear all interrupt flag bits */
    ECanaRegs.CANGIF1.all = 0xFFFFFFFF;
}

#pragma CODE_SECTION(EcanBIsr, ".TI.ramfunc");
__interrupt void EcanBIsr(void)  // eCAN-B
{
    EINT ;  //打开全局中断
    ERTM ;

    //
    // To receive more interrupts from this PIE group, acknowledge this
    // interrupt
    //
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP9;

    //
    // Next two lines for debug only to halt the processor here
    // Remove after inserting ISR Code
    //
    struct ECAN_REGS ECanbShadow;
    //Uint32 RxDH,RxDL;
    uint8 rx_buf[8];
    //uint16 can_buf[4];
    EALLOW;
    ECanbShadow.CANGIF1.all = ECanbRegs.CANGIF1.all;
    EDIS;

    if( ECanbShadow.CANGIF1.bit.MIV1 == 0 )
    {
        ;
    }

    if( (15<ECanbShadow.CANGIF1.bit.MIV1) && (ECanbShadow.CANGIF1.bit.MIV1<25) )
    {
        RxMailBox = (CAN_Mailbox *)&ECanbMboxes.MBOX0;

        //Point to the mailbox
        RxMailBox = RxMailBox + ECanbShadow.CANGIF1.bit.MIV1;

        rx_buf[0] = RxMailBox->MDL.byte.BYTE0 + (RxMailBox->MDL.byte.BYTE1<<8);
        rx_buf[1] = RxMailBox->MDL.byte.BYTE2 + (RxMailBox->MDL.byte.BYTE3<<8);
        rx_buf[2] = RxMailBox->MDH.byte.BYTE4 + (RxMailBox->MDH.byte.BYTE5<<8);
        rx_buf[3] = RxMailBox->MDH.byte.BYTE6 + (RxMailBox->MDH.byte.BYTE7<<8);
		IL_Can2MessageRxHandle(RxMailBox->MSGID.bit.STDMSGID,rx_buf);
    }
    else if((ECanbShadow.CANGIF1.bit.MIV1==26)||(ECanbShadow.CANGIF1.bit.MIV1==27)||(ECanbShadow.CANGIF1.bit.MIV1==25))
    {
        RxMailBox = (CAN_Mailbox *)&ECanbMboxes.MBOX0;
        RxMailBox = RxMailBox + ECanbShadow.CANGIF1.bit.MIV1;

        rx_buf[0] = RxMailBox->MDL.byte.BYTE0;
        rx_buf[1] = RxMailBox->MDL.byte.BYTE1;
        rx_buf[2] = RxMailBox->MDL.byte.BYTE2;
        rx_buf[3] = RxMailBox->MDL.byte.BYTE3;
        rx_buf[4] = RxMailBox->MDH.byte.BYTE4;
        rx_buf[5] = RxMailBox->MDH.byte.BYTE5;
        rx_buf[6] = RxMailBox->MDH.byte.BYTE6;
        rx_buf[7] = RxMailBox->MDH.byte.BYTE7;
        TP_Can2ReceiveMessageHandler(RxMailBox->MSGID.bit.STDMSGID,rx_buf);
    }
    ECanbRegs.CANTA.all   = 0xFFFFFFFF;
    ECanbRegs.CANRMP.all  = 0xFFFFFFFF; /* Clear all RMPn bits */
    ECanbRegs.CANGIF0.all = 0xFFFFFFFF; /* Clear all interrupt flag bits */
    ECanbRegs.CANGIF1.all = 0xFFFFFFFF;
}

void CAN_CanaSendMessage(const Uint32 can_id,uint8 *pbuf,Uint16 len)
{
	Uint16 i=0;
	
	for(i=0;i<16;i++)
	{
		MailBox = (CAN_Mailbox *)&ECanaMboxes.MBOX0;
		//Point to next mailbox
		MailBox = MailBox+i;
		if(((MailBox->MSGID.bit.IDE==0)&&((can_id&0x7FF)==MailBox->MSGID.bit.STDMSGID))||
		   ((MailBox->MSGID.bit.IDE==1)&&(can_id==(MailBox->MSGID.all&0x1FFFFFFF))))
		{
			MailBox->MDL.byte.BYTE0  = pbuf[0]&0x00FF;
			MailBox->MDL.byte.BYTE1  = (pbuf[0]>>8)&0x00FF;
			MailBox->MDL.byte.BYTE2  = pbuf[1]&0x00FF;
			MailBox->MDL.byte.BYTE3  = (pbuf[1]>>8)&0x00FF;
			MailBox->MDH.byte.BYTE4  = pbuf[2]&0x00FF;
			MailBox->MDH.byte.BYTE5  = (pbuf[2]>>8)&0x00FF;
			MailBox->MDH.byte.BYTE6  = pbuf[3]&0x00FF;
			MailBox->MDH.byte.BYTE7  = (pbuf[3]>>8)&0x00FF;

			ECanaRegs.CANTRS.all = (1 << i);  //Set TRS for all transmit mailboxes

			//while(ECanaRegs.CANTA.bit.TA0 == 0); // 等待发送成功
			//    ECanaRegs.CANTA.bit.TA0 = 1;         // 清除TA标志
			break;
		}
	}

}

void CAN_CanbSendMessage(const Uint32 can_id,uint16 *pbuf,Uint16 len)
{
        Uint16 i=0;

        for(i=0;i<16;i++)
        {
            MailBox = (CAN_Mailbox *)&ECanbMboxes.MBOX0;
            //Point to next mailbox
            MailBox = MailBox+i;
            if( can_id == MailBox->MSGID.bit.STDMSGID)
            {
                MailBox->MDL.byte.BYTE0  = pbuf[0]&0x00FF;
                MailBox->MDL.byte.BYTE1  = (pbuf[0]>>8)&0x00FF;
                MailBox->MDL.byte.BYTE2  = pbuf[1]&0x00FF;
                MailBox->MDL.byte.BYTE3  = (pbuf[1]>>8)&0x00FF;
                MailBox->MDH.byte.BYTE4  = pbuf[2]&0x00FF;
                MailBox->MDH.byte.BYTE5  = (pbuf[2]>>8)&0x00FF;
                MailBox->MDH.byte.BYTE6  = pbuf[3]&0x00FF;
                MailBox->MDH.byte.BYTE7  = (pbuf[3]>>8)&0x00FF;
                MailBox->MSGCTRL.bit.DLC = len;
                ECanbRegs.CANTRS.all = (1 << i);  //Set TRS for all transmit mailboxes
                break;
            }
        }
}
