/*
 * gpio.c
 *
 *  Created on: 20250709
 *      Author: panovation
 */

#include "DSP28x_Project.h"
#include "gpio.h"
#include "Data_Types.h"

Uint16 GPIO_isInitialised = FALSE;

void ConfigGpio(void)
{
    EALLOW;

//  GPIO-00 - PIN FUNCTION = PWM1A Upper arm for phase U
    GpioCtrlRegs.GPAMUX1.bit.GPIO0 = 1;     // 0=GPIO0,  1=EPWM1A,  2=Resv,  3=Resv
//  GpioCtrlRegs.GPADIR.bit.GPIO0 = 1;      // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO0 = 1;    // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO0 = 1;      // uncomment if --> Set High initially
//--------------------------------------------------------------------------------------
//  GPIO-01 - PIN FUNCTION = PWM1B PWM1A lower arm for phase U
    GpioCtrlRegs.GPAMUX1.bit.GPIO1 = 1;     // 0=GPIO1,  1=EPWM1B,  2=ECAP,  3=MFSRB
//  GpioCtrlRegs.GPADIR.bit.GPIO1 = 1;      // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO1 = 1;    // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO1 = 1;      // uncomment if --> Set High initially
//--------------------------------------------------------------------------------------
//  GPIO-02 - PIN FUNCTION = PWM2A Upper arm for phase V
    GpioCtrlRegs.GPAMUX1.bit.GPIO2 = 1;     // 0=GPIO2,  1=EPWM2A,  2=Resv,  3=Resv
//  GpioCtrlRegs.GPADIR.bit.GPIO2 = 0;      // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO2 = 1;    // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO2 = 1;      // uncomment if --> Set High initially
//--------------------------------------------------------------------------------------
//  GPIO-03 - PIN FUNCTION = PWM2B PWM1A lower arm for phase V
    GpioCtrlRegs.GPAMUX1.bit.GPIO3 = 1;     // 0=GPIO3,  1=EPWM2B,  2=ECAP,  3=MCLKRB
//  GpioCtrlRegs.GPADIR.bit.GPIO3 = 1;      // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO3 = 1;    // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO3 = 1;      // uncomment if --> Set High initially
//--------------------------------------------------------------------------------------
//  GPIO-04 - PIN FUNCTION = PWM3A  Upper arm for phase W
    GpioCtrlRegs.GPAMUX1.bit.GPIO4 = 1;     // 0=GPIO4,  1=EPWM3A,  2=Resv,  3=Resv
//  GpioCtrlRegs.GPADIR.bit.GPIO4 = 0;      // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO4 = 1;    // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO4 = 1;      // uncomment if --> Set High initially
//--------------------------------------------------------------------------------------
//  GPIO-05 - PIN FUNCTION = PWM3B  PWM1A lower arm for phase W
    GpioCtrlRegs.GPAMUX1.bit.GPIO5 =1;     // 0=GPIO5,  1=EPWM3B,  2=MFSR,  3=ECAP1
//  GpioCtrlRegs.GPADIR.bit.GPIO5 = 0;      // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO5 = 1;    // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO5 = 1;      // uncomment if --> Set High initially
//--------------------------------------------------------------------------------------

//  GPIO-06 - PIN FUNCTION = UVW over current protection not used by now
    GpioCtrlRegs.GPAMUX1.bit.GPIO6 = 0;     // 0=GPIO6,  1=EPWM4A,  2=EPWM,  3=YNCI, 4=EPWMSYNCO
    GpioCtrlRegs.GPADIR.bit.GPIO6 = 0;      // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO6 = 1;    // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO6 = 1;      // uncomment if --> Set High initially
//--------------------------------------------------------------------------------------

//  GPIO-07 - PIN FUNCTION = PWM GPIO Fan control Active High
    GpioCtrlRegs.GPAMUX1.bit.GPIO7 = 1;     // 0=GPIO7,  1=EPWM4B,  2=MCLKRA,  3=ECAP2
//  GpioCtrlRegs.GPADIR.bit.GPIO7 = 1;      // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO7 = 1;    // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO7 = 1;      // uncomment if --> Set High initially
//--------------------------------------------------------------------------------------

//  GPIO-08 - PIN FUNCTION = GPIO
//  GpioCtrlRegs.GPAMUX1.bit.GPIO8 = 0;     // 0=GPIO,  1=EPWM5A,  2=Resv,  3=ADCSOC-A
//  GpioCtrlRegs.GPADIR.bit.GPIO8 = 1;      // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO8 = 1;    // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO8 = 1;      // uncomment if --> Set High initially
//--------------------------------------------------------------------------------------
//  GPIO-09 - PIN FUNCTION = GPIO
//  GpioCtrlRegs.GPAMUX1.bit.GPIO9 = 0;     // 0=GPIO,  1=EPWM5B,  2=LINTX-A,  3=Resv
//  GpioCtrlRegs.GPADIR.bit.GPIO9 = 1;      // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO9 = 1;    // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO9 = 1;      // uncomment if --> Set High initially
//--------------------------------------------------------------------------------------

//  GPIO-10 - PIN FUNCTION = GPIO
//  GpioCtrlRegs.GPAMUX1.bit.GPIO10 = 0;    // 0=GPIO,  1=EPWM6A,  2=Resv,  3=ADCSOC-B
//  GpioCtrlRegs.GPADIR.bit.GPIO10 = 1;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO10 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO10 = 1;     // uncomment if --> Set High initially
//--------------------------------------------------------------------------------------

//  GPIO-11 - PIN FUNCTION = GPIO
//  GpioCtrlRegs.GPAMUX1.bit.GPIO11 = 0;    // 0=GPIO,  1=EPWM6B,  2=LINRX-A,  3=Resv
//  GpioCtrlRegs.GPADIR.bit.GPIO11 = 1;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO11 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO11 = 1;     // uncomment if --> Set High initially
//--------------------------------------------------------------------------------------

//  GPIO-12 - PIN FUNCTION = GPIO  Phase W over current
    GpioCtrlRegs.GPAPUD.bit.GPIO12 = 0;    // Enable pull-up on GPIO12 (TZ1)
    GpioCtrlRegs.GPAMUX1.bit.GPIO12 = 1;    // 0=GPIO12,  1=TZ1,  2=CANTXB,  3=MDXB
    GpioCtrlRegs.GPAQSEL1.bit.GPIO12 = 3;  // Asynch input GPIO12 (TZ1)
//  GpioCtrlRegs.GPADIR.bit.GPIO12 = 1;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO12 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO12 = 1;     // uncomment if --> Set High initially
//--------------------------------------------------------------------------------------

//  GPIO-13 - PIN FUNCTION = GPIO  Phase U over current
    GpioCtrlRegs.GPAPUD.bit.GPIO13 = 0;    // Enable pull-up on GPIO13 (TZ2)
    GpioCtrlRegs.GPAMUX1.bit.GPIO13 = 1;    // 0=GPIO13,  1=TZ2,  2=CANRXB,  3=MDRB
    GpioCtrlRegs.GPAQSEL1.bit.GPIO13 = 3;  // Asynch input GPIO13 (TZ2)
//  GpioCtrlRegs.GPADIR.bit.GPIO13 = 1;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO13 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO13 = 1;     // uncomment if --> Set High initially
//--------------------------------------------------------------------------------------

//  GPIO-14 - PIN FUNCTION = GPIO  Phase V over current
    GpioCtrlRegs.GPAPUD.bit.GPIO14 = 0;    // Enable pull-up on GPIO14 (TZ3)
    GpioCtrlRegs.GPAMUX1.bit.GPIO14 = 1;    // 0=GPIO14,  1=TZ3,  2=XHOLD,  3=SCITXDB ,4=MCLKXB
    GpioCtrlRegs.GPAQSEL1.bit.GPIO14 = 3;  // Asynch input GPIO14 (TZ3)
//  GpioCtrlRegs.GPADIR.bit.GPIO14 = 1;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO14 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO14 = 1;     // uncomment if --> Set High initially
//--------------------------------------------------------------------------------------

//  GPIO-15 - PIN FUNCTION = GPIO Lower bridge driver fault
//    GpioCtrlRegs.GPAPUD.bit.GPIO15 = 0;    // Enable pull-up on GPIO15 (TZ4)
//    GpioCtrlRegs.GPAMUX1.bit.GPIO15 = 1;    // 0=GPIO15,  1=TZ4,  2=XHOLDA,  3=SCIRXDB ,4=MFSXB
//    GpioCtrlRegs.GPAQSEL1.bit.GPIO15 = 3;  // Asynch input GPIO15 (TZ4)

    GpioCtrlRegs.GPAMUX1.bit.GPIO15 = 0;    // GPIO26/ECAP3/EQEP2I/MCLKXB
    GpioCtrlRegs.GPADIR.bit.GPIO15 = 0;     // 1=OUTput,  0=INput
    GpioCtrlRegs.GPAQSEL1.bit.GPIO15 = 0;     // Xintx Synch to SYSCLKOUT only
    GpioIntRegs.GPIOXINT1SEL.bit.GPIOSEL = 15;   // Xint1 is GPIO15
//  GpioCtrlRegs.GPADIR.bit.GPIO15 = 1;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO15 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO15 = 1;     // uncomment if --> Set High initially
//--------------------------------------------------------------------------------------
//--------------------------------------------------------------------------------------

//  GPIO-18 - PIN FUNCTION = GPIO18 feedWD
    GpioCtrlRegs.GPAMUX2.bit.GPIO18 = 0;    // 0=GPIO18,
    GpioCtrlRegs.GPADIR.bit.GPIO18 = 1;     // 1=OUTput,  0=INput
    GpioDataRegs.GPACLEAR.bit.GPIO18 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO18 = 1;     // uncomment if --> Set High initially

//  GPIO-19 - PIN FUNCTION = GPIO19 EEPROM WP when low can write and read
    GpioCtrlRegs.GPAMUX2.bit.GPIO19 = 0;    // 0=GPIO19,
    GpioCtrlRegs.GPADIR.bit.GPIO19 = 1;     // 1=OUTput,  0=INput
  	//GpioDataRegs.GPACLEAR.bit.GPIO19 = 1;   // uncomment if --> Set Low initially
//    GpioDataRegs.GPASET.bit.GPIO19 = 1;     // uncomment if --> Set High initially
	GpioDataRegs.GPADAT.bit.GPIO19 = 0;
	
//  GPIO-20 - PIN FUNCTION = CANTXB
    GpioCtrlRegs.GPAPUD.bit.GPIO20 = 0;   //Enable pull-up for GPIO20(CANTXB)
    GpioCtrlRegs.GPAMUX2.bit.GPIO20 = 3;    // GPIO20/EQEP1A/MDX/CANTXB
//  GpioCtrlRegs.GPADIR.bit.GPIO20 = 0;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO20 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO20 = 1;     // uncomment if --> Set High initially

//  GPIO-21 - PIN FUNCTION = CANRXB
    GpioCtrlRegs.GPAPUD.bit.GPIO21 = 0;  // Enable pull-up for GPIO21(CANRXB)
    GpioCtrlRegs.GPAMUX2.bit.GPIO21 = 3;    // GPIO21/EQEP1B/MDR/CANRXB
    GpioCtrlRegs.GPAQSEL2.bit.GPIO21 = 3; // Asynch qual for GPIO21 (CANRXB)
//  GpioCtrlRegs.GPADIR.bit.GPIO21 = 1;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO21 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO21 = 1;     // uncomment if --> Set High initially

//  GPIO-22 - PIN FUNCTION = GPIO22
    GpioCtrlRegs.GPAMUX2.bit.GPIO22 = 0;    // 0=GPIO,
    GpioCtrlRegs.GPADIR.bit.GPIO22 = 1;     // 1=OUTput,  0=INput
    GpioDataRegs.GPACLEAR.bit.GPIO22 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO22 = 1;     // uncomment if --> Set High initially

//  GPIO-23 - PIN FUNCTION = GPIO23
    GpioCtrlRegs.GPAMUX2.bit.GPIO23 = 0;    // 0=GPIO,
    GpioCtrlRegs.GPADIR.bit.GPIO23 = 1;     // 1=OUTput,  0=INput
    GpioDataRegs.GPACLEAR.bit.GPIO23 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO23 = 1;     // uncomment if --> Set High initially

//  GPIO-26 - PIN FUNCTION = XINT
    GpioCtrlRegs.GPAMUX2.bit.GPIO26 = 0;    // GPIO26/ECAP3/EQEP2I/MCLKXB
    GpioCtrlRegs.GPADIR.bit.GPIO26 = 0;     // 1=OUTput,  0=INput
    GpioCtrlRegs.GPAQSEL2.bit.GPIO26 = 0;     // Xintx Synch to SYSCLKOUT only
    GpioIntRegs.GPIOXINT2SEL.bit.GPIOSEL = 26;   // Xint2 is GPIO26
//  GpioDataRegs.GPACLEAR.bit.GPIO26 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO26 = 1;     // uncomment if --> Set High initially

//  GPIO-30 - PIN FUNCTION = CANRXA
    GpioCtrlRegs.GPAPUD.bit.GPIO30 = 0;   // Enable pull-up for GPIO30 (CANRXA)
    GpioCtrlRegs.GPAMUX2.bit.GPIO30 = 1;    // GPIO30/CANRXA/XA18
    GpioCtrlRegs.GPAQSEL2.bit.GPIO30 = 3;   // Asynch qual for GPIO30 (CANRXA)
//  GpioCtrlRegs.GPADIR.bit.GPIO30 = 1;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO30 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO30 = 1;     // uncomment if --> Set High initially

//  GPIO-31 - PIN FUNCTION = CANTXA
    GpioCtrlRegs.GPAPUD.bit.GPIO31 = 0;  //Enable pull-up for GPIO31 (CANTXA)
    GpioCtrlRegs.GPAMUX2.bit.GPIO31 = 1;    // GPIO31/CANTXA/XA17
//  GpioCtrlRegs.GPADIR.bit.GPIO31 = 1;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPACLEAR.bit.GPIO31 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPASET.bit.GPIO31 = 1;     // uncomment if --> Set High initially



    /* GPIO B Mux 1 Register (GPIO32 to 47)*/
//  GPIO-32 - PIN FUNCTION = SDA
    GpioCtrlRegs.GPBPUD.bit.GPIO32 = 0;    // Enable pull-up for GPIO32 (SDAA)
    GpioCtrlRegs.GPBMUX1.bit.GPIO32 = 1;    // GPIO32/SDAA/EPWMSYNCI/ADCSOCAO
    GpioCtrlRegs.GPBQSEL1.bit.GPIO32 = 3;  // Asynch input GPIO32 (SDAA)
//  GpioCtrlRegs.GPBDIR.bit.GPIO32 = 1;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPBCLEAR.bit.GPIO32 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO32 = 1;     // uncomment if --> Set High initially

//  GPIO-33 - PIN FUNCTION = SCL
    GpioCtrlRegs.GPBPUD.bit.GPIO33 = 0;    // Enable pull-up for GPIO33 (SCLA)
    GpioCtrlRegs.GPBMUX1.bit.GPIO33 = 1;    // GPIO33/SCLA/EPWMSYNCO/ADCSOCBO
    GpioCtrlRegs.GPBQSEL1.bit.GPIO33 = 3;  // Asynch input GPIO33 (SCLA)
//  GpioCtrlRegs.GPBDIR.bit.GPIO33 = 1;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPBCLEAR.bit.GPIO33 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO33 = 1;     // uncomment if --> Set High initially

//  GPIO-39 - PIN FUNCTION = GPIO Wake up signal
    GpioCtrlRegs.GPBMUX1.bit.GPIO39 = 0;    // 0=GPIO,
    GpioCtrlRegs.GPBDIR.bit.GPIO39 = 1;     // 1=OUTput,  0=INput
    GpioDataRegs.GPBCLEAR.bit.GPIO39 = 1;   // uncomment if --> Set Low initially
//    GpioDataRegs.GPBSET.bit.GPIO39 = 1;     // uncomment if --> Set High initially

//  GPIO-42 - PIN FUNCTION = GPIO cover open detect low-> cover not open
    GpioCtrlRegs.GPBMUX1.bit.GPIO42 = 0;    // 0=GPIO,
    GpioCtrlRegs.GPBDIR.bit.GPIO42 = 0;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPBCLEAR.bit.GPIO42 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO42 = 1;     // uncomment if --> Set High initially

//  GPIO-45 - PIN FUNCTION = GPIO Output Gate drive enable
    GpioCtrlRegs.GPBMUX1.bit.GPIO45 = 0;    // 0=GPIO,
    GpioCtrlRegs.GPBDIR.bit.GPIO45 = 1;     // 1=OUTput,  0=INput
    GpioDataRegs.GPBCLEAR.bit.GPIO45 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO45 = 1;     // uncomment if --> Set High initially

//  GPIO-46 - PIN FUNCTION = GPIO output  NTC temp switch, High -> High temp  Low -> Low temp
    GpioCtrlRegs.GPBMUX1.bit.GPIO46 = 0;    // 0=GPIO,
    GpioCtrlRegs.GPBDIR.bit.GPIO46 = 1;     // 1=OUTput,  0=INput
    GpioDataRegs.GPBCLEAR.bit.GPIO46 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO46 = 1;     // uncomment if --> Set High initially

//  GPIO-47 - PIN FUNCTION = GPIO key detect active high
    GpioCtrlRegs.GPBMUX1.bit.GPIO47 = 0;    // 0=GPIO,
    GpioCtrlRegs.GPBDIR.bit.GPIO47 = 0;     // 1=OUTput,  0=INput
    GpioCtrlRegs.GPBPUD.bit.GPIO47 = 1;
//  GpioDataRegs.GPBCLEAR.bit.GPIO47 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO47 = 1;     // uncomment if --> Set High initially


    /* GPIO B Mux 2 Register (GPIO48 to 63)*/
//  GPIO-48 - PIN FUNCTION = XINT
    GpioCtrlRegs.GPBMUX2.bit.GPIO48 = 0;    // GPIO48/ECAP5/XD31
    GpioCtrlRegs.GPBDIR.bit.GPIO48 = 0;     // 1=OUTput,  0=INput
    GpioCtrlRegs.GPBQSEL2.bit.GPIO48 = 0;     //Xintx Synch to SYSCLKOUT only
    GpioIntRegs.GPIOXINT3SEL.bit.GPIOSEL = 48 - 32;  // Xint3 is GPIO48
//  GpioDataRegs.GPBCLEAR.bit.GPIO48 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO48 = 1;     // uncomment if --> Set High initially

//  GPIO-49 - PIN FUNCTION = XINT
    GpioCtrlRegs.GPBMUX2.bit.GPIO49 = 0;    // GPIO48/ECAP5/XD31
    GpioCtrlRegs.GPBDIR.bit.GPIO49 = 0;     // 1=OUTput,  0=INput
    GpioCtrlRegs.GPBQSEL2.bit.GPIO49 = 0;     //Xintx Synch to SYSCLKOUT only
    GpioIntRegs.GPIOXINT4SEL.bit.GPIOSEL = 49 - 32;  // Xint4 is GPIO49
//  GpioDataRegs.GPBCLEAR.bit.GPIO49 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO49 = 1;     // uncomment if --> Set High initially

//  GPIO-50 - PIN FUNCTION = Input External low side input 2
    GpioCtrlRegs.GPBMUX2.bit.GPIO50 = 0;    // GPIO50/EQEP1A/XD29
    GpioCtrlRegs.GPBDIR.bit.GPIO50 = 0;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPBCLEAR.bit.GPIO50 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO50 = 1;     // uncomment if --> Set High initially

//  GPIO-51 - PIN FUNCTION = Input External low side input 3
    GpioCtrlRegs.GPBMUX2.bit.GPIO51 = 0;    // GPIO51/EQEP1B/XD28
    GpioCtrlRegs.GPBDIR.bit.GPIO51 = 0;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPBCLEAR.bit.GPIO51 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO51 = 1;     // uncomment if --> Set High initially

//  GPIO-52 - PIN FUNCTION = Output PWM buffer active low
    GpioCtrlRegs.GPBMUX2.bit.GPIO52 = 0;    // GPIO52/EQEP1S/XD27
    GpioCtrlRegs.GPBDIR.bit.GPIO52 = 1;     // 1=OUTput,  0=INput
    GpioDataRegs.GPBCLEAR.bit.GPIO52 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO52 = 1;     // uncomment if --> Set High initially

//  GPIO-53 - PIN FUNCTION = Input Reserved for external high side input
    GpioCtrlRegs.GPBMUX2.bit.GPIO53 = 0;    // GPIO53/EQEP1I/XD26
    GpioCtrlRegs.GPBDIR.bit.GPIO53 = 0;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPBCLEAR.bit.GPIO53 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO53 = 1;     // uncomment if --> Set High initially

//  GPIO-54 - PIN FUNCTION = SPISIMOA
    GpioCtrlRegs.GPBPUD.bit.GPIO54 = 0; //Enable pull-up on GPIO54 (SPISIMOA)
    GpioCtrlRegs.GPBQSEL2.bit.GPIO54 = 3; // Asynch input GPIO16 (SPISIMOA)
    GpioCtrlRegs.GPBMUX2.bit.GPIO54 = 1;    //  GPIO54/SPISIMOA/XD25
//  GpioCtrlRegs.GPBDIR.bit.GPIO54 = 0;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPBCLEAR.bit.GPIO54 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO54 = 1;     // uncomment if --> Set High initially

//  GPIO-55 - PIN FUNCTION = SPISOMIA
    GpioCtrlRegs.GPBPUD.bit.GPIO55 = 0; //Enable pull-up on GPIO55 (SPISOMIA)
    GpioCtrlRegs.GPBQSEL2.bit.GPIO55 = 3; // Asynch input GPIO16 (SPISOMIA)
    GpioCtrlRegs.GPBMUX2.bit.GPIO55 = 1;    // GPIO55/SPISOMIA/XD24
//  GpioCtrlRegs.GPBDIR.bit.GPIO55 = 0;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPBCLEAR.bit.GPIO55 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO55 = 1;     // uncomment if --> Set High initially

//  GPIO-56 - PIN FUNCTION = SPICLKA
    GpioCtrlRegs.GPBPUD.bit.GPIO56 = 0; //Enable pull-up on GPIO56 (SPICLKA)
    GpioCtrlRegs.GPBQSEL2.bit.GPIO56 = 3; // Asynch input GPIO16 (SPICLKA)
    GpioCtrlRegs.GPBMUX2.bit.GPIO56 = 1;    // GPIO56/SPICLKA/XD23
//  GpioCtrlRegs.GPBDIR.bit.GPIO56 = 0;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPBCLEAR.bit.GPIO56 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO56 = 1;     // uncomment if --> Set High initially

//  GPIO-57 - PIN FUNCTION = SPISTEA
    GpioCtrlRegs.GPBPUD.bit.GPIO57 = 0; //Enable pull-up on GPIO57 (SPISTEA)
    GpioCtrlRegs.GPBQSEL2.bit.GPIO57 = 3; // Asynch input GPIO16 (SPISTEA)
    GpioCtrlRegs.GPBMUX2.bit.GPIO57 = 1;    // GPIO57/SPISTEA/XD22
//  GpioCtrlRegs.GPBDIR.bit.GPIO57 = 0;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO57 = 1;     // uncomment if --> Set High initially

//  GPIO-58 - PIN FUNCTION = Output external output2
    GpioCtrlRegs.GPBMUX2.bit.GPIO58 = 0;    // GPIO58/MCLKRA/XD21
    GpioCtrlRegs.GPBDIR.bit.GPIO58 = 1;     // 1=OUTput,  0=INput
    GpioDataRegs.GPBCLEAR.bit.GPIO58 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO58 = 1;     // uncomment if --> Set High initially

//  GPIO-60 - PIN FUNCTION = XINT Input Over voltage signal Active low
    GpioCtrlRegs.GPBMUX2.bit.GPIO60 = 0;    // GPIO60/MCLKRB/XD19
    GpioCtrlRegs.GPBDIR.bit.GPIO60 = 0;     // 1=OUTput,  0=INput
    GpioCtrlRegs.GPBQSEL2.bit.GPIO60 = 0;   //Xintx Synch to SYSCLKOUT only
    GpioIntRegs.GPIOXINT5SEL.bit.GPIOSEL = 60 - 32;   // Xint5 is GPIO60
//  GpioDataRegs.GPBCLEAR.bit.GPIO60 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO60 = 1;     // uncomment if --> Set High initially
    
//  GPIO-61 - PIN FUNCTION = Output Resolver sample signal
    GpioCtrlRegs.GPBMUX2.bit.GPIO61 = 0;    // GPIO61/MFSRB/XD18
    GpioCtrlRegs.GPBDIR.bit.GPIO61 = 1;     // 1=OUTput,  0=INput
    GpioDataRegs.GPBCLEAR.bit.GPIO61 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO61 = 1;     // uncomment if --> Set High initially

//  GPIO-63 - PIN FUNCTION = Input Resolver LOT fault active low
    GpioCtrlRegs.GPBMUX2.bit.GPIO63 = 0;    // GPIO63/SCITXDC/XD16
    GpioCtrlRegs.GPBDIR.bit.GPIO63 = 0;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPBCLEAR.bit.GPIO63 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPBSET.bit.GPIO63 = 1;     // uncomment if --> Set High initially


    /*GPIO C Mux 1 Register (GPIO64 to 79)*/
//  GPIO-64 - PIN FUNCTION = Output reserved for further use
    GpioCtrlRegs.GPCMUX1.bit.GPIO64 = 0;    // GPIO64/XD15
    GpioCtrlRegs.GPCDIR.bit.GPIO64 = 1;     // 1=OUTput,  0=INput
    GpioDataRegs.GPCCLEAR.bit.GPIO64 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPCSET.bit.GPIO64 = 1;     // uncomment if --> Set High initially

//  GPIO-65 - PIN FUNCTION = Input reserved for further use
    GpioCtrlRegs.GPCMUX1.bit.GPIO65 = 0;    // GPIO65/XD14
    GpioCtrlRegs.GPCDIR.bit.GPIO65 = 0;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPCCLEAR.bit.GPIO65 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPCSET.bit.GPIO65 = 1;     // uncomment if --> Set High initially

//  GPIO-76 - PIN FUNCTION = Input Resolver DOS fault active low
    GpioCtrlRegs.GPCMUX1.bit.GPIO76 = 0;    // GPIO76/XD3
    GpioCtrlRegs.GPCDIR.bit.GPIO76 = 0;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPCCLEAR.bit.GPIO76 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPCSET.bit.GPIO76 = 1;     // uncomment if --> Set High initially

//  GPIO-79 - PIN FUNCTION = Output Resolver reset
    GpioCtrlRegs.GPCMUX1.bit.GPIO79 = 0;    //GPIO79/XD0
    GpioCtrlRegs.GPCDIR.bit.GPIO79 = 1;     // 1=OUTput,  0=INput
//    GpioDataRegs.GPCCLEAR.bit.GPIO79 = 1;   // uncomment if --> Set Low initially
  GpioDataRegs.GPCSET.bit.GPIO79 = 1;     // uncomment if --> Set High initially

    // GPIO C Mux 2 Register (GPIO80 to 95)
//  GPIO-80 - PIN FUNCTION =  Output Resolver mode select
    GpioCtrlRegs.GPCMUX2.bit.GPIO80 = 0;    //GPIO80/XA8
    GpioCtrlRegs.GPCDIR.bit.GPIO80 = 1;     // 1=OUTput,  0=INput
    GpioDataRegs.GPCCLEAR.bit.GPIO80 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPCSET.bit.GPIO80 = 1;     // uncomment if --> Set High initially

//  GPIO-81 - PIN FUNCTION = Output Resolver mode select
    GpioCtrlRegs.GPCMUX2.bit.GPIO81 = 0;    //GPIO81/XA9
    GpioCtrlRegs.GPCDIR.bit.GPIO81 = 1;     // 1=OUTput,  0=INput
    GpioDataRegs.GPCCLEAR.bit.GPIO81 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPCSET.bit.GPIO81 = 1;     // uncomment if --> Set High initially

//  GPIO-82 - PIN FUNCTION = Input  WatchDog fault input
    GpioCtrlRegs.GPCMUX2.bit.GPIO82 = 0;    //GPIO82/XA10
    GpioCtrlRegs.GPCDIR.bit.GPIO82 = 0;     // 1=OUTput,  0=INput
//  GpioDataRegs.GPCCLEAR.bit.GPIO82 = 1;   // uncomment if --> Set Low initially
//  GpioDataRegs.GPCSET.bit.GPIO82 = 1;     // uncomment if --> Set High initially




    EDIS;

    GPIO_isInitialised = TRUE;
}



