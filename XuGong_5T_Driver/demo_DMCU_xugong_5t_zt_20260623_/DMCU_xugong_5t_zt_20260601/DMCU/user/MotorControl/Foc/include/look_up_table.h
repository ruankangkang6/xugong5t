#ifndef LOOK_UP_TABLE_H
#define LOOK_UP_TABLE_H
/*
 * drive_defvar.h
 *
 *  Created on: 2020年5月21日
 *      Author: admin
 */
#include"Data_Types.h"
#include"function.h"

#define LOOK_UP_TABLE_LOW_VOLTAGE       260
#define LOOK_UP_TABLE_RATED_VOLTAGE     307
#define LOOK_UP_TABLE_HIGH_VOLTAGE      350

#define MtrTrqLmt_Row (3U)//MtrTrqLmt Table Row
#define MtrTrqLmt_Column (14U)//MtrTrqLmt Table Column
extern float32 CALI_MtrTrqLmt_Table[MtrTrqLmt_Row*MtrTrqLmt_Column];
extern float32 CALI_MtrTrqLmt_Udc_AxisY[];
extern float32 CALI_MtrTrqLmt_MtrSpd_AxisX[];
extern LookUpTable_S MtrTrqLmt_ConstN;
 /******************************************************************************/
 /****************------母线低压，各转速下id、iq曲线------************************/
 /******************************************************************************/
extern sint16 G_Id1000_lowVdc[][2];
extern uint16 G_Id1000_lowVdc_Lng;
extern sint16 G_Iq1000_lowVdc[][2];
extern uint16 G_Iq1000_lowVdc_Lng;

extern sint16 G_Id1990_lowVdc[][2];
extern uint16 G_Id1990_lowVdc_Lng;
extern sint16 G_Iq1990_lowVdc[][2];
extern uint16 G_Iq1990_lowVdc_Lng;

extern sint16 G_Id2500_lowVdc[][2];
extern uint16 G_Id2500_lowVdc_Lng;
extern sint16 G_Iq2500_lowVdc[][2];
extern uint16 G_Iq2500_lowVdc_Lng;

extern sint16 G_Id3000_lowVdc[][2];
extern uint16 G_Id3000_lowVdc_Lng;
extern sint16 G_Iq3000_lowVdc[][2];
extern uint16 G_Iq3000_lowVdc_Lng;

extern sint16 G_Id3500_lowVdc[][2];
extern uint16 G_Id3500_lowVdc_Lng;
extern sint16 G_Iq3500_lowVdc[][2];
extern uint16 G_Iq3500_lowVdc_Lng;

extern sint16 G_Id4000_lowVdc[][2];
extern uint16 G_Id4000_lowVdc_Lng;
extern sint16 G_Iq4000_lowVdc[][2];
extern uint16 G_Iq4000_lowVdc_Lng;

extern sint16 G_Id4500_lowVdc[][2];
extern uint16 G_Id4500_lowVdc_Lng;
extern sint16 G_Iq4500_lowVdc[][2];
extern uint16 G_Iq4500_lowVdc_Lng;

extern sint16 G_Id5000_lowVdc[][2];
extern uint16 G_Id5000_lowVdc_Lng;
extern sint16 G_Iq5000_lowVdc[][2];
extern uint16 G_Iq5000_lowVdc_Lng;

extern sint16 G_Id5500_lowVdc[][2];
extern uint16 G_Id5500_lowVdc_Lng;
extern sint16 G_Iq5500_lowVdc[][2];
extern uint16 G_Iq5500_lowVdc_Lng;

extern sint16 G_Id6000_lowVdc[][2];
extern uint16 G_Id6000_lowVdc_Lng;
extern sint16 G_Iq6000_lowVdc[][2];
extern uint16 G_Iq6000_lowVdc_Lng;

extern sint16 G_Id6500_lowVdc[][2];
extern uint16 G_Id6500_lowVdc_Lng;
extern sint16 G_Iq6500_lowVdc[][2];
extern uint16 G_Iq6500_lowVdc_Lng;

extern sint16 G_Id7000_lowVdc[][2];
extern uint16 G_Id7000_lowVdc_Lng;
extern sint16 G_Iq7000_lowVdc[][2];
extern uint16 G_Iq7000_lowVdc_Lng;

extern sint16 G_Id7500_lowVdc[][2];
extern uint16 G_Id7500_lowVdc_Lng;
extern sint16 G_Iq7500_lowVdc[][2];
extern uint16 G_Iq7500_lowVdc_Lng;

extern sint16 G_Id8000_lowVdc[][2];
extern uint16 G_Id8000_lowVdc_Lng;
extern sint16 G_Iq8000_lowVdc[][2];
extern uint16 G_Iq8000_lowVdc_Lng;

extern sint16 G_Id1000_ratedVdc[][2];
extern uint16 G_Id1000_ratedVdc_Lng;
extern sint16 G_Iq1000_ratedVdc[][2];
extern uint16 G_Iq1000_ratedVdc_Lng;

extern sint16 G_Id1990_ratedVdc[][2];
extern uint16 G_Id1990_ratedVdc_Lng;
extern sint16 G_Iq1990_ratedVdc[][2];
extern uint16 G_Iq1990_ratedVdc_Lng;

extern sint16 G_Id2500_ratedVdc[][2];
extern uint16 G_Id2500_ratedVdc_Lng;
extern sint16 G_Iq2500_ratedVdc[][2];
extern uint16 G_Iq2500_ratedVdc_Lng;

extern sint16 G_Id3000_ratedVdc[][2];
extern uint16 G_Id3000_ratedVdc_Lng;
extern sint16 G_Iq3000_ratedVdc[][2];
extern uint16 G_Iq3000_ratedVdc_Lng;

extern sint16 G_Id3500_ratedVdc[][2];
extern uint16 G_Id3500_ratedVdc_Lng;
extern sint16 G_Iq3500_ratedVdc[][2];
extern uint16 G_Iq3500_ratedVdc_Lng;

extern sint16 G_Id4000_ratedVdc[][2];
extern uint16 G_Id4000_ratedVdc_Lng;
extern sint16 G_Iq4000_ratedVdc[][2];
extern uint16 G_Iq4000_ratedVdc_Lng;

extern sint16 G_Id4500_ratedVdc[][2];
extern uint16 G_Id4500_ratedVdc_Lng;
extern sint16 G_Iq4500_ratedVdc[][2];
extern uint16 G_Iq4500_ratedVdc_Lng;

extern sint16 G_Id5000_ratedVdc[][2];
extern uint16 G_Id5000_ratedVdc_Lng;
extern sint16 G_Iq5000_ratedVdc[][2];
extern uint16 G_Iq5000_ratedVdc_Lng;

extern sint16 G_Id5500_ratedVdc[][2];
extern uint16 G_Id5500_ratedVdc_Lng;
extern sint16 G_Iq5500_ratedVdc[][2];
extern uint16 G_Iq5500_ratedVdc_Lng;

extern sint16 G_Id6000_ratedVdc[][2];
extern uint16 G_Id6000_ratedVdc_Lng;
extern sint16 G_Iq6000_ratedVdc[][2];
extern uint16 G_Iq6000_ratedVdc_Lng;

extern sint16 G_Id6500_ratedVdc[][2];
extern uint16 G_Id6500_ratedVdc_Lng;
extern sint16 G_Iq6500_ratedVdc[][2];
extern uint16 G_Iq6500_ratedVdc_Lng;

extern sint16 G_Id7000_ratedVdc[][2];
extern uint16 G_Id7000_ratedVdc_Lng;
extern sint16 G_Iq7000_ratedVdc[][2];
extern uint16 G_Iq7000_ratedVdc_Lng;

extern sint16 G_Id7500_ratedVdc[][2];
extern uint16 G_Id7500_ratedVdc_Lng;
extern sint16 G_Iq7500_ratedVdc[][2];
extern uint16 G_Iq7500_ratedVdc_Lng;

extern sint16 G_Id8000_ratedVdc[][2];
extern uint16 G_Id8000_ratedVdc_Lng;
extern sint16 G_Iq8000_ratedVdc[][2];
extern uint16 G_Iq8000_ratedVdc_Lng;

extern sint16 G_Id1000_highVdc[][2];
extern uint16 G_Id1000_highVdc_Lng;
extern sint16 G_Iq1000_highVdc[][2];
extern uint16 G_Iq1000_highVdc_Lng;

extern sint16 G_Id1990_highVdc[][2];
extern uint16 G_Id1990_highVdc_Lng;
extern sint16 G_Iq1990_highVdc[][2];
extern uint16 G_Iq1990_highVdc_Lng;

extern sint16 G_Id2500_highVdc[][2];
extern uint16 G_Id2500_highVdc_Lng;
extern sint16 G_Iq2500_highVdc[][2];
extern uint16 G_Iq2500_highVdc_Lng;

extern sint16 G_Id3000_highVdc[][2];
extern uint16 G_Id3000_highVdc_Lng;
extern sint16 G_Iq3000_highVdc[][2];
extern uint16 G_Iq3000_highVdc_Lng;

extern sint16 G_Id3500_highVdc[][2];
extern uint16 G_Id3500_highVdc_Lng;
extern sint16 G_Iq3500_highVdc[][2];
extern uint16 G_Iq3500_highVdc_Lng;

extern sint16 G_Id4000_highVdc[][2];
extern uint16 G_Id4000_highVdc_Lng;
extern sint16 G_Iq4000_highVdc[][2];
extern uint16 G_Iq4000_highVdc_Lng;

extern sint16 G_Id4500_highVdc[][2];
extern uint16 G_Id4500_highVdc_Lng;
extern sint16 G_Iq4500_highVdc[][2];
extern uint16 G_Iq4500_highVdc_Lng;

extern sint16 G_Id5000_highVdc[][2];
extern uint16 G_Id5000_highVdc_Lng;
extern sint16 G_Iq5000_highVdc[][2];
extern uint16 G_Iq5000_highVdc_Lng;

extern sint16 G_Id5500_highVdc[][2];
extern uint16 G_Id5500_highVdc_Lng;
extern sint16 G_Iq5500_highVdc[][2];
extern uint16 G_Iq5500_highVdc_Lng;

extern sint16 G_Id6000_highVdc[][2];
extern uint16 G_Id6000_highVdc_Lng;
extern sint16 G_Iq6000_highVdc[][2];
extern uint16 G_Iq6000_highVdc_Lng;

extern sint16 G_Id6500_highVdc[][2];
extern uint16 G_Id6500_highVdc_Lng;
extern sint16 G_Iq6500_highVdc[][2];
extern uint16 G_Iq6500_highVdc_Lng;

extern sint16 G_Id7000_highVdc[][2];
extern uint16 G_Id7000_highVdc_Lng;
extern sint16 G_Iq7000_highVdc[][2];
extern uint16 G_Iq7000_highVdc_Lng;

extern sint16 G_Id7500_highVdc[][2];
extern uint16 G_Id7500_highVdc_Lng;
extern sint16 G_Iq7500_highVdc[][2];
extern uint16 G_Iq7500_highVdc_Lng;

extern sint16 G_Id8000_highVdc[][2];
extern uint16 G_Id8000_highVdc_Lng;
extern sint16 G_Iq8000_highVdc[][2];
extern uint16 G_Iq8000_highVdc_Lng;

//零位补偿值
extern sint16 Drive_AngleOffset[][2];
extern uint16 Angle_Offset_Length;

//载频
extern sint16 Drive_Freq[][2];
extern uint16 Freq_Length;

//角度延时
extern sint16 Drive_AngleDelay_Com[][2];
extern uint16 Drive_AngleDelay_Com_Length;

#endif /* APP_MODULES_DRIVE_DEFVAR_H_ */
