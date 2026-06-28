/*
 * bsp_res_ad2s1210.h
 *
 *  Created on: 20220902
 *      Author: JV-Software-Engineer
 */

#ifndef BSP_BSP_RES_AD2S1210_H_
#define BSP_BSP_RES_AD2S1210_H_


/*************************************************************************************************************
 *                                  INCLUDE FILES
 ************************************************************************************************************/
#include"Data_Types.h"
#include"spi.h"
/*************************************************************************************************************
 *                                  DEFINES
 ************************************************************************************************************/
#define AD2S1210_SPI_CHANNEL SpiConf_SpiChannel_SpiChannel_SPI3_AD2S1210

#define BSP_RES_AD2S1210_SPI_FRAME_SIZE    (7u)      //!< SPI frame size
#define BSP_RES_AD2S1210_SPI_BAUDRATE      (8000000u) //!< Baudrate 8 Mbit/s

#define RES_FAULT_NONE 0x0
#define RES_FAULT_LOT 0x1
#define RES_FAULT_DOS 0x2
#define RES_FAULT_LOT_DOS 0x3

#define BSP_CFG_ARG_CHK_EN    DEF_ENABLED
/*************************************************************************************************************
 *                                  ENUMERATIONS
 ************************************************************************************************************/
//! Resolver pins
typedef enum BSP_RES_AD2S1210_pins_ENUM
{
//   BSP_RES_AD2S1210_pins_CS = 0u, 					//!< CS pin
   BSP_RES_AD2S1210_pins_LOT = 0u,     					//!< Loss of Tracking
   BSP_RES_AD2S1210_pins_A0,       						//!< Mode Select 0
   BSP_RES_AD2S1210_pins_A1,       						//!< Mode Select 1
   BSP_RES_AD2S1210_pins_SAMPLE,      					//!< Sample Result
   BSP_RES_AD2S1210_pins_DOS,        					//!< Degradation of Signal
   BSP_RES_AD2S1210_pins_NMD,         					//!< North Marker Incremental Encoder Emulation Output
   BSP_RES_AD2S1210_pins_RESET,    						//!< RESET
   BSP_RES_AD2S1210_pins_SPEEDB,       					//!< North Marker Incremental Encoder Emulation Output
   BSP_RES_AD2S1210_pins_SPEEDA,         				//!< North Marker Incremental Encoder Emulation Output

   BSP_RES_AD2S1210_pins_WR,

   BSP_RES_AD2S1210_pins_COUNT
} BSP_RES_AD2S1210_pins_E;

//LOS threshold value
typedef enum BSP_RES_AD2S1210_resLOSThres_ENUM
{
	BSP_RES_AD2S1210_resLOSThres_0mv = 0u,				//0	* 38mv
	BSP_RES_AD2S1210_resLOSThres_38mv = 1u,				//1	* 38mv
	BSP_RES_AD2S1210_resLOSThres_380mv = 10u,			//10 * 38mv
	BSP_RES_AD2S1210_resLOSThres_760mv = 20u,			//20 * 38mv
	BSP_RES_AD2S1210_resLOSThres_1140mv = 30u,			//30 * 38mv
	BSP_RES_AD2S1210_resLOSThres_1520mv = 40u,			//40 * 38mv
	BSP_RES_AD2S1210_resLOSThres_1900mv = 50u,			//50 * 38mv
	BSP_RES_AD2S1210_resLOSThres_2204mv = 58u,			//58 * 38mv
	BSP_RES_AD2S1210_resLOSThres_2280mv = 60u,			//60 * 38mv
	BSP_RES_AD2S1210_resLOSThres_2660mv = 70u,			//70 * 38mv
	BSP_RES_AD2S1210_resLOSThres_3040mv = 80u,			//80 * 38mv
	BSP_RES_AD2S1210_resLOSThres_3420mv = 90u,			//90 * 38mv
	BSP_RES_AD2S1210_resLOSThres_3800mv = 100u,			//100 * 38mv
	BSP_RES_AD2S1210_resLOSThres_4180mv = 110u,			//110 * 38mv
	BSP_RES_AD2S1210_resLOSThres_4560mv = 120u,			//120 * 38mv
}BSP_RES_AD2S1210_resLOSThres_E;

//DOS OVERRANGE THRESHOLD value
typedef enum BSP_RES_AD2S1210_resDOSOverrange_ENUM
{
	BSP_RES_AD2S1210_resDOSOverrange_0mv = 0u,			//0	* 38mv
	BSP_RES_AD2S1210_resDOSOverrange_38mv = 1u,			//1	* 38mv
	BSP_RES_AD2S1210_resDOSOverrange_380mv = 10u,		//10 * 38mv
	BSP_RES_AD2S1210_resDOSOverrange_760mv = 20u,		//20 * 38mv
	BSP_RES_AD2S1210_resDOSOverrange_1140mv = 30u,		//30 * 38mv
	BSP_RES_AD2S1210_resDOSOverrange_1520mv = 40u,		//40 * 38mv
	BSP_RES_AD2S1210_resDOSOverrange_1900mv = 50u,		//50 * 38mv
	BSP_RES_AD2S1210_resDOSOverrange_2280mv = 60u,		//60 * 38mv
	BSP_RES_AD2S1210_resDOSOverrange_2660mv = 70u,		//70 * 38mv
	BSP_RES_AD2S1210_resDOSOverrange_3040mv = 80u,		//80 * 38mv
	BSP_RES_AD2S1210_resDOSOverrange_3420mv = 90u,		//90 * 38mv
	BSP_RES_AD2S1210_resDOSOverrange_3800mv = 100u,		//100 * 38mv
	BSP_RES_AD2S1210_resDOSOverrange_4104mv = 108u,		//108 * 38mv
	BSP_RES_AD2S1210_resDOSOverrange_4180mv = 110u,		//110 * 38mv
	BSP_RES_AD2S1210_resDOSOverrange_4560mv = 120u,		//120 * 38mv
}BSP_RES_AD2S1210_resDOSOverrange_E;

//DOS MISMATCH THRESHOLD value
typedef enum BSP_RES_AD2S1210_resDOSMismatch_ENUM
{
	BSP_RES_AD2S1210_resDOSMismatch_0mv = 0u,			//0	* 38mv
	BSP_RES_AD2S1210_resDOSMismatch_38mv = 1u,			//1	* 38mv
	BSP_RES_AD2S1210_resDOSMismatch_380mv = 10u,		//10 * 38mv
	BSP_RES_AD2S1210_resDOSMismatch_760mv = 20u,		//20 * 38mv
	BSP_RES_AD2S1210_resDOSMismatch_1140mv = 30u,		//30 * 38mv
	BSP_RES_AD2S1210_resDOSMismatch_1520mv = 40u,		//40 * 38mv
	BSP_RES_AD2S1210_resDOSMismatch_1900mv = 50u,		//50 * 38mv
	BSP_RES_AD2S1210_resDOSMismatch_2280mv = 60u,		//60 * 38mv
	BSP_RES_AD2S1210_resDOSMismatch_2660mv = 70u,		//70 * 38mv
	BSP_RES_AD2S1210_resDOSMismatch_3040mv = 80u,		//80 * 38mv
	BSP_RES_AD2S1210_resDOSMismatch_3420mv = 90u,		//90 * 38mv
	BSP_RES_AD2S1210_resDOSMismatch_3800mv = 100u,		//100 * 38mv
	BSP_RES_AD2S1210_resDOSMismatch_4180mv = 110u,		//110 * 38mv
	BSP_RES_AD2S1210_resDOSMismatch_4560mv = 120u,		//120 * 38mv
}BSP_RES_AD2S1210_resDOSMismatch_E;

//DOS RESET MAXIMUM value
typedef enum BSP_RES_AD2S1210_resDOSResetMax_ENUM
{
	BSP_RES_AD2S1210_resDOSResetMax_0mv = 0u,			//0	* 38mv
	BSP_RES_AD2S1210_resDOSResetMax_38mv = 1u,			//1	* 38mv
	BSP_RES_AD2S1210_resDOSResetMax_380mv = 10u,		//10 * 38mv
	BSP_RES_AD2S1210_resDOSResetMax_760mv = 20u,		//20 * 38mv
	BSP_RES_AD2S1210_resDOSResetMax_1140mv = 30u,		//30 * 38mv
	BSP_RES_AD2S1210_resDOSResetMax_1520mv = 40u,		//40 * 38mv
	BSP_RES_AD2S1210_resDOSResetMax_1900mv = 50u,		//50 * 38mv
	BSP_RES_AD2S1210_resDOSResetMax_2280mv = 60u,		//60 * 38mv
	BSP_RES_AD2S1210_resDOSResetMax_2660mv = 70u,		//70 * 38mv
	BSP_RES_AD2S1210_resDOSResetMax_3040mv = 80u,		//80 * 38mv
	BSP_RES_AD2S1210_resDOSResetMax_3420mv = 90u,		//90 * 38mv
	BSP_RES_AD2S1210_resDOSResetMax_3800mv = 100u,		//100 * 38mv
	BSP_RES_AD2S1210_resDOSResetMax_4180mv = 110u,		//110 * 38mv
	BSP_RES_AD2S1210_resDOSResetMax_4560mv = 120u,		//120 * 38mv
}BSP_RES_AD2S1210_resDOSResetMax_E;

//DOS RESET MINIMUM value
typedef enum BSP_RES_AD2S1210_resDOSResetMin_ENUM
{
	BSP_RES_AD2S1210_resDOSResetMin_0mv = 0u,			//0	* 38mv
	BSP_RES_AD2S1210_resDOSResetMin_38mv = 1u,			//1	* 38mv
	BSP_RES_AD2S1210_resDOSResetMin_380mv = 10u,		//10 * 38mv
	BSP_RES_AD2S1210_resDOSResetMin_760mv = 20u,		//20 * 38mv
	BSP_RES_AD2S1210_resDOSResetMin_1140mv = 30u,		//30 * 38mv
	BSP_RES_AD2S1210_resDOSResetMin_1520mv = 40u,		//40 * 38mv
	BSP_RES_AD2S1210_resDOSResetMin_1900mv = 50u,		//50 * 38mv
	BSP_RES_AD2S1210_resDOSResetMin_2280mv = 60u,		//60 * 38mv
	BSP_RES_AD2S1210_resDOSResetMin_2660mv = 70u,		//70 * 38mv
	BSP_RES_AD2S1210_resDOSResetMin_3040mv = 80u,		//80 * 38mv
	BSP_RES_AD2S1210_resDOSResetMin_3420mv = 90u,		//90 * 38mv
	BSP_RES_AD2S1210_resDOSResetMin_3800mv = 100u,		//100 * 38mv
	BSP_RES_AD2S1210_resDOSResetMin_3990mv = 105u,		//105 * 38mv
	BSP_RES_AD2S1210_resDOSResetMin_4180mv = 110u,		//110 * 38mv
	BSP_RES_AD2S1210_resDOSResetMin_4560mv = 120u,		//120 * 38mv
}BSP_RES_AD2S1210_resDOSResetMin_E;

//LOT HIGH THRESHOLD  value
typedef enum BSP_RES_AD2S1210_resLOTHigh_ENUM
{
	BSP_RES_AD2S1210_resLOTHigh_0md = 0u,				//0	* 140 Degrees
	BSP_RES_AD2S1210_resLOTHigh_140md = 1u,				//1	* 140 Degrees
	BSP_RES_AD2S1210_resLOTHigh_1400md = 10u,			//10 * 140 Degrees
	BSP_RES_AD2S1210_resLOTHigh_280md = 20u,			//20 * 140 Degrees
	BSP_RES_AD2S1210_resLOTHigh_4200md = 30u,			//30 * 140 Degrees
	BSP_RES_AD2S1210_resLOTHigh_5040md = 36u,			//36 * 140 Degrees
	BSP_RES_AD2S1210_resLOTHigh_5600md = 40u,			//40 * 140 Degrees
	BSP_RES_AD2S1210_resLOTHigh_7000md = 50u,			//50 * 140 Degrees
	BSP_RES_AD2S1210_resLOTHigh_8400md = 60u,			//60 * 140 Degrees
	BSP_RES_AD2S1210_resLOTHigh_9800md = 70u,			//70 * 140 Degrees
	BSP_RES_AD2S1210_resLOTHigh_11200md = 80u,			//80 * 140 Degrees
	BSP_RES_AD2S1210_resLOTHigh_12600md = 90u,			//90 * 140 Degrees
	BSP_RES_AD2S1210_resLOTHigh_14000md = 100u,			//100 * 140 Degrees
	BSP_RES_AD2S1210_resLOTHigh_15400md = 110u,			//110 * 140 Degrees
	BSP_RES_AD2S1210_resLOTHigh_16800md = 120u,			//120 * 140 Degrees
}BSP_RES_AD2S1210_resLOTHigh_E;

//LOT LOW THRESHOLD  value
typedef enum BSP_RES_AD2S1210_resLOTLow_ENUM
{
	BSP_RES_AD2S1210_resLOTLow_0md = 0u,				//0	* 140 Degrees
	BSP_RES_AD2S1210_resLOTLow_140md = 1u,				//1	* 140 Degrees
	BSP_RES_AD2S1210_resLOTLow_980md = 7u,				//7 * 140 Degrees
	BSP_RES_AD2S1210_resLOTLow_1400md = 10u,			//10 * 140 Degrees
	BSP_RES_AD2S1210_resLOTLow_280md = 20u,				//20 * 140 Degrees
	BSP_RES_AD2S1210_resLOTLow_4200md = 30u,			//30 * 140 Degrees
	BSP_RES_AD2S1210_resLOTLow_5600md = 40u,			//40 * 140 Degrees
	BSP_RES_AD2S1210_resLOTLow_7000md = 50u,			//50 * 140 Degrees
	BSP_RES_AD2S1210_resLOTLow_8400md = 60u,			//60 * 140 Degrees
	BSP_RES_AD2S1210_resLOTLow_9800md = 70u,			//70 * 140 Degrees
	BSP_RES_AD2S1210_resLOTLow_11200md = 80u,			//80 * 140 Degrees
	BSP_RES_AD2S1210_resLOTLow_12600md = 90u,			//90 * 140 Degrees
	BSP_RES_AD2S1210_resLOTLow_14000md = 100u,			//100 * 140 Degrees
	BSP_RES_AD2S1210_resLOTLow_15400md = 110u,			//110 * 140 Degrees
	BSP_RES_AD2S1210_resLOTLow_16800md = 120u,			//120 * 140 Degrees
}BSP_RES_AD2S1210_resLOTLow_E;

//EXCITATION FREQUENCY value   fclkin = 8.192MHz Ã¯Â¿Â½Ã¯Â¿Â½Ã†ÂµÃ¯Â¿Â½ÃŠÂ¾Ã¯Â¿Â½Ã¯Â¿Â½Ã¯Â¿Â½Ã„Â¬Ã¯Â¿Â½Ã¯Â¿Â½Ã¯Â¿Â½Ã¯Â¿Â½Ã¯Â¿Â½Ã¯Â¿Â½Ã¯Â¿Â½Ã¯Â¿Â½Ã¯Â¿Â½10kHzÃ¯Â¿Â½Ã¯Â¿Â½Ã¯Â¿Â½Ã¯Â¿Â½
typedef enum BSP_RES_AD2S1210_resEXCFrequency_ENUM
{
	BSP_RES_AD2S1210_resEXCFrequency_5kHz = 0x14u,
	BSP_RES_AD2S1210_resEXCFrequency_10kHz = 0x28u,
	BSP_RES_AD2S1210_resEXCFrequency_15kHz = 0x3Cu,
	BSP_RES_AD2S1210_resEXCFrequency_20kHz = 0x50u,
}BSP_RES_AD2S1210_resEXCFrequency_E;

//resolution value
typedef enum BSP_RES_AD2S1210_resResolution_ENUM
{
	BSP_RES_AD2S1210_resResolution_10bits = 0u,			//10 bits
	BSP_RES_AD2S1210_resResolution_12bits = 2u,			//12 bits
	BSP_RES_AD2S1210_resResolution_14bits = 1u,			//14 bits
	BSP_RES_AD2S1210_resResolution_16bits = 3u,			//16 bits
}BSP_RES_AD2S1210_resResolution_E;

//encoder resolution value
typedef enum BSP_RES_AD2S1210_resEncoderResolution_ENUM
{
	BSP_RES_AD2S1210_resEncoderResolution_10bits = 0u,	//10 bits
	BSP_RES_AD2S1210_resEncoderResolution_12bits = 2u,	//12 bits
	BSP_RES_AD2S1210_resEncoderResolution_14bits = 1u,	//14 bits
	BSP_RES_AD2S1210_resEncoderResolution_16bits = 3u,	//16 bits
}BSP_RES_AD2S1210_resEncoderResolution_E;

//hysteresis disable/enable
typedef enum BSP_RES_AD2S1210_resHysteresis_ENUM
{
	BSP_RES_AD2S1210_resHysteresis_disable = 0u,
	BSP_RES_AD2S1210_resHysteresis_enable = 1u,
}BSP_RES_AD2S1210_resHysteresis_E;

//Phase lock range
typedef enum BSP_RES_AD2S1210_resPhaseLockRange_ENUM
{
	BSP_RES_AD2S1210_resPhaseLockRange_360d = 0u,		//360 Degrees
	BSP_RES_AD2S1210_resPhaseLockRange_44d = 1u,		//44 Degrees
}BSP_RES_AD2S1210_resPhaseLockRange_E;

//Address/data control
typedef enum BSP_RES_AD2S1210_resAddressData_ENUM
{
	BSP_RES_AD2S1210_resAddressData_data = 0u,
	BSP_RES_AD2S1210_resAddressData_address = 1u,
}BSP_RES_AD2S1210_resAddressData_E;

//ad2s1210 Mode Select
typedef enum BSP_RES_AD2S1210_resModeSelect_ENUM
{
    BSP_RES_AD2S1210_resMode_POSITION = 0u, 			//!< Normal mode - position output
    BSP_RES_AD2S1210_resMode_VELOCITY = 1u, 			//!<Normal mode - velocity output
    BSP_RES_AD2S1210_resMode_CONFIG = 2u  				//!< Config mode
} BSP_RES_AD2S1210_resModeSelect_E;

//FAULT
typedef enum BSP_RES_AD2S1210_err_ENUM
{
    BSP_RES_AD2S1210_err_OK = 0u,           			//!< No error
	BSP_RES_AD2S1210_err_SPI_CONFIGURATION = 1u,
	BSP_RES_AD2S1210_err_BUSY  = 2u,
	BSP_RES_AD2S1210_err_ARG_NULL  = 3u,
	BSP_RES_AD2S1210_err_SPI_TRANSFER = 4u,
//	BSP_RES_AD2S1210_err_PARITY_ERR = 0x01u,           //!< Configuration parity error
//	BSP_RES_AD2S1210_err_OVER_LOCK_RANGE = 0x02u,           //!< Phase error exceeds phase lock range
} BSP_RES_AD2S1210_err_E;

typedef union BSP_RES_AD2S1210_faultReg_UNION
{
	uint16 resErr;
	struct {
	uint16 resolverErr				:1;							//Ã¦â€”â€¹Ã¥ï¿½ËœÃ¦â€¢â€¦Ã©Å¡Å“
	uint16 inputDegradeErr			:1;							//Ã¨Â¾â€œÃ¥â€¦Â¥Ã¥â€°Å Ã¦Â³Â¢
	uint16 losLessValueErr			:1;							//Ã¨Â¾â€œÃ¥â€¦Â¥Ã¤Â½Å½Ã¤ÂºÅ½LOSÃ©ËœË†Ã¥â‚¬Â¼
	uint16 dosOverSuperRangeErr		:1;							//Ã¨Â¾â€œÃ¥â€¦Â¥Ã¨Â¶â€¦Ã¨Â¿â€¡DOSÃ¨Â¶â€¦Ã©â€¡ï¿½Ã§Â¨â€¹Ã©ËœË†Ã¥â‚¬Â¼
	uint16 dosOverMismatchErr		:1;							//Ã¨Â¾â€œÃ¥â€¦Â¥Ã¨Â¶â€¦Ã¨Â¿â€¡DOSÃ¥Â¤Â±Ã©â€¦ï¿½Ã©ËœË†Ã¥â‚¬Â¼
	uint16 trackOverLotErr			:1;							//Ã¨Â·Å¸Ã¨Â¸ÂªÃ¨Â¯Â¯Ã¥Â·Â®Ã¨Â¶â€¦Ã¨Â¿â€¡LOTÃ©ËœË†Ã¥â‚¬Â¼
	uint16 spdOverRangeErr			:1;							//Ã©â‚¬Å¸Ã¥ÂºÂ¦Ã¨Â¶â€¦Ã¨Â¿â€¡Ã¦Å“â‚¬Ã¥Â¤Â§Ã¨Â·Å¸Ã¨Â¸ÂªÃ©â‚¬Å¸Ã§Å½â€¡
	uint16 phaseErrOverRangeErr		:1;							//Ã§â€ºÂ¸Ã¤Â½ï¿½Ã¨Â¯Â¯Ã¥Â·Â®Ã¨Â¶â€¦Ã¨Â¿â€¡Ã©â€�ï¿½Ã§â€ºÂ¸Ã¨Å’Æ’Ã¥â€ºÂ´
	uint16 configParityErrLog		:1;							//Ã©â€¦ï¿½Ã§Â½Â®Ã¥Â¥â€¡Ã¥ï¿½Â¶Ã¦Â Â¡Ã©ÂªÅ’Ã©â€�â„¢Ã¨Â¯Â¯
	uint16 reserved					:7;
	
	} B;
} BSP_RES_AD2S1210_faultReg_U;

typedef struct BSP_RES_AD2S1210_resCfgRegisters_STRUCT
{
	//LOS Threshold
	uint8 LOSThresholdREG;
	//DOS Overrange Threshold
	uint8 DOSOverRangeREG;
	//DOS Mismatch Threshold
	uint8 DOSMismatchREG;
	//DOS Reset Maximum Threshold
	uint8 DOSResetMaxREG;
	//DOS Reset Minimum Threshold
	uint8 DOSResetMinREG;
	//LOT High Threshold
	uint8 LOTHighREG;
	//LOT Low Threshold
	uint8 LOTLowREG;
	//Excitation Frequency
	uint8 EXCFrequencyREG;
} BSP_RES_AD2S1210_resCfgRegisters_S;

typedef struct BSP_RES_AD2S1210_regCfg_STRUCT
{
	//LOS Threshold
	BSP_RES_AD2S1210_resLOSThres_E LOSThreshold;
	//DOS Overrange Threshold
	BSP_RES_AD2S1210_resDOSOverrange_E DOSOverRange;
	//DOS Mismatch Threshold
	BSP_RES_AD2S1210_resDOSMismatch_E DOSMismatch;
	//DOS Reset Maximum Threshold
	BSP_RES_AD2S1210_resDOSResetMax_E DOSResetMax;
	//DOS Reset Minimum Threshold
	BSP_RES_AD2S1210_resDOSResetMin_E DOSResetMin;
	//LOT High Threshold
	BSP_RES_AD2S1210_resLOTHigh_E LOTHigh;
	//LOT Low Threshold
	BSP_RES_AD2S1210_resLOTLow_E LOTLow;
	//Excitation Frequency
	BSP_RES_AD2S1210_resEXCFrequency_E EXCFrequency;
} BSP_RES_AD2S1210_regCfg_S;


//! Resolver configuration structure
typedef struct BSP_RES_AD2S1210_config_STRUCT
{
    uint16                   commutationAngleOffset;		//!< Angle offset config
    BSP_RES_AD2S1210_regCfg_S   *regCfg;                	//!< Resolver config structure
//    BSP_RES_AD2S1210_resResolution_E    resolutionSel;      //!< Resolver data bit resolution config
} BSP_RES_AD2S1210_config_S;

typedef struct BSP_RES_AD2S1210_device_STRUCT
{
	BSP_RES_AD2S1210_config_S   *config;            		//!< Pointer to RTC configuration
    // MCU_SPI_ctx_U              bspSpiCtx;         			//!< SPI context
//    BSP_RES_PGA411_resState_E  resState;          		//!< Resolver digital state machine state
//    BSP_RES_AD2S1210_faults_S   *resFaults;         		//!< Resolver faults status
    boolean                     isInitalized;      			//!< Resolver init flag
    boolean                     isResBusy;         			//!< Resolver SPI status
} BSP_RES_AD2S1210_device_S;


extern BSP_RES_AD2S1210_faultReg_U AD2S1210_faultReg_U;
extern uint8 G_FaultReg;
void BSP_RES_AD2S1210_init(BSP_RES_AD2S1210_device_S *resolver,
							BSP_RES_AD2S1210_config_S *inConfig,
							BSP_RES_AD2S1210_err_E *outErr);
void BSP_RES_AD2S1210_angleRequest(BSP_RES_AD2S1210_device_S *resolver, BSP_RES_AD2S1210_err_E *outErr);
uint16 BSP_RES_AD2S1210_getAngle( BSP_RES_AD2S1210_device_S *resolver, BSP_RES_AD2S1210_err_E *outErr);
//void BSP_RES_AD2S1210_dmaCallback(void *param);
uint8 BSP_RES_AD2S1210_getFaultReg(void);
uint8 BSP_RES_AD2S1210_getFaultState(void);
void BSP_RES_AD2S1210_decideFaultState(void);
void BSP_RES_AD2S1210_position(uint16 *position);
extern void BSP_RES_AD2S1210_clearAllFault(void);

#endif /* BSP_BSP_RES_AD2S1210_H_ */
