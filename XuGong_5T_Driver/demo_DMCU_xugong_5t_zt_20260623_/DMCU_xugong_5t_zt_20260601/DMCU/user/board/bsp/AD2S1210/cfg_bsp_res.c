/*************************************************************************************************************
 *                                  INCLUDE FILES
 ************************************************************************************************************/
#include "cfg_bsp_res.h"
// #include "cfg_pins.h"
// #include "drv_system.h"

/*************************************************************************************************************
 *                                  PRIVATE DEFINES
 ************************************************************************************************************/

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION
 ************************************************************************************************************/

BSP_RES_AD2S1210_device_S BSP_RES_AD2S1210_device;


//#if defined (CFG_BFI_MOTOR_LTS)

BSP_RES_AD2S1210_regCfg_S CFG_regResInit =
{
	//LOS Threshold
	.LOSThreshold = BSP_RES_AD2S1210_resLOSThres_2204mv,//BSP_RES_AD2S1210_resDOSOverrange_1140mv
	//DOS Overrange Threshold
	.DOSOverRange = BSP_RES_AD2S1210_resDOSOverrange_4104mv,//BSP_RES_AD2S1210_resDOSOverrange_1520mv
	//DOS Mismatch Threshold
	.DOSMismatch = BSP_RES_AD2S1210_resDOSMismatch_380mv,//BSP_RES_AD2S1210_resDOSMismatch_1520mv
	//DOS Reset Maximum Threshold
	.DOSResetMax = BSP_RES_AD2S1210_resDOSResetMax_2280mv,//BSP_RES_AD2S1210_resDOSResetMax_2280mv
	//DOS Reset Minimum Threshold
	.DOSResetMin = BSP_RES_AD2S1210_resDOSResetMin_3990mv,//BSP_RES_AD2S1210_resDOSResetMin_3990mv
	//LOT High Threshold
	.LOTHigh = BSP_RES_AD2S1210_resLOTHigh_5040md,//BSP_RES_AD2S1210_resLOTHigh_5040md
	//LOT Low Threshold
	.LOTLow = BSP_RES_AD2S1210_resLOTLow_980md,//BSP_RES_AD2S1210_resLOTLow_980md
	//Excitation Frequency
	.EXCFrequency = BSP_RES_AD2S1210_resEXCFrequency_10kHz,
};

BSP_RES_AD2S1210_config_S CFG_resInitad2s =
{
//	.resolutionSel = BSP_RES_AD2S1210_resResolution_12bits,
	.regCfg                 = &CFG_regResInit,
	.commutationAngleOffset = 2111,    	

};

/*************************************************************************************************************
 *                                  END OF FILE
 ************************************************************************************************************/
