
#include "Data_Types.h"
#include "bsp_res_ad2s1210.h"
#include "boardinterface.h"
//#include "Dio.h"
#include "timerDelay.h"
//#include "Spi_Dma_LLD.h"
#include "spi.h"
//#include "Reg_eSys_DSPI.h"

uint8 readbuf = 0;
uint8 readbuf1 = 0;
uint16 angle = 0;

/*************************************************************************************************************
 *                                  PRIVATE DEFINES
 ************************************************************************************************************/
/* Resolver register addresses */
#define BSP_RES_AD2S1210_REG_ADDR_POSITIONMSB       (0x80u)
#define BSP_RES_AD2S1210_REG_ADDR_POSITIONLSB       (0x81u)
#define BSP_RES_AD2S1210_REG_ADDR_VELOCITYMSB       (0x82u)
#define BSP_RES_AD2S1210_REG_ADDR_VELOCITYLSB       (0x83u)

#define BSP_RES_AD2S1210_REG_ADDR_LOSTHRES          (0x88u)
#define BSP_RES_AD2S1210_REG_ADDR_DOSORTHRES        (0x89u)
#define BSP_RES_AD2S1210_REG_ADDR_DOSMISTHRES       (0x8Au)
#define BSP_RES_AD2S1210_REG_ADDR_DOSRSTMXTHRES     (0x8Bu)
#define BSP_RES_AD2S1210_REG_ADDR_DOSRSTMITHRES     (0x8Cu)
#define BSP_RES_AD2S1210_REG_ADDR_LOTHITHRES        (0x8Du)
#define BSP_RES_AD2S1210_REG_ADDR_LOTLOTHRES        (0x8Eu)

#define BSP_RES_AD2S1210_REG_ADDR_EXFREQUENCY       (0x91u)
#define BSP_RES_AD2S1210_REG_ADDR_CONTROL           (0x92u)
#define BSP_RES_AD2S1210_REG_ADDR_SOFTRESET         (0xF0u)
#define BSP_RES_AD2S1210_REG_ADDR_FAULT             (0xFFu)

#define BSP_RES_AD2S1210_REG_ADDR_POS_VEL           (0x00u)//void register for normal read address

#define BSP_RES_AD2S1210_SPI_OFFSET_1_BYTES        (1)           //!< 1 byte offset value
#define BSP_RES_AD2S1210_SPI_OFFSET_2_BYTES        (2)           //!< 2 byte offset value
#define BSP_RES_AD2S1210_SPI_OFFSET_4_BYTES        (4)           //!< 4 byte offset value
#define BSP_RES_AD2S1210_BIT_MASK_ANGLE_VAL        (0xFFF0u)     //!< Angle value bit mask

/*************************************************************************************************************
 *                                  PRIVATE VARIABLES
 ************************************************************************************************************/
static boolean        BSP_RES_AD2S1210_isInitialised = FALSE;
//static uint8      BSP_RES_AD2S1210_rxBuffer[4]; //!< SPI external buffer
//static uint8       BSP_RES_AD2S1210_dmaRxChId;
//static uint8       BSP_RES_AD2S1210_dmaTxChId;
//static uint8  read_fault_interval = 0;
//static uint8  read_fault_step = 0;
//static uint32  fault_first_starttime = 0;
//static uint16  fault_windows_cnt = 0;
//static uint8  fault = 0;
//static uint64 faultFlag = 0;//1BIT??????????????????????????????????
uint8 G_FaultReg = 0;                                           //???????????
/*AD2S1210 SPI ?????????????¡§??????Buffer*/
//static uint8 AD2S1210_TxBuffer_u8[2U];
//static uint8 AD2S1210_RxBuffer_u8[2U];
//static uint8 AD2S1210_TxBufferDMA_u8[30U];
//static uint8 AD2S1210_RxBufferDMA_u8[30U];

static uint8 AD2S1210_TxSpdOrPositionBuffer_u8[4U];
static uint8 AD2S1210_RxSpdOrPositionBuffer_u8[4U];
/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION                                              *
 *************************************************************************************************************/
BSP_RES_AD2S1210_faultReg_U AD2S1210_faultReg_U = {0};

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION
 ************************************************************************************************************/
static void BSP_RES_AD2S1210_regCfg(const BSP_RES_AD2S1210_device_S *resolver,
                                        BSP_RES_AD2S1210_resCfgRegisters_S *reg);
static void BSP_RES_AD2S1210_reset(void);
static uint8 AD2S1210ClearFaultREG(void);
static void AD2S1210SelectMode(BSP_RES_AD2S1210_resModeSelect_E mode);

//static uint16 BSP_RES_AD2S1210_ConfigModeGetAngle(void);
//static void BSP_RES_AD2S1210_readReqDMA(BSP_RES_AD2S1210_err_E *outErr);
static uint16 BSP_RES_AD2S1210_getAngleInfo(BSP_RES_AD2S1210_err_E *outErr);
static void BSP_RES_AD2S1210_regWrite(uint8 addrReg, uint8 data);
static uint8 BSP_RES_AD2S1210_regRead( uint8 addrReg);
static void BSP_RES_AD2S1210_positionOrSpdRegRead(uint8 addrReg0,uint8 addrReg1,uint8 addrReg2,uint8 addrReg3);
static void BSP_RES_AD2S1210_configResolver(const BSP_RES_AD2S1210_resCfgRegisters_S *reg,BSP_RES_AD2S1210_err_E *outErr);
uint8 BSP_RES_AD2S1210_getPinFaultState(void);

//static void BSP_RES_AD2S1210_configResolver_DMA_Async_Transfer(const BSP_RES_AD2S1210_resCfgRegisters_S *reg,
//                                                BSP_RES_AD2S1210_err_E *outErr);
//static uint8 BSP_RES_AD2S1210_regRead_DMA_Async_Transfer( uint8 addrReg);

void BSP_RES_AD2S1210_init(BSP_RES_AD2S1210_device_S *resolver,
                            BSP_RES_AD2S1210_config_S *inConfig,
                            BSP_RES_AD2S1210_err_E *outErr)
{
    BSP_RES_AD2S1210_resCfgRegisters_S resCfgReg;
    BSP_RES_AD2S1210_err_E errLocal;
    uint8 i;
//  uint8 pin;
    uint8 FaultRegValue = 0;
    uint8 FaultState;

    #if (BSP_CFG_ARG_CHK_EN == DEF_ENABLED)
        if(outErr != NULL_PTR)
        {
            if(resolver != NULL_PTR)
            {
                if(inConfig != NULL_PTR)
                {
    #endif // BSP_CFG_ARG_CHK_EN
                    if(BSP_RES_AD2S1210_isInitialised != TRUE)
                    {
                        errLocal = BSP_RES_AD2S1210_err_OK;

                        AD2S1210_faultReg_U.resErr = 0;

                        // Save configuration
                        resolver->config = inConfig;
                        resolver->isResBusy = FALSE;
                        //将resolver结构体中的config赋值给临时变量resCfgReg
                        BSP_RES_AD2S1210_regCfg(resolver, &resCfgReg);

                        if(errLocal == BSP_RES_AD2S1210_err_OK)
                        {
                            BSP_RES_AD2S1210_reset();
                            BSP_RES_AD2S1210_configResolver(&resCfgReg, &errLocal);
//                          BSP_RES_AD2S1210_configResolver_DMA_Async_Transfer(&resCfgReg, &errLocal);

                            for (i=0;i<3;i++)//通过仿真测试3次，才能清除故障
                            {
                                FaultRegValue = AD2S1210ClearFaultREG();
                                FaultState = BSP_RES_AD2S1210_getPinFaultState();

                                //故障检测时间125us以内
                                StdIf_Delay(0,250u);
                                if ((FaultRegValue == 0)&&(FaultState == RES_FAULT_NONE))
                                    break;
                            }
                            //config mode
                            //AD2S1210SelectMode(BSP_RES_AD2S1210_resMode_CONFIG);

                            BSP_RES_AD2S1210_isInitialised = TRUE;
                        }
                    }
    #if (BSP_CFG_ARG_CHK_EN == DEF_ENABLED)
                }
                else
                {
                    errLocal = BSP_RES_AD2S1210_err_ARG_NULL;
                }
            }
            else
            {
                errLocal = BSP_RES_AD2S1210_err_ARG_NULL;
            }
        }
        else
        {
            // BSP_BREAKPOINT
        }
    #endif // #if (BSP_CFG_ARG_CHK_EN == DEF_ENABLED)

        if(outErr != NULL_PTR)
        {
            *outErr = errLocal;
        }
}

/*********************************************************************************************************//**
 * @brief 将resolver结构体中的config赋值给临时变量resCfgReg
 *************************************************************************************************************
 * @param  [in, out]       *BSP_RES_AD2S1210_device_S -
 *                         *BSP_RES_AD2S1210_resCfgRegisters_S -
 * @param  [out]           void
 * @return No return value.
 *************************************************************************************************************
 * @exception 
 *************************************************************************************************************
 * @authors
 * @date    2019-05-13
 *************************************************************************************************************/
static void BSP_RES_AD2S1210_regCfg(const BSP_RES_AD2S1210_device_S *resolver,
                                        BSP_RES_AD2S1210_resCfgRegisters_S *reg)
{
    //LOS Threshold
    reg->LOSThresholdREG = resolver->config->regCfg->LOSThreshold;

    //DOS Overrange Threshold
    reg->DOSOverRangeREG = resolver->config->regCfg->DOSOverRange;

    //DOS Mismatch Threshold
    reg->DOSMismatchREG = resolver->config->regCfg->DOSMismatch;

    //DOS Reset Maximum Threshold
    reg->DOSResetMaxREG = resolver->config->regCfg->DOSResetMax;

    //DOS Reset Minimum Threshold
    reg->DOSResetMinREG = resolver->config->regCfg->DOSResetMin;

    //LOT High Threshold
    reg->LOTHighREG = resolver->config->regCfg->LOTHigh;

    //LOT Low Threshold
    reg->LOTLowREG = resolver->config->regCfg->LOTLow;

    //Excitation Frequency
    reg->EXCFrequencyREG = resolver->config->regCfg->EXCFrequency;
}

/*********************************************************************************************************//**
 * @brief AD2S1210复位
 *************************************************************************************************************
 * @param  [in, out]       void
 * @param  [out]           void
 * @return No return value.
 *************************************************************************************************************
 * @exception 
 *************************************************************************************************************
 * @authors
 * @date    2019-05-13
 *************************************************************************************************************/
static void BSP_RES_AD2S1210_reset(void)
{
    static boolean  fault_reset = FALSE;

    if(fault_reset == FALSE)
    {
        //RESET拉低，复位AD2S1210
//      Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_RESET_1210_PH9, 0);
        writeResAd2s1210ResetPin(0);
        //SAMPLE拉高
//      Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_SAMPLE_1210_PH10, 1);
        writeResAd2s1210SamplePin(1);
        //延时100us
        StdIf_Delay(0,100u);
        //RESET拉高
//      Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_RESET_1210_PH9, 1);
        writeResAd2s1210ResetPin(1);
        //延时20ms
        StdIf_Delay(20u,0);
        //SAMPLE拉低
//      Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_SAMPLE_1210_PH10, 0);
        writeResAd2s1210SamplePin(0);
        //延时1ms
        StdIf_Delay(1u,0);
        //SAMPLE拉高
//      Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_SAMPLE_1210_PH10, 1);
        writeResAd2s1210SamplePin(1);
        //延时1us
        StdIf_Delay(0,1u);
        //选择模式
        AD2S1210SelectMode(BSP_RES_AD2S1210_resMode_CONFIG);

    }
    else
    {

    }

}

static uint8 AD2S1210ClearFaultREG(void)
{
    uint8 regVal = 0u;

//  Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_SAMPLE_1210_PH10, 0);
    writeResAd2s1210SamplePin(0);

    //延时1us
    StdIf_Delay(0,1u);
    //SAMPLE拉高
//  Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_SAMPLE_1210_PH10, 1);
    writeResAd2s1210SamplePin(1);

    regVal = BSP_RES_AD2S1210_regRead(BSP_RES_AD2S1210_REG_ADDR_FAULT);
    //SAMPLE拉低
//  Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_SAMPLE_1210_PH10, 0);
    writeResAd2s1210SamplePin(0);

    return regVal;
}

static void AD2S1210SelectMode(BSP_RES_AD2S1210_resModeSelect_E mode)
{
    if (mode == BSP_RES_AD2S1210_resMode_POSITION)//Normal Mode position output
    {
//      Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_A0_1210_PH7, 0);
//
//      Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_A1_1210_PH8, 0);
        writeResAd2s1210ModePinA0(0);
        writeResAd2s1210ModePinA1(0);

        StdIf_Delay(0,1u);
    }
    else if (mode == BSP_RES_AD2S1210_resMode_VELOCITY)//Normal Mode velocity output
    {
//      Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_A0_1210_PH7, 0);
//
//      Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_A1_1210_PH8, 1);
        writeResAd2s1210ModePinA0(0);
        writeResAd2s1210ModePinA1(1);

        StdIf_Delay(0,1u);
    }
    else if (mode == BSP_RES_AD2S1210_resMode_CONFIG)//Configuration Mode
    {
//      Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_A0_1210_PH7, 1);
//
//      Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_A1_1210_PH8, 1);
        writeResAd2s1210ModePinA0(1);
        writeResAd2s1210ModePinA1(1);

        StdIf_Delay(0,1u);
    }
}

static void BSP_RES_AD2S1210_regWrite(uint8 addrReg, uint8 data)
{
//  AD2S1210_TxBuffer_u8[0U] = addrReg;
//  AD2S1210_TxBuffer_u8[1U] = data;
//
//    Spi_SetupEB(AD2S1210_SPI_CHANNEL,
//                (uint8 *) &AD2S1210_TxBuffer_u8[0U],
//                (uint8 *) &AD2S1210_RxBuffer_u8[0U],
//                2U);
//
//  Spi_SyncTransmit(AD2S1210_SPI_CHANNEL);
    // Spi_AsyncTransmit(AD2S1210_SPI_CHANNEL);
    // Spi_MainFunction_Handling();

    spiWriteOneByte(addrReg);
    spiWriteOneByte(data);
}

static uint8 BSP_RES_AD2S1210_regRead( uint8 addrReg)
{
//  AD2S1210_TxBuffer_u8[0U] = addrReg;

//    Spi_SetupEB(AD2S1210_SPI_CHANNEL,
//                (uint8 *) &AD2S1210_TxBuffer_u8[0U],
//                (uint8 *) &AD2S1210_RxBuffer_u8[0U],
//                1U);

//  Spi_SyncTransmit(AD2S1210_SPI_CHANNEL);
    // Spi_AsyncTransmit(AD2S1210_SPI_CHANNEL);
    // Spi_MainFunction_Handling();

//    return AD2S1210_RxBuffer_u8[0U];

//    uint8 regVal1 = 0u;
    uint8 regVal2 = 0u;

    //这个是old data
    regVal2 = spiReadOneByte(addrReg);

    regVal2 = spiReadOneByte(addrReg);

    return regVal2;
}

#pragma CODE_SECTION(BSP_RES_AD2S1210_positionOrSpdRegRead, ".TI.ramfunc");
static void BSP_RES_AD2S1210_positionOrSpdRegRead(uint8 addrReg0,uint8 addrReg1,uint8 addrReg2,uint8 addrReg3)
{
//    uint16 readBuffer = 0;
//  static firstReadFlag = TRUE;

    AD2S1210_TxSpdOrPositionBuffer_u8[0U] = addrReg0;
    AD2S1210_TxSpdOrPositionBuffer_u8[1U] = addrReg1;
    AD2S1210_TxSpdOrPositionBuffer_u8[2U] = addrReg2;
    AD2S1210_TxSpdOrPositionBuffer_u8[3U] = addrReg3;

//  if(firstReadFlag == TRUE)
//  {
//      Spi_SetupEB(AD2S1210_SPI_CHANNEL,
//                  (uint8 *) &AD2S1210_TxSpdOrPositionBuffer_u8[0U],
//                  (uint8 *) &AD2S1210_RxSpdOrPositionBuffer_u8[0U],
//                  4U);
//
//      //Spi_SyncTransmit(AD2S1210_SPI_CHANNEL);
//      //Spi_AsyncTransmit(AD2S1210_SPI_CHANNEL);
//      firstReadFlag = FALSE;
//  }
//  else
//  {
//      ;
//  }
//  Spi_AsyncTransmit(AD2S1210_SPI_CHANNEL);

    spiReadPositionOrSpdReg(AD2S1210_TxSpdOrPositionBuffer_u8);

    //DSPI_LLM_SET_TXFIFO(SpiConfigPtr->HWUnitConfig[SpiExternalDevice_SPI3_AD2S1210].BaseAddress);
    // DSPI_LLM_CLEAR_CMDFFF_BIT(SpiConfigPtr->HWUnitConfig[SpiExternalDevice_SPI3_AD2S1210].BaseAddress);
    // Spi_Dma_start_channel(SpiConfigPtr->HWUnitConfig[SpiExternalDevice_SPI3_AD2S1210].RxDmaChannel);
    // Spi_Dma_start_channel(SpiConfigPtr->HWUnitConfig[SpiExternalDevice_SPI3_AD2S1210].TxDmaChannel);

//  readBuffer = (AD2S1210_RxSpdOrPositionBuffer_u8[1U] << 8) | AD2S1210_RxSpdOrPositionBuffer_u8[2U];
//    G_FaultReg = AD2S1210_RxSpdOrPositionBuffer_u8[3U];
//  //高12位
//  readBuffer = (readBuffer & 0xFFF0)>>4;
//    return readBuffer;
}

//void BSP_RES_AD2S1210_position(uint16 *position)
//{
//    *position = BSP_RES_AD2S1210_positionOrSpdRegRead(BSP_RES_AD2S1210_REG_ADDR_POSITIONMSB, \
//                BSP_RES_AD2S1210_REG_ADDR_POSITIONLSB,BSP_RES_AD2S1210_REG_ADDR_FAULT,BSP_RES_AD2S1210_REG_ADDR_FAULT);
//}

static void BSP_RES_AD2S1210_configResolver(const BSP_RES_AD2S1210_resCfgRegisters_S *reg,
                                                BSP_RES_AD2S1210_err_E *outErr)
{
    uint8 dosMismatchRegVal = 0u;
    static uint8 freqRegVal = 0u;
    uint8 losThresRegVal = 0u;
    uint8 dosSuperThresRegVal = 0u;
    uint8 dosResetMaxRegVal = 0u;
    uint8 dosResetMinRegVal = 0u;
    uint8 lotHighThrRegVal = 0u;
    uint8 lotLowThrRegVal = 0u;
    static uint8 readResult = 0u;
//    static uint8 readResult1 = 0u;
//    static uint8 readResult2 = 0u;
//    static uint8 theta = 0u;
    BSP_RES_AD2S1210_err_E errLocal = BSP_RES_AD2S1210_err_OK;
//while(1)
//{
    //激励频率10kHz 0x91
    BSP_RES_AD2S1210_regWrite(BSP_RES_AD2S1210_REG_ADDR_EXFREQUENCY, reg->EXCFrequencyREG);
    readResult = BSP_RES_AD2S1210_regRead(BSP_RES_AD2S1210_REG_ADDR_EXFREQUENCY);
    freqRegVal = ((readResult == reg->EXCFrequencyREG) ? 0 : 1);
//}
    //LOS threshold 0x88
    BSP_RES_AD2S1210_regWrite(BSP_RES_AD2S1210_REG_ADDR_LOSTHRES, reg->LOSThresholdREG);
    readResult = BSP_RES_AD2S1210_regRead(BSP_RES_AD2S1210_REG_ADDR_LOSTHRES);
    losThresRegVal = ((readResult == reg->LOSThresholdREG) ? 0 : 1);

    //DOS mismatch 0x8A
    BSP_RES_AD2S1210_regWrite(BSP_RES_AD2S1210_REG_ADDR_DOSMISTHRES, reg->DOSMismatchREG);
    readResult = BSP_RES_AD2S1210_regRead(BSP_RES_AD2S1210_REG_ADDR_DOSMISTHRES);
    dosMismatchRegVal = ((readResult == reg->DOSMismatchREG) ? 0 : 1);

    //DOS super threshold 0x89
    BSP_RES_AD2S1210_regWrite(BSP_RES_AD2S1210_REG_ADDR_DOSORTHRES, reg->DOSOverRangeREG);
    readResult = BSP_RES_AD2S1210_regRead(BSP_RES_AD2S1210_REG_ADDR_DOSORTHRES);
    dosSuperThresRegVal = ((readResult == reg->DOSOverRangeREG) ? 0 : 1);

    //DOS reset max 0x8B
    BSP_RES_AD2S1210_regWrite(BSP_RES_AD2S1210_REG_ADDR_DOSRSTMXTHRES, reg->DOSResetMaxREG);
    readResult = BSP_RES_AD2S1210_regRead(BSP_RES_AD2S1210_REG_ADDR_DOSRSTMXTHRES);
    dosResetMaxRegVal = ((readResult == reg->DOSResetMaxREG) ? 0 : 1);

    //DOS reset min 0x8C
    BSP_RES_AD2S1210_regWrite(BSP_RES_AD2S1210_REG_ADDR_DOSRSTMITHRES, reg->DOSResetMinREG);
    readResult = BSP_RES_AD2S1210_regRead(BSP_RES_AD2S1210_REG_ADDR_DOSRSTMITHRES);
    dosResetMinRegVal = ((readResult == reg->DOSResetMinREG) ? 0 : 1);

    //LOT high threshold 0x8D
    BSP_RES_AD2S1210_regWrite(BSP_RES_AD2S1210_REG_ADDR_LOTHITHRES, reg->LOTHighREG);
    readResult = BSP_RES_AD2S1210_regRead(BSP_RES_AD2S1210_REG_ADDR_LOTHITHRES);
    lotHighThrRegVal = ((readResult == reg->LOTHighREG) ? 0 : 1);

    //LOT low threshold 0x8E
    BSP_RES_AD2S1210_regWrite(BSP_RES_AD2S1210_REG_ADDR_LOTLOTHRES, reg->LOTLowREG);
    readResult = BSP_RES_AD2S1210_regRead(BSP_RES_AD2S1210_REG_ADDR_LOTLOTHRES);
    lotLowThrRegVal = ((readResult == reg->LOTLowREG) ? 0 : 1);

//    writeResAd2s1210SamplePin(1);
//    StdIf_Delay(0,1u);
////              Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_SAMPLE_1210_PH10, 0);
//    writeResAd2s1210SamplePin(0);
//    ///调试
//    readResult1 = BSP_RES_AD2S1210_regRead(BSP_RES_AD2S1210_REG_ADDR_POSITIONMSB);
//    readResult2 = BSP_RES_AD2S1210_regRead(BSP_RES_AD2S1210_REG_ADDR_POSITIONLSB);
//    theta = (uint8)(((readResult1 << 8) + readResult2) >> 4);
//
////    readResult1 = BSP_RES_AD2S1210_regRead(BSP_RES_AD2S1210_REG_ADDR_VELOCITYMSB);
////    readResult2 = BSP_RES_AD2S1210_regRead(BSP_RES_AD2S1210_REG_ADDR_VELOCITYLSB);

    if((freqRegVal!=0) || (losThresRegVal!=0) || (dosMismatchRegVal!=0) || (dosSuperThresRegVal!=0) \
    || (dosResetMaxRegVal!=0) || (dosResetMinRegVal!=0) || (lotHighThrRegVal!=0) || (lotLowThrRegVal!=0))
    {
        errLocal = BSP_RES_AD2S1210_err_SPI_CONFIGURATION;
    }

    if(outErr != NULL_PTR)
    {
        *outErr = errLocal;
    }
//}
}
#if 0
static uint8 BSP_RES_AD2S1210_regRead_DMA_Async_Transfer( uint8 addrReg)
{
    AD2S1210_TxBufferDMA_u8[0U] = addrReg;
    AD2S1210_TxBufferDMA_u8[1U] = addrReg;

    Spi_SetupEB(AD2S1210_SPI_CHANNEL,
                (uint8 *) &AD2S1210_TxBufferDMA_u8[0U],
                (uint8 *) &AD2S1210_RxBufferDMA_u8[0U],
                2U);

    Spi_AsyncTransmit(AD2S1210_SPI_CHANNEL);
    StdIf_Delay(0,5u);
    Spi_MainFunction_Handling();

    return AD2S1210_RxBufferDMA_u8[1U];
}


static void BSP_RES_AD2S1210_configResolver_DMA_Async_Transfer(const BSP_RES_AD2S1210_resCfgRegisters_S *reg,
                                                BSP_RES_AD2S1210_err_E *outErr)
{
    uint8 dosMismatchRegVal = 0u;
    uint8 freqRegVal = 0u;
    uint8 losThresRegVal = 0u;
    uint8 dosSuperThresRegVal = 0u;
    uint8 dosResetMaxRegVal = 0u;
    uint8 dosResetMinRegVal = 0u;
    uint8 lotHighThrRegVal = 0u;
    uint8 lotLowThrRegVal = 0u;
    uint8 readResult = 0u;
    BSP_RES_AD2S1210_err_E errLocal = BSP_RES_AD2S1210_err_OK;

    AD2S1210_TxBufferDMA_u8[0U] = BSP_RES_AD2S1210_REG_ADDR_EXFREQUENCY;
    AD2S1210_TxBufferDMA_u8[1U] = reg->EXCFrequencyREG;
    AD2S1210_TxBufferDMA_u8[2U] = BSP_RES_AD2S1210_REG_ADDR_LOSTHRES;
    AD2S1210_TxBufferDMA_u8[3U] = reg->LOSThresholdREG;
    AD2S1210_TxBufferDMA_u8[4U] = BSP_RES_AD2S1210_REG_ADDR_DOSMISTHRES;
    AD2S1210_TxBufferDMA_u8[5U] = reg->DOSMismatchREG;
    AD2S1210_TxBufferDMA_u8[6U] = BSP_RES_AD2S1210_REG_ADDR_DOSORTHRES;
    AD2S1210_TxBufferDMA_u8[7U] = reg->DOSOverRangeREG;
    AD2S1210_TxBufferDMA_u8[8U] = BSP_RES_AD2S1210_REG_ADDR_DOSRSTMXTHRES;
    AD2S1210_TxBufferDMA_u8[9U] = reg->DOSResetMaxREG;
    AD2S1210_TxBufferDMA_u8[10U] = BSP_RES_AD2S1210_REG_ADDR_DOSRSTMITHRES;
    AD2S1210_TxBufferDMA_u8[11U] = reg->DOSResetMinREG;
    AD2S1210_TxBufferDMA_u8[12U] = BSP_RES_AD2S1210_REG_ADDR_LOTHITHRES;
    AD2S1210_TxBufferDMA_u8[13U] = reg->LOTHighREG;
    AD2S1210_TxBufferDMA_u8[14U] = BSP_RES_AD2S1210_REG_ADDR_LOTLOTHRES;
    AD2S1210_TxBufferDMA_u8[15U] = reg->LOTLowREG;

    AD2S1210_TxBufferDMA_u8[16U] = BSP_RES_AD2S1210_REG_ADDR_EXFREQUENCY;
    AD2S1210_TxBufferDMA_u8[17U] = BSP_RES_AD2S1210_REG_ADDR_LOSTHRES;
    AD2S1210_TxBufferDMA_u8[18U] = BSP_RES_AD2S1210_REG_ADDR_DOSMISTHRES;
    AD2S1210_TxBufferDMA_u8[19U] = BSP_RES_AD2S1210_REG_ADDR_DOSORTHRES;
    AD2S1210_TxBufferDMA_u8[20U] = BSP_RES_AD2S1210_REG_ADDR_DOSRSTMXTHRES;
    AD2S1210_TxBufferDMA_u8[21U] = BSP_RES_AD2S1210_REG_ADDR_DOSRSTMITHRES;
    AD2S1210_TxBufferDMA_u8[22U] = BSP_RES_AD2S1210_REG_ADDR_LOTHITHRES;
    AD2S1210_TxBufferDMA_u8[23U] = BSP_RES_AD2S1210_REG_ADDR_LOTLOTHRES;
    //ÅäÖÃÄ£Ê½ÏÂÐèÒª¶à·¢ËÍÒ»Ö¡
    AD2S1210_TxBufferDMA_u8[24U] = BSP_RES_AD2S1210_REG_ADDR_FAULT;

    Spi_SetupEB(AD2S1210_SPI_CHANNEL,
                (uint8 *) &AD2S1210_TxBufferDMA_u8[0U],
                (uint8 *) &AD2S1210_RxBufferDMA_u8[0U],
                25U);

    Spi_AsyncTransmit(AD2S1210_SPI_CHANNEL);
    StdIf_Delay(0,90u);//80Îª×îÐ¡Öµ£¬DMA´«ÊäÍê³É±êÖ¾Î»ÖÃ1
    Spi_MainFunction_Handling();
    //StdIf_Delay(0,70u);

    freqRegVal = AD2S1210_RxBufferDMA_u8[17] != reg->EXCFrequencyREG;
    losThresRegVal = AD2S1210_RxBufferDMA_u8[18] != reg->LOSThresholdREG;
    dosMismatchRegVal = AD2S1210_RxBufferDMA_u8[19] != reg->DOSMismatchREG;
    dosSuperThresRegVal = AD2S1210_RxBufferDMA_u8[20] != reg->DOSOverRangeREG;
    dosResetMaxRegVal = AD2S1210_RxBufferDMA_u8[21] != reg->DOSResetMaxREG;
    dosResetMinRegVal = AD2S1210_RxBufferDMA_u8[22] != reg->DOSResetMinREG;
    lotHighThrRegVal = AD2S1210_RxBufferDMA_u8[23] != reg->LOTHighREG;
    lotLowThrRegVal = AD2S1210_RxBufferDMA_u8[24] != reg->LOTLowREG;

    if((freqRegVal!=0) || (losThresRegVal!=0) || (dosMismatchRegVal!=0) || (dosSuperThresRegVal!=0) \
    || (dosResetMaxRegVal!=0) || (dosResetMinRegVal!=0) || (lotHighThrRegVal!=0) || (lotLowThrRegVal!=0))
    {
        errLocal = BSP_RES_AD2S1210_err_SPI_CONFIGURATION;
    }

    if(outErr != NULL_PTR)
    {
        *outErr = errLocal;
    }
}
#endif

//static uint16 BSP_RES_AD2S1210_ConfigModeGetAngle(void)
//{
//  BSP_RES_AD2S1210_err_E errLocal = BSP_RES_AD2S1210_err_OK;
//
//  uint16 angle = 0;
//  uint8 angleH = 0;
//  uint8 angleL = 0;
//
//  //???????¡À1us
//  //SAMPLE????????????
//  Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_SAMPLE_1210_PH10, 1);
//
//  StdIf_Delay(0,1u);
//  //SAMPLE????????????
//  Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_SAMPLE_1210_PH10, 0);
//
//  angleH = BSP_RES_AD2S1210_regRead(BSP_RES_AD2S1210_REG_ADDR_POSITIONMSB);
//  angleL = BSP_RES_AD2S1210_regRead(BSP_RES_AD2S1210_REG_ADDR_POSITIONLSB);
//  angle = (angleH << 8) + angleL;
//
//  return angle;
//}

#pragma CODE_SECTION(BSP_RES_AD2S1210_angleRequest, ".TI.ramfunc");
void BSP_RES_AD2S1210_angleRequest(BSP_RES_AD2S1210_device_S *resolver, BSP_RES_AD2S1210_err_E *outErr)
{
    BSP_RES_AD2S1210_err_E errLocal = BSP_RES_AD2S1210_err_OK;

#if (BSP_CFG_ARG_CHK_EN == DEF_ENABLED)
    if(outErr != NULL_PTR)
    {
        if(resolver != NULL_PTR)
        {
#endif // BSP_CFG_ARG_CHK_EN

            if(resolver->isResBusy == FALSE)//FALSE
            {
                //数据将从位置和速度积分器传输到位置和速度寄存器
//              Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_SAMPLE_1210_PH10, 1);
                writeResAd2s1210SamplePin(1);
                StdIf_Delay(0,1u);
//              Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_SAMPLE_1210_PH10, 0);
                writeResAd2s1210SamplePin(0);

                //BSP_RES_AD2S1210_readReqDMA(&errLocal);
                BSP_RES_AD2S1210_positionOrSpdRegRead(BSP_RES_AD2S1210_REG_ADDR_POSITIONMSB, \
                BSP_RES_AD2S1210_REG_ADDR_POSITIONLSB,BSP_RES_AD2S1210_REG_ADDR_FAULT,BSP_RES_AD2S1210_REG_ADDR_FAULT);

                if(errLocal == BSP_RES_AD2S1210_err_OK)
                {
                    resolver->isResBusy = TRUE;//在发出一次读数据时，isResBusy置1，在FOC中断中获取角度时isResBusy清零
                }
            }
            else
            {
                errLocal = BSP_RES_AD2S1210_err_BUSY;
            }

#if (BSP_CFG_ARG_CHK_EN == DEF_ENABLED)
        }
        else
        {
            errLocal = BSP_RES_AD2S1210_err_ARG_NULL;
        }
    }
    else
    {
        // BSP_BREAKPOINT
    }
#endif // #if (BSP_CFG_ARG_CHK_EN == DEF_ENABLED)

    if(outErr != NULL_PTR)
    {
        *outErr = errLocal;
    }
}

//static void BSP_RES_AD2S1210_readReqDMA(BSP_RES_AD2S1210_err_E *outErr)
//{
//
////    BSP_RES_AD2S1210_err_E errLocal = BSP_RES_AD2S1210_err_OK;
//    ERR_E errLocal;
//    // MCU_SPI_msg_U BSP_RES_AD2S1210_txBuffer[4];
//    sint16 destLastOffset, srcLastOffset;

//  BSP_RES_AD2S1210_txBuffer[0].B.ctx = BSP_RES_AD2S1210_spiCtx;
// //   BSP_RES_AD2S1210_txBuffer[0].B.ctx.B.endOfQueue = FALSE;
// //   BSP_RES_AD2S1210_txBuffer[0].B.ctx.B.continuousCS = FALSE;
//  BSP_RES_AD2S1210_txBuffer[0].B.data = BSP_RES_AD2S1210_REG_ADDR_POSITIONMSB;//???????? ??????8??

//  BSP_RES_AD2S1210_txBuffer[1].B.ctx = BSP_RES_AD2S1210_spiCtx;
// //   BSP_RES_AD2S1210_txBuffer[1].B.ctx.B.endOfQueue = FALSE;
// //   BSP_RES_AD2S1210_txBuffer[1].B.ctx.B.continuousCS = FALSE;
//  BSP_RES_AD2S1210_txBuffer[1].B.data = BSP_RES_AD2S1210_REG_ADDR_POSITIONLSB;//???????? ??????8??

// //   if (read_fault_interval % 2 == 0)
// //   {
//      BSP_RES_AD2S1210_txBuffer[2].B.ctx = BSP_RES_AD2S1210_spiCtx;
//  //  BSP_RES_AD2S1210_txBuffer[2].B.ctx.B.endOfQueue = FALSE;
//  //  BSP_RES_AD2S1210_txBuffer[2].B.ctx.B.continuousCS = FALSE;
//      BSP_RES_AD2S1210_txBuffer[2].B.data = BSP_RES_AD2S1210_REG_ADDR_FAULT;//??????????????????????
// //   }
// //   else
// //   {
// //       BSP_RES_AD2S1210_txBuffer[2].B.ctx = BSP_RES_AD2S1210_spiCtx;
// //   //  BSP_RES_AD2S1210_txBuffer[2].B.ctx.B.endOfQueue = FALSE;
// //   //  BSP_RES_AD2S1210_txBuffer[2].B.ctx.B.continuousCS = FALSE;
// //       BSP_RES_AD2S1210_txBuffer[2].B.data = BSP_RES_AD2S1210_REG_ADDR_VELOCITYMSB;//?????????????????? ??????8??
// //   }

//  BSP_RES_AD2S1210_txBuffer[3].B.ctx = BSP_RES_AD2S1210_spiCtx;
// //   BSP_RES_AD2S1210_txBuffer[3].B.ctx.B.endOfQueue = FALSE;
// //   BSP_RES_AD2S1210_txBuffer[3].B.ctx.B.continuousCS = FALSE;
//  BSP_RES_AD2S1210_txBuffer[3].B.data = BSP_RES_AD2S1210_REG_ADDR_VELOCITYLSB;//?????????????????? ??????8??

    // //disable channels in order to modify the registers
    // MCU_DMA_disCh(BSP_RES_AD2S1210_dmaRxChId, &errLocal);

    // if(errLocal == ERR_OK)
    // {
    //  MCU_DMA_disCh(BSP_RES_AD2S1210_dmaTxChId, &errLocal);
    // }
    // if(errLocal == ERR_OK)
    // {
    //  // set the offsets so when the transmission finishes,
    //  // the pointers to RAM point back to the array beginnings
    //  // Since destination is defined as uint16, 2 byte offset, source is a
    //  // MCU_SPI_msg_U union type - 4 bytes offset.
    //  destLastOffset = - (int16_t)(4)*BSP_RES_AD2S1210_SPI_OFFSET_1_BYTES;
    //  srcLastOffset  = - (int16_t)(4)*BSP_RES_AD2S1210_SPI_OFFSET_4_BYTES;
    //  MCU_DMA_setDestLastOffset(BSP_RES_AD2S1210_dmaRxChId, destLastOffset, &errLocal);
    // }
    // if(errLocal == ERR_OK)
    // {
    //  MCU_DMA_setSourceLastOffset(BSP_RES_AD2S1210_dmaTxChId, srcLastOffset, &errLocal);
    // }
    // if(errLocal == ERR_OK)
    // {
    //  /* PRQA S 0306 1 # Casting to set the DMA destination address. */
    //  MCU_DMA_setDest(BSP_RES_AD2S1210_dmaRxChId, ((uint32) &BSP_RES_AD2S1210_rxBuffer[0]), &errLocal);
    // }
    // if(errLocal == ERR_OK)
    // {
    //  /* PRQA S 0306 1 # Casting to set the DMA source address. */
    //  MCU_DMA_setSource(BSP_RES_AD2S1210_dmaTxChId, ((uint32) &BSP_RES_AD2S1210_txBuffer[0]), &errLocal);
    // }
    // if(errLocal == ERR_OK)
    // {
    //  MCU_DMA_setMajorCnt(BSP_RES_AD2S1210_dmaRxChId, 4, &errLocal);
    // }
    // if(errLocal == ERR_OK)
    // {
    //  MCU_DMA_setMajorCnt(BSP_RES_AD2S1210_dmaTxChId, 4, &errLocal);
    // }
    // if(errLocal == ERR_OK)
    // {
    //  MCU_DMA_enCh(BSP_RES_AD2S1210_dmaRxChId, &errLocal);
    // }
    // if(errLocal == ERR_OK)
    // {
    //  MCU_DMA_enCh(BSP_RES_AD2S1210_dmaTxChId, &errLocal);
    // }
    // if(errLocal != ERR_OK)
    // {
    //  *outErr = BSP_RES_AD2S1210_err_SPI_TRANSFER;
    // }
    // else
    // {
    //  *outErr = BSP_RES_AD2S1210_err_OK;
    // }
//}

// void BSP_RES_AD2S1210_dmaCallback(void *param)
// {

//     BSP_RES_AD2S1210_device_S *resolver = (BSP_RES_AD2S1210_device_S *) param;
//     DRV_SPI_err_E drvErr = DRV_SPI_err_NONE;

// #if (BSP_CFG_ARG_CHK_EN == DEF_ENABLED)
//     if(param != NULL_PTR)
//     {
// #endif // BSP_CFG_ARG_CHK_EN
//         if(BSP_RES_AD2S1210_isInitialised == TRUE)
//         {//???????????????????????????¡¤?????????FALSE
//             resolver->isResBusy = (DRV_SPI_isNonBlockingTransferComplete(BSP_RES_AD2S1210_spiId, &drvErr) == TRUE) ? FALSE : TRUE;

//         }
// #if (BSP_CFG_ARG_CHK_EN == DEF_ENABLED)
//     }
//     else
//     {
//         BSP_BREAKPOINT
//     }
// #endif // #if (BSP_CFG_ARG_CHK_EN == DEF_ENABLED)
// }

#pragma CODE_SECTION(BSP_RES_AD2S1210_getAngle, ".TI.ramfunc");
uint16 BSP_RES_AD2S1210_getAngle( BSP_RES_AD2S1210_device_S *resolver, BSP_RES_AD2S1210_err_E *outErr)
{
    BSP_RES_AD2S1210_err_E errLocal = BSP_RES_AD2S1210_err_OK;
    static uint16 rawAngle;
//    uint16 compensatedAngle = 0u;

#if (BSP_CFG_ARG_CHK_EN == DEF_ENABLED)
    if(outErr != NULL_PTR)
    {
        if(resolver != NULL_PTR)
        {
#endif // BSP_CFG_ARG_CHK_EN

            if(resolver->isResBusy != FALSE )
            {
                spiGetPositionOrSpdReg(AD2S1210_RxSpdOrPositionBuffer_u8);

                rawAngle = BSP_RES_AD2S1210_getAngleInfo(&errLocal);

                G_FaultReg = AD2S1210_RxSpdOrPositionBuffer_u8[3U];

                resolver->isResBusy = FALSE;
//                if(errLocal == BSP_RES_AD2S1210_err_OK )
//                {
////                    compensatedAngle = (rawAngle - resolver->config->commutationAngleOffset) &
////                                       BSP_RES_PGA411_BIT_MASK_ANGLE_VAL;
//                    compensatedAngle = rawAngle;
//                }
            }
            else
            {
                errLocal = BSP_RES_AD2S1210_err_BUSY;
            }

#if (BSP_CFG_ARG_CHK_EN == DEF_ENABLED)
        }
        else
        {
            errLocal = BSP_RES_AD2S1210_err_ARG_NULL;
        }
    }
    else
    {
        // BSP_BREAKPOINT
    }
#endif // #if (BSP_CFG_ARG_CHK_EN == DEF_ENABLED)

    if(outErr != NULL_PTR)
    {
        *outErr = errLocal;
    }

    return rawAngle;

}

#pragma CODE_SECTION(BSP_RES_AD2S1210_getAngleInfo, ".TI.ramfunc");
static uint16 BSP_RES_AD2S1210_getAngleInfo(BSP_RES_AD2S1210_err_E *outErr)
{
    uint16 angle = 0u;

    //由于读当前地址时，返回的是上次的读寄存器值，所以数据从数组1开始
    angle = ((AD2S1210_RxSpdOrPositionBuffer_u8[1] & 0xFF) << 8) + (AD2S1210_RxSpdOrPositionBuffer_u8[2] & 0xFF);

    angle = angle >> 4;

    return angle;
}

//uint8 BSP_RES_AD2S1210_getFaultReg(void)
//{
//  ERR_E    errStm    = ERR_OK;
//  // DRV_DIO_err_E errDio1;
//  uint8 faulttemp = 0;
//  uint8 faultFlagCnt = 0;
//  uint8 faultFlagTemp = 0;
//
////    if (read_fault_interval % 2 == 0)
////    {
//      faulttemp = BSP_RES_AD2S1210_rxBuffer[3];
//      //?????????????????????? ????????????????????SAMPLE?????????????? ?????????????????????
//      // DRV_DIO_writePin(BSP_RES_AD2S1210_pins[BSP_RES_AD2S1210_pins_SAMPLE]->port,
//      //      BSP_RES_AD2S1210_pins[BSP_RES_AD2S1210_pins_SAMPLE]->portPin,
//      //               1, &errDio1);
//      Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_SAMPLE_1210_PH10, 1);
//
////                DRV_PIT_wait(0u, 0u, 1u, &drvPitErr);
//      // DRV_DIO_writePin(BSP_RES_AD2S1210_pins[BSP_RES_AD2S1210_pins_SAMPLE]->port,
//      //                  BSP_RES_AD2S1210_pins[BSP_RES_AD2S1210_pins_SAMPLE]->portPin,
//      //                   0, &errDio1);
//      Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_SAMPLE_1210_PH10, 0);
//
////        if (faulttemp == 0)
////        {
////            faultFlag = (faultFlag << 1);
////        }
////        else
////        {
////            faultFlag = (faultFlag << 1) | 0x01;
////        }
////
////        faultFlagTemp = faultFlag;
////        while (faultFlagTemp)
////        {
////            faultFlagCnt += (faultFlagTemp & 0x01);
////            faultFlagTemp >>= 1;
////        }
//
//      fault = faulttemp;
//  return fault;
//}

uint8 BSP_RES_AD2S1210_getPinFaultState(void)
{
//    ERR_E errLocal;
    uint8 rtn = 0x0;//bit0表示LOT bit1表示DOS  返回值 高表示有故障
    uint8 lotvalue = 1;//低电平表示故障
    uint8 dosvalue = 1;//低电平表示故障

    lotvalue = readResAd2s1210LotPin();

    dosvalue = readResAd2s1210DosPin();

    if ((lotvalue == 0)&&(dosvalue == 1))
    {
        rtn = RES_FAULT_LOT;
    }
    else if ((lotvalue == 1)&&(dosvalue == 0))
    {
        rtn = RES_FAULT_DOS;
    }
    else if ((lotvalue == 0)&&(dosvalue == 0))
    {
        rtn = RES_FAULT_LOT_DOS;
    }
    else
    {
        rtn = RES_FAULT_NONE;
    }
    return rtn;
}

#pragma CODE_SECTION(BSP_RES_AD2S1210_decideFaultState, ".TI.ramfunc");
void BSP_RES_AD2S1210_decideFaultState(void)
{

    uint8 resolverErr;
    uint8 inputDegrade = 0;
    uint8 losLessValue = 0;
    uint8 dosOverSuperRange = 0;
    uint8 dosOverMismatch = 0;
    uint8 trackOverLot = 0;
    uint8 spdOverRange = 0;
    uint8 phaseErrOverRange = 0;
    uint8 configParityErr = 0;
    static uint16 cnt0 = 0;
    static uint16 cnt1 = 0;
    static uint16 cnt2 = 0;
    static uint16 cnt3 = 0;
    static uint16 cnt4 = 0;
    static uint16 cnt5 = 0;
    static uint16 cnt6 = 0;
    static uint16 cnt7 = 0;
    static uint16 cnt8 = 0;

    // Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_SAMPLE_1210_PH10, 1);
    // Dio_WriteChannel(DioConf_DioChannel_DioChannel_DO_SAMPLE_1210_PH10, 0);
    // StdIf_Delay(0,1u);
    // resolverErr = BSP_RES_AD2S1210_regRead(BSP_RES_AD2S1210_REG_ADDR_FAULT);

    resolverErr = G_FaultReg;
    inputDegrade = (resolverErr & 0x80)>>7;
    losLessValue = (resolverErr & 0x40)>>6;
    dosOverSuperRange = (resolverErr & 0x20)>>5;
    dosOverMismatch = (resolverErr & 0x10)>>4;
    trackOverLot = (resolverErr & 0x8)>>3;
    spdOverRange = (resolverErr & 0x4)>>2;
    phaseErrOverRange = (resolverErr & 0x2)>>1;
    configParityErr = (resolverErr & 0x1)>>0;
    if(inputDegrade == 1)
    {
        cnt0++;
        if(cnt0>500)//50
        {
            AD2S1210_faultReg_U.B.inputDegradeErr = 1;
            cnt0 = 0;
        }
    }
    else
    {
        cnt0 = 0;
    }

    if(losLessValue == 1)
    {
        cnt1++;
        if(cnt1>500)//50
        {
            AD2S1210_faultReg_U.B.losLessValueErr = 1;
            cnt1 = 0;
        }
    }
    else
    {
        cnt1 = 0;
    }

    if(dosOverSuperRange == 1)
    {
        cnt2++;
        if(cnt2>500)//50
        {
            AD2S1210_faultReg_U.B.dosOverSuperRangeErr = 1;
            cnt2 = 0;
        }
    }
    else
    {
        cnt2 = 0;
    }

    if(dosOverMismatch == 1)
    {
        cnt3++;
        if(cnt3>500)//50
        {
            AD2S1210_faultReg_U.B.dosOverMismatchErr = 1;
            cnt3 = 0;
        }
    }
    else
    {
        cnt3 = 0;
    }

    if(trackOverLot == 1)
    {
        cnt4++;
        if(cnt4>500)//50
        {
            AD2S1210_faultReg_U.B.trackOverLotErr = 1;
            cnt4 = 0;
        }
    }
    else
    {
        cnt4 = 0;
    }

    if(spdOverRange == 1)
    {
        cnt5++;
        if(cnt5>500)//50
        {
            AD2S1210_faultReg_U.B.spdOverRangeErr = 1;
            cnt5 = 0;
        }
    }
    else
    {
        cnt5 = 0;
    }

    if(phaseErrOverRange == 1)
    {
        cnt6++;
        if(cnt6>500)//50
        {
            AD2S1210_faultReg_U.B.phaseErrOverRangeErr = 1;
            cnt6 = 0;
        }
    }
    else
    {
        cnt6 = 0;
    }

    if(configParityErr == 1)
    {
        cnt7++;
        if(cnt7>500)//50
        {
            AD2S1210_faultReg_U.B.configParityErrLog = 1;
            cnt7 = 0;
        }
    }
    else
    {
        cnt7 = 0;
    }

    if(resolverErr != 0)
    {
        cnt8++;
        if(cnt8>50)//50
        {
            AD2S1210_faultReg_U.B.resolverErr = 1;
            cnt8 = 0;
        }
    }
    else
    {
        cnt8 = 0;
    }

}

void BSP_RES_AD2S1210_clearAllFault(void)
{
    AD2S1210_faultReg_U.resErr = 0;
}

