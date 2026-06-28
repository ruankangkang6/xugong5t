/*********************************************************************************************************//**
 * @file    over_modulation.c                                                                                *
 * @authors                                                                                                  *
 * @brief   Motor over_modulation source file.                                                               *
 *************************************************************************************************************
 * @page misra_violations MISRA-C:2012 violations                                                            *                                                                             *
 * Violates MISRA 2012 Advisory Dir 4.9, A function should be used in preference to a function-like          *
 * macro where they are interchangeable.                                                                     *
 * @li A function could probably be used instead of this function-like macro.                                *
 *     (PRQA QAC Message 3453)                                                                               *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "over_modulation.h"
//#include "rba_DiagLib_MemUtils.h"
#include "function.h"
#include "control.h"
#include "mdl_ism.h"
#include <math.h>
#include <string.h>

/*************************************************************************************************************
 *                                  PRIVATE DEFINES                                                          *
 *************************************************************************************************************/
#define OVBER_MOD_TIME_METHOD_SECTOR_TWO_ENABLE TRUE

/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES                                                       *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE VARIABLES                                                        *
 *************************************************************************************************************/
static boolean enter_setctor2_flag = FALSE;

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION                                              *
 *************************************************************************************************************/


/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION                                            *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DEFINITION                                              *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief Function used to limit Ud and Uq voltage.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   1970-01-01
 ************************************************************************************************************/
OverModulation_dqx VdqLmt(float32 Vd, float32 Vq, float32 VoltageLimit)
{
    OverModulation_dqx lVdqLmt_Vsdq;
    float32 VsdLmt,VsqLmt;
    float32 Vdabs,Vqabs;

    Vdabs = (Vd > 0.000f) ? Vd:-Vd;
    Vqabs = (Vq > 0.000f) ? Vq:-Vq;

    if(Vdabs >= Vqabs)
    {
        VsdLmt = VoltageLimit;

        if(Vd > VsdLmt)
        {
            Vd=VsdLmt;
        }
        else if((Vd+VsdLmt) < 0)
        {
            Vd=-VsdLmt;
        }
        else
        {
            ;
        }

        VsqLmt = sqrtf((VsdLmt+Vd)*(VsdLmt-Vd));

        if(Vq > VsqLmt)
        {
            Vq = VsqLmt;
        }
        else if((Vq+VsqLmt) < 0)
        {
            Vq = -VsqLmt;
        }
        else
        {
            ;
        }
    }
    else
    {
        VsqLmt = VoltageLimit;

        if(Vq > VsqLmt)
        {
            Vq = VsqLmt;
        }
        else if((Vq+VsqLmt) < 0)
        {
            Vq = -VsqLmt;
        }
        else
        {
            ;
        }

        VsdLmt = sqrtf((VsqLmt+Vq)*(VsqLmt-Vq));

        if(Vd > VsdLmt)
        {
            Vd = VsdLmt;
        }
        else if((Vd+VsdLmt) < 0)
        {
            Vd = -VsdLmt;
        }
        else
        {
            ;
        }
    }

    lVdqLmt_Vsdq.dx= Vd;
    lVdqLmt_Vsdq.qx = Vq;

    return (lVdqLmt_Vsdq);
}

/*********************************************************************************************************//**
 * @brief Function used to limit dutycycle.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   1970-01-01
 ************************************************************************************************************/
OverModulation_time TimeLimit_OverModulation(float32 t1,float32 t2)
{
    OverModulation_time timeOverModulation;
    float32 time1,time2;

    memset(&timeOverModulation, 0, sizeof(OverModulation_time));

    time1 = t1;
    time2 = t2;

#if OVBER_MOD_TIME_METHOD_SECTOR_TWO_ENABLE == TRUE
    //根据t1和t2来进行过调制
    if(time1 >= time2)
    {
        if((time1 + time2/2) <= 1.000f)//精确到小数点后三位
        {
            if((time1+time2) > 1.000f)
            {
                time1 = time1/(time1+time2);
                time2 = 1.000f - time1;
                timeOverModulation.overModdulationSector = OverModulation_sector_ONE;
            }
            else
            {
                timeOverModulation.overModdulationSector = OverModulation_sector_Liner;
            }
        }
        else
        {
            if(enter_setctor2_flag == TRUE)
            {
                time1 = 1.000f;
                time2 = 0.000f;
            }
            else{;}
            timeOverModulation.overModdulationSector = OverModulation_sector_TWO;
        }

    }
    else
    {
        if((time2 + time1/2) <= 1.000f)//精确到小数点后三位
        {
            if((time1+time2) > 1.000f)
            {
                time1 = time1/(time1+time2);
                time2 = 1.000f - time1;
                timeOverModulation.overModdulationSector = OverModulation_sector_ONE;
            }
            else
            {
                timeOverModulation.overModdulationSector = OverModulation_sector_Liner;
            }
        }
        else
        {
            if(enter_setctor2_flag == TRUE)
            {
                time2 = 1.000f;
                time1 = 0.000f;
            }
            else{;}
            timeOverModulation.overModdulationSector = OverModulation_sector_TWO;
        }
    }
#else
    if((time1+time2) > 1.000f)
    {
        time1 = time1/(time1+time2);
        time2 = 1.000f - time1;
        timeOverModulation.overModdulationSector = OverModulation_sector_ONE;
    }
    else
    {
        timeOverModulation.overModdulationSector = OverModulation_sector_Liner;
    }
#endif
    timeOverModulation.time1 = time1;
    timeOverModulation.time2 = time2;

    return timeOverModulation;
}

/*********************************************************************************************************//**
 * @brief Function used to limit voltage.
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date   1970-01-01
 ************************************************************************************************************/
#pragma CODE_SECTION(VoltageLimit_OverModulation, ".TI.ramfunc");
void VoltageLimit_OverModulation(void* controlValue)
{
    CTRL_io_S * io = (CTRL_io_S *)controlValue;

    float32 vs_ref_mag_local = 0.0f;
    float32 vs_ref_mag_lim_Inscribed_circle = 0.0f;
    float32 vs_ref_mag_lim_zon1 = 0.0f;
    float32 vs_ref_mag_lim_max = 0.0f;
    float32 vs_ref_mag_lim = 0.0f;
    float32 overMod_voltRatio;
    float32 overMod_voltRatio_square;
    uint8   overMod_segmentNumber = 10;//10 8
    float32 overMod_segmentStep;
    uint8   overMod_segment = 0;
    sint16  overMod_voltRatio_rampIn;
    static sint16  overMod_voltRatio_rampOut;
    sint16  overMod_voltRatio_rampStep = 100;
    sint16  overMod_voltRatio_rampLowLim = 0;
    sint16  overMod_voltRatio_rampUpLim = 1000;
    float32  overMod_voltRatio_rampOut_fp;

    vs_ref_mag_local = io->voltageRefMag;
    vs_ref_mag_lim_Inscribed_circle = io->voltageMagLiner;
    vs_ref_mag_lim_zon1 = io->voltageZone1MagMax;
    vs_ref_mag_lim_max = io->voltageMagMax;
    vs_ref_mag_lim = io->voltageRefLimit;
    enter_setctor2_flag = FALSE;
    //over modulation continous from zone 1 to zone 2
    if(vs_ref_mag_local > vs_ref_mag_lim_Inscribed_circle)
    {
        //if(vs_ref_mag_local > vs_ref_mag_lim)
        if(vs_ref_mag_local > vs_ref_mag_lim_zon1)
        {
            //???????
            if(vs_ref_mag_local > vs_ref_mag_lim_max)
            {
                vs_ref_mag_local = vs_ref_mag_lim_max;
            }
            else{;}
            //overMod_voltRatio = 1.1547005f - 0.1547005*(vs_ref_mag_local-vs_ref_mag_lim)/(vs_ref_mag_lim_max - vs_ref_mag_lim);
            overMod_voltRatio_square = (vs_ref_mag_local-vs_ref_mag_lim_zon1)/(vs_ref_mag_lim_max - vs_ref_mag_lim_zon1);
            overMod_voltRatio_square = powf(overMod_voltRatio_square, 2.0f);
            //overMod_voltRatio_rampIn = overMod_voltRatio_square * 1000;
            //斜坡
            // overMod_voltRatio_rampOut = MDL_ISM_ramp(overMod_voltRatio_rampIn,overMod_voltRatio_rampOut,     \
            // overMod_voltRatio_rampStep,overMod_voltRatio_rampLowLim,overMod_voltRatio_rampUpLim);
            // overMod_voltRatio_rampOut_fp = ((float32)overMod_voltRatio_rampOut) * 0.001f;

            overMod_voltRatio_rampOut_fp = overMod_voltRatio_square;
            overMod_voltRatio = 1.1547005f - 0.1547005*overMod_voltRatio_rampOut_fp;
            overMod_segmentStep = 0.1547005/overMod_segmentNumber;
            overMod_segment = (uint8)((overMod_voltRatio - 1.0f)/overMod_segmentStep);
            if(overMod_segment == 0)
            {
                overMod_voltRatio = 1.0f;
                enter_setctor2_flag = TRUE;
            }
            else
            {
                overMod_voltRatio = 1.0f + overMod_segmentStep*((float32)(overMod_segment));
            }
            //overMod_voltRatio = (overMod_voltRatio < 1.01f) ? 1.0f : overMod_voltRatio;
            if((vs_ref_mag_lim >= (vs_ref_mag_lim_Inscribed_circle)*overMod_voltRatio))                 //1.0000f-1.1547005f 0.577-0.6666
            {
                vs_ref_mag_local = vs_ref_mag_lim_max;
                if(io->sin_svm_angle_m < 0.50000f)
                {
                    io->sin_svm_angle_m = CTRL_0_NUMBER;
                    io->cos_svm_angle_m = CTRL_1_NUMBER;
                }
                else
                {
                    io->sin_svm_angle_m = CTRL_SQRT3BY2;
                    io->cos_svm_angle_m = CTRL_1BY2;
                }
            }
            else
            {
                vs_ref_mag_local = vs_ref_mag_lim;
            }
            io->OverMdSec_limVolt = OverModulation_sector_TWO;
        }
        else
        {
            io->OverMdSec_limVolt = OverModulation_sector_ONE;
        }
    }
    else
    {
        io->OverMdSec_limVolt = OverModulation_sector_Liner;
    }

    io->voltageRefMag = vs_ref_mag_local;
}
/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DEFINITION                                             *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/

