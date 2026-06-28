/*
 * death_time_compensate.c
 *
 * Created on: 2021年3月8日
 * Author:
 */

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "death_time_compensate.h"
#include "ctrl_errors.h"
#include "cfg_motor.h"
#include "utils.h"
#include "mdl_lowpass_flt.h"
#include "function.h"
#include <math.h>

/*************************************************************************************************************
 *                                  PRIVATE DEFINES                                                          *
 *************************************************************************************************************/
//导通延时时间：0.216us
//关断延时时间：1.022us
//IGBT导通压降：1.9v
//二极管导通压降：1.9v
#define CURRENT_THRESHOLD   3.0f
#define IGBT_VOLTAGE    1.4f                                                   //IGBT管压降
#define DIODE_VOLTAGE   1.35f                                                   //二极管管压降
#define DEATH_TIME      0.0000025f                                              //死区时间 0.000003656f
#define ON_TIME_DELAY   0.000000193f                                            //开通延时时间
#define OFF_TIME_DELAY  0.000000770f                                            //关断延时时间
#define TIME_COMPENSATE DEATH_TIME + ON_TIME_DELAY - OFF_TIME_DELAY             //由延时或死区造成的补偿时间

#define ANGLE_RANGE     360//360 32768
//#define MULTIPLYFACTOR1 1.3333333f                                            //  4/3
//#define MULTIPLYFACTOR2 0.6666667f                                            //  2/3
//#define MULTIPLYFACTOR3 1.1547005f                                            //  2*sqrt(3)/3
//#define MULTIPLYFACTOR4 0.5000000f                                            //  1/2
//#define MULTIPLYFACTOR5 0.8660254f                                            //  sqrt(3)/2

#define ON_TIME_LOSS_VOLTAGE    (IGBT_VOLTAGE*ON_TIME_DELAY + DIODE_VOLTAGE*OFF_TIME_DELAY)
#define OFF_TIME_LOSS_VOLTAGE   (DIODE_VOLTAGE*ON_TIME_DELAY + IGBT_VOLTAGE*OFF_TIME_DELAY)

#define ZERO_CURRENT_TRESHOLD_HIGH_SPEED 50.2654824                         //450rpm
#define ZERO_CURRENT_TRESHOLD_LOW_SPEED  47.1238898                         //500rpm

//#define METHOD_PHASE_CURRENT
//#define ZERO_CURRENT_CAL
//#define SECTOR_METHOD_CAL

/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES                                                       *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE VARIABLES                                                        *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION                                              *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION                                            *
 *************************************************************************************************************/
//static int8_t DEATH_current_sign(float32 value,float32 current_threshold);
/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DEFINITION                                              *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief 电压法死区补偿.
 *************************************************************************************************************
 * @param  [out]
 * @return No return value.
 *************************************************************************************************************
 * @exception
 *************************************************************************************************************
 * @author
 * @date   2019-05-13
 *************************************************************************************************************/
void DEATH_time_compensate(CTRL_io_S *io)
{
    static float32 uave=0.0f;                                               //由管压降等效补偿的电压
    static float32 terr=0.0f;                                               //总体补偿时间
    static float32 uerr = 0.0f;                                             //总体补偿电压
    uint16 frequency = 10000;                                               //控制频率
    float32 udc = 400;                                                      //直流母线电压倒数乘子 400
    static sint8 sector = 0;                                                //扇区 1
    float32 ualphacom = 0.0f;                                               //死区补偿ualpha
    float32 uabetacom = 0.0f;                                               //死区补偿ubeta
    float32 ualphazerocom;                                                  //零点钳位电压
    float32 ubetazerocom;                                                   //零点钳位电压
    float32 uszerocom=0.0f;                                                 //零点钳位电流补偿电压
    float32 ialpha_lpf;                                                     //alpha滤波电流
    float32 ibeta_lpf;                                                      //beta滤波电流
    float32 id_lpf;                                                         //id滤波电流
    float32 iq_lpf;                                                         //iq滤波电流
    static uint8 zero_compensate_flag = FALSE;
    ERR_E errLocal = ERR_OK;

    // Check input arguments
    NULL_CHECK1(errLocal, io);

    if(errLocal == ERR_OK)
    {
        //电压
        udc = io->v_lowdc;
        //频率设置
        frequency = io->frequencyRequest;

        //电流滤波
        //A相电流滤波,滤波周期1k
        id_lpf = MDL_LOWPASS_FLT_Update(io->is_meas_d,&i_d_flt);
        iq_lpf = MDL_LOWPASS_FLT_Update(io->is_meas_q,&i_q_flt);
        //park逆变换
        ialpha_lpf = id_lpf*io->cos_value - iq_lpf*io->sin_value;
        ibeta_lpf  = id_lpf*io->sin_value + iq_lpf*io->cos_value;

        // ialpha_lpf = id_lpf*io->cos_value_1point5Ts - iq_lpf*io->sin_value_1point5Ts;
        // ibeta_lpf  = id_lpf*io->sin_value_1point5Ts + iq_lpf*io->cos_value_1point5Ts;

        uint16 angle = ((uint16) ((atan2f(ibeta_lpf, ialpha_lpf) + CTRL_2PI) * ((float32) ANGLE_RANGE / CTRL_2PI)));
        if(angle > ANGLE_RANGE)
        {
            angle = angle - ANGLE_RANGE;
        }
        else
        {
            ;
        }

        //判断扇区
        if((angle<30)||(angle>330))
        {
            sector = 1;

            uave = ON_TIME_LOSS_VOLTAGE;

            terr = TIME_COMPENSATE;
        }
        else if((angle>=30)&&(angle<=90))
        {
            sector = 2;

            uave = ON_TIME_LOSS_VOLTAGE;

            terr = TIME_COMPENSATE;
        }
        else if((angle>90)&&(angle<150))
        {
            sector = 3;

            uave = OFF_TIME_LOSS_VOLTAGE;//+

            terr = (TIME_COMPENSATE);//+
        }
        else if((angle>=150)&&(angle<=210))
        {
            sector = 4;

            uave = OFF_TIME_LOSS_VOLTAGE;//+

            terr = (TIME_COMPENSATE);//+
        }
        else if((angle>210)&&(angle<270))
        {
            sector = 5;

            uave = OFF_TIME_LOSS_VOLTAGE;//+

            terr = (TIME_COMPENSATE);//+
        }
        else if((angle>=270)&&(angle<=330))
        {
            sector = 6;

            uave = ON_TIME_LOSS_VOLTAGE;

            terr = TIME_COMPENSATE;
        }
        else
        {
            ;
        }

        uerr = (terr * udc + uave)*frequency;

        if(sector == 1)
        {
            ualphacom = CTRL_4BY3*uerr;

            uabetacom = 0.0f;
        }
        else if(sector == 2)
        {
            ualphacom = CTRL_2BY3*uerr;

            uabetacom = CTRL_2SQRT3BY3*uerr;
        }
        else if(sector == 3)
        {
            ualphacom = -CTRL_2BY3*uerr;

            uabetacom = CTRL_2SQRT3BY3*uerr;
        }
        else if(sector == 4)
        {
            ualphacom = -CTRL_4BY3*uerr;

            uabetacom = 0.0f;
        }
        else if(sector == 5)
        {
            ualphacom = -CTRL_2BY3*uerr;

            uabetacom = -CTRL_2SQRT3BY3*uerr;
        }
        else if(sector == 6)
        {
            ualphacom = CTRL_2BY3*uerr;

            uabetacom = -CTRL_2SQRT3BY3*uerr;
        }
        else
        {
            uabetacom = 0.0f;

            uabetacom = 0.0f;
        }

#ifdef ZERO_CURRENT_CAL

        if(io->w_m < ZERO_CURRENT_TRESHOLD_LOW_SPEED)
        {
            zero_compensate_flag = TRUE;
        }
        else if(io->w_m > ZERO_CURRENT_TRESHOLD_HIGH_SPEED)
        {
            zero_compensate_flag = FALSE;
        }
        else
        {
            ;
        }

        if(zero_compensate_flag == TRUE)
        {
            uszerocom = io->deathComp;
        }
        else
        {
            uszerocom = 0.0f;
        }
#endif
        if(((angle<95)&&(angle>85))||((angle<275)&&(angle>265)))
        {
            ualphazerocom = uszerocom;
            ubetazerocom = 0.0f;
        }
        else if(((angle<35)&&(angle>25))||((angle<215)&&(angle>205)))
        {
            ualphazerocom = uszerocom*CTRL_1BY2;
            ubetazerocom = -uszerocom*CTRL_SQRT3BY2;
        }
        else if(((angle<155)&&(angle>145))||((angle<335)&&(angle>325)))
        {
            ualphazerocom = -uszerocom*CTRL_1BY2;
            ubetazerocom = -uszerocom*CTRL_SQRT3BY2;
        }
        else
        {
            ualphazerocom = 0.0f;
            ubetazerocom = 0.0f;
        }

        ualphacom += ualphazerocom;
        uabetacom += ubetazerocom;

        io->uaphacom = ualphacom;
        io->ubetacom = uabetacom;
        io->deathsector = sector;
    }
    else
    {
        ;
    }

}

