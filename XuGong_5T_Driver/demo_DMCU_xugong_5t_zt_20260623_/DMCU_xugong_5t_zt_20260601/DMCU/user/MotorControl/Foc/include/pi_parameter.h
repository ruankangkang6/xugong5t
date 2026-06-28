/*
 * theta_Compensate.h
 *
 * Created on: 2022年8月8日
 * Author:
 */
#ifndef PI_PARAMEMTER_H
#define PI_PARAMEMTER_H
/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "Data_Types.h"

/*************************************************************************************************************
*                                  DEFINES                                                                  *
*************************************************************************************************************/
//((pi_S).B * (pi_S).e1)→((pi_S).B * (pi_S).e0)
//PI调节
#define CTRL_PI_UPDATE(pi_S, ref, meas, out)                                                   \
        (pi_S).e0 = (ref) - (meas);                                                            \
        (pi_S).u0 = ((pi_S).A * ((pi_S).e0 - (pi_S).e1)) + ((pi_S).B * (pi_S).e0) + (pi_S).u1; \
        if((pi_S).u0 > (pi_S).UHI) { (pi_S).u0 = (pi_S).UHI; }                                 \
        if((pi_S).u0 < (pi_S).ULO) { (pi_S).u0 = (pi_S).ULO; }                                 \
        (pi_S).e1 = (pi_S).e0;                                                                 \
        (pi_S).u1 = (pi_S).u0;                                                                 \
        (out)     = (pi_S).u0

#define SPEED_CTRL_PI_UPDATE(pi_S, ref, meas, out)                                                   \
        (pi_S).e0 = (ref) - (meas);                                                            \
        if (((pi_S).e0 > -300) && ((pi_S).e0 < 300))                                            \
            (pi_S).u0 = ((pi_S).A * ((pi_S).e0 - (pi_S).e1)) + ((pi_S).B * (pi_S).e0) + (pi_S).u1; \
        else                                                                                \
            (pi_S).u0 = ((pi_S).A * ((pi_S).e0 - (pi_S).e1)) + (pi_S).u1; \
        if((pi_S).u0 > (pi_S).UHI) { (pi_S).u0 = (pi_S).UHI; }                                 \
        if((pi_S).u0 < (pi_S).ULO) { (pi_S).u0 = (pi_S).ULO; }                                 \
        (pi_S).e1 = (pi_S).e0;                                                                 \
        (pi_S).u1 = (pi_S).u0;                                                                 \
        (out)     = (pi_S).u0

//纯KP调节
#define CTRL_P_UPDATE(p_S, ref, meas, out)                                                  \
    (p_S).e0 = (ref) - (meas);                                                          \
        (p_S).u0 = ((p_S).A * ((p_S).e0 - (p_S).e1)) + (p_S).u1;                            \
        if((p_S).u0 > (p_S).UHI) { (p_S).u0 = (p_S).UHI; }                                  \
        if((p_S).u0 < (p_S).ULO) { (p_S).u0 = (p_S).ULO; }                                  \
        (p_S).e1 = (p_S).e0;                                                                \
        (p_S).u1 = (p_S).u0;                                                                \
        (out)    = (p_S).u0

/*************************************************************************************************************
*                                  ENUMERATIONS                                                             *
*************************************************************************************************************/

/*************************************************************************************************************
*                                  UNIONS                                                                   *
*************************************************************************************************************/

/*************************************************************************************************************
*                                  DATA STRUCTURES                                                          *
*************************************************************************************************************/
//! PI controller
typedef struct CTRL_pi_STRUCT
{
    float32 KP;           //!< Proportional gain
    float32 TI;           //!< Integral time constant
    float32 TS;           //!< Sample time
    float32 ULO;          //!< Control action lower bound
    float32 UHI;          //!< Control action upper bound
    float32 A;            //!< Digital PI controller parameter
    float32 B;            //!< Digital PI controller parameter
    float32 e0;           //!<
    float32 e1;           //!< Digital PI controller state (error)
    float32 u0;           //!<
    float32 u1;           //!< Digital PI controller state (control action)
} CTRL_pi_S;

/*************************************************************************************************************
*                                  GLOBAL VARIABLES DECLARATION                                             *
*************************************************************************************************************/
// PI controller structure
extern CTRL_pi_S motorRPM_pi;
extern CTRL_pi_S spd_anti_slide_pi;
extern CTRL_pi_S anti_shock_pi;
extern CTRL_pi_S w_m_angleoffset_pi;
extern CTRL_pi_S i_q_filter_pi;
extern CTRL_pi_S sw_pll_pi;
extern CTRL_pi_S i_d_pi;
extern CTRL_pi_S i_q_pi;
extern CTRL_pi_S f_w_pi;
extern CTRL_pi_S fw_fa_pi;

extern float32   CTRL_TS;
extern float32   CTRL_RS;
extern float32   CTRL_LD;
extern float32   CTRL_LQ;
extern float32   CTRL_PHI;
extern uint8     CTRL_ZP;
extern float32   CTRL_JM;
extern float32   CTRL_TS_1000;

/*************************************************************************************************************
*                                  PUBLIC FUNCTIONS DECLARATION                                             *
*************************************************************************************************************/
void PI_currentPar_cal(float32 *w_m_copy, float32 *is_ref_q_copy);
void PI_updateParam(CTRL_pi_S *controller);
void PI_ctrlReset(CTRL_pi_S *controller);
float32 PI_update(float32 e0, CTRL_pi_S *controller);
void PI_reset(void);
void PI_init(void);
void PI_getCtrlParam(void * param1, void * param2);
void PI_currentPar_set(uint8 mode);
#endif
/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
