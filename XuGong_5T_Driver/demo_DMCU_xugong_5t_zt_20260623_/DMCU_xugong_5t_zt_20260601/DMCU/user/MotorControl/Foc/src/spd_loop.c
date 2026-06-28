/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "spd_loop.h"
#include "pi_parameter.h"
#include "function.h"
#include "control.h"
#include <math.h>

/*************************************************************************************************************
*                                  PRIVATE DEFINES                                                          *
*************************************************************************************************************/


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


/*************************************************************************************************************
*                                  PUBLIC FUNCTIONS DEFINITION                                              *
*************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief 转速环.利用直接电流环控制，在调试用，实际转速环利用扭矩输出实现。
 *************************************************************************************************************
 * @param  [out] void
 * @param  [in] CTRL_io_S 速度控制参数
 * @return No return value.
 *************************************************************************************************************
 * @exception
 *************************************************************************************************************
 * @author
 * @date   2019-05-13
 *************************************************************************************************************/
void Spd_loopUsingIdIq(void* controlValue)
{
    CTRL_io_S * ctrlParam = (CTRL_io_S *)controlValue;
    static uint8 speedCircle_Counter = 0u;
    static float32 speedOut_Id = 0;
    static boolean field_weak_flag = FALSE;
    static boolean field_weak_resetFlag = FALSE;
    float32 field_weak_id = 0.0;
    float32 iFW_margin = 1 / CTRL_SQRT3 * 0.95;
    float32 T_ref_pi = 0.0f;
    float32 speed_ref_temp = 0.0f;
    float32 w_m_temp = 0.0f;
    float32 is_ref_d_temp = 0.0f;
    float32 is_ref_q_temp = 0.0f;
    float32 modul_ratio_temp = 0.0f;
    float32 v_dc_temp = 0.0f;
    float32 ud_ref_temp = 0.0f;
    float32 uq_ref_temp = 0.0f;
    float32 field_weakening_id_temp = 0.0f;

    //赋值
    speed_ref_temp = ctrlParam->speed_ref;
    w_m_temp = ctrlParam->w_m;
    is_ref_d_temp = ctrlParam->is_ref_d;
    is_ref_q_temp = ctrlParam->is_ref_q;
    modul_ratio_temp = ctrlParam->modul_ratio_observ;//modul_ratio
    v_dc_temp = ctrlParam->v_dc;
    ud_ref_temp = ctrlParam->ud_ref;
    uq_ref_temp = ctrlParam->uq_ref;
    field_weakening_id_temp = ctrlParam->field_weakening_id;

    if (speedCircle_Counter >= 20)
    {
        speedCircle_Counter = 0;

        CTRL_PI_UPDATE(motorRPM_pi, speed_ref_temp, w_m_temp, T_ref_pi);
        //第二象限45度角
        speedOut_Id = (T_ref_pi > 0.0) ? 0 : T_ref_pi; //(T_ref_pi < 0.0) ? 0 : -T_ref_pi;
        is_ref_q_temp = T_ref_pi;

        //弱磁滞环
        if (modul_ratio_temp <= 92)
        {
            field_weak_flag = FALSE;
        }
        else if (modul_ratio_temp >= 95)
        {
            field_weak_flag = TRUE;
        }
        else
        {
            ;
        }

        if (field_weak_flag == FALSE)
        {
            is_ref_d_temp = speedOut_Id;
        }
        else
        {
            ;
        }
    }
    else
    {
        speedCircle_Counter++;
    }

    if (field_weak_flag == TRUE)
    {
        //弱磁
        float32 field_weak_VoltRef = v_dc_temp * iFW_margin;
        float32 field_weak_Voltfdb = sqrt(ud_ref_temp * ud_ref_temp + uq_ref_temp * uq_ref_temp);
        f_w_pi.A = 0.0f;
        CTRL_PI_UPDATE(f_w_pi, field_weak_VoltRef, field_weak_Voltfdb, field_weak_id);

        is_ref_d_temp = is_ref_d_temp + field_weak_id;

        is_ref_d_temp = (is_ref_d_temp) > speedOut_Id ? speedOut_Id : is_ref_d_temp;

        field_weak_resetFlag = TRUE;
    }
    else
    {
        if (field_weak_resetFlag == TRUE)
        {
            // Reset digital PI controller states
            PI_ctrlReset(&f_w_pi);

            field_weak_resetFlag = FALSE;
        }
        else
        {

        }

    }

    field_weakening_id_temp = field_weak_id * 10;
    ctrlParam->is_ref_d = is_ref_d_temp;
    ctrlParam->is_ref_q = is_ref_q_temp;
    ctrlParam->field_weakening_id = field_weakening_id_temp;

}
