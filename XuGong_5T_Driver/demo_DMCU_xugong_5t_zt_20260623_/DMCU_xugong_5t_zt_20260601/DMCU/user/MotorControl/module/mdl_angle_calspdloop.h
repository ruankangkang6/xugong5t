/*****************************************************************************************************//*
 * @file     mdl_angle_calspdloop.h																		*
 * @author   																						*
 * @brief    mdl_angle_cal header file																	*
 ********************************************************************************************************
																										*
 ********************************************************************************************************/
#ifndef APP_MODULES_MDL_ANGLE_CALSPDLOOP_H_
#define APP_MODULES_MDL_ANGLE_CALSPDLOOP_H_

/*********************************************************************************************************
 *                       INCLUDE FILES
 ********************************************************************************************************/
#include "Data_Types.h"

/*********************************************************************************************************
 *                         DEFINES                                                                       *
 *********************************************************************************************************/
//#define AUTO_ZERO_POINT_CAL_SPD_LOOP

/*********************************************************************************************************
 *                       CONSTANTS
 ********************************************************************************************************/

/*********************************************************************************************************
 *                       DATA STRUCTURES
 ********************************************************************************************************/
//ת�ٻ�������λ״̬��
typedef enum MDL_ANGLE_CAL_SPD_LOOP_stateMachine_ENUM
{
    MdlAngleCalSpdLoopSMIdle = 0,				//!< ת�ٻ���ʶ��λ����״̬
	MdlAngleCalSpdLoopSMRampCurrent,			//!< ��id����
	MdlAngleCalSpdLoopSMRoughEstimate,			//!< ֱ���ƶ����Ա�ʶ
	MdlAngleCalSpdLoopSMDecreaseCurrent,		//!< ��id����
	MdlAngleCalSpdLoopSMSpdLoop,				//!< ת�ٻ��ɼ�Iq
	MdlAngleCalSpdLoopSMSpdLoopDown,			//!< ��ת�ٻ�
    MdlAngleCalSpdLoopSMFinished,				//!< ת�ٻ���ʶ��λ���
    MdlAngleCalSpdLoopSMStopped
} MDL_ANGLE_CAL__SPD_LOOP_stateMachine_E;

//ת�ٻ���λ�������㴦���ṹ��
struct MDL_ANGLE_CAL_SPD_LOOP_commutationAngle_STRUCT {
	float32 				id_buffer;				//!< id������
	float32				iq_output;				//!< ת�ٻ����iq

	float32				spd_buffer;				//!< ת�ٻ�����
	uint16 			resolverValue;			//!< ��ǰ�������ֵ
	uint32            resoverValueSum;		//!< �������ֵ֮��
	uint16			resolverValueAver;		//!< �������ֵ��ֵ����Ϊ���Թ�����λֵ

	float32				iq_sample_filter;		//!< �˲���ǰ����ֵ
	float32				iq_sample_sum;			//!< �˲���iq����ֵ֮��
	float32				iq_sample_aver;			//!< �˲���iq����ֵ��ֵ
	float32				iREF;					//!< �ο�����
	uint16			angleOffsetIdentify;	//!< ��ʶ����λ

    MDL_ANGLE_CAL__SPD_LOOP_stateMachine_E stateSpdLoopMachine;
};

//ת�ٻ�����ṹ��
struct MDL_ANGLE_CAL_SPD_LOOP_outPutCtrl_STRUCT {
    float32   is_ref_d;							//!< ת�ٻ���ʶ��λ�ο�id
    float32   is_ref_q;							//!< ת�ٻ���ʶ��λ�ο�iq
    uint32    th_m;								//!< �����������ֵ
    float32   w_m;								//!< ��еת�� (rad/s)
	boolean 	 calibrateFinish;					//!< ����궨��ɱ�־λ
};

typedef struct MDL_ANGLE_CAL_SPD_LOOP_commutationAngle_STRUCT MDL_ANGLE_CAL_SPD_LOOP_commutationAngle_S;

typedef struct MDL_ANGLE_CAL_SPD_LOOP_outPutCtrl_STRUCT MDL_ANGLE_CAL_SPD_LOOP_outPutCtrl_S;

/*********************************************************************************************************
 *                       GLOBAL AND STATIC VARIABLES
 ********************************************************************************************************/


/*********************************************************************************************************
 *                       PUBLIC FUNCTION PROTOTYPES
 ********************************************************************************************************/
MDL_ANGLE_CAL_SPD_LOOP_outPutCtrl_S * MDL_ANGLE_Offset_SpdLoop(void);

#endif /* APP_MODULES_MDL_ANGLE_CALSPDLOOP_H_ */

/*********************************************************************************************************
 *                       END OF FILE
 ********************************************************************************************************/
