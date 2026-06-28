/*********************************************************************************************************//**
 * @file    mdl_ism.c                                                                                        *
 * @authors 																							 *
 * @brief   Inverter State Machine (ISM) source file.                                                        *
 * @details 本模块实现逆变器状态机(ISM)，管理电机控制器从启动到关断的全部状态转换。
 *          ISM_handler() 周期调用，是应用层执行流程的总调度器。
 *          同时包含KL15下电管理、斜坡函数(Ramp)、扭矩/速度/电流步进控制等功能。
 *          状态转换路径: START -> WAIT -> READY -> RUN (可回到READY/LOCKOUT/FAULT) -> DISCHARGE/SHUT_DOWN
 *************************************************************************************************************
																											 *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
/* ---- 板级接口 ---- */
#include "boardinterface.h"

/* ---- ISM模块头文件 ---- */
#include "mdl_ism.h"
/* ---- FOC磁场定向控制 ---- */
#include "foc.h"
/* ---- 工具函数 ---- */
#include "utils.h"
/* ---- 通用功能 ---- */
#include "function.h"
/* ---- 驱动电机控制 ---- */
#include "drive_motor_ctrl.h"
#include <string.h>
/* ---- 电机配置参数 ---- */
#include "cfg_motor.h"
/* ---- 错误控制模块 ---- */
#include "mdl_errorCtrl.h"
/* ---- 测试模块 ---- */
#include "mdl_test.h"
/* ---- 角度校准速度环 ---- */
#include "mdl_angle_calspdloop.h"
/* ---- 防滑坡模块 ---- */
#include "mdl_anti_slide_slope.h"
/* ---- 定时器延时 ---- */
#include "timerDelay.h"
/* ---- PI参数 ---- */
#include "pi_parameter.h"
/* ---- 应用层设备错误 ---- */
#include "mdl_applicationDevErr.h"
/* ---- MSE模块 ---- */
#include "mse.h"
/* ---- 电机主模块 ---- */
#include "motor_main.h"
#include "mdl_errorCtrl.h"
//#include "SBC_RteIF.h"
//#include "bsp_res_ad2s1210.h"
/* ---- 电容充电监控 ---- */
#include "mdl_caps_charge_monitor.h"
/* ---- 网络管理 ---- */
#include "nm.h"
/* ---- 整车模块 ---- */
#include "mdl_car.h"

/* ---- NVM非易失存储 ---- */
#include "nvm.h"
/* ---- 温度模块 ---- */
#include "mdl_temp.h"


/* ---- 全局调试/标志变量 ---- */
uint16 early = 0; // 提前使能调试标志
uint16 clearFlag = 0; // 清除标志(调试)

/*************************************************************************************************************
 *                                  PRIVATE DEFINES                                                          *
 *************************************************************************************************************/

/* ---- ISM功能开关宏定义 ---- */
#define ENABLE_SPEED_LOOP                               TRUE
#define MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_ENABLE         FALSE    //FALSE   TRUE
#define MDL_ISM_VARIABLE_STEP_ENABLE                    FALSE    
#define MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD      100       //零扭矩-顶齿扭矩阈值，30*0.1=3Nm
#define MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET                10.0f     //零扭矩-顶齿扭矩为3*0.1=0.3NM

/*************************************************************************************************************
 *                                  PRIVATE DATA TYPES                                                       *
 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  PRIVATE VARIABLES                                                        *
 *************************************************************************************************************/
//µ÷ÊÔstatic MDL_ISM_handle_S MDL_ISM_Handle    = { 0 };
/* ---- 接收上层(VCU/CAN)命令 ---- */
MDL_ISM_RxFromSwcCmd_S ismCmdRx = { 0 }; // 接收上层ISM命令结构体

boolean ismInitFinishFlag = FALSE; // 初始化完成标志
/* ---- ISM初始化完成标志 ---- */
static MDL_ISM_handle_S MDL_ISM_Handle    = { 0 }; // ISM核心句柄: 运行状态/校准/命令
/* ---- ISM核心句柄: 运行状态/校准结果/驱动命令 ---- */
static MDL_ISM_err_S   MDL_ISM_mErrors    = { 0 }; // ISM错误记录: 状态+事件位
/* ---- ISM错误记录: 状态错误位 + 事件错误位 ---- */
static MDL_ISM_state_E MDL_ISM_mState     = MDL_ISM_state_START; // 当前状态，上电默认START
/* ---- ISM当前状态，上电默认为START ---- */
static boolean          MDL_ISM_mDischarge = FALSE; // 放电状态标志
/* ---- 放电状态标志 ---- */
static boolean          MDL_ISM_mSysFault  = FALSE; // 系统故障综合标志
/* ---- 系统故障标志 ---- */
static uint16 MDL_ISM_speedStep = 100;														//	0.3rpm/1ms

/*============================================================================
 *  斜坡步长参数(Ramp Step) -- ISM_handler() 每约1ms调用一次
 *  以下步长值即为每个调用周期内的最大增量
 *============================================================================*/
static uint16 MDL_ISM_torqueStep = CFG_TORQUE_STEP_PER_MILSECOND; 						//	0.1NM/1 CFG_TORQUE_STEP_7_PER_MILSECOND
static uint16 MDL_ISM_isStep = 1;														    //	0.1A/1ms
static uint16 MDL_ISM_thetaStep = 2;													    //	0.01098°/1 20000
static sint32 MDL_ISM_spd_upLimit = 80000; // 速度上限(rpm精度)
static sint32 MDL_ISM_spd_underLimit = -80000; // 速度下限
//这里是电机本体的最大扭矩，不变。有单独的扭矩管理函数
static sint16 MDL_ISM_torque_upLimit = (sint16)(CFG_MOTOR_T_MAX * TORQUE_PRECISION); // 扭矩上限(电机本体最大值)
/*---- 扭矩上下限(电机本体最大扭矩，不可变) ----*/
static sint16 MDL_ISM_torque_underLimit = (sint16)(-(CFG_MOTOR_T_MAX * TORQUE_PRECISION)); // 扭矩下限
static sint16 MDL_ISM_is_upLimit = CFG_is_Max*10; // 电流上限(0.1A精度)
static sint16 MDL_ISM_is_underLimit = -CFG_is_Max*10; // 电流下限
static sint16 MDL_ISM_theta_upLimit = 16383; // 角度上限(0~16383=0~180度)
static sint16 MDL_ISM_theta_underLimit = 0; // 角度下限
static uint16 MDL_ISM_trqStepSpdLoop = CFG_TORQUE_STEP_PER_MILSECOND; 					//	0.1NM/1
static uint16 MDL_ISM_idqStep = 1; // Id/Iq电流步长
static sint16 MDL_ISM_id_upLimit = 0; // Id上限(通常为0或负，弱磁用)
static sint16 MDL_ISM_iq_upLimit = CFG_is_Max*10; // Iq上限
static sint16 MDL_ISM_idq_underLimit = -CFG_is_Max*10;	 // Id/Iq下限
static boolean          MDL_ISM_mIgnition  = FALSE; // ISM内部点火状态标志
static boolean          KL15IoSignal  = FALSE; // KL15当前IO信号
static boolean          KL15IoSignalLast  = FALSE; // KL15上一次IO信号(边沿检测)
static boolean          powerDownStartFlag  = FALSE; // 下电流程启动标志
static boolean          powerDownSpdCheckFlag  = FALSE; // 下电速度检查完成标志
static MDL_CAPS_MON_dischargeStatus_E MDL_ISM_capsDischarged = MDL_CAPS_MON_dischargeStatus_noOperation; // 电容放电完成状态

ForkliftCtrlIn_S ctrlIn; // 叉车控制输入结构体
/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DEFINITION                                              *
 *************************************************************************************************************/
boolean ControlSwitchFlag = TRUE; //FALSE	 TRUE	    			//!< 增加上位机整车控制选择标志位,默认上位机控制,0:上位机控制，1:VCU控制
sint16 torquecmd = 0;								//!< 接收VCU的扭矩
uint32 time_delta = 0; // 时间增量
extern MDL_TestOpenLoop_Ctrl_S temp_ctrl; // 测试开环控制结构体(外部)

extern int AllBrakeSignal; // 全制动信号(外部)
int vcuFlag[6] = {0,0,0}; // VCU调试标志数组
/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION                                            *
 *************************************************************************************************************/
static void MDL_ISM_getCommand(MDL_ISM_RxFromSwcCmd_S *param);//static void MDL_ISM_getCommand(MDL_ISM_RxFromSwcCmd_S *param);
/*---- ISM内部状态处理函数声明 ----*/
static boolean MDL_ISM_checkLockout(void);  // 检测锁止条件
static void   MDL_ISM_handleStart(void); // 处理START状态
static void   MDL_ISM_handleWait(void); // 处理WAIT状态
static void   MDL_ISM_handleReady(void); // 处理READY状态
static void   MDL_ISM_handleSetup(void); // 处理SETUP状态
static void   MDL_ISM_handleRun(void); // 处理RUN状态
static void   MDL_ISM_handleLockout(void); // 处理LOCKOUT状态
static void   MDL_ISM_handleDischarge(void); // 处理DISCHARGE状态
static void   MDL_ISM_handleShutDown(void); // 处理SHUT_DOWN状态
static void   MDL_ISM_handleFault(void); // 处理FAULT状态

/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DEFINITION                                              *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief Function used to initialise Inverter State Machine (ISM).
 * @details 完成FOC初始化、参数设置、电容充电监控启动等。成功后状态设为WAIT，等待电流校准和电容充电。
 *************************************************************************************************************
 * @param  [in]  none
 * @param  [out] none
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/

boolean GetEnableState() // 获取逆变器使能状态
{ // 函数体开始
	return MDL_ISM_Handle.driveCmd.enableInverter_REQ; // 返回使能请求标志
} // 返回使能请求标志

void MDL_ISM_init(ERR_E * err) // ISM初始化函数
{ // 函数体开始
	ERR_E errLocal = ERR_OK; // 局部错误变量，初始无错误
 // 局部错误变量
	NULL_CHECK1(errLocal, err); // 空指针检查(NULL_CHECK1宏)
 // 空指针检查
	if (errLocal == ERR_OK) // 参数有效则继续初始化
	{ // 参数有效继续
		if (ismInitFinishFlag == TRUE) // 已初始化过则返回错误
		{ // 防止重复初始化
			errLocal = ERR_ALREADY_INITIALIZED; // 返回已初始化错误码
		} // 已初始化->返回错误
		else // 初始化未完成分支
		{ // 进入else分支体
			; // 空操作(占位)
		} // 初始化未完成的分支(空操作)
	} // 结束else分支
	else // 参数无效分支(空操作)
	{ // 参数无效分支体
		; // 空操作(占位)
	} // 结束参数无效分支

	if (errLocal == ERR_OK) // 初始化无错误则执行
	{ // 无错误则执行初始化
	    memset(&MDL_ISM_Handle, 0, sizeof(MDL_ISM_handle_S)); // 清零ISM句柄结构体
	    memset(&MDL_ISM_mErrors, 0, sizeof(MDL_ISM_err_S)); // 清零ISM句柄
	    memset(&ismCmdRx, 0, sizeof(MDL_ISM_RxFromSwcCmd_S)); // 清零错误记录
 // 清零命令缓冲
		MDL_ISM_mState = MDL_ISM_state_START; // 设置初始状态为START
		MDL_ISM_mIgnition = FALSE; // 初始状态START
		MDL_ISM_mDischarge = FALSE; // 点火初始低
		MDL_ISM_mSysFault = FALSE; // 放电初始假
		ismInitFinishFlag = TRUE; // 故障初始假
	} // 标记初始化完成
	else // 错误或无操作分支
	{ // 错误分支体
		; // 空操作(占位)
	} // 结束错误分支

	if (err != NULL_PTR) // 输出错误码给调用方
	{ // 输出错误码给调用方
		*err = errLocal;
	} // 函数返回
    return; // 函数结束
} // 函数结束符

#pragma CODE_SECTION(get_ismCmdRx, ".TI.ramfunc");
//get can msg signal
void get_ismCmdRx(void) // 从CAN获取ISM命令
{ // 函数体开始
	//来自上位机的指令
// 解析上位机CAN命令(PCU_BFI_DrvCmd 0x010)
    if (tNmRxPcuBfiDrvCmd0x010.msgUpd==1) // 检查上位机命令消息是否更新
    { // 收到新帧
        ismCmdRx.driveCmd_m.enableInverter_REQ = tNmRxPcuBfiDrvCmd0x010.PCU_BFI_enable_inverter_REQ; // 解析使能请求标志
        ismCmdRx.driveCmd_m.dischargeInverter_REQ = tNmRxPcuBfiDrvCmd0x010.PCU_BFI_discharge_inverter_REQ; // 使能请求
        ismCmdRx.driveCmd_m.cmdDirectionReference = tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_direction_reference; // 放电请求
        ismCmdRx.driveCmd_m.AngleAlign = tNmRxPcuBfiDrvCmd0x010.PCU_LTS_angle_calibrate_REQ; // 方向参考
        ismCmdRx.driveCmd_m.cmdDriveMode_MUX = tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_drive_mode_MUX; // 角度校准请求
 // 驱动模式
        ismCmdRx.driveCmd_m.ControlSwitch = tNmRxPcuBfiDrvCmd0x010.PCU_LTS_ControlSwitch; // 解析控制开关(0=上位机/1=VCU)
        //TODO:增加弱磁模式赋值 // 控制开关(0=上位机 1=VCU)
        ismCmdRx.driveCmd_m.cmdFieldWeakenMode = tNmRxPcuBfiDrvCmd0x010.PCU_BFI_Weak_Mode_cmd; // 解析弱磁模式命令
 // 弱磁模式
        tNmRxPcuBfiDrvCmd0x010.msgUpd = 0; // 清除消息更新标志，等待下一帧
    } // 清除消息更新标志
	
	//调试
	//Cmd_Is_RP = 1000;
// 根据驱动模式读取对应指令
	if (ismCmdRx.driveCmd_m.cmdDriveMode_MUX == FOC_driveMode_CURRENT) // 电流/角度标定模式
	{ // 电流标定模式
		ismCmdRx.driveCmd_m.cmdIs = tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_is; // 解析电流幅值命令Is
		ismCmdRx.driveCmd_m.cmdTheta = tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_theta; // 电流幅值Is
		ismCmdRx.driveCmd_m.cmdTorque = 0; // 电流角度Theta
		ismCmdRx.driveCmd_m.cmdSpeed  = 0; // 速度命令清零(非速度模式)
		ismCmdRx.driveCmd_m.idCmd = 0; // id命令清零
		ismCmdRx.driveCmd_m.iqCmd  = 0; // iq命令清零
	} // 电流模式分支结束
	else if (ismCmdRx.driveCmd_m.cmdDriveMode_MUX == FOC_driveMode_TORQUE) // 扭矩模式分支
	{ // 扭矩模式
		ismCmdRx.driveCmd_m.cmdIs = 0; // Is清零(非电流模式)
		ismCmdRx.driveCmd_m.cmdTheta = 0; // theta清零
		ismCmdRx.driveCmd_m.cmdTorque = tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_torque; // 解析扭矩命令(0.1Nm精度)
		ismCmdRx.driveCmd_m.cmdSpeed  = 0; // 扭矩命令
		ismCmdRx.driveCmd_m.idCmd = 0; // id清零
		ismCmdRx.driveCmd_m.iqCmd  = 0; // iq清零
	} // 扭矩模式分支结束
	else if (ismCmdRx.driveCmd_m.cmdDriveMode_MUX == FOC_driveMode_SPEED) // 速度模式分支
	{ // 速度模式
		ismCmdRx.driveCmd_m.cmdIs = 0; // Is清零
		ismCmdRx.driveCmd_m.cmdTheta = 0; // theta清零
		ismCmdRx.driveCmd_m.cmdTorque = 0; // 扭矩清零(非扭矩模式)
		ismCmdRx.driveCmd_m.cmdSpeed = tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_speed; // 解析速度命令
		ismCmdRx.driveCmd_m.idCmd = 0; // 速度命令
		ismCmdRx.driveCmd_m.iqCmd  = 0; // iq清零
	} // 速度模式分支结束
	else if(ismCmdRx.driveCmd_m.cmdDriveMode_MUX == FOC_driveMode_AGING) // 电感老化模式分支
	{ // 老化模式
		ismCmdRx.driveCmd_m.cmdIs = tNmRxPcuBfiDrvCmd0x010.PCU_BFI_cmd_is; // 解析老化电流命令
//		ismCmdRx.driveCmd_m.cmdTheta = 0; // 老化电流
//		ismCmdRx.driveCmd_m.cmdTorque = 0;
//		ismCmdRx.driveCmd_m.cmdSpeed  = 0;
//		ismCmdRx.driveCmd_m.idCmd = 0;
//		ismCmdRx.driveCmd_m.iqCmd = 0;
	} // 其他模式: 全部清零(安全)
	else // 其他/未知模式分支
	{ // 进入else分支体
		ismCmdRx.driveCmd_m.cmdIs     = 0; // Is清零
		ismCmdRx.driveCmd_m.cmdTheta  = 0; // 未知模式: 全部清零
		ismCmdRx.driveCmd_m.cmdTorque = 0; // 扭矩清零
		ismCmdRx.driveCmd_m.cmdSpeed  = 0; // 速度清零
		ismCmdRx.driveCmd_m.idCmd = 0; // id清零
		ismCmdRx.driveCmd_m.iqCmd  = 0; // iq清零
	} // 结束模式分发

} // 函数结束

uint16 KL15State = 0; // KL15下电状态机变量: 0=等待 1=确认 2=下电
//uint16 IgnitionSpdData = 0; // KL15状态机: 0=等待上电 1=点火确认 2=下电等待
uint16 driverEnableFormKL = 1;//从钥匙动作、速度、放电状态判断是否可以使能
static uint32 powerDownStartTime = 0U; // 使能判断: 1=可使能 0=禁止
/*********************************************************************************************************//** // 下电起始时间戳
 * @brief   KL15 钥匙信号状态判断
 * @details 监控KL15硬件信号下降沿，启动下电流程:
 *          1.等待电机转速降至阈值以下  2.启动电容主动放电
 *          3.超时保护(2.4秒)强制关断  4.进入SHUT_DOWN关闭门极驱动和PWM
 * @details 判断钥匙信号在不同逆变器状态、转速下的动作，输出是否可以使能
 *************************************************************************************************************
 * @param  void
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/
#pragma CODE_SECTION(KL15StateChange, ".TI.ramfunc");
void KL15StateChange(void) // KL15状态变化处理(下电流程)
{ // 函数体开始
    ERR_E             errLocal = ERR_OK; // 局部错误变量
 // 局部错误
    KL15IoSignal = readKL15Signal(); // 读取KL15硬件IO电平
//    KL15IoSignal = IgnitionData; // 读取KL15硬件IO

//    vcuFlag[0] = KL15IoSignal;
    switch (KL15State) // 进入KL15状态机分发
// ---- KL15状态机 ----
    { // 进入switch分支体
    case 0: // case0: 初始等待上电
        if (KL15IoSignal == TRUE)//第一次上电 // case0: 初始等点火
        { // KL15高电平=上电
            if (powerDownSpdCheckFlag == FALSE) // 下电速度检查未完成
            { // 下电速度未检查
                if (spdCalRefresh == TRUE) // 速度信号有效则检查实时转速
                { // 速度信号有效
                    //使用实时速度原因：避免避免高速关钥匙后，在低压电断后，车速依旧很高，又打开钥匙
                    if (fabsf(FOC_getSpdRealTime()) > 100.0f) // 实时转速>100rpm: 拒绝点火(防高速重开)
                    { // 实时转速>100rpm: 拒绝(防高速重开) // 转速>100rpm: 拒绝(防高速关钥匙重开)
                        MDL_ISM_mIgnition = FALSE; // 转速过高，禁止点火
                    } // 禁止点火
                    else // 转速安全，允许点火
                    { // 转速安全分支体
                        MDL_ISM_mIgnition = TRUE; // 允许点火
                        powerDownSpdCheckFlag = TRUE; // 允许点火
                        KL15State = 1; // 速度检查通过
                    } // 进入状态1
                } // 速度信号无效: 禁止点火
                else // 速度信号无效分支
                { // 进入else体
                    MDL_ISM_mIgnition = FALSE; // 上电时锁定电源(防意外断电)
                } // 速度无效: 禁止
            } // KL15低电平: 禁止点火

            powerLock(); // case1: 点火确认后监控关钥匙
        } // 上电锁定电源
        else // 下降沿: 上次高本次低=关钥匙
        { // KL15低电平分支体
            MDL_ISM_mIgnition = FALSE; // 记录下电起始时间戳
        } // KL15低: 禁止
        break; // 禁止使能(钥匙已关)
 // 进入状态2(下电等待)
    case 1://确认点火之后，检测钥匙关闭
        //关钥匙动作，进行下电计时 // case1: 监控关钥匙 // case2: 下电等待状态
        if ((KL15IoSignalLast == TRUE)&&(KL15IoSignal == FALSE)) // 下降沿检测: 上次高本次低
        { // 下降沿=关钥匙
            powerDownStartTime = ExtDep_TimerCounter_Get(); // 记录下电起始时间戳
 // 记录起始时间
            driverEnableFormKL = 0; // 放电过程中重新开钥匙: 特殊处理
 // 禁止使能
            KL15State = 2; // 关闭门极驱动
        } // 进入状态2 // 关闭PWM输出
        break; // 结束case1
 // 复位电容放电状态
    case 2: // case2: 下电等待
        if (KL15IoSignal == TRUE)//重新打开钥匙 // case2: 下电等待 // 恢复使能权限
        { // 重新开钥匙 // 回到READY状态(快速恢复)
            if ((MDL_ISM_mState == MDL_ISM_state_DISCHARGE)) //避免在放电过程中，重新开钥匙 // 回到点火确认状态
            { // 放电中重开: 特殊处理
                GATE_DRIVE_disable(); // 转速>10rpm: 不允许恢复使能，保持禁止
                GATE_DRIVE_pwmOff(); // 关驱动
 // 关PWM
                MDL_CAPS_resetDischarge(); // 复位电容放电状态
 // 复位放电
                driverEnableFormKL = 1; // 转速安全: 恢复使能权限
                MDL_ISM_mState = MDL_ISM_state_READY; // 恢复使能
                KL15State = 1; // 回READY
            } // 回状态1
            else if (fabsf(FOC_mFeedback.speedToVCURpm) > 10.0f) // 关钥匙超时计时(2400000us=2.4s)
            { // 转速>10rpm: 禁止恢复 // 超时到期: 强制关断
                driverEnableFormKL = 0; // 转速>10rpm: 禁止使能
            } // 禁止使能 // 关闭门极驱动
            else // 关闭PWM输出
            { // 转速安全分支体
                driverEnableFormKL = 1; // 进入SHUT_DOWN最终关断状态
                MDL_ISM_mState = MDL_ISM_state_READY; // 恢复使能
                KL15State = 1; // 回READY // 解锁电源(允许低压电断开)
            } // 回状态1
        } // 超时检测失败(未超时)
        else // 未超时分支
        { // 超时检测分支
            //关闭钥匙开始计时
            if (TRUE == TimeDealy_STM_checkTimeout(powerDownStartTime, 2400000, &errLocal)) // 关钥匙超时(2.4s) // 保存本次KL15值供下次边沿检测
            { // 超时: 强制关断 // 函数结束
                GATE_DRIVE_disable(); // 关闭门极驱动
                GATE_DRIVE_pwmOff(); // 关驱动
 // 关PWM
                MDL_ISM_mState                = MDL_ISM_state_SHUT_DOWN; // 进入SHUT_DOWN最终关断
 // 进SHUT_DOWN
                powerUnlock(); // 解锁电源
            } // 解锁电源
        } // 结束超时分支
        break; // 结束case2
    } // 结束switch
    KL15IoSignalLast = KL15IoSignal; // 保存本次KL15值供下次检测
//    vcuFlag[1] = KL15State; // 保存本次KL15值
} // 函数结束
/*********************************************************************************************************//** // ISM主状态机处理函数(核心，周期调用)
 * @brief   Inverter State Machine handler. // 函数体开始
 * @details ISM主状态机核心函数，置于TI RAM加速执行(.TI.ramfunc)。周期调用，处理流程:
 *          1.检查系统故障  2.检测KL15变化  3.获取驱动命令 // 局部错误变量
 *          4.处理放电请求(优先级最高)  5.根据状态分发handle函数 // 获取反馈转速(放电判断用)
 *          6.每状态检查错误->FAULT  7.记录错误到应用层 // 获取最新CAN命令
 * @details This handler executes periodically, updates the ISM state and controls the overall application
 *          execution. Nothing can move if the ISM state does not allow it. // 指向全局命令结构体
 ************************************************************************************************************* // 空指针检查
 * @param  [in]            *param - MDL_ISM_RxFromSwcCmd_S
 * @return No return value. // 参数有效则执行状态机
 *************************************************************************************************************
 * @authors
 * @date // 综合判断系统故障: 错误模块+FOC错误+热启动
 *************************************************************************************************************/
#pragma CODE_SECTION(MDL_ISM_handler, ".TI.ramfunc"); // 处理KL15信号状态变化
void MDL_ISM_handler(void)//void MDL_ISM_handler(MDL_ISM_RxFromSwcCmd_S *param)
{ // 解析并更新驱动命令到句柄
    MDL_ISM_RxFromSwcCmd_S *param = NULL_PTR; // 命令指针初始为空
    ERR_E             errLocal = ERR_OK; // 命令指针初始 // 非FAULT状态则清除PCU错误更新标志
 // 局部错误
    float32 spdDischarge = FOC_mFeedback.speedToVCURpm; // 获取反馈转速(放电判断用)
 // 反馈转速(放电判断)
    get_ismCmdRx(); // 获取最新CAN命令
     // 获取CAN命令 // 放电请求优先级最高
    param = &ismCmdRx; // 收到主动放电指令
    NULL_CHECK1(errLocal, param); // 指向全局命令
 // 空指针检查 // 转速<=50rpm才允许放电(避免高速关钥匙)
    if(errLocal == ERR_OK) // 参数有效则执行
    { // 参数有效 // 直接进入DISCHARGE放电状态
        // 检查系统故障状态
        MDL_ISM_mSysFault = (MDL_ERRCTRL_getSysFault()) ||  (FOC_getSysErr()) || (getWarmStartFlg() == TRUE); // 无放电请求的分支(空操作)
 // 综合判断系统故障
        KL15StateChange(); // 处理KL15信号变化
        // 更新指令 // 处理KL15变化
        MDL_ISM_getCommand(param); // 根据当前ISM状态分发
 // 更新驱动命令
        if (MDL_ISM_mState != MDL_ISM_state_FAULT) // START: 启动状态
        { // 非故障时清除错误标志 // 执行启动状态处理
            tNmRxPcuBfiDrvErr0x014.msgUpd = 0; // 非故障状态清除消息更新标志
        } // 事件错误不为0: 有错误发生

 // 记录start状态错误位
        //若接收到放电指令，则优先执行 // 跳转到FAULT故障状态
        if(MDL_ISM_Handle.driveCmd.dischargeInverter_REQ == TRUE) // 放电请求(优先) // 无事件错误: 清除start错误位
        { // 检查放电请求
            if (fabsf(spdDischarge) <= 50.0f)//避免高转速直接关钥匙时进入放电 // 转速<=50rpm才允许 // 结束START状态处理
            { // 转速<=50rpm才进入放电
                MDL_ISM_mState = MDL_ISM_state_DISCHARGE; // 进入DISCHARGE // WAIT: 等待状态
            } // 执行等待状态处理
        } // 放电请求分支结束
        else // 无放电请求
        { // 记录wait状态错误位
            ; // 跳转FAULT
        } // 放电处理结束
        /* ---------------------- *
         *           ISM          *
         * ---------------------- */ // 结束WAIT
        switch(MDL_ISM_mState) // 进入ISM状态分发switch
/* ---- ISM状态分发 ---- */ // READY: 就绪状态
        { // 执行就绪状态处理
            case MDL_ISM_state_START : // START状态入口
                MDL_ISM_handleStart();   // START状态
 // 记录ready状态错误位
                if(MDL_ISM_mErrors.event.R != 0u) // 事件错误不为0 // 跳转FAULT
                { // 事件错误不为0分支
                    MDL_ISM_mErrors.state.B.start = TRUE; // 记录start错误
                    MDL_ISM_mState                = MDL_ISM_state_FAULT; // 跳FAULT
                } // 结束READY
                else // 无事件错误分支
                { // SETUP: 设置状态
                    MDL_ISM_mErrors.state.B.start = FALSE; // 执行设置状态处理
                } // 结束START处理

                break; // WAIT状态 // 记录setup状态错误位
            case MDL_ISM_state_WAIT : // 跳转FAULT
                MDL_ISM_handleWait();   // 执行WAIT状态处理

                if(MDL_ISM_mErrors.event.R != 0u) // 检查事件错误
                { // 结束SETUP
                    MDL_ISM_mErrors.state.B.wait = TRUE; // 记录wait状态错误位
                    MDL_ISM_mState               = MDL_ISM_state_FAULT; // RUN: 运行状态
                } // 执行运行状态处理(核心)
                else // 无事件错误分支
                { // 进入事件错误处理体
                    MDL_ISM_mErrors.state.B.wait = FALSE; // 清除wait状态错误位
                } // 快速响应: 立即停止FOC
 // 记录run状态错误位
                break; // READY状态 // 跳转FAULT
            case MDL_ISM_state_READY : // READY状态入口
                MDL_ISM_handleReady(); // 执行READY处理

                if(MDL_ISM_mErrors.event.R != 0u) // 结束RUN
                { // 记录ready状态错误位
                    MDL_ISM_mErrors.state.B.ready = TRUE; // LOCKOUT: 锁止状态
                    MDL_ISM_mState                = MDL_ISM_state_FAULT; // 执行锁止状态处理
                } // 无错误分支
                else // 无事件错误
                { // 记录lockout状态错误位
                    MDL_ISM_mErrors.state.B.ready = FALSE; // 跳转FAULT
                } // 结束READY

                break; // SETUP状态
            case MDL_ISM_state_SETUP : // 结束LOCKOUT
                MDL_ISM_handleSetup(); // 执行SETUP处理
 // DISCHARGE: 放电状态
                if(MDL_ISM_mErrors.event.R != 0u) // 执行放电状态处理
                { // 记录setup状态错误位
                    MDL_ISM_mErrors.state.B.setup = TRUE; // 记录setup状态错误位
                    MDL_ISM_mState                = MDL_ISM_state_FAULT; // 记录discharge状态错误位
                } // 跳转FAULT
                else // 无错误分支
                { // 进入无错误分支体
                    MDL_ISM_mErrors.state.B.setup = FALSE; // 清除setup状态错误位
                } // 结束DISCHARGE

                break; // RUN状态 // SHUT_DOWN: 关断状态
            case MDL_ISM_state_RUN : // 执行关断状态处理
                MDL_ISM_handleRun();   // 执行RUN处理(核心)

                if(MDL_ISM_mErrors.event.R != 0u) // 记录shutdown状态错误位
                { // 跳转FAULT
                    // 快速响应停止FOC // 快速停止FOC
                    FOC_stop(); // 记录run错误
                    MDL_ISM_mErrors.state.B.run = TRUE; // 记录run状态错误位
                    MDL_ISM_mState              = MDL_ISM_state_FAULT; // 结束SHUT_DOWN
                } // 无错误分支
                else // FAULT: 故障状态
                { // 再次确保FOC已停止
                    MDL_ISM_mErrors.state.B.run = FALSE; // 执行故障状态处理(等待清除)
                } // 结束RUN
 // default: 未知状态
                break; // LOCKOUT状态 // 默认进入FAULT保证安全
            case MDL_ISM_state_LOCKOUT : // 结束switch分发
                MDL_ISM_handleLockout();   // 执行LOCKOUT处理

                if(MDL_ISM_mErrors.event.R != 0u) // 检查事件错误
                { // 无法执行(参数无效)
                    MDL_ISM_mErrors.state.B.lockout = TRUE; // 记录lockout状态错误位
                    MDL_ISM_mState                  = MDL_ISM_state_FAULT; // 有状态错误或事件错误
                } // 无错误分支
                else // 登记错误到应用层设备错误模块
                { // 清除lockout状态错误位
                    MDL_ISM_mErrors.state.B.lockout = FALSE; // 无错误的空操作
                } // 结束无错误分支
 // 函数返回
                break; // DISCHARGE状态 // 函数结束
            case MDL_ISM_state_DISCHARGE :   // DISCHARGE状态入口
                MDL_ISM_handleDischarge(); // 执行放电处理

                if(MDL_ISM_mErrors.event.R != 0u) // 获取ISM错误记录结构
                { // 函数体开始
                    MDL_ISM_mErrors.state.B.discharge = TRUE; // 返回错误记录结构(状态+事件位)
                    MDL_ISM_mState                    = MDL_ISM_state_FAULT; // 函数结束
                } // 无错误分支
                else // 无错误分支
                { // 清除discharge状态错误位
                    MDL_ISM_mErrors.state.B.discharge = FALSE; // 清除LockOut锁止故障
                } // 函数体开始
 // 清除lockout状态错误位
                break; // SHUT_DOWN状态 // 函数结束
            case MDL_ISM_state_SHUT_DOWN : // SHUT_DOWN状态入口
                MDL_ISM_handleShutDown(); // 执行关断处理

                if(MDL_ISM_mErrors.event.R != 0u) // 清除Ignition点火相关故障
                { // 函数体开始
                    MDL_ISM_mErrors.state.B.shutdown = TRUE; // 记录shutdown状态错误位
                    MDL_ISM_mState                   = MDL_ISM_state_FAULT; // 清除ignitionSequence事件错误位
                } // 函数结束
                else // 无错误分支
                { // 进入无错误分支体
                    MDL_ISM_mErrors.state.B.shutdown = FALSE; // 清除shutdown状态错误位
                } // 清除所有ISM故障
 // 函数体开始
                break; // FAULT状态
            case MDL_ISM_state_FAULT : // 清除状态错误位(全部)
                // 停止FOC // 函数结束
                FOC_stop(); // 再次确保FOC停止
                MDL_ISM_handleFault(); // 处理故障

                break; // 获取当前ISM状态
 // 函数体开始
            default : // 返回当前状态机状态
                MDL_ISM_mState = MDL_ISM_state_FAULT; // 函数结束
                break; // 结束FAULT处理
        } // 结束switch

    } // 获取点火状态
    else // 函数体开始
    { // 返回点火标志
        // Error is already set // 函数结束
    } // 参数无效: 无法执行
 // 有错误
	if ((MDL_ISM_mErrors.state.R != 0u) || (MDL_ISM_mErrors.event.R != 0u)) // 有错误则登记
	{ // 登记应用层错误 // 获取放电状态
		//登记故障 // 函数体开始
		MDL_appDevErrIn(AppErr_Mdl_ISM, ERR_FAIL); // 返回放电标志
	} // 函数结束
	else // 无错误
	{ // else分支(非空操作)
		; // 空操作
	} // 结束函数

    return; // 函数返回
} // 函数结束

/*********************************************************************************************************//**
 * @brief Function used to retrieve ISM errors.
 * @details 返回ISM错误记录结构MDL_ISM_mErrors，包含状态错误位和事件错误位。
 *************************************************************************************************************
 * @return ISM errors.
 *************************************************************************************************************
 * @author
 * @date
 *************************************************************************************************************/
MDL_ISM_err_S MDL_ISM_getErrors(void) // 获取ISM错误记录
{ // 函数体开始
    return MDL_ISM_mErrors; // 返回错误记录结构体
} // 返回错误记录

/*********************************************************************************************************//**
 * @brief 清除LockOut故障.
 * @details 清除LockOut状态错误位，允许从LOCKOUT状态恢复。
 *************************************************************************************************************
 * @return none
 *************************************************************************************************************
 * @author
 * @date
 *************************************************************************************************************/
void MDL_ISM_ClearLockOut(void) // 清除LockOut故障
{ // 函数体开始
    MDL_ISM_mErrors.state.B.lockout = FALSE; // 清除lockout状态错误位
} // 清除LockOut位

/*********************************************************************************************************//**
 * @brief 清除Ignition故障.
 * @details 清除earlyEnable(提前使能)和ignitionSequence(点火序列)事件错误位。
 *************************************************************************************************************
 * @return none
 *************************************************************************************************************
 * @author
 * @date
 *************************************************************************************************************/
void MDL_ISM_ClearIgnition(void) // 清除Ignition故障
{ // 函数体开始
    MDL_ISM_mErrors.event.B.earlyEnable = FALSE; // 清除earlyEnable事件位
	MDL_ISM_mErrors.event.B.ignitionSequence = FALSE; // 清除ignitionSequence事件位
} // 清除earlyEnable位
 // 清除ignitionSequence位
/*********************************************************************************************************//**
 * @brief Çå³ýISM¹ÊÕÏ.
 * @details 将状态错误位(R)和事件错误位(R)全部清零，ISM从FAULT回到START。
 *************************************************************************************************************
 * @return none
 *************************************************************************************************************
 * @author
 * @date
 *************************************************************************************************************/
void MDL_ISM_ClearErr(void) // 清除所有ISM故障
{ // 函数体开始
	MDL_ISM_mErrors.event.R = 0; // 清除所有事件错误位
	MDL_ISM_mErrors.state.R = 0; // 清除所有状态错误位
} // 清除事件错误
 // 清除状态错误
/*********************************************************************************************************//**
 * @brief Function used to retrieve the current ISM state.
 * @details 返回当前状态机状态(MDL_ISM_mState)。
 *************************************************************************************************************
 * @return Actual ISM state.
 *************************************************************************************************************
 * @author
 * @date
 *************************************************************************************************************/
MDL_ISM_state_E MDL_ISM_getState(void) // 获取当前ISM状态
{ // 函数体开始
    return MDL_ISM_mState; // 返回状态机状态
} // 返回ISM状态

/*********************************************************************************************************//**
 * @brief Function used to retrieve the last updated IGNITION status.
 * @details 返回当前点火状态标志(MDL_ISM_mIgnition)。
 *************************************************************************************************************
 * @return TRUE if HIGH, FALSE if LOW.
 *************************************************************************************************************
 * @author
 * @date
 *************************************************************************************************************/
boolean MDL_ISM_getIgnStatus(void) // 获取点火状态
{ // 函数体开始
    return MDL_ISM_mIgnition; // 返回点火标志
} // 返回点火标志

/*********************************************************************************************************//**
 * @brief Function used to retrieve the inverter discharge status.
 * @details 返回逆变器主动放电状态标志(MDL_ISM_mDischarge)。
 *************************************************************************************************************
 * @return TRUE if discharge command was received, FALSE otherwise.
 *************************************************************************************************************
 * @author
 * @date
 *************************************************************************************************************/
boolean MDL_ISM_getDischargeStatus(void) // 获取放电状态
{ // 函数体开始
    return MDL_ISM_mDischarge; // 返回放电标志
} // 返回放电标志

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DEFINITION                                             *
 *************************************************************************************************************/
/*********************************************************************************************************//**
 * @brief Function used to get the new command .
 * @details 根据ControlSwitch标志选择命令来源: 0=上位机调试CAN, 1=VCU整车CAN。
 *          将扭矩/速度/电流/角度/方向/模式等写入MDL_ISM_Handle.driveCmd。
 *************************************************************************************************************
 * @param  [in, out]       *param - 指向指令的指针
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/
#pragma CODE_SECTION(MDL_ISM_getCommand, ".TI.ramfunc");
static void MDL_ISM_getCommand(MDL_ISM_RxFromSwcCmd_S *param) // 解析驱动命令并更新ISM句柄
{ // 函数体开始

    static int VCUEnableZ = 0; // VCU使能上次值(上升沿检测)
    static int KEYEnableZ = 0; // VCU使能上次值
 // 钥匙使能上次值
    static int VCUEnableSafeState = 0; // VCU使能安全状态(含电压/钥匙异常)
 // VCU使能安全状态
    static int KeyErr = 0; // 钥匙异常标志
    //整车控制状态 // 钥匙异常标志
    static boolean CarInControl = FALSE; // 整车接管控制标志(static)
    sint16 torqCmdFromVcu = 0; // 整车控制标志
    sint16 spdCmdFromVcu = 0; // VCU扭矩命令
    uint8  accPositionFromVcu = 0; // VCU速度命令
    boolean MCUEnCmdFromVcu = FALSE; // VCU电机使能命令
    boolean HandBrkStsFromVcu = FALSE; // VCU手刹状态
    boolean BrkStsFromVcu = FALSE; // VCU脚刹状态
    
    boolean ActiveDischgFromVcu = FALSE; // VCU主动放电命令
 // VCU主动放电
    FOC_feedback_S *focFedBack_temp; // FOC反馈数据指针

    focFedBack_temp = FOC_getFeedbackPointer(); // 获取FOC反馈指针
 // 获取FOC反馈指针
    // torqCmdFromVcu = param->car314RxCmd_m.VCU_MotorTorReq;  
    // spdCmdFromVcu = param->car314RxCmd_m.VCU_MotorSpdReq;
    // accPositionFromVcu = param->car314RxCmd_m.VCU_AccPosition;
    // MCUEnCmdFromVcu = param->car314RxCmd_m.VCU_MCUEnCmd;
    // HandBrkStsFromVcu = param->car314RxCmd_m.VCU_HandBrkSts; 
    // BrkStsFromVcu = param->car314RxCmd_m.VCU_BrkSts; 
    // GearStsFromVcu = param->car314RxCmd_m.VCU_GearSts; 
    // ActiveDischgFromVcu = param->car314RxCmd_m.VCU_ActiveDischg; 

    // //此时上位机控制，需确保此时在开波使能和油门、刹车指令前
    // if((CarInControl == FALSE)&&(torqCmdFromVcu==0)&&(spdCmdFromVcu==0)&& \
    // (accPositionFromVcu == 0)&&(MCUEnCmdFromVcu==FALSE)&&(HandBrkStsFromVcu==1)&& \
    // (BrkStsFromVcu == 0)&&(GearStsFromVcu==MDL_CAR_MOTOR_PARK_MODE)&&(ActiveDischgFromVcu==FALSE))
    // {
    //     // 允许更新控制开关
    //     ControlSwitchFlag = param->driveCmd_m.ControlSwitch;
    // }
    // else{;}

    //上位机控制
    if(ControlSwitchFlag == FALSE) // 上位机调试CAN控制模式
// ---- 上位机控制 ----
    { // 上位机模式
        //调试
        //param->driveCmd_m.MUX_3.cmdIs = 1000;
        // 更新指令
        MDL_ISM_Handle.driveCmd = param->driveCmd_m; // 透传上位机命令到句柄
        if (driverEnableFormKL == FALSE) // 透传命令
        { // KL15禁止则关闭使能
            MDL_ISM_Handle.driveCmd.enableInverter_REQ = FALSE; // KL15禁止使能时强制关闭
        } // 上位机模式分支结束
        //调试
        //MDL_ISM_Handle.driveCmd.MUX_3.cmdIs = 1000;
//        if (param->errClrCmd_m == 1)
//        {
//            MDL_ISM_Handle.errorClearCmd = param->errClrCmd_m;
//
//            param->errClrCmd_m = 0;
//        }
    } // 上位机模式结束
    else // VCU整车CAN控制模式
// ---- VCU整车控制 ----
    { // 进入VCU模式分支体
//        #if 0
        CarInControl = TRUE; // 标记整车已接管控制
        MDL_CAR_MOTOR_MODE_E carMode = MDL_CAR_MOTOR_MODE_NO_OPERATION; // 标记整车接管

        //接收上位机清除故障指令
        MDL_ISM_Handle.errorClearCmd = param->errClrCmd_m; // 接收上位机清除故障指令
        MDL_ISM_Handle.driveCmd.cmdIs = 0; // 接收清除故障
        MDL_ISM_Handle.driveCmd.cmdTheta = 0; // 清零theta(VCU重赋值)
        MDL_ISM_Handle.driveCmd.idCmd = 0; // 清零idCmd
        MDL_ISM_Handle.driveCmd.iqCmd = 0; // 清零iqCmd
        MDL_ISM_Handle.driveCmd.cmdTorque = 0; // 清零扭矩(VCU重赋值)
        MDL_ISM_Handle.driveCmd.cmdSpeed = 0; // 清零扭矩(VCU重赋值)
 // 清零速度
        ERR_E tempErrLocal = 0; // 局部错误变量

        float lowVdcVolt = MDL_TEMP_getTemp(MDL_TEMP_sensor_P_KL30,&tempErrLocal); // 读取KL30低压电源电压(低电压保护)
 // 读KL30电压(低压保护)

        static int lowVdcVoltFlag = 0; // 低电压滞回比较标志(static)
 // 低电压滞回标志
        if(lowVdcVolt < 9) // 电压<9V: 低电压置位
            lowVdcVoltFlag = 1; // 电压<9V: 低电压
        else if(lowVdcVolt > 10.5) // 电压>10.5V: 电压恢复(滞回)
            lowVdcVoltFlag = 0; // 电压>10.5: 恢复

        //增加状态判断，解决钥匙重复开关时，VCU发送使能先于状态机跳转
        if ((tNmRxVcuDrvMcu1_0xCFF08EF.msgUpd == TRUE)&&(tNmRxVcuDrvMcu1_0xCFF08EF.msgMiss == FALSE) // 状态判断: 防钥匙重复开关VCU先于状态机
                && (MDL_ISM_mState != MDL_ISM_state_START)&& (MDL_ISM_mState != MDL_ISM_state_WAIT)) // VCU有效且过START/WAIT
        { // VCU消息有效且状态机已过START/WAIT

            if(fabsf(focFedBack_temp->speedToVCURpm) > 50.0f) // 转速>50rpm: 检查异常条件
            { // 转速>50: 检查异常
                if((KL15IoSignal == FALSE) &&(KEYEnableZ == TRUE)) // KL15低但之前钥匙曾使能: 异常
                { // KL15低但曾使能: 异常
                    KeyErr = TRUE; // 标记钥匙异常
                } // 标记钥匙异常

                if((tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_Enable == TRUE) &&(VCUEnableZ == FALSE)) // VCU使能上升沿且高转速: 安全状态置0
                { // VCU上升沿+高转速: 安全置0
                    VCUEnableSafeState = 0; // 高转速+VCU使能上升沿: 安全置0
                } // 结束异常检查
            } // 低速或无异常
            else // 低速或无异常条件
            { // 钥匙异常或低压: 安全置0
                if((KeyErr == TRUE) || (lowVdcVoltFlag)) // 有钥匙异常或低压: 安全状态置0
                { // 低速或无异常: 正常
                    VCUEnableSafeState = 0; // 无异常
                } // 进入钥匙异常分支体
                else // VCU使能安全置0
                { // 正常赋值VCU使能
                    VCUEnableSafeState = tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_Enable; // 正常: 直接使用VCU使能命令
                } // 安全状态赋值使能
            } // 结束安全状态判断

            VCUEnableZ = tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_Enable; // 保存VCU使能本次值(上升沿检测)
            KEYEnableZ = KL15IoSignal; // 保存VCU使能上次
 // 保存钥匙使能上次
            MDL_ISM_Handle.driveCmd.enableInverter_REQ = VCUEnableSafeState;//tNmRxVcuDrvMcu1_1_0xCFF08EF.VCU_DriveMCU1_Enable;
 // 赋值使能请求
 // 赋值放电请求
 // 赋值方向
            if (driverEnableFormKL == FALSE) // 赋值校准请求
            { // 赋值驱动模式
                MDL_ISM_Handle.driveCmd.enableInverter_REQ = FALSE; // 固定VCU控制
            } // 赋值弱磁模式

            //整车模式判断
            carMode = (MDL_CAR_MOTOR_MODE_E)tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_ReqMode; // 获取整车模式

            // 根据整车相关指令对ISM指令进行改写
            switch(carMode) // 脚刹
            { // 手刹
                case MDL_CAR_MOTOR_MODE_NO_OPERATION: // 油门踏板
                    MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX = FOC_driveMode_DISABLED; // VCU使能命令
//                    MDL_ISM_Handle.driveCmd.dischargeInverter_REQ = FALSE; // 主动放电命令
                    break; // 行车扭矩模式
                case MDL_CAR_MOTOR_MODE_TORQUE_MODE: // 行车扭矩模式入口
                    MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX = FOC_driveMode_TORQUE; // VCU扭矩请求
                    MDL_ISM_Handle.driveCmd.cmdTorque = CAR_FORWARD * (tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_ReqTorq*TORQUE_PRECISION);      //TORQUE_PRECISION // VCU速度请求
//                    MDL_ISM_Handle.driveCmd.dischargeInverter_REQ = FALSE; // 档位状态
                    break; // 行车速度模式
                case MDL_CAR_MOTOR_MODE_SPEED_MODE: // 行车速度模式入口
                    MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX = FOC_driveMode_SPEED; // 速度模式设置
                    MDL_ISM_Handle.driveCmd.cmdSpeed = CAR_FORWARD * tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_ReqSpd; // 速度命令=前进系数*VCU请求速度
//                    MDL_ISM_Handle.driveCmd.dischargeInverter_REQ = FALSE;
                    break; // 主动放电模式
                case MDL_CAR_MOTOR_MODE_ACTIVE_DISCHARGE: // 主动放电模式入口
//                    MDL_ISM_Handle.driveCmd.dischargeInverter_REQ = TRUE;
                        MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX = FOC_driveMode_DISABLED; // 强制关断驱动模式
                    break; // 结束放电模式
                default: // 默认模式: 关断驱动
                    MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX = FOC_driveMode_DISABLED; // 默认模式: 关断驱动
                    break; // 结束switch
            } // 结束switch分发

            if(MDL_ISM_Handle.driveCmd.enableInverter_REQ == FALSE) // 使能未激活
            { // 使能未激活则清零
                MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX = FOC_driveMode_DISABLED; // 驱动模式强制关断
                MDL_ISM_Handle.driveCmd.cmdTorque = 0; // 扭矩清零
                MDL_ISM_Handle.driveCmd.cmdSpeed = 0; // 速度清零
//                MDL_ISM_Handle.driveCmd.dischargeInverter_REQ = FALSE;
            } // 结束清零

            ctrlIn.gear = tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_GearSignal; // 档位信号赋值
            ctrlIn.handBrakeSignal = tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_HParkHold; // 手刹信号赋值
            ctrlIn.footBreakSignal = tNmRxVcuDrvMcu1_0xCFF08EF.VCU_DriveMCU_BrakeSignal; // 脚刹信号赋值
            ctrlIn.speedCmdFromVCU = MDL_ISM_Handle.driveCmd.cmdSpeed; // VCU速度命令赋值到叉车控制输入

        } // VCU消息无效或丢失
        else // VCU消息无效或丢失
        { // 进入else体
            MDL_ISM_Handle.driveCmd.enableInverter_REQ = FALSE; // 强制关闭使能
            MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX = FOC_driveMode_DISABLED; // 驱动模式关断
            MDL_ISM_Handle.driveCmd.cmdTorque = 0; // 扭矩清零
            MDL_ISM_Handle.driveCmd.cmdSpeed = 0; // 速度清零
            MDL_ISM_Handle.driveCmd.dischargeInverter_REQ = FALSE; // 放电请求清零
        } // 结束消息无效处理

        MDL_ISM_Handle.driveCmd.ControlSwitch = TRUE; // 固定为VCU整车控制
        MDL_ISM_Handle.driveCmd.AngleAlign = FALSE; // 角度校准清零(VCU模式不使用)
    } // VCU模式结束
} // 函数结束

/*********************************************************************************************************//**
 * @brief Function used to check if the new BFI command will cause lockout.
 * @details 仅在扭矩模式下检测: 若电机运行中方向指令突变，触发Lockout。
 *          注意: 当前实现末尾 lockout=FALSE 强制禁用了此功能。
 *************************************************************************************************************
 * @param  [in, out]    *handle - pointer to ISM's handle structure
 * @return               TRUE if lockout will happen, FALSE otherwise.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/
static boolean MDL_ISM_checkLockout(void) // 检测锁止(Lockout)条件
{ // 函数体开始
    boolean lockout = FALSE; // 锁止标志初始FALSE
 // 锁止初始FALSE
#if defined LockoutFunction
    //只有在扭矩模式，才检测锁扭
    if(MDL_ISM_Handle.driveCmd.MUX_0.PCU_LTS_cmdDriveMode_MUX == FOC_driveMode_TORQUE) // 仅扭矩模式检测
    { // 仅在扭矩模式下检测
        // If the motor is running and there is a request for sudden change of direction
        if((MDL_ISM_mState == MDL_ISM_state_RUN) && // 运行中+方向突变
           (MDL_ISM_Handle.direction != MDL_ISM_Handle.driveCmd.MUX_1.PCU_LTS_cmdDirectionReference)) // 运行中且方向指令突然变化
        { // 触发锁止
            lockout = TRUE;  // If the torque command is negative check for the lockout
        } // 负扭矩: 查转速方向
        else if((float32)MDL_ISM_Handle.driveCmd.MUX_1.PCU_LTS_cmdTorque < 0.0f) // 扭矩命令为负: 检查转速方向
        { // 获取转速
            speed = FOC_getSpeed(); // 正向指令+负转速->锁止
            if((MDL_ISM_Handle.direction == (uint8_t) FOC_driveDir_FORWARD) && (speed < 0.0f)) // 获取当前电机转速
            { // 正向指令+实际反转: 锁止
                lockout = TRUE; // 锁止触发
            } // 反向指令+正转速->锁止
            else if((MDL_ISM_Handle.direction == (uint8_t) FOC_driveDir_REVERSE) && (speed > 0.0f)) // 反向指令+实际正转: 锁止
            { // 反向+正转速锁止分支
                lockout = TRUE; // 锁止触发
            } // 结束分支
            else // 无锁止
            { // 进入空操作分支
				; // 空操作占位
            } // 无锁止(空操作)
       } // 更新方向参考
       else // 扭矩命令为正(或无异常)
       { // 非负扭矩分支
			; // 空操作占位
       } // 强制禁用(调试)
    } // 结束扭矩模式检查
    else // 非扭矩模式: 不检测锁止
    { // 非扭矩模式: 不检测
        lockout = FALSE; // 非扭矩模式: 不检测锁止
    } // 结束函数

    // Update the last commanded direction
	MDL_ISM_Handle.direction = MDL_ISM_Handle.driveCmd.MUX_0.PCU_LTS_cmdDirectionReference; // 更新上次方向参考

#endif

    lockout = FALSE; // 强制禁用锁止(调试/安全开关)

    return lockout; // 返回锁止结果
} // 函数结束

/*********************************************************************************************************//**
 * @brief Function used to handle ISM's START state.
 * @details 检查系统无故障且点火信号有效后，将状态从START转入WAIT。
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/
#pragma CODE_SECTION(MDL_ISM_handleStart, ".TI.ramfunc");
static void MDL_ISM_handleStart(void) // 处理START启动状态
{ // 函数体开始
    // Check the SYSTEM FAULT
    if(MDL_ISM_mSysFault == FALSE) // 无系统故障
    { // 点火有效分支体
        // Check ignition status to determine the next state
        if(MDL_ISM_mIgnition != FALSE) // 无系统故障
        { // 点火信号有效
            MDL_ISM_mState = MDL_ISM_state_WAIT; // 进入WAIT等待状态
        } // 点火有效->WAIT
        else // 点火未就绪: 等待
        { // 点火未就绪分支
            // Just wait for the ignition status change
        } // 结束等待
    } // 系统故障
    else // 系统故障
    { // 进入故障分支
        MDL_ISM_mErrors.event.B.sysFaultActive = TRUE; // 触发sysFaultActive事件错误
    } // 结束函数
} // 函数结束

/*********************************************************************************************************//**
 * @brief Function used to handle ISM's WAIT state.
 * @details 等待电流零漂校准(FOC_calibration_check)和电容预充电(MDL_CAPS_MON)完成。
 *          满足全部条件后转入READY; 若提前收到使能指令则触发earlyEnable错误。
 *************************************************************************************************************
 * @param  [in, out]       *handle - pointer to ISM's handle structure
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/
#pragma CODE_SECTION(MDL_ISM_handleWait, ".TI.ramfunc");
static void MDL_ISM_handleWait(void) // 处理WAIT等待状态
{ // 函数体开始
    boolean curr_calib_result;   // 电流校准结果
    ERR_E  err_local; // 局部错误变量
    static boolean start_flag = FALSE;   // 启动标志(static)
    static boolean start_finished_flag = FALSE; // 电流校准结果
    static MDL_CAPS_MON_chargeStatus_E charge_finish_flag = MDL_CAPS_MON_chargeStatus_monitoring; // 电容充电状态，初始为监控中
    // 检测电流标定完成标志位
    curr_calib_result  = FOC_calibration_check(FOC_calibrate_CURRENTS); // 检查电流零漂校准是否完成
    // 上高压检测
    charge_finish_flag = MDL_CAPS_MON_monitorCapacitorsCharge(&err_local); // 检查电容预充电是否完成
    // 调试 // 检查零漂校准
    charge_finish_flag = MDL_CAPS_MON_chargeStatus_success; // 调试: 强制充电成功(跳过等待)
    // 调试 // 检查电容充电
	curr_calib_result = TRUE; // 调试: 强制校准通过(跳过等待)
    //调试 // 调试: 强制充电成功
    //MDL_ISM_mIgnition = TRUE;
	MDL_ISM_Handle.currCalib_result = curr_calib_result ; // 调试: 强制校准

    // 检测系统故障 // 保存校准结果
    if(MDL_ISM_mSysFault == FALSE) // 无系统故障
    { // 无故障分支体
        // 检测点火标志位 // 无故障
        if(MDL_ISM_mIgnition != FALSE) // 点火信号有效
        { // 点火有效分支体
            if(MDL_ISM_Handle.driveCmd.enableInverter_REQ == FALSE) // 点火有效
            { // 未收到使能请求(正常流程)
                // 零飘计算成功 // 未使能
                if(curr_calib_result == TRUE) // 电流校准通过
                { // 校准通过分支体
                    // 电压检测
                    if(charge_finish_flag == MDL_CAPS_MON_chargeStatus_success) // 电容充电完成
                    { // 校准通过
                    	MDL_ISM_mState = MDL_ISM_state_READY; // 全部条件满足: 进入READY就绪
                    } // 充电成功分支
                    else // 充电完成
                    { // 充电未完成分支(空操作)
                    	; // 全部满足->READY
                    } // 充电未完成分支

                } // 校准未完成分支: 继续等待
                else // 校准未通过
                { // 进入else体
                     //Just wait for the calibration to finish
                } // 继续等待
                // This should not happen - it will be treated as an ISM error event
            } // 提前收到使能请求(异常)
            else // 提前使能: 异常
            { // 进入earlyEnable错误处理
                MDL_ISM_mErrors.event.B.earlyEnable = TRUE; // 触发earlyEnable事件错误
                early = 1; // 调试标志置1
            } // 结束错误处理
        } // 等待点火信号
        else // 提前使能: 触发错误
        { // 调试标志
            // Wait for the IGNITION
        } // 点火未就绪: 继续等待
    } // 结束使能检查分支
    else // 系统故障分支
    { // 进入故障体
        MDL_ISM_mErrors.event.B.sysFaultActive = TRUE; // 触发sysFaultActive事件错误
    } // 结束故障处理
} // 函数结束

/*********************************************************************************************************//**
 * @brief Function used to handle ISM's READY state.
 * @details 就绪状态下的指令响应:
 *          放电指令 -> DISCHARGE状态
 *          使能指令且无Lockout -> RUN状态
 *          使能指令但有Lockout -> LOCKOUT状态
 *************************************************************************************************************
 * @param  [in, out]       *handle - pointer to ISM's handle structure
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/
#pragma CODE_SECTION(MDL_ISM_handleReady, ".TI.ramfunc");
static void MDL_ISM_handleReady(void) // 处理READY就绪状态
{ // 函数体开始
    boolean lockout; // 锁止检测结果变量

    // 系统故障
    if(MDL_ISM_mSysFault == FALSE) // 无系统故障
    { // 锁止结果
        // 检测点火状态
        if(MDL_ISM_mIgnition != FALSE) // 无故障
        { // 点火信号有效
            // 检测泄放状态
            if(MDL_ISM_Handle.driveCmd.dischargeInverter_REQ != FALSE) // 点火有效
            { // 收到放电请求
                MDL_ISM_mState = MDL_ISM_state_DISCHARGE; // 进入DISCHARGE放电状态
            } // 放电->DISCHARGE
            else if (MDL_ISM_Handle.driveCmd.enableInverter_REQ != FALSE) // 收到使能请求
            { // 进入使能请求处理
                lockout = MDL_ISM_checkLockout(); // 检测是否锁止
 // 使能请求
                if(lockout == FALSE) // 无锁止则进入RUN运行
                { // 检测锁止
                    MDL_ISM_mState = MDL_ISM_state_RUN; // 进入RUN运行状态
                } // 无锁止->RUN
                else // 有锁止
                { // 有锁止分支
                    MDL_ISM_mState = MDL_ISM_state_LOCKOUT; // 进入LOCKOUT锁止状态
                } // 有锁止->LOCKOUT
            } // 结束锁止检查
            else // 无使能请求(空操作)
            { // 无使能请求
				; // 空操作(占位)
            } // 空操作占位
        } // 等待点火信号
        else // 点火无效
        { // 点火无效体
			; // 空操作占位
        } // 空操作
    } // 结束就绪处理
    else // 系统故障
    { // 系统故障体
        MDL_ISM_mErrors.event.B.sysFaultActive = TRUE; // 触发系统故障事件
    } // 结束函数
} // 函数结束符

/*********************************************************************************************************//**
 * @brief Function used to handle ISM's SETUP state.
 * @details 预留状态，当前未实现具体逻辑。用于处理离线请求(XCP/BootLoader/角度校准等)。
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/
#pragma CODE_SECTION(MDL_ISM_handleSetup, ".TI.ramfunc");
static void MDL_ISM_handleSetup(void) // 处理SETUP设置状态(预留)
{ // 函数体开始
    // Check the SYSTEM FAULT
    if(MDL_ISM_mSysFault == FALSE) // 无系统故障: 预留实现
    { // 预留实现体
        /* Implement support for this! */
    } // 空实现(待扩展)
    else // 系统故障
    { // 系统故障体
        MDL_ISM_mErrors.event.B.sysFaultActive = TRUE; // 触发系统故障事件
    } // 结束函数
} // 函数结束符

/*********************************************************************************************************//**
 * @brief Function used to handle ISM's RUN state.
 * @details ISM最核心的状态处理函数，置于TI RAM执行。主要功能:
 *          1.根据驱动模式(扭矩/速度/电流/老化)生成FOC指令
 *          2.斜坡函数(Ramp)平滑过渡各控制量
 *          3.速度环PI控制在RUN状态内闭环
 *          4.Id/Iq查表(MTPA/弱磁)  5.异常时进入LOCKOUT或READY
 *          6.状态切换或错误时清除所有指令
 *************************************************************************************************************
 * @param  [in, out]       *handle - pointer to ISM's handle structure
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/
#pragma CODE_SECTION(MDL_ISM_handleRun, ".TI.ramfunc");
sint16 spdDirection = -1; // 转速方向: 1=正转 -1=反转
sint16 SpdNegFlag = 0; // 转速方向: 1=正 -1=反
int piFlag[2] = {0,0}; // 转速负标志
float32 spdCmd = 0; // 速度指令
 // 速度指令
float SpeedStep10ms = 0.0f; // 10ms速度步长
static void MDL_ISM_handleRun(void) // 处理RUN运行状态(核心函数)
{ // 函数体开始
    boolean         lockout; // 锁止检测结果
    FOC_driveCmd_S  driveCmd = { 0 }; // 锁止结果
 // FOC命令(最终输出)
	sint32 SinTheta = 0;		// sin值
	sint32 CosTheta = 0;		// cos值 // sin(theta)
	//sint32 theta    = 0;		// 接收theta临时变量 // cos(theta)

	//加入寻表table
	sint16 table_index = 0; // 查表索引(0~4095对应0~360度)
 // 查表索引(0-4095)
    //速度斜坡
	sint32 speed_stepIn = 0; // 速度斜坡输入初始0
	static sint32 speed_stepOut = 0; // 速度斜坡输入
	float32 	speedOut = 0.0f; // 速度斜坡输出(static)
	static float32 rpm_pi_A = 0.200f; // PI输出
    static float32 rpm_pi_B = 0.0015f; // 速度Kp
 // 速度Ki
    //扭矩斜坡
    sint16 torque_stepIn = 0; // 扭矩斜坡输入初始0
    static sint16 torque_stepOut = 0; // 扭矩斜坡输入
 // 扭矩斜坡输出(static)
    //电流斜坡
    static sint16 Is_stepIn = 0; // 电流斜坡输入(static保持)
    static sint16 Is_stepOut = 0; // Is斜坡输入
 // Is斜坡输出(static)
    //角度斜坡
    sint16 theta_stepIn = 0; // 角度斜坡输入初始0
    static sint16 theta_stepOut= 0; // 角度斜坡输入
 // 角度斜坡输出(static)
    //Id和Iq斜坡
    sint16 id_stepIn = 0; // Id斜坡输入初始0
    static sint16 id_stepOut = 0; // Id斜坡输入
 // Id斜坡输出(static)
    sint16 iq_stepIn = 0; // Iq斜坡输入初始0
    static sint16 iq_stepOut = 0; // Iq斜坡输入
 // Iq斜坡输出(static)
    //在状态机中进行转速控制
    static uint16 spd_cnt = 0; // 速度环分频计数(static)
    // 按实际调试给反馈转速 // 速度环分频计数
    float32 speedFbk = FOC_mFeedback.speedToVCURpm; // 获取当前反馈转速
    static float32 trqout = 0.0f; // 反馈转速
    //扭矩斜坡 // PI扭矩输出
    static sint16 trq_InSpdLoop = 0; // 速度环扭矩斜坡输入(static)
    static sint16 trq_stepOutSpdLoop = 0; // 速度环扭矩输入
    static boolean enterAngleEstimateFlag = FALSE; // 速度环扭矩输出(static)
 // 角度估算标志
    static float VCUSpdCmd = 0; // VCU速度指令浮点值(static)
    static float VCUSpdCmdZ20ms = 0; // VCU速度20ms滤波值(static)
    static int VCUSpdCmdZ20msCnt = 0; // 滤波计数器(static)
    static int VCUSpdCmdDownFlag = 0; // VCU速度下降标志(static)

    // 检查系统故障
    if(MDL_ISM_mSysFault == FALSE) // 检查系统故障
    { // 无故障
        // 检查点火状态
        if(MDL_ISM_mIgnition != FALSE) // 检查点火状态
        { // 点火有效
            // 检查使能信号
            if(MDL_ISM_Handle.driveCmd.enableInverter_REQ != FALSE) // 检查使能信号
            { // 使能有效
                lockout = MDL_ISM_checkLockout(); // 执行锁止检测
 // 检测锁止
                if(lockout == FALSE) // 无锁止: 开始FOC控制
                { // 无锁止: 执行控制
                    //控制管子开关，只要使能就开管，不受模式控制
                    driveCmd.enable  = TRUE; // 只要使能就开管(PWM输出)
 // 只要使能就开管
                    //模式保护，转矩模式和转速模式禁止切换到标定模式，反之亦然
                    if((FOC_mFeedback.mode == FOC_driveMode_TORQUE)||(FOC_mFeedback.mode == FOC_driveMode_SPEED)) // 模式保护: 当前为扭矩或速度模式
                    { // 模式保护: 扭矩/速度禁止切标定
                        if((MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX == FOC_driveMode_CURRENT)||(MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX == FOC_driveMode_AGING)) // 请求切换到标定或老化模式
                        { // 当前扭矩/速度模式
                            //维持原来模式
                            driveCmd.mode = FOC_mFeedback.mode; // 请求标定/老化: 拒绝 // 切换拒绝: 维持原模式
                        } // 拒绝切换: 维持原模式 // 维持原模式
                        else // 维持原模式
                        { // 允许切换分支
                            driveCmd.mode = MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX; // 允许切换: 使用请求的模式
                        } // 允许切换
                    } // 其他: 允许
                    else if((FOC_mFeedback.mode == FOC_driveMode_CURRENT)) // 当前为电流标定模式
                    { // 进入标定模式处理
                        if((MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX == FOC_driveMode_TORQUE)|| // 请求切换到扭矩/速度/老化
                                (MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX == FOC_driveMode_SPEED) || // 当前标定模式
                                (MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX == FOC_driveMode_AGING)) // 拒绝切换: 维持原模式
                        { // 请求扭矩/速度/老化: 拒绝 // 切换拒绝: 维持
                            //维持原来模式 // 维持标定模式 // 切换拒绝结束
                            driveCmd.mode = FOC_mFeedback.mode; // 维持标定模式
                        } // 切换拒绝结束
                        else // 维持原
                        { // 允许切换分支
                            driveCmd.mode = MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX; // 切换到请求模式
                        } // 允许切换
                    } // 结束标定检查
                    else if((FOC_mFeedback.mode == FOC_driveMode_AGING)) // 当前为老化模式
                    { // 进入老化模式处理
                        if((MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX == FOC_driveMode_TORQUE)|| // 请求切换到扭矩/速度/标定
                                (MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX == FOC_driveMode_SPEED) || // 当前老化模式
                                (MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX == FOC_driveMode_CURRENT)) // 维持老化模式
                        { // 拒绝切换: 维持原模式
                            //维持原来模式
                            driveCmd.mode = FOC_mFeedback.mode; // 维持老化模式 // 切换拒绝: 维持
                        } // 维持老化
                        else // 切换拒绝
                        { // 允许切换
                            driveCmd.mode = MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX; // 切换到请求模式
                        } // 允许切换
                    } // 结束老化检查
                    else // 其他模式
                    { // 其他/默认模式
                        //如果当前模式为disable模式，可以切换到所有模式
                        driveCmd.mode = MDL_ISM_Handle.driveCmd.cmdDriveMode_MUX; // 模式分发 // 结束模式保护
                    } // 默认模式: 无操作
 // 扭矩模式 // 结束模式保护检查
                    /* ---------------------------- *
                     *  根据模式，选择命令值进行赋值* // 方向参考
                     * -----------------------------*/ // 扭矩斜坡输入
                    /*-----根据VCU限制扭矩---*/ // 扭矩斜坡平滑
//                    MDL_ISM_torque_upLimit = tNmRxVcuDrvMcu3_0xCFF28EF.VCU_DriveMCU_MaxTorqLimit*10;
//                    if (MDL_ISM_torque_upLimit >= CFG_MOTOR_T_MAX * TORQUE_PRECISION) // 扭矩=斜坡输出(转Nm)
//                    { // Id=0(标准控制)
//                        MDL_ISM_torque_upLimit = CFG_MOTOR_T_MAX * TORQUE_PRECISION; // Iq=0(扭矩模式不用)
//                    }
// // 速度模式: PI闭环
//                    if (MDL_ISM_torque_upLimit <= 0)
//                    {
//                        MDL_ISM_torque_upLimit = 0;
//                    }
//
//                    MDL_ISM_torque_underLimit = tNmRxVcuDrvMcu3_0xCFF28EF.VCU_DriveMCU_MinTorqLimit*10;
//                    if (MDL_ISM_torque_underLimit <= (-(CFG_MOTOR_T_MAX * TORQUE_PRECISION)))
//                    {
//                        MDL_ISM_torque_underLimit = -(CFG_MOTOR_T_MAX * TORQUE_PRECISION); // 方向参考
//                    }
//
//                    if (MDL_ISM_torque_underLimit >= 0) // VCU转速指令
//                    {
//                        MDL_ISM_torque_underLimit = 0;
//                    }
 // 20ms滤波: 防突变
                    if(driveCmd.mode == FOC_driveMode_DISABLED) // 滤波公式: Yn=Yn-1+(Xn-Yn-1)/K
                    { // 速度模式准备: 清零相关变量
                        // 传到FOC的指令 // 扭矩模式: 直接扭矩控制
                        driveCmd.torque    = 0.0f; // 扭矩清零(速度模式不使用)
                        driveCmd.speed     = 0.0f; // 速度正变负
                        driveCmd.iq        = 0.0f;   // Iq清零(速度模式不使用)
                        driveCmd.id        = 0.0f;   // 方向反转
                        Is_stepOut 		   = 0; // 电流斜坡清零
                        theta_stepOut      = 0; // 角度斜坡清零
                        torque_stepOut     = 0; // 扭矩斜坡清零

                        //在状态机中进行转速控制
                        spd_cnt = 0; // 指令有效性检查
                        trqout = 0.0f; // PI输出清零
                        trq_InSpdLoop = 0; // VCU消息有效
                        trq_stepOutSpdLoop = 0; // 速度环扭矩斜坡清零
                        speed_stepOut = 0; // 速度斜坡清零
                        //初始化转速PI实体
						PI_ctrlReset(&motorRPM_pi); // 初始化转速PI实体

                    } // 结束速度模式准备
                    /*-------扭矩模式--------*/
                    else if(driveCmd.mode == FOC_driveMode_TORQUE) // 扭矩模式分支
                    { // 方向判断
                        torque_stepIn = MDL_ISM_Handle.driveCmd.cmdTorque; // 扭矩斜坡输入=命令扭矩
						//调试输出全局变量 // 指令为正: 前进
                        torquecmd =(sint16) ((float32)torque_stepIn * CMD_TORQUE_FACTR_DIV);//1NM
 // 方向正转
                        driveCmd.torqueDirectCmd = torque_stepIn;//0.1NM // 清反向标志

                        #if MDL_ANTI_SLIDE_SLOPE_ENABLE == TRUE // 防滑坡处理后赋值
                        // 防溜坡控制
                        torque_stepIn = (sint16)MDL_ANTI_Slide_Slope_Handle(); // 防滑坡处理: 扭矩命令经防滑坡模块限制
                        #endif
 // 指令为负: 后退 // 正向(>5rpm)
                        if (FOC_mFeedback.speedToVCURpm > 5) // 转速>5rpm: 正向
                        { // 方向反转
                            MDL_ISM_Handle.driveCmd.cmdDirectionReference = 0; // 反向标志置1 // 反向(<-5rpm)
                        } // 防滑坡参数切换
                        if (FOC_mFeedback.speedToVCURpm < -5) // 转速<-5rpm: 反向
                        { // 正向处理
                            MDL_ISM_Handle.driveCmd.cmdDirectionReference = 1; // 方向=正转(1)
                        } // 指令为0: 按反馈 // 扭矩限幅上限
 // 扭矩斜坡限幅到上限
                        driveCmd.direction = MDL_ISM_Handle.driveCmd.cmdDirectionReference; // 扭矩限幅下限
 // 限幅到下限
                        //when zero torque,give a offset toruqe but still have 0 torque which is very short  // 反馈正转->正转
                        #if MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_ENABLE == TRUE
                        // 电动发电直接切换，整车驱动模式下，设置零扭矩 // 反馈反转->反转 // 扭矩斜坡: 平滑过渡
                        if((torque_stepIn < MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD) && (torque_stepIn >= 0)) // 零扭矩区间: 正向阈值检查
                        { // 最终扭矩=斜坡输出(转浮点Nm)
                            torque_stepIn = MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD; // Id=0(标准控制)
                        } // Iq=0(扭矩模式不使用)
                        else if((torque_stepIn > -MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD) && (torque_stepIn < 0)) // 零扭矩区间: 负向阈值检查
                        { // 速度模式分支
                            torque_stepIn = -MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD; // 扭矩限幅结束
                        } // 消息无效: 保持上次 // 方向参考设置
                        else // 非零扭矩
                        { // 进入代码块
                            ; // VCU转速指令赋值
                        } // 结束处理
                       #endif // 速度限幅

                       //variable torque step to reduce electric noise // 20ms滤波防突变
                       #if MDL_ISM_VARIABLE_STEP_ENABLE == TRUE // 取绝对值 // 滤波公式: Yn=Yn-1+(Xn-Yn-1)/K
                        float32 torque_limit; // 扭矩限制值(浮点)
                        sint32 torque_limit_pos = CFG_MOTOR_T_MAX*10; // 限到上限
                        sint32 torque_limit_neg = -CFG_MOTOR_T_MAX*10; // 负扭矩限制(0.1Nm精度)
                        uint16 torque_step = 1; // 速度从正变负(反转检测)
                        uint16 torque_step_num = 100;  // 扭矩分段数
                        float32 torque_step_index_factor; // 限到下限 // 方向置为反转
                        uint32 torque_step_final = 1; // 最终步长
                        uint16 torqueInAbs = 0; // 复位滤波计数器

                        torque_limit = Get_MtrTrq_Lmt(); // 方向保持不变
                        torque_limit_pos = torque_limit *10; // 正扭矩限幅转0.1Nm
                        torque_limit_neg = -torque_limit *10; // 最终速度命令 // 速度指令有效性检查
                        torque_step = torque_limit_pos/torque_step_num; // 每段步长
                        torqueInAbs = torque_stepIn > 0 ? torque_stepIn : -torque_stepIn; // VCU+速度为0: 直接扭矩控制 // VCU消息有效
                        if(torqueInAbs < torque_limit) // 扭矩在限制范围内
                        { // VCU消息有效
                            torque_step_index_factor = (torque_limit - torqueInAbs)/torque_limit;               //0~50 // 消息有效且不在下降状态
                        } // 转速方向判断
                        else // 反馈速度绝对值 // 转速方向判断
                        { // 范围内处理
                            torque_step_index_factor = 0.0f; // 速度环计数
                        } // 指令为正: 前进
 // 5ms执行一次PI // 指令为正: 前进方向
                        torque_step_final = torque_step * torque_step_index_factor; // 步长*索引因子
                        if(torque_step_final < 1.0f) // 5ms到 // 方向参考=正转
                        { // 清零反向标志
                            torque_step_final = 1.0f;                                                           //²½³¤×îÐ¡Îª0.1nm // 速度误差
                        } // 结束限制处理
                        else if(torque_step_final > torque_step) // 变PI参数控制
                        { // 超限处理
                            torque_step_final = torque_step; // 指令为负: 后退
                        } // 指令为负: 后退方向
                        else{;} // 超限(空操作)
 // 方向参考=反转
                        torque_stepOut = MDL_ISM_ramp(torque_stepIn, torque_stepOut, torque_step_final,-CFG_MOTOR_T_MAX*10, CFG_MOTOR_T_MAX*10); // 反向标志置1

                       #else 
                        //斜坡+限幅    坡度300N.m/s    限幅200N.M*10
                        torque_stepOut = MDL_ISM_ramp(torque_stepIn, torque_stepOut, MDL_ISM_torqueStep, MDL_ISM_torque_underLimit, MDL_ISM_torque_upLimit); // 低速PI参数 // 指令为0
                       #endif // 指令为0: 根据反馈转速决定

                        // 分辨率0.1
                        driveCmd.torque = (float32)torque_stepOut * CMD_TORQUE_FACTR_DIV; // 反馈正转->方向正转
 // 高速PI参数 // 反馈正转->方向正转
                        //电流查表
                        driveCmd.id = ((float32)Get_IdOut()) * 0.1;  //表格电流数据精度为0.1 // 反馈反转->方向反转
                        driveCmd.iq = ((float32)Get_IqOut()) * 0.1; // Id/Iq查表赋值
                    } // 结束速度模式
                     /*-------转速模式-------*/
                    else if(driveCmd.mode == FOC_driveMode_SPEED) // 过渡段: 线性插值
                    { // 速度模式方向处理
                        //根据实际转速确定电机扭矩查表电动、馈电正负
                        if (FOC_mFeedback.speedToVCURpm > 5) // 正向(>5rpm)
                        { // 消息无效或下降状态: 保持上次指令
                            SpdNegFlag = 0; // 更新PI参数
                            MDL_ISM_Handle.driveCmd.cmdDirectionReference = 0; // 方向=反转(0)
                        } // 结束代码块
                        else if (FOC_mFeedback.speedToVCURpm < -5) // 反向(<-5rpm)
                        { // 速度指令限幅
                            SpdNegFlag = 1; // 执行PI计算
                            MDL_ISM_Handle.driveCmd.cmdDirectionReference = 1; // 方向=正转(1)
                        } // 取绝对值比较
                        driveCmd.direction = MDL_ISM_Handle.driveCmd.cmdDirectionReference; // 设置最终方向
 // 限制到上限
                        
                        ctrlIn.speedFb = speedFbk; // 反馈速度赋值
 // 符号处理: 反向取反
                        ctrlIn.SpdNegFlag = SpdNegFlag; // 限制到下限


                        float32 spdFbkAbs = speedFbk; // 反馈速度绝对值
                        if (spdFbkAbs < 0) // 负值取反
                            spdFbkAbs = -spdFbkAbs; // 转速绝对值(负值取反)
 // 最终速度命令赋值
                        float32 KpLowSpd = ptMotPara->kpLoSpd;   //0.14
                        float32 KiLowSpd = ptMotPara->KiLoSpd; // VCU控制且速度为0时直接扭矩控制

                        float32 KpKiLowSpdTh = ptMotPara->kpKiLoSpdTh; // 低速段PI阈值
                        float32 KpKiHiSpdTh = ptMotPara->kpKiHiSpdTh; // 高速段PI阈值

                        float32 KpHiSpd = ptMotPara->kpHiSpd;    //0.08 // 反馈速度绝对值
                        float32 KiHiSpd = ptMotPara->kiHiSpd; // 高速Ki
 // 速度环周期计数

                        if (spdFbkAbs < KpKiLowSpdTh) // 每5ms执行一次速度PI
                        { // 低速段
                            rpm_pi_A = KpLowSpd; // 5ms计数到: 执行PI
                            rpm_pi_B = KiLowSpd;//0.0003 // 更新扭矩指令
                        } // 速度误差=目标-反馈
                        else if (spdFbkAbs > KpKiHiSpdTh) // 高速段
                        { // 变PI参数控制
                            rpm_pi_A = KpHiSpd; // Id/Iq查表(MTPA/弱磁)
                            rpm_pi_B = KiHiSpd;//0.0002
                        } // 结束分段
                        else // 过渡段
                        { // 进入代码块
                            rpm_pi_A = (spdFbkAbs - KpKiHiSpdTh)*(KpLowSpd - KpHiSpd)/(KpKiLowSpdTh - KpKiHiSpdTh) + KpHiSpd; // 电流标定模式
                            rpm_pi_B = (spdFbkAbs - KpKiHiSpdTh)*(KiLowSpd - KiHiSpd)/(KpKiLowSpdTh - KpKiHiSpdTh) + KiHiSpd; // 过渡Ki线性插值
                        } // 校准请求

                        motorRPM_pi.A =  rpm_pi_A; // 低速段PI参数
                        motorRPM_pi.B =  rpm_pi_B; // 弱磁模式

//                        motorRPM_pi.A =  0.3;
//                        motorRPM_pi.B =  0.00043; // 角度指令(0-32767=0-360度)
 // 高速段PI参数
                        ForkliftCtrl_ControlCycle(&motorRPM_pi, &mdl_ForkliftCtrl,&ctrlIn); // 执行叉车控制周期计算
 // 角度斜坡+限幅
                        

						// trq_InSpdLoop = (sint16)(trqout * TORQUE_PRECISION); // 查表索引(>>3=0-4096)
 // 过渡段: 线性插值
#if 0 // sin查表
                        trq_stepOutSpdLoop = MDL_ISM_TorqueRamp(trq_InSpdLoop, trq_stepOutSpdLoop, MDL_ISM_trqStepSpdLoop, MDL_ISM_torque_underLimit, MDL_ISM_torque_upLimit); // cos查表
#endif

#if 0 // 更新PI参数到PI实体
                        // 电动发电直接切换，整车驱动模式下，设置零扭矩 // Is幅值指令
                        if((trq_InSpdLoop < MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD) && (trq_InSpdLoop >= 0)) // 零扭矩正向阈值
                        { // 进入代码块
                            trq_InSpdLoop = MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD; // 强制输出阈值
                        } // 执行PI计算(输出扭矩)
                        else if((trq_InSpdLoop > -MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD) && (trq_InSpdLoop < 0)) // 零扭矩负向阈值
                        { // 进入代码块
                            trq_InSpdLoop = -MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD; // 强制输出负阈值
                        } // 结束代码块
                        else // Is斜坡+限幅
                        { // 结束零扭矩 // 结束零扭矩
                            ; // 反向则扭矩输出取反
                        } // Iq=Is*sin>>15
                        trq_stepOutSpdLoop = MDL_ISM_ramp(trq_InSpdLoop, trq_stepOutSpdLoop, MDL_ISM_trqStepSpdLoop, MDL_ISM_torque_underLimit, MDL_ISM_torque_upLimit); // Id=Is*cos>>15

#endif // 精度*0.1
                        // driveCmd.torque = (float32)trq_stepOutSpdLoop * CMD_TORQUE_FACTR_DIV;
                        driveCmd.torque = mdl_ForkliftCtrl.torqueOut; // 方向参考
                        //电流查表
                        driveCmd.id = ((float32)Get_IdOut()) * 0.1;  //表格电流数据精度为0.1 // 反转则Iq取反
                        driveCmd.iq = ((float32)Get_IqOut()) * 0.1; // Iq查表

                    } // 结束速度模式整体
                    /*----标定模式 Is Theat----*/ // 保存Is
                    else if(driveCmd.mode == FOC_driveMode_CURRENT) // 保存角度
                    { // 电流标定模式
                        //旋变零位粗标 // 非对齐: Id必须负
                        driveCmd.angleAlign = MDL_ISM_Handle.driveCmd.AngleAlign; // 角度校准请求
 // 强制Id为负
                        //TODO:只在电流模式下加入弱磁模式
                        driveCmd.fieldWeakenMode = MDL_ISM_Handle.driveCmd.cmdFieldWeakenMode; // 弱磁模式

                        //为了函数MDL_ISM_ramp()统一处理，角度的datebase数据格式改为int16 // 更新FOC指令(torque/id/iq)
                        //-32768~32767 只取0-32767代表0-360度
                        theta_stepIn = MDL_ISM_Handle.driveCmd.cmdTheta; // 角度命令输入

                        //斜坡+限幅  thetaStep=IsStep*(32768/4)/650A=13   只取0-180度即16383 // Id/Iq查表(MTPA/弱磁)
                        theta_stepOut = MDL_ISM_ramp(theta_stepIn, theta_stepOut, MDL_ISM_thetaStep, MDL_ISM_theta_underLimit, MDL_ISM_theta_upLimit); // 角度斜坡输出

                        //0-360对应0-32768，右移15位再左移12位，数据缩到0-4096
                        table_index = theta_stepOut >> 3; // 自动零点校准
 // 电流/角度标定模式
                        SinTheta = CTRL_SIN_LUT_FIX_POINT_4096(table_index); // 角度对齐模式
                        CosTheta = CTRL_COS_LUT_FIC_POINT_4096(table_index); // 角度校准请求
 // 获取校准输出
                        //调试
                        //Is_stepIn = 100; // 校准Id参考 // 弱磁模式设置
                        //MDL_ISM_Handle.driveCmd.MUX_3.cmdIs = 1000; // 校准Iq参考
                        Is_stepIn = MDL_ISM_Handle.driveCmd.cmdIs;//ISÏÞ·ù 670A
 // 校准角度 // 角度指令(0~32767对应0~360度)
//                        if((Is_stepOut > 450) || (Is_stepOut < -450)) // 校准转速
//                        { // 校准完成
//                            IsStep = 4; // 角度斜坡+限幅
//                        } // 进入角度估算
//                        else // FOC估算模式
//                        { // 查表索引(>>3缩放到0~4096)
//                            IsStep = 8;
//                        } // sin(theta)查表
 // 校准完成退出 // cos(theta)查表
                        //斜坡+限幅  坡度1000A/s
                        Is_stepOut = MDL_ISM_ramp(Is_stepIn, Is_stepOut, MDL_ISM_isStep, MDL_ISM_is_underLimit, MDL_ISM_is_upLimit); // 清零Id/Iq
                        // 调试
                        //Is_stepOut = Is_stepIn; // 电流幅值指令Is
                        driveCmd.iq = (float32)((sint32)Is_stepOut * SinTheta >> 15); // Iq=Is*sin>>15
                        driveCmd.id = (float32)((sint32)Is_stepOut * CosTheta >> 15); // Id=Is*cos>>15

                        driveCmd.iq = driveCmd.iq * 0.1; //精度0.1
                        driveCmd.id = driveCmd.id * 0.1; // Id精度*0.1

                        driveCmd.direction = MDL_ISM_Handle.driveCmd.cmdDirectionReference; // 设置方向参考
                        // 根据方向指令，来调控iq电流的正负
                        if (driveCmd.direction == 1) // 电流斜坡+限幅
                        { // 反转方向
                            driveCmd.iq = -driveCmd.iq; // Iq取反分支
                        } // Iq分解: Is*sin>>15
                         // Id分解: Is*cos>>15
                        driveCmd.is = Is_stepOut; // 电感老化模式
                        driveCmd.thetaCmd = theta_stepOut; // 精度转换: *0.1
 // Is指令 // 结束方向处理 // 结束方向处理
                        if(driveCmd.angleAlign == FALSE) // 方向参考设置
                        { // 非对齐模式
                            if(driveCmd.id > 0) // Is斜坡+限幅 // 反转则Iq取反
							{ // Id为负分支
								driveCmd.id = -driveCmd.id; // Iq=0(只走d轴)
							} // Id=IsOut*0.1
							else // 保存Is幅值 // 结束Is保存
							{ // 保存角度指令
								; // 对齐模式
							} // 非角度对齐模式: Id必须为负
                        } // 结束对齐检查
                        else // 强制Id为负值
                        { // 非对齐其他
							; // 空操作(占位)
                        } // 结束对齐模式

						#ifdef AUTO_ZERO_POINT_CAL_SPD_LOOP
						if(driveCmd.angleAlign == TRUE) // 角度对齐模式
						{ // 进入对齐体
							MDL_ANGLE_CAL_SPD_LOOP_outPutCtrl_S * autoCalSpdLoopAngle; // 锁止: 复位叉车控制

							autoCalSpdLoopAngle = MDL_ANGLE_Offset_SpdLoop(); // 复位转速PI

							driveCmd.id = autoCalSpdLoopAngle->is_ref_d; // 自动零点校准速度环
							driveCmd.iq = autoCalSpdLoopAngle->is_ref_q; // 校准后Iq
 // 停止FOC // 角度对齐模式
							driveCmd.th_m_autoCalZero = autoCalSpdLoopAngle->th_m; // 进LOCKOUT
							driveCmd.w_m_autoCalZero = autoCalSpdLoopAngle->w_m; // 获取自动校准输出
							driveCmd.angleOffsetFlag = autoCalSpdLoopAngle->calibrateFinish; // 校准完成标志
 // 校准后的Id参考
							enterAngleEstimateFlag = TRUE; // 校准后的Iq参考
							driveCmd.enterEstimateFlag = TRUE; // 使能撤销
						} // 校准后的角度
						else // 复位叉车 // 校准后的转速
						{ // 校准完成标志
							if(enterAngleEstimateFlag == TRUE) // 复位转速PI
							{ // 进入角度估算标志
								driveCmd.id = 0.0f; // FOC进入估算模式
								driveCmd.iq = 0.0f; // 停止FOC
							} // 回READY // 校准未完成
							else // 非对齐校准
							{;} // 校准完成退出(清零Id/Iq)
						} // 结束校准
						#endif // Id清零

						#ifdef AUTO_MOTOR_PARAMETER_CAL // 点火异常->事件错误 // 结束校准

						#endif

						#ifdef ENABLE_OPEN_LOOP
                        temp_ctrl = MDL_TEST_IfOrVfCtrl(); // 开环控制
						#endif

                    } // 结束电流模式
                    /*----电感老化----*/ // 结束电流模式
                    else if(driveCmd.mode == FOC_driveMode_AGING) // 状态切换/错误: 清指令
                    { // 老化模式
                        Is_stepIn = MDL_ISM_Handle.driveCmd.cmdIs;//ISÏÞ·ù 670A // 有错误/非RUN/撤销使能

                        //斜坡+限幅  坡度1000A/s // 电感老化模式
                        Is_stepOut = MDL_ISM_ramp(Is_stepIn, Is_stepOut, MDL_ISM_isStep, MDL_ISM_is_underLimit, MDL_ISM_is_upLimit); // 获取清零命令
 // 清Is斜坡 // 电流指令
                        driveCmd.iq = 0; //精度0.1 // 清角度斜坡 // 结束老化模式
                        driveCmd.id = (float)Is_stepOut * 0.1; // 清速度斜坡
 // 清扭矩斜坡 // 电流斜坡+限幅
                    } // 结束模式分发
                    else // 复位转速PI // Iq=0(老化只走d轴)
                    { // Id=斜坡输出*0.1
 // 复位叉车 // 结束模式分发
                    } // 结束正常控制
                } // lockout==FALSE分支结束
                else // 锁止条件触发
                { // 进入锁止处理
                   MDL_ForkliftCtrl_Init(); // 复位叉车控制
                   // 初始化转速PI实体 // 更新FOC指令(输出)
                   PI_ctrlReset(&motorRPM_pi); // 复位转速PI
                   speed_stepOut = 0; // 清零速度斜坡

                    // 停止FOC和改变状态 // 速度斜坡清零
                    FOC_stop(); // 停止FOC
                    MDL_ISM_mState = MDL_ISM_state_LOCKOUT; // 进入LOCKOUT
                }	//if(lockout == FALSE) // 锁止条件触发
            } // lockout检查结束
            else // 复位叉车控制
            { // 使能未激活
                MDL_ForkliftCtrl_Init(); // 复位转速PI实体
                // 初始化转速PI实体 // 复位叉车控制
                PI_ctrlReset(&motorRPM_pi); // 清零速度斜坡输出
                speed_stepOut = 0; // 复位转速PI
                // 停止FOC和改变状态
                FOC_stop(); // 停止FOC
                MDL_ISM_mState = MDL_ISM_state_READY; // 停止FOC
            }	//if(MDL_ISM_Handle.driveCmd.MUX_0.enableInverter_REQ != FALSE) // 进入LOCKOUT锁止状态
        } // 使能检查结束
        else // 点火异常
        { // 点火异常
            MDL_ISM_mErrors.event.B.ignitionSequence = TRUE; // 触发事件错误
        }	//if(MDL_ISM_mIgnition != FALSE) // 使能撤销(正常退出)
    } // 点火检查结束
    else // 复位叉车控制
    { // 系统故障
        MDL_ISM_mErrors.event.B.sysFaultActive = TRUE; // 复位转速PI实体
    }	//if(MDL_ISM_mSysFault == FALSE) // 系统故障体
 // 清零速度斜坡
    //状态切换或者发生错误时，指令清除
    if((MDL_ISM_mErrors.event.R!= 0)||(MDL_ISM_mState != MDL_ISM_state_RUN)||\ // 状态切换/错误清除检查
        MDL_ISM_Handle.driveCmd.enableInverter_REQ != TRUE) // 停止FOC
    { // 回到READY就绪状态 // 有错误或非RUN状态
        // 错误状态下清掉所有指令
        driveCmd = FOC_getClearDrvCmd(); // 获取清零命令
        Is_stepOut 		   = 0; // Is斜坡清零
        theta_stepOut      = 0; // theta斜坡清零
        speed_stepOut      = 0; // 速度斜坡清零
        torque_stepOut     = 0; // 点火异常: 触发点火序列错误
        // 初始化转速PI实体 // 复位转速PI
		PI_ctrlReset(&motorRPM_pi); // 复位转速PI

		MDL_ForkliftCtrl_Init(); // 复位叉车控制
    } // 清除指令分支结束
    else // 无需清除
    { // 系统故障
    	; // 空操作
    } // 清除检查结束
    //更新FOC指令
    FOC_setCommand(driveCmd);  // 从最终状态更新指令 // 状态切换或发生错误时清除所有指令 // 更新FOC指令
} // 函数结束
 // 有错误或非RUN或使能撤销
/*********************************************************************************************************//**
 * @brief Function used to handle ISM's LOCKOUT state.
 * @details 等待使能指令撤销后，清除指令并回到READY状态。 // 获取清零后的驱动命令
 ************************************************************************************************************* // Is斜坡清零
 * @return No return value. // 角度斜坡清零
 ************************************************************************************************************* // 速度斜坡清零
 * @authors // 扭矩斜坡清零
 * @date
 *************************************************************************************************************/ // 复位转速PI实体
#pragma CODE_SECTION(MDL_ISM_handleLockout, ".TI.ramfunc");
static void MDL_ISM_handleLockout(void) // 复位叉车控制
{ // 点火有效分支体
    uint8 lockout; // 进入函数体

    // 检查系统故障 // 锁止变量
    if(MDL_ISM_mSysFault == FALSE) // 无故障分支
    { // 最终更新FOC指令
        // 检查点火状态 // 无故障 // 函数结束
        if(MDL_ISM_mIgnition != FALSE) // 点火有效
        { // 进入处理体
            if(MDL_ISM_Handle.driveCmd.enableInverter_REQ == FALSE) // 点火有效
            { // 使能已撤销 // 使能已撤销
                lockout = MDL_ISM_checkLockout(); // 使能撤销

                if(lockout == FALSE) // 再检测锁止 // 进入锁止检查
                { // 无锁止
                    MDL_ISM_mState = MDL_ISM_state_READY; // 无锁止->READY
                } // 进入READY
                else // 有锁止
                { // 锁止仍存在
                    // 保持状态
                } // 处理LOCKOUT锁止状态
            } // 函数体开始 // 保持LOCKOUT
            else if(MDL_ISM_Handle.driveCmd.dischargeInverter_REQ != FALSE) // 锁止标志变量
            { // 收到放电请求
                MDL_ISM_mDischarge = TRUE; // 放电->DISCHARGE
                MDL_ISM_mState     = MDL_ISM_state_DISCHARGE; // 无系统故障 // 放电处理
 // 设放电标志
            } // 结束放电分支
            else // 点火有效
            { // 其他(无请求) // 放电标志
				; // 使能已撤销
            } // 结束使能检查
 // 再次检测锁止条件
        } // 点火检查结束
        else // 无锁止则回到READY
        { // 点火无效
            MDL_ISM_mErrors.event.B.ignitionSequence = TRUE; // 进入READY就绪状态
        } // 触发事件错误
    } // 触发点火错误
    else // 系统故障体
    { // 进入代码块
        MDL_ISM_mErrors.event.B.sysFaultActive = TRUE; // 触发系统故障
    } // 触发系统故障 // 触发事件错误
} // 收到放电请求 // 结束函数

/*********************************************************************************************************//** // 设置放电标志
 * @brief Function used to handle ISM's DISCHARGE state. // 进入DISCHARGE放电状态
 * @details 调用电容监控模块执行主动放电。放电完成后通知上层并回到READY状态。
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/
static void MDL_ISM_handleDischarge(void) // 处理放电状态
{ // 函数体开始
	MDL_CAPS_MON_dischargeStatus_E capsDischarged = MDL_CAPS_MON_dischargeStatus_monitoring; // 放电状态初始为监控中
	ERR_E err_local = ERR_OK; // 放电初始监控中

    capsDischarged = MDL_CAPS_MON_monitorCapacitorsDischarge(&err_local); // 触发点火序列错误
 // 执行放电监控
    // Check the SYSTEM FAULT
    if(MDL_ISM_mSysFault == FALSE) // 无系统故障
    { // 无故障
        /* Implement support for capacitors discharge! */ // 进入放电处理
        if(capsDischarged == MDL_CAPS_MON_dischargeStatus_success) // 放电成功
        { // 放电成功->SHUT_DOWN
            // Check IGNITION status
            // if(MDL_ISM_mIgnition == FALSE)
            // {
            //     MDL_ISM_mState = MDL_ISM_state_SHUT_DOWN;
            // }
            // else // 放电未完成+有错误
            // {
            //     // Wait for IGNITION OFF // 电压过低 // 处理DISCHARGE放电状态
            // } // 函数体开始 // 成功进入SHUT_DOWN
            MDL_ISM_mState = MDL_ISM_state_SHUT_DOWN; // 进入SHUT_DOWN
        } // 结束放电成功
        else // 放电超时 // 放电完成
        { // 执行电容放电监控
            //discarge not success but have a error // 放电未完成
            if(err_local!=ERR_OK) // 放电未完成
            { // 放电失败 // 无系统故障
                if(err_local == ERR_VOLTAGE_DISCHARGE_VOLTAGE_TOO_LOW) // 电压过低错误
                { // 电压过低分支
                    MDL_ISM_mErrors.event.B.voltageDischargeVoltageTooLow = TRUE; // 放电成功 // 电压过低
                } // 设置事件位
                else if(err_local == ERR_VOLTAGE_DISCHARGE_OVER_TIME) // 电压过低事件
                { // 进入代码块
                    MDL_ISM_mErrors.event.B.dischargeTimeOut = TRUE; // 进入SHUT_DOWN状态 // 放电超时
                } // 设置超时事件位
                else if(err_local == ERR_VOLTAGE_DISCHARGE_FAILURE) // 放电未完成但有错误
                { // 放电失败 // 放电超时
                    MDL_ISM_mErrors.event.B.voltageDischargeFailure = TRUE; // 电压过低错误
                } // 设置放电失败事件位
                else // 保存放电状态
                { // 其他错误
                    ; // 放电超时错误
                } // 空操作(占位)
                
            } // 结束错误判断
        } // 放电失败错误
    } // 结束放电处理
    else // 结束故障检查
    { // 系统故障
        MDL_ISM_mErrors.event.B.sysFaultActive = TRUE; // 系统故障
    } // 触发事件错误
    MDL_ISM_capsDischarged = capsDischarged; // 保存放电状态
} // 保存状态
 // 结束函数
/*********************************************************************************************************//**
 * @brief Function used to handle ISM's SHUT-DOWN state.
 * @details 逆变器最终关闭流程: 停止FOC、关闭门极驱动和PWM输出、解锁电源。
 *************************************************************************************************************
 * @return No return value. // 保存放电状态供外部查询
 ************************************************************************************************************* // 函数结束
 * @authors
 * @date
 *************************************************************************************************************/
static void MDL_ISM_handleShutDown(void) // 处理关断状态 // 函数体开始
{ // 函数体开始
    //主动放电完成后 // 清放电请求
    MDL_ISM_Handle.driveCmd.dischargeInverter_REQ = FALSE; // 清除放电请求

    if(MDL_ISM_Handle.driveCmd.enableInverter_REQ == TRUE) // 清放电请求 // 收到使能
    { // 主动放电完成后的处理
        if (fabsf(FOC_mFeedback.speedToVCURpm) < 10.0f) // 收到使能
        { // 收到使能请求(重新上电) // 进入重上电处理
            GATE_DRIVE_disable(); // 转速<10rpm
            GATE_DRIVE_pwmOff(); // 关闭门极驱动
 // 关驱动
            MDL_CAPS_resetDischarge(); // 关PWM
 // 复位放电状态 // 结束重上电
            MDL_ISM_mState = MDL_ISM_state_READY; // 复位放电
        } // 回到READY(重新就绪)
    } // 回READY // 回到READY
    else // 未使能: 进入休眠
    { // 进入休眠(未使能) // 未使能
        // 休眠 // 进入休眠体
        powerUnlock(); // 解锁电源(允许低压断电)
//        vcuFlag[1]++; // 未使能: 休眠 // 解锁电源
    } // 解锁电源
} // 函数结束
 // 结束函数
/*********************************************************************************************************//** // PWM关闭
 * @brief Function used to handle ISM's FAULT state.
 * @details FOC已停止。检查系统故障是否恢复，恢复后清除所有错误并回到START状态。
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/
#pragma CODE_SECTION(MDL_ISM_handleFault, ".TI.ramfunc");
static void MDL_ISM_handleFault(void) // 处理FAULT故障状态 // 函数体开始
{ // 函数体开始
    if (tNmRxPcuBfiDrvErr0x014.msgUpd==1) // PCU错误消息更新
    { // PCU错误消息更新 // 进入错误处理
    	tNmRxPcuBfiDrvErr0x014.msgUpd = 0; // 清除消息更新标志
//        ismCmdRx.errClrCmd_m = CanIL_boGetPCU_BFI_allFault_clr_REQ(); // PCU错误更新
        MDL_ERRCTRL_clearAllFault(); // 清除错误控制模块所有故障 // 清消息标志
        FaultDiag_ClearAllFault(); // 清更新标志
        //清除ISM故障
        MDL_ISM_ClearErr(); // 检查清除命令 // 清除系统故障
        MDL_ISM_mSysFault = FALSE; // 清除系统故障标志
        //清除FOC的故障 // VCU或上位机清除
        FOC_clearError(); // 清除FOC内部错误 // 清除FOC错误
        //清除旋变故障 // 故障恢复
        BSP_RES_AD2S1210_clearAllFault(); // 清除旋变AD2S1210所有故障
        //故障恢复到wait状态 // 已恢复
        MDL_ISM_mState = MDL_ISM_state_WAIT; // 回到WAIT状态(重新执行启动流程) // 回到WAIT重新开始
 // 清ISM错误
//        MDL_ISM_Handle.errorClearCmd = 0; // 结束故障处理 // 结束
 // 清应用层错误
        //CanIL_vClrMsgDummy_014Indication();
    } // 回START重新开始
} // 函数结束 // 结束函数

/*********************************************************************************************************//**
 * @brief Function used to handle ramp .
 * @details 以固定步长step逐步调整输出值逼近目标输入值。先对输入限幅，再逐步增减。
 *          retval为上次输出值(调用方需传static变量地址)。用于扭矩/速度/电流等平滑过渡。
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/
#pragma CODE_SECTION(MDL_ISM_ramp, ".TI.ramfunc");
sint16 MDL_ISM_ramp(sint16 in, sint16 out, uint16 step, sint32 lowerLimit, sint32 uperLimit) // 16位斜坡函数: 固定步长平滑逼近 // 函数体开始
{ // 函数体开始
    if(in > uperLimit) // 输入限幅: 超过上限
    { // 输入限幅: 上限 // 进入限幅处理
        in = uperLimit; // 限制到上限值
    } // 输入限幅结束
    else if(in < lowerLimit) // 输入限幅: 低于下限 // 结束上限限幅
    { // 输入限幅: 下限
        in = lowerLimit; // 限制到下限值 // 输入正常
    } // 输入限幅结束
    else // 输入正常(空操作)
    { // 进入递增处理体

    } // 递增: in>=out

    if (in >= out)//up // 差值>step: 逐步增
    { // 递增方向: 输入>=输出 // 进入斜坡递增
        if((in - out) > step) // 差值>步长: 逐步增加
        { // 差值>步长
            out += step; // 输出+=步长
        } // 输出+=步长
        else // 差值<=step: 直接到位
        { // 差值<=步长: 直接到位
            out = in; // 差值<=步长: 到位
        } // 结束递增
    } // 递减: in<out
    else//down
    { // 差值>step: 逐步减 // 进入斜坡递减
        if((out - in) > step) // 递减方向: 输入<输出
        { // 差值>步长: 逐步减少
            out -= step; // 输出-=步长
        } // 输出-=步长
        else // 递减
        { // 进入递减体
            out = in; // 直接到位
        } // 输出限幅: 上限
    } // 结束斜坡处理 // 结束处理
 // 结束斜坡处理
    if(out > uperLimit) // 输出限幅: 超过上限
    { // 输出限幅: 下限
        out = uperLimit; // 限制到上限 // 进入输出限幅
    } // 限制到上限
    else if(out < lowerLimit) // 输出限幅: 低于下限
    { // 进入下限限幅
        out = lowerLimit; // 限制到下限
    } // 返回结果
    else // 无操作 // 输出正常
    { // 正常分支

    } // 结束输出限幅 // 结束限幅

    return out; // 返回斜坡后输出
} // 函数结束 // 返回结果

/*********************************************************************************************************//**
 * @brief Function used to handle ramp .
 * @details 与ramp()的区别: 支持可变步长，根据当前输出值动态调整步长(输出越小步长越小)，
 *          可避免小扭矩时的抖动。受MDL_ISM_VARIABLE_STEP_ENABLE宏控制。
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/
#pragma CODE_SECTION(MDL_ISM_TorqueRamp, ".TI.ramfunc");
uint16 stepTorque = 3; // 扭矩专用斜坡步长初始值3 // 函数体开始
sint16 MDL_ISM_TorqueRamp(sint16 in, sint16 out, uint16 step, sint32 lowerLimit, sint32 uperLimit) // 扭矩专用斜坡函数(可变步长)
{ // 函数体开始
    static uint16 arrayState = 0; // 滤波器状态数组(static)
    static sint16 outLast = 0; // 上次输出值(static)
    static uint16 downFlag = 0; // 下降标志(static)
    static uint16 upFlag = 0; // 上升标志(static)
    static uint16 stepTemp = 3; // 动态步长
    float32 stepCoff = 0; // 步长系数
    sint16 outAbs = 0; // 输出绝对值
 // 滤波器状态
    stepTorque = stepTemp; // 上次输出
//    switch (arrayState) // 下降标志
//    { // 上升标志
//    case 0://启动时
//        stepTemp = 3; // 可变步长开关
//        if ((in < -MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD) || (in > MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD))
//        {
//            arrayState = 1;
//        }
//        break;
// // 步长初始=默认
//    case 1:
//        stepTemp += 2; // 动态调整步长
//        if (stepTemp > CFG_TORQUE_STEP_PER_MILSECOND)
//        { // 输出>=阈值: 标准步长
//            stepTemp = CFG_TORQUE_STEP_PER_MILSECOND;
//        }
//        break;
//    } // 输出<阈值: 按比例
    float32 spdAbs = FOC_mFeedback.speedToVCURpm; // 获取当前反馈转速绝对值
    if (spdAbs < 0) // 最小步长=3
        spdAbs = -spdAbs; // 转速为负则取反
//    if (spdAbs > 600)
//    {
//        //向下
//        if ((outLast >= MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD)&&(out < MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD))
//        {
//            downFlag = 1;
//            upFlag = 0;
//        }
//
//        //向上 // 保存上次输出
//        if ((outLast <= -MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD)&&(out > -MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD))
//        { // 输入限幅: 上限
//            downFlag = 0;
//            upFlag = 1;
//        }
// // 输入限幅: 下限
//        if ((downFlag == 1)||(upFlag == 1))
//        {
//            stepTemp -= 2;
//            if (stepTemp < 3)
//            {
//                stepTemp = 3; // 递增
//            }
//        } // 差值>step: 逐步增
//
//        if (((downFlag == 1)&&(outLast >= 0)&&(out < 0)) ||
//                ((upFlag == 1)&&(outLast <= 0)&&(out > 0)))
//        {
//            downFlag = 0;
//            upFlag = 0;
//
//            stepTemp += 2; // 递减
//            if (stepTemp > MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD)
//            { // 差值>step: 逐步减
//                stepTemp = MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD;
//            }
//        }

        if ((out >= -MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD) && (out <= MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD)) // 零扭矩齿隙区间: 输出在阈值范围内
        { // 零扭矩区间 // 进入零扭矩区间
            outAbs = out; // 取输出绝对值
            if (outAbs < 0) // 输出限幅: 上限
                outAbs = -outAbs; // 负值取反
 // 结束零扭矩
            float k = (float32)outAbs/((float32)MDL_ISM_ZERO_TORQUE_TOOTH_OFFSET_THRESHOLD); // 按比例缩放步长系数k
            stepTemp = (uint16)(CFG_TORQUE_STEP_PER_MILSECOND * k); // 输出限幅: 下限
            if (stepTemp < 3) // 步长最小值为3(防止过小) // 进入最小值保护
            { // 步长<最小阈值
                stepTemp = 3; // 强制最小步长=3
            } // 限制最小步长
        } // 结束零扭矩
        else // 输出超出阈值: 使用标准步长 // 结束零扭矩
        { // 标准步长分支
            stepTemp = CFG_TORQUE_STEP_PER_MILSECOND; // 标准步长=配置默认值 // 标准步长
        } // 标准步长
//    }
//    else if (spdAbs < 200)
//    {
//        stepTemp = 4;
//        downFlag = 0;
//        upFlag = 0;
//    }

    outLast = out; // 保存本次输出作为上次值

    if(in > uperLimit) // 输入限幅: 超过上限
    { // 输入限幅 // 进入限幅
        in = uperLimit; // 限制到上限
    } // 结束上限
    else if(in < lowerLimit) // 输入限幅: 低于下限
    { // 输入限幅 // 进入下限限幅
        in = lowerLimit; // 限制到下限
    } // 结束下限
    else // 正常
    { // 进入代码块

    } // 结束

    if (in >= out)//up // 结束处理
    { // 递增方向 // 进入递增
        if((in - out) > stepTemp) // 差值>动态步长: 逐步增加
        { // 递增
            out += stepTemp; // 输出+=动态步长
        } // 输出+=步长
        else // 结束递增
        { // 递减
            out = in; // 差值<=步长: 直接到位
        } // 到位 // 直接到位
    } // 结束
    else//down // 结束递增
    { // 递减方向 // 进入递减
        if((out - in) > stepTemp) // 差值>动态步长: 逐步减少
        { // 递减
            out -= stepTemp; // 输出-=动态步长
        } // 输出-=步长
        else // 结束递减
        { // 到位
            out = in; // 直接到位
        } // 到位 // 直接到位
    } // 结束
 // 结束递减
    if(out > uperLimit) // 输出限幅: 超过上限
    { // 输出限幅 // 进入上限限幅
        out = uperLimit; // 限制到上限
    } // 结束上限
    else if(out < lowerLimit) // 输出限幅: 低于下限
    { // 输出限幅 // 进入下限限幅
        out = lowerLimit; // 限制到下限
    } // 结束下限
    else // 正常
    { // 进入代码块

    } // 结束

    return out; // 返回斜坡后输出 // 返回
} // 函数结束

/*********************************************************************************************************//**
 * @brief Function used to handle ramp .
 * @details 32位版本的斜坡函数，逻辑与16位版本相同，参数和返回值类型为sint32。
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/
sint32 MDL_ISM_ramp_32bit(sint32 in, sint32 out, uint32 step, sint32 lowerLimit, sint32 uperLimit) // 32位斜坡函数 // 函数体开始
{ // 函数体开始
    if(in > uperLimit) // 输入限幅: 上限
    { // 输入限幅: 上限 // 进入限幅
        in = uperLimit; // 限制到上限
    } // 输入限幅结束
    else if(in < lowerLimit) // 输入限幅: 下限
    { // 输入限幅: 下限
        in = lowerLimit; // 限制到下限
    } // 输入限幅结束
    else // 结束限幅
    { // 正常
 // 正常(空操作)
    } // 递增

    if (in >= out)//up // 差值>step: 逐步增
    { // 递增: 输入>=输出 // 进入递增
        if((in - out) > step) // 差值>步长: 逐步增
        { // 递增
            out += step; // 输出+=步长
        } // 输出+=步长
        else // 结束递增
        { // 递减
            out = in; // 递减
        } // 差值<=步长: 直接到位 // 到位
    } // 差值>step: 逐步减
    else//down
    { // 递减: 输入<输出 // 进入递减
        if((out - in) > step) // 差值>步长: 逐步减
        { // 递减
            out -= step; // 输出-=步长
        } // 输出-=步长
        else // 到位
        { // 输出限幅: 上限
            out = in; // 直接到位 // 直接到位
        } // 到位
    } // 结束
 // 输出限幅: 下限 // 结束斜坡
    if(out > uperLimit) // 输出限幅: 上限
    { // 输出限幅 // 进入上限限幅
        out = uperLimit; // 限制到上限 // 限幅处理
    } // 结束上限
    else if(out < lowerLimit) // 输出限幅: 下限
    { // 输出限幅 // 进入下限限幅
        out = lowerLimit; // 限制到下限
    } // 结束下限
    else // 正常(空操作)
    { // 正常

    } // 结束

    return out; // 返回结果
} // 函数结束 // 返回

/*********************************************************************************************************//**
 * @brief Function used to handle ramp .
 * @details 浮点版本的斜坡函数。注意: 比较逻辑略有不同(统一用in-out > step判断)，
 *          不区分正负方向，直接叠加步长。
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/
float32 MDL_ISM_ramp_float(float32 in, float32 out, float32 step, float32 lowerLimit, float32 uperLimit) // 浮点斜坡函数 // 函数体开始
{ // 函数体开始
    if(in > uperLimit) // 输入限幅: 上限
    { // 输入限幅: 上限 // 进入上限限幅
        in = uperLimit; // 限制到上限
    } // 输入限幅结束
    else if(in < lowerLimit) // 输入限幅: 下限 // 结束上限
    { // 输入限幅: 下限 // 下限限幅
        in = lowerLimit; // 限制到下限
    } // 输入限幅结束
    else // 正常(空操作)
    { // 正常

    } // 统一比较: in-out > step

    if((in - out) > step)    // IsIn  IsStepOut // 增加步长
    { // 统一比较: in-out > step(不区分正负) // 递增/递减统一处理
        out += step; // 需减小
    } // 增加步长
    else if((out - in) > step) // 减小步长 // 结束递增
    { // out-in > step: 需要减小 // 递减
        out -= step; // 减小步长
    } // 减小步长
    else // 步长内: 到位
    { // 差值在步长内: 直接到位
        out = in; // 到位
    } // 结果赋值

    return out; // 返回结果(无输出限幅)
} // 函数结束 // 返回
/*********************************************************************************************************//**
 * @brief Function used to set MDL_ISM_mIgnition .
 * @details 由外部模块(如KL15信号检测)调用，设置ISM内部的点火状态标志。
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/
void MDL_ISM_setIgnition(boolean in) // 设置ISM点火状态(外部调用) // 函数体开始
{ // 函数体开始
    MDL_ISM_mIgnition = in; // 设置内部点火标志
} // 设置点火标志

/*********************************************************************************************************//**
 * @brief Function used to get MDL_ISM_mIgnition .
 * @details 返回电容放电状态(MDL_ISM_capsDischarged)，用于通知上层放电是否完成。
 *          注意: 函数名中getDischargeSt与@brief描述的getIgnition不一致(已知遗留问题)。
 *************************************************************************************************************
 * @return No return value.
 *************************************************************************************************************
 * @authors
 * @date
 *************************************************************************************************************/ // 函数体开始
MDL_CAPS_MON_dischargeStatus_E MDL_ISM_getDischargeSt(void) // 获取电容放电状态
{ // 函数体开始
    return MDL_ISM_capsDischarged; // 返回电容放电状态
} // 返回放电状态

/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
