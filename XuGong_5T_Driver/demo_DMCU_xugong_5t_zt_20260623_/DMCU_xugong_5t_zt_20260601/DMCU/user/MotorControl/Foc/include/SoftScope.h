#ifndef SOFTSCOPE_H_
#define SOFTSCOPE_H_

#include <math.h>
#include <string.h>
#include <stdint.h>
#include "control.h"
#include "cfg_motor.h"



//高性能电流环参数配置
#define MAXVOLT_USED      (1.10f)                       //最大调制比系数：0.9 - 1.1547
#define TPWM              (CFG_CTRL_TS)                     //s  控制周期，双采双更新情况下为TPWM的一半
#define ODSQ3             (0.5773f)                     //1/SQRT3

//解耦配置
#define CVDAD_ALPHA       (1.0f)                        //解耦系数，在高速下建议取小如0.5
#define DECOUPLE_BETA     (0.5f)                        //0-1取决于更信任哪种解耦，0为全反馈解耦，1为全偏差解耦

//电机参数配置
#define CVDAD_LD          (CFG_MOTOR_LD)//(0.07 * 0.001f)            	//H     //D轴电感
#define CVDAD_LQ          (CFG_MOTOR_LQ)//(0.14 * 0.001f)            	//H     //Q轴电感
#define CVDAD_FLUX        (CFG_MOTOR_PHI)//(0.01)                     //WB    //永磁体磁链
#define CVDAD_RS          (CFG_MOTOR_RS)//(0.002500)                     //Ω     //定子电阻
#define CVDAD_WN          (0.5f * 0.25f/TPWM)           //RAD   //电流环带宽


//电感饱和计算：需要后续数据,没有的话填入CVDAD_LQ
#define LQ_INC_COMP(Fdb)		  (0.5f * CVDAD_LQ)//(-3E-07f * Fdb + 0.0002f)//(CVDAD_LQ)//
#define LD_INC_COMP(Fdb)		  (0.8f * CVDAD_LD)//(-3E-07f * Fdb + 0.0002f)//(CVDAD_LQ)

/*
 * 有源阻尼电阻大小，需要根据公式计算得到，如果效果不好可以手动向下调整,这里取一半
 * 在实际RS小于(0.25f/TPWM)*CVDAD_LD/Q的时候，系统呈现阻尼不足的特征，需要添加对应的阻尼
 * 但是在低载波比下不适用，因为有源阻尼会朝着阻容和阻感变化，会引起稳定性问题
 * 需要做变增益，如 6 < pwm_hz/spd_hz < 15,电阻需要从现有值下降到0
*/
#define CVDAD_RA_D        (0.5f * (0.25f/TPWM) * CVDAD_LD)       //Ω
#define CVDAD_RA_Q        (0.5f * (0.25f/TPWM) * CVDAD_LQ)       //Ω

//主动弱磁参数
#define AFW_ENABLE		(0)
#define AFW_MR_LPF		(500.0f)
#define AFW_TH_MAX		(1.03f)		//启动点
#define AFW_TH_MID		(0.95f)		//稳态点
#define AFW_TH_MIN		(0.93f)		//退出点

#define PI_MODE			(1)
#define SLIDE_MODE		(2)
#define IS_ALLOCATION	(3)
#define AFW_TYPE		(PI_MODE)
#define AFW_PERIOD_TIMES	(1)

//DQ调制方式
#define VD_PRIOR			0
#define LINEAR_MOD			1
#define LIMIT_VDVQ_TYPE		LINEAR_MOD






// --- 宏定义配置 ---
#define SCOPE_CHANNELS      9       // 通道数量
#define SCOPE_MAX_LENGTH    100 // 每个通道的最大缓冲区长度
#define PRE_TRIGGER_LEN     50    // 触发前保留的数据点数 (x)
#define POST_TRIGGER_LEN    50    // 触发后继续采集的点数 (y)
// 注意：PRE_TRIGGER_LEN + POST_TRIGGER_LEN 建议小于等于 SCOPE_MAX_LENGTH

// --- 状态枚举 ---
typedef enum {
    MODE_CONTINUOUS = 0,    // 连续采样模式
    MODE_WAIT_TRIGGER,      // 等待触发模式
    MODE_SAMPLING_POST,     // 触发成功，正在采集后续 y 个数据
    MODE_STOPPED            // 停止采样（数据已锁存）
} ScopeMode_t;

// --- 示波器结构体 ---
typedef struct {
    float buffer[SCOPE_CHANNELS][SCOPE_MAX_LENGTH];
    int write_index;        // 当前写入指针位置
    int post_count;         // 触发后计数器
    ScopeMode_t mode;       // 当前模式
    int trigger_index;      // 记录触发发生的瞬间位置
} SoftScope_t;


typedef struct {
	float Valpha;
	float Vbeta;
	float Vdc;

	float ValphaPu;
	float VbetaPu;

	float VaPu;
	float VbPu;
	float VcPu;

	float Ta;
	float Tb;
	float Tc;
}CpwmDpwm_T;

typedef struct
{
    float Ref;
    float RefFinal;
    float Fdb;
    float FdbZ;
    float FdbFil;

    float Err;
    float ErrZ;
    float ErrZ2;
    float ErrA;

    float Kp;
    float Ki;
    float Ts;
    float Wn;

    float Vo;
    float VoFil;

    float Max;
    float Min;

    float BackEmf;
    float BackEmfZ;

    float FFdecouple;
    float FFdecoupleZ;

    float EEdecouple;

    float Ra;

} HybCurPi_T;


typedef struct {

    float Rs;               //定子电阻
    float RsBase;           //电机温度基准
    float RsTempAlpha;      //电机温升系数

    float Flux;             //永磁体磁链
    float FluxBase;         //磁链温度基准
    float FluxTempAlpha;    //磁链温升系数

    float LdIncBase;        //d轴增量电感基准
    float LqIncBase;        //q轴增量电感基准

    float LdInc;            //增量电感d轴 LdInc = d(FLUX_D)/d(ID)
    float LqInc;            //增量电感q轴 LqInc = d(FLUX_Q)/d(IQ)
    float LdApp;            //视在电感d轴 LdApp = FCN(ID,IQ) * LdIncBase / LOOKTABLE(ID,IQ,FLUX_D)
    float LqApp;            //视在电感q轴 LqApp = FCN(ID,IQ) * LqIncBase / LOOKTABLE(ID,IQ,FLUX_Q)

    float FluxD;            //实时d轴磁链 FLUX_D = FLUX + LdApp * ID / LOOKTABLE(ID,IQ,FLUX_D)
    float FluxQ;            //实时q轴磁链 FLUX_Q = LqApp * IQ / LOOKTABLE(ID,IQ,FLUX_Q)

    float We;               //实时转速
    float Id;               //实时电流id
    float Iq;               //实时电流iq

} MotParaCali_T;


typedef struct {

    float Vbus;
    float Tpwm;

//    float NoLinearDutyComp[50][2][2];      //  DutyComp[50][2][2]

} InvParaCali_T;


typedef struct {

    float Err;
    float ErrZ;
    float Out;
    float Max;
    float Min;
    float Kp;
    float Ki;
    float Ts;

} PI_T;


typedef struct {

    float ModulationRatioRaw;
    float ModulationRatioAfw;
    float ModulationRatio;

    float ModulationRatioZ;
    float AutoFluxWeakenId;

    float IqMax;
    float IdMax;

    PI_T  PI_AFW;

} AutoFluxWeakenParaCali_T;

typedef struct
{
    HybCurPi_T                  ID;
    HybCurPi_T                  IQ;
    MotParaCali_T               MotPara;
    InvParaCali_T               InvPara;
    AutoFluxWeakenParaCali_T    AutoFluxWeakenPara;
    CpwmDpwm_T					CpwmDpwm;
} HiProCurloopStuct_T;



// 定义辨识算法的运行状态
typedef enum {
    INV_ID_STATE_IDLE = 0,    // 待机状态
    INV_ID_STATE_WAITING,     // 电流阶跃后等待稳态
    INV_ID_STATE_DONE,        // 辨识完成
    INV_ID_STATE_ERROR        // 错误（如数组越界）
} InvIdState_e;

// 逆变器非线性辨识 控制器结构体
typedef struct {
    // --- 状态机控制变量 ---
    InvIdState_e state;
    uint32_t step_m;          // 当前步数 (公式中的 m)
    uint32_t wait_tick;       // 当前所在步数的等待周期计数
    uint32_t wait_cycles_max; // 设定每个阶梯等待的周期数 (论文中为20)

    // --- 硬件与辨识参数 ---
    float i_base;             // 电流步长 (A)
    float I_max;              // 最大辨识电流 (A)
    float Rs;                 // 定子电阻 (Ohm)

    // --- 运行交互变量 ---
    float id_cmd_out;         // [输出] 需要给到 FOC D轴 PI控制器的电流指令
    float ud_star_sum;        // [内部] 用于对 ud* 进行求和求平均的累加器
    uint32_t ud_avg_count;    // [内部] 平均计数

    // --- 结果存储 ---
    float *u_err_arr;         // 存放计算结果的数组指针
    uint32_t arr_length;      // 数组最大长度，防止越界
} InverterNonlinearId_t;


////////////////////////////////////////////////////CALIBARTION MTPAV///////////////////////////////////////////////

typedef struct {
    float Is;   // 电流幅值 (A)，带符号
    float Id;   // d轴电流 (A)
    float Iq;   // q轴电流 (A)
} MtpaPoint;

// 示例表格：Is 从 -100 到 100（用户需替换为实际标定数据）
static const MtpaPoint mtpaTable[] = {
		{	-670.0 	,	-412.7 	,	-527.8 	}	,
		{	-608.0 	,	-357.6 	,	-491.7 	}	,
		{	-543.9 	,	-304.4 	,	-450.8 	}	,
		{	-485.0 	,	-250.0 	,	-415.6 	}	,
		{	-423.1 	,	-205.3 	,	-369.9 	}	,
		{	-362.0 	,	-164.5 	,	-322.5 	}	,
		{	-297.1 	,	-121.0 	,	-271.3 	}	,
		{	-232.0 	,	-87.0 	,	-215.1 	}	,
		{	-161.0 	,	-49.8 	,	-153.1 	}	,
		{	-84.0 	,	-14.6 	,	-82.7 	}	,
		{	0.0 	,	0.0 	,	0.0 	}	,
		{	88.0 	,	-16.7 	,	86.4 	}	,
		{	166.0 	,	-51.1 	,	157.9 	}	,
		{	238.0 	,	-88.9 	,	220.8 	}	,
		{	304.0 	,	-123.4 	,	277.8 	}	,
		{	369.0 	,	-172.9 	,	326.0 	}	,
		{	431.0 	,	-215.1 	,	373.5 	}	,
		{	493.0 	,	-260.8 	,	418.4 	}	,
		{	555.0 	,	-309.8 	,	460.5 	}	,
		{	619.0 	,	-363.3 	,	501.2 	}	,
		{	683.0 	,	-419.9 	,	538.7 	}

};
static const int mtpaTableSize = sizeof(mtpaTable) / sizeof(mtpaTable[0]);


// 逆变器误差二维查表结构体
typedef struct {
    // --- 原始标定数据 ---
    const float *table_vlow;   // 母线电压较低时的标定误差表格
    const float *table_vhigh;  // 母线电压较高时的标定误差表格
    uint32_t table_length;     // 表格的数组长度

    float vbus_low;            // 标定低表时的母线电压 (V)
    float vbus_high;           // 标定高表时的母线电压 (V)
    float i_base;              // 电流查表步长 (A)

    // --- 运行加速缓存 (初始化时预计算，避免中断中做除法) ---
    float inv_i_base;          // i_base 的倒数: 1.0f / i_base
    float inv_vbus_diff;       // 电压差的倒数: 1.0f / (vbus_high - vbus_low)
} InvErrorLUT_t;

void InvLUT_Init(InvErrorLUT_t *lut,
                 const float *t_low, const float *t_high, uint32_t len,
                 float v_low, float v_high, float ibase);

float InvLUT_GetCompensation(InvErrorLUT_t *lut, float i_in, float vbus_actual);

void Scope_Init(ScopeMode_t mode);
void Scope_SetMode(ScopeMode_t mode);
void Scope_Update(float sample_data[SCOPE_CHANNELS], int trigger_flag);
int Scope_GetReadStartIndex();

float LIMIT_VAL(float value, float min, float max);
extern float ShortPluseKiller(float PmwDuty,float Ts,float Tmin,float Tdead);
void InvClark(CpwmDpwm_T* v);
void MultiCpwmDpwm(CpwmDpwm_T* v);
float GetMax(float a, float b, float c);
float GetMin(float a, float b, float c);
void HighPerformanceCurrentLoopPIInit(HiProCurloopStuct_T* v);
void HighPerformanceCurrentLoopPI(HiProCurloopStuct_T* v ,float We,float Vdc,float Ts);
void CalibrationForMtpa_Fw_Mtpv(float IdCmdRaw,float IqCmdRaw, float* IdCmd, float* IqCmd);

extern SoftScope_t g_scope;
extern HiProCurloopStuct_T HiProCurloopStuct;
extern int trigger4scope;



#define INVERTER_NONLINEAR_MAX	(100)

extern float InverterNonlinearData[INVERTER_NONLINEAR_MAX];

extern InverterNonlinearId_t InvIdCtrl;
extern int StartOfInvNonIdy;

void Inverter_Id_Init(InverterNonlinearId_t *ctrl, float *u_err_buf, uint32_t buf_len, float i_base, float I_max, float Rs);
void Inverter_Id_Start(InverterNonlinearId_t *ctrl);
uint8 Inverter_Id_ISR_Tick(InverterNonlinearId_t *ctrl, float ud_star_in);


float VariableCarrierFreq(float speed,
                          float speed_min,
                          float speed_max,
                          float freq_min,
                          float freq_max);

uint32 compensate_angle_to_cnt(float Ts, float Tcomp, float We, float Theta);
#endif
