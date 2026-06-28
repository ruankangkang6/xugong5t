/*******************************************
*   File Name           :   SoftScope.c
*   CopyRight           :   All Rights Reserved.
*   Module Name         :
    *
*   CPU                 :
*   RTOS                :
*
*   Creat Date          :   2026/05/26
*   Author/Corporation  :   Sunday/Pc
*
*   Abstract Description:
*
* --------------Revision History----------------
*   NO  Version Date        Revised by    Description
*   1   V1.0    2026/05/26	 Sunday		add some function
*
*******************************************/

/*******************************************
*   Debug switch Section
*******************************************/


/*******************************************
*   Include File Section
*******************************************/

#include "SoftScope.h"

/*******************************************
*   Macro Define Section
*******************************************/

#pragma CODE_SECTION(HighPerformanceCurrentLoopPI, ".TI.ramfunc");
#pragma CODE_SECTION(Scope_Update, ".TI.ramfunc");
#pragma CODE_SECTION(PI_INC, ".TI.ramfunc");

/*******************************************
*   Struct Define Section
*******************************************/


/*******************************************
*   Prototype Declare Section
*******************************************/


/*******************************************
*   Global Variable Declare Section
*******************************************/
SoftScope_t g_scope;
int trigger4scope = 0;

HiProCurloopStuct_T HiProCurloopStuct = {{0,0,0,0,0,  0,0,0,0,0,  0,0,0,0,0,  0,0,0,0,0,  0,0,0,},\
                                         {0,0,0,0,0,  0,0,0,0,0,  0,0,0,0,0,  0,0,0,0,0,  0,0,0,},\
                                         {0,0,0,0,0,  0,0,0,0,0,  0,0,0,0,0,  0,0,},\
                                         {0,0,},\
                                         {0,0,0,0,0,  0,0,  {0,0,0,0,0,0,0,0,}},\
										 {0,0,0,0,0,  0,0,0,0,0,  0,},
};

/*******************************************
*   File Static Variable Define Section
*******************************************/


/*******************************************
*   Function Define Section
*******************************************/


/*******************************************************************************************************************/
/*************************************************Sub Function******************************************************/
/*******************************************************************************************************************/

float LIMIT_VAL(float value, float min, float max)
{
    return (value < min ? min : (value > max ? max : value));
}

float PI_INC(PI_T* v)
{
    v->Out += (v->Err - v->ErrZ) * v->Kp + v->Ki * v->Err * v->Ts;
    v->Out = LIMIT_VAL(v->Out, v->Min, v->Max);

    return v->Out;
}

float GetMax(float a, float b, float c){

    // 找最大值
    float max = a;
    if (b > max) max = b;
    if (c > max) max = c;

    return max;
}

float GetMin(float a, float b, float c){

    // 找最小值
    float min = a;
    if (b < min) min = b;
    if (c < min) min = c;

    return min;
}

/**
 * @brief 初始化示波器
 * @param mode 初始模式
 */
void Scope_Init(ScopeMode_t mode) {
    memset(&g_scope, 0, sizeof(SoftScope_t));
    g_scope.mode = mode;
    g_scope.write_index = 0;
    g_scope.post_count = 0;
}

/**
 * @brief 设置模式
 */
void Scope_SetMode(ScopeMode_t mode) {
    g_scope.mode = mode;
    g_scope.post_count = 0;
    g_scope.write_index = 0;
    // 如果是从停止切换回触发，可以在这里重置 write_index
}


/**
 * @brief 获取导出的数据起始索引
 * @details 触发停止后，数据在环形数组中的起始位置
 * @return 起始索引
 */
int Scope_GetReadStartIndex() {
    // 数据起始点 = 触发点 - x (PRE_TRIGGER_LEN)
    int start = g_scope.trigger_index - PRE_TRIGGER_LEN + 1;
    if (start < 0) {
        start += SCOPE_MAX_LENGTH;
    }
    return start;
}

void InvClark(CpwmDpwm_T* v){

	float OneDivVdc = 1.0f / v->Vdc;
	v->ValphaPu = (2 * v->Valpha) * OneDivVdc;
	v->VbetaPu  = (2 * v->Vbeta ) * OneDivVdc;

	v->VaPu = v->ValphaPu;
	v->VbPu = -0.5f * v->ValphaPu + 0.86603f * v->VbetaPu;
	v->VcPu = -0.5f * v->ValphaPu - 0.86603f * v->VbetaPu;

}


/*******************************************************************************************************************/
/*************************************************Init Function*****************************************************/
/*******************************************************************************************************************/

/**
 * @brief 高性能电流环初始化
 * @param
 * @param
 * @param
 */
void HighPerformanceCurrentLoopPIInit(HiProCurloopStuct_T* v)
{
    memset(v,0,sizeof(HiProCurloopStuct_T));

    v->MotPara.Flux         = CVDAD_FLUX;
    v->MotPara.LdApp        = CVDAD_LD;
    v->MotPara.LqApp        = CVDAD_LQ;
    v->MotPara.Rs           = CVDAD_RS;
    v->MotPara.LdInc        = v->MotPara.LdApp;
    v->MotPara.LqInc        = v->MotPara.LqApp;

    v->ID.Ra                = CVDAD_RA_D;
    v->IQ.Ra                = CVDAD_RA_Q;

    v->ID.Wn                = CVDAD_WN;
    v->ID.Kp                = v->MotPara.LdInc * v->ID.Wn;
    v->ID.Ki                = v->MotPara.Rs    * v->ID.Wn;
    v->ID.Ts                = TPWM;

    v->IQ.Wn                = v->ID.Wn;
    v->IQ.Kp                = v->MotPara.LqInc * v->IQ.Wn;
    v->IQ.Ki                = v->MotPara.Rs    * v->IQ.Wn;
    v->IQ.Ts                = TPWM;

}


#pragma CODE_SECTION(compensate_angle_to_cnt, ".TI.ramfunc");

#define TWO_PI         (2.0f * 3.14159265358979323846f)
#define ANGLE_SCALE    4096.0f   // 0~4095 对应 0~2π
#define ANGLE_MAX      4095

/**
 * @brief 同步电机角度发波相位补偿函数，输出归一化到 0~4095 的整数值
 *
 * 根据当前电角度和转速，预测经过补偿时间后的电角度，并转换为 12 位量化值。
 *
 * @param Ts        执行周期（秒），本函数未使用，保留扩展
 * @param Tcomp     补偿时间（秒），需补偿的总延迟（例如半个 PWM 周期 + 计算延迟）
 * @param We        当前电角速度（rad/s）
 * @param Theta     当前电角度（rad），建议范围 [0, 2π)
 * @return uint16_t 补偿后的目标电角度，范围 0~4095（对应 0~2π）
 */
uint32 compensate_angle_to_cnt(float Ts, float Tcomp, float We, float Theta)
{
    // 1. 相位预测
    float theta_rad = Theta + We * Tcomp;

    // 2. 归一化到 [0, 2π)
    theta_rad = fmodf(theta_rad, TWO_PI);
    if (theta_rad < 0.0f) {
        theta_rad += TWO_PI;
    }

    // 3. 弧度映射到 0~4095
    float cnt_f = (theta_rad / TWO_PI) * ANGLE_SCALE;
    uint16_t cnt = (uint16_t)(cnt_f + 0.5f);   // 四舍五入

    // 4. 防止浮点误差导致的越界
    if (cnt > ANGLE_MAX) cnt = ANGLE_MAX;
    // cnt 不可能小于 0，因为 theta_rad >= 0

    return cnt;
}


/**
 * @file variable_carrier_freq.c
 * @brief 变载频函数，用于DSP28335，根据转速计算带随机扰动的载频
 */


/**
 * @brief 计算最终载频
 * @param speed         当前转速（rpm）
 * @param speed_min     转速下限（rpm），对应最低载频
 * @param speed_max     转速上限（rpm），对应最高载频
 * @param freq_min      载频下限（Hz）
 * @param freq_max      载频上限（Hz）
 * @param random_tbl    随机数组，元素范围[-1.0f, 1.0f]
 * @param tbl_size      随机数组长度
 * @param p_idx         指向当前索引的指针，函数内自动更新并循环
 * @return 最终载频（Hz），限制在[freq_min, freq_max]内
 */


#define RAND_FREQ_RANGE     (0.1f)

static const float RANDOM_TABLE[] = {
                                     -0.34802242    ,
                                     0.567005026 ,
                                     -0.064093207    ,
                                     0.16911708  ,
                                     -0.272355211    ,
                                     0.243077655 ,
                                     -0.438653219    ,
                                     -0.203523735    ,
                                     0.149980929 ,
                                     0.166031927 ,
                                     -0.337036033    ,
                                     0.034586825 ,
                                     0.132036579 ,
                                     -0.007793923    ,
                                     -0.327674407    ,
                                     0.382335153 ,
                                     -0.164171226    ,
                                     0.082373887 ,
                                     -0.54488732 ,
                                     0.380387678 ,
                                     0.035127553 ,
                                     0.12026692  ,
                                     0.137908621 ,
                                     0.566617886 ,
                                     -0.064068909    ,
                                     0.058022216 ,
                                     -0.473107297    ,
                                     -0.29262426 ,
                                     0.504039702 ,
                                     0.409363232 ,
                                     -0.466105902    ,
                                     -0.245393005    ,
                                     0.207351938 ,
                                     0.225521758 ,
                                     0.365056592 ,
                                     -0.241480428    ,
                                     0.267433075 ,
                                     0.866278006 ,
                                     -0.391196189    ,
                                     0.623059232 ,
                                     0.046213609 ,
                                     0.258130378 ,
                                     0.471788492 ,
                                     -0.267064477    ,
                                     -0.124209078    ,
                                     -0.412623374    ,
                                     -0.685270438    ,
                                     -0.062057485    ,
                                     0.108568967 ,
                                     0.247217824 ,
                                     -0.013243254    ,
                                     0.109873156 ,
                                     0.419622488 ,
                                     0.048268303 ,
                                     -0.617603324    ,
                                     0.048052383 ,
                                     -0.165105945    ,
                                     -0.205946941    ,
                                     -0.321828356    ,
                                     0.013896323 ,
                                     -0.124568405    ,
                                     -0.181080548    ,
                                     0.127550243 ,
                                     -0.01530501 ,
                                     -0.167524217    ,
                                     -0.266538862    ,
                                     0.074224696 ,
                                     -0.471263324    ,
                                     -0.140257271    ,
                                     -0.314685917    ,
                                     0.00624269  ,
                                     -0.383740909    ,
                                     0.013764065 ,
                                     0.281724127 ,
                                     -0.058235557    ,
                                     -0.120066049    ,
                                     0.056965734 ,
                                     0.345479936 ,
                                     0.00788645  ,
                                     -0.34710132 ,
                                     0.431622394 ,
                                     0.24184431  ,
                                     0.12128644  ,
                                     0.760116006 ,
                                     -0.341657711    ,
                                     0.11488638  ,
                                     -0.195734936    ,
                                     0.334516132 ,
                                     -0.111852725    ,
                                     -0.436204008    ,

};

#define TBL_SIZE sizeof(RANDOM_TABLE)/sizeof(RANDOM_TABLE[0])

float VariableCarrierFreq(float speed,
                          float speed_min,
                          float speed_max,
                          float freq_min,
                          float freq_max)
{

    static uint16_t rand_idx = 0;

    static float base_freq;      // 基载频（无扰动）
    float random_val;     // 当前随机值
    float final_freq;

    //绝对值
    if(speed < 0.0f)
        speed = -speed;

    // 1. 限制转速范围，避免外推
//    if (speed < speed_min) speed = speed_min;
//    if (speed > speed_max) speed = speed_max;

//    // 2. 线性映射：转速高 -> 载频高（可根据实际需求修改映射关系）
//    //    公式：freq = freq_min + (speed - speed_min)/(speed_max - speed_min)*(freq_max - freq_min)
//    base_freq = freq_min + (speed - speed_min) / (speed_max - speed_min) * (freq_max - freq_min);

    if(speed < speed_min){
        base_freq = freq_min;
    }
    else if(speed > speed_max){
        base_freq = freq_max;
    }


    // 3. 获取随机扰动值（-1～1）
    random_val = RANDOM_TABLE[rand_idx];
    // 更新索引，循环使用数组
    rand_idx++;
    if (rand_idx >= TBL_SIZE) rand_idx = 0;

    // 4. 加入随机扰动：扰动幅度 = 当前基载频 * 0.05 * random_val
    final_freq = base_freq + RAND_FREQ_RANGE * base_freq * random_val;

    // 5. 最终限幅（防止扰动后超出允许范围）
    if (final_freq < ((1.0f - 2.0f * RAND_FREQ_RANGE) * freq_min)) final_freq = (1.0f - 2.0f * RAND_FREQ_RANGE) * freq_min;
    if (final_freq > ((1.0f + 2.0f * RAND_FREQ_RANGE) * freq_max)) final_freq = (1.0f + 2.0f * RAND_FREQ_RANGE) * freq_max;

    return final_freq;
}


/*
 * example:
static float  WeLpf = 0;
static float CtrlPeriodZ = 0;
static uint16 FreqInZ = 0;

WeLpf += (6.283f * CtrlPeriod * 20.0f) * (w_e - WeLpf);

FreqInZ = FreqIn;
CtrlPeriodZ = CtrlPeriod;

float freqTemp = 0.0f;
float RpmLpf = WeLpf * (15.0f/6.283f);
freqTemp =  VariableCarrierFreq(RpmLpf , 100.0f, 250.0f, 3000.0f, 10000.0f);
FreqIn = (uint16)freqTemp;
CtrlPeriod = 1.0f/((float32)FreqIn);


    float compTs = (1.0f * CtrlPeriodZ) + (0.5f * CtrlPeriod);

    io->th_m_Com_1point5 = compensate_angle_to_cnt( CtrlPeriod,compTs, WeForCurLoop, th_e * (6.283f/4096.0f));

*/

static void AutoFluxWeaken(HiProCurloopStuct_T* v ,float We,float Vdc,float Ts)
{

#if AFW_ENABLE

	static int AfwEnableRelay = 0;
	static float modRef = AFW_TH_MID;
    static int AfwCount = 0;

	//maybe need check mod ratio to calibrate the point of characteristic current
	float FluxDivLd = - CVDAD_FLUX/CVDAD_LD;


	//  10:1 == AFW_LOOP:CUR_LOOP
    AfwCount++;
    if(AfwCount >= AFW_PERIOD_TIMES){
    	AfwCount = 0;

#if AFW_TYPE == SLIDE_MODE

    	float MoEr = v->ID.Ref - FluxDivLd;
		float IsFwStepLength = sqrtf(v->IQ.Ref * v->IQ.Ref + MoEr * MoEr);
		if(IsFwStepLength < 1)
			IsFwStepLength = 1;
		if(v->AutoFluxWeakenPara.ModulationRatioAfw > AFW_TH_MID){
			if(v->AutoFluxWeakenPara.ModulationRatioAfw > AFW_TH_MAX){
				AfwEnableRelay = 1;
			}
			if(AfwEnableRelay){
				v->AutoFluxWeakenPara.PI_AFW.Err = 0.05;
			}
			else{
				v->AutoFluxWeakenPara.PI_AFW.Err = 0;
			}
		}
		else if(v->AutoFluxWeakenPara.ModulationRatioAfw < AFW_TH_MIN){
			AfwEnableRelay = 0;
			v->AutoFluxWeakenPara.PI_AFW.Err = -0.02;
		}
		else{
			v->AutoFluxWeakenPara.PI_AFW.Err = 0;
		}
		v->AutoFluxWeakenPara.PI_AFW.Kp  = 0;
		v->AutoFluxWeakenPara.PI_AFW.Ki  = v->ID.Wn * 0.005f;
		v->AutoFluxWeakenPara.PI_AFW.Ts  = Ts * AFW_PERIOD_TIMES;
		v->AutoFluxWeakenPara.PI_AFW.Min = 0;
		v->AutoFluxWeakenPara.PI_AFW.Max = 1.0f;
		v->AutoFluxWeakenPara.AutoFluxWeakenId = PI_INC(&v->AutoFluxWeakenPara.PI_AFW);

		//Similar Triangle Allocation
		v->ID.RefFinal = (v->ID.Ref) - (MoEr * v->AutoFluxWeakenPara.AutoFluxWeakenId);
		v->IQ.RefFinal = (v->IQ.Ref) * (1.0f - v->AutoFluxWeakenPara.AutoFluxWeakenId);

#elif AFW_TYPE == PI_MODE

    	float MoEr = v->ID.Ref - FluxDivLd;

		v->AutoFluxWeakenPara.PI_AFW.Err = v->AutoFluxWeakenPara.ModulationRatioAfw - modRef;
		v->AutoFluxWeakenPara.PI_AFW.Err = LIMIT_VAL(v->AutoFluxWeakenPara.PI_AFW.Err, -0.05f, 0.05f);
		v->AutoFluxWeakenPara.PI_AFW.Ki  = v->ID.Wn * 0.005f;
		v->AutoFluxWeakenPara.PI_AFW.Kp  = v->AutoFluxWeakenPara.PI_AFW.Ki * 2.0f / v->ID.Wn;
		v->AutoFluxWeakenPara.PI_AFW.Ts  = Ts * AFW_PERIOD_TIMES;
		v->AutoFluxWeakenPara.PI_AFW.Min = 0;
		v->AutoFluxWeakenPara.PI_AFW.Max = 1.0f;
		v->AutoFluxWeakenPara.AutoFluxWeakenId = PI_INC(&v->AutoFluxWeakenPara.PI_AFW);

		//Similar Triangle Allocation
		v->ID.RefFinal = (v->ID.Ref) - (MoEr * v->AutoFluxWeakenPara.AutoFluxWeakenId);
		v->IQ.RefFinal = (v->IQ.Ref) * (1.0f - v->AutoFluxWeakenPara.AutoFluxWeakenId);

#elif AFW_TYPE == IS_ALLOCATION

		//the first section remains Is unchanged
		//the second section moves to the center of the characteristic current
		float IsMax = sqrtf(v->ID.Ref * v->ID.Ref + v->IQ.Ref * v->IQ.Ref);

		v->AutoFluxWeakenPara.PI_AFW.Err = v->AutoFluxWeakenPara.ModulationRatioAfw - modRef;
		v->AutoFluxWeakenPara.PI_AFW.Err = LIMIT_VAL(v->AutoFluxWeakenPara.PI_AFW.Err, -0.05f, 0.05f);
		v->AutoFluxWeakenPara.PI_AFW.Ki  = v->ID.Wn * 0.005f;
		v->AutoFluxWeakenPara.PI_AFW.Kp  = v->AutoFluxWeakenPara.PI_AFW.Ki * 2.0f / v->ID.Wn;
		v->AutoFluxWeakenPara.PI_AFW.Ts  = Ts * AFW_PERIOD_TIMES;

		//when iq cmd is very low ,then keep IqAlloctionK is 1,accelerate the process of convergence
		if(fabsf(v->IQ.Ref) > 1)
			v->AutoFluxWeakenPara.PI_AFW.Min = 0;
		else
			v->AutoFluxWeakenPara.PI_AFW.Min = 1;

		v->AutoFluxWeakenPara.PI_AFW.Max = 2;
		v->AutoFluxWeakenPara.AutoFluxWeakenId = PI_INC(&v->AutoFluxWeakenPara.PI_AFW);

		float IqAlloctionK = LIMIT_VAL(v->AutoFluxWeakenPara.AutoFluxWeakenId    , 0, 1);
		float IdAlloctionK = LIMIT_VAL((v->AutoFluxWeakenPara.AutoFluxWeakenId - 1), 0, 1);


		//IsHold -> Flux/Ld
		v->IQ.RefFinal = (v->IQ.Ref) * (1.0f - IqAlloctionK);
		float IdRefIsLimit = - sqrt((IsMax * IsMax) - (v->IQ.RefFinal * v->IQ.RefFinal));
		float tempMoEr = IdRefIsLimit - FluxDivLd;

		v->ID.RefFinal = IdRefIsLimit - (tempMoEr * IdAlloctionK);

#endif

    }

#else

    v->ID.RefFinal = v->ID.Ref;
    v->IQ.RefFinal = v->IQ.Ref;

#endif

}


// 实例化一个全局的辨识控制器
InverterNonlinearId_t InvIdCtrl;
float InverterNonlinearData[INVERTER_NONLINEAR_MAX] = {0};

int StartOfInvNonIdy = 0;


/**
 * @brief 初始化辨识器 (在开启中断前调用)
 * @param ctrl      辨识器结构体指针
 * @param u_err_buf 用于存放结果的外部数组
 * @param buf_len   数组长度
 */
void Inverter_Id_Init(InverterNonlinearId_t *ctrl, float *u_err_buf, uint32_t buf_len, float i_base, float I_max, float Rs)
{
    ctrl->state = INV_ID_STATE_IDLE;
    ctrl->step_m = 1;                     // 从 m=1 开始
    ctrl->wait_tick = 0;
    ctrl->wait_cycles_max = 30;           // 对应论文图3-7中的20个控制周期 (10kHz下为2ms)

    ctrl->i_base = i_base;
    ctrl->I_max = I_max;
    ctrl->Rs = Rs;

    ctrl->id_cmd_out = 0.0f;
    ctrl->ud_star_sum = 0.0f;
    ctrl->ud_avg_count = 0;

    ctrl->u_err_arr = u_err_buf;
    ctrl->arr_length = buf_len;

    // 根据论文初始化假设：0点和ibase点的误差近似为0
    if(buf_len > 1) {
        ctrl->u_err_arr[0] = 0.0f;
        ctrl->u_err_arr[1] = 0.0f;
    }
}

/**
 * @brief 启动辨识过程 (由外部触发，如串口指令或按键)
 */
void Inverter_Id_Start(InverterNonlinearId_t *ctrl)
{
    if (ctrl->state == INV_ID_STATE_IDLE || ctrl->state == INV_ID_STATE_DONE) {
        ctrl->step_m = 1;
        ctrl->wait_tick = 0;
        ctrl->id_cmd_out = ctrl->i_base; // 输出第一步的电流指令
        ctrl->state = INV_ID_STATE_WAITING;
    }
}

/**
 * @brief 辨识算法核心步进函数
 * @note  **必须**被放在 10kHz 中断 (如 ADC 中断或 PWM 中断) 中实时调用！
 * @param ctrl         辨识器结构体指针
 * @param ud_star_in   当前控制周期 D轴PI控制器 的输出电压指令 (ud*)
 * @return 0: 未完成或未运行;  1: 辨识刚刚完成
 */
uint8 Inverter_Id_ISR_Tick(InverterNonlinearId_t *ctrl, float ud_star_in)
{
    // 如果不在运行状态，直接返回，指令保持为0
    if (ctrl->state != INV_ID_STATE_WAITING) {
        if (ctrl->state == INV_ID_STATE_DONE) {
            ctrl->id_cmd_out = 0.0f; // 辨识结束后，强行关闭注入电流
        }
        return 0;
    }

    ctrl->wait_tick++;

    // 优化：在等待的前10个周期，电流处于动态响应阶段，不采样。
    // 在后10个周期，电流达到稳态，对电压指令 ud* 进行累加，用于求平均值滤除高频噪声。
    if (ctrl->wait_tick > (ctrl->wait_cycles_max / 2)) {
        ctrl->ud_star_sum += ud_star_in;
        ctrl->ud_avg_count++;
    }

    // 达到了20个周期的稳态时间，执行 论文图3-7 的计算步骤
    if (ctrl->wait_tick >= ctrl->wait_cycles_max)
    {
        uint32_t m = ctrl->step_m;

        // 安全保护：防止数组越界
        if (m >= ctrl->arr_length) {
            ctrl->state = INV_ID_STATE_ERROR;
            ctrl->id_cmd_out = 0.0f;
            return 0;
        }

        // 计算当前步平均电压指令
        float ud_star_avg = ctrl->ud_star_sum / (float)ctrl->ud_avg_count;

        // --- 开始解算式 (3-17) 和 (3-18) ---
        uint32_t M = (m - 1) / 2;       // 向下取整
        float m_half = (float)m * 0.5f;

        // 计算插值系数
        float coeff_1 = (float)(M + 1) - m_half;
        float coeff_2 = m_half - (float)M;

        // (3-17) 线性插值计算半步长误差 u_err(m*ibase/2)
        float u_err_half = coeff_1 * ctrl->u_err_arr[M] + coeff_2 * ctrl->u_err_arr[M + 1];

        // (3-18) 解算当前步长的误差
        float voltage_drop = (float)m * ctrl->Rs * ctrl->i_base;
        ctrl->u_err_arr[m] = 1.5f * (ud_star_avg - voltage_drop) - u_err_half;

        // --- 准备进入下一个阶梯 ---
        ctrl->step_m++;
        float next_current_cmd = (float)ctrl->step_m * ctrl->i_base;

        if (next_current_cmd > ctrl->I_max) {
            // 所有电流台阶辨识完毕
            ctrl->state = INV_ID_STATE_DONE;
            ctrl->id_cmd_out = 0.0f;     // 将电流指令归零
            return 1;                    // 返回 1 通知外部主循环辨识完成
        } else {
            // 继续下一个台阶
            ctrl->id_cmd_out = next_current_cmd;

            // 清空计数器和累加器，准备下一个20周期的统计
            ctrl->wait_tick = 0;
            ctrl->ud_star_sum = 0.0f;
            ctrl->ud_avg_count = 0;
        }
    }

    return 0;
}


void InvLUT_Init(InvErrorLUT_t *lut,const float *t_low, const float *t_high, uint32_t len,float v_low, float v_high, float ibase)
{
    lut->table_vlow = t_low;
    lut->table_vhigh = t_high;
    lut->table_length = len;

    lut->vbus_low = v_low;
    lut->vbus_high = v_high;
    lut->i_base = ibase;

    // 预计算倒数：把耗时的除法转换为乘法
    if (ibase > 0.0f) {
        lut->inv_i_base = 1.0f / ibase;
    } else {
        lut->inv_i_base = 0.0f;
    }

    if ((v_high - v_low) > 0.1f) { // 防止除以0
        lut->inv_vbus_diff = 1.0f / (v_high - v_low);
    } else {
        lut->inv_vbus_diff = 0.0f;
    }
}

/**
 * @brief  [核心] 获取逆变器误差补偿电压 (双线性插值)
 * @note   极其注重性能，适合放入 10kHz~20kHz FOC 中断内执行
 * @param  lut          配置好的查表结构体
 * @param  i_in         当前相电流输入 (如 a相电流 ia)
 * @param  vbus_actual  当前采样的实际母线电压
 * @retval 补偿电压值 (直接加到该相的电压指令上)
 */
float InvLUT_GetCompensation(InvErrorLUT_t *lut, float i_in, float vbus_actual)
{
    // 1. 处理奇函数对称性 (论文提到电压误差随电流增加为奇函数)
    // 只需要拿绝对值去查表，最后再加上符号
    float i_abs = i_in;
    float sign = 1.0f;
    if (i_in < 0.0f) {
        i_abs = -i_in;
        sign = -1.0f;
    }

    // ================== 第 1 步: 电流维度的查表与插值 ==================

    // 巧妙利用浮点转整型特性提取 "商(索引)" 和 "余数(插值权重)"，避免使用 fmod 运算
    float f_idx = i_abs * lut->inv_i_base;  // 相当于 i_abs / i_base
    uint32_t idx = (uint32_t)f_idx;         // 向下取整获取数组索引
    float weight_i = f_idx - (float)idx;    // 获取小数部分(0.0~1.0)，完美等效于(对ibase取模 / ibase)

    // 数组边界安全保护：限制最大索引，防止 idx+1 越界引发 HardFault
    if (idx >= lut->table_length - 1) {
        idx = lut->table_length - 2;
        weight_i = 1.0f; // 如果电流超限，将权重强制设为 1，相当于饱和输出表中的最后一个值
    }

    // 查表并对低压表、高压表分别进行电流维度的两点线性拟合
    // err = table[idx] + 权重 * (table[idx+1] - table[idx])
    float err_at_vlow = lut->table_vlow[idx] +
                        weight_i * (lut->table_vlow[idx + 1] - lut->table_vlow[idx]);

    float err_at_vhigh = lut->table_vhigh[idx] +
                         weight_i * (lut->table_vhigh[idx + 1] - lut->table_vhigh[idx]);

    // ================== 第 2 步: 电压维度的插值拟合 ==================

    // 限制母线电压边界，防止外推造成过补偿
    float v_clamp = vbus_actual;
    if (v_clamp < lut->vbus_low) v_clamp = lut->vbus_low;
    if (v_clamp > lut->vbus_high) v_clamp = lut->vbus_high;

    // 计算母线电压处于高低电压之间的权重比例 (0.0 ~ 1.0)
    float weight_v = (v_clamp - lut->vbus_low) * lut->inv_vbus_diff;

    // 对之前得到的两个误差电压，再根据母线电压进行一次两点线性拟合
    float err_final = err_at_vlow + weight_v * (err_at_vhigh - err_at_vlow);

    // 恢复符号后返回
    return sign * err_final;
}



/**
 * @brief 根据电流矢量幅值 Is（带符号）查 MTPA 表，得到 Id、Iq 指令
 * @param Is    输入电流幅值 (A)，可正可负
 * @param IdCmd 输出 d 轴电流指令
 * @param IqCmd 输出 q 轴电流指令
 */
void CalibrationForMtpa_Fw_Mtpv(float IdCmdRaw,float IqCmdRaw, float* IdCmd, float* IqCmd)
{
	float Is = 0.0f;
	if(IqCmdRaw > 0.0f)
		Is = sqrtf(IdCmdRaw * IdCmdRaw + IqCmdRaw * IqCmdRaw);
	else
		Is = -sqrtf(IdCmdRaw * IdCmdRaw + IqCmdRaw * IqCmdRaw);

    if (IdCmd == NULL || IqCmd == NULL) return;
    if (mtpaTableSize == 0) {
        *IdCmd = 0.0f;
        *IqCmd = 0.0f;
        return;
    }

    // 超出最小范围（负方向）→ 用第一个点等比例缩放
    if (Is <= mtpaTable[0].Is) {
        float scale = Is / mtpaTable[0].Is;   // 注意 mtpaTable[0].Is 为负，scale 为正
        *IdCmd = mtpaTable[0].Id * scale;
        *IqCmd = mtpaTable[0].Iq * scale;
        return;
    }

    // 超出最大范围（正方向）→ 用最后一个点等比例缩放
    if (Is >= mtpaTable[mtpaTableSize - 1].Is) {
        float scale = Is / mtpaTable[mtpaTableSize - 1].Is;
        *IdCmd = mtpaTable[mtpaTableSize - 1].Id * scale;
        *IqCmd = mtpaTable[mtpaTableSize - 1].Iq * scale;
        return;
    }

    // 线性查找插值区间（表格已按 Is 升序）
    int i = 0;
    while (i < mtpaTableSize - 1 && Is > mtpaTable[i + 1].Is) {
        i++;
    }
    float t = (Is - mtpaTable[i].Is) / (mtpaTable[i + 1].Is - mtpaTable[i].Is);
    *IdCmd = mtpaTable[i].Id + t * (mtpaTable[i + 1].Id - mtpaTable[i].Id);
    *IqCmd = mtpaTable[i].Iq + t * (mtpaTable[i + 1].Iq - mtpaTable[i].Iq);
}




// ==========================================
// 1. 数据结构定义与宏配置
// ==========================================
#define SPEED_INTERVAL      500.0f
#define SPEED_INTERVAL_INV  0.002f        // 1/500
#define SPEED_N             12
#define SPEED_MAX           2250.0f
#define SPEED_POINTS        (SPEED_N + 2) // 转速点数: 6点 (作为横轴的列)
#define TORQUE_POINTS       21            // 扭矩点数: 11点 (作为纵轴的行，从 +Max 到 -Max)

// 存储优化：放大10倍存入 int16_t (节省50% Flash空间)
#define SCALE_FACTOR        10.0f
#define SCALE_INV           0.1f
#define VAL(x)              ((int16_t)((x) * SCALE_FACTOR))

typedef struct {
    int16_t id;
    int16_t iq;
} IdIq_LUT_t;

typedef struct {
    float id;
    float iq;
} IdIq_t;

typedef struct {
    float min_torque; // 极限负扭矩 (即 -Max)
    float max_torque; // 极限正扭矩 (即 +Max)
} TorqueLimit_t;

// ==========================================
// 2. 表格数据存放 (存储在Flash中)
// ==========================================

// [表A]：转速对应的极限扭矩表
// 这里的下标对应转速列 (0, 500, 1000, 1500, 2000, 2250)
const TorqueLimit_t limit_lut[SPEED_POINTS] = {
    {-50.0f, 50.0f},  // 0 RPM
    {-50.0f, 50.0f},  // 500 RPM
    {-40.0f, 40.0f},  // 1000 RPM
    {-30.0f, 30.0f},  // 1500 RPM
    {-25.0f, 25.0f},  // 2000 RPM
    {-20.0f, 20.0f}   // 2250 RPM
};

// [表B]：核心 Id/Iq 查表数据 (行：扭矩 +Max 到 -Max，列：转速 0 到 2250)
const IdIq_LUT_t motor_lut[TORQUE_POINTS][SPEED_POINTS] = {
    // -------------------------------------------------------------------------------------------------
    // 横轴(列)转速:   0 RPM        500 RPM      1000 RPM     1500 RPM     2000 RPM     2250 RPM
    // -------------------------------------------------------------------------------------------------
    // 行0: +Max (100% 正向驱动扭矩)
		{	{VAL(0.0), VAL(100.0)},	{VAL(-3.9), VAL(99.9)},	{VAL(-13.6), VAL(99.1)},	{VAL(-23.2), VAL(97.3)},	{VAL(-32.6), VAL(94.5)},	{VAL(-41.7), VAL(90.9)},	{VAL(-50.3), VAL(86.4)},	{VAL(-58.5), VAL(81.1)},	{VAL(-66.2), VAL(75.0)},	{VAL(-73.2), VAL(68.2)},	{VAL(-79.5), VAL(60.7)},	{VAL(-82.9), VAL(55.9)},	},
		{	{VAL(0.0), VAL(90.0)},	{VAL(-3.5), VAL(89.9)},	{VAL(-12.2), VAL(89.2)},	{VAL(-20.9), VAL(87.5)},	{VAL(-29.3), VAL(85.1)},	{VAL(-37.5), VAL(81.8)},	{VAL(-45.3), VAL(77.8)},	{VAL(-52.7), VAL(73.0)},	{VAL(-59.6), VAL(67.5)},	{VAL(-65.9), VAL(61.3)},	{VAL(-71.5), VAL(54.6)},	{VAL(-74.6), VAL(50.3)},	},
		{	{VAL(0.0), VAL(80.0)},	{VAL(-3.1), VAL(79.9)},	{VAL(-10.9), VAL(79.3)},	{VAL(-18.6), VAL(77.8)},	{VAL(-26.1), VAL(75.6)},	{VAL(-33.3), VAL(72.7)},	{VAL(-40.3), VAL(69.1)},	{VAL(-46.8), VAL(64.9)},	{VAL(-52.9), VAL(60.0)},	{VAL(-58.5), VAL(54.5)},	{VAL(-63.6), VAL(48.5)},	{VAL(-66.3), VAL(44.7)},	},
		{	{VAL(0.0), VAL(70.0)},	{VAL(-2.7), VAL(69.9)},	{VAL(-9.5), VAL(69.4)},	{VAL(-16.2), VAL(68.1)},	{VAL(-22.8), VAL(66.2)},	{VAL(-29.2), VAL(63.6)},	{VAL(-35.2), VAL(60.5)},	{VAL(-41.0), VAL(56.8)},	{VAL(-46.3), VAL(52.5)},	{VAL(-51.2), VAL(47.7)},	{VAL(-55.6), VAL(42.5)},	{VAL(-58.0), VAL(39.1)},	},
		{	{VAL(0.0), VAL(60.0)},	{VAL(-2.3), VAL(60.0)},	{VAL(-8.2), VAL(59.4)},	{VAL(-13.9), VAL(58.4)},	{VAL(-19.6), VAL(56.7)},	{VAL(-25.0), VAL(54.5)},	{VAL(-30.2), VAL(51.8)},	{VAL(-35.1), VAL(48.6)},	{VAL(-39.7), VAL(45.0)},	{VAL(-43.9), VAL(40.9)},	{VAL(-47.7), VAL(36.4)},	{VAL(-49.7), VAL(33.6)},	},
		{	{VAL(0.0), VAL(50.0)},	{VAL(-1.9), VAL(50.0)},	{VAL(-6.8), VAL(49.5)},	{VAL(-11.6), VAL(48.6)},	{VAL(-16.3), VAL(47.3)},	{VAL(-20.8), VAL(45.5)},	{VAL(-25.2), VAL(43.2)},	{VAL(-29.3), VAL(40.5)},	{VAL(-33.1), VAL(37.5)},	{VAL(-36.6), VAL(34.1)},	{VAL(-39.7), VAL(30.3)},	{VAL(-41.5), VAL(28.0)},	},
		{	{VAL(0.0), VAL(40.0)},	{VAL(-1.5), VAL(40.0)},	{VAL(-5.4), VAL(39.6)},	{VAL(-9.3), VAL(38.9)},	{VAL(-13.0), VAL(37.8)},	{VAL(-16.7), VAL(36.4)},	{VAL(-20.1), VAL(34.6)},	{VAL(-23.4), VAL(32.4)},	{VAL(-26.5), VAL(30.0)},	{VAL(-29.3), VAL(27.3)},	{VAL(-31.8), VAL(24.3)},	{VAL(-33.2), VAL(22.4)},	},
		{	{VAL(0.0), VAL(30.0)},	{VAL(-1.2), VAL(30.0)},	{VAL(-4.1), VAL(29.7)},	{VAL(-7.0), VAL(29.2)},	{VAL(-9.8), VAL(28.4)},	{VAL(-12.5), VAL(27.3)},	{VAL(-15.1), VAL(25.9)},	{VAL(-17.6), VAL(24.3)},	{VAL(-19.9), VAL(22.5)},	{VAL(-22.0), VAL(20.4)},	{VAL(-23.8), VAL(18.2)},	{VAL(-24.9), VAL(16.8)},	},
		{	{VAL(0.0), VAL(20.0)},	{VAL(-0.8), VAL(20.0)},	{VAL(-2.7), VAL(19.8)},	{VAL(-4.6), VAL(19.5)},	{VAL(-6.5), VAL(18.9)},	{VAL(-8.3), VAL(18.2)},	{VAL(-10.1), VAL(17.3)},	{VAL(-11.7), VAL(16.2)},	{VAL(-13.2), VAL(15.0)},	{VAL(-14.6), VAL(13.6)},	{VAL(-15.9), VAL(12.1)},	{VAL(-16.6), VAL(11.2)},	},
		{	{VAL(0.0), VAL(10.0)},	{VAL(-0.4), VAL(10.0)},	{VAL(-1.4), VAL(9.9)},	{VAL(-2.3), VAL(9.7)},	{VAL(-3.3), VAL(9.5)},	{VAL(-4.2), VAL(9.1)},	{VAL(-5.0), VAL(8.6)},	{VAL(-5.9), VAL(8.1)},	{VAL(-6.6), VAL(7.5)},	{VAL(-7.3), VAL(6.8)},	{VAL(-7.9), VAL(6.1)},	{VAL(-8.3), VAL(5.6)},	},
		{	{VAL(0.0), VAL(0.0)},	{VAL(0.0), VAL(0.0)},	{VAL(0.0), VAL(0.0)},	{VAL(0.0), VAL(0.0)},	{VAL(0.0), VAL(0.0)},	{VAL(0.0), VAL(0.0)},	{VAL(0.0), VAL(0.0)},	{VAL(0.0), VAL(0.0)},	{VAL(0.0), VAL(0.0)},	{VAL(0.0), VAL(0.0)},	{VAL(0.0), VAL(0.0)},	{VAL(0.0), VAL(0.0)},	},
		{	{VAL(0.0), VAL(-10.0)},	{VAL(-0.4), VAL(10.0)},	{VAL(-1.4), VAL(9.9)},	{VAL(-2.3), VAL(9.7)},	{VAL(-3.3), VAL(9.5)},	{VAL(-4.2), VAL(9.1)},	{VAL(-5.0), VAL(8.6)},	{VAL(-5.9), VAL(8.1)},	{VAL(-6.6), VAL(7.5)},	{VAL(-7.3), VAL(6.8)},	{VAL(-7.9), VAL(6.1)},	{VAL(-8.3), VAL(5.6)},	},
		{	{VAL(0.0), VAL(-20.0)},	{VAL(-0.8), VAL(20.0)},	{VAL(-2.7), VAL(19.8)},	{VAL(-4.6), VAL(19.5)},	{VAL(-6.5), VAL(18.9)},	{VAL(-8.3), VAL(18.2)},	{VAL(-10.1), VAL(17.3)},	{VAL(-11.7), VAL(16.2)},	{VAL(-13.2), VAL(15.0)},	{VAL(-14.6), VAL(13.6)},	{VAL(-15.9), VAL(12.1)},	{VAL(-16.6), VAL(11.2)},	},
		{	{VAL(0.0), VAL(-30.0)},	{VAL(-1.2), VAL(30.0)},	{VAL(-4.1), VAL(29.7)},	{VAL(-7.0), VAL(29.2)},	{VAL(-9.8), VAL(28.4)},	{VAL(-12.5), VAL(27.3)},	{VAL(-15.1), VAL(25.9)},	{VAL(-17.6), VAL(24.3)},	{VAL(-19.9), VAL(22.5)},	{VAL(-22.0), VAL(20.4)},	{VAL(-23.8), VAL(18.2)},	{VAL(-24.9), VAL(16.8)},	},
		{	{VAL(0.0), VAL(-40.0)},	{VAL(-1.5), VAL(40.0)},	{VAL(-5.4), VAL(39.6)},	{VAL(-9.3), VAL(38.9)},	{VAL(-13.0), VAL(37.8)},	{VAL(-16.7), VAL(36.4)},	{VAL(-20.1), VAL(34.6)},	{VAL(-23.4), VAL(32.4)},	{VAL(-26.5), VAL(30.0)},	{VAL(-29.3), VAL(27.3)},	{VAL(-31.8), VAL(24.3)},	{VAL(-33.2), VAL(22.4)},	},
		{	{VAL(0.0), VAL(-50.0)},	{VAL(-1.9), VAL(50.0)},	{VAL(-6.8), VAL(49.5)},	{VAL(-11.6), VAL(48.6)},	{VAL(-16.3), VAL(47.3)},	{VAL(-20.8), VAL(45.5)},	{VAL(-25.2), VAL(43.2)},	{VAL(-29.3), VAL(40.5)},	{VAL(-33.1), VAL(37.5)},	{VAL(-36.6), VAL(34.1)},	{VAL(-39.7), VAL(30.3)},	{VAL(-41.5), VAL(28.0)},	},
		{	{VAL(0.0), VAL(-60.0)},	{VAL(-2.3), VAL(60.0)},	{VAL(-8.2), VAL(59.4)},	{VAL(-13.9), VAL(58.4)},	{VAL(-19.6), VAL(56.7)},	{VAL(-25.0), VAL(54.5)},	{VAL(-30.2), VAL(51.8)},	{VAL(-35.1), VAL(48.6)},	{VAL(-39.7), VAL(45.0)},	{VAL(-43.9), VAL(40.9)},	{VAL(-47.7), VAL(36.4)},	{VAL(-49.7), VAL(33.6)},	},
		{	{VAL(0.0), VAL(-70.0)},	{VAL(-2.7), VAL(69.9)},	{VAL(-9.5), VAL(69.4)},	{VAL(-16.2), VAL(68.1)},	{VAL(-22.8), VAL(66.2)},	{VAL(-29.2), VAL(63.6)},	{VAL(-35.2), VAL(60.5)},	{VAL(-41.0), VAL(56.8)},	{VAL(-46.3), VAL(52.5)},	{VAL(-51.2), VAL(47.7)},	{VAL(-55.6), VAL(42.5)},	{VAL(-58.0), VAL(39.1)},	},
		{	{VAL(0.0), VAL(-80.0)},	{VAL(-3.1), VAL(79.9)},	{VAL(-10.9), VAL(79.3)},	{VAL(-18.6), VAL(77.8)},	{VAL(-26.1), VAL(75.6)},	{VAL(-33.3), VAL(72.7)},	{VAL(-40.3), VAL(69.1)},	{VAL(-46.8), VAL(64.9)},	{VAL(-52.9), VAL(60.0)},	{VAL(-58.5), VAL(54.5)},	{VAL(-63.6), VAL(48.5)},	{VAL(-66.3), VAL(44.7)},	},
		{	{VAL(0.0), VAL(-90.0)},	{VAL(-3.5), VAL(89.9)},	{VAL(-12.2), VAL(89.2)},	{VAL(-20.9), VAL(87.5)},	{VAL(-29.3), VAL(85.1)},	{VAL(-37.5), VAL(81.8)},	{VAL(-45.3), VAL(77.8)},	{VAL(-52.7), VAL(73.0)},	{VAL(-59.6), VAL(67.5)},	{VAL(-65.9), VAL(61.3)},	{VAL(-71.5), VAL(54.6)},	{VAL(-74.6), VAL(50.3)},	},
		{	{VAL(0.0), VAL(-100.0)},	{VAL(-3.9), VAL(99.9)},	{VAL(-13.6), VAL(99.1)},	{VAL(-23.2), VAL(97.3)},	{VAL(-32.6), VAL(94.5)},	{VAL(-41.7), VAL(90.9)},	{VAL(-50.3), VAL(86.4)},	{VAL(-58.5), VAL(81.1)},	{VAL(-66.2), VAL(75.0)},	{VAL(-73.2), VAL(68.2)},	{VAL(-79.5), VAL(60.7)},	{VAL(-82.9), VAL(55.9)},	},

};

// ==========================================
// 3. 查表与双线性插补算法
// ==========================================
IdIq_t get_target_id_iq(float input_speed, float input_torque) {
    IdIq_t result = {0.0f, 0.0f};

    // 1. 转速取绝对值
    float speed = fabsf(input_speed);

    int s_idx = 0;       // 转速索引 (对应矩阵的列)
    float s_frac = 0.0f;

    // 2. 计算横轴 (转速) 的索引和插补权重
    if (speed <= 0.0f) {
        s_idx = 0;
        s_frac = 0.0f;
    } else if (speed >= SPEED_MAX) {
        s_idx = SPEED_POINTS - 2;
        s_frac = 1.0f;
    } else {
        s_idx = (int)(speed * SPEED_INTERVAL_INV);
        if (s_idx >= SPEED_N) {
            s_idx = SPEED_N;
            float last_interval = SPEED_MAX - (SPEED_N * SPEED_INTERVAL);
            s_frac = (speed - (SPEED_N * SPEED_INTERVAL)) / last_interval;
        } else {
            s_frac = (speed - s_idx * SPEED_INTERVAL) * SPEED_INTERVAL_INV;
        }
    }

    // 3. 计算当前转速下的准确 Min 和 Max 扭矩极限
    float min_tq = limit_lut[s_idx].min_torque + s_frac * (limit_lut[s_idx + 1].min_torque - limit_lut[s_idx].min_torque);
    float max_tq = limit_lut[s_idx].max_torque + s_frac * (limit_lut[s_idx + 1].max_torque - limit_lut[s_idx].max_torque);

    // 4. 关键修改：计算纵轴 (扭矩) 的百分比权重
    // 规定：索引0为 +Max，索引10为 -Max。
    // 计算公式：用 max_tq 减去 input_torque。如果输入等于 max_tq，(max-input) 为0，映射到第0行。
    float tq_range = max_tq - min_tq;
    if (tq_range < 0.01f) tq_range = 0.01f; // 防御除零

    float t_pct = ((max_tq - input_torque) / tq_range) * 10.0f;

    int t_idx = 0;       // 扭矩索引 (对应矩阵的行)
    float t_frac = 0.0f;

    // 5. 限制行索引不越界
    if (t_pct <= 0.0f) {
        t_idx = 0;             // 大于等于正极限，锁定在最顶部的 0 行
        t_frac = 0.0f;
    } else if (t_pct >= 10.0f) {
        t_idx = TORQUE_POINTS - 2; // 小于等于负极限，锁定在底部
        t_frac = 1.0f;
    } else {
        t_idx = (int)t_pct;
        t_frac = t_pct - (float)t_idx;
    }

    // 6. 进行 2D 双线性插值
    // 注意二维数组访问顺序为 motor_lut[行_扭矩][列_转速]
    float p_t0_s0_id = (float)motor_lut[t_idx][s_idx].id;         // 左上 (大正扭矩，低速)
    float p_t0_s1_id = (float)motor_lut[t_idx][s_idx + 1].id;     // 右上 (大正扭矩，高速)
    float p_t1_s0_id = (float)motor_lut[t_idx + 1][s_idx].id;     // 左下 (扭矩偏负方向，低速)
    float p_t1_s1_id = (float)motor_lut[t_idx + 1][s_idx + 1].id; // 右下 (扭矩偏负方向，高速)

    float p_t0_s0_iq = (float)motor_lut[t_idx][s_idx].iq;
    float p_t0_s1_iq = (float)motor_lut[t_idx][s_idx + 1].iq;
    float p_t1_s0_iq = (float)motor_lut[t_idx + 1][s_idx].iq;
    float p_t1_s1_iq = (float)motor_lut[t_idx + 1][s_idx + 1].iq;

    // 先在 X轴（横轴-转速列）方向插补出两个中间变量
    float id_t0 = p_t0_s0_id + s_frac * (p_t0_s1_id - p_t0_s0_id); // 上面一行的插补值
    float iq_t0 = p_t0_s0_iq + s_frac * (p_t0_s1_iq - p_t0_s0_iq);

    float id_t1 = p_t1_s0_id + s_frac * (p_t1_s1_id - p_t1_s0_id); // 下面一行的插补值
    float iq_t1 = p_t1_s0_iq + s_frac * (p_t1_s1_iq - p_t1_s0_iq);

    // 再在 Y轴（纵轴-扭矩行）方向合并，最后乘以 0.1f 还原真实数值
    result.id = (id_t0 + t_frac * (id_t1 - id_t0)) * SCALE_INV;
    result.iq = (iq_t0 + t_frac * (iq_t1 - iq_t0)) * SCALE_INV;

    return result;
}





/**
 * @brief 高性能电流环（带宽阻尼自适应-混合解耦-有源阻尼-可选过调制模式-主动弱磁）
 * vdc we 的截止频率 不宜太低 保证截止在电流环的带宽附近即可
 * Ts 需要确认好生效时间 变载频会用到
 */
void HighPerformanceCurrentLoopPI(HiProCurloopStuct_T* v ,float We,float Vdc,float Ts)
{

    //PARAM UPDATE
    {
		//For The cut-off frequency should not be too low
		//keep it higher than current loop bandwidth for response like 200-400hz
        v->MotPara.We           = We;
        v->InvPara.Vbus         = Vdc;
        if(v->InvPara.Vbus < 1.0f)
            v->InvPara.Vbus = 1.0f;

        //calculate the saturation inductance
        float iqabs = fabsf(v->IQ.Fdb);
        float LqIncTemp = LQ_INC_COMP(iqabs);
        LqIncTemp = LIMIT_VAL(LqIncTemp, 0.3 * CVDAD_LQ, 1.0 *CVDAD_LQ);

        float idabs = fabsf(v->ID.Fdb);
		float LdIncTemp = LD_INC_COMP(idabs);
		LdIncTemp = LIMIT_VAL(LdIncTemp, 0.3 * CVDAD_LD, 1.0 * CVDAD_LD);

        //Only Compensate LqInc
        v->MotPara.LdInc		= LdIncTemp;//v->MotPara.LdApp;
        v->MotPara.LqInc		= LqIncTemp;//v->MotPara.LqApp;

        //Don't set the coefficient above 1 and keep it at 0.5 to balance bandwidth and overshoot
        v->ID.Wn                = (0.3f) * (0.25f/Ts);
        v->ID.Kp                = v->MotPara.LdInc * v->ID.Wn;
        v->ID.Ki                = v->MotPara.Rs * v->ID.Wn;
        v->ID.Ts                = Ts;
        v->IQ.Wn                = v->ID.Wn;
        v->IQ.Kp                = v->MotPara.LqInc * v->IQ.Wn;
        v->IQ.Ki                = v->MotPara.Rs * v->IQ.Wn;
        v->IQ.Ts                = Ts;

        //calculate active resistance to construct new model like [1/(sLdq + (Rs + Ra))]
        v->ID.Ra                = v->ID.Wn * v->MotPara.LdApp;
        v->IQ.Ra                = v->IQ.Wn * v->MotPara.LqApp;
    }

    // ⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐ AUTO FLUX WEAKEN FUNCTION CALL START ⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐
    AutoFluxWeaken(v,We,Vdc,Ts);
    // ⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐ AUTO FLUX WEAKEN FUNCTION CALL END   ⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐⭐


    //ERR CALC
    v->ID.Err = v->ID.RefFinal - v->ID.Fdb;
    v->IQ.Err = v->IQ.RefFinal - v->IQ.Fdb;
    v->ID.ErrA = (v->ID.Err + v->ID.ErrZ) * 0.5f;
    v->IQ.ErrA = (v->IQ.Err + v->IQ.ErrZ) * 0.5f;

    //BACKEMF CALC
    v->IQ.BackEmf = v->MotPara.We * v->MotPara.Flux;
    v->ID.BackEmf = 0.0f;

    //DECOUPLE VALUE CALC
    v->ID.EEdecouple = - v->IQ.ErrA 		* v->IQ.Kp 	* v->MotPara.We;
    v->IQ.EEdecouple = + v->ID.ErrA 		* v->ID.Kp 	* v->MotPara.We;
    v->ID.FFdecouple = - v->MotPara.LqApp 	* v->IQ.Fdb * v->MotPara.We;
    v->IQ.FFdecouple = + v->MotPara.LdApp 	* v->ID.Fdb * v->MotPara.We;

    //UPDATE FOR VD
    float PO = 0.0f;
    float IO = 0.0f;
    float DO = 0.0f;
    float RO = 0.0f;
    float BO = 0.0f;

    PO = v->ID.Kp * (v->ID.Err - v->ID.ErrZ);
    IO = v->ID.Ki * (v->ID.ErrA * v->ID.Ts);
    DO = CVDAD_ALPHA * ((DECOUPLE_BETA * v->ID.EEdecouple * v->ID.Ts) + ((1.0f - DECOUPLE_BETA) * (v->ID.FFdecouple - v->ID.FFdecoupleZ)));
    RO = v->ID.Ra * ((v->ID.Wn * v->ID.ErrZ2 * v->ID.Ts) - (v->ID.Fdb - v->ID.FdbZ));
    BO = v->ID.BackEmf - v->ID.BackEmfZ;

    //VD CALC
    v->ID.Max = MAXVOLT_USED * v->InvPara.Vbus * ODSQ3;
    v->ID.Min = - v->ID.Max;
    v->ID.Vo += PO + IO + DO + RO + BO;
    v->ID.Vo = LIMIT_VAL(v->ID.Vo,v->ID.Min,v->ID.Max);

    //UPDATE FOR VQ
    PO = v->IQ.Kp * (v->IQ.Err - v->IQ.ErrZ);
    IO = v->IQ.Ki * (v->IQ.ErrA * v->IQ.Ts);
    DO = CVDAD_ALPHA * ((DECOUPLE_BETA * v->IQ.EEdecouple * v->IQ.Ts) + ((1.0f - DECOUPLE_BETA) * (v->IQ.FFdecouple - v->IQ.FFdecoupleZ)));
    RO = v->IQ.Ra * ((v->IQ.Wn * v->IQ.ErrZ2 * v->IQ.Ts) - (v->IQ.Fdb - v->IQ.FdbZ));
    BO = v->IQ.BackEmf - v->IQ.BackEmfZ;

#if (LIMIT_VDVQ_TYPE == VD_PRIOR)

    float vqmax2 = (MAXVOLT_USED * MAXVOLT_USED * v->InvPara.Vbus * v->InvPara.Vbus * ODSQ3 * ODSQ3) - (v->ID.Vo * v->ID.Vo);
    if (vqmax2 < 0.0f)
        vqmax2 = 0.0f;

    //VQ CALC
    v->IQ.Max = vqmax2;
    v->IQ.Min = - v->IQ.Max;
    v->IQ.Vo += PO + IO + DO + RO + BO;
    v->IQ.Vo = LIMIT_VAL(v->IQ.Vo,v->IQ.Min,v->IQ.Max);

#elif(LIMIT_VDVQ_TYPE == LINEAR_MOD)

    v->IQ.Max = v->ID.Max;
    v->IQ.Min = - v->IQ.Max;
    v->IQ.Vo += PO + IO + DO + RO + BO;
    v->IQ.Vo = LIMIT_VAL(v->IQ.Vo,v->IQ.Min,v->IQ.Max);

    float vs = sqrtf(v->IQ.Vo*v->IQ.Vo + v->ID.Vo*v->ID.Vo);
    if(vs < 1.0f)	vs = 1.0f;
    float LinearModCoff = 1.0f;
    if(vs > v->IQ.Max)
    	LinearModCoff = v->IQ.Max/vs;

    v->ID.Vo = LinearModCoff * v->ID.Vo;
    v->IQ.Vo = LinearModCoff * v->IQ.Vo;

#endif

    //MOD RATIO CALC
    v->AutoFluxWeakenPara.ModulationRatioRaw = sqrtf(v->IQ.Vo * v->IQ.Vo + v->ID.Vo * v->ID.Vo)/(v->InvPara.Vbus * ODSQ3);

    //LOW PASS FILTER FOR SCOPE
    v->AutoFluxWeakenPara.ModulationRatio += (v->ID.Wn * v->ID.Ts) * (v->AutoFluxWeakenPara.ModulationRatioRaw - v->AutoFluxWeakenPara.ModulationRatio);
    v->AutoFluxWeakenPara.ModulationRatioAfw += (v->ID.Wn * 1.0f * v->ID.Ts) * (v->AutoFluxWeakenPara.ModulationRatioRaw - v->AutoFluxWeakenPara.ModulationRatioAfw);
    v->IQ.VoFil  += 0.005f * (v->IQ.Vo - v->IQ.VoFil);
    v->ID.VoFil  += 0.005f * (v->ID.Vo - v->ID.VoFil);
    v->IQ.FdbFil += 0.05f * (v->IQ.Fdb - v->IQ.FdbFil);
    v->ID.FdbFil += 0.05f * (v->ID.Fdb - v->ID.FdbFil);

    //STATE UPDATE
    v->ID.ErrZ2 = v->ID.ErrA;
    v->IQ.ErrZ2 = v->IQ.ErrA;
    v->ID.ErrZ = v->ID.Err;
    v->IQ.ErrZ = v->IQ.Err;
    v->ID.FdbZ = v->ID.Fdb;
    v->IQ.FdbZ = v->IQ.Fdb;
    v->ID.BackEmfZ = v->ID.BackEmf;
    v->IQ.BackEmfZ = v->IQ.BackEmf;
    v->ID.FFdecoupleZ = v->ID.FFdecouple;
    v->IQ.FFdecoupleZ = v->IQ.FFdecouple;
}

/**
 * @brief 窄脉冲抑制函数
 * @param PmwDuty:占空比百分比
 * @param Ts:占空比百分比
 * @param PmwDuty:占空比百分比
 * @param PmwDuty:占空比百分比
 */
float ShortPluseKiller(float PmwDuty,float Ts,float Tmin,float Tdead)
{
    float MinPwmDuty = 0.0f;
    float TargetPwmDuty = 0.0f;

    int SignOfPwm = 0;

    float TminDuty = Tmin/Ts;
    float TdeadDuty = Tdead/Ts;

    //判断区间
    if(PmwDuty > 0.5f){
        SignOfPwm = 1;
        MinPwmDuty = 1.0f - PmwDuty;
    }
    else{
        SignOfPwm = 0;
        MinPwmDuty = PmwDuty;
    }

    //小于窄脉冲+死区，开始判断
    if(MinPwmDuty < ((TminDuty) + TdeadDuty)){
        //比死区小，不会有窄脉冲，执行
        if(MinPwmDuty < (0.95f * TdeadDuty)){
            TargetPwmDuty = MinPwmDuty;
            if(MinPwmDuty < 0.1f * TdeadDuty)
                TargetPwmDuty = 0.0f;
        }
        //比一半的窄脉冲+死区小，按照0.95死区执行
        else if(MinPwmDuty < ((0.5f * TminDuty) + TdeadDuty))
        {
            TargetPwmDuty = 0.95f * TdeadDuty;
        }
        //执行(TminDuty) + TdeadDuty)
        else
        {
            TargetPwmDuty = ((TminDuty) + TdeadDuty);
        }
    }
    //不满足窄脉冲条件
    else{
        TargetPwmDuty = MinPwmDuty;
    }

    if(SignOfPwm)
        TargetPwmDuty = 1.0f - TargetPwmDuty;

    return TargetPwmDuty;
}


/**
 * @brief 示波器采样核心函数
 * @note  该函数应在定时器中断或固定频率的采集循环中调用
 * @param sample_data 包含所有通道当前时刻数据的数组
 * @param trigger_flag 触发标志位（0或1）
 */
void Scope_Update(float sample_data[SCOPE_CHANNELS], int trigger_flag) {

    int i = 0;
    // 如果已经停止，不再处理数据
    if (g_scope.mode == MODE_STOPPED) {
        return;
    }

    // 1. 将数据存入环形缓冲区
    for (i = 0; i < SCOPE_CHANNELS; i++) {
        g_scope.buffer[i][g_scope.write_index] = sample_data[i];
    }

    // 2. 状态机逻辑处理
    switch (g_scope.mode) {
        case MODE_CONTINUOUS:
            // 连续模式：指针无限循环
            g_scope.write_index = (g_scope.write_index + 1) % SCOPE_MAX_LENGTH;
            break;

        case MODE_WAIT_TRIGGER:
            // 等待触发模式：指针循环，直到检测到标志位
            if (trigger_flag) {
                g_scope.trigger_index = g_scope.write_index; // 记录触发点
                g_scope.post_count = 0;
                g_scope.mode = MODE_SAMPLING_POST;
            }
            g_scope.write_index = (g_scope.write_index + 1) % SCOPE_MAX_LENGTH;
            break;

        case MODE_SAMPLING_POST:
            // 正在采集触发后的数据
            g_scope.write_index = (g_scope.write_index + 1) % SCOPE_MAX_LENGTH;
            g_scope.post_count++;

            // 如果采集够了 y 个数据，停止
            if (g_scope.post_count >= POST_TRIGGER_LEN) {
                g_scope.mode = MODE_STOPPED;
            }
            break;

        default:
            break;
    }
}


/**
 * @brief 多种发波调制
 * @note
 * @param
 * @param
 */
void MultiCpwmDpwm(CpwmDpwm_T* v)
{
	//HIGH BRIDGE AND LOW BRIDGE CHANGE
#define	PHASE_INV	(1)


#define SVPWM		(0)
#define DPWM_0		(1)
#define DPWM_1		(2)
#define DPWM_2		(3)
#define DPWM_MAX	(4)
#define DPWM_MIN	(5)
#define PWM_TYPE	(SVPWM)

	//2-3 TRANSFORM
	InvClark(v);

	//CALC MAX MIN VABC
	float maxVabc = GetMax(v->VaPu,v->VbPu,v->VcPu);
	float minVabc = GetMin(v->VaPu,v->VbPu,v->VcPu);

	//CALC ZERO INJECTION
	float eit_svpwm = - 0.5f * (maxVabc + minVabc);

	//LIMIT DUTY ABC
	float temp = 0.0f;
	temp = (v->VaPu + eit_svpwm) * -0.5f + 0.5f;
	v->Ta = LIMIT_VAL(temp, 0.0f, 1.0f);
	temp = (v->VbPu + eit_svpwm) * -0.5f + 0.5f;
	v->Tb = LIMIT_VAL(temp, 0.0f, 1.0f);
	temp = (v->VcPu + eit_svpwm) * -0.5f + 0.5f;
	v->Tc = LIMIT_VAL(temp, 0.0f, 1.0f);

#if (PHASE_INV == 1)
	v->Ta = 1.0f - v->Ta;
	v->Tb = 1.0f - v->Tb;
	v->Tc = 1.0f - v->Tc;
#endif

}

