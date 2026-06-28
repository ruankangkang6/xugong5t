
/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "Data_Types.h"
#include "look_up_table.h"
#include "drive_motor_ctrl.h"
#include "mdl_errorCtrl.h"
#include "function.h"
#include "utils.h"
#include "foc.h"
#include "dynamic_weaken.h"
#include "mdl_ism.h"
#include <string.h>
/*************************************************************************************************************
 *                                  PRIVATE DEFINES                                                          *
 *************************************************************************************************************/
//加入正余弦函数
//#define CTRL_TRIG_LUT_SIZE      (1024u)
//static const float32 CTRL_trigLut[CTRL_TRIG_LUT_SIZE][2] =
//{
//    //#include "sineLut360.txt"
//    #include "sineLut360_fix_point.txt"
//};

/* PRQA S 3453 2 # These two macros are used to read LUT table, no need for function usage. */
//#define CTRL_SIN_LUT(index)   CTRL_trigLut[index][0]    //!< Sine wave
//#define CTRL_COS_LUT(index)   CTRL_trigLut[index][1]    //!< Cosine wave

#define DRIVE_CMD_TORQUE_FACTR_DIV 0.01f
#define DRIVE_CMD_TORQUE_FACTR_MUL 100.0f
/*************************************************************************************************************
 *                                  PRIVATE VARIABLES                                                        *
 *************************************************************************************************************/
static CalIdIq_handle_S  CalIdIq_handle = { 0 };

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DECLARATION                                            *
 *************************************************************************************************************/
// 内部函数声明,供内部使用-------------------------------------------------
static sint16 cal_lowVdc_Id(void);
static sint16 cal_lowVdc_Iq(void);
static sint16 cal_ratedVdc_Id(void);
static sint16 cal_ratedVdc_Iq(void);
static sint16 cal_highVdc_Id(void);
static sint16 cal_highVdc_Iq(void);
float32 Get_MtrTrq_Lmt(void);
uint16 angle_offset = 0;
uint16 G_FocIsrCnt = 0;
sint16 torqueReal = 0;

void driveMotorInit(void)
{
    memset(&CalIdIq_handle, 0, sizeof(CalIdIq_handle_S));
}
// ========================================================================
// 函数名称: 执行扭矩指令
// 函数功能: 通过转速和转矩查表计算Iq和Id
// 输    入:
// 输    出:
// 扇    入:
// 扇    出:
// 其它说明:
// ========================================================================
#pragma CODE_SECTION(MotorTrqExecute, ".TI.ramfunc");
void MotorTrqExecute(void)
{
    float32  torque = 0.0f;
    float32  speed = 0.0f;
    float32  speed_slow = 0.0f;
    sint16   dcVoltage = 0;
    uint16   speed_abs = 0;
    boolean  direction = FALSE;
    float32  DW_factor = 1.0f;
    static float32 torque_stepOut = 0.0f;
    float32 torque_cmd = 0.0f;

    if(FOC_mFeedback.mode == FOC_driveMode_TORQUE || FOC_mFeedback.mode == FOC_driveMode_SPEED)
    {
        //得到状态机扭矩指令，并进行限幅
        torque = FOC_getAdaptTorqueCmd();
        torque_cmd = torque;

        //得到实际转速
        speed = FOC_getMidSlowSpeed();
        speed_slow = FOC_getSlowSpeed();
        DW_factor = Get_Dynamic_Weaken_Factor();
        //机械角速度转化成rpm  保证精度需要用浮点运算
        speed =  speed * RPS_TO_RPM * DW_factor;//考虑动态弱磁，去查高转速的电流表
        speed_slow = speed_slow * RPS_TO_RPM;
        //得到母线电压,查表接慢电压
        dcVoltage = (sint16)FOC_getLowDCVoltage();
        //得到方向指令
        direction = FOC_getdirection();
        //查表得到零位
        //speed_abs = (speed_slow>0.0f) ? (uint16)speed_slow : (uint16)(-speed_slow);
        //Cal_AngleOffset(speed_abs);
        //输出赋值
        torqueReal = (sint16)torque_cmd;
        //查表降额
        CalIdIq(torque_cmd, speed, dcVoltage, direction); //电流查表 转矩、转速为浮点型，保证精度，转矩精度可以再提高

    }
    else
    {
        torqueReal = 0;
    }

}
/*********************************************************************************************************//**
 * @brief 功能：得到电机的当前最大外特性能力
 *************************************************************************************************************
 * @return Motor torque command.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author 
 * @date   2024-04-25
 ************************************************************************************************************/
float32 Get_MtrTrq_Lmt(void)
{     
    float32 Udc = 0;
    float32 MtrSpd_rpm = 0;
    float32 TrqLmt = 0;
    Udc = FOC_getLowDCVoltage();
    MtrSpd_rpm = Get_Abs_Value(RPS_TO_RPM * FOC_getMidSlowSpeed());//转速绝对值
    TrqLmt = lookup_Table_Degree2(Udc, MtrSpd_rpm, ((const float32 *)&(CALI_MtrTrqLmt_Udc_AxisY[0])), \
    ((const float32 *)&(CALI_MtrTrqLmt_MtrSpd_AxisX[0])), ((const float32 *)&(CALI_MtrTrqLmt_Table[0])),\
    MtrTrqLmt_ConstN.pooled, MtrTrqLmt_Row);
    return TrqLmt; 
}

// ========================================================================
// 函数名称: CalIdIq
// 函数功能: 通过转速和转矩查表计算Iq和Id
// 输    入:
// 输    出:
// 扇    入:
// 扇    出:
// 其它说明: 中断剩余时间执行
// ========================================================================
#pragma CODE_SECTION(CalIdIq, ".TI.ramfunc");
void CalIdIq(float32 TorqueIn, float32 SpeedIn, sint16 dcVoltageIn, boolean directionIn)
{
    static sint16 S_Id3[][2] = {{0, 0}, {0, 0}};  // 定义Id二次查表曲线
    static sint16 S_Iq3[][2] = {{0, 0}, {0, 0}};  // 定义Iq二次查表曲线
    sint16 IdTemp3 = 0;
    sint16 IqTemp3 = 0;

    //接收界面或者VCU的转矩指令
    //档位信号1为倒挡，扭矩取反，iq也取反，保证无论正反转发电始终查的是发电的数据，电动电始终查的是电动的数据
    //directionIn来自实际转速方向
    CalIdIq_handle.TorqueIn = (directionIn == FALSE) ? (sint16)TorqueIn : -(sint16)TorqueIn;

//    CalIdIq_handle.TorqueIn = (sint16)TorqueIn;

    //获取当前转速 RPM  取绝对值
    CalIdIq_handle.SpeedIn = (SpeedIn >= 0.0f) ? (sint16)SpeedIn : -(sint16)SpeedIn;

    //获取母线电压
    CalIdIq_handle.dcVoltageIn  = dcVoltageIn;

    //查表求得各母线电压下对应的Id、iq--------------------------------------
    if (CalIdIq_handle.dcVoltageIn <= LOOK_UP_TABLE_LOW_VOLTAGE)
    {
        IdTemp3 = cal_lowVdc_Id();
        IqTemp3 = cal_lowVdc_Iq();
    }
    else if ((CalIdIq_handle.dcVoltageIn > LOOK_UP_TABLE_LOW_VOLTAGE) && (CalIdIq_handle.dcVoltageIn <= LOOK_UP_TABLE_RATED_VOLTAGE))
    {
        //----------id----------
        S_Id3[0][0] = LOOK_UP_TABLE_LOW_VOLTAGE;
        S_Id3[0][1] = cal_lowVdc_Id();

        S_Id3[1][0] = LOOK_UP_TABLE_RATED_VOLTAGE;
        S_Id3[1][1] = cal_ratedVdc_Id();

        IdTemp3 = GetLineValue(S_Id3, CalIdIq_handle.dcVoltageIn, 2);

        //----------iq----------
        S_Iq3[0][0] = LOOK_UP_TABLE_LOW_VOLTAGE;
        S_Iq3[0][1] = cal_lowVdc_Iq();

        S_Iq3[1][0] = LOOK_UP_TABLE_RATED_VOLTAGE;
        S_Iq3[1][1] = cal_ratedVdc_Iq();

        IqTemp3 = GetLineValue(S_Iq3, CalIdIq_handle.dcVoltageIn, 2);
    }
    else if ((CalIdIq_handle.dcVoltageIn > LOOK_UP_TABLE_RATED_VOLTAGE) && (CalIdIq_handle.dcVoltageIn <= LOOK_UP_TABLE_HIGH_VOLTAGE))//320 400
    {
        //----------id----------
        S_Id3[0][0] = LOOK_UP_TABLE_RATED_VOLTAGE;
        S_Id3[0][1] = cal_ratedVdc_Id();

        S_Id3[1][0] = LOOK_UP_TABLE_HIGH_VOLTAGE;
        S_Id3[1][1] = cal_highVdc_Id();

        IdTemp3 = GetLineValue(S_Id3, CalIdIq_handle.dcVoltageIn, 2);

        //----------iq----------
        S_Iq3[0][0] = LOOK_UP_TABLE_RATED_VOLTAGE;
        S_Iq3[0][1] = cal_ratedVdc_Iq();

        S_Iq3[1][0] = LOOK_UP_TABLE_HIGH_VOLTAGE;
        S_Iq3[1][1] = cal_highVdc_Iq();

        IqTemp3 = GetLineValue(S_Iq3, CalIdIq_handle.dcVoltageIn, 2);
    }
    else if (CalIdIq_handle.dcVoltageIn > LOOK_UP_TABLE_HIGH_VOLTAGE)
    {
        IdTemp3 = cal_highVdc_Id();
        IqTemp3 = cal_highVdc_Iq();
    }
    else
    {

    }

    CalIdIq_handle.IdOut = (IdTemp3 <= 0) ? IdTemp3 : -IdTemp3;

    //转速若为负将iq取反，id不变，正转的电动数据用作反转的电动数据，只是iq符号变化
    CalIdIq_handle.IqOut = (directionIn == FALSE) ? IqTemp3 : -IqTemp3;
}

// ========================================================================
// 函数名称: Cal_AngleOffset
// 函数功能: 计算得到零位
// 输    入: SpeedIn
//
// 输    出: angle_offset
// 扇    入:
// 扇    出 ：
// 其它说明:
// ========================================================================
void Cal_AngleOffset(uint16 speed)
{
    uint16 angle_offset_buffer = 0;
    uint16 speedbuffer = 0;

    speedbuffer = speed;

    angle_offset_buffer = (uint16)GetLineValue(Drive_AngleOffset,speedbuffer,Angle_Offset_Length);

    angle_offset = angle_offset_buffer;
}


// ========================================================================
// 函数名称: cal_lowVdc_Id
// 函数功能: 求额定电压下的标定的id
// 输    入: SpeedIn                        电机转速[-32768, 32767]
//         TorqueIn
// 输    出: IdTemp                         Id给定[-32768, 32767]
// 扇    入: MotorControl()                 电机控制集成模块
// 扇    出: GetLineValue()                 返回曲线值
// 其它说明: 中断剩余时间执行
// ========================================================================
#pragma CODE_SECTION(cal_lowVdc_Id, ".TI.ramfunc");
sint16 cal_lowVdc_Id(void)
{
    static sint16 S_Id[][2] = {{0, 0}, {0, 0}};  // 定义Id二次查表曲线
    sint16 IdTemp = 0;                           // id临时变量
    sint16 TorqueIn = 0;                         // 查表所需转矩
    sint16 SpeedRPMIn = 0;                       // 查表所需转速

    SpeedRPMIn = CalIdIq_handle.SpeedIn;          // 电机转速赋值 SpeedRPMIn = VRegs.MotorRPM;
    TorqueIn   = CalIdIq_handle.TorqueIn;         // 系统扭矩赋值 TorqueIn = GetM2TorqueExe();

    // 查表求得各电机转速下对应的Id--------------------------------------
    if (SpeedRPMIn <= 1000)
    {
        IdTemp = GetLineValue(G_Id1000_lowVdc, TorqueIn, G_Id1000_lowVdc_Lng);
    }
    else if ((SpeedRPMIn > 1000) && (SpeedRPMIn <= 1990))
    {
        S_Id[0][0] = 1000;
        S_Id[0][1] = GetLineValue(G_Id1000_lowVdc, TorqueIn, G_Id1000_lowVdc_Lng);   // 1000rpm曲线

        S_Id[1][0] = 1990;
        S_Id[1][1] = GetLineValue(G_Id1990_lowVdc, TorqueIn, G_Id1990_lowVdc_Lng); // 1990rpm曲线

        IdTemp = GetLineValue(S_Id, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 1990) &&(SpeedRPMIn <= 2500))
    {
        S_Id[0][0] = 1990;
        S_Id[0][1] = GetLineValue(G_Id1990_lowVdc, TorqueIn, G_Id1990_lowVdc_Lng); // 2500rpm曲线

        S_Id[1][0] = 2500;
        S_Id[1][1] = GetLineValue(G_Id2500_lowVdc, TorqueIn, G_Id2500_lowVdc_Lng); // 3000rpm曲线

        IdTemp = GetLineValue(S_Id, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 2500) && (SpeedRPMIn <= 3000))
    {
        S_Id[0][0] = 2500;
        S_Id[0][1] = GetLineValue(G_Id2500_lowVdc, TorqueIn, G_Id2500_lowVdc_Lng); // 4000rpm曲线

        S_Id[1][0] = 3000;
        S_Id[1][1] = GetLineValue(G_Id3000_lowVdc, TorqueIn, G_Id3000_lowVdc_Lng); // 5000rpm曲线

        IdTemp = GetLineValue(S_Id, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 3000) && (SpeedRPMIn <= 3500))
    {
        S_Id[0][0] = 3000;
        S_Id[0][1] = GetLineValue(G_Id3000_lowVdc, TorqueIn, G_Id3000_lowVdc_Lng); // 5000rpm曲线

        S_Id[1][0] = 3500;
        S_Id[1][1] = GetLineValue(G_Id3500_lowVdc, TorqueIn, G_Id3500_lowVdc_Lng); // 6000rpm曲线

        IdTemp = GetLineValue(S_Id,SpeedRPMIn,2);
    }
    else if ((SpeedRPMIn > 3500) && (SpeedRPMIn <= 4000))
    {
        S_Id[0][0] = 3500;
        S_Id[0][1] = GetLineValue(G_Id3500_lowVdc, TorqueIn, G_Id3500_lowVdc_Lng); // 6000rpm曲线

        S_Id[1][0] = 4000;
        S_Id[1][1] = GetLineValue(G_Id4000_lowVdc, TorqueIn, G_Id4000_lowVdc_Lng); // 7000rpm曲线

        IdTemp = GetLineValue(S_Id, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 4000) && (SpeedRPMIn <= 4500))
    {
        S_Id[0][0] = 4000;
        S_Id[0][1] = GetLineValue(G_Id4000_lowVdc, TorqueIn, G_Id4000_lowVdc_Lng); // 7000rpm曲线

        S_Id[1][0] = 4500;
        S_Id[1][1] = GetLineValue(G_Id4500_lowVdc, TorqueIn, G_Id4500_lowVdc_Lng); // 8000rpm曲线

        IdTemp = GetLineValue(S_Id, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 4500) && (SpeedRPMIn <= 5000))
    {
        S_Id[0][0] = 4500;
        S_Id[0][1] = GetLineValue(G_Id4500_lowVdc, TorqueIn, G_Id4500_lowVdc_Lng); // 8000rpm曲线

        S_Id[1][0] = 5000;
        S_Id[1][1] = GetLineValue(G_Id5000_lowVdc, TorqueIn, G_Id5000_lowVdc_Lng); // 9000rpm曲线

        IdTemp = GetLineValue(S_Id, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 5000) && (SpeedRPMIn <= 5500))
    {
        S_Id[0][0] = 5000;
        S_Id[0][1] = GetLineValue(G_Id5000_lowVdc, TorqueIn, G_Id5000_lowVdc_Lng); // 9000rpm曲线

        S_Id[1][0] = 5500;
        S_Id[1][1] = GetLineValue(G_Id5500_lowVdc, TorqueIn, G_Id5500_lowVdc_Lng); // 10000rpm曲线

        IdTemp = GetLineValue(S_Id, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 5500) && (SpeedRPMIn <= 6000))
    {
        S_Id[0][0] = 5500;
        S_Id[0][1] = GetLineValue(G_Id5500_lowVdc, TorqueIn, G_Id5500_lowVdc_Lng); // 10000rpm曲线

        S_Id[1][0] = 6000;
        S_Id[1][1] = GetLineValue(G_Id6000_lowVdc, TorqueIn, G_Id6000_lowVdc_Lng); // 11000rpm曲线

        IdTemp = GetLineValue(S_Id, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 6000) && (SpeedRPMIn <= 6500))
    {
        S_Id[0][0] = 6000;
        S_Id[0][1] = GetLineValue(G_Id6000_lowVdc, TorqueIn, G_Id6000_lowVdc_Lng); // 10000rpm曲线

        S_Id[1][0] = 6500;
        S_Id[1][1] = GetLineValue(G_Id6500_lowVdc, TorqueIn, G_Id6500_lowVdc_Lng); // 11000rpm曲线

        IdTemp = GetLineValue(S_Id, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 6500) && (SpeedRPMIn <= 7000))
    {
        S_Id[0][0] = 6500;
        S_Id[0][1] = GetLineValue(G_Id6500_lowVdc, TorqueIn, G_Id6500_lowVdc_Lng); // 10000rpm曲线

        S_Id[1][0] = 7000;
        S_Id[1][1] = GetLineValue(G_Id7000_lowVdc, TorqueIn, G_Id7000_lowVdc_Lng); // 11000rpm曲线

        IdTemp = GetLineValue(S_Id, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 7000) && (SpeedRPMIn <= 7500))
    {
        S_Id[0][0] = 7000;
        S_Id[0][1] = GetLineValue(G_Id7000_lowVdc, TorqueIn, G_Id7000_lowVdc_Lng); // 10000rpm曲线

        S_Id[1][0] = 7500;
        S_Id[1][1] = GetLineValue(G_Id7500_lowVdc, TorqueIn, G_Id7500_lowVdc_Lng); // 11000rpm曲线

        IdTemp = GetLineValue(S_Id, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 7500) && (SpeedRPMIn <= 8000))
    {
        S_Id[0][0] = 7500;
        S_Id[0][1] = GetLineValue(G_Id7500_lowVdc, TorqueIn, G_Id7500_lowVdc_Lng); // 10000rpm曲线

        S_Id[1][0] = 8000;
        S_Id[1][1] = GetLineValue(G_Id8000_lowVdc, TorqueIn, G_Id8000_lowVdc_Lng); // 11000rpm曲线

        IdTemp = GetLineValue(S_Id, SpeedRPMIn, 2);
    }
    else if (SpeedRPMIn > 8000)
    {
        IdTemp = GetLineValue(G_Id8000_lowVdc, TorqueIn, G_Id8000_lowVdc_Lng);
    }
    else
    {
        ;
    }// if (SpeedRPMIn <= 1000)结束

    //CalIdIq_handle.IdOut = IdTemp;  // 查表获取Id  加入VDC查表
    return IdTemp;
}

// ========================================================================
// 函数名称: cal_ratedVdc_Id
// 函数功能: 求额定电压下的标定的id
// 输    入: SpeedIn                        电机转速[-32768, 32767]
//         TorqueIn
// 输    出: IdTemp                         Id给定[-32768, 32767]
// 扇    入: MotorControl()                 电机控制集成模块
// 扇    出: GetLineValue()                 返回曲线值
// 其它说明: 中断剩余时间执行
// ========================================================================
sint16 cal_ratedVdc_Id(void)
{
    static sint16 S_Id1[][2] = {{0, 0}, {0, 0}};  // 定义Id二次查表曲线
    sint16 IdTemp1 = 0;                           // id临时变量
    sint16 TorqueIn1 = 0;                         // 查表所需转矩
    sint16 SpeedRPMIn1 = 0;                       // 查表所需转速

    SpeedRPMIn1 = CalIdIq_handle.SpeedIn;          // 电机转速赋值 SpeedRPMIn = VRegs.MotorRPM;
    TorqueIn1   = CalIdIq_handle.TorqueIn;         // 系统扭矩赋值 TorqueIn = GetM2TorqueExe();

    if (SpeedRPMIn1 <= 1000)
    {
        IdTemp1 = GetLineValue(G_Id1000_ratedVdc, TorqueIn1, G_Id1000_ratedVdc_Lng);
    }
    else if ((SpeedRPMIn1 > 1000) && (SpeedRPMIn1 <= 1990))
    {
        S_Id1[0][0] = 1000;
        S_Id1[0][1] = GetLineValue(G_Id1000_ratedVdc, TorqueIn1, G_Id1000_ratedVdc_Lng);

        S_Id1[1][0] = 1990;
        S_Id1[1][1] = GetLineValue(G_Id1990_ratedVdc, TorqueIn1, G_Id1990_ratedVdc_Lng);

        IdTemp1 = GetLineValue(S_Id1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 1990) &&(SpeedRPMIn1 <= 2500))
    {
        S_Id1[0][0] = 1990;
        S_Id1[0][1] = GetLineValue(G_Id1990_ratedVdc, TorqueIn1, G_Id1990_ratedVdc_Lng);

        S_Id1[1][0] = 2500;
        S_Id1[1][1] = GetLineValue(G_Id2500_ratedVdc, TorqueIn1, G_Id2500_ratedVdc_Lng);

        IdTemp1 = GetLineValue(S_Id1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 2500) && (SpeedRPMIn1 <= 3000))
    {
        S_Id1[0][0] = 2500;
        S_Id1[0][1] = GetLineValue(G_Id2500_ratedVdc, TorqueIn1, G_Id2500_ratedVdc_Lng);

        S_Id1[1][0] = 3000;
        S_Id1[1][1] = GetLineValue(G_Id3000_ratedVdc, TorqueIn1, G_Id3000_ratedVdc_Lng);

        IdTemp1 = GetLineValue(S_Id1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 3000) && (SpeedRPMIn1 <= 3500))
    {
        S_Id1[0][0] = 3000;
        S_Id1[0][1] = GetLineValue(G_Id3000_ratedVdc, TorqueIn1, G_Id3000_ratedVdc_Lng);

        S_Id1[1][0] = 3500;
        S_Id1[1][1] = GetLineValue(G_Id3500_ratedVdc, TorqueIn1, G_Id3500_ratedVdc_Lng);

        IdTemp1 = GetLineValue(S_Id1,SpeedRPMIn1,2);
    }
    else if ((SpeedRPMIn1 > 3500) && (SpeedRPMIn1 <= 4000))
    {
        S_Id1[0][0] = 3500;
        S_Id1[0][1] = GetLineValue(G_Id3500_ratedVdc, TorqueIn1, G_Id3500_ratedVdc_Lng); // 6000rpm曲线

        S_Id1[1][0] = 4000;
        S_Id1[1][1] = GetLineValue(G_Id4000_ratedVdc, TorqueIn1, G_Id4000_ratedVdc_Lng); // 7000rpm曲线

        IdTemp1 = GetLineValue(S_Id1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 4000) && (SpeedRPMIn1 <= 4500))
    {
        S_Id1[0][0] = 4000;
        S_Id1[0][1] = GetLineValue(G_Id4000_ratedVdc, TorqueIn1, G_Id4000_ratedVdc_Lng); // 7000rpm曲线

        S_Id1[1][0] = 4500;
        S_Id1[1][1] = GetLineValue(G_Id4500_ratedVdc, TorqueIn1, G_Id4500_ratedVdc_Lng); // 8000rpm曲线

        IdTemp1 = GetLineValue(S_Id1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 4500) && (SpeedRPMIn1 <= 5000))
    {
        S_Id1[0][0] = 4500;
        S_Id1[0][1] = GetLineValue(G_Id4500_ratedVdc, TorqueIn1, G_Id4500_ratedVdc_Lng); // 8000rpm曲线

        S_Id1[1][0] = 5000;
        S_Id1[1][1] = GetLineValue(G_Id5000_ratedVdc, TorqueIn1, G_Id5000_ratedVdc_Lng); // 9000rpm曲线

        IdTemp1 = GetLineValue(S_Id1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 5000) && (SpeedRPMIn1 <= 5500))
    {
        S_Id1[0][0] = 5000;
        S_Id1[0][1] = GetLineValue(G_Id5000_ratedVdc, TorqueIn1, G_Id5000_ratedVdc_Lng); // 9000rpm曲线

        S_Id1[1][0] = 5500;
        S_Id1[1][1] = GetLineValue(G_Id5500_ratedVdc, TorqueIn1, G_Id5500_ratedVdc_Lng); // 10000rpm曲线

        IdTemp1 = GetLineValue(S_Id1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 5500) && (SpeedRPMIn1 <= 6000))
    {
        S_Id1[0][0] = 5500;
        S_Id1[0][1] = GetLineValue(G_Id5500_ratedVdc, TorqueIn1, G_Id5500_ratedVdc_Lng); // 10000rpm曲线

        S_Id1[1][0] = 6000;
        S_Id1[1][1] = GetLineValue(G_Id6000_ratedVdc, TorqueIn1, G_Id6000_ratedVdc_Lng); // 11000rpm曲线

        IdTemp1 = GetLineValue(S_Id1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 6000) && (SpeedRPMIn1 <= 6500))
    {
        S_Id1[0][0] = 6000;
        S_Id1[0][1] = GetLineValue(G_Id6000_ratedVdc, TorqueIn1, G_Id6000_ratedVdc_Lng); // 10000rpm曲线

        S_Id1[1][0] = 6500;
        S_Id1[1][1] = GetLineValue(G_Id6500_ratedVdc, TorqueIn1, G_Id6500_ratedVdc_Lng); // 11000rpm曲线

        IdTemp1 = GetLineValue(S_Id1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 6500) && (SpeedRPMIn1 <= 7000))
    {
        S_Id1[0][0] = 6500;
        S_Id1[0][1] = GetLineValue(G_Id6500_ratedVdc, TorqueIn1, G_Id6500_ratedVdc_Lng); // 10000rpm曲线

        S_Id1[1][0] = 7000;
        S_Id1[1][1] = GetLineValue(G_Id7000_ratedVdc, TorqueIn1, G_Id7000_ratedVdc_Lng); // 11000rpm曲线

        IdTemp1 = GetLineValue(S_Id1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 7000) && (SpeedRPMIn1 <= 7500))
    {
       S_Id1[0][0] = 7000;
       S_Id1[0][1] = GetLineValue(G_Id7000_ratedVdc, TorqueIn1, G_Id7000_ratedVdc_Lng);

       S_Id1[1][0] = 7500;
       S_Id1[1][1] = GetLineValue(G_Id7500_ratedVdc, TorqueIn1, G_Id7500_ratedVdc_Lng);

       IdTemp1 = GetLineValue(S_Id1, SpeedRPMIn1, 2);
    }
   else if ((SpeedRPMIn1 > 7500) && (SpeedRPMIn1 <= 8000))
    {
       S_Id1[0][0] = 7500;
       S_Id1[0][1] = GetLineValue(G_Id7500_ratedVdc, TorqueIn1, G_Id7500_ratedVdc_Lng);

       S_Id1[1][0] = 8000;
       S_Id1[1][1] = GetLineValue(G_Id8000_ratedVdc, TorqueIn1, G_Id8000_ratedVdc_Lng);

       IdTemp1 = GetLineValue(S_Id1, SpeedRPMIn1, 2);
    }
   else if (SpeedRPMIn1 > 8000)
    {
       IdTemp1 = GetLineValue(G_Id8000_ratedVdc, TorqueIn1, G_Id8000_ratedVdc_Lng);
    }
    else
    {
        ;
    }// if (SpeedRPMIn <= 500)结束

    //CalIdIq_handle.IdOut = IdTemp;  // 查表获取Id  加入VDC查表
    return IdTemp1;
}

// ========================================================================
// 函数名称: cal_highVdc_Id
// 函数功能: 求额定电压下的标定的id
// 输    入: SpeedIn                        电机转速[-32768, 32767]
//         TorqueIn
// 输    出: IdTemp                         Id给定[-32768, 32767]
// 扇    入: MotorControl()                 电机控制集成模块
// 扇    出: GetLineValue()                 返回曲线值
// 其它说明: 中断剩余时间执行
// ========================================================================
sint16 cal_highVdc_Id(void)
{
    static sint16 S_Id2[][2] = {{0, 0}, {0, 0}};  // 定义Id二次查表曲线
    sint16 IdTemp2 = 0;                           // id临时变量
    sint16 TorqueIn2 = 0;                         // 查表所需转矩
    sint16 SpeedRPMIn2 = 0;                       // 查表所需转速

    SpeedRPMIn2 = CalIdIq_handle.SpeedIn;          // 电机转速赋值 SpeedRPMIn = VRegs.MotorRPM;
    TorqueIn2   = CalIdIq_handle.TorqueIn;         // 系统扭矩赋值 TorqueIn = GetM2TorqueExe();

    if (SpeedRPMIn2 <= 1000)
    {
        IdTemp2 = GetLineValue(G_Id1000_highVdc, TorqueIn2, G_Id1000_highVdc_Lng);
    }
    else if ((SpeedRPMIn2 >1000) && (SpeedRPMIn2 <= 1990))
    {
        S_Id2[0][0] = 1000;
        S_Id2[0][1] = GetLineValue(G_Id1000_highVdc, TorqueIn2, G_Id1000_highVdc_Lng);   // 500rpm曲线

        S_Id2[1][0] = 1990;
        S_Id2[1][1] = GetLineValue(G_Id1990_highVdc, TorqueIn2, G_Id1990_highVdc_Lng); // 1000rpm曲线

        IdTemp2 = GetLineValue(S_Id2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 1990) &&(SpeedRPMIn2 <= 2500))
    {
        S_Id2[0][0] = 1990;
        S_Id2[0][1] = GetLineValue(G_Id1990_highVdc, TorqueIn2, G_Id1990_highVdc_Lng); // 1000rpm曲线

        S_Id2[1][0] = 2500;
        S_Id2[1][1] = GetLineValue(G_Id2500_highVdc, TorqueIn2, G_Id2500_highVdc_Lng); // 1500rpm曲线

        IdTemp2 = GetLineValue(S_Id2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 2500) && (SpeedRPMIn2 <= 3000))
    {
        S_Id2[0][0] = 2500;
        S_Id2[0][1] = GetLineValue(G_Id2500_highVdc, TorqueIn2, G_Id2500_highVdc_Lng); // 2500rpm曲线

        S_Id2[1][0] = 3000;
        S_Id2[1][1] = GetLineValue(G_Id3000_highVdc, TorqueIn2, G_Id3000_highVdc_Lng); // 2500rpm曲线


        IdTemp2 = GetLineValue(S_Id2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 3000) && (SpeedRPMIn2 <= 3500))
    {
        S_Id2[0][0] = 3000;
        S_Id2[0][1] = GetLineValue(G_Id3000_highVdc, TorqueIn2, G_Id3000_highVdc_Lng); // 2500rpm曲线

        S_Id2[1][0] = 3500;
        S_Id2[1][1] = GetLineValue(G_Id3500_highVdc, TorqueIn2, G_Id3500_highVdc_Lng); // 3000rpm曲线

        IdTemp2 = GetLineValue(S_Id2,SpeedRPMIn2,2);
    }
    else if ((SpeedRPMIn2 >3500) && (SpeedRPMIn2 <= 4000))
    {
        S_Id2[0][0] = 3500;
        S_Id2[0][1] = GetLineValue(G_Id3500_highVdc, TorqueIn2, G_Id3500_highVdc_Lng); // 6000rpm曲线

        S_Id2[1][0] = 4000;
        S_Id2[1][1] = GetLineValue(G_Id4000_highVdc, TorqueIn2, G_Id4000_highVdc_Lng); // 7000rpm曲线

        IdTemp2 = GetLineValue(S_Id2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 4000) && (SpeedRPMIn2 <= 4500))
    {
        S_Id2[0][0] = 4000;
        S_Id2[0][1] = GetLineValue(G_Id4000_highVdc, TorqueIn2, G_Id4000_highVdc_Lng); // 7000rpm曲线

        S_Id2[1][0] = 4500;
        S_Id2[1][1] = GetLineValue(G_Id4500_highVdc, TorqueIn2, G_Id4500_highVdc_Lng); // 8000rpm曲线

        IdTemp2 = GetLineValue(S_Id2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 4500) && (SpeedRPMIn2 <= 5000))
    {
        S_Id2[0][0] = 4500;
        S_Id2[0][1] = GetLineValue(G_Id4500_highVdc, TorqueIn2, G_Id4500_highVdc_Lng); // 8000rpm曲线

        S_Id2[1][0] = 5000;
        S_Id2[1][1] = GetLineValue(G_Id5000_highVdc, TorqueIn2, G_Id5000_highVdc_Lng); // 9000rpm曲线

        IdTemp2 = GetLineValue(S_Id2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 >5000) && (SpeedRPMIn2 <= 5500))
    {
        S_Id2[0][0] = 5000;
        S_Id2[0][1] = GetLineValue(G_Id5000_highVdc, TorqueIn2, G_Id5000_highVdc_Lng); // 9000rpm曲线

        S_Id2[1][0] = 5500;
        S_Id2[1][1] = GetLineValue(G_Id5500_highVdc, TorqueIn2, G_Id5500_highVdc_Lng); // 10000rpm曲线

        IdTemp2 = GetLineValue(S_Id2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 >5500) && (SpeedRPMIn2 <= 6000))
    {
        S_Id2[0][0] = 5500;
        S_Id2[0][1] = GetLineValue(G_Id5500_highVdc, TorqueIn2, G_Id5500_highVdc_Lng); // 9000rpm曲线

        S_Id2[1][0] = 6000;
        S_Id2[1][1] = GetLineValue(G_Id6000_highVdc, TorqueIn2, G_Id6000_highVdc_Lng); // 10000rpm曲线

        IdTemp2 = GetLineValue(S_Id2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 >6000) && (SpeedRPMIn2 <= 6500))
    {
        S_Id2[0][0] = 6000;
        S_Id2[0][1] = GetLineValue(G_Id6000_highVdc, TorqueIn2, G_Id6000_highVdc_Lng); // 9000rpm曲线

        S_Id2[1][0] = 6500;
        S_Id2[1][1] = GetLineValue(G_Id6500_highVdc, TorqueIn2, G_Id6500_highVdc_Lng); // 10000rpm曲线

        IdTemp2 = GetLineValue(S_Id2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 >6500) && (SpeedRPMIn2 <= 7000))
    {
        S_Id2[0][0] = 6500;
        S_Id2[0][1] = GetLineValue(G_Id6500_highVdc, TorqueIn2, G_Id6500_highVdc_Lng); // 9000rpm曲线

        S_Id2[1][0] = 7000;
        S_Id2[1][1] = GetLineValue(G_Id7000_highVdc, TorqueIn2, G_Id7000_highVdc_Lng); // 10000rpm曲线

        IdTemp2 = GetLineValue(S_Id2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 7000) && (SpeedRPMIn2 <= 7500))
    {
        S_Id2[0][0] = 7000;
        S_Id2[0][1] = GetLineValue(G_Id7000_highVdc, TorqueIn2, G_Id7000_highVdc_Lng);

        S_Id2[1][0] = 7500;
        S_Id2[1][1] = GetLineValue(G_Id7500_highVdc, TorqueIn2, G_Id7500_highVdc_Lng);

        IdTemp2 = GetLineValue(S_Id2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 7500) && (SpeedRPMIn2 <= 8000))
    {
        S_Id2[0][0] = 7500;
        S_Id2[0][1] = GetLineValue(G_Id7500_highVdc, TorqueIn2, G_Id7500_highVdc_Lng);

        S_Id2[1][0] = 8000;
        S_Id2[1][1] = GetLineValue(G_Id8000_highVdc, TorqueIn2, G_Id8000_highVdc_Lng);

        IdTemp2 = GetLineValue(S_Id2, SpeedRPMIn2, 2);
    }
    else if (SpeedRPMIn2 > 8000)
    {
        IdTemp2 = GetLineValue(G_Id8000_highVdc, TorqueIn2, G_Id8000_highVdc_Lng);
    }
    else
    {
        ;
    }// if (SpeedRPMIn <= 500)结束

    //CalIdIq_handle.IdOut = IdTemp;  // 查表获取Id  加入VDC查表
    return IdTemp2;
}

// ========================================================================
// 函数名称: cal_lowVdc_Iq
// 函数功能: 计算iq
// 输    入: VRegs.MotorRPM                 电机转速[-32768, 32767]
//         IRegs.IsGd                     Is给定[-32768, 32767]
// 输    出: IRegs.Theta                    扭矩角[-32768, 32767]
// 扇    入: MotorControl()                 电机控制集成模块
// 扇    出: GetLineValue()                 返回曲线值
// 其它说明: 0.1ms调用1次
// ========================================================================
#pragma CODE_SECTION(cal_lowVdc_Iq, ".TI.ramfunc");
sint16 cal_lowVdc_Iq(void)
{
    static sint16 S_Iq[][2] = {{0, 0}, {0, 0}};   // 定义Iq二次查表曲线
    sint16 iqTemp = 0;                            // iq临时变量
    sint16 TorqueIn = 0;                          // 查表所需转矩
    sint16 SpeedRPMIn = 0;                        // 查表所需转速

    TorqueIn = CalIdIq_handle.TorqueIn;            // 获取Is给定IsGd = IRegs.IsGd;
    SpeedRPMIn = CalIdIq_handle.SpeedIn;           // 获取电机转速RPMIn = VRegs.MotorRPM;

    if (SpeedRPMIn <= 1000)
    {
        iqTemp = GetLineValue(G_Iq1000_lowVdc, TorqueIn, G_Iq1000_lowVdc_Lng);
    }
    else if ((SpeedRPMIn > 1000) && (SpeedRPMIn <= 1990))
    {
        S_Iq[0][0] = 1000;
        S_Iq[0][1] = GetLineValue(G_Iq1000_lowVdc, TorqueIn, G_Iq1000_lowVdc_Lng);   // 500rpm曲线

        S_Iq[1][0] = 1990;
        S_Iq[1][1] = GetLineValue(G_Iq1990_lowVdc, TorqueIn, G_Iq1990_lowVdc_Lng); // 1000rpm曲线

        iqTemp = GetLineValue(S_Iq, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 1990) && (SpeedRPMIn <= 2500))
    {
        S_Iq[0][0] = 1990;
        S_Iq[0][1] = GetLineValue(G_Iq1990_lowVdc, TorqueIn, G_Iq1990_lowVdc_Lng); // 1000rpm曲线

        S_Iq[1][0] = 2500;
        S_Iq[1][1] = GetLineValue(G_Iq2500_lowVdc, TorqueIn, G_Iq2500_lowVdc_Lng); // 1500rpm曲线

        iqTemp = GetLineValue(S_Iq, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 2500) && (SpeedRPMIn <= 3000))
    {
        S_Iq[0][0] = 2500;
        S_Iq[0][1] = GetLineValue(G_Iq2500_lowVdc, TorqueIn, G_Iq2500_lowVdc_Lng); // 2500rpm曲线

        S_Iq[1][0] = 3000;
        S_Iq[1][1] = GetLineValue(G_Iq3000_lowVdc, TorqueIn, G_Iq3000_lowVdc_Lng); // 2500rpm曲线

        iqTemp = GetLineValue(S_Iq, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 3000) && (SpeedRPMIn <= 3500))
    {
        S_Iq[0][0] = 3000;
        S_Iq[0][1] = GetLineValue(G_Iq3000_lowVdc, TorqueIn, G_Iq3000_lowVdc_Lng); // 2500rpm曲线

        S_Iq[1][0] = 3500;
        S_Iq[1][1] = GetLineValue(G_Iq3500_lowVdc, TorqueIn, G_Iq3500_lowVdc_Lng); // 3000rpm曲线

        iqTemp = GetLineValue(S_Iq, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 3500) && (SpeedRPMIn <= 4000))
    {
        S_Iq[0][0] = 3500;
        S_Iq[0][1] = GetLineValue(G_Iq3500_lowVdc, TorqueIn, G_Iq3500_lowVdc_Lng); // 6000rpm曲线

        S_Iq[1][0] = 4000;
        S_Iq[1][1] = GetLineValue(G_Iq4000_lowVdc, TorqueIn, G_Iq4000_lowVdc_Lng); // 7000rpm曲线

        iqTemp = GetLineValue(S_Iq, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 4000) && (SpeedRPMIn <= 4500))
    {
        S_Iq[0][0] = 4000;
        S_Iq[0][1] = GetLineValue(G_Iq4000_lowVdc, TorqueIn, G_Iq4000_lowVdc_Lng); // 7000rpm曲线

        S_Iq[1][0] = 4500;
        S_Iq[1][1] = GetLineValue(G_Iq4500_lowVdc, TorqueIn, G_Iq4500_lowVdc_Lng); // 8000rpm曲线

        iqTemp = GetLineValue(S_Iq, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 4500) && (SpeedRPMIn <= 5000))
    {
        S_Iq[0][0] = 4500;
        S_Iq[0][1] = GetLineValue(G_Iq4500_lowVdc, TorqueIn, G_Iq4500_lowVdc_Lng); // 8000rpm曲线

        S_Iq[1][0] = 5000;
        S_Iq[1][1] = GetLineValue(G_Iq5000_lowVdc, TorqueIn, G_Iq5000_lowVdc_Lng); // 9000rpm曲线

        iqTemp = GetLineValue(S_Iq, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 5000) && (SpeedRPMIn <= 5500))
    {
        S_Iq[0][0] = 5000;
        S_Iq[0][1] = GetLineValue(G_Iq5000_lowVdc, TorqueIn, G_Iq5000_lowVdc_Lng); // 9000rpm曲线

        S_Iq[1][0] = 5500;
        S_Iq[1][1] = GetLineValue(G_Iq5500_lowVdc, TorqueIn, G_Iq5500_lowVdc_Lng); // 10000rpm曲线

        iqTemp = GetLineValue(S_Iq, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 5500) && (SpeedRPMIn <= 6000))
    {
        S_Iq[0][0] = 5500;
        S_Iq[0][1] = GetLineValue(G_Iq5500_lowVdc, TorqueIn, G_Iq5500_lowVdc_Lng); // 10000rpm曲线

        S_Iq[1][0] = 6000;
        S_Iq[1][1] = GetLineValue(G_Iq6000_lowVdc, TorqueIn, G_Iq6000_lowVdc_Lng); // 11000rpm曲线

        iqTemp = GetLineValue(S_Iq, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 6000) && (SpeedRPMIn <= 6500))
    {
        S_Iq[0][0] = 6000;
        S_Iq[0][1] = GetLineValue(G_Iq6000_lowVdc, TorqueIn, G_Iq6000_lowVdc_Lng); // 10000rpm曲线

        S_Iq[1][0] = 6500;
        S_Iq[1][1] = GetLineValue(G_Iq6500_lowVdc, TorqueIn, G_Iq6500_lowVdc_Lng); // 11000rpm曲线

        iqTemp = GetLineValue(S_Iq, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 6500) && (SpeedRPMIn <= 7000))
    {
        S_Iq[0][0] = 6500;
        S_Iq[0][1] = GetLineValue(G_Iq6500_lowVdc, TorqueIn, G_Iq6500_lowVdc_Lng); // 10000rpm曲线

        S_Iq[1][0] = 7000;
        S_Iq[1][1] = GetLineValue(G_Iq7000_lowVdc, TorqueIn, G_Iq7000_lowVdc_Lng); // 11000rpm曲线

        iqTemp = GetLineValue(S_Iq, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 7000) && (SpeedRPMIn <= 7500))
    {
        S_Iq[0][0] = 7000;
        S_Iq[0][1] = GetLineValue(G_Iq7000_lowVdc, TorqueIn, G_Iq7000_lowVdc_Lng);

        S_Iq[1][0] = 7500;
        S_Iq[1][1] = GetLineValue(G_Iq7500_lowVdc, TorqueIn, G_Iq7500_lowVdc_Lng);

        iqTemp = GetLineValue(S_Iq, SpeedRPMIn, 2);
    }
    else if ((SpeedRPMIn > 7500) && (SpeedRPMIn <= 8000))
    {
        S_Iq[0][0] = 7500;
        S_Iq[0][1] = GetLineValue(G_Iq7500_lowVdc, TorqueIn, G_Iq7500_lowVdc_Lng);

        S_Iq[1][0] = 8000;
        S_Iq[1][1] = GetLineValue(G_Iq8000_lowVdc, TorqueIn, G_Iq8000_lowVdc_Lng);

        iqTemp = GetLineValue(S_Iq, SpeedRPMIn, 2);
    }
    else if (SpeedRPMIn > 8000)
    {
        iqTemp = GetLineValue(G_Iq8000_lowVdc, TorqueIn, G_Iq8000_lowVdc_Lng);
    }
    else
    {
        ;
    }// if (RPMIn <= 500)结束

    //CalIdIq_handle.IqOut = iqTemp;                 // 获取Theta IRegs.Theta = iqTemp;
    return iqTemp;
}

// ========================================================================
// 函数名称: cal_ratedVdc_Iq
// 函数功能: 计算iq
// 输    入: VRegs.MotorRPM                 电机转速[-32768, 32767]
//         IRegs.IsGd                     Is给定[-32768, 32767]
// 输    出: IRegs.Theta                    扭矩角[-32768, 32767]
// 扇    入: MotorControl()                 电机控制集成模块
// 扇    出: GetLineValue()                 返回曲线值
// 其它说明: 0.1ms调用1次
// ========================================================================
sint16 cal_ratedVdc_Iq(void)
{
    static sint16 S_Iq1[][2] = {{0, 0}, {0, 0}};   // 定义Iq二次查表曲线
    sint16 iqTemp1 = 0;                            // iq临时变量
    sint16 TorqueIn1 = 0;                          // 查表所需转矩
    sint16 SpeedRPMIn1 = 0;                        // 查表所需转速

    TorqueIn1 = CalIdIq_handle.TorqueIn;            // 获取Is给定IsGd = IRegs.IsGd;
    SpeedRPMIn1 = CalIdIq_handle.SpeedIn;           // 获取电机转速RPMIn = VRegs.MotorRPM;

    if (SpeedRPMIn1 <= 1000)
    {
        iqTemp1 = GetLineValue(G_Iq1000_ratedVdc, TorqueIn1, G_Iq1000_ratedVdc_Lng);
    }
    else if ((SpeedRPMIn1 > 1000) && (SpeedRPMIn1 <= 1990))
    {
        S_Iq1[0][0] = 1000;
        S_Iq1[0][1] = GetLineValue(G_Iq1000_ratedVdc, TorqueIn1, G_Iq1000_ratedVdc_Lng);   // 1000rpm曲线

        S_Iq1[1][0] = 1990;
        S_Iq1[1][1] = GetLineValue(G_Iq1990_ratedVdc, TorqueIn1, G_Iq1990_ratedVdc_Lng); // 2500rpm曲线

        iqTemp1 = GetLineValue(S_Iq1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 1990) && (SpeedRPMIn1 <= 2500))
    {
        S_Iq1[0][0] = 1990;
        S_Iq1[0][1] = GetLineValue(G_Iq1990_ratedVdc, TorqueIn1, G_Iq1990_ratedVdc_Lng); // 2500rpm曲线

        S_Iq1[1][0] = 2500;
        S_Iq1[1][1] = GetLineValue(G_Iq2500_ratedVdc, TorqueIn1, G_Iq2500_ratedVdc_Lng); // 3000rpm曲线

        iqTemp1 = GetLineValue(S_Iq1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 2500) && (SpeedRPMIn1 <= 3000))
    {
        S_Iq1[0][0] = 2500;
        S_Iq1[0][1] = GetLineValue(G_Iq2500_ratedVdc, TorqueIn1, G_Iq2500_ratedVdc_Lng); // 4000rpm曲线

        S_Iq1[1][0] = 3000;
        S_Iq1[1][1] = GetLineValue(G_Iq3000_ratedVdc, TorqueIn1, G_Iq3000_ratedVdc_Lng); // 5000rpm曲线

        iqTemp1 = GetLineValue(S_Iq1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 3000) && (SpeedRPMIn1 <= 3500))
    {
        S_Iq1[0][0] = 3000;
        S_Iq1[0][1] = GetLineValue(G_Iq3000_ratedVdc, TorqueIn1, G_Iq3000_ratedVdc_Lng); // 5000rpm曲线

        S_Iq1[1][0] = 3500;
        S_Iq1[1][1] = GetLineValue(G_Iq3500_ratedVdc, TorqueIn1, G_Iq3500_ratedVdc_Lng); // 6000rpm曲线

        iqTemp1 = GetLineValue(S_Iq1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 3500) && (SpeedRPMIn1 <= 4000))
    {
        S_Iq1[0][0] = 3500;
        S_Iq1[0][1] = GetLineValue(G_Iq3500_ratedVdc, TorqueIn1, G_Iq3500_ratedVdc_Lng); // 6000rpm曲线

        S_Iq1[1][0] = 4000;
        S_Iq1[1][1] = GetLineValue(G_Iq4000_ratedVdc, TorqueIn1, G_Iq4000_ratedVdc_Lng); // 7000rpm曲线

        iqTemp1 = GetLineValue(S_Iq1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 4000) && (SpeedRPMIn1 <= 4500))
    {
        S_Iq1[0][0] = 4000;
        S_Iq1[0][1] = GetLineValue(G_Iq4000_ratedVdc, TorqueIn1, G_Iq4000_ratedVdc_Lng); // 7000rpm曲线

        S_Iq1[1][0] = 4500;
        S_Iq1[1][1] = GetLineValue(G_Iq4500_ratedVdc, TorqueIn1, G_Iq4500_ratedVdc_Lng); // 8000rpm曲线

        iqTemp1 = GetLineValue(S_Iq1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 4500) && (SpeedRPMIn1 <= 5000))
    {
        S_Iq1[0][0] = 4500;
        S_Iq1[0][1] = GetLineValue(G_Iq4500_ratedVdc, TorqueIn1, G_Iq4500_ratedVdc_Lng); // 8000rpm曲线

        S_Iq1[1][0] = 5000;
        S_Iq1[1][1] = GetLineValue(G_Iq5000_ratedVdc, TorqueIn1, G_Iq5000_ratedVdc_Lng); // 9000rpm曲线

        iqTemp1 = GetLineValue(S_Iq1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 5000) && (SpeedRPMIn1 <= 5500))
    {
        S_Iq1[0][0] = 5000;
        S_Iq1[0][1] = GetLineValue(G_Iq5000_ratedVdc, TorqueIn1, G_Iq5000_ratedVdc_Lng); // 9000rpm曲线

        S_Iq1[1][0] = 5500;
        S_Iq1[1][1] = GetLineValue(G_Iq5500_ratedVdc, TorqueIn1, G_Iq5500_ratedVdc_Lng); // 10000rpm曲线

        iqTemp1 = GetLineValue(S_Iq1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 5500) && (SpeedRPMIn1 <= 6000))
    {
        S_Iq1[0][0] = 5500;
        S_Iq1[0][1] = GetLineValue(G_Iq5500_ratedVdc, TorqueIn1, G_Iq5500_ratedVdc_Lng); // 10000rpm曲线

        S_Iq1[1][0] = 6000;
        S_Iq1[1][1] = GetLineValue(G_Iq6000_ratedVdc, TorqueIn1, G_Iq6000_ratedVdc_Lng); // 11000rpm曲线

        iqTemp1 = GetLineValue(S_Iq1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 6000) && (SpeedRPMIn1 <= 6500))
    {
        S_Iq1[0][0] = 6000;
        S_Iq1[0][1] = GetLineValue(G_Iq6000_ratedVdc, TorqueIn1, G_Iq6000_ratedVdc_Lng); // 10000rpm曲线

        S_Iq1[1][0] = 6500;
        S_Iq1[1][1] = GetLineValue(G_Iq6500_ratedVdc, TorqueIn1, G_Iq6500_ratedVdc_Lng); // 11000rpm曲线

        iqTemp1 = GetLineValue(S_Iq1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 6500) && (SpeedRPMIn1 <= 7000))
    {
        S_Iq1[0][0] = 6500;
        S_Iq1[0][1] = GetLineValue(G_Iq6500_ratedVdc, TorqueIn1, G_Iq6500_ratedVdc_Lng); // 10000rpm曲线

        S_Iq1[1][0] = 7000;
        S_Iq1[1][1] = GetLineValue(G_Iq7000_ratedVdc, TorqueIn1, G_Iq7000_ratedVdc_Lng); // 11000rpm曲线

        iqTemp1 = GetLineValue(S_Iq1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 7000) && (SpeedRPMIn1 <= 7500))
    {
        S_Iq1[0][0] = 7000;
        S_Iq1[0][1] = GetLineValue(G_Iq7000_ratedVdc, TorqueIn1, G_Iq7000_ratedVdc_Lng);

        S_Iq1[1][0] = 7500;
        S_Iq1[1][1] = GetLineValue(G_Iq7500_ratedVdc, TorqueIn1, G_Iq7500_ratedVdc_Lng);

        iqTemp1 = GetLineValue(S_Iq1, SpeedRPMIn1, 2);
    }
    else if ((SpeedRPMIn1 > 7500) && (SpeedRPMIn1 <= 8000))
    {
        S_Iq1[0][0] = 7500;
        S_Iq1[0][1] = GetLineValue(G_Iq7500_ratedVdc, TorqueIn1, G_Iq7500_ratedVdc_Lng);

        S_Iq1[1][0] = 8000;
        S_Iq1[1][1] = GetLineValue(G_Iq8000_ratedVdc, TorqueIn1, G_Iq8000_ratedVdc_Lng);

        iqTemp1 = GetLineValue(S_Iq1, SpeedRPMIn1, 2);
    }
    else if (SpeedRPMIn1 > 8000)
    {
        iqTemp1 = GetLineValue(G_Iq8000_ratedVdc, TorqueIn1, G_Iq8000_ratedVdc_Lng);
    }
    else
    {
        ;
    }// if (RPMIn <= 500)结束

    //CalIdIq_handle.IqOut = iqTemp;                 // 获取Theta IRegs.Theta = iqTemp;
    return iqTemp1;
}

// ========================================================================
// 函数名称: cal_highVdc_Iq
// 函数功能: 计算iq
// 输    入: VRegs.MotorRPM                 电机转速[-32768, 32767]
//         IRegs.IsGd                     Is给定[-32768, 32767]
// 输    出: IRegs.Theta                    扭矩角[-32768, 32767]
// 扇    入: MotorControl()                 电机控制集成模块
// 扇    出: GetLineValue()                 返回曲线值
// 其它说明: 0.1ms调用1次
// ========================================================================
sint16 cal_highVdc_Iq(void)
{
    static sint16 S_Iq2[][2] = {{0, 0}, {0, 0}};   // 定义Iq二次查表曲线
    sint16 iqTemp2 = 0;                            // iq临时变量
    sint16 TorqueIn2 = 0;                          // 查表所需转矩
    sint16 SpeedRPMIn2 = 0;                        // 查表所需转速
    
    TorqueIn2 = CalIdIq_handle.TorqueIn;            // 获取Is给定IsGd = IRegs.IsGd;
    SpeedRPMIn2 = CalIdIq_handle.SpeedIn;           // 获取电机转速RPMIn = VRegs.MotorRPM;
    
    if (SpeedRPMIn2 <= 1000)
    {   
        iqTemp2 = GetLineValue(G_Iq1000_highVdc, TorqueIn2, G_Iq1000_highVdc_Lng);
    }
    else if ((SpeedRPMIn2 > 1000) && (SpeedRPMIn2 <= 1990))
    {
        S_Iq2[0][0] = 1000;
        S_Iq2[0][1] = GetLineValue(G_Iq1000_highVdc, TorqueIn2, G_Iq1000_highVdc_Lng);   // 500rpm曲线

        S_Iq2[1][0] = 1990;
        S_Iq2[1][1] = GetLineValue(G_Iq1990_highVdc, TorqueIn2, G_Iq1990_highVdc_Lng); // 1000rpm曲线

        iqTemp2 = GetLineValue(S_Iq2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 1990) && (SpeedRPMIn2 <= 2500))
    {
        S_Iq2[0][0] = 1990;
        S_Iq2[0][1] = GetLineValue(G_Iq1990_highVdc, TorqueIn2, G_Iq1990_highVdc_Lng); // 1000rpm曲线

        S_Iq2[1][0] = 2500;
        S_Iq2[1][1] = GetLineValue(G_Iq2500_highVdc, TorqueIn2, G_Iq2500_highVdc_Lng); // 1500rpm曲线

        iqTemp2 = GetLineValue(S_Iq2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 2500) && (SpeedRPMIn2 <= 3000))
    {
        S_Iq2[0][0] = 2500;
        S_Iq2[0][1] = GetLineValue(G_Iq2500_highVdc, TorqueIn2, G_Iq2500_highVdc_Lng); // 2500rpm曲线

        S_Iq2[1][0] = 3000;
        S_Iq2[1][1] = GetLineValue(G_Iq3000_highVdc, TorqueIn2, G_Iq3000_highVdc_Lng); // 2500rpm曲线

        iqTemp2 = GetLineValue(S_Iq2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 3000) && (SpeedRPMIn2 <= 3500))
    {
        S_Iq2[0][0] = 3000;
        S_Iq2[0][1] = GetLineValue(G_Iq3000_highVdc, TorqueIn2, G_Iq3000_highVdc_Lng); // 2500rpm曲线

        S_Iq2[1][0] = 3500;
        S_Iq2[1][1] = GetLineValue(G_Iq3500_highVdc, TorqueIn2, G_Iq3500_highVdc_Lng); // 3000rpm曲线

        iqTemp2 = GetLineValue(S_Iq2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 3500) && (SpeedRPMIn2 <= 4000))
    {
        S_Iq2[0][0] = 3500;
        S_Iq2[0][1] = GetLineValue(G_Iq3500_highVdc, TorqueIn2, G_Iq3500_highVdc_Lng); // 6000rpm曲线

        S_Iq2[1][0] = 4000;
        S_Iq2[1][1] = GetLineValue(G_Iq4000_highVdc, TorqueIn2, G_Iq4000_highVdc_Lng); // 7000rpm曲线

        iqTemp2 = GetLineValue(S_Iq2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 4000) && (SpeedRPMIn2 <= 4500))
    {
        S_Iq2[0][0] = 4000;
        S_Iq2[0][1] = GetLineValue(G_Iq4000_highVdc, TorqueIn2, G_Iq4000_highVdc_Lng); // 7000rpm曲线

        S_Iq2[1][0] = 4500;
        S_Iq2[1][1] = GetLineValue(G_Iq4500_highVdc, TorqueIn2, G_Iq4500_highVdc_Lng); // 8000rpm曲线

        iqTemp2 = GetLineValue(S_Iq2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 4500) && (SpeedRPMIn2 <= 5000))
    {
        S_Iq2[0][0] = 4500;
        S_Iq2[0][1] = GetLineValue(G_Iq4500_highVdc, TorqueIn2, G_Iq4500_highVdc_Lng); // 8000rpm曲线

        S_Iq2[1][0] = 5000;
        S_Iq2[1][1] = GetLineValue(G_Iq5000_highVdc, TorqueIn2, G_Iq5000_highVdc_Lng); // 9000rpm曲线

        iqTemp2 = GetLineValue(S_Iq2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 5000) && (SpeedRPMIn2 <= 5500))
    {
        S_Iq2[0][0] = 5000;
        S_Iq2[0][1] = GetLineValue(G_Iq5000_highVdc, TorqueIn2, G_Iq5000_highVdc_Lng); // 9000rpm曲线

        S_Iq2[1][0] = 5500;
        S_Iq2[1][1] = GetLineValue(G_Iq5500_highVdc, TorqueIn2, G_Iq5500_highVdc_Lng); // 10000rpm曲线

        iqTemp2 = GetLineValue(S_Iq2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 5500) && (SpeedRPMIn2 <= 6000))
    {
        S_Iq2[0][0] = 5500;
        S_Iq2[0][1] = GetLineValue(G_Iq5500_highVdc, TorqueIn2, G_Iq5500_highVdc_Lng); // 9000rpm曲线

        S_Iq2[1][0] = 6000;
        S_Iq2[1][1] = GetLineValue(G_Iq6000_highVdc, TorqueIn2, G_Iq6000_highVdc_Lng); // 10000rpm曲线

        iqTemp2 = GetLineValue(S_Iq2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 6000) && (SpeedRPMIn2 <= 6500))
    {
        S_Iq2[0][0] = 6000;
        S_Iq2[0][1] = GetLineValue(G_Iq6000_highVdc, TorqueIn2, G_Iq6000_highVdc_Lng); // 9000rpm曲线

        S_Iq2[1][0] = 6500;
        S_Iq2[1][1] = GetLineValue(G_Iq6500_highVdc, TorqueIn2, G_Iq6500_highVdc_Lng); // 10000rpm曲线

        iqTemp2 = GetLineValue(S_Iq2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 6500) && (SpeedRPMIn2 <= 7000))
    {
        S_Iq2[0][0] = 6500;
        S_Iq2[0][1] = GetLineValue(G_Iq6500_highVdc, TorqueIn2, G_Iq6500_highVdc_Lng); // 9000rpm曲线

        S_Iq2[1][0] = 7000;
        S_Iq2[1][1] = GetLineValue(G_Iq7000_highVdc, TorqueIn2, G_Iq7000_highVdc_Lng); // 10000rpm曲线

        iqTemp2 = GetLineValue(S_Iq2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 7000) && (SpeedRPMIn2 <= 7500))
    {
        S_Iq2[0][0] = 7000;
        S_Iq2[0][1] = GetLineValue(G_Iq7000_highVdc, TorqueIn2, G_Iq7000_highVdc_Lng);

        S_Iq2[1][0] = 7500;
        S_Iq2[1][1] = GetLineValue(G_Iq7500_highVdc, TorqueIn2, G_Iq7500_highVdc_Lng);

        iqTemp2 = GetLineValue(S_Iq2, SpeedRPMIn2, 2);
    }
    else if ((SpeedRPMIn2 > 7500) && (SpeedRPMIn2 <= 8000))
    {
        S_Iq2[0][0] = 7500;
        S_Iq2[0][1] = GetLineValue(G_Iq7500_highVdc, TorqueIn2, G_Iq7500_highVdc_Lng);

        S_Iq2[1][0] = 8000;
        S_Iq2[1][1] = GetLineValue(G_Iq8000_highVdc, TorqueIn2, G_Iq8000_highVdc_Lng);

        iqTemp2 = GetLineValue(S_Iq2, SpeedRPMIn2, 2);
    }
    else if (SpeedRPMIn2 > 8000)
    {
        iqTemp2 = GetLineValue(G_Iq8000_highVdc, TorqueIn2, G_Iq8000_highVdc_Lng);
    }
    else
    {
        ;
    }// if (RPMIn <= 500)结束

    //CalIdIq_handle.IqOut = iqTemp;                 // 获取Theta IRegs.Theta = iqTemp;
    return iqTemp2;
}

/*****************************************************************************************************//**
 * @brief return calculate Id output
 *********************************************************************************************************
 * @param
 * @return nothing
 *********************************************************************************************************
 * @author 
 * @date   09/10/2018
 ********************************************************************************************************/
sint16 Get_IdOut(void)
{
    return CalIdIq_handle.IdOut;
}

/*****************************************************************************************************//**
 * @brief return calculate Iq output
 *********************************************************************************************************
 * @param
 * @return nothing
 *********************************************************************************************************
 * @author 
 * @date   09/10/2018
 ********************************************************************************************************/
sint16 Get_IqOut(void)
{
    return CalIdIq_handle.IqOut;
}

/*****************************************************************************************************//**
 * @brief return calculate angleOffset output
 *********************************************************************************************************
 * @param
 * @return nothing
 *********************************************************************************************************
 * @author 
 * @date   09/10/2018
 ********************************************************************************************************/
uint16 Get_Angle_OffsetOut(void)
{
    return angle_offset;
}

/*****************************************************************************************************//**
 * @brief return calculate torque real output
 *********************************************************************************************************
 * @param
 * @return nothing
 *********************************************************************************************************
 * @author 
 * @date   09/10/2018
 ********************************************************************************************************/
sint16 Get_TorqueOut(void)
{
    return torqueReal;
}

/*****************************************************************************************************//**
 * @brief set real torque
 *********************************************************************************************************
 * @param
 * @return nothing
 *********************************************************************************************************
 * @author 
 * @date   09/10/2018
 ********************************************************************************************************/
void Set_RealTrq(sint16 torque)
{
    torqueReal = torque;
}

//==================================NO MORE================================
