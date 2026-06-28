/*
 * function.h
 *
 *  Created on: 2021年8月12日
 *      Author: admin
 */

#ifndef APP_CONTROL_FUNCTION_H_
#define APP_CONTROL_FUNCTION_H_

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "Data_Types.h"

/*************************************************************************************************************
 *                                  DEFINES                                                                  *
 *************************************************************************************************************/
#define CTRL_RAD2DEG     ((float32) 57.295779513082)
#define CTRL_DEG2RAD     ((float32) 0.0174532925199)

#define CTRL_PIBY2       ((float32) 1.5707963267949)
#define CTRL_PIBY3       ((float32) 1.0471975511966)
#define CTRL_PIBY4       ((float32) 0.7853981633974)
#define CTRL_PI          ((float32) 3.1415926535898)
#define CTRL_3PIBY2      ((float32) 4.7123889803847)
#define CTRL_2PI         ((float32) 6.2831853071796)

#define CTRL_1BY2        ((float32) 0.5000000000000)
#define CTRL_1BY3        ((float32) 0.3333333333333)
#define CTRL_2BY3        ((float32) 0.6666666666667)
#define CTRL_3BY2        ((float32) 1.5000000000000)
#define CTRL_SQRT3       ((float32) 1.7320508075689)
#define CTRL_SQRT3BY2    ((float32) 0.8660254037844)
#define CTRL_SQRT3BY3    ((float32) 0.5773502691896)
#define CTRL_4BY3        ((float32) 1.3333333333333)
#define CTRL_2SQRT3BY3   ((float32) 1.1547005383792)
#define CTRL_2BYPI       ((float32) 0.6366197723675)
#define CTRL_1POINT05    ((float32) 1.0500000000000)
#define CTRL_1_NUMBER    ((float32) 1.0000000000000)
#define CTRL_0_NUMBER    ((float32) 0.0000000000000)
//正余弦查表函数
#define CTRL_TRIG_LUT_SIZE      (1024u)
#define CTRL_TRIG_LUT_SIZE_4096   (4096u)
static const float32 CTRL_trigLut[CTRL_TRIG_LUT_SIZE][2] =
{
    #include "sineLut360.txt"
};

static const float32 CTRL_trigLut_4096[CTRL_TRIG_LUT_SIZE_4096][2] =
{
    #include "sineLut360_4096.txt"
};
static const float32 CTRL_trigLutFixPoint[CTRL_TRIG_LUT_SIZE][2] =
{
    #include "sineLut360_fix_point.txt"
};

static const float32 CTRL_trigLutFixPoint_4096[CTRL_TRIG_LUT_SIZE_4096][2] =
{
    #include "sineLut360_fix_point_4096.txt"
};

//浮点查表
#define CTRL_SIN_LUT(index)   CTRL_trigLut[index][0]    //!< Sine wave
#define CTRL_COS_LUT(index)   CTRL_trigLut[index][1]    //!< Cosine wave
#define CTRL_SIN_LUT_4096(index)   CTRL_trigLut_4096[index][0]    //!< Sine wave
#define CTRL_COS_LUT_4096(index)   CTRL_trigLut_4096[index][1]    //!< Cosine wave

//定点查表
#define CTRL_SIN_LUT_FIX_POINT(index)   CTRL_trigLutFixPoint[index][0]    //!< Sine wave
#define CTRL_COS_LUT_FIC_POINT(index)   CTRL_trigLutFixPoint[index][1]    //!< Cosine wave
#define CTRL_SIN_LUT_FIX_POINT_4096(index)   CTRL_trigLutFixPoint_4096[index][0]    //!< Sine wave
#define CTRL_COS_LUT_FIC_POINT_4096(index)   CTRL_trigLutFixPoint_4096[index][1]    //!< Cosine wave
/*************************************************************************************************************
 *                                  ENUMERATIONS                                                             *
 *************************************************************************************************************/


/*************************************************************************************************************
 *                                  UNIONS                                                                   *
 *************************************************************************************************************/


/*************************************************************************************************************
 *                                  DATA TYPES                                                               *
 *************************************************************************************************************/



/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DECLARATION                                             *
 *************************************************************************************************************/
typedef struct LookUpTable_Struct
{
    uint32 pooled[2];
} LookUpTable_S;

/*************************************************************************************************************
 *                                  PUBLIC FUNCTIONS DECLARATION                                             *
 *************************************************************************************************************/
// 二维查表
sint16 GetLineValue(sint16 A_array[][2], sint16 x0, uint16 length);//int32,int16,Uint16
sint16 getMaxOfThree_int16(sint16 dataA, sint16 dataB, sint16 dataC);
float32 getMaxOfThree_fp32(float32 dataA, float32 dataB, float32 dataC);
sint16 getMaxOfTwo(sint16 dataA, sint16 dataB);
float32 MDL_CTRL_ramp(float32 in, float32 out, float32 step);
//增加两个函数
float32 Get_Abs_Value(float32 Value);
float32 lookup_Table_Degree2(float32 u0, float32 u1, const float32 bp0[], const float32 bp1[], const float32 table[], const uint32 maxIndex[], uint32 stride);
float32 getMinOfThree_fp32(float32 dataA, float32 dataB, float32 dataC);
float32 Dynamic_Saturation(float32 Input, float32 UpLmt, float32 DownLmt);

//1-D查表
float32 lookup_Table_Degree1(float32 u0, const float32 bp0[], const float32 table[], uint32 maxIndex);
//2-D查表
float32 lookup_Table_Degree2(float32 u0, float32 u1, const float32 bp0[],const float32 bp1[], const float32 table[], const uint32 maxIndex[], uint32 stride);
#endif /* APP_CONTROL_FUNCTION_H_ */
