#include"Data_Types.h"
#include "function.h"

// 内部函数声明,供外部使用-------------------------------------------------

//=========================================================================
// 函数名称:GetLineValue
// 函数功能:查表
// 输    入:A_array[][2]            输入数组曲线
//          x0                      输入值
//          length                  曲线点
// 输    出:y0                      查表所得值
// 扇    入:
//          cal_lowVdc_Iq()           计算扭矩角
//          cal_lowVdc_Id()               求Is给定值
// 扇    出:无
// 其它说明:无
//=========================================================================
#pragma CODE_SECTION(GetLineValue, ".TI.ramfunc");
sint16 GetLineValue(sint16 A_array[][2], sint16 x0, uint16 length)//sint16 A_array[][2]
{
    sint16 Yaxis = 0;                                // Y轴数据
    sint16 Left = 0;                                 // 循环变量右值
    sint16 Middle = 0;                               // 中间值
    sint16 Right = 0;                                // 循环变量左值
    sint16 CalFlag = 0;
    
    if (x0 <= A_array[0][0])                         // 限制最小值
    {
        Yaxis = A_array[0][1];
    }
    else if (x0 >= A_array[length - 1][0])          // 限制最大值
    {
        Yaxis = A_array[length - 1][1];
    }
    else                                            // 二分查表算法
    {
        Right = length;
        while (Left < Right - 1)                    // 循环比较，不满足左
        {                                           // 值小于右值时退出
        
            Middle = (Left + Right) >> 1;           // 取中间值
            
            if (x0 < A_array[Middle][0])            // 若X小于中间值对应的
            {                                       // 值，则右值等于中间值
                Right = Middle;
            }
            else if (x0 > A_array[Middle][0])       // 否则左值等于中间值
            {
                Left = Middle;
            }
            else
            {
                Yaxis = A_array[Middle][1];
                CalFlag = 1;
                break;
            }
        }
        
        sint16 temp_y = 0;
        sint16 temp_y0 = 0;
        sint16 temp_x = 0;
        sint16 temp_x0 = 0;
        float k = 0;

        // 根据二分法计算的i值进行内差运算---------------------------------
        if (CalFlag == 0)
        {
//            Yaxis = (sint16)(A_array[Left + 1][1] - A_array[Left][1]) \
//                    * (x0 - A_array[Left][0]) / (A_array[Left + 1][0] - A_array[Left][0]) \
//                    + A_array[Left][1];

            temp_y = (A_array[Left + 1][1] - A_array[Left][1]);
            temp_x0 = (x0 - A_array[Left][0]);
            temp_x = (A_array[Left + 1][0] - A_array[Left][0]);
            k = (float)(temp_y) / ((float)(temp_x));
            temp_y0 = (sint16)(k * temp_x0);

            Yaxis = temp_y0 + A_array[Left][1];
        }
    }
    return (Yaxis);
}

/*********************************************************************************************************//**
 * @brief 三维查表. to_do
 *************************************************************************************************************
 * @param  [out]
 * @return No return value.
 *************************************************************************************************************
 * @exception ERR_FAIL - unexpected value was processed
 *************************************************************************************************************
 * @author 
 * @date   2018-12-03
 ************************************************************************************************************/

//Add by
float32 Get_Abs_Value(float32 Value)
{
    return ((Value>0.0f) ? Value : (-Value));
}
//线性插值
float32 Fcn_LinearInsert(float32 Udc_Low, float32 Udc_High, float32 Udc, float32 I_Low, float32 I_High)
{
    return ((Udc-Udc_Low)*I_High+(Udc_High-Udc)*I_Low)/(Udc_High-Udc_Low);
}
//二维查表
float32 lookup_Table_Degree2(float32 u0, float32 u1, const float32 bp0[], const float32 bp1[], const float32 table[], const uint32 maxIndex[], uint32 stride)
{
  float32 y;
  float32 frac;
  uint32 bpIndices[2];
  float32 fractions[2];
  float32 yR_1d;
  uint32 iRght;
  uint32 bpIdx;
  uint32 iLeft;
  if (u0 <= bp0[0U]) {
    iLeft = 0U;
    frac = 0.0F;
  } else if (u0 < bp0[maxIndex[0U]]) {
    bpIdx = maxIndex[0U] >> 1U;
    iLeft = 0U;
    iRght = maxIndex[0U];
    while (iRght - iLeft > 1U) {
      if (u0 < bp0[bpIdx]) {
        iRght = bpIdx;
      } else {
        iLeft = bpIdx;
      }
      bpIdx = (iRght + iLeft) >> 1U;
    }
    frac = (u0 - bp0[iLeft]) / (bp0[iLeft + 1U] - bp0[iLeft]);
  } else {
    iLeft = maxIndex[0U];
    frac = 0.0F;
  }
  fractions[0U] = frac;
  bpIndices[0U] = iLeft;
  if (u1 <= bp1[0U]) {
    iLeft = 0U;
    frac = 0.0F;
  } else if (u1 < bp1[maxIndex[1U]]) {
    bpIdx = maxIndex[1U] >> 1U;
    iLeft = 0U;
    iRght = maxIndex[1U];
    while (iRght - iLeft > 1U) {
      if (u1 < bp1[bpIdx]) {
        iRght = bpIdx;
      } else {
        iLeft = bpIdx;
      }
      bpIdx = (iRght + iLeft) >> 1U;
    }
    frac = (u1 - bp1[iLeft]) / (bp1[iLeft + 1U] - bp1[iLeft]);
  } else {
    iLeft = maxIndex[1U];
    frac = 0.0F;
  }
  bpIdx = iLeft * stride + bpIndices[0U];
  if (bpIndices[0U] == maxIndex[0U]) {
    y = table[bpIdx];
  } else {
    y = (table[bpIdx + 1U] - table[bpIdx]) * fractions[0U] + table[bpIdx];
  }
  if (iLeft == maxIndex[1U]) {
  } else {
    bpIdx += stride;
    if (bpIndices[0U] == maxIndex[0U]) {
      yR_1d = table[bpIdx];
    } else {
      yR_1d = (table[bpIdx + 1U] - table[bpIdx]) * fractions[0U] + table[bpIdx];
    }
    y += (yR_1d - y) * frac;
  }
  return y;
}

/*********************************************************************************************************//**
 * @brief 三组数据求最大值sint16.
 *************************************************************************************************************
 * @param  [out]
 * @return No return value.
 *************************************************************************************************************
 * @exception ERR_FAIL - unexpected value was processed
 *************************************************************************************************************
 * @author 
 * @date   2018-12-03
 ************************************************************************************************************/
sint16 getMaxOfThree_int16(sint16 dataA,sint16 dataB,sint16 dataC)
{
    sint16 max;

    max = dataA;

    if(max < dataB)
    {
        max = dataB;
    }

    if(max < dataC)
    {
        max = dataC;
    }

    return max;

}

/*********************************************************************************************************//**
 * @brief 三组数据求最大值float32.
 *************************************************************************************************************
 * @param  [out]
 * @return No return value.
 *************************************************************************************************************
 * @exception ERR_FAIL - unexpected value was processed
 *************************************************************************************************************
 * @author 
 * @date   2018-12-03
 ************************************************************************************************************/
float32 getMaxOfThree_fp32(float32 dataA, float32 dataB, float32 dataC)
{
    float32 max;

    max = dataA;

    if (max < dataB)
    {
        max = dataB;
    }
    else if (max < dataC)
    {
        max = dataC;
    }
    else
    {
        ;
    }

    return max;

}

/*********************************************************************************************************//**
 * @brief 三组数据求最小值float32.
 *************************************************************************************************************
 * @param  [out]
 * @return No return value.
 *************************************************************************************************************
 * @exception ERR_FAIL - unexpected value was processed
 *************************************************************************************************************
 * @author 
 * @date   2018-12-03
 ************************************************************************************************************/

float32 getMinOfThree_fp32(float32 dataA, float32 dataB, float32 dataC)
{
    float32 min;
    min = dataA;
    if (min > dataB)
    {
        min = dataB;
    }
    else if (min > dataC)
    {
        min = dataC;
    }
    else
    {
        ;
    }
    return min;
}

/*********************************************************************************************************//**
 * @brief 两组组数据求最大值.
 *************************************************************************************************************
 * @param  [out]
 * @return No return value.
 *************************************************************************************************************
 * @exception ERR_FAIL - unexpected value was processed
 *************************************************************************************************************
 * @author 
 * @date   2018-12-03
 ************************************************************************************************************/
sint16 getMaxOfTwo(sint16 dataA,sint16 dataB)
{
    sint16 max;

    max = dataA;

    if(max < dataB)
    {
        max = dataB;
    }

    return max;

}

float32 Dynamic_Saturation(float32 Input, float32 UpLmt, float32 DownLmt)
{
    float32 Output;
    if (Input > UpLmt)
    {
        Output = UpLmt;
    }
    else if (Input < DownLmt)
    {
        Output = DownLmt;
    }
    else 
    {
      Output = Input;
    }
   return Output;
}
/*********************************************************************************************************//**
 * @brief 平滑函数.
 *************************************************************************************************************
 * @param  [in/out]        *io - pointer to control I/O structure
 * @return No return value.
 *************************************************************************************************************
 * @exception No exceptions.
 *************************************************************************************************************
 * @author
 * @date
 ************************************************************************************************************/
float32 MDL_CTRL_ramp(float32 in, float32 out, float32 step)
{
    if ((in - out) > step)    // IsIn  IsStepOut
    {
        out += step;
    }
    else if ((out - in) > step)
    {
        out -= step;
    }
    else
    {
        out = in;
    }

    return out;
}

//1-D查表
 float32 lookup_Table_Degree1(float32 u0, const float32 bp0[], const float32 table[], uint32 maxIndex)
{
  float32 y;
  float32 frac;
  uint32 iRght;
  uint32 iLeft;
  uint32 bpIdx;

  /* Column-major Lookup 1-D
     Search method: 'binary'
     Use previous index: 'off'
     Interpolation method: 'Linear point-slope'
     Extrapolation method: 'Clip'
     Use last breakpoint for index at or above upper limit: 'on'
     Remove protection against out-of-range input in generated code: 'off'
   */
  /* Prelookup - Index and Fraction
     Index Search method: 'binary'
     Extrapolation method: 'Clip'
     Use previous index: 'off'
     Use last breakpoint for index at or above upper limit: 'on'
     Remove protection against out-of-range input in generated code: 'off'
   */
  if (u0 <= bp0[0U]) {
    iLeft = 0U;
    frac = 0.0F;
  } else if (u0 < bp0[maxIndex]) {
    /* Binary Search */
    bpIdx = maxIndex >> 1U;
    iLeft = 0U;
    iRght = maxIndex;
    while (iRght - iLeft > 1U) {
      if (u0 < bp0[bpIdx]) {
        iRght = bpIdx;
      } else {
        iLeft = bpIdx;
      }

      bpIdx = (iRght + iLeft) >> 1U;
    }

    frac = (u0 - bp0[iLeft]) / (bp0[iLeft + 1U] - bp0[iLeft]);
  } else {
    iLeft = maxIndex;
    frac = 0.0F;
  }

  /* Column-major Interpolation 1-D
     Interpolation method: 'Linear point-slope'
     Use last breakpoint for index at or above upper limit: 'on'
     Overflow mode: 'portable wrapping'
   */
  if (iLeft == maxIndex) {
    y = table[iLeft];
  } else {
    y = (table[iLeft + 1U] - table[iLeft]) * frac + table[iLeft];
  }

  return y;
}


// ==================================NO MORE===============================
