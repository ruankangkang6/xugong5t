/*********************************************************************************************************//**
 * @file   utils.c                                                                                           *
 * @author                                                                                    *
 * @brief  Utilities source file.                                                                            *
 *************************************************************************************************************

 *************************************************************************************************************/

/*************************************************************************************************************
 *                                  INCLUDE FILES                                                            *
 *************************************************************************************************************/
#include "utils.h"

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
 * @brief Function used to get 8-bit mask.                                                                   *
 *************************************************************************************************************
 * @param  [in]    index - defines which mask is requested                                                   *
 * @return         8-bit mask.                                                                               *
 *************************************************************************************************************
 * @author                                                                                   *
 * @date                                                                                           *
 *************************************************************************************************************/
uint8 Utils_getBitMask8(const uint8 index)
{
    uint8 retVal;

    static uint8 bitMask[UTILS_UINT8_BIT_MASK_VALS_NUM] =
    {
		0x01, 0x02, 0x04, 0x08,
		0x10, 0x20, 0x40, 0x80
    };

    if(index < UTILS_UINT8_BIT_MASK_VALS_NUM)
    {
        retVal = bitMask[index];
    }
    else
    {
        retVal = UTILS_UINT_BIT_MASK_VALS_NOT_VALID;
    }

    return retVal;
}

/*********************************************************************************************************//**
 * @brief Function used to get 16-bit mask.                                                                  *
 *************************************************************************************************************
 * @param  [in]    index - defines which mask is requested                                                   *
 * @return         16-bit mask.                                                                              *
 *************************************************************************************************************
 * @author                                                                                     *
 * @date                                                                                           *
 *************************************************************************************************************/
uint16 Utils_getBitMask16(const uint8 index)
{
    uint16 retVal;

    static uint16 bitMask[UTILS_UINT16_BIT_MASK_VALS_NUM] =
    {
		0x0001, 0x0002, 0x0004, 0x0008,
		0x0010, 0x0020, 0x0040, 0x0080,
		0x0100, 0x0200, 0x0400, 0x0800,
		0x1000, 0x2000, 0x4000, 0x8000
    };

    if(index < UTILS_UINT16_BIT_MASK_VALS_NUM)
    {
        retVal = bitMask[index];
    }
    else
    {
        retVal = UTILS_UINT_BIT_MASK_VALS_NOT_VALID;
    }

    return retVal;
}

/*********************************************************************************************************//**
 * @brief Function used to get 32-bit mask.                                                                  *
 *************************************************************************************************************
 * @param  [in]    index - defines which mask is requested                                                   *
 * @return         32-bit mask.                                                                              *
 *************************************************************************************************************
 * @author                                                                                    *
 * @date                                                                                           *
 *************************************************************************************************************/
uint32 Utils_getBitMask32(const uint8 index)
{
    uint32 retVal;

    static uint32 bitMask[UTILS_UINT32_BIT_MASK_VALS_NUM] =
    {
            0x00000001U, 0x00000002U, 0x00000004U, 0x00000008U,
            0x00000010U, 0x00000020U, 0x00000040U, 0x00000080U,
            0x00000100U, 0x00000200U, 0x00000400U, 0x00000800U,
            0x00001000U, 0x00002000U, 0x00004000U, 0x00008000U,
            0x00010000U, 0x00020000U, 0x00040000U, 0x00080000U,
            0x00100000U, 0x00200000U, 0x00400000U, 0x00800000U,
            0x01000000U, 0x02000000U, 0x04000000U, 0x08000000U,
            0x10000000U, 0x20000000U, 0x40000000U, 0x80000000U,
    };

    if(index < UTILS_UINT32_BIT_MASK_VALS_NUM)
    {
        retVal = bitMask[index];
    }
    else
    {
        retVal = UTILS_UINT_BIT_MASK_VALS_NOT_VALID;
    }

    return retVal;
}

/*********************************************************************************************************//**
 * @brief Function used to get 32-bit mask for multiple bits.                                                *
 *************************************************************************************************************
 * @param  [in]    index - defines for which mask is requested                                               *
 * @return         32-bit group mask.                                                                        *
 *************************************************************************************************************
 * @author                                                                                    *
 * @date                                                                                          *
 *************************************************************************************************************/
uint32 Utils_getBitMask32Width(const uint8 index)
{
    uint32 retVal;

    static uint32 bitMaskWidth[UTILS_UINT32_BIT_MASK_VALS_NUM] =
    {
		0x00000001U, 0x00000003U, 0x00000007U, 0x0000000FU,
		0x0000001FU, 0x0000003FU, 0x0000007FU, 0x000000FFU,
		0x000001FFU, 0x000003FFU, 0x000007FFU, 0x00000FFFU,
		0x00001FFFU, 0x00003FFFU, 0x00007FFFU, 0x0000FFFFU,
		0x0001FFFFU, 0x0003FFFFU, 0x0007FFFFU, 0x000FFFFFU,
		0x001FFFFFU, 0x003FFFFFU, 0x007FFFFFU, 0x00FFFFFFU,
		0x01FFFFFFU, 0x03FFFFFFU, 0x07FFFFFFU, 0x0FFFFFFFU,
		0x1FFFFFFFU, 0x3FFFFFFFU, 0x7FFFFFFFU, 0xFFFFFFFFU,
    };

    if(index < UTILS_UINT32_BIT_MASK_VALS_NUM)
    {
        retVal = bitMaskWidth[index];
    }
    else
    {
        retVal = UTILS_UINT_BIT_MASK_VALS_NOT_VALID;
    }

    return retVal;
}


/*********************************************************************************************************//**
 * @brief   Checks if the unsigned value is in the range.                                                    *
 * @details If the value is greater-equal than the lower limit, and lesser-equal than the higher limit,      *
 *          it is in range.                                                                                  *
 *************************************************************************************************************
 * @param  [in]    val       - value to check the range on                                                   *
 * @param  [in]    lowLimit  - if value is lesser than lowLimit, value is not in range                       *
 * @param  [in]    highLimit - if value is greater than lowLimit, value is not in range                      *
 * @return         0 if value is in range, 1 if greater, -1 if lesser than the range scope.                  *
 *************************************************************************************************************
 * @author                                                                                    *
 * @date                                                                                          *
 *************************************************************************************************************/
sint8 Utils_outOfRangeU(const uint32 val, const uint32 lowLimit, const uint32 highLimit)
{
    sint8 retVal;

    if (val < lowLimit)
    {
        retVal = -1;
    }
    else if (val > highLimit)
    {
        retVal = 1;
    }
    else
    {
        retVal = 0;
    }

    return retVal;
}

/*********************************************************************************************************//**
 * @brief   Checks if the signed value is in the range.                                                      *
 * @details If the value is greater-equal than the lower limit, and lesser-equal than the higher limit,      *
 *          it is in range.                                                                                  *
 *************************************************************************************************************
 * @param  [in]    val       - value to check the range on                                                   *
 * @param  [in]    lowLimit  - if value is lesser than lowLimit, value is not in range                       *
 * @param  [in]    highLimit - if value is greater than lowLimit, value is not in range                      *
 * @return         0 if value is in range, 1 if greater, -1 if lesser than the range scope.                  *
 *************************************************************************************************************
 * @author                                                                                    *
 * @date                                                                                          *
 *************************************************************************************************************/
sint8 Utils_outOfRange(const sint32 val, const sint32 lowLimit, const sint32 highLimit)
{
    sint8 retVal;

    if (val < lowLimit)
    {
        retVal = -1;
    }
    else if (val > highLimit)
    {
        retVal = 1;
    }
    else
    {
        retVal = 0;
    }

    return retVal;
}

/*********************************************************************************************************//**
 * @brief Gets the absolute (always positive) value of the input value.                                      *
 *************************************************************************************************************
 * @param  [in]    val - integer                                                                             *
 * @return         Absolute value.                                                                           *
 *************************************************************************************************************
 * @author                                                                                    *
 * @date                                                                                           *
 *************************************************************************************************************/
sint32 Utils_abs(const sint32 val)
{
    return ((val >= 0) ? val : -val);
}

/*********************************************************************************************************//**
 * @brief  Get greatest common denominator from two numbers                                                  *
 *************************************************************************************************************
 * @param  [in]    num1 - first number                                                                       *
 * @param  [in]    num2 - second number                                                                      *
 * @return         Greatest common denominator.                                                              *
 *************************************************************************************************************
 * @author                                                                                    *
 * @date                                                                                          *
 *************************************************************************************************************/
uint32 Utils_getGCD(const uint32 num1, const uint32 num2)
{
    uint32 denominator, iter, minNum, maxNum;

    if (num1 > num2)
    {
        minNum = num2;
        maxNum = num1;
    }
    else
    {
        minNum = num1;
        maxNum = num2;
    }

    denominator = 1;
    for (iter = 2u; iter < (minNum / 2u); ++iter)
    {
        while (((minNum % iter) == 0u) && ((maxNum % iter) == 0u))
        {
            minNum /= iter;
            maxNum /= iter;
            denominator *= iter;
        }
    }

    return (denominator);
}

/*********************************************************************************************************//**
 * @brief Reverse array of bytes.                                                                            *
 *************************************************************************************************************
 * @param  [in]            *data      - pointer to the data                                                  *
 * @param  [in, out]        dataCount - data size in bytes                                                   *
 * @return No return value.                                                                                  *
 *************************************************************************************************************
 * @author                                                                                 *
 * @date                                                                                           *
 *************************************************************************************************************/
void Utils_reverse(uint8 *data, const uint8 dataCount)
{
    uint8 i, temp;

    // Run algorithm only to the middle of the array
    for(i = 0; i < (dataCount / 2u); i++)
    {
        temp                     = data[i];
        data[i]                  = data[dataCount - 1u - i];
        data[dataCount - 1u - i] = temp;
    }

    return;
}

/*************************************************************************************************************
 *                                  PRIVATE FUNCTIONS DEFINITION                                             *
 *************************************************************************************************************/


/*************************************************************************************************************
 *                                  END OF FILE                                                              *
 *************************************************************************************************************/
