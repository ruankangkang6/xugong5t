/*****************************************************************************************************//**
 * @file   ctrl_errors.h
 * @author 
 * @brief  APP common errors header file.
 *********************************************************************************************************

 ********************************************************************************************************/
#ifndef CTRL_ERRORS_H
#define CTRL_ERRORS_H

/*********************************************************************************************************
 *                       INCLUDE FILES
 ********************************************************************************************************/

/*********************************************************************************************************
 *                       DEFINES
 ********************************************************************************************************/

/*********************************************************************************************************
 *                       ENUMERATIONS
 ********************************************************************************************************/
//! Enumerator holding errors
typedef enum ERR_ENUM {
    // General error messages
    ERR_OK,                              //!< No error
    ERR_OK_OVERRUN,                      //!< Overrun occurred
    ERR_INVALID_ARG,                     //!< Invalid arguments
    ERR_INVALID_CONFIG,                  //!< Invalid configuration
    ERR_NOT_SUPPORTED,                   //!< Operation not supported
    ERR_TIMEOUT,                         //!< Timeout
    ERR_UNKNOWN_ERROR,                   //!< Unknown error occurred
    ERR_NULL,                            //!< Unexpected NULL pointer encountered
    ERR_ALREADY_INITIALIZED,             //!< Already initialized
    ERR_NOT_INITIALIZED,                 //!< Not initialized
    ERR_SPURIOUS_INTERRUPT,              //!< interrupt not properly enabled
    ERR_NULL_PTR,						 //!< ¿ÕÖ¸Õë´íÎó
    ERR_FAIL,                            //!< Í¨ÓÃ´íÎó
    ERR_BUSY,
    ERR_PARITY,	
    ERR_FIFO_EMPTY,                      //!< FIFO is empty
    ERR_FIFO_FULL,                       //!< FIFO is full
    ERR_HANDLE_NOT_INTIALIZED,

    // BOOT LOADER
    ERR_BL_WRONG_SEQUENCE,
    ERR_BL_WRONG_FLASH_SECTOR,
    
    // FLASH
    ERR_FLASH_INPUT_SIZE_ZERO,
    ERR_FLASH_PROGRAM_BUSY,
    ERR_FLASH_PROGRAM_FAIL,
    ERR_FLASH_PROGRAM_IN_INTERLOCK,
    ERR_FLASH_PROGRAM_NOT_DONE,
    ERR_FLASH_ERASE_BUSY,
    ERR_FLASH_NOT_EXECUTING_ERASE,
    ERR_FLASH_ERASE_SUSPENDED,
    ERR_FLASH_ERASE_IN_INTERLOCK,
    ERR_FLASH_ERASE_IN_PROGRESS,
    ERR_FLASH_PROGRAM_BAD_ALIGNMENT,
    ERR_FLASH_PROGRAM_VERIFY_FAIL,
    ERR_FLASH_ERASE_VERIFY_FAIL,
    
    // SOFTWARE WATCHDOG TIMER
    ERR_SWT_HARD_LOCK_ON,                //!< Hard lock is on - unable to unlock

    //voltage discharge error
    ERR_VOLTAGE_DISCHARGE_VOLTAGE_TOO_LOW,
    ERR_VOLTAGE_DISCHARGE_OVER_TIME,
    ERR_VOLTAGE_DISCHARGE_FAILURE,


} ERR_E;

/*************************************************************************************************************
*                                  DATA STRUCTURES                                                          *
*************************************************************************************************************/

/*************************************************************************************************************
 *                                  GLOBAL VARIABLES DECLARATION                                             *
 *************************************************************************************************************/


#endif // #ifndef ERRORS_H_

/*********************************************************************************************************
 *                       END OF FILE
 ********************************************************************************************************/
