#ifndef __FBL_CFG_H__
#define __FBL_CFG_H__

#define FBL_UPGRADE_FLAG  (*(volatile uint32 *)(0xBFF0))
#define APP_RUNNING_FLAG  (*(volatile uint32 *)(0xBFF2))
#define APP_CAN_BAUD_RATE (*(volatile uint32 *)(0xBFF4))
#define ECU_CAN_ADDRESS   (*(volatile uint32 *)(0xBFF8))

#define BOOT_ADDR   (0x00300000)

#define APP_A_ADDR      (0x00300000)
#define APPA_MSG_ADD    (0x00337000)
#define APP_B_ADDR      (0x00300000)
#define APPB_MSG_ADD    (0x00337000)
#define APP_FLASH_SIZE  (0x00070000)

#define FBL_MSG_FLG     (0xAA55A500)
#define APPA_RUN_FLG    (0xAA55A541)
#define APPB_RUN_FLG    (0xAA55A542)
#define FBL_UPG_FLG     (0x55AAA5A0)

#define FBL_TO_APP_DELAY		(50u)
#endif
