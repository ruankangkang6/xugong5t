#ifndef __XCP_H__
#define __XCP_H__
#include "def.h"

#define Uint8  uint8
#define Uint16 uint16
#define Uint32 uint32
#define XCP_REQ_ID  (UDS_PHY_ADDR+0x10)
#define XCP_RES_ID  (UDS_RES_ADDR+0x10)


// ===================== XCP 配置 =====================
#define XCP_STATION_ID          0x01
#define XCP_MAX_CTO             8
#define XCP_MAX_DTO             8
#define XCP_MAX_DAQ_LISTS       1
#define XCP_MAX_ODT_ENTRIES     7

// ===================== XCP 命令码 =====================
#define XCP_CMD_CONNECT         0xFF
#define XCP_CMD_DISCONNECT      0xFE
#define XCP_CMD_GET_STATUS      0xFD
#define XCP_CMD_SYNCH           0xFC
#define XCP_CMD_SET_MTA         0xF6
#define XCP_CMD_UPLOAD          0xF5
#define XCP_CMD_SHORT_UPLOAD    0xF4
#define XCP_CMD_SHORT_DOWNLOAD  0xF3
#define XCP_CMD_DOWNLOAD        0xF0
#define XCP_CMD_SET_DAQ_PTR     0xE2
#define XCP_CMD_WRITE_DAQ       0xE1
#define XCP_CMD_SET_DAQ_LIST    0xE0
#define XCP_CMD_START_STOP_DAQ  0xDE

// ===================== XCP 响应码 =====================
#define XCP_RES_POSITIVE        0x00
#define XCP_RES_ERROR_CMD_UNKNOWN   0x20
#define XCP_RES_ERROR_CMD_SYNTAX    0x22
#define XCP_RES_ERROR_OUT_OF_RANGE  0x23
#define XCP_RES_ERROR_ACCESS_LOCKED 0x24

// ===================== 数据结构 =====================
typedef struct {
    Uint32 address;
    Uint8 size;
    Uint8 extension;
} XCP_ODT_ENTRY;

typedef struct {
    Uint8 daqListNumber;
    Uint8 odtCount;
    Uint8 odt[XCP_MAX_DAQ_LISTS];
    Uint8 eventChannel;
    Uint16 cycleCount;
    Uint16 currentCycle;
} XCP_DAQ_LIST;

typedef struct {
    Uint8 odtNumber;
    Uint8 entryCount;
    XCP_ODT_ENTRY entries[XCP_MAX_ODT_ENTRIES];
} XCP_ODT;

typedef struct {
    Uint8 pid;
    Uint8 dat[XCP_MAX_CTO];
} XCP_MSG_PACKET;
typedef struct
{
    uint16 xcpMiss;
    uint16 xcpUpd;
    uint16 xcpNever;

    uint16 xcpSession;
    XCP_MSG_PACKET txMsg;
    XCP_MSG_PACKET rxMsg;
}XCP_DEV_T;
extern void XCP_ReceiveMessageHandle(Uint8 *pdat,Uint16 len);
extern void XCP_InitTask(void);
extern void XCP_MainTask(void);
#endif
