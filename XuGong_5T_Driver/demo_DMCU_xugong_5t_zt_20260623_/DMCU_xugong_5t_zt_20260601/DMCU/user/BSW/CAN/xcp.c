//#include <string.h>
#include "def.h"
#include "xcp.h"
#include "uds.h"
#include "nvm.h"
#include "can.h"

// ===================== Global Variables =====================
XCP_DEV_T tXcpDev={1,0,};

volatile Uint8 xcpSession = 0;
volatile Uint8 xcpResourceLock = 0;
volatile Uint8 xcpDAQRunning = 0;
volatile XCP_DAQ_LIST xcpDAQList;
volatile XCP_ODT xcpODT;
volatile Uint32 xcpDAQPtr = 0;
volatile Uint32 downloadAddress = 0;
volatile Uint32 downloadSize = 0;
volatile Uint32 downloadIndex = 0;

// MTA (Memory Transfer Address)
volatile Uint32 xcpMtaAddr = 0;
volatile Uint8  xcpMtaExt = 0;

// ===================== Address Range Check =====================
// TMS320F28335 Memory Map (16-bit word addressable):
//   M0/M1 RAM:  0x000000 ~ 0x000800
//   L0-L3 RAM:  0x008000 ~ 0x00C000 (program/ramfuncs)
//   L4-L7 RAM:  0x00C000 ~ 0x010000 (data)
//   Flash:      0x300000 ~ 0x340000
//   OTP:        0x380400 ~ 0x380800
#define XCP_RAM_START   0x000000UL
#define XCP_RAM_END     0x010000UL
#define XCP_FLASH_START 0x300000UL
#define XCP_FLASH_END   0x340000UL

void XCP_ReceiveMessageHandle(Uint8 *pdat,Uint16 len);
void XCP_InitTask(void);
void XCP_MainTask(void);

static Uint8 XCP_IsAddressValid(Uint32 address, Uint8 size)
{
    Uint8 ret = 0;
    if((address >= XCP_RAM_START) && ((address + size) <= XCP_RAM_END))
    {
        ret = 1;
    }
    else if((address >= XCP_FLASH_START) && ((address + size) <= XCP_FLASH_END))
    {
        ret = 1;
    }
    return ret;
}

static Uint8 XCP_IsAddressWritable(Uint32 address, Uint8 size)
{
    Uint8 ret = 0;
    // Only allow writing to RAM
    if((address >= XCP_RAM_START) && ((address + size) <= XCP_RAM_END))
    {
        ret = 1;
    }
    return ret;
}

#if 1
void XCP_ReceiveMessageHandle(Uint8 *pdat,Uint16 len)
{
    tXcpDev.xcpMiss = 0;
    tXcpDev.xcpNever= 0;
    tXcpDev.xcpUpd  = 1;

    tXcpDev.rxMsg.pid    = pdat[0];
    tXcpDev.rxMsg.dat[0] = pdat[1];
    tXcpDev.rxMsg.dat[1] = pdat[2];
    tXcpDev.rxMsg.dat[2] = pdat[3];
    tXcpDev.rxMsg.dat[3] = pdat[4];
    tXcpDev.rxMsg.dat[4] = pdat[5];
    tXcpDev.rxMsg.dat[5] = pdat[6];
    tXcpDev.rxMsg.dat[6] = pdat[7];
}

// ===================== XCP Send =====================
void XCP_SendMessage(const Uint32 can_id,uint16 *pbuf,Uint16 len)
{
    CAN_CanbSendMessage(XCP_RES_ID,pbuf,len);
}

void XCP_SendPositiveResponse(Uint8 pid, Uint8 *pdat, Uint8 len)
{
    Uint16 i;
    // C28x CAN driver expects uint16 array: each element packs 2 CAN bytes
    // pbuf[0] = byte0(low) | byte1(high<<8), pbuf[1] = byte2 | byte3<<8, ...
    Uint8 raw[8] = {0,0,0,0,0,0,0,0};
    Uint16 packed[4] = {0,0,0,0};

    raw[0] = 0xFF;  // PID = positive response
    for(i = 0; i < 7; i++)
    {
        raw[i + 1] = pdat[i];
    }
    // Pack 8 bytes into 4 words for CAN driver
    for(i = 0; i < 4; i++)
    {
        packed[i] = (raw[i * 2]) | ((Uint16)raw[i * 2 + 1] << 8);
    }
    CAN_CanbSendMessage(XCP_RES_ID, packed, len+1);
}

void XCP_SendError(Uint8 errorCode)
{
    Uint16 packed[4] = {0,0,0,0};
    packed[0] = 0xFE | ((Uint16)errorCode << 8);  // byte0=0xFE, byte1=errorCode
    CAN_CanbSendMessage(XCP_RES_ID, packed, 2);
}

// ===================== Memory Access (C28x word-addressed) =====================
// C28x minimum addressable unit = 16-bit word. No native 8-bit type.
// XCP "size" from host: 1=1byte, 2=2bytes(1 word), 4=4bytes(2 words)
// We treat: size 1 or 2 -> read 1 word, size 4 -> read 2 words (Uint32)

Uint32 XCP_ReadMemory(Uint32 address, Uint8 size)
{
    volatile Uint16 *ptr;
    Uint32 ret;
    if(!XCP_IsAddressValid(address, size))
    {
        return 0;
    }
    ptr = (volatile Uint16 *)address;
    switch(size)
    {
        case 1:
        {
            ret = (*ptr)&0x00FF;
            break;
        }
        case 2:
        {
            ret = *ptr;
            break;
        }
        case 4:
        {
            ret = *ptr++;
            ret += ((Uint32)(*ptr)<<16);
            break;
        }
        default:
        {
            ret = 0;
        }
    }
    return ret;
}

void XCP_WriteMemory(Uint32 address, Uint32 value, Uint8 size)
{
    volatile Uint16 *ptr;
    if(!XCP_IsAddressWritable(address, size))
    {
        return;
    }
    ptr = (volatile Uint16 *)address;
    switch(size) {
        case 1:  ptr[0] = (Uint16)(value & 0xFFU); break;
        case 2:  ptr[0] = (Uint16)(value & 0xFFFFU); break;
        case 4:  ptr[0] = (Uint16)(value & 0xFFFFU);
                 ptr[1] = (Uint16)((value >> 16) & 0xFFFFU); break;
        default: break;
    }
}

// ===================== DAQ Handler =====================
void XCP_HandleDAQ(void)
{
    Uint8 i;

    if(!xcpDAQRunning) return;

    xcpDAQList.currentCycle++;
    if(xcpDAQList.currentCycle < xcpDAQList.cycleCount) return;
    xcpDAQList.currentCycle = 0;

    {
        XCP_MSG_PACKET dtoPacket;
        Uint8 dataIndex = 0;
        Uint16 packed[4] = {0,0,0,0};
        Uint8 raw[8] = {0,0,0,0,0,0,0,0};
        dtoPacket.pid = xcpDAQList.odt[0];

        for(i = 0; i < xcpODT.entryCount; i++)
        {
            XCP_ODT_ENTRY *entry = (XCP_ODT_ENTRY *)&xcpODT.entries[i];
            Uint32 value = XCP_ReadMemory(entry->address, entry->size);

            if((dataIndex + entry->size) > (XCP_MAX_DTO - 1))
            {
                break;
            }

            switch(entry->size) {
                case 4:
                    dtoPacket.dat[dataIndex++] = (value >> 24) & 0xFF;
                    dtoPacket.dat[dataIndex++] = (value >> 16) & 0xFF;
                    dtoPacket.dat[dataIndex++] = (value >> 8) & 0xFF;
                    dtoPacket.dat[dataIndex]   = value & 0xFF;
                    break;
                case 2:
                    dtoPacket.dat[dataIndex++] = (value >> 8) & 0xFF;
                    dtoPacket.dat[dataIndex]   = value & 0xFF;
                    break;
                case 1:
                    dtoPacket.dat[dataIndex] = value & 0xFF;
                    break;
                default:
                    break;
            }
        }
        // Pack into uint16 for CAN driver
        raw[0] = dtoPacket.pid;
        for(i = 0; i < dataIndex; i++)
        {
            raw[i + 1] = dtoPacket.dat[i];
        }
        for(i = 0; i < 4; i++)
        {
            packed[i] = (raw[i * 2]) | ((Uint16)raw[i * 2 + 1] << 8);
        }
        CAN_CanbSendMessage(XCP_RES_ID, packed, dataIndex + 1);
    }
}

// ===================== XCP Command Handler =====================
void XCP_ProcessCommand(void)
{
    Uint8 i;
    Uint8 pid = tXcpDev.rxMsg.pid;
    Uint8 *pdat = tXcpDev.rxMsg.dat;
    Uint8 response[XCP_MAX_CTO] = {0};

    switch(pid) {
        // ----- Connection -----
        case XCP_CMD_CONNECT:
            xcpSession = 1;
            tXcpDev.xcpSession = 1;
            response[0] = 0x01;  // RESOURCE: CAL/PAG available
            response[1] = 0x00;  // COMM_MODE_BASIC: byte order LSB, AG=BYTE
            response[2] = XCP_MAX_CTO;
            response[3] = XCP_MAX_DTO;
            response[4] = 0x00;
            response[5] = 0x01;  // XCP Protocol Version 1.0
            response[6] = 0x01;  // XCP Transport Version 1.0
            xcpResourceLock = 0;
            XCP_SendPositiveResponse(pid, response, 7);
            break;

        case XCP_CMD_DISCONNECT:
            xcpSession = 0;
            xcpDAQRunning = 0;
            XCP_SendPositiveResponse(pid, NULL, 0);
            break;

        case XCP_CMD_GET_STATUS:
            response[0] = 0x00;
            response[1] = 0x00;
            response[2] = 0x00;
            response[3] = 0x00;
            response[4] = 0x00;
            XCP_SendPositiveResponse(pid, response, 5);
            break;

        case XCP_CMD_SYNCH:
            XCP_SendPositiveResponse(pid, NULL, 0);
            break;

        // ----- SET_MTA -----
        case XCP_CMD_SET_MTA: {
            xcpMtaExt  = pdat[2];
            xcpMtaAddr = ((Uint32)pdat[3] << 24)
                       | ((Uint32)pdat[4] << 16)
                       | ((Uint32)pdat[5] << 8)
                       | (Uint32)pdat[6];
            XCP_SendPositiveResponse(pid, NULL, 0);
            break;
        }

        // ----- UPLOAD: read from MTA address -----
        case XCP_CMD_UPLOAD: {
            Uint8 size = pdat[0];
            Uint32 value;

            if(XCP_IsAddressValid(xcpMtaAddr, size) == 0U)
            {
                XCP_SendError(XCP_RES_ERROR_OUT_OF_RANGE);
                break;
            }

            value = XCP_ReadMemory(xcpMtaAddr, size);

            if(size == 1U)
            {
                response[0] = (Uint8)(value & 0xFFU);
            }
            else if(size == 2U)
            {
                response[0] = (Uint8)((value >> 8) & 0xFFU);
                response[1] = (Uint8)(value & 0xFFU);
            }
            else if(size == 4U)
            {
                response[0] = (Uint8)((value >> 24) & 0xFFU);
                response[1] = (Uint8)((value >> 16) & 0xFFU);
                response[2] = (Uint8)((value >> 8) & 0xFFU);
                response[3] = (Uint8)(value & 0xFFU);
            }

            // MTA auto-increment: +1 word for size<=2, +2 words for size==4
            if(size <= 2U)
            {
                xcpMtaAddr += 1;
            }
            else
            {
                xcpMtaAddr += 2;
            }

            XCP_SendPositiveResponse(pid, response, size);
            break;
        }

        // ----- SHORT_UPLOAD -----
        case XCP_CMD_SHORT_UPLOAD: {
            Uint8 size = pdat[0];
            Uint32 address = ((Uint32)pdat[3] << 24)
                           | ((Uint32)pdat[4] << 16)
                           | ((Uint32)pdat[5] << 8)
                           | (Uint32)pdat[6];
            Uint32 value;

            if(XCP_IsAddressValid(address, size) == 0U)
            {
                XCP_SendError(XCP_RES_ERROR_OUT_OF_RANGE);
                break;
            }

            value = XCP_ReadMemory(address, size);

            if(size == 1U)
            {
                response[0] = (Uint8)(value & 0xFFU);
            }
            else if(size == 2U)
            {
                response[0] = (Uint8)((value >> 8) & 0xFFU);
                response[1] = (Uint8)(value & 0xFFU);
            }
            else if(size == 4U)
            {
                response[0] = (Uint8)((value >> 24) & 0xFFU);
                response[1] = (Uint8)((value >> 16) & 0xFFU);
                response[2] = (Uint8)((value >> 8) & 0xFFU);
                response[3] = (Uint8)(value & 0xFFU);
            }
            XCP_SendPositiveResponse(pid, response, size);
            break;
        }

        // ----- SHORT_DOWNLOAD -----
        case XCP_CMD_SHORT_DOWNLOAD: {
            Uint8 size = pdat[0];
            Uint8 addrExt = pdat[1];
            Uint32 address = ((Uint32)addrExt << 24)
                           | ((Uint32)pdat[2] << 16)
                           | ((Uint32)pdat[3] << 8)
                           | (Uint32)pdat[4];
            Uint32 value = 0;

            if(XCP_IsAddressWritable(address, size) == 0U)
            {
                XCP_SendError(XCP_RES_ERROR_ACCESS_LOCKED);
                break;
            }

            for(i = 0; i < size; i++)
            {
                value |= ((Uint32)pdat[5+i] << (8*(size-1-i)));
            }

            XCP_WriteMemory(address, value, size);
            XCP_SendPositiveResponse(pid, NULL, 0);
            break;
        }

        // ----- DOWNLOAD: write to MTA address -----
        case XCP_CMD_DOWNLOAD: {
            Uint8 size = pdat[0];
            Uint32 value = 0;

            if(XCP_IsAddressWritable(xcpMtaAddr, size) == 0U)
            {
                XCP_SendError(XCP_RES_ERROR_ACCESS_LOCKED);
                break;
            }

            // Assemble value from CAN data bytes (big-endian on wire)
            for(i = 0; i < size; i++)
            {
                value |= ((Uint32)pdat[1+i] << (8*(size-1-i)));
            }

            XCP_WriteMemory(xcpMtaAddr, value, size);

            // MTA auto-increment
            if(size <= 2U)
            {
                xcpMtaAddr += 1;
            }
            else
            {
                xcpMtaAddr += 2;
            }

            XCP_SendPositiveResponse(pid, NULL, 0);
            break;
        }

        // ----- DAQ Config -----
        case XCP_CMD_SET_DAQ_PTR: {
            Uint8 daqList = pdat[0];
            Uint8 odt = pdat[1];
            Uint8 entry = pdat[2];

            xcpDAQPtr = ((Uint32)daqList << 16) | ((Uint32)odt << 8) | entry;
            response[0] = daqList;
            response[1] = odt;
            response[2] = entry;
            XCP_SendPositiveResponse(pid, response, 3);
            break;
        }

        case XCP_CMD_WRITE_DAQ: {
            Uint16 entry = pdat[2];
            Uint8 size = pdat[6];
            Uint8 addrExt = pdat[7];
            Uint32 address = ((Uint32)pdat[3] << 16) | ((Uint32)pdat[4] << 8) | pdat[5];

            if(entry >= XCP_MAX_ODT_ENTRIES)
            {
                XCP_SendError(XCP_RES_ERROR_OUT_OF_RANGE);
                break;
            }

            xcpODT.entries[entry].address = address;
            xcpODT.entries[entry].size = size;
            xcpODT.entries[entry].extension = addrExt;

            if((entry + 1) > xcpODT.entryCount)
            {
                xcpODT.entryCount = entry + 1;
            }

            XCP_SendPositiveResponse(pid, NULL, 0);
            break;
        }

        case XCP_CMD_SET_DAQ_LIST: {
            Uint8 daqList = pdat[1];
            Uint8 eventChannel = pdat[2];
            Uint16 cycleCount = (pdat[5] << 8) | pdat[4];

            xcpDAQList.daqListNumber = daqList;
            xcpDAQList.odt[0] = 0;
            xcpDAQList.eventChannel = eventChannel;
            xcpDAQList.cycleCount = cycleCount;
            xcpDAQList.currentCycle = 0;

            response[0] = daqList;
            XCP_SendPositiveResponse(pid, response, 1);
            break;
        }

        case XCP_CMD_START_STOP_DAQ: {
            Uint8 mode = pdat[0];

            if(mode == 0) {
                xcpDAQRunning = 0;
            } else {
                xcpDAQRunning = 1;
            }

            XCP_SendPositiveResponse(pid, NULL, 0);
            break;
        }
        default:
            XCP_SendError(XCP_RES_ERROR_CMD_UNKNOWN);
            break;
    }
}

void XCP_InitTask(void)
{
    xcpSession = 0;
    xcpResourceLock = 0;
    xcpDAQRunning = 0;
    xcpDAQPtr = 0;
    downloadAddress = 0;
    downloadSize = 0;
    downloadIndex = 0;
    xcpMtaAddr = 0;
    xcpMtaExt = 0;

    tXcpDev.xcpMiss = 1;
    tXcpDev.xcpUpd = 0;
    tXcpDev.xcpNever = 0;
    tXcpDev.xcpSession = 0;

    xcpDAQList.daqListNumber = 0;
    xcpDAQList.odtCount = 0;
    xcpDAQList.odt[0] = 0;
    xcpDAQList.eventChannel = 0;
    xcpDAQList.cycleCount = 0;
    xcpDAQList.currentCycle = 0;

    xcpODT.odtNumber = 0;
    xcpODT.entryCount = 0;
}

void XCP_MainTask(void)
{
    if(tXcpDev.xcpUpd != 0)
    {
        tXcpDev.xcpUpd = 0;
        XCP_ProcessCommand();
    }
    XCP_HandleDAQ();
}
#endif
