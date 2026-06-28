//#include <string.h>
#include "def.h"
#include "did.h"
#include "uds.h"
#include "epwm.h"
#include "nvm.h"
#include "nvm_cfg.h"

//motor parameter base did:0xFD00
#define MOTOR_PARA_BASE_DID 0xFD00
uint8 DID_WriteMotorParameter(uint16 did,uint8 *pdat)
{
    uint8 ret=0;
    uint16 did_max;
    uint16 para_idx;
    uint32 write_val;
    float32 write_val_f32;

    did_max = NVM_PARA_NUM + MOTOR_PARA_BASE_DID;//(sizeof(MOTOR_PARA_T)>>1) + MOTOR_PARA_BASE_DID;
    if((did>=MOTOR_PARA_BASE_DID)&&(did<did_max))
    {
        para_idx = did - MOTOR_PARA_BASE_DID;
        write_val = (uint32)pdat[0] + ((uint32)pdat[1]<<8) + ((uint32)pdat[2]<<16) + ((uint32)pdat[3]<<24);
        
        // Validate parameter range
        if(para_idx < MOTOR_PARA_MAX_NUM)
        {
            if(para_idx == MOTOR_PARA_ANGLE_OFFSET)
            {
                // angleOffset is uint32 type
                if(write_val >= (uint32)MOTOR_PARA_LIMITS[para_idx].minVal && 
                   write_val <= (uint32)MOTOR_PARA_LIMITS[para_idx].maxVal)
                {
                    NVM_MOT_PARA[para_idx] = write_val;
                    ret = 1;
                }
            }
            else
            {
                // Other parameters are float32 type
                write_val_f32 = *(float32 *)&write_val;
                if(write_val_f32 >= MOTOR_PARA_LIMITS[para_idx].minVal && 
                   write_val_f32 <= MOTOR_PARA_LIMITS[para_idx].maxVal)
                {
                    NVM_MOT_PARA[para_idx] = write_val;
                    ret = 1;
                }
            }
        }
    }
    return ret;
}
uint8 DID_ReadMotorParameter(uint16 did,uint8 *pdat)
{
    uint8 ret=0;
    uint16 did_max;
    uint16 para_idx;

    did_max = NVM_PARA_NUM + MOTOR_PARA_BASE_DID;//(sizeof(MOTOR_PARA_T)>>1) + MOTOR_PARA_BASE_DID;
    if((did>=MOTOR_PARA_BASE_DID)&&(did<did_max))
    {
        ret = 1;
        para_idx = did - MOTOR_PARA_BASE_DID;
        pdat[0] = (NVM_MOT_PARA[para_idx]>>0)&0x00FF;
        pdat[1] = (NVM_MOT_PARA[para_idx]>>8)&0x00FF;
        pdat[2] = (NVM_MOT_PARA[para_idx]>>16)&0x00FF;
        pdat[3] = (NVM_MOT_PARA[para_idx]>>24)&0x00FF;
    }
    return ret;
}
