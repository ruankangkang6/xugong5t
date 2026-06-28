
#ifndef __I2C_H__
#define __I2C_H__

// Error Messages
#define I2C_ERROR               0xFFFF
#define I2C_ARB_LOST_ERROR      0x0001
#define I2C_NACK_ERROR          0x0002
#define I2C_BUS_BUSY_ERROR      0x1000
#define I2C_STP_NOT_READY_ERROR 0x5555
#define I2C_NO_FLAGS            0xAAAA
#define I2C_SUCCESS             0x0000



extern void ConfigI2C(void);
extern void I2C_Init(void);
extern Uint16 I2C_ReadWordData(Uint16 sub_addr, Uint32 *pdat);
extern Uint16 I2C_WriteWordData(Uint16 sub_addr, Uint32 *pdat);

#endif /* _CONFIGIIC_H_ */
