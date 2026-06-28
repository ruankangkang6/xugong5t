/*
 * spi.h
 *
 *  Created on: 20250728
 *      Author: vboxuser
 */

#ifndef USER_BOARDINIT_SPI_H_
#define USER_BOARDINIT_SPI_H_

#include "DSP28x_Project.h"

extern Uint16 SPI_isInitialised;

extern void ConfigSPI(void);
extern Uint16 SPI_isInitialised;
//extern void spiReadTheta(void);
//extern void spiGetTheta(Uint16 *data);


#endif /* USER_BOARDINIT_SPI_H_ */
