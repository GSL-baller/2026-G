#ifndef __RDA5820_H
#define __RDA5820_H

#include "stm32f4xx_hal.h"

// ????
void MX_I2C2_Init(void);
void RDA5820_Init(void);
void RDA5820_WriteReg(uint8_t reg, uint16_t data);
uint16_t RDA5820_ReadReg(uint8_t reg);

uint16_t RDA5820_GetID(void);
void Rda5820RxMode(void);
void Rda5820VolSet(uint8_t vol);
uint16_t RDA5820_GetRSS(void);
void Rda5820BandSet(uint8_t band);
void Rda5820SpaceSet(uint8_t spc);
void Rda5820FreqSet(uint16_t freq);
uint16_t Rda5820FreqGet(void);
void Rda5820MuteSet(uint8_t mute);
void RdaSeek(void);
void RX_Fm(void);

#endif
