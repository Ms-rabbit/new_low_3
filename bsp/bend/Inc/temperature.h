#ifndef _TEMPERATURE_H_
#define _TEMPERATURE_H_

#include <stdint.h>

void Temperature_Init(void);
float Temperature_Update(uint16_t raw_adc);
float Temperature_GetFiltered(void);

#endif /* _TEMPERATURE_H_ */