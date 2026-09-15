/* dac.h — DAC1_OUT1 (PA4): the APEX connector Pin-1 motor-current analog line.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef __DAC_H__
#define __DAC_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern DAC_HandleTypeDef hdac1;

void MX_DAC1_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __DAC_H__ */
