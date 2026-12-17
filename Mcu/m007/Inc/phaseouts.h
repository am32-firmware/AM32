/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef INC_PHASEOUTS_H_
#define INC_PHASEOUTS_H_

#include "main.h"

void allOff(void);
void comStep(int newStep);
void fullBrake(void);
void allpwm(void);
void proportionalBrake(void);
void twoChannelForward(void);
void twoChannelReverse(void);

#endif /* INC_PHASEOUTS_H_ */
