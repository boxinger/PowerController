#include "temp.h"
#include "PWM.h"

void temp_Run(void)
{
	PWM_TimerIdTypeDef timer;

	for (timer = PWM_TIMERA; timer < PWM_TIMER_COUNT; timer++) {
		if (PWM_Init(timer) != HAL_OK) {
			Error_Handler();
		}

		PWM_SetDutyCycle(timer, 0.3f);
		PWM_Start(timer);
	}
}
