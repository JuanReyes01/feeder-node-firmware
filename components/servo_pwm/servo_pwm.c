#include "servo_pwm.h"

uint32_t servo_pwm_angle_to_pulse_us(int angle, uint32_t min_us, uint32_t max_us)
{
    if (angle < 0) {
        angle = 0;
    } else if (angle > 180) {
        angle = 180;
    }
    return min_us + ((uint32_t)angle * (max_us - min_us)) / 180;
}

uint32_t servo_pwm_pulse_us_to_duty(uint32_t pulse_us, uint32_t period_us, uint32_t duty_bits)
{
    return (uint32_t)(((uint64_t)pulse_us << duty_bits) / period_us);
}
