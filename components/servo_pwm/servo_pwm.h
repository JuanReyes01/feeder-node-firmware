/* Servo-angle-to-PWM math, shared by apps/release/main.c (device 2, the
 * two-board split's release) and apps/reader/main.c's READER_LOCAL_SERVO
 * build (one ESP32 is the whole trap) -- both drive a hobby servo through
 * the ESP32's LEDC peripheral off the same two conversions: an angle in
 * degrees to a pulse width in microseconds, and a pulse width to an LEDC
 * duty register value for a given PWM period and duty resolution.
 *
 * Before this component existed, each app carried its own copy of both
 * formulas, proven only by watching an arm move on the bench -- exactly the
 * kind of untested arithmetic this repository's other components already
 * refuse to leave that way (see e.g. components/trap_cycle's own sweep
 * math, host-tested since P1). Pulled out here, pure and host-tested, so a
 * mistake in either formula (a clamp bound off by one, a duty calculation
 * that loses precision) is caught before the next flash, not after.
 *
 * Deliberately free of any ESP-IDF include: the actual ledc_timer_config()/
 * ledc_channel_config()/ledc_set_duty() calls stay in each app's own
 * servo_init()/servo_write(), the same split apps/reader/main.c already
 * uses for pcf8523 and sd_record -- this file only ever turns numbers into
 * other numbers, never touches a peripheral.
 */
#ifndef SERVO_PWM_H
#define SERVO_PWM_H

#include <stdint.h>

/* Clamps angle to [0, 180] and maps it linearly onto [min_us, max_us]. */
uint32_t servo_pwm_angle_to_pulse_us(int angle, uint32_t min_us, uint32_t max_us);

/* Converts a pulse width into an LEDC duty value for the given PWM period
 * and duty resolution in bits (e.g. duty_bits=14 matches LEDC_TIMER_14_BIT).
 * The shift-then-divide order, in a 64-bit intermediate, is deliberate: a
 * divide-then-shift would truncate the fractional duty before the shift
 * ever saw it. */
uint32_t servo_pwm_pulse_us_to_duty(uint32_t pulse_us, uint32_t period_us, uint32_t duty_bits);

#endif /* SERVO_PWM_H */
