/* Latch calibration: move the servo by hand over the USB serial console, save
 * the two angles this trap needs, and try a full arm/release cycle.
 *
 *   pio run -e calibrate -t upload -t monitor
 *
 * The test cycle runs components/trap_cycle, the same code the trap runs, and
 * cuts the PWM after LOCAL_TRAP_SETTLE_MS exactly as the trap does, so what
 * this shows on the bench is what the trap will do. In particular it shows
 * whether the wire holds the cord with the servo unpowered, which the trap
 * relies on and no firmware can check.
 *
 * Nothing moves until the first key: the servo has no position feedback, so
 * the first pulse is a jump to whatever angle it is told, and that has to be
 * something a person asked for.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "local_trap.h"
#include "servo_pwm.h"
#include "trap_calibration.h"
#include "trap_cycle.h"

#ifndef SERVO_GPIO
#define SERVO_GPIO 13
#endif
/* Same PWM as apps/reader/main.c: a calibrated angle has to mean the same
 * pulse width in both programs. */
#define SERVO_FREQ_HZ   50
#define SERVO_PERIOD_US (1000000 / SERVO_FREQ_HZ)
#define SERVO_MIN_US    500
#define SERVO_MAX_US    2400
#define SERVO_DUTY_BITS LEDC_TIMER_14_BIT
#define SERVO_MODE      LEDC_LOW_SPEED_MODE
#define SERVO_CHANNEL   LEDC_CHANNEL_0

#define START_ANGLE     90
#define NOT_SET         (-1)
#define CONSOLE_UART    UART_NUM_0

typedef enum { MODE_JOG, MODE_TEST_ARMING, MODE_TEST_ARMED } cal_mode_t;

static int angle = START_ANGLE;
static bool driving;
static int64_t last_move_us;
static int released_angle = NOT_SET;
static int armed_angle = NOT_SET;
static cal_mode_t mode = MODE_JOG;
static trap_cycle_t cycle;

static void servo_setup(void)
{
    const ledc_timer_config_t timer = {
        .speed_mode = SERVO_MODE,
        .duty_resolution = SERVO_DUTY_BITS,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = SERVO_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    const ledc_channel_config_t channel = {
        .gpio_num = SERVO_GPIO,
        .speed_mode = SERVO_MODE,
        .channel = SERVO_CHANNEL,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
}

static void servo_set_duty(uint32_t duty)
{
    ESP_ERROR_CHECK(ledc_set_duty(SERVO_MODE, SERVO_CHANNEL, duty));
    ESP_ERROR_CHECK(ledc_update_duty(SERVO_MODE, SERVO_CHANNEL));
}

static void servo_go(int target)
{
    if (target < 0) {
        target = 0;
    } else if (target > 180) {
        target = 180;
    }
    angle = target;
    uint32_t pulse_us = servo_pwm_angle_to_pulse_us(angle, SERVO_MIN_US, SERVO_MAX_US);
    servo_set_duty(servo_pwm_pulse_us_to_duty(pulse_us, SERVO_PERIOD_US, (uint32_t)SERVO_DUTY_BITS));
    driving = true;
    last_move_us = esp_timer_get_time();
}

static void cut_power_when_settled(void)
{
    if (driving && (esp_timer_get_time() - last_move_us) / 1000 >= LOCAL_TRAP_SETTLE_MS) {
        servo_set_duty(0);
        driving = false;
        printf("  (servo sin potencia, como en la trampa)\n");
    }
}

static void print_saved(void)
{
    if (released_angle == NOT_SET) {
        printf("  suelto: sin definir\n");
    } else {
        printf("  suelto: %d\n", released_angle);
    }
    if (armed_angle == NOT_SET) {
        printf("  armado: sin definir\n");
    } else {
        printf("  armado: %d\n", armed_angle);
    }
}

static void print_help(void)
{
    printf("\n=== Calibracion del pestillo (servo en GPIO%d) ===\n", SERVO_GPIO);
    printf("  a / d   -1 / +1 grado\n");
    printf("  A / D   -5 / +5 grados\n");
    printf("  m       ir a 90 (para montar el brazo)\n");
    printf("  1       guardar posicion actual como ARMADO (alambre arriba, sostiene el aro)\n");
    printf("  2       guardar posicion actual como SUELTO (alambre abajo, libera el aro)\n");
    printf("  p       probar: arma; otra vez p suelta\n");
    printf("  x       cancelar la prueba\n");
    printf("  i       ver valores\n");
    printf("  h       ver esta ayuda\n\n");
    printf("Primero mueve el servo sin cuerda y sin forzarlo contra un tope.\n");
    print_saved();
    printf("Posicion inicial: %d. El servo no se mueve hasta que oprimas una tecla.\n\n", angle);
}

static void save_if_complete(void)
{
    if (released_angle == NOT_SET || armed_angle == NOT_SET) {
        printf("  Falta definir %s. Aun no se ha guardado nada.\n",
               released_angle == NOT_SET ? "SUELTO" : "ARMADO");
        return;
    }
    if (!trap_cycle_geometry_valid(released_angle, armed_angle)) {
        printf("  NO guardado: armado y suelto deben diferir en al menos %d grados.\n",
               TRAP_CYCLE_GEOMETRY_MIN_TRAVEL_DEG);
        return;
    }
    esp_err_t err = trap_calibration_save(released_angle, armed_angle);
    if (err != ESP_OK) {
        printf("  ERROR guardando: %s\n", esp_err_to_name(err));
        return;
    }
    printf("  GUARDADO en esta trampa: suelto %d, armado %d.\n", released_angle, armed_angle);
}

static void start_test(void)
{
    if (!trap_cycle_set_geometry(released_angle, armed_angle)) {
        printf("  Define y guarda ARMADO y SUELTO antes de probar.\n");
        return;
    }
    trap_cycle_init(&cycle);
    servo_go(trap_cycle_angle(&cycle));
    vTaskDelay(pdMS_TO_TICKS(500));
    trap_cycle_on_arm_press(&cycle);
    mode = MODE_TEST_ARMING;
    printf("  Armando...\n");
}

static void handle_jog_key(char key)
{
    switch (key) {
    case 'a': servo_go(angle - 1); printf("  angulo %d\n", angle); break;
    case 'd': servo_go(angle + 1); printf("  angulo %d\n", angle); break;
    case 'A': servo_go(angle - 5); printf("  angulo %d\n", angle); break;
    case 'D': servo_go(angle + 5); printf("  angulo %d\n", angle); break;
    case 'm': servo_go(90); printf("  angulo %d\n", angle); break;
    case '1': armed_angle = angle; printf("  ARMADO = %d\n", angle); save_if_complete(); break;
    case '2': released_angle = angle; printf("  SUELTO = %d\n", angle); save_if_complete(); break;
    case 'p': start_test(); break;
    case 'i': print_saved(); printf("  angulo actual %d\n", angle); break;
    case 'h': print_help(); break;
    default: break;
    }
}

static void handle_test_key(char key)
{
    if (key == 'x') {
        mode = MODE_JOG;
        printf("  Prueba cancelada.\n");
    } else if (key == 'p' && mode == MODE_TEST_ARMED) {
        trap_cycle_on_fire(&cycle);
        servo_go(trap_cycle_angle(&cycle));
        mode = MODE_JOG;
        printf("  SUELTO. Confirma que el aro salio.\n");
    }
}

static void tick_test(void)
{
    if (mode != MODE_TEST_ARMING) {
        return;
    }
    trap_cycle_tick(&cycle);
    servo_go(trap_cycle_angle(&cycle));
    if (trap_cycle_state(&cycle) == TRAP_CYCLE_ARMED) {
        mode = MODE_TEST_ARMED;
        printf("  ARMADO en %d. Coloca el aro y tensiona la cuerda.\n", angle);
        printf("  En 3 s el servo queda sin potencia: el aro debe seguir sostenido.\n");
        printf("  Oprime p para soltar, x para cancelar.\n");
    }
}

void calibrate_main(void)
{
    esp_log_level_set("*", ESP_LOG_WARN);
    setvbuf(stdout, NULL, _IONBF, 0);

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(uart_driver_install(CONSOLE_UART, 256, 0, 0, NULL, 0));
    servo_setup();

    if (trap_calibration_load(&released_angle, &armed_angle)) {
        angle = released_angle;
    }
    print_help();

    while (true) {
        char key;
        if (uart_read_bytes(CONSOLE_UART, &key, 1, pdMS_TO_TICKS(TRAP_CYCLE_TICK_MS)) == 1) {
            if (mode == MODE_JOG) {
                handle_jog_key(key);
            } else {
                handle_test_key(key);
            }
        }
        tick_test();
        cut_power_when_settled();
    }
}
