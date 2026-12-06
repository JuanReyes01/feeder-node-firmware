/* Bench check for one trap PCB ("CICG Feeder Trap v0.1"): what a new or
 * repaired trap has to prove before it goes back on [env:trap_pcb], in one
 * flash, with a verdict a person can read off the monitor.
 *
 *   pio run -e bench_check -t upload --upload-port /dev/serial/by-id/<trap>
 *   pio device monitor -e bench_check -p /dev/serial/by-id/<trap>
 *
 * At boot, once:
 *   - Who the board is: its MAC, the "Trampa XXXX" name the station will
 *     give it (components/node_identity, the same call [env:trap_pcb] makes),
 *     and why it last reset -- a brownout here is the LiPo or a regulator.
 *   - RTC (PCF8523): answers at 0x68, battery switch-over on (Control_3
 *     PM=000, which [env:trap_pcb] also writes), and a write of 2000-01-01
 *     00:00:00 that reads back and ticks. The clock is LEFT at that value on
 *     purpose: [env:trap_pcb] then reports "no clock" and the station has to
 *     set it with TIME_SYNC, which is the path the field relies on. The
 *     station only sends TIME_SYNC to a node reporting no clock, so a test
 *     that left a valid time behind would never exercise it.
 *   - microSD: mount at 20 MHz (a 400 kHz fallback tells wiring from a dead
 *     card), write/fsync/read-back/delete, and the line count of the trap's
 *     own tag_reads_v2.csv.
 *   - Servo: 90 -> 60 -> 120 -> 90, then the PWM is cut as the trap cuts it.
 *     For a LOOSE servo only: nothing here knows a latch's stops, and an
 *     uncalibrated sweep against one already cost two servos (see
 *     [env:trap]'s comment in platformio.ini).
 * Then, continuously:
 *   - RFID: every tag the module sends, in BioMark and hex. Raw bytes and the
 *     module's LED edges are counted apart, so "bytes but no tags" (baud,
 *     parity, device address) and "LED but no bytes" (the TX wire) can be
 *     told apart.
 *   - A summary every SUMMARY_PERIOD_MS.
 * Keys on the monitor: s = sweep the servo again, r = RTC and SD again,
 * h = help.
 *
 * Writes nothing to NVS, so a calibration already on the board survives.
 * Flash [env:trap_pcb] back afterwards. */
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdmmc_cmd.h"

#include "node_identity.h"
#include "pcf8523.h"
#include "rfid_frame.h"
#include "servo_pwm.h"

/* The trap PCB's pins, [env:trap_pcb]; [env:bench_check] passes the same
 * values explicitly. */
#ifndef READER_RX_GPIO
#define READER_RX_GPIO 27
#endif
#ifndef READER_LED_GPIO
#define READER_LED_GPIO 14
#endif
#ifndef SERVO_GPIO
#define SERVO_GPIO 13
#endif
#ifndef RTC_SDA_GPIO
#define RTC_SDA_GPIO 23
#endif
#ifndef RTC_SCL_GPIO
#define RTC_SCL_GPIO 22
#endif
#ifndef SD_CS_GPIO
#define SD_CS_GPIO 21
#endif
#ifndef SD_SCK_GPIO
#define SD_SCK_GPIO 17
#endif
#ifndef SD_MOSI_GPIO
#define SD_MOSI_GPIO 18
#endif
#ifndef SD_MISO_GPIO
#define SD_MISO_GPIO 19
#endif

/* Reader: the same UART settings apps/reader/main.c uses. */
#define READER_UART    UART_NUM_2
#define READER_BAUD    19200
#define READER_PARITY  UART_PARITY_EVEN
#define READER_IDLE_MS 50
#define RX_CHUNK       64

/* Servo: the same PWM as apps/reader/main.c and apps/calibrate/main.c. */
#define SERVO_FREQ_HZ   50
#define SERVO_PERIOD_US (1000000 / SERVO_FREQ_HZ)
#define SERVO_MIN_US    500
#define SERVO_MAX_US    2400
#define SERVO_DUTY_BITS LEDC_TIMER_14_BIT
#define SERVO_MODE      LEDC_LOW_SPEED_MODE
#define SERVO_CHANNEL   LEDC_CHANNEL_0
#define SERVO_STEP_MS   700

/* RTC. */
#define RTC_I2C_PORT   I2C_NUM_0
#define RTC_I2C_ADDR   0x68
#define RTC_I2C_HZ     100000
#define I2C_TIMEOUT_MS 50
#define PCF_CONTROL_1  0x00
#define PCF_CONTROL_3  0x02
#define PCF_SECONDS    0x03
#define PCF_STOP_BIT   0x20
#define PCF_PM_MASK    0xE0
#define PCF_BLF_BIT    0x04
/* 2000-01-01T00:00:00Z: the chip's own floor, and what an unset PCF8523
 * reads anyway, so [env:trap_pcb] reports it as no clock. */
#define RTC_TEST_EPOCH 946684800U
/* Battery-low detection only means something once switch-over has been on
 * for a while; the summary says "midiendo" until then. */
#define RTC_BLF_SETTLE_US (70LL * 1000000LL)

/* microSD. */
#define SD_MOUNT_POINT  "/sdcard"
#define SD_RECORD_PATH  SD_MOUNT_POINT "/tag_reads_v2.csv"
#define SD_SCRATCH_PATH SD_MOUNT_POINT "/bench.txt"

#define CONSOLE_UART      UART_NUM_0
#define SUMMARY_PERIOD_MS 10000
#define MAX_DISTINCT_TAGS 16
#define BIOMARK_LEN       24

/* ---- State the summary reads -------------------------------------------- */

static char trap_name[16];

static bool rtc_ok;
static int64_t rtc_checked_at_us;
static bool sd_ok;
static int sd_freq_khz;
static long sd_record_lines = -1;
static uint32_t servo_sweeps;

static volatile uint32_t led_edges;
static volatile uint32_t raw_bytes;
static portMUX_TYPE tag_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t tags_total;
static uint8_t last_tag[RFID_TAG_BYTES];
static uint8_t distinct[MAX_DISTINCT_TAGS][RFID_TAG_BYTES];
static unsigned distinct_count;

/* ---- Tags in the CICG's format ------------------------------------------ */

/* BioMark: the first 2 bytes and the last 5, each in decimal, the second
 * padded to 12 digits -- feeder_station.domain.tags.to_biomark(). */
static void biomark(const uint8_t tag[RFID_TAG_BYTES], char *out, size_t len)
{
    const unsigned prefix = ((unsigned)tag[0] << 8) | tag[1];
    uint64_t suffix = 0;
    for (int i = 2; i < RFID_TAG_BYTES; i++) {
        suffix = (suffix << 8) | tag[i];
    }
    snprintf(out, len, "%03u_%012" PRIu64, prefix, suffix);
}

static void tag_hex(const uint8_t tag[RFID_TAG_BYTES], char out[2 * RFID_TAG_BYTES + 1])
{
    for (int i = 0; i < RFID_TAG_BYTES; i++) {
        snprintf(&out[2 * i], 3, "%02X", tag[i]);
    }
}

/* ---- Identity ----------------------------------------------------------- */

static const char *reset_reason_text(esp_reset_reason_t reason)
{
    switch (reason) {
    case ESP_RST_POWERON: return "encendido o reset por USB";
    case ESP_RST_EXT: return "reset externo (pin EN)";
    case ESP_RST_SW: return "reinicio por software";
    case ESP_RST_PANIC: return "PANIC: el firmware se cayo";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return "watchdog";
    case ESP_RST_BROWNOUT: return "BROWNOUT: cayo el 3V3 (LiPo descargada o regulador)";
    default: return "otro";
    }
}

static void print_identity(void)
{
    uint8_t mac[NODE_IDENTITY_MAC_BYTES];
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_STA));
    const uint16_t id = node_identity_from_mac(mac);
    snprintf(trap_name, sizeof(trap_name), "Trampa %04X", (unsigned)id);

    printf("\n\n==================================================\n");
    printf(" PRUEBA DE BANCO -- %s\n", trap_name);
    printf("==================================================\n");
    printf("MAC %02X:%02X:%02X:%02X:%02X:%02X, id %u (0x%04X)%s\n", mac[0], mac[1], mac[2],
           mac[3], mac[4], mac[5], (unsigned)id, (unsigned)id, node_identity_is_usable(id) ? "" : "  <- id NO usable");
    const esp_reset_reason_t reason = esp_reset_reason();
    printf("Ultimo reinicio: %s\n", reset_reason_text(reason));
    if (reason == ESP_RST_BROWNOUT) {
        printf("  -> FALLA de alimentacion: revisa la LiPo y U3/U4 antes de seguir.\n");
    }
    printf("Pines: lector RX %d, LED lector %d, servo %d, SDA %d, SCL %d,\n"
           "       SD CS %d, SCK %d, MOSI %d, MISO %d\n",
           READER_RX_GPIO, READER_LED_GPIO, SERVO_GPIO, RTC_SDA_GPIO, RTC_SCL_GPIO, SD_CS_GPIO,
           SD_SCK_GPIO, SD_MOSI_GPIO, SD_MISO_GPIO);
}

/* ---- RFID reader -------------------------------------------------------- */

static void IRAM_ATTR led_isr(void *arg)
{
    (void)arg;
    led_edges++;
}

static void reader_setup(void)
{
    const uart_config_t config = {
        .baud_rate = READER_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = READER_PARITY,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(READER_UART, RX_CHUNK * 4, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(READER_UART, &config));
    ESP_ERROR_CHECK(uart_set_pin(READER_UART, UART_PIN_NO_CHANGE, READER_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    const gpio_config_t led = {
        .pin_bit_mask = 1ULL << READER_LED_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&led));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(READER_LED_GPIO, led_isr, NULL));
}

static void note_tag(const uint8_t tag[RFID_TAG_BYTES])
{
    taskENTER_CRITICAL(&tag_mux);
    tags_total++;
    memcpy(last_tag, tag, RFID_TAG_BYTES);
    bool known = false;
    for (unsigned i = 0; i < distinct_count; i++) {
        if (memcmp(distinct[i], tag, RFID_TAG_BYTES) == 0) {
            known = true;
            break;
        }
    }
    if (!known && distinct_count < MAX_DISTINCT_TAGS) {
        memcpy(distinct[distinct_count++], tag, RFID_TAG_BYTES);
    }
    taskEXIT_CRITICAL(&tag_mux);
}

static void reader_task(void *arg)
{
    (void)arg;
    rfid_frame_parser_t parser;
    rfid_frame_init(&parser, RFID_DEFAULT_DEVICE_ID);

    uint8_t chunk[RX_CHUNK];
    uint8_t tag[RFID_TAG_BYTES];
    uint8_t printed[RFID_TAG_BYTES] = {0};
    int64_t printed_at_us = 0;

    for (;;) {
        int len = uart_read_bytes(READER_UART, chunk, sizeof(chunk), pdMS_TO_TICKS(READER_IDLE_MS));
        if (len <= 0) {
            /* Quiet line: Modbus RTU ends a frame with silence. */
            rfid_frame_reset(&parser);
            continue;
        }
        raw_bytes += (uint32_t)len;
        for (int i = 0; i < len; i++) {
            if (!rfid_frame_feed(&parser, chunk[i], tag)) {
                continue;
            }
            note_tag(tag);
            /* A tag resting on the antenna is read over and over: one line
             * per tag per second is enough to see it. */
            const int64_t now_us = esp_timer_get_time();
            if (memcmp(tag, printed, RFID_TAG_BYTES) != 0 || now_us - printed_at_us >= 1000000) {
                char bio[BIOMARK_LEN];
                char hex[2 * RFID_TAG_BYTES + 1];
                biomark(tag, bio, sizeof(bio));
                tag_hex(tag, hex);
                printf("[tag] %s  (%s)  lectura %" PRIu32 "\n", bio, hex, tags_total);
                memcpy(printed, tag, RFID_TAG_BYTES);
                printed_at_us = now_us;
            }
        }
    }
}

/* ---- RTC ---------------------------------------------------------------- */

static i2c_master_bus_handle_t i2c_bus = NULL;
static i2c_master_dev_handle_t rtc_dev = NULL;

static bool rtc_read(uint8_t first, uint8_t *out, size_t len)
{
    return i2c_master_transmit_receive(rtc_dev, &first, 1, out, len, I2C_TIMEOUT_MS) == ESP_OK;
}

static bool rtc_write(const uint8_t *buf, size_t len)
{
    return i2c_master_transmit(rtc_dev, buf, len, I2C_TIMEOUT_MS) == ESP_OK;
}

static bool rtc_attach(void)
{
    if (rtc_dev != NULL) {
        return true;
    }
    if (i2c_bus == NULL) {
        const i2c_master_bus_config_t bus_config = {
            .i2c_port = RTC_I2C_PORT,
            .sda_io_num = RTC_SDA_GPIO,
            .scl_io_num = RTC_SCL_GPIO,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags = {.enable_internal_pullup = false},
        };
        if (i2c_new_master_bus(&bus_config, &i2c_bus) != ESP_OK) {
            i2c_bus = NULL;
            printf("  FALLA: no se pudo crear el bus I2C\n");
            return false;
        }
    } else {
        /* A chip left mid-transaction can hold SDA low; clock it free. */
        (void)i2c_master_bus_reset(i2c_bus);
    }

    const esp_err_t err = i2c_master_probe(i2c_bus, RTC_I2C_ADDR, I2C_TIMEOUT_MS);
    if (err == ESP_ERR_TIMEOUT) {
        printf("  FALLA: bus I2C pegado (SDA o SCL en bajo). FeatherWing sin 3V?\n"
               "         En la DE90 paso con la bateria apagada.\n");
        return false;
    }
    if (err != ESP_OK) {
        printf("  FALLA: nadie responde en 0x68. FeatherWing mal asentado o sin 3V.\n");
        return false;
    }

    const i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = RTC_I2C_ADDR,
        .scl_speed_hz = RTC_I2C_HZ,
    };
    if (i2c_master_bus_add_device(i2c_bus, &dev_config, &rtc_dev) != ESP_OK) {
        rtc_dev = NULL;
        printf("  FALLA: no se pudo agregar el PCF8523 al bus\n");
        return false;
    }
    return true;
}

static void print_civil(uint32_t epoch)
{
    pcf8523_civil_time_t civil;
    pcf8523_epoch_to_civil(epoch, &civil);
    printf("%04" PRId64 "-%02u-%02u %02u:%02u:%02u UTC", civil.year, civil.month, civil.day,
           civil.hour, civil.minute, civil.second);
}

static bool rtc_read_epoch(uint32_t *epoch, bool *os)
{
    pcf8523_regs_t regs;
    if (!rtc_read(PCF_SECONDS, (uint8_t *)&regs, sizeof(regs))) {
        return false;
    }
    *os = pcf8523_oscillator_stopped(&regs);
    *epoch = pcf8523_regs_to_epoch(&regs);
    return true;
}

static bool check_rtc(void)
{
    printf("\n[rtc] PCF8523 en el FeatherWing\n");
    if (!rtc_attach()) {
        return false;
    }

    uint8_t control[3];
    if (!rtc_read(PCF_CONTROL_1, control, sizeof(control))) {
        printf("  FALLA: responde en 0x68 pero no se pueden leer los registros\n");
        i2c_master_bus_rm_device(rtc_dev);
        rtc_dev = NULL;
        return false;
    }
    uint32_t held = 0;
    bool os = false;
    if (rtc_read_epoch(&held, &os)) {
        printf("  hora que traia: ");
        print_civil(held);
        printf(" (%s%s)\n", node_clock_epoch_is_plausible(held) ? "valida" : "sin hora",
               os ? ", oscilador detenido" : "");
    }

    bool ok = true;
    if (control[0] & PCF_STOP_BIT) {
        printf("  FALLA: bit STOP encendido, el reloj esta congelado\n");
        ok = false;
    }

    const uint8_t pm = (uint8_t)((control[2] & PCF_PM_MASK) >> 5);
    if (pm != 0) {
        const uint8_t buf[2] = {PCF_CONTROL_3, 0x00};
        if (rtc_write(buf, sizeof(buf))) {
            printf("  respaldo con pila: estaba APAGADO (PM=%u), quedo encendido\n", pm);
        } else {
            printf("  FALLA: no se pudo encender el respaldo con pila\n");
            ok = false;
        }
    } else {
        printf("  respaldo con pila: encendido\n");
    }

    pcf8523_regs_t regs;
    if (!pcf8523_epoch_to_regs(RTC_TEST_EPOCH, &regs)) {
        printf("  FALLA interna: hora de prueba fuera de rango\n");
        return false;
    }
    uint8_t buf[1 + sizeof(regs)];
    buf[0] = PCF_SECONDS;
    memcpy(&buf[1], &regs, sizeof(regs));
    if (!rtc_write(buf, sizeof(buf))) {
        printf("  FALLA: no se pudo escribir la hora\n");
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(2100));
    uint32_t now = 0;
    if (!rtc_read_epoch(&now, &os)) {
        printf("  FALLA: no se pudo leer la hora despues de escribirla\n");
        return false;
    }
    const uint32_t delta = now - RTC_TEST_EPOCH;
    const bool ticking = !os && delta >= 1 && delta <= 3;
    printf("  escribir 2000-01-01 00:00:00 y leer a los 2.1 s: ");
    print_civil(now);
    printf(" -> %s\n", ticking ? "escribe y avanza" : "FALLA: no avanza o no se escribio");
    printf("  Queda SIN HORA a proposito: con trap_pcb la estacion debe ponerla.\n");

    rtc_checked_at_us = esp_timer_get_time();
    return ok && ticking;
}

/* ---- microSD ------------------------------------------------------------ */

static const char *sd_hint(esp_err_t err)
{
    switch (err) {
    case ESP_ERR_TIMEOUT: return "la tarjeta no responde: sin tarjeta o sin 3.3 V estable";
    case ESP_ERR_INVALID_RESPONSE:
    case ESP_ERR_INVALID_CRC: return "respuestas corruptas: revisa SCK/MOSI/MISO";
    case ESP_FAIL: return "responde pero no tiene FAT: formatear FAT32 en el PC";
    case ESP_ERR_NOT_FOUND: return "ninguna tarjeta respondio";
    default: return "ver las lineas de ESP-IDF arriba";
    }
}

static esp_err_t sd_mount(int freq_khz, sdmmc_host_t *host, sdmmc_card_t **card)
{
    *host = (sdmmc_host_t)SDSPI_HOST_DEFAULT();
    host->max_freq_khz = freq_khz;

    const spi_bus_config_t bus_config = {
        .mosi_io_num = SD_MOSI_GPIO,
        .miso_io_num = SD_MISO_GPIO,
        .sclk_io_num = SD_SCK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4000,
    };
    esp_err_t err = spi_bus_initialize((spi_host_device_t)host->slot, &bus_config, SDSPI_DEFAULT_DMA);
    if (err != ESP_OK) {
        return err;
    }

    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.host_id = (spi_host_device_t)host->slot;
    slot_config.gpio_cs = SD_CS_GPIO;

    const esp_vfs_fat_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 3,
        .allocation_unit_size = 0,
    };
    err = esp_vfs_fat_sdspi_mount(SD_MOUNT_POINT, host, &slot_config, &mount_config, card);
    if (err != ESP_OK) {
        spi_bus_free((spi_host_device_t)host->slot);
    }
    return err;
}

static bool sd_scratch_test(void)
{
    static const char expected[] = "bench_check CICG";
    FILE *f = fopen(SD_SCRATCH_PATH, "w");
    if (f == NULL) {
        return false;
    }
    bool ok = fputs(expected, f) >= 0 && fflush(f) == 0 && fsync(fileno(f)) == 0;
    fclose(f);
    if (!ok) {
        return false;
    }
    f = fopen(SD_SCRATCH_PATH, "r");
    if (f == NULL) {
        return false;
    }
    char got[sizeof(expected) + 4] = {0};
    ok = fgets(got, sizeof(got), f) != NULL && strcmp(got, expected) == 0;
    fclose(f);
    unlink(SD_SCRATCH_PATH);
    return ok;
}

static long sd_count_lines(const char *path)
{
    FILE *f = fopen(path, "r");
    if (f == NULL) {
        return -1;
    }
    static char line[160];
    long count = 0;
    while (fgets(line, sizeof(line), f) != NULL) {
        if (strchr(line, '\n') != NULL) {
            count++;
        }
    }
    fclose(f);
    return count;
}

static bool check_sd(void)
{
    printf("\n[sd] microSD en el FeatherWing\n");
    sdmmc_host_t host;
    sdmmc_card_t *card = NULL;
    sd_freq_khz = SDMMC_FREQ_DEFAULT;
    esp_err_t err = sd_mount(sd_freq_khz, &host, &card);
    if (err != ESP_OK) {
        printf("  montar a 20 MHz FALLO (%s): %s\n", esp_err_to_name(err), sd_hint(err));
        sd_freq_khz = SDMMC_FREQ_PROBING;
        err = sd_mount(sd_freq_khz, &host, &card);
        if (err != ESP_OK) {
            printf("  FALLA: tampoco a 400 kHz (%s): %s\n", esp_err_to_name(err), sd_hint(err));
            sd_freq_khz = 0;
            return false;
        }
        printf("  monta solo a 400 kHz: la tarjeta sirve pero el cableado no aguanta 20 MHz\n"
               "  (trap_pcb va a fallar). Revisa SCK/MOSI/MISO y GND.\n");
    }
    const uint64_t mb = ((uint64_t)card->csd.capacity) * card->csd.sector_size / (1024 * 1024);
    printf("  montada a %d kHz, %" PRIu64 " MB\n", sd_freq_khz, mb);

    sd_record_lines = sd_count_lines(SD_RECORD_PATH);
    if (sd_record_lines < 0) {
        printf("  tag_reads_v2.csv: no existe todavia (normal en una trampa nueva)\n");
    } else {
        printf("  tag_reads_v2.csv: %ld lineas\n", sd_record_lines);
    }

    const bool ok = sd_scratch_test();
    printf("  escribir / fsync / leer / borrar: %s\n", ok ? "ok" : "FALLA");

    esp_vfs_fat_sdcard_unmount(SD_MOUNT_POINT, card);
    spi_bus_free((spi_host_device_t)host.slot);
    if (sd_freq_khz != SDMMC_FREQ_DEFAULT) {
        return false;
    }
    return ok;
}

/* ---- Servo -------------------------------------------------------------- */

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

static void servo_sweep(void)
{
    static const int path[] = {90, 60, 120, 90};
    printf("\n[servo] GPIO%d, barrido 90 -> 60 -> 120 -> 90 (solo servo SUELTO)\n", SERVO_GPIO);
    for (size_t i = 0; i < sizeof(path) / sizeof(path[0]); i++) {
        const uint32_t pulse_us = servo_pwm_angle_to_pulse_us(path[i], SERVO_MIN_US, SERVO_MAX_US);
        servo_set_duty(servo_pwm_pulse_us_to_duty(pulse_us, SERVO_PERIOD_US, (uint32_t)SERVO_DUTY_BITS));
        printf("  %d grados\n", path[i]);
        vTaskDelay(pdMS_TO_TICKS(SERVO_STEP_MS));
    }
    servo_set_duty(0);
    servo_sweeps++;
    printf("  servo sin potencia. Debio moverse 3 veces (a 60, a 120 y de vuelta a 90).\n");
}

/* ---- Summary and keys --------------------------------------------------- */

static void print_help(void)
{
    printf("\nTeclas: s = mover el servo otra vez, r = repetir RTC y SD, h = ayuda.\n");
    printf("Pasa un tag por la antena: cada lectura sale como [tag] en BioMark.\n");
}

static void print_summary(void)
{
    const int64_t now_us = esp_timer_get_time();
    printf("\n==== RESUMEN %s | %" PRId64 " s encendida ====\n", trap_name, now_us / 1000000);

    /* RTC: read again, so the summary shows it still ticking. */
    printf("  RTC     %s", rtc_ok ? "OK   " : "FALLA");
    uint32_t epoch = 0;
    bool os = false;
    uint8_t control_3 = 0;
    if (rtc_dev != NULL && rtc_read_epoch(&epoch, &os) && rtc_read(PCF_CONTROL_3, &control_3, 1)) {
        printf(" ");
        print_civil(epoch);
        if (now_us - rtc_checked_at_us < RTC_BLF_SETTLE_US) {
            printf(" | pila: midiendo (1 min)");
        } else {
            printf(" | pila: %s", (control_3 & PCF_BLF_BIT) ? "BAJA o SIN PILA (CR1220)" : "ok");
        }
    }
    printf("\n");

    printf("  SD      %s", sd_ok ? "OK   " : "FALLA");
    if (sd_freq_khz > 0) {
        printf(" %d kHz", sd_freq_khz);
    }
    if (sd_record_lines >= 0) {
        printf(", tag_reads_v2.csv %ld lineas", sd_record_lines);
    }
    printf("\n");

    printf("  SERVO   %" PRIu32 " barrido(s): confirmar a ojo que se movio\n", servo_sweeps);

    uint32_t total;
    unsigned distinct_seen;
    uint8_t last[RFID_TAG_BYTES];
    taskENTER_CRITICAL(&tag_mux);
    total = tags_total;
    distinct_seen = distinct_count;
    memcpy(last, last_tag, RFID_TAG_BYTES);
    taskEXIT_CRITICAL(&tag_mux);
    const uint32_t bytes = raw_bytes;
    const uint32_t edges = led_edges;

    printf("  LECTOR  %s %" PRIu32 " lecturas, %u tag(s) distinto(s)", total > 0 ? "OK   " : "FALTA",
           total, distinct_seen);
    if (total > 0) {
        char bio[BIOMARK_LEN];
        biomark(last, bio, sizeof(bio));
        printf(", ultimo %s", bio);
    }
    printf(" | bytes %" PRIu32 ", LED %" PRIu32 "\n", bytes, edges);
    if (total == 0) {
        if (bytes == 0 && edges == 0) {
            printf("          nada del lector: 5 V del lector (U3), antena o J102\n");
        } else if (bytes == 0) {
            printf("          el LED del lector se mueve pero no llega serial: TX del lector -> GPIO%d\n",
                   READER_RX_GPIO);
        } else {
            printf("          llegan bytes sin tramas validas: baudios, paridad o direccion del modulo\n");
        }
    }

    if (rtc_ok && sd_ok && total > 0) {
        printf("  => PASA (si el servo se movio). Siguiente: flashear trap_pcb.\n");
    } else {
        printf("  => FALTA:%s%s%s\n", rtc_ok ? "" : " RTC", sd_ok ? "" : " SD",
               total > 0 ? "" : " pasar un tag por la antena");
    }
}

static void bench_task(void *arg)
{
    (void)arg;
    print_identity();
    xTaskCreate(reader_task, "reader", 4096, NULL, 6, NULL);

    rtc_ok = check_rtc();
    sd_ok = check_sd();
    servo_sweep();
    print_help();
    print_summary();

    int64_t next_summary_us = esp_timer_get_time() + (int64_t)SUMMARY_PERIOD_MS * 1000;
    for (;;) {
        char key = 0;
        if (uart_read_bytes(CONSOLE_UART, &key, 1, pdMS_TO_TICKS(100)) == 1) {
            switch (key) {
            case 's': servo_sweep(); break;
            case 'r':
                rtc_ok = check_rtc();
                sd_ok = check_sd();
                print_summary();
                break;
            case 'h': print_help(); break;
            default: break;
            }
        }
        if (esp_timer_get_time() >= next_summary_us) {
            print_summary();
            next_summary_us += (int64_t)SUMMARY_PERIOD_MS * 1000;
        }
    }
}

void bench_check_main(void)
{
    /* This check prints its own reading of every failure. The SD driver's
     * error lines stay: they carry the exact command that failed. */
    esp_log_level_set("*", ESP_LOG_WARN);
    esp_log_level_set("i2c.master", ESP_LOG_NONE);
    esp_log_level_set("i2c.common", ESP_LOG_NONE);

    ESP_ERROR_CHECK(uart_driver_install(CONSOLE_UART, 256, 0, 0, NULL, 0));
    reader_setup();
    servo_setup();

    /* Its own task: FATFS and printf need more than the 3.5 KiB main task
     * stack this project is configured with. */
    xTaskCreate(bench_task, "bench", 8192, NULL, 5, NULL);
}
