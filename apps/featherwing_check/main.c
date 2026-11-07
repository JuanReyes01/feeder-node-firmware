/* Adalogger FeatherWing check for the trap PCB: proves the PCF8523 RTC and
 * the microSD slot on their own, with nothing else running.
 *
 *   pio run -e featherwing_check -t upload --upload-port /dev/ttyUSB1
 *   pio device monitor -e featherwing_check -p /dev/ttyUSB1
 *
 * Every CHECK_PERIOD_MS it runs, in order:
 *   1. Line levels: each FeatherWing line read with the ESP32's pull-down and
 *      then its pull-up, before any driver owns the pin. With the wing
 *      powered, SDA/SCL sit HIGH on the wing's own 10 kOhm pull-ups; a line
 *      that stays LOW against the internal pull-up is being held at 0 V by
 *      something, typically an unpowered chip clamping it through its ESD
 *      diodes.
 *   2. I2C scan, 0x08-0x77, stopping early when the bus is stuck.
 *   3. PCF8523 registers: oscillator-stopped flag, STOP bit, battery
 *      switch-over mode (Control_3 PM), battery flags, the time it holds,
 *      whether it is ticking, and a write/read-back on a register nothing
 *      uses (Tmr_B_reg).
 *   4. microSD: mount at the trap's own 20 MHz (falling back to 400 kHz, to
 *      tell wiring or signal trouble from a dead card), card info, root
 *      listing, the trap's own tag_reads_v2.csv (line count, first and last
 *      lines), and a write/fsync/read-back/delete of a scratch file.
 *
 * Read-only towards the RTC's time: it never sets the clock or touches
 * Control_3, so what it reports is what the trap firmware left there. It
 * drives neither the servo nor the radio. Flash [env:trap_pcb] back after.
 *
 * Repeats so the wing can be reseated, or a line probed with a meter, while
 * watching the result change. */
#include <dirent.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdmmc_cmd.h"

#include "pcf8523.h"

/* The trap PCB's pins, [env:trap_pcb]; [env:featherwing_check] passes the
 * same values explicitly. */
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

#define CHECK_PERIOD_MS 10000

#define RTC_I2C_PORT I2C_NUM_0
#define RTC_I2C_ADDR 0x68
#define RTC_I2C_HZ 100000
#define I2C_TIMEOUT_MS 50

/* PCF8523 register map (datasheet section 8). */
#define PCF_CONTROL_1 0x00
#define PCF_CONTROL_3 0x02
#define PCF_SECONDS 0x03
#define PCF_TMR_B_REG 0x13
#define PCF_REG_COUNT 0x14

#define SD_MOUNT_POINT "/sdcard"
#define SD_RECORD_NAME "tag_reads_v2.csv"
#define SD_SCRATCH_PATH SD_MOUNT_POINT "/fwcheck.txt"

typedef enum {
    LINE_HIGH,     /* reads 1 with the pull-down on: held up from outside */
    LINE_LOW,      /* reads 0 with the pull-up on: held down from outside */
    LINE_FLOATING, /* follows whichever internal pull is on: nothing attached */
    LINE_ODD,      /* 1 with the pull-down, 0 with the pull-up: should not happen */
} line_level_t;

typedef struct {
    const char *name;
    int gpio;
} wing_line_t;

static const wing_line_t WING_LINES[] = {
    {"RTC SDA", RTC_SDA_GPIO}, {"RTC SCL", RTC_SCL_GPIO}, {"SD CS", SD_CS_GPIO},
    {"SD SCK", SD_SCK_GPIO},   {"SD MOSI", SD_MOSI_GPIO}, {"SD MISO", SD_MISO_GPIO},
};
#define WING_LINE_COUNT (sizeof(WING_LINES) / sizeof(WING_LINES[0]))

static const char *line_level_name(line_level_t level)
{
    switch (level) {
    case LINE_HIGH: return "HIGH";
    case LINE_LOW: return "LOW";
    case LINE_FLOATING: return "floating";
    default: return "odd";
    }
}

static line_level_t probe_line(int gpio)
{
    gpio_reset_pin((gpio_num_t)gpio);
    gpio_set_direction((gpio_num_t)gpio, GPIO_MODE_INPUT);

    gpio_set_pull_mode((gpio_num_t)gpio, GPIO_PULLDOWN_ONLY);
    esp_rom_delay_us(2000);
    int with_pulldown = gpio_get_level((gpio_num_t)gpio);

    gpio_set_pull_mode((gpio_num_t)gpio, GPIO_PULLUP_ONLY);
    esp_rom_delay_us(2000);
    int with_pullup = gpio_get_level((gpio_num_t)gpio);

    gpio_reset_pin((gpio_num_t)gpio);

    if (with_pulldown && with_pullup) {
        return LINE_HIGH;
    }
    if (!with_pulldown && !with_pullup) {
        return LINE_LOW;
    }
    if (!with_pulldown && with_pullup) {
        return LINE_FLOATING;
    }
    return LINE_ODD;
}

/* ---- 1. Line levels ------------------------------------------------------ */

typedef struct {
    line_level_t sda;
    line_level_t scl;
    unsigned low_count;
} lines_result_t;

static lines_result_t check_lines(void)
{
    lines_result_t r = {0};
    printf("[lines] each line read with the ESP32 pull-down, then the pull-up:\n");
    for (size_t i = 0; i < WING_LINE_COUNT; i++) {
        line_level_t level = probe_line(WING_LINES[i].gpio);
        printf("  %-8s GPIO%-2d %s\n", WING_LINES[i].name, WING_LINES[i].gpio, line_level_name(level));
        if (WING_LINES[i].gpio == RTC_SDA_GPIO) {
            r.sda = level;
        } else if (WING_LINES[i].gpio == RTC_SCL_GPIO) {
            r.scl = level;
        }
        if (level == LINE_LOW) {
            r.low_count++;
        }
    }

    if (r.sda == LINE_HIGH && r.scl == LINE_HIGH) {
        printf("  -> SDA/SCL pulled high: the wing's I2C pull-ups have power\n");
    } else if (r.low_count >= 4) {
        printf("  -> %u of %u lines held at 0 V: the wing looks UNPOWERED. Measure its 3V pin "
               "(pin 2) against GND (pin 4): it should read 3.3 V\n",
               r.low_count, (unsigned)WING_LINE_COUNT);
    } else if (r.sda == LINE_LOW || r.scl == LINE_LOW) {
        printf("  -> SDA or SCL held at 0 V while the SD lines are not: look for a short to GND on "
               "that line, or a chip holding it\n");
    } else if (r.sda == LINE_FLOATING || r.scl == LINE_FLOATING) {
        printf("  -> SDA or SCL floating: no pull-up reaches the ESP32 on that pin -- the wing is "
               "not connected there (socket, solder joint, or the track)\n");
    }
    return r;
}

/* ---- 2 and 3. I2C and the PCF8523 ---------------------------------------- */

static i2c_master_bus_handle_t i2c_bus = NULL;
static i2c_master_dev_handle_t rtc_dev = NULL;

static void i2c_close(void)
{
    if (rtc_dev != NULL) {
        i2c_master_bus_rm_device(rtc_dev);
        rtc_dev = NULL;
    }
    if (i2c_bus != NULL) {
        i2c_del_master_bus(i2c_bus);
        i2c_bus = NULL;
    }
}

static bool i2c_open(void)
{
    const i2c_master_bus_config_t bus_config = {
        .i2c_port = RTC_I2C_PORT,
        .sda_io_num = RTC_SDA_GPIO,
        .scl_io_num = RTC_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags = {.enable_internal_pullup = false},
    };
    esp_err_t err = i2c_new_master_bus(&bus_config, &i2c_bus);
    if (err != ESP_OK) {
        printf("[i2c] could not create the bus (%s)\n", esp_err_to_name(err));
        i2c_bus = NULL;
        return false;
    }
    return true;
}

/* Returns whether 0x68 answered. */
static bool check_i2c_scan(void)
{
    printf("[i2c] scanning 0x08-0x77:");
    bool rtc_seen = false;
    unsigned found = 0;
    for (uint16_t addr = 0x08; addr <= 0x77; addr++) {
        esp_err_t err = i2c_master_probe(i2c_bus, addr, I2C_TIMEOUT_MS);
        if (err == ESP_OK) {
            printf(" 0x%02X", addr);
            found++;
            if (addr == RTC_I2C_ADDR) {
                rtc_seen = true;
            }
        } else if (err == ESP_ERR_TIMEOUT) {
            printf(" -- bus STUCK at 0x%02X (ESP_ERR_TIMEOUT): SDA or SCL never goes high\n", addr);
            return false;
        }
    }
    if (found == 0) {
        printf(" nothing answered\n");
    } else {
        printf("\n");
    }
    if (!rtc_seen) {
        printf("  -> no PCF8523 at 0x68\n");
    }
    return rtc_seen;
}

static bool rtc_read(uint8_t first, uint8_t *out, size_t len)
{
    return i2c_master_transmit_receive(rtc_dev, &first, 1, out, len, I2C_TIMEOUT_MS) == ESP_OK;
}

static bool rtc_write(uint8_t reg, uint8_t value)
{
    const uint8_t buf[2] = {reg, value};
    return i2c_master_transmit(rtc_dev, buf, sizeof(buf), I2C_TIMEOUT_MS) == ESP_OK;
}

static const char *pm_meaning(uint8_t pm)
{
    switch (pm) {
    case 0: return "battery switch-over ON (standard), battery-low detection ON";
    case 1: return "battery switch-over ON (direct), battery-low detection ON";
    case 2:
    case 3: return "battery switch-over OFF, battery-low detection ON";
    case 4: return "battery switch-over ON (standard), battery-low detection OFF";
    case 5: return "battery switch-over ON (direct), battery-low detection OFF";
    case 7: return "battery switch-over OFF, battery-low detection OFF (power-on default)";
    default: return "not allowed by the datasheet";
    }
}

/* Returns whether the RTC passed: answers, holds a plausible time, ticks,
 * and takes a write. */
static bool check_rtc(void)
{
    const i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = RTC_I2C_ADDR,
        .scl_speed_hz = RTC_I2C_HZ,
    };
    if (i2c_master_bus_add_device(i2c_bus, &dev_config, &rtc_dev) != ESP_OK) {
        printf("[rtc] could not add the device\n");
        rtc_dev = NULL;
        return false;
    }

    uint8_t regs[PCF_REG_COUNT];
    if (!rtc_read(PCF_CONTROL_1, regs, sizeof(regs))) {
        printf("[rtc] answered the probe but the register read failed\n");
        return false;
    }
    printf("[rtc] registers 0x00-0x13:");
    for (size_t i = 0; i < sizeof(regs); i++) {
        printf(" %02X", regs[i]);
    }
    printf("\n");

    const uint8_t control_1 = regs[PCF_CONTROL_1];
    const uint8_t control_3 = regs[PCF_CONTROL_3];
    const uint8_t pm = (uint8_t)((control_3 >> 5) & 0x07);
    const bool stop = (control_1 & 0x20) != 0;
    const bool bsf = (control_3 & 0x08) != 0;
    const bool blf = (control_3 & 0x04) != 0;

    pcf8523_regs_t time_regs;
    memcpy(&time_regs, &regs[PCF_SECONDS], sizeof(time_regs));
    const bool os = pcf8523_oscillator_stopped(&time_regs);
    const uint32_t epoch = pcf8523_regs_to_epoch(&time_regs);
    pcf8523_civil_time_t civil;
    pcf8523_epoch_to_civil(epoch, &civil);

    printf("  time held: %04" PRId64 "-%02u-%02u %02u:%02u:%02u UTC (%s)\n", civil.year, civil.month,
           civil.day, civil.hour, civil.minute, civil.second,
           node_clock_epoch_is_plausible(epoch) ? "plausible" : "NOT plausible: never set, or lost");
    printf("  OS (oscillator stopped since last set): %s\n",
           os ? "SET -- it lost power with no backup since the time was written" : "clear");
    printf("  STOP bit: %s\n", stop ? "SET -- the clock is frozen" : "clear");
    printf("  Control_3 PM=%u%u%u: %s\n", (unsigned)((pm >> 2) & 1u), (unsigned)((pm >> 1) & 1u),
           (unsigned)(pm & 1u), pm_meaning(pm));
    if (pm == 7 || pm == 2 || pm == 3) {
        printf("  -> with switch-over OFF the coin cell is never used: the time is lost every time\n"
               "     the 3V rail drops, with or without a CR1220. The trap firmware never writes\n"
               "     Control_3 (Adafruit's RTClib writes 0x00 in adjust()).\n");
    }
    if (pm == 0 || pm == 1 || pm == 4 || pm == 5) {
        printf("  battery switch-over flag (ran on the coin cell at some point): %s\n",
               bsf ? "SET" : "clear");
    }
    if (pm < 4) {
        printf("  battery low flag: %s\n", blf ? "SET -- CR1220 missing or flat" : "clear");
    }

    /* Ticking: the seconds register must move. 2.1 s apart, so 2 or 3. */
    uint8_t s0 = 0;
    uint8_t s1 = 0;
    bool ticking = false;
    if (rtc_read(PCF_SECONDS, &s0, 1)) {
        vTaskDelay(pdMS_TO_TICKS(2100));
        if (rtc_read(PCF_SECONDS, &s1, 1)) {
            unsigned a = (unsigned)((s0 >> 4) & 0x07) * 10u + (s0 & 0x0F);
            unsigned b = (unsigned)((s1 >> 4) & 0x07) * 10u + (s1 & 0x0F);
            unsigned delta = (b + 60u - a) % 60u;
            ticking = delta >= 1 && delta <= 3;
            printf("  ticking: %s (seconds %02u -> %02u in 2.1 s)\n", ticking ? "yes" : "NO", a, b);
        }
    }

    /* Write test on Tmr_B_reg, unused while timer B is disabled (default). */
    bool write_ok = false;
    uint8_t original = 0;
    uint8_t readback = 0;
    if (rtc_read(PCF_TMR_B_REG, &original, 1)) {
        const uint8_t pattern = (uint8_t)(original ^ 0xA5);
        if (rtc_write(PCF_TMR_B_REG, pattern) && rtc_read(PCF_TMR_B_REG, &readback, 1)) {
            write_ok = readback == pattern;
        }
        (void)rtc_write(PCF_TMR_B_REG, original);
    }
    printf("  write/read-back (Tmr_B_reg): %s\n", write_ok ? "ok" : "FAILED");

    return ticking && write_ok && !stop;
}

/* ---- 4. microSD ----------------------------------------------------------- */

static char path_buf[300];
static char line_buf[160];
static char first_lines[3][160];
static char last_lines[3][160];

static void show_record_file(void)
{
    snprintf(path_buf, sizeof(path_buf), "%s/%s", SD_MOUNT_POINT, SD_RECORD_NAME);
    FILE *f = fopen(path_buf, "r");
    if (f == NULL) {
        printf("  %s: not on the card -- the trap has never recorded to this card\n", SD_RECORD_NAME);
        return;
    }
    unsigned long lines = 0;
    while (fgets(line_buf, sizeof(line_buf), f) != NULL) {
        line_buf[strcspn(line_buf, "\r\n")] = '\0';
        if (lines < 3) {
            strcpy(first_lines[lines], line_buf);
        }
        strcpy(last_lines[lines % 3], line_buf);
        lines++;
    }
    fclose(f);
    printf("  %s: %lu lines\n", SD_RECORD_NAME, lines);
    for (unsigned long i = 0; i < lines && i < 3; i++) {
        printf("    first %lu: %s\n", i + 1, first_lines[i]);
    }
    if (lines > 3) {
        unsigned long start = lines > 6 ? lines - 3 : 3;
        for (unsigned long i = start; i < lines; i++) {
            printf("    line %lu: %s\n", i + 1, last_lines[i % 3]);
        }
    }
}

static void list_root(void)
{
    DIR *dir = opendir(SD_MOUNT_POINT);
    if (dir == NULL) {
        printf("  could not open the root directory\n");
        return;
    }
    printf("  root directory:\n");
    unsigned count = 0;
    struct dirent *entry;
    while ((entry = readdir(dir)) != NULL) {
        snprintf(path_buf, sizeof(path_buf), "%s/%s", SD_MOUNT_POINT, entry->d_name);
        struct stat st;
        if (stat(path_buf, &st) == 0) {
            printf("    %-32s %10ld bytes%s\n", entry->d_name, (long)st.st_size,
                   S_ISDIR(st.st_mode) ? " (dir)" : "");
        } else {
            printf("    %s\n", entry->d_name);
        }
        count++;
    }
    closedir(dir);
    if (count == 0) {
        printf("    (empty)\n");
    }
}

static bool scratch_write_read(unsigned pass)
{
    FILE *f = fopen(SD_SCRATCH_PATH, "w");
    if (f == NULL) {
        printf("  write test: fopen for writing FAILED\n");
        return false;
    }
    char expected[48];
    snprintf(expected, sizeof(expected), "featherwing_check pass %u", pass);
    bool ok = fputs(expected, f) >= 0 && fflush(f) == 0 && fsync(fileno(f)) == 0;
    fclose(f);
    if (!ok) {
        printf("  write test: write/fsync FAILED\n");
        return false;
    }
    f = fopen(SD_SCRATCH_PATH, "r");
    if (f == NULL) {
        printf("  write test: fopen for reading FAILED\n");
        return false;
    }
    char got[48] = {0};
    ok = fgets(got, sizeof(got), f) != NULL && strcmp(got, expected) == 0;
    fclose(f);
    unlink(SD_SCRATCH_PATH);
    printf("  write/fsync/read-back/delete: %s\n", ok ? "ok" : "FAILED (read back differs)");
    return ok;
}

static const char *sd_hint(esp_err_t err)
{
    switch (err) {
    case ESP_ERR_TIMEOUT:
        return "the card stopped answering during initialisation: no card, or a card without a "
               "steady 3.3 V";
    case ESP_ERR_INVALID_RESPONSE:
    case ESP_ERR_INVALID_CRC:
        return "garbled answers: check SCK/MOSI/MISO wiring";
    case ESP_FAIL:
        return "the card answered but has no FAT filesystem: format it FAT32 on a PC";
    case ESP_ERR_NOT_FOUND:
        return "no card answered at all";
    default:
        return "see the ESP-IDF lines above";
    }
}

/* One mount attempt at freq_khz, SPI bus included. On success the bus stays
 * up for the caller to free after unmounting. */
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
        printf("[sd] could not initialise the SPI bus (%s)\n", esp_err_to_name(err));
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

static bool check_sd(unsigned pass)
{
    sdmmc_host_t host;
    sdmmc_card_t *card = NULL;
    int freq_khz = SDMMC_FREQ_DEFAULT; /* 20 MHz, what the trap firmware uses */
    esp_err_t err = sd_mount(freq_khz, &host, &card);
    if (err != ESP_OK) {
        printf("[sd] mount at 20 MHz FAILED (%s): %s\n", esp_err_to_name(err), sd_hint(err));
        freq_khz = SDMMC_FREQ_PROBING; /* 400 kHz: slow and forgiving */
        err = sd_mount(freq_khz, &host, &card);
        if (err != ESP_OK) {
            printf("[sd] mount at 400 kHz FAILED too (%s): %s\n", esp_err_to_name(err), sd_hint(err));
            return false;
        }
        printf("[sd] mounted at 400 kHz only: the card works, but 20 MHz does not -- the trap\n"
               "     firmware will fail on it. Look at SCK/MOSI/MISO length, joints and GND\n");
    } else {
        printf("[sd] mounted at 20 MHz\n");
    }
    sdmmc_card_print_info(stdout, card);
    list_root();
    show_record_file();
    bool ok = scratch_write_read(pass);

    esp_vfs_fat_sdcard_unmount(SD_MOUNT_POINT, card);
    spi_bus_free((spi_host_device_t)host.slot);
    return ok;
}

/* ---- The loop --------------------------------------------------------------- */

static void featherwing_check_task(void *arg)
{
    (void)arg;
    for (unsigned pass = 1;; pass++) {
        printf("\n==== FeatherWing check, pass %u ====\n", pass);
        printf("pins: SDA %d, SCL %d, SD CS %d, SCK %d, MOSI %d, MISO %d\n", RTC_SDA_GPIO,
               RTC_SCL_GPIO, SD_CS_GPIO, SD_SCK_GPIO, SD_MOSI_GPIO, SD_MISO_GPIO);

        lines_result_t lines = check_lines();
        (void)lines;

        bool rtc_ok = false;
        if (i2c_open()) {
            if (check_i2c_scan()) {
                rtc_ok = check_rtc();
            }
            i2c_close();
        }

        bool sd_ok = check_sd(pass);

        printf("==== verdict: RTC %s, SD %s -- next pass in %d s ====\n", rtc_ok ? "OK" : "FAIL",
               sd_ok ? "OK" : "FAIL", CHECK_PERIOD_MS / 1000);
        vTaskDelay(pdMS_TO_TICKS(CHECK_PERIOD_MS));
    }
}

void featherwing_check_main(void)
{
    /* This check prints its own reading of every I2C failure; the driver's
     * per-attempt lines ("probe device timeout", "GPIO n is not usable")
     * would only repeat it. The SD driver's own lines stay: they carry the
     * exact command that failed. */
    esp_log_level_set("i2c.master", ESP_LOG_NONE);
    esp_log_level_set("i2c.common", ESP_LOG_NONE);

    /* Its own task: FATFS, directory listing and printf together need more
     * than the 3.5 KiB main task stack this project is configured with. */
    xTaskCreate(featherwing_check_task, "fwcheck", 8192, NULL, 5, NULL);
}
