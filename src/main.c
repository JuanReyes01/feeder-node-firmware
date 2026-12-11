/* One repository, several binaries.
 *
 * Every app is compiled into every image and this picks the entry point at
 * build time, which keeps the ESP-IDF build simple: one project, one CMake
 * target, and the only difference between the boards is a flag in
 * platformio.ini.
 *
 *   pio run -e trap_pcb          -> the trap (apps/reader): RFID reader,
 *                                   latch servo and station link on one ESP32
 *   pio run -e gateway           -> the ESP-NOW/USB-serial bridge to the station
 *   pio run -e calibrate         -> latch calibration over the USB console
 *   pio run -e featherwing_check -> Adalogger FeatherWing (RTC + SD) check
 *   pio run -e bench_check       -> bench check of a trap PCB: reader, servo,
 *                                   RTC and SD in one flash
 */
void reader_main(void);
void gateway_main(void);
void calibrate_main(void);
void featherwing_check_main(void);
void bench_check_main(void);

void app_main(void)
{
#if defined(APP_GATEWAY)
    gateway_main();
#elif defined(APP_CALIBRATE)
    calibrate_main();
#elif defined(APP_FEATHERWING_CHECK)
    featherwing_check_main();
#elif defined(APP_BENCH_CHECK)
    bench_check_main();
#else
    reader_main();
#endif
}
