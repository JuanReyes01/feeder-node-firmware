/* One repository, three binaries.
 *
 * All three apps are compiled into every image and this picks the entry
 * point at build time, which keeps the ESP-IDF build simple: one project,
 * one CMake target, and the only difference between the boards is a flag
 * in platformio.ini.
 *
 *   pio run -e reader          -> device 1, the RFID reader
 *   pio run -e release         -> device 2, the servo
 *   pio run -e gateway         -> device 3, the ESP-NOW/USB-serial bridge
 *   pio run -e calibrate       -> latch calibration over the USB console
 *   pio run -e featherwing_check -> Adalogger FeatherWing (RTC + SD) check
 *   pio run -e bench_check     -> bench check of a trap PCB: reader, servo,
 *                                  RTC and SD in one flash
 *   pio run -e reader_gateway  -> device 1, station link over the gateway
 *                                  above instead of Wi-Fi or USB-serial
 */
void reader_main(void);
void release_main(void);
void gateway_main(void);
void calibrate_main(void);
void featherwing_check_main(void);
void bench_check_main(void);

void app_main(void)
{
#ifdef APP_RELEASE
    release_main();
#elif defined(APP_GATEWAY)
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
