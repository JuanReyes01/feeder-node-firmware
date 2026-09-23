/* One repository, two binaries.
 *
 * Both apps are compiled into both images and this picks the entry point at
 * build time, which keeps the ESP-IDF build simple: one project, one CMake
 * target, and the only difference between the two devices is a flag in
 * platformio.ini.
 *
 *   pio run -e reader   -> device 1, the RFID reader
 *   pio run -e release  -> device 2, the servo
 */
void reader_main(void);
void release_main(void);

void app_main(void)
{
#ifdef APP_RELEASE
    release_main();
#else
    reader_main();
#endif
}
