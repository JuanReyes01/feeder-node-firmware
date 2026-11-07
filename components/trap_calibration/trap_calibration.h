/* Each trap's own measured servo angles, kept in NVS so they survive a reboot
 * and a reflash (`pio run -t upload` does not touch the NVS partition).
 *
 * Written by apps/calibrate, read by apps/reader at boot. The angles depend on
 * how each horn sits on its spline, so they belong to the physical trap and
 * not to the build.
 *
 * Caller must have run nvs_flash_init() first.
 */
#ifndef TRAP_CALIBRATION_H
#define TRAP_CALIBRATION_H

#include <stdbool.h>

#include "esp_err.h"

/* Where apps/reader persists local_cycle's (state, angle). Named here because
 * saving a calibration has to clear it: see trap_calibration_save(). */
#define TRAP_STATE_NVS_NAMESPACE "trapstate"

/* True only if both angles exist and pass trap_cycle_geometry_valid(). */
bool trap_calibration_load(int *released, int *armed);

/* Stores both angles and clears the persisted trap state: a restored ARMED
 * carries an angle measured against the old calibration, and driving it after
 * a recalibration would command a position nobody chose. */
esp_err_t trap_calibration_save(int released, int armed);

#endif /* TRAP_CALIBRATION_H */
