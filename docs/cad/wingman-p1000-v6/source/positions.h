#ifndef WINGMAN_R4_POSITIONS_H
#define WINGMAN_R4_POSITIONS_H

/* Independent absolute counts. No device access or pulse generation.
 * Positive = toward nozzle. Zero is a repeatable retracting Hall transition
 * on each axis. Signed park offsets can differ from the Hall transitions.
 * Replace the five fields with observed counts after calibration.
 * Keep measured values and CAD travel studies separate.
 */
#include <stdint.h>
#include <stdbool.h>
typedef struct {
    int32_t p_park, p_first, p_second, e_park, e_end;
} HolderPositions;

static const HolderPositions holder_calibration = {0, 0, 0, 0, 0};

static inline bool holder_allows(HolderPositions c, bool p_referenced,
        bool e_referenced, int32_t p, int32_t e) {
    return p_referenced && e_referenced &&
           c.p_park < c.p_first && c.p_first < c.p_second &&
           c.e_park < c.e_end &&
           p >= c.p_park && p <= c.p_second &&
           e >= c.e_park && e <= c.e_end;
}
#endif
