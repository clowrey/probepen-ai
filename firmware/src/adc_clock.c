#include "probepen_clock.h"

uint32_t adc_clock_split(uint32_t k, float adc_max_hz, uint32_t *enc, uint32_t *m) {
    uint32_t kmax = (uint32_t)(adc_max_hz / AD9288_MIN_HZ);   /* 75 at 150 MHz, 125 at 250 MHz */
    uint32_t best_e = 1u, best_m = 1u;
    if (kmax < 1u) {
        kmax = 1u;
    }
    if (k < 1u) {
        k = 1u;
    }
    if (k <= kmax) {
        best_e = k;
    } else {
        /* the nearest product e * m (m >= 2), the slowest encode clock first */
        uint32_t best_err = UINT32_MAX;
        for (uint32_t e = kmax; e >= 1u && best_err; --e) {
            uint32_t mm = (k + e / 2u) / e;
            if (mm < 2u) {
                continue;
            }
            uint32_t p = e * mm;
            uint32_t err = p > k ? p - k : k - p;
            if (err < best_err) {
                best_err = err;
                best_e = e;
                best_m = mm;
            }
        }
    }
    if (enc) {
        *enc = best_e;
    }
    if (m) {
        *m = best_m;
    }
    return best_e * best_m;
}
