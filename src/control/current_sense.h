#ifndef CURRENT_SENSE_H
#define CURRENT_SENSE_H

/* Firmware side of current measurement: ADC counts -> amps, with the
 * start-up offset calibration every drive does. While the PWM is off no
 * current flows, so whatever the ADC reads is offset; averaging N samples
 * gives the zero point of each channel. Gain errors cannot be found this
 * way (they need a known current) and stay.                               */

#include <stdint.h>

typedef struct {
    int   bits;          /* 0: readings are already in amps (no ADC)       */
    float lsb;           /* amps per count                                  */
    float zero[2];       /* zero point per channel: counts, or amps if bits = 0 */
    float acc[2];
    int   n, n_target;
    int   calibrated;
} current_sense_t;

void cs_init(current_sense_t *cs, int bits, float range, int n_calib);
/* Feed one sample taken with the PWM off; returns 1 once calibration is done. */
int  cs_calibrate(current_sense_t *cs, float raw_a, float raw_b);
/* Raw reading (counts, or amps if bits = 0) -> calibrated phase currents. */
void cs_convert(const current_sense_t *cs, float raw_a, float raw_b, float *ia, float *ib);

#endif /* CURRENT_SENSE_H */
