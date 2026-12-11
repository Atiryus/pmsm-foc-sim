#ifndef SENSORS_H
#define SENSORS_H

/* The measurement hardware between the motor and the MCU.
 *
 * Phase currents: shunt + amplifier + ADC. The amplifier is biased to
 * mid-scale, so 0 A reads about 2^(bits-1) counts; each phase has its own
 * offset (amplifier and ADC offset, referred to amps), gain error and noise.
 * Rotor angle: incremental encoder, counts per mechanical revolution.
 *
 * bits = 0 skips the ADC (continuous reading, offset/gain/noise still
 * applied); enc_counts = 0 gives the exact angle.                         */

#include <stdint.h>

typedef struct {
    int      bits;          /* ADC resolution; 0 = no quantisation           */
    double   range;         /* +/- full-scale current [A]                    */
    double   offset[2];     /* phase a, b offset [A]                         */
    double   gain[2];       /* phase a, b gain (1.0 = exact)                 */
    double   noise;         /* white noise, rms [A]                          */
    int      enc_counts;    /* counts per mechanical revolution; 0 = exact   */
    uint64_t rng;           /* noise generator state                         */
} sensors_t;

typedef struct {
    int32_t  adc[2];        /* raw counts, phase a and b (bits > 0)          */
    double   analog[2];     /* sensor output in amps before the ADC          */
    uint32_t enc;           /* encoder count (enc_counts > 0)                */
    double   thm;           /* exact angle, used when enc_counts = 0         */
} sensor_reading_t;

/* Exact sensing: what steps 1 and 2 used. */
void sensors_ideal(sensors_t *s);
/* Typical 230 V drive: 12-bit ADC over +/-12 A, offsets +0.12 / -0.08 A,
 * gain +2 % / -1 %, 15 mA rms noise, 2500-line encoder (10000 counts).  */
void sensors_typical(sensors_t *s);

void sensors_read(sensors_t *s, const double i_abc[3], double thm, sensor_reading_t *r);

#endif /* SENSORS_H */
