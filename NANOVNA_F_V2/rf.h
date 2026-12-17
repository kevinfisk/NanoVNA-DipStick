/*
 * DipStick for NanoVNA-F V2: signal source, receiver switching and sampling.
 * Written from scratch for this board. GPL v3 or later, like DipStick.
 */
#pragma once
#include <stdint.h>

typedef struct { float re, im; } cf_t;
typedef struct {
  cf_t ref, dut, aux;      /* receiver reading on the reference path, the test port, the internal standard */
  int lo, hi;              /* smallest and largest raw sample seen on the reference reading */
  int ok;                  /* 0 if the sampler did not deliver data */
} rf_meas_t;

#define RF_SI5351_FOUND 1
#define RF_ADC_RUNNING  2
int  rf_init(void);                       /* returns RF_* flags */
#ifdef DT_FV3
typedef uint64_t rf_freq_t;               /* V3: up to 6.3 GHz */
#else
typedef uint32_t rf_freq_t;
#endif
void rf_set_freq(rf_freq_t hz);           /* 50 kHz .. FREQUENCY_MAX; waits for the source to settle */
void rf_measure(rf_meas_t *m, uint32_t nsamp);   /* nsamp is a multiple of 10 (1500 = 1 ms; Rev.C 750) */
int  rf_measure_s11(cf_t *g, uint32_t nsamp);    /* raw reflection (test port / reference); 0 if no data */
float rf_level_db(const cf_t *z, uint32_t nsamp);   /* signal level, dB below full scale */
#ifdef DT_FV3
int  rf_v3_lmx(void);                     /* 1: LMX2572-type synthesizers, 0: MAX2870-type (known after rf_init) */
int  rf_v3_gain(void);                    /* receiver gain step the last reading used, 0 (lowest) .. 3 */
int  rf_measure_s21(cf_t *g, uint32_t nsamp);   /* raw transmission (port 2 / reference), gain ranged on port 2;
                                                   0 if no data, 2 if port 2 clipped even at the lowest gain */
int  rf_probe_levels(int lv[3], float *s21_db, uint32_t nsamp);   /* S21_PROBE builds only */
#endif
