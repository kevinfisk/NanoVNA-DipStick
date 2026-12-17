/*
 * DipStick for the NanoVNA-F V2 (SYSJOINT, 4.3 inch, 50 kHz - 3 GHz).
 *
 * The DipStick screens and analyzer (vna_modules/dt_*.c) are the same files the
 * NanoVNA-H4 build uses. On the H4 they sit on top of NanoVNA-D. This board has
 * no NanoVNA-D port, so this file supplies the part of it that DipStick needs,
 * under the same names: sweeps, the one-port calibration, storage, keys, touch,
 * the battery reading and the screen. Board details are in hw.c and rf.c.
 *
 * The calibration maths (cal_collect, cal_done, the error terms) follows
 * NanoVNA-D's main.c, by DiSlord, from the original NanoVNA by edy555.
 *
 * No interrupts and no RTOS: one loop sweeps, reads the keys and draws.
 *
 * GPL v3 or later, same as NanoVNA-D.
 */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include "hw.h"
#include "rf.h"
#include "dt_gfx.h"

//------------------------------------------------------------------------------
// The NanoVNA-D names DipStick is written against
//------------------------------------------------------------------------------
#ifdef DT_FV3
typedef uint64_t freq_t;                    // NanoVNA-F V3 (V0.5): up to 6.3 GHz, past 32 bits
#else
typedef uint32_t freq_t;
#endif
typedef uint32_t systime_t;
#define SWEEP_POINTS_MAX 201
#define SWEEP_POINTS_MIN 21
#define SAVEAREA_MAX 5
#define TRACES_MAX 4
#define LCD_WIDTH 480                       // the layout grid on its side: touch_position() answers in this
#define LCD_HEIGHT 320
#define SPI_BUFFER_SIZE (480 * 16)          // drawing band: 16 rows of real pixels
#define FREQUENCY_MIN 50000U
#ifdef DT_F1
#define FREQUENCY_MAX 1300000000U   // original NanoVNA-F: Si5351 harmonics
#elif defined(DT_FV3)
#define FREQUENCY_MAX 6300000000ULL // NanoVNA-F V3: the synthesizers' range, as the stock firmware (and NanoVNA-Saver's
                                    // F_V3 driver) use it. freq_t is 64 bits on this build only
#else
#define FREQUENCY_MAX 3000000000U
#endif
#define INFINITY_F INFINITY
#define vna_isinff(x) isinf(x)
#define vna_sqrtf(x) sqrtf(x)
#define vna_atan2f atan2f
#define VNA_PI 3.14159265358979323846f
#define vna_log10f_x_10(x) (10.0f * log10f(x))
#define MS2ST(ms) ((systime_t)(ms))
#define __DT_ANALYZER__
#define __DT_UI__
#define VNA_MODE(x) 0
#define DT_LOG(...) do {} while (0)

enum { ST_START, ST_STOP, ST_CENTER, ST_SPAN, ST_CW };
enum { TRC_LOGMAG = 0, TRC_SMITH = 3, TRC_SWR = 6, TRC_R = 9, TRC_X = 10 };
#define MEASURE_NONE 0
#define MEASURE_DT_ANALYZER 7
#define MEASURE_UPD_SWEEP 1
#define CAL_LOAD 0
#define CAL_OPEN 1
#define CAL_SHORT 2
#define CAL_THRU 3
#define CAL_ISOLN 4
#define ETERM_ED 0                          // directivity, kept where LOAD was read
#define ETERM_ES 1                          // source match, where OPEN was
#define ETERM_ER 2                          // reflection tracking, where SHORT was
#define CALSTAT_LOAD  0x001
#define CALSTAT_OPEN  0x002
#define CALSTAT_SHORT 0x004
#define CALSTAT_THRU  0x008
#define CALSTAT_ISOLN 0x010
#define CALSTAT_ED    CALSTAT_LOAD
#define CALSTAT_ES    0x020
#define CALSTAT_ER    0x040
#define CALSTAT_ET    0x080
#define CALSTAT_APPLY 0x100
#define REDRAW_PLOT 0x01
#define REDRAW_ALL  0x02
#define REDRAW_BATTERY 0x04
#define UI_NORMAL 0
#define OP_NONE  0
#define OP_LEVER 1
#define OP_TOUCH 2
#define EVT_BUTTON_SINGLE_CLICK 0x01
#define EVT_BUTTON_DOWN_LONG    0x04
#define EVT_UP   0x10
#define EVT_DOWN 0x20
#define EVT_TOUCH_NONE     0
#define EVT_TOUCH_DOWN     1
#define EVT_TOUCH_PRESSED  2
#define EVT_TOUCH_RELEASED 3
#define BUTTON_UP   1
#define BUTTON_DOWN 2
#define BUTTON_PUSH 4

// Bands, modes and results: as in nanovna.h
typedef struct { freq_t lo, hi; const char *name; } dt_band_t;
#define DT_BAND_COUNT     26   // with ADS-B 978 and 1090
#define DT_BAND_HF_FIRST    0
#define DT_BAND_VU_FIRST   10
#define DT_BAND_LORA_FIRST 16
#define DT_BAND_SVC_FIRST  19
enum { DT_MODE_BAND = 0, DT_MODE_CW, DT_MODE_DIGI, DT_MODE_SSB, DT_MODE_AM, DT_MODE_FM, DT_MODE_COUNT };
enum { DT_ITU_R1 = 1, DT_ITU_R2 = 2, DT_ITU_R3 = 3 };
typedef struct { uint8_t flags, stamp; float swr, r, x; freq_t f_dip, bw_lo, bw_hi; } dt_result_t;
extern const dt_band_t dt_bands[DT_BAND_COUNT];
extern int8_t dt_mode;
extern int8_t dt_itu;
freq_t dt_band_lo(int b);
freq_t dt_band_hi(int b);
freq_t dt_band_center(int b);
void dt_mode_apply(void);
void dt_itu_apply(int region);
typedef struct { uint8_t flags; float delay; float loss_lo, loss_hi; freq_t f_lo, f_hi; } dt_cable_t;
#define DT_CABLE_VALID   0x01
#define DT_CABLE_SHORT   0x02
#define DT_CABLE_LOADED  0x04
#define DT_CABLE_ALIAS   0x08
#define DT_CFG_FLAGS_RAW  config._reserved[1]
#define DT_FLAG_Z75       0x10
#define DT_CAL_IMPORTED 0xD1
#define DT_CAL_FROM_SD  0xD2
#define DT_CAL_STARTER  0xD3
float dt_port_z(void);

//------------------------------------------------------------------------------
// What is kept in flash (addresses in hw.h, clear of the stock firmware's own data)
//------------------------------------------------------------------------------
#define FV2_MAGIC      0x44543246u                  // "F2TD"
#ifdef DT_FV3
#define PROPS_MAGIC    0x36543346u                  // "F3T6": V0.5 calibration slots, 64-bit frequencies
#else
#define PROPS_MAGIC    FV2_MAGIC
#endif
#define CONFIG_ADDR    (FLASH2_BASE)                // 1 sector
#define RESULTS_ADDR   (FLASH2_BASE + 0x0800u)      // 1 sector: saved results
#define SLOT_ADDR(i)   (FLASH2_BASE + 0x1000u + (uint32_t)(i) * 0x2000u)   // 4 sectors a calibration
#define DT_RESULTS_SIZE 0x800

typedef struct {
  uint32_t magic;
  freq_t _cal_frequency0, _cal_frequency1, _frequency0, _frequency1;
  uint16_t _cal_status, _sweep_points, _cal_sweep_points;
  uint8_t _reserved, _spare;
  float _cal_data[5][SWEEP_POINTS_MAX][2];
  uint32_t checksum;
} properties_t;
_Static_assert(sizeof(properties_t) <= 0x2000, "a calibration fits its four sectors");

typedef struct {
  uint32_t magic;
  uint8_t _reserved[4];                             // DipStick's own settings (theme, flags, band)
  uint8_t _brightness, _band_mode;
  uint8_t touch_ok, _spare;
  int32_t touch[5];                                 // axes swapped, then x and y: reading at the first target, change to the next
  uint32_t checksum;
} config_t;

static properties_t current_props;
static config_t config = {FV2_MAGIC, {0}, 70, 0, 0, 0, {0}, 0};
#define frequency0       current_props._frequency0
#define frequency1       current_props._frequency1
#define sweep_points     current_props._sweep_points
#define cal_frequency0   current_props._cal_frequency0
#define cal_frequency1   current_props._cal_frequency1
#define cal_sweep_points current_props._cal_sweep_points
#define cal_status       current_props._cal_status
#define cal_data         current_props._cal_data

static float measured[2][SWEEP_POINTS_MAX][2] DT_HI_RAM;
// As main.c: true from a completed sweep until what is swept changes, so the DT screens
// (dt_ui_draw) never analyse the previous range's data as the new one's.
// set_sweep_frequency() and load_properties() always clear it, set_sweep_points() when the count changes.
static bool dt_sweep_fresh;
static struct { bool enabled; int type; } trace[TRACES_MAX];
static int ui_mode = UI_NORMAL;
static uint16_t operation_requested, redraw_request, last_button;
static systime_t last_button_down_ticks;
static uint16_t spi_buffer[SPI_BUFFER_SIZE] DT_HI_RAM __attribute__((aligned(4)));   // aligned: also scratch for the S21 store

static uint32_t checksum(const void *p, uint32_t len) {
  const uint32_t *w = (const uint32_t *)p;
  uint32_t v = 0;
  for (uint32_t i = 0; i < len / 4; i++) v = ((v << 5) | (v >> 27)) + w[i];
  return v;
}

static int config_save(void) {
  config.magic = FV2_MAGIC;
  config.checksum = checksum(&config, offsetof(config_t, checksum));
  return flash2_erase(CONFIG_ADDR, FLASH2_SECTOR) && flash2_write(CONFIG_ADDR, &config, sizeof config) ? 0 : -1;
}
static void config_load(void) {
  const config_t *c = (const config_t *)CONFIG_ADDR;
  if (c->magic == FV2_MAGIC && c->checksum == checksum(c, offsetof(config_t, checksum))) config = *c;
}

#ifdef DT_FV3
// V0.4 moved the settings area (v3_store.h). Copy the old one across once, before anything is read.
#include "v3_store.h"
// V0.6: USB serial port and the NanoVNA text shell, for NanoVNA-Saver and other PC programs
#include "usb_cdc.h"
#define V3_SHELL_RAM DT_HI_RAM
#include "v3_shell.h"
// Take what the host has sent, up to the end of a line; true when a command waits (run between sweeps)
static bool v3_pump(void) {
  int c;
  while (!v3_shell_ready() && (c = usb_cdc_getc()) >= 0) v3_shell_feed(c);
  return v3_shell_ready();
}
static int v3s_valid(uintptr_t area) {
  const config_t *c = (const config_t *)area;
  return c->magic == FV2_MAGIC && c->checksum == checksum(c, offsetof(config_t, checksum));
}
static int v3s_erase(uintptr_t a, uint32_t n) { return flash2_erase((uint32_t)a, n); }
static int v3s_write(uintptr_t a, const void *p, uint32_t n) { return flash2_write((uint32_t)a, p, n); }
static int v3_store_result = -1;
static void v3_store_move(void) {
  extern uint32_t _image_end;
  const v3_store_ops_t o = {FLASH2_OLD_BASE, FLASH2_BASE, FLASH2_SIZE, (uintptr_t)&_image_end, v3s_valid, v3s_erase, v3s_write};
  v3_store_result = v3_store_migrate(&o);
}
#endif

static const properties_t *get_properties(int id) {
  if (id < 0 || id >= SAVEAREA_MAX) return NULL;
  const properties_t *p = (const properties_t *)SLOT_ADDR(id);
  if (p->magic != PROPS_MAGIC || p->checksum != checksum(p, offsetof(properties_t, checksum))) return NULL;
  return p;
}
static bool caldata_verify(int id) { return get_properties(id) != NULL; }
static int caldata_save(int id) {
  if (id < 0 || id >= SAVEAREA_MAX) return -1;
  current_props.magic = PROPS_MAGIC;
  current_props.checksum = checksum(&current_props, offsetof(properties_t, checksum));
  return flash2_erase(SLOT_ADDR(id), 0x2000) && flash2_write(SLOT_ADDR(id), &current_props, sizeof current_props) ? 0 : -1;
}
static int load_properties(int id) {
  const properties_t *p = get_properties(id);
  if (!p) return -1;
  current_props = *p;
  dt_sweep_fresh = false;
  return 0;
}
static int dt_import_old_cal(void) { return 0; }    // nothing from another firmware to bring in

#ifdef DT_FV3
// V0.5 made frequencies 64-bit, so a calibration slot saved by V0.2-V0.4 has the older layout
// (32-bit frequencies, magic F2TD). Rewrite each such slot once, at start, in the new layout.
typedef struct {
  uint32_t magic;
  uint32_t f[4];                                    // cal_frequency0, cal_frequency1, frequency0, frequency1
  uint16_t _cal_status, _sweep_points, _cal_sweep_points;
  uint8_t _reserved, _spare;
  float _cal_data[5][SWEEP_POINTS_MAX][2];
  uint32_t checksum;
} properties_v1_t;
_Static_assert(sizeof(properties_v1_t) <= 0x2000, "the old layout");
static int props_upgraded, props_failed;            // slots rewritten (or not) at this start, for the start screen
static void props_upgrade(void) {
  for (int id = 0; id < SAVEAREA_MAX; id++) {
    const properties_v1_t *o = (const properties_v1_t *)SLOT_ADDR(id);
    if (o->magic != FV2_MAGIC || o->checksum != checksum(o, offsetof(properties_v1_t, checksum))) continue;
    memset(&current_props, 0, sizeof current_props);
    current_props._cal_frequency0 = o->f[0]; current_props._cal_frequency1 = o->f[1];
    current_props._frequency0 = o->f[2];     current_props._frequency1 = o->f[3];
    current_props._cal_status = o->_cal_status; current_props._sweep_points = o->_sweep_points;
    current_props._cal_sweep_points = o->_cal_sweep_points;
    current_props._reserved = o->_reserved;  current_props._spare = o->_spare;
    memcpy(current_props._cal_data, o->_cal_data, sizeof current_props._cal_data);
    if (caldata_save(id) == 0 && get_properties(id)) props_upgraded++; else props_failed++;
  }
  memset(&current_props, 0, sizeof current_props);
}
#endif

static void dt_results_write(const void *buf) {
  if (flash2_erase(RESULTS_ADDR, FLASH2_SECTOR)) flash2_write(RESULTS_ADDR, buf, DT_RESULTS_SIZE);
}
#define DT_SAVED_AREA ((const dt_saved_t *)RESULTS_ADDR)
#define DT_SAVED_WRITE(buf) dt_results_write(buf)

//------------------------------------------------------------------------------
// Time
//------------------------------------------------------------------------------
static systime_t chVTGetSystemTimeX(void) { return now_ms(); }
static void chThdSleepMilliseconds(int ms) {
  uint32_t t = now_ms();
  // the turn count is a backstop (about twice as long), so a stopped timer could never hang the unit
  for (uint32_t turns = (uint32_t)ms * 500u + 500u; turns && now_ms() - t < (uint32_t)ms; turns--) spin(200);
}

//------------------------------------------------------------------------------
// Sweep and calibration
//------------------------------------------------------------------------------
#ifdef DT_F1                                // original NanoVNA-F: codec frames at 48 kHz, whole milliseconds
#define NSAMP_SWEEP 96u                     // 2 ms a reading
#define NSAMP_CAL   384u                    // 8 ms a reading while calibrating
#elif defined(DT_FV2_REVC)                  // half the sample rate
#define NSAMP_SWEEP 450u                    // 0.6 ms a reading
#define NSAMP_CAL   1500u                   // 2 ms a reading while calibrating
#else
#define NSAMP_SWEEP 900u
#define NSAMP_CAL   3000u
#endif
static uint32_t sweep_nsamp = NSAMP_SWEEP;
static void input_poll(void);

static freq_t getFrequency(int i) {
  int n = sweep_points > 1 ? sweep_points - 1 : 1;
  return frequency0 + (freq_t)((uint64_t)(frequency1 - frequency0) * (uint32_t)i / (uint32_t)n);
}
static freq_t getFrequencyStep(void) { return sweep_points > 1 ? (frequency1 - frequency0) / (sweep_points - 1) : 0; }
static freq_t get_sweep_frequency(int t) {
  return t == ST_CENTER ? frequency0 / 2 + frequency1 / 2 : t == ST_START ? frequency0 : t == ST_SPAN ? frequency1 - frequency0 : frequency1;
}
static void set_sweep_points(int n) {
  if (n < SWEEP_POINTS_MIN) n = SWEEP_POINTS_MIN;
  if (n > SWEEP_POINTS_MAX) n = SWEEP_POINTS_MAX;
  if (n != sweep_points) dt_sweep_fresh = false;
  sweep_points = (uint16_t)n;
}
static void set_sweep_frequency(int t, freq_t f) {
  if (f < FREQUENCY_MIN) f = FREQUENCY_MIN;
  if (f > FREQUENCY_MAX) f = FREQUENCY_MAX;
  dt_sweep_fresh = false;
  if (t == ST_CW) { frequency0 = frequency1 = f; return; }
  if (t == ST_START) { frequency0 = f; if (frequency1 < f) frequency1 = f; }
  else { frequency1 = f; if (frequency0 > f) frequency0 = f; }
}

// S11m' = S11m - Ed;  S11a = S11m' / (Er + Es S11m')
static void apply_error_term(float d[2], float c[3][2]) {
  float mr = d[0] - c[ETERM_ED][0], mi = d[1] - c[ETERM_ED][1];
  float er = c[ETERM_ER][0] + mr * c[ETERM_ES][0] - mi * c[ETERM_ES][1];
  float ei = c[ETERM_ER][1] + mr * c[ETERM_ES][1] + mi * c[ETERM_ES][0];
  float sq = er * er + ei * ei;
  if (sq <= 0) return;
  d[0] = (mr * er + mi * ei) / sq;
  d[1] = (mi * er - mr * ei) / sq;
}
// Error terms at f, from the stored calibration's own frequency grid
static void cal_interpolate(freq_t f, float c[3][2]) {
  int n = cal_sweep_points, i = 0;
  float t = 0;
  if (n < 2 || f <= cal_frequency0) i = 0;
  else if (f >= cal_frequency1) { i = n - 2; t = 1; }
  else {
    freq_t span = cal_frequency1 - cal_frequency0;
    uint64_t pos = (uint64_t)(f - cal_frequency0) * (uint32_t)(n - 1);
    i = (int)(pos / span);
    t = (float)(freq_t)(pos % span) / (float)span;   // the remainder is below span, so it fits freq_t
    if (i > n - 2) { i = n - 2; t = 1; }
  }
  for (int k = 0; k < 3; k++)
    for (int j = 0; j < 2; j++) {
      float a = cal_data[k][i][j], b = n > 1 ? cal_data[k][i + 1][j] : a;
      c[k][j] = a + (b - a) * t;
    }
}

// One sweep into measured[0]. Returns false if a key or touch cut it short.
static bool sweep(bool break_on_operation) {
  int n = sweep_points;
  bool apply = (cal_status & CALSTAT_APPLY) != 0;
#ifdef S21_PROBE
  apply = false;                            // test build: an S11 calibration means nothing for S21
#endif
  bool same_grid = cal_frequency0 == frequency0 && cal_frequency1 == frequency1 && cal_sweep_points == n;
  for (int i = 0; i < n; i++) {
    freq_t f = getFrequency(i);
    cf_t g;
    rf_set_freq(f);
    rf_measure_s11(&g, sweep_nsamp);
    float d[2] = {g.re, g.im};
    if (apply) {
      float c[3][2];
      if (same_grid) memcpy(c, (float[3][2]){{cal_data[0][i][0], cal_data[0][i][1]}, {cal_data[1][i][0], cal_data[1][i][1]},
                                             {cal_data[2][i][0], cal_data[2][i][1]}}, sizeof c);
      else cal_interpolate(f, c);
      apply_error_term(d, c);
    }
    measured[0][i][0] = d[0]; measured[0][i][1] = d[1];
    if (break_on_operation) {
      input_poll();
      if (operation_requested) return false;
#ifdef DT_FV3
      if (v3_pump()) return false;          // a USB command waits: run it now, sweep again after
#endif
    }
  }
  return true;
}
static void dt_sweep_now(freq_t lo, freq_t hi, uint16_t points) {
  set_sweep_points(points);
  set_sweep_frequency(ST_START, lo);
  set_sweep_frequency(ST_STOP, hi);
  sweep(false);
}

static void eterm_set(int term, float re, float im) {
  for (int i = 0; i < sweep_points; i++) { cal_data[term][i][0] = re; cal_data[term][i][1] = im; }
}
// Es = (S11mo' + S11ms') / (S11mo' - S11ms'), with S11m' = S11m - Ed
static void eterm_calc_es(void) {
  for (int i = 0; i < sweep_points; i++) {
    float or_ = cal_data[CAL_OPEN][i][0] - cal_data[ETERM_ED][i][0], oi = cal_data[CAL_OPEN][i][1] - cal_data[ETERM_ED][i][1];
    float sr = cal_data[CAL_SHORT][i][0] - cal_data[ETERM_ED][i][0], si = cal_data[CAL_SHORT][i][1] - cal_data[ETERM_ED][i][1];
    float nr = sr + or_, ni = si + oi, dr = or_ - sr, di = oi - si, d = dr * dr + di * di;
    if (d <= 0) d = 1e-12f;
    cal_data[ETERM_ES][i][0] = (nr * dr + ni * di) / d;
    cal_data[ETERM_ES][i][1] = (ni * dr - nr * di) / d;
  }
  cal_status &= ~CALSTAT_OPEN;
  cal_status |= CALSTAT_ES;
}
// Er = sign * (1 - sign * Es) * S11ms'
static void eterm_calc_er(int sign) {
  for (int i = 0; i < sweep_points; i++) {
    float sr = cal_data[CAL_SHORT][i][0] - cal_data[ETERM_ED][i][0], si = cal_data[CAL_SHORT][i][1] - cal_data[ETERM_ED][i][1];
    float esr = cal_data[ETERM_ES][i][0], esi = cal_data[ETERM_ES][i][1];
    if (sign > 0) { esr = -esr; esi = -esi; }
    esr = 1 + esr;
    float err = esr * sr - esi * si, eri = esr * si + esi * sr;
    if (sign < 0) { err = -err; eri = -eri; }
    cal_data[ETERM_ER][i][0] = err;
    cal_data[ETERM_ER][i][1] = eri;
  }
  cal_status &= ~CALSTAT_SHORT;
  cal_status |= CALSTAT_ER;
}
static void cal_collect(int type) {
  static const struct { uint16_t set, clr; } how[] = {
    [CAL_LOAD]  = {CALSTAT_LOAD,  (uint16_t)~(CALSTAT_APPLY)},
    [CAL_OPEN]  = {CALSTAT_OPEN,  (uint16_t)~(CALSTAT_ES | CALSTAT_ER | CALSTAT_APPLY)},
    [CAL_SHORT] = {CALSTAT_SHORT, (uint16_t)~(CALSTAT_ES | CALSTAT_ER | CALSTAT_APPLY)},
  };
  if (type < 0 || type > CAL_SHORT) return;            // one port: no THRU or ISOLATION here
  if (cal_frequency0 != frequency0 || cal_frequency1 != frequency1 || cal_sweep_points != sweep_points) {
    cal_status = 0;
    cal_frequency0 = frequency0; cal_frequency1 = frequency1; cal_sweep_points = sweep_points;
  }
  cal_status &= how[type].clr;
  cal_status |= how[type].set;
  sweep_nsamp = NSAMP_CAL;
  sweep(false);                                        // APPLY is off: raw readings
  sweep_nsamp = NSAMP_SWEEP;
  memcpy(cal_data[type], measured[0], sizeof measured[0]);
}
static void cal_done(void) {
  if (!(cal_status & CALSTAT_LOAD)) eterm_set(ETERM_ED, 0, 0);
  if ((cal_status & CALSTAT_SHORT) && (cal_status & CALSTAT_OPEN)) { eterm_calc_es(); eterm_calc_er(-1); }
  else if (cal_status & CALSTAT_OPEN) {
    memcpy(cal_data[CAL_SHORT], cal_data[CAL_OPEN], sizeof cal_data[0]);
    cal_status &= ~CALSTAT_OPEN;
    eterm_set(ETERM_ES, 0, 0); eterm_calc_er(1);
  } else if (cal_status & CALSTAT_SHORT) { eterm_set(ETERM_ES, 0, 0); eterm_calc_er(-1); }
  cal_status |= CALSTAT_APPLY;
}

// Readouts the analyzer asks the firmware for
static float linear(const float *v) { return sqrtf(v[0] * v[0] + v[1] * v[1]); }
static inline void vna_sincosf(float a, float *sn, float *cs) { a *= 2 * VNA_PI; *sn = sinf(a); *cs = cosf(a); }
static void dt_rereference(const float *v, float *o);   // in dt_analyzer.c
static float swr(int i, const float *v) {
  (void)i;
  float g[2]; dt_rereference(v, g);
  float x = linear(g);
  return x > 0.99f ? INFINITY : (1 + x) / (1 - x);
}
// Z = 50 (1 + G) / (1 - G)
static void z_of(const float *v, float *r, float *x) {
  float dr = 1 - v[0], di = -v[1], d = dr * dr + di * di;
  if (d < 1e-12f) d = 1e-12f;
  *r = 50 * ((1 + v[0]) * dr + v[1] * di) / d;
  *x = 50 * (v[1] * dr - (1 + v[0]) * di) / d;
}
static float resistance(int i, const float *v) { (void)i; float r, x; z_of(v, &r, &x); return r; }
static float reactance(int i, const float *v)  { (void)i; float r, x; z_of(v, &r, &x); return x; }

// Parts of NanoVNA-D that have nothing to do here
static void set_trace_type(int t, int ty, int ch) { (void)ch; trace[t].type = ty; }
static void set_trace_enable(int t, bool e) { trace[t].enabled = e; }
static void plot_set_measure_mode(int m) { (void)m; }
static void request_to_redraw(int f) { redraw_request |= (uint16_t)f; }
static void si5351_set_band_mode(uint16_t t) { (void)t; }
static void lcd_set_rotation(uint8_t r) { (void)r; }
static void lcd_set_flip(bool f) { (void)f; }
static void lcd_setBrightness(int b) { (void)b; }        // backlight is simply on for now
static void ui_mode_normal(void) { ui_mode = UI_NORMAL; }

//------------------------------------------------------------------------------
// Battery, screen
//------------------------------------------------------------------------------
static int adc_vbat_read(void) {
  static uint32_t next; static int mv;
  uint32_t t = now_ms();
  if (!mv || (int32_t)(t - next) >= 0) { mv = bat_pin_mv() * 2; next = t + 2000; }   // PC0 sees half the battery
  return mv;
}

// The layout is 480 x 798 real pixels on a 480 x 800 panel: centred, the edge colours carried into the one-line margins
#define UI_Y0 ((LCD_H - DT_DH) / 2)
static uint16_t unswap(uint16_t v) { return (uint16_t)((v >> 8) | (v << 8)); }
static void lcd_bulk(int x, int y, int w, int h) {
  if (y == 0) fill(0, 0, LCD_W, UI_Y0, unswap(spi_buffer[w - 1]));      // top right: the status bar's own colour
  lcd_blit_swapped(x, UI_Y0 + y, w, h, spi_buffer);
  if (y + h >= DT_DH) fill(0, UI_Y0 + DT_DH, LCD_W, LCD_H - UI_Y0 - DT_DH, unswap(spi_buffer[w * h - 1]));
}

//------------------------------------------------------------------------------
// Keys. Left, middle and right become the jog's up, push and down.
//------------------------------------------------------------------------------
#define KEY_DEBOUNCE_MS 20
#define KEY_LONG_MS     500
static int get_buttons(void) {
  int b = buttons();
  return (b & BTN_LEFT ? BUTTON_DOWN : 0) | (b & BTN_RIGHT ? BUTTON_UP : 0) | (b & BTN_MID ? BUTTON_PUSH : 0);
}
// A fresh press of each key since the last call
static uint16_t btn_check(void) {
  uint32_t now = now_ms();
  if (now - last_button_down_ticks < KEY_DEBOUNCE_MS) return 0;
  int cur = get_buttons(), down = cur & ~last_button;
  uint16_t st = 0;
  if (cur != last_button) last_button_down_ticks = now;
  last_button = (uint16_t)cur;
  if (down & BUTTON_PUSH) st |= EVT_BUTTON_SINGLE_CLICK;
  if (down & BUTTON_UP) st |= EVT_UP;
  if (down & BUTTON_DOWN) st |= EVT_DOWN;
  return st;
}
// After a push: a click when it is let go, or "long" once it has been held half a second
static uint16_t btn_wait_release(void) {
  uint32_t t0 = now_ms();
  for (;;) {
    chThdSleepMilliseconds(5);
    if (!(get_buttons() & BUTTON_PUSH)) { last_button &= (uint16_t)~BUTTON_PUSH; last_button_down_ticks = now_ms(); return EVT_BUTTON_SINGLE_CLICK; }
    if (now_ms() - t0 >= KEY_LONG_MS) return EVT_BUTTON_DOWN_LONG;
  }
}

//------------------------------------------------------------------------------
// Touch
//------------------------------------------------------------------------------
#define TC_X0 60                            // calibration targets, real pixels
#define TC_X1 420
#define TC_Y0 150
#define TC_Y1 650
static int touch_down, touch_px, touch_py;  // last position, real pixels

static int touch_sample(void) {
  int rx, ry;
  if (!config.touch_ok || !touch_raw(&rx, &ry)) return 0;
  int a = config.touch[0] ? ry : rx, b = config.touch[0] ? rx : ry;
  touch_px = TC_X0 + (a - config.touch[1]) * (TC_X1 - TC_X0) / config.touch[2];
  touch_py = TC_Y0 + (b - config.touch[3]) * (TC_Y1 - TC_Y0) / config.touch[4];
  return 1;
}
#ifdef DT_FV3
static bool dt_console_waiting(void) { return v3_pump(); }   // a USB command: stop waiting for a touch
#else
static bool dt_console_waiting(void) { return false; }   // this port has no console
#endif
static int touch_check(void) {
  int now = touch_sample();
  if (now && !touch_down) {                 // two readings that agree, so a glitch is not a tap
    int x = touch_px, y = touch_py;
    chThdSleepMilliseconds(3);
    if (!touch_sample() || abs(touch_px - x) > 24 || abs(touch_py - y) > 24) return EVT_TOUCH_NONE;
    touch_down = 1;
    return EVT_TOUCH_PRESSED;
  }
  if (!now && touch_down) { touch_down = 0; return EVT_TOUCH_RELEASED; }
  return now ? EVT_TOUCH_DOWN : EVT_TOUCH_NONE;
}
// DipStick wants the position on the H4's landscape grid and turns it upright itself
static void touch_position(int *x, int *y) {
  int px = touch_px * 2 / DT_SCALE2, py = (touch_py - UI_Y0) * 2 / DT_SCALE2;   // layout pixels, portrait
  if (px < 0) px = 0;
  if (px > 319) px = 319;
  if (py < 0) py = 0;
  if (py > DT_H - 1) py = DT_H - 1;
  *x = py;
  *y = LCD_HEIGHT - 1 - px;
}

static void cross(int x, int y, uint16_t c) { fill(x - 24, y - 2, 49, 5, c); fill(x - 2, y - 24, 5, 49, c); }
// Three targets: top left, top right, bottom left. Any key skips (touch stays off until it is done).
static void ui_touch_cal_exec(void) {
  static const int16_t tx[3] = {TC_X0, TC_X1, TC_X0}, ty[3] = {TC_Y0, TC_Y0, TC_Y1};
  int raw[3][2];
  fill(0, 0, LCD_W, LCD_H, C_BG);
  text(LCD_W / 2, 300, &dt_font_big, C_ACCENT, C_BG, 1, "Touch calibration");
  text(LCD_W / 2, 350, &dt_font_body, C_TEXT, C_BG, 1, "Touch the centre of each yellow cross");
  text(LCD_W / 2, 380, &dt_font_body, C_TEXT, C_BG, 1, "with a fingernail or stylus.");
  text(LCD_W / 2, 430, &dt_font_body, C_MUTED, C_BG, 1, "Any key: skip (keys still work everything)");
  while (buttons()) chThdSleepMilliseconds(10);
  {
    // Opened by a tap on its Settings row: wait for that finger to lift, or the
    // first cross is taken from where the row was (a key still skips)
    int rx, ry;
    while (touch_raw(&rx, &ry) && !buttons()) chThdSleepMilliseconds(10);
    chThdSleepMilliseconds(150);
  }
  for (int s = 0; s < 3; s++) {
    cross(tx[s], ty[s], C_ACCENT);
    int held = 0, x = 0, y = 0;
    while (held < 8) {
      if (buttons()) { while (buttons()) chThdSleepMilliseconds(10); goto out; }
      int rx, ry;
      if (touch_raw(&rx, &ry)) {
        if (held && (abs(rx - x) > 120 || abs(ry - y) > 120)) held = 0;
        x = rx; y = ry; held++;
      } else held = 0;
      chThdSleepMilliseconds(8);
    }
    raw[s][0] = x; raw[s][1] = y;
    cross(tx[s], ty[s], C_GOOD);
    int rx, ry;
    while (touch_raw(&rx, &ry)) chThdSleepMilliseconds(10);
    chThdSleepMilliseconds(150);
  }
  {
    // which raw axis moved between the two top targets?
    int swap = abs(raw[1][0] - raw[0][0]) < abs(raw[1][1] - raw[0][1]);
    int ux = swap ? 1 : 0, uy = swap ? 0 : 1;
    int bx = raw[1][ux] - raw[0][ux], by = raw[2][uy] - raw[0][uy];
    if (abs(bx) > 400 && abs(by) > 400) {
      config.touch[0] = swap; config.touch[1] = raw[0][ux]; config.touch[2] = bx;
      config.touch[3] = raw[0][uy]; config.touch[4] = by;
      config.touch_ok = 1;
      config_save();
    }
  }
out:
  last_button = (uint16_t)get_buttons();
  last_button_down_ticks = now_ms();
  request_to_redraw(REDRAW_ALL);
}

static void input_poll(void) {
  int rx, ry;
  if (get_buttons() != last_button) operation_requested |= OP_LEVER;
  if (config.touch_ok && touch_raw(&rx, &ry)) operation_requested |= OP_TOUCH;
}

#ifdef DT_FV3
//------------------------------------------------------------------------------
// Transmission (S21): Advanced > Transmission S21. A screen of its own, drawn here
// like the touch calibration, so the shared screens (and the H4 / F V2 builds) are
// untouched. Port 1 drives, port 2 receives; rf_measure_s21() ranges the gain.
// A thru calibration (response only) is kept for each range, in flash.
//------------------------------------------------------------------------------
#define S21_N     101
#define S21_X0    64                        // plot, real pixels
#define S21_W     400
#define S21_Y0    150
#define S21_H     400                       // +10 dB at the top, -90 dB at the bottom: 40 px a 10 dB
#define S21_TOP   10.0f
#define S21_DBPX  (S21_H / 100.0f)
#define S21_RANGES 7
static const struct { const char *name; freq_t lo, hi; } s21_ranges[S21_RANGES] = {
  {"Antenna Check band", 0, 0},             // DipStick's own sweep range when the screen opened
  {"HF 1-30 MHz", 1000000, 30000000},
  {"VHF 30-300 MHz", 30000000, 300000000},
  {"UHF 300-1000 MHz", 300000000, 1000000000},
  {"1-3 GHz", 1000000000, 3000000000ULL},
  {"3-6.3 GHz", 3000000000ULL, FREQUENCY_MAX},
  {"Full 0.05-6.3 GHz", 50000, FREQUENCY_MAX},
};
static float s21_thru[S21_RANGES][S21_N][2] DT_HI_RAM;   // raw S21 of the thru, per range
static freq_t s21_thru_lo[S21_RANGES], s21_thru_hi[S21_RANGES];   // 0 = no thru calibration
static float s21_raw[S21_N][2] DT_HI_RAM;
static uint8_t s21_loaded, s21_save_bad;

// The thru calibrations in flash, in their own 4 KB after the settings and S11 calibrations (hw.h),
// so nothing saved before V0.3 moves. 16 bits a value, scaled per range: 0.001 dB steps at the top.
#define S21_STORE_ADDR  (FLASH2_BASE + 0xB000u)
#define S21_STORE_MAGIC 0x54313253u                 // "S21T"
#define S21_STORE_VER   2                           // V0.5: 7 ranges, 64-bit frequencies. Version 1 is read once.
typedef struct {
  uint32_t magic;
  uint16_t version, points;
  freq_t lo[S21_RANGES], hi[S21_RANGES];            // lo = 0: that range has no calibration
  float scale[S21_RANGES];
  int16_t d[S21_RANGES][S21_N][2];
  uint32_t checksum;
} s21_store_t;
_Static_assert(sizeof(s21_store_t) <= 2 * FLASH2_SECTOR, "the S21 store fits its two sectors");
_Static_assert(S21_STORE_ADDR + 2 * FLASH2_SECTOR <= FLASH2_BASE + FLASH2_SIZE, "and is inside FLASH2");
_Static_assert(SLOT_ADDR(SAVEAREA_MAX) <= S21_STORE_ADDR, "after the last S11 calibration slot");
_Static_assert(sizeof(s21_store_t) <= sizeof spi_buffer, "built in the drawing buffer");
// V0.3-V0.4 layout: 6 ranges, 32-bit frequencies. Ranges 0-3 (band, HF, VHF, UHF) are the same now;
// the old 1-4.2 GHz and full-range thru calibrations do not match a range any more and are dropped.
#define S21_V1_RANGES 6
static int s21_v1_dropped;                          // V0.5 start: thru cals of the two old ranges that changed
typedef struct {
  uint32_t magic;
  uint16_t version, points;
  uint32_t lo[S21_V1_RANGES], hi[S21_V1_RANGES];
  float scale[S21_V1_RANGES];
  int16_t d[S21_V1_RANGES][S21_N][2];
  uint32_t checksum;
} s21_store_v1_t;
static int s21_store_load_v1(void) {
  const s21_store_v1_t *st = (const s21_store_v1_t *)S21_STORE_ADDR;
  if (st->magic != S21_STORE_MAGIC || st->version != 1 || st->points != S21_N ||
      st->checksum != checksum(st, offsetof(s21_store_v1_t, checksum))) return 0;
  s21_v1_dropped = (st->lo[4] != 0) + (st->lo[5] != 0);
  for (int r = 0; r < 4; r++) {
    s21_thru_lo[r] = st->lo[r]; s21_thru_hi[r] = st->hi[r];
    for (int i = 0; i < S21_N; i++)
      for (int k = 0; k < 2; k++) s21_thru[r][i][k] = st->d[r][i][k] * st->scale[r];
  }
  return 1;
}
static int s21_store_save(void);
static void s21_store_load(void) {
  const s21_store_t *st = (const s21_store_t *)S21_STORE_ADDR;
  if (s21_store_load_v1()) { if (!s21_store_save()) s21_save_bad = 1; return; }   // rewritten once in the new layout
  if (st->magic != S21_STORE_MAGIC || st->version != S21_STORE_VER || st->points != S21_N ||
      st->checksum != checksum(st, offsetof(s21_store_t, checksum))) return;
  for (int r = 0; r < S21_RANGES; r++) {
    s21_thru_lo[r] = st->lo[r]; s21_thru_hi[r] = st->hi[r];
    for (int i = 0; i < S21_N; i++)
      for (int k = 0; k < 2; k++) s21_thru[r][i][k] = st->d[r][i][k] * st->scale[r];
  }
}
#ifdef DT_FV3
// V0.5 start: convert the thru store now rather than when the S21 screen first opens, so the start
// screen can say what has to be calibrated again. Saved antenna results of V0.4 or older cannot be
// read any more (their layout changed): count them, then clear the page so the notice shows once.
static int results_dropped;
static void v3_upgrade_store(void) {
  s21_store_load(); s21_loaded = 1;
  if (*(const uint16_t *)RESULTS_ADDR == 0xD75Au) { // at least one V0.4 record (V0.5 writes 0xD75B)
    results_dropped = 1;
    flash2_erase(RESULTS_ADDR, FLASH2_SECTOR);
  }
}
#endif
static int s21_store_save(void) {
  s21_store_t *sp = (s21_store_t *)(void *)spi_buffer;   // the drawing buffer is free while this runs
#define st (*sp)
  memset(&st, 0, sizeof st);
  st.magic = S21_STORE_MAGIC; st.version = S21_STORE_VER; st.points = S21_N;
  for (int r = 0; r < S21_RANGES; r++) {
    float mx = 0;
    for (int i = 0; i < S21_N; i++)
      for (int k = 0; k < 2; k++) { float a = fabsf(s21_thru[r][i][k]); if (a > mx) mx = a; }
    st.lo[r] = mx > 0 ? s21_thru_lo[r] : 0; st.hi[r] = s21_thru_hi[r];
    st.scale[r] = mx > 0 ? mx / 32767.0f : 1.0f;
    for (int i = 0; i < S21_N; i++)
      for (int k = 0; k < 2; k++) {
        float q = s21_thru[r][i][k] / st.scale[r];
        st.d[r][i][k] = (int16_t)(q >= 0 ? q + 0.5f : q - 0.5f);
      }
  }
  st.checksum = checksum(&st, offsetof(s21_store_t, checksum));
  return flash2_erase(S21_STORE_ADDR, 2 * FLASH2_SECTOR) && flash2_write(S21_STORE_ADDR, &st, sizeof st);
#undef st
}

static char *s21_freq(char *b, freq_t f) {   // "500 kHz", "14.2 MHz", "2400 MHz"
  if (f < 1000000) { b = fmt_int(b, (int32_t)(f / 1000)); memcpy(b, " kHz", 5); return b + 4; }
  b = fmt_fix(b, (int32_t)(f / 1000), 3);
  while (b[-1] == '0') b--;
  if (b[-1] == '.') b--;
  memcpy(b, " MHz", 5);
  return b + 4;
}
static char *s21_db(char *b, float db) {
  b = fmt_fix(b, (int32_t)(db >= 0 ? db * 10 + 0.5f : db * 10 - 0.5f), 1);
  memcpy(b, " dB", 4);
  return b + 3;
}
// |S21| in dB at point i, and the phase in degrees: against the thru if there is one
static float s21_point(int r, int i, float *deg) {
  float re = s21_raw[i][0], im = s21_raw[i][1];
  if (s21_thru_lo[r]) {
    float tr = s21_thru[r][i][0], ti = s21_thru[r][i][1], d = tr * tr + ti * ti;
    if (d > 0) { float a = (re * tr + im * ti) / d; im = (im * tr - re * ti) / d; re = a; }
  }
  if (deg) *deg = atan2f(im, re) * (180.0f / VNA_PI);
  float m = re * re + im * im;
  return m > 1e-20f ? 10.0f * log10f(m) : -200.0f;
}
static void s21_button(int i, const char *s, bool hot) {
  int x = 8 + i * 158;
  fill(x, 720, 148, 64, hot ? C_ACCENT : C_KEY);
  text(x + 74, 742, &dt_font_bodyb, hot ? C_BG : C_TEXT, hot ? C_ACCENT : C_KEY, 1, s);
}
static void s21_frame(int r, freq_t lo, freq_t hi, int armed) {
  char b[48], *p;
  fill(0, 0, LCD_W, LCD_H, C_BG);
  text(LCD_W / 2, 18, &dt_font_title, C_ACCENT, C_BG, 1, "TRANSMISSION  S21");
  text(LCD_W / 2, 64, &dt_font_big, C_TEXT, C_BG, 1, s21_ranges[r].name);
  p = s21_freq(b, lo); memcpy(p, " to ", 4); s21_freq(p + 4, hi);
  text(LCD_W / 2, 96, &dt_font_body, C_MUTED, C_BG, 1, b);
  if (armed) text(LCD_W / 2, 122, &dt_font_body, C_ACCENT, C_BG, 1, "Connect a thru cable port 1 to port 2, then THRU CAL");
  else if (s21_thru_lo[r]) text(LCD_W / 2, 122, &dt_font_body, C_GOOD, C_BG, 1, s21_save_bad ? "Thru calibrated (could not be saved)" : "Thru calibrated");
  else text(LCD_W / 2, 122, &dt_font_body, C_BAD, C_BG, 1, "Not calibrated: raw reading, about +6 dB high");
  s21_button(0, "< RANGE", false);
  s21_button(1, armed ? "MEASURE THRU" : "THRU CAL", armed);
  s21_button(2, "RANGE >", false);
  text(LCD_W / 2, 698, &dt_font_small, C_MUTED, C_BG, 1, "Hold the middle key: back.  Tap the plot: marker");
}
static void s21_plot(int r, int n, int mk, freq_t lo, freq_t hi, int over) {
  char b[64], *p;
  fill(0, S21_Y0 - 8, LCD_W, S21_H + 152, C_BG);         // down to y 694, above the key hint
  for (int k = 0; k <= 10; k++) {
    int y = S21_Y0 + k * S21_H / 10;
    fill(S21_X0, y, S21_W, 1, k == 1 ? C_MUTED : C_KEY);
    p = fmt_int(b, (int32_t)S21_TOP - 10 * k);
    text(S21_X0 - 6, y - 7, &dt_font_small, C_MUTED, C_BG, 2, b);
  }
  for (int k = 0; k <= 4; k++) fill(S21_X0 + k * S21_W / 4, S21_Y0, 1, S21_H, C_KEY);
  s21_freq(b, lo); text(S21_X0, S21_Y0 + S21_H + 6, &dt_font_small, C_MUTED, C_BG, 0, b);
  s21_freq(b, hi); text(S21_X0 + S21_W, S21_Y0 + S21_H + 6, &dt_font_small, C_MUTED, C_BG, 2, b);
  int ylast = 0, xlast = 0, imax = 0, imin = 0;
  float vmax = -1e9f, vmin = 1e9f;
  for (int i = 0; i < n; i++) {
    float db = s21_point(r, i, NULL);
    if (db > vmax) { vmax = db; imax = i; }
    if (db < vmin) { vmin = db; imin = i; }
    float yf = S21_Y0 + (S21_TOP - db) * S21_DBPX;
    int y = yf < S21_Y0 ? S21_Y0 : yf > S21_Y0 + S21_H - 2 ? S21_Y0 + S21_H - 2 : (int)yf;
    int x = S21_X0 + i * (S21_W - 2) / (S21_N - 1);
    if (i == 0) { ylast = y; xlast = x; }
    int y0 = y < ylast ? y : ylast, h = (y > ylast ? y - ylast : ylast - y) + 2;
    fill(xlast, ylast, x - xlast + 2, 2, C_GOOD);       // a step: along at the last level, then up or down
    fill(x, y0, 2, h, C_GOOD);
    ylast = y; xlast = x;
  }
  if (n < 1) return;
  if (mk >= n) mk = n - 1;
  fill(S21_X0 + mk * (S21_W - 2) / (S21_N - 1), S21_Y0, 1, S21_H, C_ACCENT);
  freq_t step = (hi - lo) / (S21_N - 1);
  float deg, db = s21_point(r, mk, &deg);
  p = s21_freq(b, lo + step * (uint32_t)mk); memcpy(p, ":  ", 3); p = s21_db(p + 3, db);
  memcpy(p, "  ", 2); p = fmt_int(p + 2, (int32_t)(deg >= 0 ? deg + 0.5f : deg - 0.5f)); memcpy(p, " deg", 5);
  text(LCD_W / 2, S21_Y0 + S21_H + 34, &dt_font_big, C_ACCENT, C_BG, 1, b);
  p = b; memcpy(p, "Max ", 4); p = s21_db(p + 4, vmax); memcpy(p, " at ", 4); s21_freq(p + 4, lo + step * (uint32_t)imax);
  text(LCD_W / 2, S21_Y0 + S21_H + 72, &dt_font_body, C_TEXT, C_BG, 1, b);
  p = b; memcpy(p, "Min ", 4); p = s21_db(p + 4, vmin); memcpy(p, " at ", 4); s21_freq(p + 4, lo + step * (uint32_t)imin);
  text(LCD_W / 2, S21_Y0 + S21_H + 96, &dt_font_body, C_TEXT, C_BG, 1, b);
  if (over) text(LCD_W / 2, S21_Y0 + S21_H + 122, &dt_font_body, C_BAD, C_BG, 1, "Port 2 overload: too much signal at some points");
}
// One sweep of range r into s21_raw. Returns the number of points done (less if a key or tap cut it short);
// *over is set if port 2 clipped at the lowest gain
static int s21_sweep(freq_t lo, freq_t hi, uint32_t nsamp, bool interruptible, int *over) {
  int rx, ry;
  *over = 0;
  for (int i = 0; i < S21_N; i++) {
    cf_t g;
    rf_set_freq(lo + (freq_t)((uint64_t)(hi - lo) * (uint32_t)i / (S21_N - 1)));
    if (rf_measure_s21(&g, nsamp) == 2) *over = 1;
    s21_raw[i][0] = g.re; s21_raw[i][1] = g.im;
    if (interruptible && (buttons() || (config.touch_ok && touch_raw(&rx, &ry)))) return i + 1;
  }
  return S21_N;
}
static void dt_port_s21(void) {
  int r = 0, armed = 0, mk = S21_N / 2, n = 0, over = 0;
  freq_t band_lo = frequency0, band_hi = frequency1 > frequency0 ? frequency1 : frequency0 + 1000000;
  bool redraw_frame = true;
  if (!s21_loaded) { s21_store_load(); s21_loaded = 1; }
  while (buttons()) chThdSleepMilliseconds(10);
  for (;;) {
    freq_t lo = r ? s21_ranges[r].lo : band_lo, hi = r ? s21_ranges[r].hi : band_hi;
    if (s21_thru_lo[r] && (s21_thru_lo[r] != lo || s21_thru_hi[r] != hi)) s21_thru_lo[r] = 0;   // the band moved
    if (redraw_frame) { s21_frame(r, lo, hi, armed); redraw_frame = false; n = 0; }
    int done = s21_sweep(lo, hi, 1500, true, &over);
    if (done == S21_N) { n = done; s21_plot(r, n, mk, lo, hi, over); }
    int b = buttons(), act = 0;                 // 1 range down, 2 thru, 3 range up, 4 back
    if (b & BTN_MID) {
      uint32_t t0 = now_ms();
      while (buttons() & BTN_MID) { if (now_ms() - t0 >= KEY_LONG_MS) { act = 4; break; } chThdSleepMilliseconds(5); }
      if (!act) act = 2;
    } else if (b & BTN_LEFT) act = 1;
    else if (b & BTN_RIGHT) act = 3;
    else if (touch_sample()) {
      int x = touch_px, y = touch_py;
      if (y >= 712) act = x < 162 ? 1 : x < 320 ? 2 : 3;
      else if (y >= S21_Y0 && y < S21_Y0 + S21_H && x >= S21_X0 - 10 && x < S21_X0 + S21_W + 10 && n) {
        int m = (x - S21_X0) * (S21_N - 1) / (S21_W - 2);
        mk = m < 0 ? 0 : m >= S21_N ? S21_N - 1 : m;
        s21_plot(r, n, mk, lo, hi, over);
      }
      int rx, ry;
      while (touch_raw(&rx, &ry)) chThdSleepMilliseconds(10);
    }
    while (buttons()) chThdSleepMilliseconds(10);
    if (act == 4) break;
    if (act == 1 || act == 3) { r = (r + (act == 3 ? 1 : S21_RANGES - 1)) % S21_RANGES; armed = 0; redraw_frame = true; }
    if (act == 2) {
      if (!armed) armed = 1;
      else {
        s21_button(1, "MEASURING...", true);
        s21_sweep(lo, hi, NSAMP_CAL, false, &over);
        int good = !over;
        for (int i = 0; i < S21_N && good; i++) if (s21_raw[i][0] == 0 && s21_raw[i][1] == 0) good = 0;
        if (good) {
          memcpy(s21_thru[r], s21_raw, sizeof s21_raw); s21_thru_lo[r] = lo; s21_thru_hi[r] = hi;
          s21_save_bad = !s21_store_save();
        }
        armed = 0;
      }
      redraw_frame = true;
    }
  }
  last_button = (uint16_t)get_buttons();
  last_button_down_ticks = now_ms();
  request_to_redraw(REDRAW_ALL);
}
#endif

//------------------------------------------------------------------------------
// The DipStick modules themselves
//------------------------------------------------------------------------------
bool dt_ui_active(void);
bool dt_ui_draw(uint16_t redraw);
void dt_ui_start(void);
void dt_ui_enter(void);
#include "../vna_modules/dt_analyzer.c"
#include "../vna_modules/dt_ui.c"
#include "callsign.c"

#ifdef DT_FV3
//------------------------------------------------------------------------------
// USB shell glue (V0.6): output, measurement, what "info" and "version" say
//------------------------------------------------------------------------------
static void v3_out(const char *s, int n) { usb_cdc_write(s, n); usb_cdc_flush(); }
static void v3_measure(uint64_t f, int what, float s11[2], float s21[2]) {
  cf_t g;
  rf_set_freq(f);
  if (what & 2) { rf_measure_s11(&g, sweep_nsamp); s11[0] = g.re; s11[1] = g.im; }
  if (what & 4) { rf_measure_s21(&g, 1500); s21[0] = g.re; s21[1] = g.im; }   // as the S21 screen
}
static const char *const v3_info[] = {
  "Board: NanoVNA-F_V3",
  "Firmware: DipStick V3 " DT_FV2_VERSION
#ifdef DT_BUILD_ID
  " (" DT_BUILD_ID ", " DT_BUILD_DATE ")"
#endif
  ,
  "Range: 50 kHz - 6.3 GHz, 1-801 points",
  "Data: raw S11 and S21, not calibrated; calibrate in the PC program",
  NULL
};
static const sh_io_t v3_sh_io = {v3_out, v3_measure, v3_info, "0.7.1-DipStick-V3-" DT_FV2_VERSION};
#endif

static void drive_sector(uint32_t sector, uint8_t *buf) { spi_flash_read(sector * 512u, buf, 512); }

//------------------------------------------------------------------------------
#define SCB_VTOR     REG(0xE000ED08)
#define SYST_CSR     REG(0xE000E010)
#define NVIC_ICER(n) REG(0xE000E180 + 4 * (n))
#define NVIC_ICPR(n) REG(0xE000E280 + 4 * (n))

static void stop(const char *a, const char *b) {
  fill(0, 0, LCD_W, LCD_H, C_BG);
  text(LCD_W / 2, 320, &dt_font_big, C_BAD, C_BG, 1, a);
  text(LCD_W / 2, 370, &dt_font_body, C_TEXT, C_BG, 1, b);
  text(LCD_W / 2, 440, &dt_font_body, C_MUTED, C_BG, 1, "To go back to stock: power on holding the middle button");
  text(LCD_W / 2, 466, &dt_font_body, C_MUTED, C_BG, 1, "and copy the stock update.bin to the drive.");
  for (;;) delay_ms(100);
}

#ifdef DT_FV2_REVC
// The processor hit a fault (startup.c comes here on a fresh stack): show where, to be photographed
__attribute__((noreturn)) void fault_show(const uint32_t *frame) {
  char b[32] = "at ", *p = b + 3;
  if ((uint32_t)frame >= 0x20000000u && (uint32_t)frame <= 0x2000FFE0u) p = fmt_hex(p, frame[6], 8);
  memcpy(p, "  cause ", 8);
  fmt_hex(p + 8, REG(0xE000ED28), 8);
  stop("DipStick crashed", b);
  for (;;) {}
}
#endif

#ifdef DT_FV3
/* How much RAM the processor gives us. The AT32F403A has 224 KB but starts with 96 KB unless the
   option byte EOPB0 (user system data, 0x1FFFF810: low byte the value, high byte its complement)
   is 0xFE. Stock App v0.6.0 uses RAM past 96 KB, so the unit is expected to say 224 KB. For a report:
   the byte, whether the upper RAM really reads back, and where startup.c put the stack. */
#define V3_EOPB0 (*(volatile const uint16_t *)0x1FFFF810u)
static int v3_ram_kb(void) {
  uint16_t e = V3_EOPB0;
  if ((e & 0xFF) != 0xFE || ((e >> 8) ^ 0xFF) != 0xFE) return 96;
  static const uint32_t at[3] = {0x20018000u, 0x20024000u, 0x20030000u};   // below the stack (startup.c)
  for (int k = 0; k < 3; k++) {
    volatile uint32_t *p = (volatile uint32_t *)at[k];
    uint32_t keep = *p;
    *p = 0xA5C3F00Fu ^ at[k]; if (*p != (0xA5C3F00Fu ^ at[k])) return -1;
    *p = ~(0xA5C3F00Fu ^ at[k]); if (*p != ~(0xA5C3F00Fu ^ at[k])) return -1;
    *p = keep;
  }
  return 224;
}
static void v3_ram_report(char *b) {
  int kb = v3_ram_kb();
  char *p = b;
  memcpy(p, "Flash ", 6); p = fmt_int(p + 6, V3_FLASH_KB); memcpy(p, " KB, ", 5); p += 5;
  memcpy(p, "RAM ", 4); p += 4;
  if (kb < 0) { memcpy(p, "224 KB set but failed the test", 31); p += 30; }
  else { p = fmt_int(p, kb); memcpy(p, " KB", 3); p += 3; }
  memcpy(p, " (EOPB0 ", 8); p = fmt_hex(p + 8, V3_EOPB0, 4); memcpy(p, ")", 2); p++;
  uint32_t sp; __asm volatile ("mrs %0, msp" : "=r"(sp));
  memcpy(p, sp > 0x20018000u ? ", stack high" : ", stack low", 13);
}
#endif

#if defined(DT_FV3) && defined(S21_PROBE)
/* Test build: a live meter of the three receiver readings and |S21|, before the normal screens.
   Left / right: next frequency. Middle: carry on to DipStick (which then shows S21 as if it were S11). */
static void s21_probe_meter(void) {
  static const uint32_t fq[3] = {10000000u, 145000000u, 1000000000u};
  static const char *const fn[3] = {"10 MHz", "145 MHz", "1 GHz"};
  int fi = 0;
  fill(0, 400, LCD_W, 360, C_BG);
  text(LCD_W / 2, 410, &dt_font_body, C_ACCENT, C_BG, 1, "S21 PROBE: port 2 test");
  text(LCD_W / 2, 700, &dt_font_body, C_MUTED, C_BG, 1, "Left/right: frequency.  Middle: continue");
  while (buttons()) delay_ms(10);
  for (;;) {
    int b = buttons();
    if (b & BTN_MID) break;
    if (b & (BTN_LEFT | BTN_RIGHT)) { fi = (fi + 1) % 3; while (buttons()) delay_ms(10); }
    int lv[3]; float s21;
    rf_set_freq(fq[fi]);
    int clip = rf_probe_levels(lv, &s21, 1500);
    char l1[48], l2[48], l3[48], *p;
    p = l1; memcpy(p, "Freq ", 5); p += 5; strcpy(p, fn[fi]);
    p = l2; memcpy(p, "ref ", 4); p = fmt_int(p + 4, lv[0]); memcpy(p, "  p1 ", 5);
    p = fmt_int(p + 5, lv[1]); memcpy(p, "  p2 ", 5); p = fmt_int(p + 5, lv[2]); strcpy(p, " dBFS");
    p = l3; memcpy(p, "|S21| ", 6); p = fmt_int(p + 6, (int32_t)(s21 >= 0 ? s21 + 0.5f : s21 - 0.5f));
    strcpy(p, clip ? " dB (port 2 clipped)" : " dB");
    fill(0, 450, LCD_W, 220, C_BG);
    text(LCD_W / 2, 460, &dt_font_body, C_TEXT, C_BG, 1, l1);
    text(LCD_W / 2, 510, &dt_font_body, C_TEXT, C_BG, 1, l2);
    text(LCD_W / 2, 580, &dt_font_big, clip ? C_BAD : C_GOOD, C_BG, 1, l3);
    delay_ms(250);
  }
  while (buttons()) delay_ms(10);
}
#endif

int main(void) {
  __asm volatile ("cpsid i");
  for (int n = 0; n < 3; n++) { NVIC_ICER(n) = 0xFFFFFFFF; NVIC_ICPR(n) = 0xFFFFFFFF; }
  SYST_CSR = 0;
  SCB_VTOR = 0x08010000;
  int xtal = hw_clock_init();
  hw_gpio_init();
  lcd_init();
  dt_fv2_set_lcd(lcd_id);
  time_init();
  bat_init();
  touch_init();
  fill(0, 0, LCD_W, LCD_H, C_BG);
  if (!xtal) stop("Clock crystal not running", "DipStick cannot measure without it.");
  text(LCD_W / 2, 380, &dt_font_big, C_ACCENT, C_BG, 1, "DipStick");
#ifdef DT_FV3                               // big buffers live above 96 KB, settings at the top of 512 KB
  if (!V3_RAM_224) stop("This build needs 224 KB of RAM", "Option byte EOPB0 is not 0xFE (stock firmware sets it).");
  if (V3_FLASH_KB < 512) stop("This build needs 512 KB of flash", "The flash size register reads less.");
  v3_store_move();
  props_upgrade();                          // V0.5: calibrations saved by V0.2-V0.4 into the 64-bit layout
  v3_upgrade_store();                       // and the S21 thru store; old saved results are dropped
#endif
  int rf = rf_init();
  if (!(rf & RF_ADC_RUNNING)) stop("Receiver sampling did not start", "Please report this.");
#ifdef DT_FV3
  v3_shell_init(&v3_sh_io);
  usb_cdc_init();                           // from here the USB interrupt is on (the only one)
#endif
#ifdef DT_FV3                               // say what was found, for reports
  text(LCD_W / 2, 440, &dt_font_body, C_MUTED, C_BG, 1, "Experimental build for the NanoVNA-F V3");
  text(LCD_W / 2, 466, &dt_font_body, C_TEXT, C_BG, 1, rf_v3_lmx() ? "Synthesizers: LMX type" : "Synthesizers: MAX type");
#ifdef DT_BUILD_ID                          // which build this is: version, commit, build date
  text(LCD_W / 2, 412, &dt_font_body, C_ACCENT, C_BG, 1, "V3 " DT_FV2_VERSION " \x80 " DT_BUILD_ID " \x80 " DT_BUILD_DATE);
#endif
  if (!(rf & RF_SI5351_FOUND)) text(LCD_W / 2, 492, &dt_font_body, C_BAD, C_BG, 1, "Signal source does not answer");
  { char b[64]; v3_ram_report(b); text(LCD_W / 2, 518, &dt_font_body, C_MUTED, C_BG, 1, b); }
  {                                         // what happened to the settings area (v3_store.h)
    static const char *const msg[] = {"Settings: in place", "Settings: none saved yet", "Settings: moved to their new place",
                                      "Settings: move FAILED, starting fresh", "Settings: old place already overwritten"};
    if (v3_store_result >= 0 && v3_store_result <= 4)
      text(LCD_W / 2, 544, &dt_font_body, v3_store_result >= 3 ? C_BAD : C_MUTED, C_BG, 1, msg[v3_store_result]);
  }
  int notes = 0;                            // what the V0.5 layout change did to saved data (once)
  if (props_upgraded) {
    char b[64]; char *p = fmt_int(b, props_upgraded); strcpy(p, " S11 calibration(s) kept (converted)");
    text(LCD_W / 2, 570 + 26 * notes++, &dt_font_body, C_MUTED, C_BG, 1, b);
  }
  if (props_failed) {
    char b[64]; char *p = fmt_int(b, props_failed); strcpy(p, " S11 calibration(s) lost: RECALIBRATE");
    text(LCD_W / 2, 570 + 26 * notes++, &dt_font_body, C_BAD, C_BG, 1, b);
  }
  if (s21_v1_dropped > 0)
    text(LCD_W / 2, 570 + 26 * notes++, &dt_font_body, C_BAD, C_BG, 1, "S21 thru cal above 1 GHz: do THRU CAL again");
  if (s21_save_bad)
    text(LCD_W / 2, 570 + 26 * notes++, &dt_font_body, C_BAD, C_BG, 1, "S21 thru cals not saved: do THRU CAL again");
  if (results_dropped)
    text(LCD_W / 2, 570 + 26 * notes++, &dt_font_body, C_MUTED, C_BG, 1, "Saved antenna results from V0.4 cleared");
  delay_ms(notes ? 8000 : 3000);            // long enough to read the notices
#ifdef S21_PROBE
  s21_probe_meter();
#endif
#endif
#ifdef DT_F1                                // never run on a real unit: say so, for reports
  text(LCD_W / 2, 440, &dt_font_body, C_MUTED, C_BG, 1, "Experimental build for the original NanoVNA-F");
  { // signal levels at 10 MHz, for reports: both should be well above the noise with nothing connected
    rf_meas_t m; char b[48], *p = b;
    rf_set_freq(10000000u);
    rf_measure(&m, 480);
    memcpy(p, "Signal check: ref ", 18); p += 18;
    p = fmt_int(p, (int32_t)rf_level_db(&m.ref, 480));
    memcpy(p, " dB, port ", 10); p += 10;
    p = fmt_int(p, (int32_t)rf_level_db(&m.dut, 480));
    memcpy(p, " dB", 4);
    text(LCD_W / 2, 466, &dt_font_body, m.ok ? C_TEXT : C_BAD, C_BG, 1, m.ok ? b : "Signal check: no samples");
  }
  delay_ms(4000);
#endif
#ifdef DT_FV2_REVC
  if (!(rf & RF_SI5351_FOUND)) {            // carry on: the screens can still be tried
    text(LCD_W / 2, 440, &dt_font_body, C_BAD, C_BG, 1, "Signal source does not answer");
    delay_ms(3000);
  }
#endif

  config_load();
  if (load_properties(0)) {                 // like NanoVNA-D: start on the first saved calibration, if there is one
    set_sweep_points(101);
    frequency0 = 13825000; frequency1 = 14525000;
  }
  if (!config.touch_ok) ui_touch_cal_exec();

#if !defined(DT_FV3) && !defined(DT_F1)     // how the V3's and the original F's drive chips are wired has not been checked
  callsign_read(drive_sector, (uint8_t *)spi_buffer);
#endif
  dt_ui_start();
  redraw_request = REDRAW_ALL;
  for (;;) {
    bool completed = sweep(true);
    if (completed) dt_sweep_fresh = true;  // before dt_ui_input(), which may change what is swept
#ifdef DT_FV3
    if (v3_pump()) v3_shell_run();          // a USB command, between DipStick's own sweeps
#endif
    input_poll();
    dt_ui_input();
    operation_requested = OP_NONE;
    if (completed) redraw_request |= REDRAW_PLOT;
    redraw_request |= REDRAW_BATTERY;
    if (dt_ui_draw(redraw_request)) redraw_request = 0;
  }
}
