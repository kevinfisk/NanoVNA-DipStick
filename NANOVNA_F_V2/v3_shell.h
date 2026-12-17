/* v3_shell.h - the NanoVNA text shell over USB, for the NanoVNA-F V3 build (V0.6).
 *
 * Speaks the command set PC programs use with every NanoVNA (edy555's shell, as extended by DiSlord):
 * enough for NanoVNA-Saver to pick its NanoVNA-F_V3 driver (6.3 GHz, 11-801 points) and to sweep with
 * the one-command "scan mask" method. Included by dipstick.c (and by tools/test_v3_shell.c on a PC),
 * so it is all static; the caller supplies output, measurement and where the buffers live.
 *
 *   help                     command list
 *   info                     board and firmware lines; "NanoVNA-F_V3" selects Saver's F_V3 driver
 *   version                  0.7.1 or later tells Saver to use "scan ... mask"
 *   sweep [start [stop [n]]] set the PC's sweep (no arguments: print it)
 *   scan start stop [n [mask]]  measure n points, print per point: mask 1 frequency, 2 S11 re im, 4 S21 re im
 *   frequencies              the last scan's frequencies
 *   data [0|1]               the last scan's S11 (0) or S21 (1)
 *   pause, resume            accepted (DipStick's own sweep pauses by itself while a command runs)
 *
 * Values are raw: test port / reference and port 2 / reference, as measured, with no calibration of the
 * unit's applied. Calibrate in the PC program (Saver does its own SOLT).
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#ifndef V3_SHELL_RAM
#define V3_SHELL_RAM
#endif
#define SH_POINTS_MAX 801
#define SH_FMIN       50000ULL
#define SH_FMAX       6300000000ULL
#define SH_LINE_MAX   80

typedef struct {
  void (*out)(const char *s, int n);                     /* text to the host */
  void (*measure)(uint64_t f, int what, float s11[2], float s21[2]);   /* what: 2 = S11, 4 = S21 */
  const char *const *info;                               /* lines for "info", NULL-terminated */
  const char *version;                                   /* first line of "version" */
} sh_io_t;

static const sh_io_t *sh_io;
static char sh_line[SH_LINE_MAX + 1];
static int sh_len;
static bool sh_ready;
static uint64_t sh_start = 50000000ULL, sh_stop = 900000000ULL;   /* the PC's sweep */
static int sh_points = 101;
static int sh_have;                         /* bits 2/4: the last scan measured S11 / S21 */
static int sh_n;                            /* points in the last scan */
static uint64_t sh_f[SH_POINTS_MAX] V3_SHELL_RAM;
static float sh_s11[SH_POINTS_MAX][2] V3_SHELL_RAM, sh_s21[SH_POINTS_MAX][2] V3_SHELL_RAM;

static void sh_puts(const char *s) { sh_io->out(s, (int)strlen(s)); }
static char *sh_u64(char *p, uint64_t v) {
  char t[21]; int n = 0;
  do { t[n++] = (char)('0' + v % 10); v /= 10; } while (v);
  while (n) *p++ = t[--n];
  *p = 0;
  return p;
}
/* like printf("%.9f"): what edy555's firmware sends, and what any float parser reads */
static char *sh_f9(char *p, float v) {
  if (v != v) { memcpy(p, "nan", 4); return p + 3; }
  if (v < 0) { *p++ = '-'; v = -v; }
  if (v > 4.0e9f) v = 4.0e9f;
  uint32_t ip = (uint32_t)v;
  uint32_t fr = (uint32_t)(((double)v - ip) * 1e9 + 0.5);
  if (fr >= 1000000000u) { fr -= 1000000000u; ip++; }
  p = sh_u64(p, ip);
  *p++ = '.';
  for (uint32_t d = 100000000u; d; d /= 10) *p++ = (char)('0' + fr / d % 10);
  *p = 0;
  return p;
}
/* decimal, 0x hex or 0b binary; k/M/G suffixes as edy555's my_atoui; false if not a number */
static bool sh_num(const char *s, uint64_t *v) {
  uint64_t x = 0; int base = 10;
  if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) { base = 16; s += 2; }
  else if (s[0] == '0' && (s[1] == 'b' || s[1] == 'B')) { base = 2; s += 2; }
  if (!*s) return false;
  for (; *s; s++) {
    int d;
    if (*s >= '0' && *s <= '9') d = *s - '0';
    else if (base == 16 && *s >= 'a' && *s <= 'f') d = *s - 'a' + 10;
    else if (base == 16 && *s >= 'A' && *s <= 'F') d = *s - 'A' + 10;
    else if (base == 10 && (*s == 'k' || *s == 'M' || *s == 'G') && !s[1]) {
      x *= *s == 'k' ? 1000ULL : *s == 'M' ? 1000000ULL : 1000000000ULL; break;
    } else return false;
    if (d >= base) return false;
    x = x * (uint64_t)base + (uint64_t)d;
  }
  *v = x;
  return true;
}

static void sh_print_freq(uint64_t f) { char b[24]; char *p = sh_u64(b, f); memcpy(p, "\r\n", 3); sh_puts(b); }
static void sh_print_pair(const float v[2]) {
  char b[48]; char *p = sh_f9(b, v[0]); *p++ = ' '; p = sh_f9(p, v[1]); memcpy(p, "\r\n", 3); sh_puts(b);
}
static uint64_t sh_freq_at(int i, int n) {   /* span x i stays below 2^43: exact */
  return n > 1 ? sh_start + (sh_stop - sh_start) * (uint64_t)i / (uint64_t)(n - 1) : sh_start;
}
/* measure the PC's sweep; print per point as mask says */
static void sh_scan(int mask) {
  int what = mask & 6;
  if (!what) what = 6;                      /* nothing printed: keep both for "data" */
  for (int i = 0; i < sh_points; i++) {
    uint64_t f = sh_freq_at(i, sh_points);
    sh_f[i] = f;
    sh_io->measure(f, what, sh_s11[i], sh_s21[i]);
    if (mask & 7) {
      char b[96], *p = b;
      if (mask & 1) { p = sh_u64(p, f); *p++ = ' '; }
      if (mask & 2) { p = sh_f9(p, sh_s11[i][0]); *p++ = ' '; p = sh_f9(p, sh_s11[i][1]); *p++ = ' '; }
      if (mask & 4) { p = sh_f9(p, sh_s21[i][0]); *p++ = ' '; p = sh_f9(p, sh_s21[i][1]); *p++ = ' '; }
      p[-1] = '\r'; *p++ = '\n'; *p = 0;
      sh_puts(b);
    }
  }
  sh_n = sh_points; sh_have = what;
}
static bool sh_set_sweep(int argc, char **argv) {   /* start [stop [points]], checked; false: unchanged */
  uint64_t a = sh_start, b = sh_stop, n = (uint64_t)sh_points;
  if (argc >= 1 && !sh_num(argv[0], &a)) return false;
  if (argc >= 2 && !sh_num(argv[1], &b)) return false;
  if (argc >= 3 && !sh_num(argv[2], &n)) return false;
  if (a < SH_FMIN || b > SH_FMAX || a > b || n < 1 || n > SH_POINTS_MAX) return false;
  sh_start = a; sh_stop = b; sh_points = (int)n;
  return true;
}

static void sh_exec(int argc, char **argv) {
  const char *c = argv[0];
  if (!strcmp(c, "help")) {
    sh_puts("Commands: help info version sweep scan frequencies data pause resume\r\n");
  } else if (!strcmp(c, "info")) {
    for (const char *const *l = sh_io->info; *l; l++) { sh_puts(*l); sh_puts("\r\n"); }
  } else if (!strcmp(c, "version")) {
    sh_puts(sh_io->version); sh_puts("\r\n");
  } else if (!strcmp(c, "sweep")) {
    if (argc == 1) {
      char b[64], *p = sh_u64(b, sh_start); *p++ = ' '; p = sh_u64(p, sh_stop); *p++ = ' '; p = sh_u64(p, (uint64_t)sh_points);
      memcpy(p, "\r\n", 3); sh_puts(b);
    } else if (!sh_set_sweep(argc - 1, argv + 1))
      sh_puts("usage: sweep {start(Hz)} [stop(Hz)] [points]\r\n");
  } else if (!strcmp(c, "scan")) {
    uint64_t mask = 0;
    if (argc < 3 || (argc >= 5 && !sh_num(argv[4], &mask)) || !sh_set_sweep(argc >= 4 ? 3 : 2, argv + 1))
      sh_puts("usage: scan {start(Hz)} {stop(Hz)} [points] [outmask]\r\n");
    else sh_scan((int)mask);
  } else if (!strcmp(c, "frequencies")) {
    if (sh_n) for (int i = 0; i < sh_n; i++) sh_print_freq(sh_f[i]);
    else for (int i = 0; i < sh_points; i++) sh_print_freq(sh_freq_at(i, sh_points));
  } else if (!strcmp(c, "data")) {
    uint64_t ch = 0;
    if (argc >= 2 && (!sh_num(argv[1], &ch) || ch > 1)) { sh_puts("usage: data [0|1]\r\n"); return; }
    int need = ch ? 4 : 2;
    if (!sh_n || !(sh_have & need)) sh_scan(0);   /* nothing measured yet: sweep once now */
    for (int i = 0; i < sh_n; i++) sh_print_pair(ch ? sh_s21[i] : sh_s11[i]);
  } else if (!strcmp(c, "pause") || !strcmp(c, "resume")) {
    /* nothing to do: DipStick's own sweep only runs between commands */
  } else {
    sh_puts(c); sh_puts("?\r\n");
  }
}

static void v3_shell_init(const sh_io_t *io) { sh_io = io; sh_len = 0; sh_ready = false; }
/* one received character; true once a whole line is waiting for v3_shell_run() */
static bool v3_shell_feed(int c) {
  if (sh_ready) return true;
  if (c == '\r') { sh_io->out("\r\n", 2); sh_line[sh_len] = 0; sh_ready = true; return true; }
  if (c == '\n') return false;
  if (c == 8 || c == 127) { if (sh_len) { sh_len--; sh_io->out("\b \b", 3); } return false; }
  if (c >= 32 && c < 127 && sh_len < SH_LINE_MAX) { sh_line[sh_len++] = (char)c; char e = (char)c; sh_io->out(&e, 1); }
  return false;
}
static bool v3_shell_ready(void) { return sh_ready; }
/* run the waiting line, then the prompt */
static void v3_shell_run(void) {
  if (!sh_ready) return;
  char *argv[8]; int argc = 0;
  for (char *p = sh_line; *p && argc < 8;) {
    while (*p == ' ') *p++ = 0;
    if (!*p) break;
    argv[argc++] = p;
    while (*p && *p != ' ') p++;
  }
  if (argc) sh_exec(argc, argv);
  sh_len = 0; sh_ready = false;
  sh_puts("ch> ");
}
