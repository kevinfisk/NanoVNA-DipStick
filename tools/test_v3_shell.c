// Host test of the NanoVNA-F V3 USB shell (NANOVNA_F_V2/v3_shell.h): what NanoVNA-Saver sends, and
// what it expects back (Hardware.py detect_version / get_info, VNA.exec_command, NanoVNA scan mask).
#include <stdio.h>
#include <stdlib.h>
#include "v3_shell.h"

static char outbuf[200000];
static int outlen;
static int measured_points;
static void out(const char *s, int n) { memcpy(outbuf + outlen, s, (size_t)n); outlen += n; outbuf[outlen] = 0; }
static void measure(uint64_t f, int what, float s11[2], float s21[2]) {
  measured_points++;
  if (what & 2) { s11[0] = (float)((double)f / 1e9); s11[1] = -0.5f; }
  if (what & 4) { s21[0] = 1e-5f; s21[1] = -2.25f; }
}
static const char *const info[] = {"Board: NanoVNA-F_V3", "Firmware: DipStick V3 V0.6", NULL};
static const sh_io_t io = {out, measure, info, "0.7.1-DipStick-V3-V0.6"};

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void send(const char *s) {          // as the PC does: characters, then run when a line is complete
  outlen = 0; outbuf[0] = 0;
  for (; *s; s++) if (v3_shell_feed(*s)) v3_shell_run();
}
// Saver's exec_command: lines after the echo, up to the "ch>" prompt
static int lines(const char *cmd, char out_lines[][128], int max) {
  int n = 0; const char *p = outbuf;
  while (*p) {
    const char *e = strstr(p, "\r\n");
    char l[256]; size_t k = e ? (size_t)(e - p) : strlen(p);
    if (k > 255) k = 255;
    memcpy(l, p, k); l[k] = 0;
    p = e ? e + 2 : p + k;
    if (!strcmp(l, cmd) || !l[0]) continue;
    if (!strncmp(l, "ch>", 3)) break;
    if (n < max) snprintf(out_lines[n], 128, "%.127s", l);
    n++;
  }
  return n;
}
static char L[1000][128];

int main(void) {
  v3_shell_init(&io);
  // detect_version: a bare CR must answer "ch> " or "\r\nch> "
  send("\r");
  CHECK(!strcmp(outbuf, "\r\nch> "), "CR answer [%s]", outbuf);
  // get_info: must contain NanoVNA-F_V3 and none of the names Saver tests first
  send("info\r");
  CHECK(strstr(outbuf, "NanoVNA-F_V3") && !strstr(outbuf, "NanoVNA-H") && !strstr(outbuf, "NanoVNA-F_V2"), "info [%s]", outbuf);
  CHECK(!strncmp(outbuf, "info\r\n", 6), "echo of the command first");
  // version: Saver parses the first line, needs >= 0.7.1 for scan mask
  send("version\r");
  int n = lines("version", L, 10);
  int ma = 0, mi = 0, re = 0;
  CHECK(n == 1 && sscanf(L[0], "%d.%d.%d", &ma, &mi, &re) == 3 && (ma > 0 || mi > 7 || (mi == 7 && re >= 1)), "version [%s]", L[0]);
  // help: no capture / bandwidth / sn: (Saver would use them)
  send("help\r");
  CHECK(!strstr(outbuf, "capture") && !strstr(outbuf, "bandwidth") && !strstr(outbuf, "sn:"), "help [%s]", outbuf);
  CHECK(strstr(outbuf, "scan") != NULL, "help lists scan");
  // scan mask 0b110: S11 and S21 re/im per line
  send("scan 1000000 2000000 11 0b110\r");
  n = lines("scan 1000000 2000000 11 0b110", L, 1000);
  CHECK(n == 11, "11 lines, got %d", n);
  float a, b, c, d;
  CHECK(sscanf(L[0], "%f %f %f %f", &a, &b, &c, &d) == 4 && a > 0.00099f && a < 0.00101f && b == -0.5f && c > 0.99e-5f && d == -2.25f, "point 0 [%s]", L[0]);
  CHECK(sscanf(L[10], "%f %f %f %f", &a, &b, &c, &d) == 4 && a > 0.00199f && a < 0.00201f, "point 10 [%s]", L[10]);
  CHECK(!strcmp(L[0], "0.001000000 -0.500000000 0.000010000 -2.250000000"), "format [%s]", L[0]);
  // scan mask 0b001: frequencies, full 801 points to 6.3 GHz
  measured_points = 0;
  send("scan 50000 6300000000 801 0b001\r");
  n = lines("scan 50000 6300000000 801 0b001", L, 1000);
  CHECK(n == 801 && !strcmp(L[0], "50000") && !strcmp(L[800], "6300000000"), "801 freqs: n=%d first %s last %s", n, L[0], L[800]);
  CHECK(!strcmp(L[400], "3150025000"), "mid point [%s]", L[400]);
  CHECK(measured_points == 801, "measured %d", measured_points);
  // data 1 after that scan: S21 kept (a scan with no data bits measures both)
  send("data 1\r");
  n = lines("data 1", L, 1000);
  CHECK(n == 801 && !strcmp(L[0], "0.000010000 -2.250000000"), "data 1: n=%d [%s]", n, L[0]);
  send("frequencies\r");
  n = lines("frequencies", L, 1000);
  CHECK(n == 801 && !strcmp(L[800], "6300000000"), "frequencies n=%d", n);
  // sweep: set and read back; scan with no mask prints nothing
  send("sweep 14000000 14350000 101\r");
  send("sweep\r");
  n = lines("sweep", L, 10);
  CHECK(n == 1 && !strcmp(L[0], "14000000 14350000 101"), "sweep [%s]", L[0]);
  send("scan 14M 14350k 51\r");
  n = lines("scan 14M 14350k 51", L, 10);
  CHECK(n == 0, "scan without mask prints nothing (%d)", n);
  send("sweep\r"); lines("sweep", L, 10);
  CHECK(!strcmp(L[0], "14000000 14350000 51"), "suffixes [%s]", L[0]);
  // limits
  send("scan 1000 2000000 11 0b110\r");
  CHECK(strstr(outbuf, "usage: scan") != NULL, "below 50 kHz refused");
  send("scan 1000000 6400000000 11 0b110\r");
  CHECK(strstr(outbuf, "usage: scan") != NULL, "above 6.3 GHz refused");
  send("scan 1000000 2000000 802 0b110\r");
  CHECK(strstr(outbuf, "usage: scan") != NULL, "802 points refused");
  send("scan 2000000 1000000 11\r");
  CHECK(strstr(outbuf, "usage: scan") != NULL, "start > stop refused");
  // unknown command, backspace, pause/resume
  send("foo\r");
  CHECK(strstr(outbuf, "foo?\r\n") != NULL, "unknown [%s]", outbuf);
  send("versiox\bn\r");
  n = lines("versiox\b \bn", L, 10);
  CHECK(strstr(outbuf, "0.7.1-DipStick") != NULL, "backspace [%s]", outbuf);
  send("resume\r");
  CHECK(!strcmp(outbuf, "resume\r\nch> "), "resume [%s]", outbuf);
  // number formats
  char t[40];
  sh_f9(t, -0.0f); sh_f9(t, 1.5f); CHECK(!strcmp(t, "1.500000000"), "f9 [%s]", t);
  sh_f9(t, -123.25f); CHECK(!strcmp(t, "-123.250000000"), "f9 [%s]", t);
  sh_f9(t, 0.9999999999f); CHECK(!strcmp(t, "1.000000000"), "f9 carry [%s]", t);
  uint64_t v; CHECK(sh_num("0b110", &v) && v == 6, "0b"); CHECK(sh_num("0x1F", &v) && v == 31, "0x");
  CHECK(!sh_num("12a", &v) && !sh_num("", &v) && !sh_num("0b2", &v), "bad numbers refused");
  printf("%d checks\n%s: %d failure(s)\n", checks, fails ? "FAILED" : "ALL PASSED", fails);
  return fails != 0;
}
