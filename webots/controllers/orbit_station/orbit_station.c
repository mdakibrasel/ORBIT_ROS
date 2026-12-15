/*
 * ORBIT home station: LED charging ring and wall monitor.
 *
 * This controller only DISPLAYS state. The battery, the docked test and every state change come from the NAO session's
 * HomeDock (orbit_ros/nao/home_dock.py), which measures the robot's pose with the Supervisor and writes one line into
 * this Robot's customData field:
 *
 *     phase|battery_pct|seconds_to_full|task|result|key=value|key=value...
 *
 *   phase   charging | full | task_received | deployed | returning | task_done | standby | error (result = reason)
 *           | closed (the session ended normally)
 *   keys    (2026-12-06 dashboard; all taken from the session, the call and its result, or a real test report)
 *           hb heartbeat (simulated s), port, nt tool count, src (mcp = the MCP server's tools/list), tl featured
 *           tools, room, last (last command: status), reg/regt latest full test run; while a command runs: args, t0,
 *           prog (only when measured), pl (progress text), mo (motions); after it: rtool, rargs, rmsg, rdur, regtool
 *           (tests naming the tool); ek error kind (fallen | service)
 *   (empty customData: no session has connected yet -> "waiting for an ORBIT session", not a fault; the ring glows.
 *    A link fault is shown only when the session's state stops changing for LINK_STALE_S while simulated time runs:
 *    simulated time advances only while the session steps it, so that happens only when its process is gone.)
 *
 * Platform lights (2026-12-05 RGB redesign; see house.world_text for the geometry):
 *   ST_OLED_<k>  48-segment outer flow ring      ST_LED_<k>  48-segment state ring (same angles: 16-fold symmetry)
 *   ST_HALO      halo round the foot pad         ST_ACCENT   radial ticks + parking chevron
 *   ST_ILED_<k>  32-segment inner flow ring lying on the halo band
 *   ST_BACK_LED  backdrop side strips            ST_RIM      the thin lit rim/border lines and the deck accents
 *   ST_CORE      energy core under the feet (fine rings + core), cyan/blue
 *   ST_RING_LIGHT  the one PointLight, following the mean ring colour
 *   charging       outer ring: cyan -> electric blue -> purple -> magenta gradient flowing round with four energy
 *                  pulses (90 deg apart, symmetric); state ring: the battery level lit, a comet flowing round; inner
 *                  ring: two counter-phased soft comets turning the other way; every 2.4 s an energy pulse runs
 *                  outward from the core through the inner, state and outer rings; halo and core breathe cyan <-> blue
 *   full           a green completion pulse runs outward once (2.5 s after the change), then steady green
 *   task_received  cyan/white double comet, fast gradient (robot still on the ring: still charging)
 *   standby/deployed/task_done/offline  the RGB always glows (2026-12-06): the same cyan/blue/purple/magenta
 *                  gradient as charging, turning slowly (14 s), at about half brightness with slow breathing (6 s) and
 *                  one comet gliding round the outer and inner rings (12 s per turn); returning adds a brighter comet
 *   error          red warning, smooth 2.0 s pulse between 35 % and 85 % (never hard on/off, never dark)
 * Animation runs on simulation time (wb_robot_get_time): it pauses with the simulation, restarts with a reset and moves
 * at the same speed whatever the real-time factor.
 * Every segment eases toward its target colour (time constant 0.25 s): no hard switching, no flashing.
 *
 * Monitor (0.40 x 0.25 m, house.STATION_MONITOR_SIZE; 1536 x 960 Display, house.STATION_DISPLAY_PX)
 *   The dashboard is laid out in 768 x 480 layout pixels (W x H) and drawn directly at SC = 2 device pixels per layout
 *   pixel into a 1536 x 960 frame buffer that is the Display, pixel for pixel (PW x PH): no resampling anywhere.
 *   Glyphs are rasterised by FreeType at the device size (station_font.h); shapes are antialiased analytically at the
 *   device resolution; every pixel is composited in linear light, so antialiased edges keep the stroke weight.
 *   Before 2026-12-08 (fix log #101) a 768 x 480 canvas was averaged down by a fractional 1.5 onto a 512 x 320 Display
 *   that the 3D view showed with nearest-neighbour texels and no mipmaps: soft, smeared stems up close, blocky texels
 *   when zoomed and shimmering from afar; the smallest text was 8-9 device pixels high and some grey text had a
 *   contrast ratio near 3:1. The screen now uses mipmapped, filtered textures (house.py), larger type, brighter secondary
 *   colours and no glow halos.
 *   Screens: overview (power, system status, available MCP tools) when charging, full or standby; command (tool,
 *   arguments, elapsed time, measured progress or an activity bar that claims no amount); result for 15 s (status,
 *   message, duration, latest full test run and the tests naming the tool); fault (robot fallen, dock service error,
 *   dock service not responding) with what happened and what to do; waiting / session closed.
 *   The screen is composed in this controller's own ARGB frame buffer and sent to the Display as images
 *   (wb_display_image_new + wb_display_image_paste), only for the bands of rows that changed since the last frame.
 *   Text comes from pre-rendered antialiased glyphs (station_font.h, made by tools/make_station_font.py) with exact
 *   advance widths, so every string is measured and fitted (smaller size, two lines, or "...") before it is drawn.
 *   The Display's own text API is NOT used: Webots R2027a aborts (uncaught std::bad_alloc thrown from
 *   QByteArray::append -> std::terminate, 0xc0000409 in ucrtbase.dll) when a controller keeps changing the Display
 *   font size with wb_display_set_font(). Reproduced and isolated live on 2026-12-05.
 *
 * Test mode (environment of the Webots process): ORBIT_STATION_SELFTEST=<dir> cycles through test states (long task
 * names, 0-100 %, every phase) instead of reading customData, and saves each screen as <dir>/station_<nn>.png copied
 * back from the Display (wb_display_image_copy / wb_display_image_save), i.e. what Webots actually shows.
 * ORBIT_STATION_LOG=<file> appends a one-line heartbeat every simulated second (diagnostics): the phase shown and the
 * mean and largest time to compose and send one frame in that second (process CPU clock).
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <webots/display.h>
#include <webots/robot.h>
#include <webots/supervisor.h>

#include "station_font.h"

#define N_SEG 48 /* house.STATION_RING_SEGMENTS */
#define N_OUT 48 /* house.STATION_OUTER_SEGMENTS */
#define N_IN 32  /* house.STATION_INNER_SEGMENTS */
#define N_EXTRA 5 /* halo, accent, backdrop strips, rim lines + deck accents, energy core */
#define STEP 40
#define W 768  /* layout width and height (all drawing coordinates) */
#define H 480
#define SC STF_SCALE /* device pixels per layout pixel (tools/make_station_font.py SCALE) */
#define PW (W * SC) /* frame buffer = Display, device pixels (house.STATION_DISPLAY_PX) */
#define PH (H * SC)
#define M 24 /* outer margin */
#define BAND 16

static double seg[N_SEG][3], oseg[N_OUT][3], iseg[N_IN][3], extra[N_EXTRA][3];
static WbFieldRef seg_field[N_SEG], oseg_field[N_OUT], iseg_field[N_IN], extra_field[N_EXTRA];
static WbFieldRef light_int, light_col;

typedef struct {
  char phase[24];
  double pct;
  double eta;
  char task[64];
  char result[200];
  /* dashboard keys written by home_dock.HomeDock.publish (key=value fields after the five classic ones) */
  int has_hb, has_t0, has_prog, has_mo, has_rdur, has_age, nt;
  double hb, t0, prog, rdur, age;
  int mo;
  char port[12], src[12], tl[512], room[40], last[96], reg[64], regt[32];
  char args[128], pl[128], rtool[64], rargs[128], rmsg[160], regtool[96], ek[16];
} State;

static void copy_field(char *dst, size_t n, const char *src) {
  size_t k = 0;
  for (; src && src[k] && k + 1 < n; k++) dst[k] = src[k];
  dst[k] = 0;
}

static void set_key(State *st, const char *k, const char *v) {
#define STR(name) else if (!strcmp(k, #name)) copy_field(st->name, sizeof st->name, v)
  if (!strcmp(k, "hb")) { st->hb = atof(v); st->has_hb = 1; }
  else if (!strcmp(k, "t0")) { st->t0 = atof(v); st->has_t0 = 1; }
  else if (!strcmp(k, "prog")) { st->prog = atof(v); st->has_prog = 1; }
  else if (!strcmp(k, "mo")) { st->mo = atoi(v); st->has_mo = 1; }
  else if (!strcmp(k, "rdur")) { st->rdur = atof(v); st->has_rdur = 1; }
  else if (!strcmp(k, "age")) { st->age = atof(v); st->has_age = 1; } /* self-test only: a simulated link age */
  else if (!strcmp(k, "nt")) st->nt = atoi(v);
  STR(port); STR(src); STR(tl); STR(room); STR(last); STR(reg); STR(regt);
  STR(args); STR(pl); STR(rtool); STR(rargs); STR(rmsg); STR(regtool); STR(ek);
#undef STR
}

static void parse(const char *s, State *st) {
  char buf[2048];
  memset(st, 0, sizeof(*st));
  st->pct = -1;
  st->eta = -1;
  if (!s || !*s) return;
  copy_field(buf, sizeof buf, s);
  char *f[48] = {0};
  int n = 0;
  char *p = buf;
  f[n++] = p;
  while (*p && n < 48) {
    if (*p == '|') {
      *p = 0;
      f[n++] = p + 1;
    }
    p++;
  }
  copy_field(st->phase, sizeof st->phase, f[0]);
  if (n > 1 && *f[1]) st->pct = atof(f[1]);
  if (n > 2 && *f[2]) st->eta = atof(f[2]);
  if (n > 3) copy_field(st->task, sizeof st->task, f[3]);
  if (n > 4) copy_field(st->result, sizeof st->result, f[4]);
  for (int i = 5; i < n; i++) {
    char *eq = strchr(f[i], '=');
    if (!eq) continue;
    *eq = 0;
    set_key(st, f[i], eq + 1);
  }
  if (st->pct > 100) st->pct = 100;
  if (st->prog < 0) st->prog = 0;
  if (st->prog > 1) st->prog = 1;
}

/* ================================================================== ring */
static double angdist(double a, double b) { /* fraction of the ring from b back to a, 0..1 */
  double d = a - b;
  while (d < 0) d += 1.0;
  while (d >= 1.0) d -= 1.0;
  return d;
}

/* the RGB palette, cyclic in u: cyan -> electric blue -> purple -> magenta -> back to cyan (smoothstep between stops) */
static void palette(double u, double out[3]) {
  static const double stop[4][3] = {{0.05, 0.85, 1.0}, {0.12, 0.32, 1.0}, {0.55, 0.16, 1.0}, {1.0, 0.12, 0.72}};
  u = fmod(fmod(u, 1.0) + 1.0, 1.0) * 4.0;
  int i = (int)u, j = (i + 1) % 4;
  double f = u - i;
  f = f * f * (3 - 2 * f);
  for (int c = 0; c < 3; c++) out[c] = stop[i][c] * (1 - f) + stop[j][c] * f;
}
static void put(double d[3], const double c[3], double v) {
  for (int k = 0; k < 3; k++) d[k] = c[k] * v;
}
static double comet(double head, double pos, double len) {
  double tail = angdist(head, pos);
  return tail < len ? pow(1.0 - tail / len, 2.2) : 0.0;
}

/* a soft pulse that leaves the core every `period` s and reaches a layer `delay` s later (0..1, raised-cosine, `width` s) */
static double wave(double t, double period, double delay, double width) {
  double x = fmod(fmod(t - delay, period) + period, period);
  return x < width ? 0.5 - 0.5 * cos(2 * M_PI * x / width) : 0.0;
}
/* the same pulse once only, `age` s after a state change */
static double once(double age, double delay, double width) {
  double x = age - delay;
  return (x > 0 && x < width) ? 0.5 - 0.5 * cos(2 * M_PI * x / width) : 0.0;
}

static void ring_targets(const State *st, double t, double age, double mid[N_SEG][3], double out[N_OUT][3],
                         double in[N_IN][3], double ex[N_EXTRA][3]) {
  static const double GREEN[3] = {0.1, 0.9, 0.36}, RED[3] = {1.0, 0.07, 0.05},
                      WHITE[3] = {0.75, 0.92, 1.0};
  const char *ph = st->phase;
  double c[3];
  if (!strcmp(ph, "charging") || !strcmp(ph, "task_received")) {
    int task = !strcmp(ph, "task_received");
    double flow = t / (task ? 2.5 : 7.0);                      /* the gradient's rotation */
    /* the radial energy pulse (charging only): core -> inner ring -> state ring -> outer ring, 2.4 s period */
    double w_core = task ? 0 : wave(t, 2.4, 0.0, 0.7), w_in = task ? 0 : wave(t, 2.4, 0.18, 0.7),
           w_mid = task ? 0 : wave(t, 2.4, 0.36, 0.7), w_out = task ? 0 : wave(t, 2.4, 0.54, 0.7);
    for (int k = 0; k < N_OUT; k++) {
      double pos = (double)k / N_OUT, e = 0;
      for (int p = 0; p < 4; p++) e += comet(fmod(t / (task ? 1.2 : 3.0) + p / 4.0, 1.0), pos, 0.1);
      palette(pos - flow, c);
      put(out[k], c, fmin(1.0, 0.42 + 0.58 * e + 0.25 * w_out));
      for (int q = 0; q < 3; q++) out[k][q] = fmin(1.0, out[k][q] + 0.35 * e * e * WHITE[q]);   /* pulse cores whiten */
    }
    if (!task) {
      double head = fmod(t / 1.8, 1.0), level = st->pct < 0 ? 0 : st->pct / 100.0;
      for (int k = 0; k < N_SEG; k++) {
        double pos = (double)k / N_SEG, cm = comet(head, pos, 0.22);
        palette(pos * 0.5 - t / 7.0, c);
        double v = (pos <= level ? 0.5 : 0.08) + 0.5 * cm + 0.25 * w_mid;
        for (int q = 0; q < 3; q++) mid[k][q] = fmin(1.0, c[q] * v + 0.3 * cm * cm * WHITE[q]);
      }
    } else {
      double head = fmod(t / 0.9, 1.0);
      for (int k = 0; k < N_SEG; k++) {
        double pos = (double)k / N_SEG;
        double cm = comet(head, pos, 0.18) + comet(fmod(head + 0.5, 1.0), pos, 0.18);
        double v = fmin(1.0, 0.18 + 0.8 * cm);
        mid[k][0] = 0.45 * v; mid[k][1] = 0.85 * v; mid[k][2] = 1.0 * v;
      }
    }
    /* inner ring: two counter-phased soft comets turning against the outer flow */
    for (int k = 0; k < N_IN; k++) {
      double pos = (double)k / N_IN, h = fmod(1.0 - fmod(t / (task ? 1.6 : 4.5), 1.0), 1.0);
      double cm = comet(pos, h, 0.3) + comet(pos, fmod(h + 0.5, 1.0), 0.3);  /* tail trails the reverse way */
      palette(0.5 - pos * 0.5 + t / 9.0, c);
      put(in[k], task ? WHITE : c, fmin(1.0, 0.2 + 0.6 * cm + 0.35 * w_in));
    }
    double breath = 0.5 - 0.5 * cos(2 * M_PI * t / 2.4);
    palette(-t / 7.0, c);
    put(ex[0], task ? WHITE : c, task ? 0.85 : 0.4 + 0.5 * breath);
    palette(0.25 - t / 7.0, c);
    put(ex[1], c, 0.6);
    palette(0.5 - t / 7.0, c);
    put(ex[2], c, 0.6);
    palette(0.75 - t / 7.0, c);
    put(ex[3], c, 0.55);
    { /* energy core: cyan <-> electric blue, in step with the halo */
      static const double CY[3] = {0.05, 0.85, 1.0}, BL[3] = {0.12, 0.32, 1.0};
      double m = task ? 0.0 : breath, v = task ? 0.9 : fmin(1.0, 0.45 + 0.4 * breath + 0.3 * w_core);
      for (int q = 0; q < 3; q++) ex[4][q] = (CY[q] * (1 - m) + BL[q] * m) * v;
    }
  } else if (!strcmp(ph, "full")) {
    /* completion: one green pulse runs outward (core, inner, state, outer ring) in the first 2.5 s, then steady green */
    double pc = once(age, 0.3, 1.0), pi = once(age, 0.55, 1.0), pm = once(age, 0.8, 1.0), po = once(age, 1.05, 1.0);
    for (int k = 0; k < N_OUT; k++) put(out[k], GREEN, 0.6 + 0.4 * po);
    for (int k = 0; k < N_SEG; k++) put(mid[k], GREEN, fmin(1.0, 0.85 + 0.15 * pm));
    for (int k = 0; k < N_IN; k++) put(in[k], GREEN, 0.55 + 0.45 * pi);
    put(ex[0], GREEN, 0.75); put(ex[1], GREEN, 0.5); put(ex[2], GREEN, 0.5); put(ex[3], GREEN, 0.5);
    put(ex[4], GREEN, 0.6 + 0.4 * pc);
  } else if (!strcmp(ph, "error")) {
    double v = 0.35 + 0.5 * (0.5 - 0.5 * cos(2 * M_PI * t / 2.0));    /* 35-85 %: a warning, not a strobe */
    for (int k = 0; k < N_OUT; k++) put(out[k], RED, v);
    for (int k = 0; k < N_SEG; k++) put(mid[k], RED, 0.25 + 0.6 * v);
    for (int k = 0; k < N_IN; k++) put(in[k], RED, 0.7 * v);
    put(ex[0], RED, v); put(ex[1], RED, 0.6 * v); put(ex[2], RED, v); put(ex[3], RED, 0.7 * v); put(ex[4], RED, v);
  } else { /* idle: standby, deployed, returning, task_done, offline (empty): the RGB always glows */
    double b = 0.85 + 0.15 * sin(2 * M_PI * t / 6.0), dim = *ph ? 1.0 : 0.8;
    int ret = !strcmp(ph, "returning");
    double flow = t / 14.0, glide = fmod(t / 12.0, 1.0);    /* slow gradient rotation and one ambient comet */
    for (int k = 0; k < N_OUT; k++) {
      double pos = (double)k / N_OUT, cm = ret ? comet(fmod(t / 4.0, 1.0), pos, 0.25) : 0.0;
      double amb = comet(glide, pos, 0.35);
      palette(pos - flow, c);
      put(out[k], c, dim * fmin(1.0, 0.5 * b + 0.3 * amb + 0.45 * cm));
      for (int q = 0; q < 3; q++) out[k][q] += 0.3 * cm * cm * WHITE[q];
    }
    for (int k = 0; k < N_SEG; k++) {
      double pos = (double)k / N_SEG;
      palette(pos * 0.5 + 0.25 - flow, c);
      put(mid[k], c, dim * 0.42 * b);
    }
    for (int k = 0; k < N_IN; k++) {
      double pos = (double)k / N_IN, amb = comet(pos, fmod(1.0 - glide, 1.0), 0.35);
      palette(0.5 - pos * 0.5 + flow, c);
      put(in[k], c, dim * fmin(1.0, 0.4 * b + 0.35 * amb));
    }
    for (int k = 0; k < N_EXTRA; k++) {
      static const double LEVEL[N_EXTRA] = {0.6, 0.6, 0.55, 0.55, 0.55};
      palette(k / 4.0 - flow, c);
      put(ex[k], c, dim * LEVEL[k] * b);
    }
  }
  for (int k = 0; k < N_SEG; k++) /* field values must stay inside 0..1 */
    for (int q = 0; q < 3; q++) mid[k][q] = fmin(1.0, fmax(0.0, mid[k][q]));
  for (int k = 0; k < N_OUT; k++)
    for (int q = 0; q < 3; q++) out[k][q] = fmin(1.0, fmax(0.0, out[k][q]));
  for (int k = 0; k < N_IN; k++)
    for (int q = 0; q < 3; q++) in[k][q] = fmin(1.0, fmax(0.0, in[k][q]));
  for (int k = 0; k < N_EXTRA; k++)
    for (int q = 0; q < 3; q++) ex[k][q] = fmin(1.0, fmax(0.0, ex[k][q]));
}

/* ease one colour toward its target and write it only when it changed visibly */
static void drive(double cur[3], const double tgt[3], double last[3], WbFieldRef f, double k_ease, double sum[3],
                  double w) {
  int changed = 0;
  for (int c = 0; c < 3; c++) {
    cur[c] += (tgt[c] - cur[c]) * k_ease;
    if (cur[c] < 0.002) cur[c] = 0;
    sum[c] += w * cur[c];
    if (fabs(cur[c] - last[c]) > 0.004) changed = 1;
  }
  if (changed && f) {
    wb_supervisor_field_set_sf_color(f, cur);
    memcpy(last, cur, 3 * sizeof(double));
  }
}

/* ================================================================== frame buffer */
static uint32_t fb[PH][PW]; /* device pixels, design (sRGB) colours */
static int measuring = 0; /* when set, drawing calls only measure */

#define C_BG 0x070B10
#define C_BG2 0x0D151E
#define C_CARD 0x0E1822
#define C_EDGE 0x1F2E3C
/* WCAG contrast ratio on the card colour C_CARD (computed 2026-12-08): C_TEXT 16.5:1 (was E9F0F6, 15.6:1), C_SUB
 * 10.3:1 (was 93A2B0, 6.9:1), C_DIM 6.4:1 (was 5D6B78, 3.3:1; 7.0:1 on the footer's background); C_LABEL 9.5:1 */
#define C_TEXT 0xF2F6FA
#define C_SUB 0xB9C6D2
#define C_DIM 0x8E9CAA
#define C_CYAN 0x3DD6F5
#define C_GREEN 0x36D49A
#define C_AMBER 0xF5B451
#define C_RED 0xF0605A

static int mix(int a, int b, double u) {
  if (u < 0) u = 0;
  if (u > 1) u = 1;
  int r = (int)(((a >> 16) & 255) + (((b >> 16) & 255) - ((a >> 16) & 255)) * u + 0.5);
  int g = (int)(((a >> 8) & 255) + (((b >> 8) & 255) - ((a >> 8) & 255)) * u + 0.5);
  int bl = (int)((a & 255) + ((b & 255) - (a & 255)) * u + 0.5);
  return (r << 16) | (g << 8) | bl;
}

/* linear-light compositing: sRGB design value -> linear (S2L) and back (L2S, 4096 steps). Blending the sRGB values
 * directly (as before) darkens every partly covered edge pixel of light text on a dark ground, so strokes looked thin
 * and grey; blending light keeps their weight and their edges sharp. */
static float S2L[256];
static unsigned char L2S[4096];
static void init_srgb(void) {
  for (int v = 0; v < 256; v++) {
    double c = v / 255.0;
    S2L[v] = (float)(c <= 0.04045 ? c / 12.92 : pow((c + 0.055) / 1.055, 2.4));
  }
  for (int k = 0; k < 4096; k++) {
    double l = k / 4095.0, c = l <= 0.0031308 ? 12.92 * l : 1.055 * pow(l, 1 / 2.4) - 0.055;
    L2S[k] = (unsigned char)lround(c * 255.0);
  }
}
static inline uint32_t lmix(uint32_t dst, int col, float a) {
  uint32_t out = 0xFF000000u;
  for (int sh = 16; sh >= 0; sh -= 8) {
    float l = S2L[(dst >> sh) & 255] + (S2L[(col >> sh) & 255] - S2L[(dst >> sh) & 255]) * a;
    out |= (uint32_t)L2S[(int)(l * 4095.0f + 0.5f)] << sh;
  }
  return out;
}
/* one device pixel */
static inline void dblend(int x, int y, int col, double a) {
  if (measuring || x < 0 || y < 0 || x >= PW || y >= PH || a <= 0) return;
  if (a >= 1) {
    fb[y][x] = 0xFF000000u | (uint32_t)col;
    return;
  }
  fb[y][x] = lmix(fb[y][x], col, (float)a);
}
/* one layout pixel (SC x SC device pixels) */
static inline void blend(int x, int y, int col, double a) {
  for (int j = 0; j < SC; j++)
    for (int i = 0; i < SC; i++) dblend(x * SC + i, y * SC + j, col, a);
}

static void fill(int x, int y, int w, int h, int col, double a) { /* layout rectangle */
  for (int j = y * SC; j < (y + h) * SC; j++)
    for (int i = x * SC; i < (x + w) * SC; i++) dblend(i, j, col, a);
}
static void hline(int x0, int x1, int y, int col, double a) { fill(x0, y, x1 - x0, 1, col, a); }

/* Shapes take layout coordinates and are rasterised at the device resolution: coverage of each device pixel centre
 * (px, py) is computed analytically in device pixels (one-pixel-wide antialiased edge), so edges are sharp at SC x. */
/* rounded rectangle coverage of device pixel centre (px, py), rectangle in device pixels */
static double rr_cover(double px, double py, double x, double y, double w, double h, double r) {
  double cx = px < x + r ? x + r : (px > x + w - r ? x + w - r : px);
  double cy = py < y + r ? y + r : (py > y + h - r ? y + h - r : py);
  double dx = px - cx, dy = py - cy;
  double d = (dx == 0 ? fabs(dy) : (dy == 0 ? fabs(dx) : hypot(dx, dy))) - r; /* hypot only in the corners */
  if (px < x || py < y || px > x + w || py > y + h) d = fmax(d, 0.5);
  return d <= -0.5 ? 1.0 : (d >= 0.5 ? 0.0 : 0.5 - d);
}
static void rrect(int x, int y, int w, int h, int r, int col, double a) {
  double X = x * SC, Y = y * SC, Wd = w * SC, Hd = h * SC, R = r * SC;
  /* fully covered run of each row (coverage exactly 1, same result as rr_cover): filled directly, so the analytic
   * coverage is computed only at the edges and in the corners (2026-12-08: the 1536 x 960 frame took ~25 ms to compose,
   * most of it rr_cover over card interiors) */
  uint32_t solid = 0xFF000000u | (uint32_t)col;
  for (int j = y * SC; j < (y + h) * SC; j++) {
    double py = j + 0.5;
    int lo, hi; /* [lo, hi): covered 1.0 */
    if (R >= 0.5 && py - Y >= 1.0 && Y + Hd - py >= 1.0) { /* (R < 0.5: rr_cover gives the inside 0.5 + R, not 1) */
      double inset = 1.0;          /* straight left/right edges: inside by >= 1 px */
      if (py < Y + R || py > Y + Hd - R) inset = R + 1.0; /* corner rows: keep the whole corner analytic */
      lo = (int)ceil(X + inset - 0.5), hi = (int)floor(X + Wd - inset - 0.5) + 1;
    } else lo = hi = (x + w) * SC;
    if (lo < x * SC) lo = x * SC;
    if (hi > (x + w) * SC) hi = (x + w) * SC;
    if (hi < lo) hi = lo;
    for (int i = x * SC; i < (x + w) * SC; i++) {
      if (i == lo && hi > lo) {
        if (!measuring && j >= 0 && j < PH) {
          int i0 = lo < 0 ? 0 : lo, i1 = hi > PW ? PW : hi;
          if (a >= 1)
            for (int k = i0; k < i1; k++) fb[j][k] = solid;
          else if (a > 0)
            for (int k = i0; k < i1; k++) fb[j][k] = lmix(fb[j][k], col, (float)a);
        }
        i = hi - 1;
        continue;
      }
      double c = rr_cover(i + 0.5, j + 0.5, X, Y, Wd, Hd, R);
      if (c > 0) dblend(i, j, col, a * c);
    }
  }
}
static void rrect_line(int x, int y, int w, int h, int r, int col, double a) { /* outline one layout pixel wide */
  double X = x * SC, Y = y * SC, Wd = w * SC, Hd = h * SC, R = r * SC, Ri = R > SC ? R - SC : 0;
  for (int j = y * SC; j < (y + h) * SC; j++)
    for (int i = x * SC; i < (x + w) * SC; i++) {
      if (i >= X + R + SC && i < X + Wd - R - SC && j >= Y + SC && j < Y + Hd - SC) { /* inside: skip the run */
        i = (int)(X + Wd - R - SC) - 1;
        continue;
      }
      double o = rr_cover(i + 0.5, j + 0.5, X, Y, Wd, Hd, R);
      double n = rr_cover(i + 0.5, j + 0.5, X + SC, Y + SC, Wd - 2 * SC, Hd - 2 * SC, Ri);
      if (o - n > 0) dblend(i, j, col, a * (o - n));
    }
}
static void disc(double cx, double cy, double r, int col, double a) {
  cx *= SC, cy *= SC, r *= SC;
  for (int j = (int)(cy - r - 1); j <= (int)(cy + r + 1); j++)
    for (int i = (int)(cx - r - 1); i <= (int)(cx + r + 1); i++) {
      double d = hypot(i + 0.5 - cx, j + 0.5 - cy) - r;
      double c = d <= -0.5 ? 1 : (d >= 0.5 ? 0 : 0.5 - d);
      if (c > 0) dblend(i, j, col, a * c);
    }
}
static void ring(double cx, double cy, double r, double th, int col, double a) {
  cx *= SC, cy *= SC, r *= SC, th *= SC;
  for (int j = (int)(cy - r - th); j <= (int)(cy + r + th); j++)
    for (int i = (int)(cx - r - th); i <= (int)(cx + r + th); i++) {
      double d = fabs(hypot(i + 0.5 - cx, j + 0.5 - cy) - r) - th / 2;
      double c = d <= -0.5 ? 1 : (d >= 0.5 ? 0 : 0.5 - d);
      if (c > 0) dblend(i, j, col, a * c);
    }
}

/* ================================================================== text */
/* largest size <= px in that style; big = also the digit-only display sizes (>= 60 px) */
static const StfFont *font_any(int px, int bold, int big) {
  const StfFont *best = NULL, *small = NULL;
  for (int k = 0; k < STF_N_FONTS; k++) {
    const StfFont *f = &STF_FONTS[k];
    if (f->bold != bold || (!big && f->px >= 60)) continue;
    if (!small || f->px < small->px) small = f;
    if (f->px <= px && (!best || f->px > best->px)) best = f;
  }
  return best ? best : small;
}
static const StfFont *font(int px, int bold) { return font_any(px, bold, 0); }

/* Text: positions and widths in layout pixels; glyphs (device pixels) are drawn 1:1 at the device position. */
static int tw(const StfFont *f, const char *s, int track) { /* width in layout px, track = extra px between characters */
  int a = 0, n = 0;
  for (; *s; s++, n++) {
    unsigned char u = (unsigned char)*s;
    if (u < 32 || u > 126) u = '?';
    a += f->g[u - 32].adv64;
  }
  return (a + 64 * SC - 1) / (64 * SC) + (n > 1 ? (n - 1) * track : 0);
}
#ifndef TEXT_HOOK /* tools/station_render_offline.c records every drawn string's ink box (device px) to check overlaps */
#define TEXT_HOOK(s, x0, y0, x1, y1)
#endif
static int text(const StfFont *f, const char *s, int x, int cap_y, int col, double a, int track) { /* cap_y: top of capitals */
  int y_top = cap_y * SC - (f->pascent - f->pcap);
  int pen64 = x * SC * 64;
  int bx0 = 1 << 30, by0 = 1 << 30, bx1 = -(1 << 30), by1 = -(1 << 30);
  const char *s0 = s;
  (void)s0;
  for (; *s; s++) {
    unsigned char u = (unsigned char)*s;
    if (u < 32 || u > 126) u = '?';
    const StfGlyph *g = &f->g[u - 32];
    int gx = pen64 / 64 + g->ox, gy = y_top + g->oy;
    const unsigned char *src = STF_ALPHA + g->off;
    for (int j = 0; j < g->h; j++)
      for (int i = 0; i < g->w; i++) {
        unsigned char v = src[j * g->w + i];
        if (v) dblend(gx + i, gy + j, col, a * v / 255.0);
      }
    if (g->w && g->h) {
      if (gx < bx0) bx0 = gx;
      if (gy < by0) by0 = gy;
      if (gx + g->w > bx1) bx1 = gx + g->w;
      if (gy + g->h > by1) by1 = gy + g->h;
    }
    pen64 += g->adv64 + track * SC * 64;
  }
  if (!measuring && bx1 > bx0 && a > 0) TEXT_HOOK(s0, bx0, by0, bx1, by1);
  return (pen64 + 64 * SC - 1) / (64 * SC) - x;
}
static void ctext(const StfFont *f, const char *s, int cx, int cap_y, int col, double a, int track) {
  text(f, s, cx - tw(f, s, track) / 2, cap_y, col, a, track);
}

static void printable(char *dst, size_t n, const char *s) {
  size_t k = 0;
  for (; s && *s && k + 1 < n; s++) dst[k++] = ((unsigned char)*s < 32 || (unsigned char)*s > 126) ? ' ' : *s;
  dst[k] = 0;
}
static void ellipsize(char *out, size_t n, const char *s, const StfFont *f, int max_w) {
  printable(out, n, s);
  if (tw(f, out, 0) <= max_w) return;
  size_t len = strlen(out);
  char tmp[280];
  while (len > 0) {
    out[--len] = 0;
    while (len > 0 && (out[len - 1] == ' ' || out[len - 1] == '_')) out[--len] = 0;
    snprintf(tmp, sizeof tmp, "%s...", out);
    if (tw(f, tmp, 0) <= max_w) {
      copy_field(out, n, tmp);
      return;
    }
  }
  copy_field(out, n, "...");
}

/* Fit s into a box max_w wide: the largest size from px_max down to px_min on one line; otherwise two lines broken at a
 * space or underscore (the underscore stays at the end of line 1 so command names stay exact), the second line
 * shortened with "..." if needed; a single unbreakable word is shortened with "...". centre: x is the box centre.
 * Returns the height of the text block (top of the first capitals to the baseline of the last line). */
static int fit(const char *s, int x, int cap_y, int px_max, int px_min, int bold, int max_w, int col, double a, int centre) {
  char buf[256];
  printable(buf, sizeof buf, s);
  if (!buf[0]) return 0;
  for (int px = px_max; px >= px_min; px--) {
    const StfFont *f = font(px, bold);
    if (f->px != px) continue;
    if (tw(f, buf, 0) <= max_w) {
      if (centre) ctext(f, buf, x, cap_y, col, a, 0);
      else text(f, buf, x, cap_y, col, a, 0);
      return f->cap;
    }
  }
  const StfFont *f = font(px_min + 2 <= px_max ? px_min + 2 : px_min, bold);
  int len = (int)strlen(buf), cut = -1;
  for (int k = 1; k < len; k++) {
    if (buf[k] != ' ' && buf[k] != '_') continue;
    char l1[256];
    int keep = k + (buf[k] == '_');
    memcpy(l1, buf, keep);
    l1[keep] = 0;
    if (tw(f, l1, 0) <= max_w) cut = k;
  }
  char l1[256], l2[256];
  if (cut < 0) {
    f = font(px_min, bold);
    ellipsize(l1, sizeof l1, buf, f, max_w);
    if (centre) ctext(f, l1, x, cap_y, col, a, 0);
    else text(f, l1, x, cap_y, col, a, 0);
    return f->cap;
  }
  int keep = cut + (buf[cut] == '_');
  memcpy(l1, buf, keep);
  l1[keep] = 0;
  ellipsize(l2, sizeof l2, buf + cut + 1, f, max_w);
  int gap = f->cap + f->px / 2 + 2;
  if (centre) {
    ctext(f, l1, x, cap_y, col, a, 0);
    ctext(f, l2, x, cap_y + gap, col, a, 0);
  } else {
    text(f, l1, x, cap_y, col, a, 0);
    text(f, l2, x, cap_y + gap, col, a, 0);
  }
  return gap + f->cap;
}
/* the same, vertically centred in [y0, y0 + box_h] */
static void fit_vc(const char *s, int x, int y0, int box_h, int px_max, int px_min, int bold, int max_w, int col, double a,
                   int centre) {
  measuring = 1;
  int h = fit(s, x, 0, px_max, px_min, bold, max_w, col, a, centre);
  measuring = 0;
  fit(s, x, y0 + (box_h - h) / 2, px_max, px_min, bold, max_w, col, a, centre);
}

/* ================================================================== components */
#define C_LABEL 0xA9BFD3 /* section headings: tracked bold capitals (9.5:1 on C_CARD; was 7F95AA, 5.8:1) */
#define C_TRACK 0x15212C /* empty bar / battery cell */
#define LINK_STALE_S 5.0 /* no new state from the session for this long while simulated time runs: a real link fault */

static int level_colour(double pct) {
  if (pct < 20) return C_RED;
  if (pct < 50) return C_AMBER;
  return C_GREEN;
}

#ifndef CARD_HOOK /* tools/station_render_offline.c: card boxes, to check that no text crosses a card edge */
#define CARD_HOOK(x, y, w, h)
#endif
static void card(int x, int y, int w, int h, int accent, double accent_a) {
  if (!measuring) CARD_HOOK(x * SC, y * SC, (x + w) * SC, (y + h) * SC);
  rrect(x, y, w, h, 10, C_CARD, 1.0);
  rrect_line(x, y, w, h, 10, C_EDGE, 1.0);
  for (int i = 0; i < 72 && i < w - 28; i++) blend(x + 14 + i, y, accent, accent_a * (1.0 - i / 72.0)); /* accent */
}

/* a section heading: bold, tracked capitals; returns its width */
/* type sizes (layout px; 2026-12-08, fix log #101): headings 15 bold, values and body 17-18, footer 15, nothing below
 * 15 (before: 12-13 px headings, footer and fallbacks) */
static int label(const char *s, int x, int cap_y) { return text(font(15, 1), s, x, cap_y, C_LABEL, 1.0, 2); }
static void label_right(const char *s, int x_right, int cap_y, int col) {
  const StfFont *f = font(15, 1);
  text(f, s, x_right - tw(f, s, 1), cap_y, col, 1.0, 1);
}

/* battery graphic: rounded shell, terminal, ten cells filled to the exact level (the last lit cell partly) */
static void battery(int x, int y, int w, int h, double pct, int col, double t, int charging) {
  int tip_w = h / 5 > 4 ? h / 5 : 4, bw = w - tip_w - 2;
  int r = h / 6 > 3 ? h / 6 : 3;
  rrect(x + bw + 2, y + h * 3 / 10, tip_w, h - 2 * (h * 3 / 10), 2, 0x52606D, 1.0);
  rrect_line(x, y, bw, h, r, 0xB8C4CF, 1.0);
  rrect_line(x + 1, y + 1, bw - 2, h - 2, r > 1 ? r - 1 : 0, 0xB8C4CF, 0.5);
  int pad = h >= 40 ? 6 : 4, cells = 10, gap = h >= 40 ? 3 : 2;
  int ix = x + pad, iy = y + pad, iw = bw - 2 * pad, ih = h - 2 * pad;
  double u = pct < 0 ? 0 : (pct > 100 ? 1 : pct / 100.0);
  double cw = (iw - gap * (cells - 1)) / (double)cells;
  int lit_end = ix;
  for (int k = 0; k < cells; k++) {
    int cx0 = ix + (int)lround(k * (cw + gap)), cx1 = ix + (int)lround(k * (cw + gap) + cw);
    fill(cx0, iy, cx1 - cx0, ih, C_TRACK, 1.0);
    double lit = u * cells - k; /* >= 1: full cell, 0..1: partial */
    if (lit <= 0) continue;
    int fw = lit >= 1 ? cx1 - cx0 : (int)lround((cx1 - cx0) * lit);
    fill(cx0, iy, fw, ih, col, 1.0);
    fill(cx0, iy, fw, ih / 3 > 1 ? ih / 3 : 1, 0xFFFFFF, 0.12); /* top sheen */
    lit_end = cx0 + fw;
  }
  if (charging && lit_end > ix + 4) { /* a soft light band travelling along the lit cells */
    int lit_w = lit_end - ix;
    double bx = ix + fmod(t * 80.0, lit_w + 40.0) - 40.0;
    for (int i = 0; i < 40; i++) {
      int px = (int)bx + i;
      if (px < ix || px >= lit_end) continue;
      double a = 0.5 - 0.5 * cos(2 * M_PI * i / 40.0);
      for (int j = iy; j < iy + ih; j++)
        if ((fb[j * SC][px * SC] & 0xFFFFFF) != C_TRACK) blend(px, j, 0xFFFFFF, 0.28 * a);
    }
  }
}

/* progress bar: the measured fraction, or (frac < 0) an activity shimmer that claims no amount */
static void progress_bar(int x, int y, int w, int h, double frac, int col, double t) {
  rrect(x, y, w, h, h / 2, C_TRACK, 1.0);
  if (frac >= 0) {
    int fw = (int)lround(w * frac);
    if (fw > 0) {
      rrect(x, y, fw < h ? h : fw, h, h / 2, col, 1.0);
      fill(x + h / 2, y + 1, (fw < h ? h : fw) - h, h / 3, 0xFFFFFF, 0.14);
      double bx = x + fmod(t * 120.0, fw + 60.0) - 60.0; /* sheen running along the filled part */
      for (int i = 0; i < 60; i++) {
        int px = (int)bx + i;
        if (px < x + 2 || px >= x + fw - 2) continue;
        double a = 0.5 - 0.5 * cos(2 * M_PI * i / 60.0);
        for (int j = y + 2; j < y + h - 2; j++) blend(px, j, 0xFFFFFF, 0.25 * a);
      }
    }
  } else {
    double bx = x + fmod(t * 160.0, w + 140.0) - 140.0;
    for (int i = 0; i < 140; i++) {
      int px = (int)bx + i;
      if (px < x + 3 || px >= x + w - 3) continue;
      double a = 0.5 - 0.5 * cos(2 * M_PI * i / 140.0);
      for (int j = y + 3; j < y + h - 3; j++) blend(px, j, col, 0.75 * a);
    }
  }
}

static void pill(const char *s, int x_right, int cy, int col, double pulse) { /* header status, right-aligned */
  const StfFont *f = font(16, 1);
  int w = tw(f, s, 1) + 46, h = 34, x = x_right - w, y = cy - h / 2;
  rrect(x, y, w, h, 16, col, 0.14);
  rrect_line(x, y, w, h, 16, col, 0.6);
  disc(x + 17, cy, 8.0, col, 0.14 * pulse);
  disc(x + 17, cy, 4.2, col, 0.45 + 0.55 * pulse);
  text(f, s, x + 31, cy - f->cap / 2, mix(C_TEXT, col, 0.2), 1.0, 1);
}

#define HEAD_H 70
static void header(const char *chip, int chip_col, double pulse) {
  for (int y = 0; y < PH; y++) { /* background: plain vertical gradient (the scan lines of before 2026-12-08 made */
    int c = mix(C_BG2, C_BG, (double)y / PH); /* a moire pattern behind the text at a distance) */
    uint32_t p = 0xFF000000u | (uint32_t)c;
    if (y < HEAD_H * SC) p = lmix(p, 0x0A1119, 0.85f); /* header band (= fill(0, 0, W, HEAD_H, 0x0A1119, 0.85)), */
    for (int x = 0; x < PW; x++) fb[y][x] = p;          /* blended once per row: the ground is one colour per row */
  }
  ring(M + 16, 35, 13.0, 2.2, C_CYAN, 0.9); /* emblem: an orbit with a satellite */
  disc(M + 16, 35, 4.2, C_CYAN, 1.0);
  disc(M + 25, 25.5, 3.0, C_TEXT, 1.0);
  const StfFont *ft = font(26, 1), *fs = font(15, 1);
  int x = M + 42 + text(ft, "ORBIT ROS", M + 42, 35 - ft->cap / 2, C_TEXT, 1.0, 1);
  fill(x + 14, 24, 1, 22, C_EDGE, 1.0);
  text(fs, "ROBOT OPERATIONS", x + 28, 35 - fs->cap / 2, C_SUB, 1.0, 3);
  pill(chip, W - M, 35, chip_col, pulse);
  hline(0, W, HEAD_H, C_EDGE, 1.0); /* separator with a cyan accent fading out */
  for (int i = 0; i < 220; i++) blend(M + i, HEAD_H, C_CYAN, 0.9 * (1.0 - i / 220.0));
  rrect_line(0, 0, W, H, 12, 0x22313F, 1.0);
}

#define FOOT_Y 448
static void footer(const char *left, const char *right) {
  const StfFont *f = font(15, 0);
  hline(M, W - M, FOOT_Y, C_EDGE, 0.9);
  char l[160], r[120];
  printable(r, sizeof r, right ? right : "");
  int rw = tw(f, r, 0);
  ellipsize(l, sizeof l, left ? left : "", f, W - 2 * M - rw - 24);
  text(f, l, M, FOOT_Y + 10, C_DIM, 1.0, 0);
  text(f, r, W - M - rw, FOOT_Y + 10, C_DIM, 1.0, 0);
}

/* word-wrapped paragraph, at most max_lines (the last one shortened with "..."); returns the number of lines drawn */
static int para(const char *s, int x, int cap_y, int px, int bold, int max_w, int max_lines, int col, double a) {
  const StfFont *f = font(px, bold);
  char buf[400], line[400];
  printable(buf, sizeof buf, s);
  int gap = (int)lround(f->px * 1.5), lines = 0;
  const char *p = buf;
  while (*p && lines < max_lines) {
    while (*p == ' ') p++;
    if (!*p) break;
    int best = -1, k = 0;
    for (; p[k]; k++) {
      if (p[k] != ' ') continue;
      memcpy(line, p, k);
      line[k] = 0;
      if (tw(f, line, 0) <= max_w) best = k;
      else break;
    }
    if (!p[k]) { /* the rest fits? */
      if (tw(f, p, 0) <= max_w) best = k;
    }
    if (lines == max_lines - 1 || best < 0) { /* last line (or one long word): ellipsize the rest */
      ellipsize(line, sizeof line, p, f, max_w);
      if (best >= 0 && !p[best]) copy_field(line, sizeof line, p);
      text(f, line, x, cap_y + lines * gap, col, a, 0);
      lines++;
      break;
    }
    memcpy(line, p, best);
    line[best] = 0;
    text(f, line, x, cap_y + lines * gap, col, a, 0);
    lines++;
    p += best;
  }
  return lines;
}

/* one line only: the largest size from px_max down to px_min that fits, else shortened with "..." at px_min */
static void fit1(const char *s, int x, int cap_y, int px_max, int px_min, int bold, int max_w, int col, double a) {
  char buf[256];
  printable(buf, sizeof buf, s);
  for (int px = px_max; px >= px_min; px--) {
    const StfFont *f = font(px, bold);
    if (f->px != px) continue;
    if (tw(f, buf, 0) <= max_w) {
      text(f, buf, x, cap_y + (font(px_max, bold)->cap - f->cap) / 2, col, a, 0);
      return;
    }
  }
  const StfFont *f = font(px_min, bold);
  char out[256];
  ellipsize(out, sizeof out, buf, f, max_w);
  text(f, out, x, cap_y + (font(px_max, bold)->cap - f->cap) / 2, col, a, 0);
}

/* label on the left, value right-aligned (bold), one row of a facts list */
static void kv_row(const char *k, const char *v, int x, int w, int cap_y, int vcol, int dot) {
  const StfFont *fk = font(17, 0), *fv = font(17, 1);
  text(fk, k, x, cap_y, C_SUB, 1.0, 0);
  char val[160];
  int kw = tw(fk, k, 0) + 24;
  ellipsize(val, sizeof val, v, fv, w - kw - (dot ? 16 : 0));
  int vw = tw(fv, val, 0);
  text(fv, val, x + w - vw, cap_y, vcol, 1.0, 0);
  if (dot) disc(x + w - vw - 11, cap_y + fv->cap / 2.0, 4.0, vcol, 1.0);
}

/* tool chips in rows; "+N more" when they do not all fit */
static void chips(const char *csv, int total, int x, int y, int w, int rows) {
  const StfFont *f = font(16, 1);
  char names[24][48];
  int n = 0;
  const char *p = csv;
  while (*p && n < 24) {
    int k = 0;
    while (p[k] && p[k] != ',' && k < 47) k++;
    memcpy(names[n], p, k);
    names[n][k] = 0;
    if (k) n++;
    p += k;
    while (*p && *p != ',') p++;
    if (*p == ',') p++;
  }
  const int ch = 30, gx = 10, gy = 8;
  int cx = x, row = 0, shown = 0;
  char more[32];
  for (int i = 0; i < n; i++) {
    int cw = tw(f, names[i], 0) + 26;
    int rest = total - (shown + 1);
    snprintf(more, sizeof more, "+%d more", rest > 0 ? rest : 0);
    int reserve = (row == rows - 1 && i < n - 1) ? tw(f, more, 0) + 26 + gx : 0;
    if (cx + cw + reserve > x + w) {
      if (row == rows - 1) break;
      row++;
      cx = x;
    }
    int cy = y + row * (ch + gy);
    rrect(cx, cy, cw, ch, ch / 2, C_CYAN, 0.10);
    rrect_line(cx, cy, cw, ch, ch / 2, C_CYAN, 0.45);
    text(f, names[i], cx + 13, cy + ch / 2 - f->cap / 2, C_TEXT, 1.0, 0);
    cx += cw + gx;
    shown++;
  }
  if (total > shown) {
    snprintf(more, sizeof more, "+%d more", total - shown);
    int cw = tw(f, more, 0) + 26, cy = y + row * (ch + gy);
    if (cx + cw > x + w && row < rows - 1) {
      row++;
      cx = x;
      cy = y + row * (ch + gy);
    }
    rrect_line(cx, cy, cw, ch, ch / 2, C_SUB, 0.5);
    text(f, more, cx + 13, cy + ch / 2 - f->cap / 2, C_SUB, 1.0, 0);
  }
}

static void duration(char *out, size_t n, double s) {
  if (s < 0) s = 0;
  if (s < 60) snprintf(out, n, "%.1f s", s);
  else snprintf(out, n, "%d min %02d s", (int)(s / 60), (int)s % 60);
}

/* bottom strip: battery icon | percentage | note | right-aligned facts */
static void battery_strip(int y, int h, double pct, const char *note, const char *facts, double t, int charging) {
  card(M, y, W - 2 * M, h, charging ? C_CYAN : C_DIM, 0.8);
  int x = M + 20;
  battery(x, y + (h - 28) / 2, 72, 28, pct, level_colour(pct), t, charging);
  x += 72 + 16;
  char num[16];
  snprintf(num, sizeof num, "%.0f%%", pct < 0 ? 0 : pct);
  const StfFont *f = font(28, 1);
  int nw = tw(f, "100%", 0);
  text(f, num, x, y + h / 2 - f->cap / 2, C_TEXT, 1.0, 0);
  x += nw + 16;
  fill(x, y + 16, 1, h - 32, C_EDGE, 1.0);
  x += 18;
  const StfFont *ff = font(15, 1);
  int fw = facts && *facts ? tw(ff, facts, 0) : 0;
  if (fw) text(ff, facts, W - M - 20 - fw, y + h / 2 - ff->cap / 2, C_SUB, 1.0, 0);
  fit_vc(note, x, y, h, 18, 15, 0, W - M - 20 - x - (fw ? fw + 20 : 0), C_SUB, 1.0, 0);
}

static double fade_in(double age) { return age < 0.45 ? age / 0.45 : 1.0; }

/* ================================================================== screens */
#define TOP_Y 86
static void screen_waiting(const State *st, const char *chip, const char *title, const char *body, double fa) {
  header(chip, C_SUB, 0.0);
  const int cw = W - 2 * M;
  card(M, TOP_Y, cw, 250, C_SUB, 0.7);
  label("ORBIT SESSION", M + 24, TOP_Y + 24);
  fit(title, W / 2, TOP_Y + 74, 32, 20, 1, cw - 60, C_TEXT, fa, 1);
  para(body, M + 48, TOP_Y + 134, 18, 0, cw - 96, 4, C_SUB, fa);
  if (st->reg[0]) {
    card(M, 350, cw, 86, C_DIM, 0.6);
    label("REGRESSION TESTS", M + 24, 370);
    char line[160];
    snprintf(line, sizeof line, "Latest full run%s%s: %s", st->regt[0] ? " " : "", st->regt, st->reg);
    fit(line, M + 24, 400, 18, 15, 1, cw - 48, strstr(st->reg, "failed") ? C_AMBER : C_TEXT, 1.0, 0);
  }
  footer("ORBIT ROS home station", st->pct >= 0 ? "last battery reading shown when a session reports it" : "");
}

static void screen_fault(const State *st, double t, double fa, double pct, const char *kind, double link_age) {
  double pulse = 0.5 - 0.5 * cos(2 * M_PI * t / 2.0);
  header("FAULT", C_RED, pulse);
  const int cw = W - 2 * M;
  const char *title, *what, *todo;
  char buf[320];
  if (!strcmp(kind, "link")) {
    title = "DOCK SERVICE NOT RESPONDING";
    snprintf(buf, sizeof buf,
             "No state update from the ORBIT session for %.0f s while the simulation keeps running. The MCP server has "
             "stopped or lost its Webots connection without closing normally.", link_age);
    what = buf;
    todo = "Restart the MCP server (START_STOP_ORBIT.ps1 -Mode server). The values below are the last ones received.";
  } else if (!strcmp(kind, "fallen")) {
    title = "ROBOT FALLEN";
    what = "The robot is not upright: its measured orientation shows it lying down. Charging and new motions are "
           "blocked until it stands again.";
    todo = "Call stand_up, or load_scene to restart the scene.";
  } else {
    title = "DOCK SERVICE ERROR";
    snprintf(buf, sizeof buf, "The home-dock service reported an exception: %s",
             st->result[0] ? st->result : "(no detail given)");
    what = buf;
    todo = "The dock retries on its own and clears this when it works again. If it stays, restart the MCP server.";
  }
  fit1(title, M + 4, TOP_Y + 4, 32, 20, 1, cw - 8, C_RED, fa);
  card(M, TOP_Y + 48, cw, 126, C_RED, 1.0);
  rrect_line(M, TOP_Y + 48, cw, 126, 10, C_RED, 0.55 + 0.35 * pulse); /* pulsing red edge, no blur halo */
  label("WHAT HAPPENED", M + 24, TOP_Y + 68);
  para(what, M + 24, TOP_Y + 94, 17, 0, cw - 48, 3, C_TEXT, fa);
  card(M, TOP_Y + 184, cw, 102, C_AMBER, 0.8);
  label("WHAT TO DO", M + 24, TOP_Y + 204);
  para(todo, M + 24, TOP_Y + 230, 17, 0, cw - 48, 2, C_SUB, fa);
  battery_strip(382, 56, pct, "Charging suspended until the fault clears.",
                !strcmp(kind, "link") ? "LAST KNOWN VALUE" : "", t, 0);
  char l[64];
  snprintf(l, sizeof l, st->port[0] ? "Webots controller port %s" : "ORBIT ROS home station", st->port);
  footer(l, "shown only while the fault is measured");
}

static void screen_overview(const State *st, double t, double fa, const char *ph, double pct, double link_age) {
  double pulse = 0.5 - 0.5 * cos(2 * M_PI * t / 2.0);
  int charging = !strcmp(ph, "charging"), full = !strcmp(ph, "full"), docked = charging || full;
  int acc = full ? C_GREEN : (charging ? C_CYAN : C_SUB);
  header(full ? "DOCKED - FULL" : (charging ? "DOCKED - CHARGING" : "STANDBY"), acc, docked ? (full ? 1.0 : pulse) : 0.0);
  /* power */
  const int pw = 300, ph_ = 224;
  card(M, TOP_Y, pw, ph_, acc, 0.9);
  label("POWER", M + 22, TOP_Y + 22);
  char num[16];
  snprintf(num, sizeof num, "%.0f%%", pct);
  const StfFont *big = font_any(76, 1, 1);
  if (tw(big, num, 0) > pw - 44) big = font_any(64, 1, 1);
  text(big, num, M + 22, TOP_Y + 52, full ? C_GREEN : C_TEXT, fa, 0);
  const StfFont *fs = font(17, 1);
  if (full) text(fs, "FULLY CHARGED", M + 22, TOP_Y + 52 + big->cap + 20, C_GREEN, fa, 2);
  else if (charging) text(fs, "CHARGING", M + 22, TOP_Y + 52 + big->cap + 20, mix(0x2A9FC4, 0x8BE8FF, pulse), 1.0, 2);
  else text(fs, "ON BATTERY", M + 22, TOP_Y + 52 + big->cap + 20, C_SUB, fa, 2);
  char sub[64];
  if (charging && st->eta > 0) {
    char d[32];
    duration(d, sizeof d, st->eta);
    snprintf(sub, sizeof sub, "%s to full", d);
  } else copy_field(sub, sizeof sub, docked ? "Docked and aligned" : "Not on the charging ring");
  text(font(17, 0), sub, M + 22, TOP_Y + 52 + big->cap + 44, C_SUB, fa, 0);
  battery(M + 22, TOP_Y + ph_ - 50, pw - 44, 30, pct, full ? C_GREEN : level_colour(pct), t, charging);
  /* system */
  int sx = M + pw + 14, sw = W - M - sx;
  card(sx, TOP_Y, sw, ph_, C_CYAN, 0.7);
  label("SYSTEM STATUS", sx + 22, TOP_Y + 22);
  int rx = sx + 22, rw = sw - 44, ry = TOP_Y + 56, step = 29;
  char v[160];
  if (docked) copy_field(v, sizeof v, "On the dock, aligned");
  else if (st->room[0]) snprintf(v, sizeof v, "Off the dock, %s", st->room);
  else copy_field(v, sizeof v, "Off the dock");
  kv_row("Robot", v, rx, rw, ry, C_TEXT, 0);
  if (st->has_hb) snprintf(v, sizeof v, "Online");
  else copy_field(v, sizeof v, "No heartbeat yet");
  kv_row("Dock link", v, rx, rw, ry + step, st->has_hb && link_age < LINK_STALE_S ? C_GREEN : C_AMBER, 1);
  if (st->nt) snprintf(v, sizeof v, "%d %s", st->nt, !strcmp(st->src, "mcp") ? "via MCP server" : "session tools");
  else copy_field(v, sizeof v, "not reported");
  kv_row("Tools", v, rx, rw, ry + 2 * step, C_TEXT, 0);
  kv_row("Last command", st->last[0] ? st->last : "none yet", rx, rw, ry + 3 * step,
         strstr(st->last, ": ok") ? C_GREEN : (st->last[0] ? C_AMBER : C_SUB), 0);
  kv_row("Regression", st->reg[0] ? st->reg : "not reported", rx, rw, ry + 4 * step,
         !st->reg[0] || strstr(st->reg, "no full") ? C_SUB : (strstr(st->reg, "failed") ? C_AMBER : C_GREEN), 0);
  kv_row("Test run", st->regt[0] ? st->regt : "-", rx, rw, ry + 5 * step, C_SUB, 0);
  /* tools */
  int ty = TOP_Y + ph_ + 12;
  card(M, ty, W - 2 * M, FOOT_Y - 10 - ty, C_CYAN, 0.7);
  label("AVAILABLE MCP TOOLS", M + 22, ty + 20);
  if (st->nt) {
    snprintf(v, sizeof v, "%d TOTAL", st->nt);
    label_right(v, W - M - 22, ty + 20, C_LABEL);
  }
  if (st->tl[0]) chips(st->tl, st->nt, M + 22, ty + 42, W - 2 * M - 44, 2);
  else fit("The session has not reported its tools yet.", M + 22, ty + 56, 17, 15, 0, W - 2 * M - 44, C_SUB, 1.0, 0);
  char l[64];
  snprintf(l, sizeof l, st->port[0] ? "Webots controller port %s" : "ORBIT ROS home station", st->port);
  footer(l, docked ? (full ? "ready for the next command" : "charging on the ring") : "waiting for a command");
}

static void screen_command(const State *st, double t, double fa, const char *ph, double pct) {
  double pulse = 0.5 - 0.5 * cos(2 * M_PI * t / 2.0);
  int ret = !strcmp(ph, "returning"), rec = !strcmp(ph, "task_received");
  int acc = ret ? C_AMBER : C_CYAN;
  header(ret ? "RETURNING" : (rec ? "COMMAND RECEIVED" : "EXECUTING"), acc, pulse);
  const int cw = W - 2 * M;
  card(M, TOP_Y, cw, 148, acc, 1.0);
  rrect_line(M, TOP_Y, cw, 148, 10, acc, 0.45 + 0.35 * pulse); /* pulsing accent edge, no blur halo */
  label(ret ? "RETURNING TO THE STATION" : "CURRENT COMMAND", M + 22, TOP_Y + 22);
  if (st->has_t0 && !ret) {
    char d[32], e[48];
    duration(d, sizeof d, t - st->t0);
    snprintf(e, sizeof e, "ELAPSED %s", d);
    label_right(e, W - M - 22, TOP_Y + 22, C_SUB);
  }
  const char *tool = ret ? "go_to_station" : (st->task[0] ? st->task : "(unnamed command)");
  fit1(tool, M + 22, TOP_Y + 56, 36, 20, 1, cw - 44, acc, fa);
  char a[200];
  if (ret) copy_field(a, sizeof a, "idle return: walking back to the charging ring");
  else snprintf(a, sizeof a, "%s", st->args[0] ? st->args : "no arguments");
  fit1(a, M + 22, TOP_Y + 110, 18, 15, 0, cw - 44, C_SUB, fa);
  /* progress */
  int py = TOP_Y + 160;
  card(M, py, cw, 112, acc, 0.8);
  label("PROGRESS", M + 22, py + 20);
  char right[48];
  if (st->has_prog) snprintf(right, sizeof right, "%.0f %%", st->prog * 100.0);
  else copy_field(right, sizeof right, "LIVE");
  label_right(right, W - M - 22, py + 20, st->has_prog ? C_TEXT : C_SUB);
  progress_bar(M + 22, py + 46, cw - 44, 16, st->has_prog ? st->prog : -1.0, acc, t);
  const char *pl = st->pl[0] ? st->pl : (rec ? "accepted, starting" : "running (no measurable progress for this command)");
  fit1(pl, M + 22, py + 80, 18, 15, 1, cw - 44, C_TEXT, 1.0);
  /* battery and facts */
  char facts[96] = "";
  if (st->has_mo) snprintf(facts, sizeof facts, "MOTIONS %d", st->mo);
  if (st->room[0]) {
    size_t n = strlen(facts);
    snprintf(facts + n, sizeof facts - n, "%sROOM %s", n ? "   |   " : "", st->room);
  }
  battery_strip(py + 124, 70, pct, rec ? "Still on the charger: charging continues until the robot leaves the ring."
                                       : (ret ? "Not charging: on the way back to the station." : "Not charging: robot deployed."),
                facts, t, rec);
  char l[64];
  snprintf(l, sizeof l, st->port[0] ? "Webots controller port %s" : "ORBIT ROS home station", st->port);
  footer(l, "values from the running command");
}

static void screen_result(const State *st, double t, double fa, double pct, double age) {
  const char *res = st->result[0] ? st->result : "unknown";
  int ok = !strcmp(res, "ok"), bad = !strcmp(res, "failed") || !strcmp(res, "error");
  int acc = ok ? C_GREEN : (bad ? C_RED : C_AMBER);
  char word[32];
  if (ok) copy_field(word, sizeof word, "COMPLETED");
  else {
    size_t k = 0;
    for (; res[k] && k + 1 < sizeof word; k++) word[k] = (res[k] >= 'a' && res[k] <= 'z') ? res[k] - 32 : res[k];
    word[k] = 0;
  }
  header(ok ? "COMPLETED" : "ENDED", acc, 1.0);
  const int cw = W - 2 * M;
  card(M, TOP_Y, cw, 128, acc, 1.0);
  label("LAST COMMAND RESULT", M + 22, TOP_Y + 22);
  if (st->has_rdur) {
    char d[32], e[48];
    duration(d, sizeof d, st->rdur);
    snprintf(e, sizeof e, "TOOK %s", d);
    label_right(e, W - M - 22, TOP_Y + 22, C_SUB);
  }
  fit1(word, M + 22, TOP_Y + 48, 40, 24, 1, cw - 44, acc, fa);
  char line[220];
  snprintf(line, sizeof line, "%s%s%s", st->rtool[0] ? st->rtool : (st->task[0] ? st->task : "(unnamed command)"),
           st->rargs[0] ? "   " : "", st->rargs);
  fit1(line, M + 22, TOP_Y + 94, 20, 15, 1, cw - 44, C_TEXT, fa);
  int my = TOP_Y + 140;
  card(M, my, cw, 100, acc, 0.6);
  label("RESULT MESSAGE", M + 22, my + 20);
  para(st->rmsg[0] ? st->rmsg : "The tool returned no message.", M + 22, my + 46, 17, 0, cw - 44, 2,
       st->rmsg[0] ? C_TEXT : C_SUB, fa);
  int ry = my + 112;
  card(M, ry, cw, FOOT_Y - 10 - ry, C_CYAN, 0.6);
  label("REGRESSION TESTS", M + 22, ry + 20);
  if (st->regt[0]) label_right(st->regt, W - M - 22, ry + 20, C_SUB);
  snprintf(line, sizeof line, "Latest full run: %s", st->reg[0] ? st->reg : "not reported");
  fit1(line, M + 22, ry + 46, 18, 15, 1, cw - 44,
      !st->reg[0] || strstr(st->reg, "no full") ? C_SUB : (strstr(st->reg, "failed") ? C_AMBER : C_GREEN), 1.0);
  fit1(st->regtool[0] ? st->regtool : "no tool-specific tests reported", M + 22, ry + 72, 16, 15, 0, cw - 44, C_SUB, 1.0);
  char left[64], right[64];
  snprintf(left, sizeof left, "Battery %.0f %%, not charging", pct < 0 ? 0 : pct);
  int left_s = (int)ceil(15.0 - age);
  snprintf(right, sizeof right, "overview in %d s", left_s > 0 ? left_s : 0);
  footer(left, right);
}

static void compose(const State *st, double t, double age, const char *ph, double pct, double link_age) {
  double fa = fade_in(age);
  if (*ph && strcmp(ph, "closed") && link_age > LINK_STALE_S) {
    screen_fault(st, t, 1.0, pct, "link", link_age);
    return;
  }
  if (!*ph) {
    screen_waiting(st, "WAITING", "WAITING FOR AN ORBIT SESSION",
                   "No ORBIT session has connected to this simulation yet. Start the MCP server "
                   "(START_STOP_ORBIT.ps1 -Mode server) and the battery, commands and test results appear here.",
                   fa);
    return;
  }
  if (!strcmp(ph, "closed")) {
    char body[200];
    snprintf(body, sizeof body,
             "The ORBIT session ended normally. Last battery reading %.0f %%. The dashboard returns when the MCP server "
             "starts again.", pct < 0 ? 0 : pct);
    screen_waiting(st, "SESSION CLOSED", "SESSION CLOSED", body, fa);
    return;
  }
  if (!strcmp(ph, "error")) {
    screen_fault(st, t, fa, pct, st->ek[0] ? st->ek : (strstr(st->result, "fallen") ? "fallen" : "service"), link_age);
    return;
  }
  if (!strcmp(ph, "task_received") || !strcmp(ph, "deployed") || !strcmp(ph, "returning")) {
    screen_command(st, t, fa, ph, pct);
    return;
  }
  if (!strcmp(ph, "task_done")) {
    screen_result(st, t, fa, pct, age);
    return;
  }
  screen_overview(st, t, fa, ph, pct, link_age); /* charging, full, standby */
}

/* ================================================================== send the changed bands */
/* Webots treats the Display texture on the emissive map as linear and gamma-encodes it again for the screen, so the
 * designed sRGB colours came out washed out in the 3D view (card 0E1822 rendered as 4D5A66, measured 2026-12-05).
 * The pixels are therefore linearised (v^gamma, default 2.2) before they are sent; ORBIT_STATION_GAMMA=1 turns this
 * off (the Display overlay then shows the design colours, the 3D screen is washed out). */
static float lin_lut[256]; /* design value -> value sent to the Display (0..255, linearised) */
static unsigned char sent_lut[256]; /* the same, rounded */
static void init_gamma(void) {
  const char *g = getenv("ORBIT_STATION_GAMMA");
  double gm = g ? atof(g) : 2.2;
  if (gm < 0.5 || gm > 3.0) gm = 2.2;
  for (int v = 0; v < 256; v++) {
    lin_lut[v] = (float)(255.0 * pow(v / 255.0, gm));
    sent_lut[v] = (unsigned char)lroundf(lin_lut[v]);
  }
}
static uint32_t shown_fb[PH][PW]; /* what the Display holds (design colours) */
static uint32_t band_buf[PW * BAND];
static int first_frame = 1;
static void flush(WbDeviceTag d) { /* the frame buffer is the Display, pixel for pixel: send the changed bands */
  for (int b = 0; b < PH; b += BAND) {
    int bh = b + BAND <= PH ? BAND : PH - b;
    int x0 = PW, x1 = -1;
    for (int y = b; y < b + bh; y++)
      for (int x = 0; x < PW; x++)
        if (first_frame || fb[y][x] != shown_fb[y][x]) {
          if (x < x0) x0 = x;
          if (x > x1) x1 = x;
        }
    if (x1 < 0) continue;
    int w = x1 - x0 + 1;
    for (int y = 0; y < bh; y++) {
      for (int x = 0; x < w; x++) {
        uint32_t p = fb[b + y][x0 + x];
        band_buf[y * w + x] = 0xFF000000u | ((uint32_t)sent_lut[(p >> 16) & 255] << 16) |
                              ((uint32_t)sent_lut[(p >> 8) & 255] << 8) | sent_lut[p & 255];
      }
      memcpy(&shown_fb[b + y][x0], &fb[b + y][x0], (size_t)w * 4);
    }
    WbImageRef img = wb_display_image_new(d, w, bh, band_buf, WB_IMAGE_BGRA);
    if (img) {
      wb_display_image_paste(d, img, x0, b, false);
      wb_display_image_delete(d, img);
    }
  }
  first_frame = 0;
}

/* ================================================================== self-test states */
static const char *TEST_STATES[] = {
  "",
  "closed|63.0||||hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC",
  "standby|78.0||||hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC|tl=go_to_room,go_to_table,go_to_object,transfer_chocolate_box,clean_room,clean_house,patrol_rooms,tour_house,go_to_station,look,detect_objects,describe_view,dock_status,run_plan,stop_robot|room=living_room|last=look: ok",
  "charging|5.0|1100|||hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC|tl=go_to_room,go_to_table,go_to_object,transfer_chocolate_box,clean_room,clean_house,patrol_rooms,tour_house,go_to_station,look,detect_objects,describe_view,dock_status,run_plan,stop_robot|last=go_to_station: ok",
  "charging|62.0|95|||hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC|tl=go_to_room,go_to_table,go_to_object,transfer_chocolate_box,clean_room,clean_house,patrol_rooms,tour_house,go_to_station,look,detect_objects,describe_view,dock_status,run_plan,stop_robot|last=go_to_room: ok",
  "full|100.0||||hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC|tl=go_to_room,go_to_table,go_to_object,transfer_chocolate_box,clean_room,clean_house,patrol_rooms,tour_house,go_to_station,look,detect_objects,describe_view,dock_status,run_plan,stop_robot|last=clean_room: ok",
  "task_received|80.0|50|go_to_room||hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC|args=room=kitchen|t0=0|pl=accepted",
  "deployed|79.0||go_to_room||hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC|args=room=kitchen|t0=0|prog=0.48|pl=to kitchen: 1.9 m left|mo=6|room=living_room",
  "deployed|33.0||transfer_chocolate_box||hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC|args=colour=red, from_table=1, to_table=3|t0=0|prog=0.6|pl=plan step 3 of 5: pick_up|mo=31|room=kitchen",
  "deployed|41.0||clean_house_room_by_room_including_corners_and_verify_cleaning_coverage_report||hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC|t0=0|pl=cleaning: 214 cells covered|mo=88|room=bedroom",
  "deployed|55.0||wave||hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC|t0=0|mo=1|room=living_room",
  "returning|18.0||||hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC|room=bathroom",
  "task_done|78.0||go_to_room|ok|hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC|rtool=go_to_room|rargs=room=kitchen|rmsg=reached the kitchen (0.06 m from the goal)|rdur=24.6|regtool=go_to_room: 9 tests, all passed",
  "task_done|41.0||clean_house|failed|hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC|rtool=clean_house|rmsg=path blocked by an obstacle near the sofa; 63 % of the reachable floor covered before the stop, coverage below the required 90 %|rdur=312.4|regtool=clean_house: 4 tests, all passed",
  "task_done|60.0||walk_forward|vetoed|hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC|rtool=walk_forward|rargs=steps=3|rmsg=the safety guard stopped the step: wall 0.2 m ahead|rdur=0.4|regtool=no test names walk_forward",
  "error|64.0|||robot fallen|hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC|ek=fallen",
  "error|31.0|||after_call: ConnectionResetError: the Webots connection was reset by the simulator|hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC|ek=service",
  "standby|70.0||||hb=10|port=21235|nt=65|src=mcp|reg=591/591 passed|regt=06 Dec 07:29 UTC|age=12",
};
#define N_TEST ((int)(sizeof TEST_STATES / sizeof TEST_STATES[0]))

int main(void) {
  wb_robot_init();
  init_gamma();
  init_srgb();
  WbDeviceTag display = wb_robot_get_device("station display");
  for (int k = 0; k < N_SEG; k++) {
    char def[16];
    snprintf(def, sizeof def, "ST_LED_%d", k);
    WbNodeRef n = wb_supervisor_node_get_from_def(def);
    seg_field[k] = n ? wb_supervisor_node_get_field(n, "emissiveColor") : NULL;
  }
  for (int k = 0; k < N_OUT; k++) {
    char def[16];
    snprintf(def, sizeof def, "ST_OLED_%d", k);
    WbNodeRef n = wb_supervisor_node_get_from_def(def);
    oseg_field[k] = n ? wb_supervisor_node_get_field(n, "emissiveColor") : NULL;
  }
  for (int k = 0; k < N_IN; k++) {
    char def[16];
    snprintf(def, sizeof def, "ST_ILED_%d", k);
    WbNodeRef n = wb_supervisor_node_get_from_def(def);
    iseg_field[k] = n ? wb_supervisor_node_get_field(n, "emissiveColor") : NULL;
  }
  static const char *EXTRA_DEF[N_EXTRA] = {"ST_HALO", "ST_ACCENT", "ST_BACK_LED", "ST_RIM", "ST_CORE"};
  for (int k = 0; k < N_EXTRA; k++) {
    WbNodeRef n = wb_supervisor_node_get_from_def(EXTRA_DEF[k]);
    extra_field[k] = n ? wb_supervisor_node_get_field(n, "emissiveColor") : NULL;
  }
  WbNodeRef light = wb_supervisor_node_get_from_def("ST_RING_LIGHT");
  light_int = light ? wb_supervisor_node_get_field(light, "intensity") : NULL;
  light_col = light ? wb_supervisor_node_get_field(light, "color") : NULL;
  WbFieldRef custom = wb_supervisor_node_get_field(wb_supervisor_node_get_self(), "customData");
  const char *selftest = getenv("ORBIT_STATION_SELFTEST");
  const char *hb_path = getenv("ORBIT_STATION_LOG");

  State st;
  char shown[24] = "#", expired_key[700] = "";
  double shown_since = 0.0, last_draw = -1.0, shown_pct = -1.0, last_hb = -1.0, last_light = -1.0;
  double last_ring[N_SEG][3], last_out[N_OUT][3], last_in[N_IN][3], last_ex[N_EXTRA][3];
  for (int k = 0; k < N_SEG; k++) last_ring[k][0] = last_ring[k][1] = last_ring[k][2] = -1.0;
  for (int k = 0; k < N_OUT; k++) last_out[k][0] = last_out[k][1] = last_out[k][2] = -1.0;
  for (int k = 0; k < N_IN; k++) last_in[k][0] = last_in[k][1] = last_in[k][2] = -1.0;
  for (int k = 0; k < N_EXTRA; k++) last_ex[k][0] = last_ex[k][1] = last_ex[k][2] = -1.0;
  const double k_ease = 1.0 - exp(-(STEP / 1000.0) / 0.25);
  double tgt[N_SEG][3], otgt[N_OUT][3], itgt[N_IN][3], etgt[N_EXTRA][3];
  int test_i = -1, saved = -1;
  char custom_buf[2048] = "", seen_buf[2048] = "";
  double seen_t = 0.0, draw_sum = 0.0, draw_max = 0.0; /* compose + send time per frame (heartbeat log) */
  int draw_n = 0;
  while (wb_robot_step(STEP) != -1) {
    double t = wb_robot_get_time();
    if (selftest) {
      test_i = ((int)(t / 2.5)) % N_TEST;
      parse(TEST_STATES[test_i], &st);
    } else {
      copy_field(custom_buf, sizeof custom_buf, custom ? wb_supervisor_field_get_sf_string(custom) : "");
      parse(custom_buf, &st);
      if (strcmp(custom_buf, seen_buf)) { /* the session wrote a new state (its heartbeat changes every second) */
        copy_field(seen_buf, sizeof seen_buf, custom_buf);
        seen_t = t;
      }
    }
    /* Simulated time only runs while the ORBIT session steps it (it is the synchronised extern controller); when its
     * process ends without closing, Webots runs on alone and the heartbeat stops: that, and only that, is a link fault. */
    double link_age = selftest ? (st.has_age ? st.age : 0.0) : (st.has_hb ? t - seen_t : 0.0);
    /* The dock keeps reporting "task_done" until the robot docks again; the result screen is shown for 15 s, then the
     * overview. That result (tool, status, duration) is not shown again (before 2026-12-06 the screen flipped back to
     * the result after one frame of standby). */
    char done_key[700];
    snprintf(done_key, sizeof done_key, "%s|%s|%s|%.1f", st.rtool, st.task, st.result, st.rdur);
    const char *eff = (!strcmp(st.phase, "task_done") && !strcmp(done_key, expired_key)) ? "standby" : st.phase;
    /* the battery stays readable for at least 1.5 s after a task arrives, even if the robot leaves sooner */
    if (strcmp(shown, eff)) {
      int hold = !selftest && !strcmp(shown, "task_received") && t - shown_since < 1.5;
      if (!hold) {
        copy_field(shown, sizeof shown, eff);
        shown_since = t;
      }
    }
    if (!selftest && !strcmp(shown, "task_done") && t - shown_since > 15.0) {
      copy_field(expired_key, sizeof expired_key, done_key);
      copy_field(shown, sizeof shown, "standby");
      shown_since = t;
    }
    /* the shown percentage glides to the measured one (no jumps when a new value arrives) */
    double target_pct = st.pct < 0 ? 0 : st.pct;
    if (shown_pct < 0 || selftest || fabs(target_pct - shown_pct) > 30) shown_pct = target_pct;
    else shown_pct += (target_pct - shown_pct) * k_ease;

    ring_targets(&st, t, t - shown_since, tgt, otgt, itgt, etgt);
    double sum[3] = {0, 0, 0}; /* area-weighted mean colour for the glow light */
    for (int k = 0; k < N_SEG; k++) drive(seg[k], tgt[k], last_ring[k], seg_field[k], k_ease, sum, 1.0 / N_SEG);
    for (int k = 0; k < N_OUT; k++) drive(oseg[k], otgt[k], last_out[k], oseg_field[k], k_ease, sum, 1.4 / N_OUT);
    for (int k = 0; k < N_IN; k++) drive(iseg[k], itgt[k], last_in[k], iseg_field[k], k_ease, sum, 0.4 / N_IN);
    drive(extra[0], etgt[0], last_ex[0], extra_field[0], k_ease, sum, 0.8);
    drive(extra[1], etgt[1], last_ex[1], extra_field[1], k_ease, sum, 0.0);
    drive(extra[2], etgt[2], last_ex[2], extra_field[2], k_ease, sum, 0.0);
    drive(extra[3], etgt[3], last_ex[3], extra_field[3], k_ease, sum, 0.0);
    drive(extra[4], etgt[4], last_ex[4], extra_field[4], k_ease, sum, 0.0);
    if (light_int) {
      double mean = (sum[0] + sum[1] + sum[2]) / (3.0 * 3.6); /* weights above add up to 3.6 */
      double inten = fmin(0.8, 1.6 * mean);
      if (fabs(inten - last_light) > 0.004) {
        wb_supervisor_field_set_sf_float(light_int, inten);
        double mx = fmax(sum[0], fmax(sum[1], sum[2]));
        if (mx > 1e-3 && light_col) {
          double col[3] = {sum[0] / mx, sum[1] / mx, sum[2] / mx};
          wb_supervisor_field_set_sf_color(light_col, col);
        }
        last_light = inten;
      }
    }
    if (display && t - last_draw >= 0.1) {
      clock_t c0 = clock();
      compose(&st, t, t - shown_since, shown, shown_pct, link_age);
      flush(display);
      double ms = 1000.0 * (double)(clock() - c0) / CLOCKS_PER_SEC;
      draw_sum += ms, draw_n++;
      if (ms > draw_max) draw_max = ms;
      last_draw = t;
      if (selftest && test_i != saved && t - shown_since > 1.2) { /* self-test: save each screen from the Display */
        char path[512];
        snprintf(path, sizeof path, "%s/station_%02d.png", selftest, test_i);
        WbImageRef img = wb_display_image_copy(display, 0, 0, PW, PH);
        if (img) {
          wb_display_image_save(display, img, path);
          wb_display_image_delete(display, img);
        }
        saved = test_i;
      }
    }
    if (hb_path && t - last_hb >= 1.0) {
      FILE *hf = fopen(hb_path, "a");
      if (hf) {
        fprintf(hf, "t=%.1f phase=%s draw_ms_mean=%.1f draw_ms_max=%.1f frames=%d\n", t, shown,
                draw_n ? draw_sum / draw_n : 0.0, draw_max, draw_n);
        fclose(hf);
      }
      draw_sum = draw_max = 0.0, draw_n = 0;
      last_hb = t;
    }
  }
  wb_robot_cleanup();
  return 0;
}
