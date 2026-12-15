/* Offline renderer for the home-station monitor (webots/controllers/orbit_station/orbit_station.c), no Webots needed.
 *
 * Builds the controller's real drawing code with stub Webots functions, composes every self-test state
 * (TEST_STATES) and writes for each: <out>/screen_<nn>.ppm (the frame buffer in design colours, device pixels) and one
 * line of <out>/report.txt: the compose time and every drawn string's ink box. tools/station_render/check_station.py
 * builds and runs it and checks the boxes (inside the screen, no two strings overlapping).
 *
 *   gcc -O2 -I"<WEBOTS_HOME>/include/controller/c" station_render_offline.c -o station_render_offline.exe -lm
 *   station_render_offline.exe <out_dir>
 */
#include <stdio.h>
#include <time.h>
typedef struct { const char *s; int x0, y0, x1, y1; } InkBox;
static InkBox ink[400];
static int n_ink = 0;
static char ink_text[400][96];
#define TEXT_HOOK(s, x0, y0, x1, y1)                                                                      \
  do {                                                                                                    \
    if (n_ink < 400) {                                                                                    \
      snprintf(ink_text[n_ink], sizeof ink_text[n_ink], "%s", s);                                         \
      ink[n_ink] = (InkBox){ink_text[n_ink], x0, y0, x1, y1};                                             \
      n_ink++;                                                                                            \
    }                                                                                                     \
  } while (0)
static int cards[40][4], n_card = 0;
#define CARD_HOOK(x0, y0, x1, y1)                                                                         \
  do {                                                                                                    \
    if (n_card < 40) {                                                                                    \
      cards[n_card][0] = x0, cards[n_card][1] = y0, cards[n_card][2] = x1, cards[n_card][3] = y1;         \
      n_card++;                                                                                           \
    }                                                                                                     \
  } while (0)
#define main station_controller_main
#include "../../webots/controllers/orbit_station/orbit_station.c"
#undef main

/* stubs: the offline build never talks to Webots */
#undef wb_robot_init
#undef wb_robot_step
int wb_robot_init(void) { return 0; }
int wb_robot_init_msvc(void) { return 0; }
int wb_robot_step(int d) { (void)d; return -1; }
void wb_robot_cleanup(void) {}
double wb_robot_get_time(void) { return 0; }
WbDeviceTag wb_robot_get_device(const char *n) { (void)n; return 0; }
WbNodeRef wb_supervisor_node_get_self(void) { return NULL; }
WbNodeRef wb_supervisor_node_get_from_def(const char *d) { (void)d; return NULL; }
WbFieldRef wb_supervisor_node_get_field(WbNodeRef n, const char *f) { (void)n; (void)f; return NULL; }
const char *wb_supervisor_field_get_sf_string(WbFieldRef f) { (void)f; return ""; }
void wb_supervisor_field_set_sf_float(WbFieldRef f, double v) { (void)f; (void)v; }
void wb_supervisor_field_set_sf_color(WbFieldRef f, const double v[3]) { (void)f; (void)v; }
WbImageRef wb_display_image_new(WbDeviceTag t, int w, int h, const void *d, int f) { (void)t; (void)w; (void)h; (void)d; (void)f; return NULL; }
WbImageRef wb_display_image_copy(WbDeviceTag t, int x, int y, int w, int h) { (void)t; (void)x; (void)y; (void)w; (void)h; return NULL; }
void wb_display_image_delete(WbDeviceTag t, WbImageRef i) { (void)t; (void)i; }
void wb_display_image_paste(WbDeviceTag t, WbImageRef i, int x, int y, bool b) { (void)t; (void)i; (void)x; (void)y; (void)b; }
void wb_display_image_save(WbDeviceTag t, WbImageRef i, const char *f) { (void)t; (void)i; (void)f; }
void wb_display_set_font(WbDeviceTag t, const char *f, int s, bool a) { (void)t; (void)f; (void)s; (void)a; }

int main(int argc, char **argv) {
  const char *out = argc > 1 ? argv[1] : ".";
  init_gamma();
  init_srgb();
  char path[600];
  snprintf(path, sizeof path, "%s/report.txt", out);
  FILE *rep = fopen(path, "w");
  if (!rep) return 2;
  fprintf(rep, "size %d %d scale %d\n", PW, PH, SC);
  for (int i = 0; i < N_TEST; i++) {
    State st;
    parse(TEST_STATES[i], &st);
    double link_age = st.has_age ? st.age : 0.0, pct = st.pct < 0 ? 0 : st.pct;
    const int reps = 10;
    clock_t c0 = clock();
    for (int k = 0; k < reps; k++) {
      n_ink = 0, n_card = 0;
      compose(&st, 10.0 + 0.1 * k, 5.0, st.phase, pct, link_age);
    }
    double ms = 1000.0 * (double)(clock() - c0) / CLOCKS_PER_SEC / reps;
    fprintf(rep, "screen %02d phase=%s compose_ms=%.1f strings=%d\n", i, st.phase[0] ? st.phase : "(empty)", ms, n_ink);
    for (int k = 0; k < n_ink; k++)
      fprintf(rep, "ink %02d %d %d %d %d %s\n", i, ink[k].x0, ink[k].y0, ink[k].x1, ink[k].y1, ink[k].s);
    for (int k = 0; k < n_card; k++)
      fprintf(rep, "card %02d %d %d %d %d\n", i, cards[k][0], cards[k][1], cards[k][2], cards[k][3]);
    snprintf(path, sizeof path, "%s/screen_%02d.ppm", out, i);
    FILE *f = fopen(path, "wb");
    if (!f) return 3;
    fprintf(f, "P6\n%d %d\n255\n", PW, PH);
    static unsigned char row[PW * 3];
    for (int y = 0; y < PH; y++) {
      for (int x = 0; x < PW; x++) {
        uint32_t p = fb[y][x];
        row[3 * x] = (p >> 16) & 255, row[3 * x + 1] = (p >> 8) & 255, row[3 * x + 2] = p & 255;
      }
      fwrite(row, 1, sizeof row, f);
    }
    fclose(f);
  }
  fclose(rep);
  return 0;
}
