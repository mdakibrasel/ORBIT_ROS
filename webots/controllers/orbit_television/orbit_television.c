/*
 * ORBIT television controller: the stock Webots clip (television_switch_on/movie.png, a robot walking on a pitch) shown
 * sharp and steady.
 *
 * The stock controller pastes a new 128x64 frame at every 64 ms controller step. The tiny display is stretched over the
 * 1 m screen (blurred), and the frame changes about 16 times a second, out of step with the 3D view's own rendering rate,
 * so the walk flickers and ghosts. Here:
 *   - the display is 512x256 (Television displayWidth/displayHeight in the world): the four frames were upscaled 4x
 *     (Lanczos, light unsharp mask) into tv_frames.png, a 2048x256 strip, so the screen is not magnified 4x by the GPU;
 *   - each frame is held for FRAME_MS of simulated time (a calm walking rhythm), and the display is written only when the
 *     frame changes, so between changes the screen texture is constant.
 */
#include <stdio.h>
#include <stdlib.h>

#include <webots/display.h>
#include <webots/led.h>
#include <webots/robot.h>

#define TIME_STEP 32
#define FRAME_MS 160
#define FRAMES 4
#define FRAME_W 512

int main(int argc, char **argv) {
  wb_robot_init();
  WbDeviceTag led = wb_robot_get_device("led");
  WbDeviceTag display = wb_robot_get_device("display");
  wb_led_set(led, 1);
  if (wb_display_get_width(display) != FRAME_W)
    fprintf(stderr, "orbit_television: display is %dx%d, expected %dx256 (set displayWidth/displayHeight)\n",
            wb_display_get_width(display), wb_display_get_height(display), FRAME_W);
  WbImageRef strip = wb_display_image_load(display, "tv_frames.png");
  int shown = -1;
  while (wb_robot_step(TIME_STEP) != -1) {
    int frame = (int)((long long)(wb_robot_get_time() * 1000.0) / FRAME_MS) % FRAMES;
    if (frame != shown) {
      wb_display_image_paste(display, strip, -frame * FRAME_W, 0, false);
      shown = frame;
    }
  }
  wb_display_image_delete(display, strip);
  wb_robot_cleanup();
  return EXIT_SUCCESS;
}
