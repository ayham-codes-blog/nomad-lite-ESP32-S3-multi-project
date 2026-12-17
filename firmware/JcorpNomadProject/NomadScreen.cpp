#include "NomadScreen.h"

volatile uint32_t g_lcdFlushes = 0;
static lv_disp_draw_buf_t s_drawBuf;
static lv_color_t *s_buf = nullptr;
static lv_disp_drv_t s_dispDrv;

static void dummyFlush(lv_disp_drv_t *drv, const lv_area_t *, lv_color_t *) {
  g_lcdFlushes++;
  lv_disp_flush_ready(drv);
}

void screenBegin() {
  pinMode(39, OUTPUT);
  digitalWrite(39, LOW);
  lv_init();
  s_buf = (lv_color_t *)heap_caps_malloc(SCREEN_W * 20 * sizeof(lv_color_t), MALLOC_CAP_SPIRAM);
  lv_disp_draw_buf_init(&s_drawBuf, s_buf, nullptr, SCREEN_W * 20);
  lv_disp_drv_init(&s_dispDrv);
  s_dispDrv.hor_res = SCREEN_W;
  s_dispDrv.ver_res = SCREEN_H;
  s_dispDrv.flush_cb = dummyFlush;
  s_dispDrv.draw_buf = &s_drawBuf;
  lv_disp_drv_register(&s_dispDrv);
}

void screenFlip(bool) {}
void screenBacklight(uint8_t) {}
