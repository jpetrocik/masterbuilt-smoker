#ifndef INTERFACE_H
#define INTERFACE_H

#ifdef LCD_SUPPORTED

#include <TFT_eSPI.h>
#include <lvgl.h>
#include "ui/ui.h"
#include "status.h"

/*Set to your screen resolution and rotation*/
#define TFT_HOR_RES 130
#define TFT_VER_RES 161
#define TFT_ROTATION LV_DISPLAY_ROTATION_0

/*LVGL draw into this buffer, 1/10 screen size usually works well. The size is in bytes*/
#define DRAW_BUF_SIZE (TFT_HOR_RES * TFT_VER_RES / 10 * (LV_COLOR_DEPTH / 8))

void lcd_init(status_state *state);
void lcd_loop(unsigned long &now);
void lcd_wifiConnected();
void lcd_wifiDisconnected();
// Shows probe N's label (index 0..PROBE_COUNT-1). lcd_init() shows the labels in the state.
void lcd_setProbeLabel(int probe, const char *label);

#endif // LCD_SUPPORTED
#endif // INTERFACE_H