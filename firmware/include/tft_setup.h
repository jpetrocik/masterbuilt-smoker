// TFT_eSPI setup for the controller's ST7735 display (review Q1). TFT_eSPI uses
// this file instead of its own User_Setup.h.
//
// Pins are unchanged from the old User_Setup.h for now; review B6 (skipped)
// will change TFT_RST to 14, add TFT_BL 27 / TFT_BACKLIGHT_ON HIGH and set
// TFT_MISO to -1 to match board rev 3.0.0.

#define USER_SETUP_INFO "smoker tft_setup.h"

#define ST7735_DRIVER
#define TFT_RGB_ORDER TFT_RGB // Colour order Red-Green-Blue

#define TFT_MISO 19
#define TFT_MOSI 23
#define TFT_SCLK 18
#define TFT_CS 15 // Chip select control pin
#define TFT_DC 13 // Data Command control pin
#define TFT_RST 12 // Reset pin

#define LOAD_GLCD  // Font 1. Original Adafruit 8 pixel font
#define LOAD_FONT2 // Font 2. Small 16 pixel high font
#define LOAD_FONT4 // Font 4. Medium 26 pixel high font
#define LOAD_FONT6 // Font 6. Large 48 pixel font, only characters 1234567890:-.apm
#define LOAD_FONT7 // Font 7. 7 segment 48 pixel font, only characters 1234567890:-.
#define LOAD_FONT8 // Font 8. Large 75 pixel font, only characters 1234567890:-.
#define LOAD_GFXFF // FreeFonts
#define SMOOTH_FONT

#define SPI_FREQUENCY 27000000
#define SPI_READ_FREQUENCY 20000000
#define SPI_TOUCH_FREQUENCY 2500000
