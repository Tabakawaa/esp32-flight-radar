// ─────────────────────────────────────────────────────────────────────
// TFT_eSPI User_Setup.h  —  GC9A01 on ESP32 WROOM-32
// Location: Arduino/libraries/TFT_eSPI/User_Setup.h
// Replace the entire file content with this configuration.
// ─────────────────────────────────────────────────────────────────────

#define GC9A01_DRIVER       // IC driver selection

#define TFT_WIDTH  240
#define TFT_HEIGHT 240

// SPI pin mapping (ESP32 → GC9A01)
#define TFT_MOSI  23        // → SDA   (MOSI data line)
#define TFT_SCLK  18        // → SCL   (SPI clock)
#define TFT_CS     5        // → CS    (chip select)
#define TFT_DC     2        // → DC    (data / command)
#define TFT_RST    4        // → RST   (reset)
// Note: 7-pin module has no BLK pin — backlight always on

// Font loading
#define LOAD_GLCD
#define LOAD_FONT2
#define LOAD_FONT4
#define LOAD_GFXFF
#define SMOOTH_FONT

// SPI bus speed
#define SPI_FREQUENCY       40000000
#define SPI_READ_FREQUENCY  20000000