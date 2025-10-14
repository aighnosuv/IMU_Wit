/**
 * @file fastdigits.h
 * @brief Fast digit display library for STM32F4 + ST7735 LCD
 * 
 * Thư viện hiển thị số liệu nhanh từ cảm biến:
 * - Chỉ vẽ lại ký tự thay đổi (dirty-char update)
 * - Dùng SPI-DMA để stream pixel line-by-line
 * - Không dùng framebuffer lớn, chỉ line buffer
 * 
 * USAGE EXAMPLE:
 * Après ST7735_Init(...), setup:
 *   fd_lcd_width=128; fd_lcd_height=160; fd_xstart=0; fd_ystart=0;
 *   FD_Init();
 * 
 * Declare:
 *   #include "fastdigits.h"
 *   #include "font16_digits.h"
 *   static char prev_ax[7] = "      ";
 *   static char curr_ax[7];
 * 
 * Each tick:
 *   FD_FormatMilliFixed(curr_ax, ax_milli, 6, 3);        // "+0.123"
 *   FD_UpdateField(10, 20, prev_ax, curr_ax, 6, 0xFFFF, 0x0000, &FD_Font16_Digits);
 *   memcpy(prev_ax, curr_ax, 7);
 * 
 * Callback:
 *   void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* h) {
 *     if (h->Instance == SPI1) fd_spi_busy = 0;
 *   }
 */

#ifndef FASTDIGITS_H
#define FASTDIGITS_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <string.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// CONFIGURATION MACROS
// ============================================================================

/** SPI handle - có thể thay đổi bằng cách define trước khi include */
#ifndef FD_SPI_HANDLE
extern SPI_HandleTypeDef hspi1;
#define FD_SPI_HANDLE hspi1
#endif

/** GPIO pins for DC and CS - có thể override */
#ifndef FD_DC_GPIO_Port
#define FD_DC_GPIO_Port GPIOB
#define FD_DC_Pin GPIO_PIN_0
#endif

#ifndef FD_CS_GPIO_Port
#define FD_CS_GPIO_Port GPIOA
#define FD_CS_Pin GPIO_PIN_4
#endif

/** Compile-time options */
#ifndef FD_USE_DMA
#define FD_USE_DMA 1    ///< 1=DMA, 0=polling
#endif

#ifndef FD_MAX_GLYPH_W
#define FD_MAX_GLYPH_W 64   ///< Maximum glyph width for line buffer
#endif

// ============================================================================
// INLINE HELPERS
// ============================================================================

/** Set DC pin to command mode */
static inline void FD_DC_CMD(void) {
    HAL_GPIO_WritePin(FD_DC_GPIO_Port, FD_DC_Pin, GPIO_PIN_RESET);
}

/** Set DC pin to data mode */
static inline void FD_DC_DATA(void) {
    HAL_GPIO_WritePin(FD_DC_GPIO_Port, FD_DC_Pin, GPIO_PIN_SET);
}

/** Set CS pin low (select LCD) */
static inline void FD_CS_LOW(void) {
    HAL_GPIO_WritePin(FD_CS_GPIO_Port, FD_CS_Pin, GPIO_PIN_RESET);
}

/** Set CS pin high (deselect LCD) */
static inline void FD_CS_HIGH(void) {
    HAL_GPIO_WritePin(FD_CS_GPIO_Port, FD_CS_Pin, GPIO_PIN_SET);
}

// ============================================================================
// TYPES
// ============================================================================

/**
 * @brief Font structure for 1bpp monospace fonts
 */
typedef struct {
    uint8_t width;          ///< Character width in pixels
    uint8_t height;         ///< Character height in pixels
    uint8_t stride_bytes;   ///< Bytes per row (typically 1 for 8px width)
    const uint8_t** map;    ///< Pointer array to glyph data
    const char* charset;    ///< String containing available characters
} FD_Font1bpp;

/**
 * @brief Sensor data structure for real IMU data
 */
typedef struct {
    int32_t ax, ay, az;       // Accelerometer (milli-g)
    int32_t gx, gy, gz;       // Gyroscope (milli-dps) 
    int32_t temp;             // Temperature (milli-celsius)
    int32_t mx, my, mz;       // Magnetometer (milli-µT)
    float heading;            // Magnetic heading (degrees)
} FD_Sensor_Data_t;

/**
 * @brief Quaternion data structure
 */
typedef struct {
    float q0, q1, q2, q3;     // Quaternion components (w, x, y, z)
    float roll, pitch, yaw;   // Euler angles in degrees
} FD_Quaternion_Data_t;

/**
 * @brief Display field structure for optimized rendering
 */
typedef struct {
    uint16_t x, y;            // Position
    uint16_t max_chars;       // Maximum characters
    uint16_t fg565, bg565;    // Colors
    const FD_Font1bpp* font;  // Font pointer
    char* prev_str;           // Previous string buffer
    char* curr_str;           // Current string buffer
} FD_Display_Field_t;

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================

/** LCD dimensions and offset (must be set by user after LCD init) */
extern uint16_t fd_lcd_width, fd_lcd_height, fd_xstart, fd_ystart;

/** SPI busy flag - set by DMA callback */
extern volatile uint8_t fd_spi_busy;

/** Font character map arrays (extern from font files) */
extern const uint8_t* font16_char_map[];
extern const uint8_t* font12_char_map[];

/** Font definitions (extern from font files) */
extern const FD_Font1bpp FD_Font16_Digits;   ///< 8×16 font
extern const FD_Font1bpp FD_Font12_Digits;   ///< 8×12 font

// ============================================================================
// PUBLIC API
// ============================================================================

/**
 * @brief Initialize FastDigits library
 * @note Call after ST7735 initialization and setting fd_lcd_* variables
 */
void FD_Init(void);

/**
 * @brief Format integer milli value to fixed-point string without float
 * @param out Output buffer (must be at least width+1 bytes)
 * @param milli Value in milli units (e.g., 1234 = 1.234)
 * @param width Total string width including sign and decimal point
 * @param frac Number of fractional digits
 * @note Example: FD_FormatMilliFixed(buf, 1234, 6, 3) → "+1.234"
 * @pre out != NULL, width >= frac+2, frac <= 3
 */
void FD_FormatMilliFixed(char* out, int32_t milli, uint8_t width, uint8_t frac);

/**
 * @brief Draw single character using 1bpp font
 * @param x X coordinate (pixels)
 * @param y Y coordinate (pixels)
 * @param ch Character to draw
 * @param fg565 Foreground color (RGB565)
 * @param bg565 Background color (RGB565)
 * @param font Pointer to font structure
 * @note Uses line-by-line DMA streaming, no framebuffer
 * @pre font != NULL, coordinates within LCD bounds
 */
void FD_DrawChar(uint16_t x, uint16_t y, char ch, uint16_t fg565, uint16_t bg565, const FD_Font1bpp* font);

/**
 * @brief Update text field - only redraw changed characters
 * @param x X coordinate of field start
 * @param y Y coordinate of field start
 * @param prev Previous string content
 * @param curr Current string content
 * @param maxChars Maximum characters in field
 * @param fg565 Foreground color (RGB565)
 * @param bg565 Background color (RGB565)
 * @param font Pointer to font structure
 * @note Compares prev vs curr, only draws different characters
 * @note Characters positioned at x + i*font->width intervals
 * @pre prev != NULL, curr != NULL, font != NULL
 */
void FD_UpdateField(uint16_t x, uint16_t y, const char* prev, const char* curr, 
                   uint16_t maxChars, uint16_t fg565, uint16_t bg565, const FD_Font1bpp* font);

/**
 * @brief Set LCD address window for pixel streaming
 * @param x0 Start X coordinate
 * @param y0 Start Y coordinate  
 * @param x1 End X coordinate (inclusive)
 * @param y1 End Y coordinate (inclusive)
 * @note Sends CASET/RASET/RAMWR commands, keeps CS low for streaming
 * @note Adds fd_xstart/fd_ystart offset automatically
 * @pre Coordinates within LCD bounds
 */
void FD_LCD_SetAddrWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);

/**
 * @brief Initialize display fields configuration
 */
void FD_Init_Display_Fields(void);

/**
 * @brief Update display with sensor and quaternion data
 * @param sensor_data Pointer to sensor data structure
 * @param quat_data Pointer to quaternion data structure
 */
void FD_Update_Display_Data(const FD_Sensor_Data_t* sensor_data, const FD_Quaternion_Data_t* quat_data);

/**
 * @brief Draw static labels on display
 */
void FD_Draw_Static_Labels(void);

#ifdef __cplusplus
}
#endif

#endif // FASTDIGITS_H