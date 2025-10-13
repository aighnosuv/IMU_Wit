/**
 * @file fastdigits.c  
 * @brief Implementation of FastDigits library
 */

#include "fastdigits.h"
#include "font16_digits.h"
#include "font12_digits.h"

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================

/** LCD parameters - must be set by user */
uint16_t fd_lcd_width = 128;
uint16_t fd_lcd_height = 160; 
uint16_t fd_xstart = 0;
uint16_t fd_ystart = 0;

/** SPI busy flag for DMA operations */
volatile uint8_t fd_spi_busy = 0;

/** Font structure instances */
const FD_Font1bpp FD_Font16_Digits = {
    .width = 8,
    .height = 16, 
    .stride_bytes = 1,
    .map = font16_char_map,
    .charset = "0123456789+-. "
};

const FD_Font1bpp FD_Font12_Digits = {
    .width = 8,
    .height = 12,
    .stride_bytes = 1, 
    .map = font12_char_map,
    .charset = "0123456789+-. "
};

/** Display buffers for sensor and power data */
static char sensor_prev[7][8];  // 7 trường dữ liệu sensor
static char sensor_curr[7][8];
static char power_prev[3][8];   // 3 trường dữ liệu power
static char power_curr[3][8];

/** Display field configurations */
static FD_Display_Field_t sensor_fields[7];
static FD_Display_Field_t power_fields[3];

// ============================================================================
// PRIVATE FUNCTIONS
// ============================================================================

/*
 * Note: These functions are currently unused but kept for future use
 */
#if 0
/**
 * @brief Send command via SPI (polling mode)
 * @param cmd Command byte
 */
static void fd_write_cmd(uint8_t cmd) {
    FD_CS_LOW();
    FD_DC_CMD();
    HAL_SPI_Transmit(&FD_SPI_HANDLE, &cmd, 1, HAL_MAX_DELAY);
    FD_CS_HIGH();
}

/**
 * @brief Send data via SPI (polling mode)
 * @param data Pointer to data
 * @param len Data length in bytes
 */
static void fd_write_data(const uint8_t* data, uint16_t len) {
    if (len == 0) return;
    FD_CS_LOW();
    FD_DC_DATA();
    HAL_SPI_Transmit(&FD_SPI_HANDLE, (uint8_t*)data, len, HAL_MAX_DELAY);
    FD_CS_HIGH();
}
#endif

/**
 * @brief Find character glyph in font
 * @param font Font structure
 * @param ch Character to find
 * @return Pointer to glyph data or NULL if not found
 */
static const uint8_t* fd_font_lookup(const FD_Font1bpp* font, char ch) {
    if (font == NULL || font->charset == NULL || font->map == NULL) {
        return NULL;
    }
    
    const char* pos = strchr(font->charset, ch);
    if (pos == NULL) {
        // Return space character if not found
        pos = strchr(font->charset, ' ');
        if (pos == NULL) return NULL;
    }
    
    int index = pos - font->charset;
    return font->map[index];
}

/**
 * @brief Wait for SPI DMA completion
 */
static void fd_wait_spi_dma(void) {
    #if FD_USE_DMA
    while (fd_spi_busy) {
        // Could do other work here
        __NOP();
    }
    #endif
}

// ============================================================================
// PUBLIC FUNCTIONS
// ============================================================================

void FD_Init(void) {
    // Basic initialization - ensure SPI is ready
    fd_spi_busy = 0;
    
    // Set default LCD parameters if not already set
    if (fd_lcd_width == 0) fd_lcd_width = 128;
    if (fd_lcd_height == 0) fd_lcd_height = 160;
}

void FD_FormatMilliFixed(char* out, int32_t milli, uint8_t width, uint8_t frac) {
    if (out == NULL || width < (frac + 2)) return;
    
    // Handle sign
    bool negative = (milli < 0);
    if (negative) milli = -milli;
    
    // Calculate integer and fractional parts
    int32_t integer_part = milli;
    int32_t frac_part = 0;
    
    // Extract fractional part based on frac digits
    for (uint8_t i = 0; i < frac; i++) {
        frac_part = integer_part % 10;
        integer_part /= 10;
        if (i == 0) frac_part *= 100;
        else if (i == 1) frac_part *= 10;
    }
    
    // Adjust if we extracted too much
    if (frac == 1) frac_part = (milli % 10) * 100;
    else if (frac == 2) frac_part = (milli % 100) * 10;
    else if (frac == 3) frac_part = (milli % 1000);
    
    integer_part = milli;
    for (uint8_t i = 0; i < frac; i++) {
        integer_part /= 10;
    }
    
    // Build string from right to left
    int pos = width - 1;
    out[pos + 1] = '\0';
    
    // Fill fractional digits
    int32_t temp_frac = frac_part;
    for (uint8_t i = 0; i < frac; i++) {
        out[pos--] = '0' + (temp_frac % 10);
        temp_frac /= 10;
    }
    
    // Decimal point
    if (frac > 0) {
        out[pos--] = '.';
    }
    
    // Integer digits
    int32_t temp_int = integer_part;
    if (temp_int == 0) {
        out[pos--] = '0';
    } else {
        while (temp_int > 0 && pos >= 1) {
            out[pos--] = '0' + (temp_int % 10);
            temp_int /= 10;
        }
    }
    
    // Sign
    if (pos >= 0) {
        out[pos--] = negative ? '-' : '+';
    }
    
    // Leading spaces
    while (pos >= 0) {
        out[pos--] = ' ';
    }
}

void FD_LCD_SetAddrWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
    // Add offset
    x0 += fd_xstart;
    y0 += fd_ystart;
    x1 += fd_xstart;
    y1 += fd_ystart;
    
    // Clamp to LCD bounds
    if (x1 >= fd_lcd_width) x1 = fd_lcd_width - 1;
    if (y1 >= fd_lcd_height) y1 = fd_lcd_height - 1;
    
    FD_CS_LOW();
    
    // Column address set (CASET - 0x2A)
    FD_DC_CMD();
    uint8_t caset_cmd = 0x2A;
    HAL_SPI_Transmit(&FD_SPI_HANDLE, &caset_cmd, 1, HAL_MAX_DELAY);
    
    FD_DC_DATA();
    uint8_t col_data[4] = {
        (x0 >> 8) & 0xFF, x0 & 0xFF,
        (x1 >> 8) & 0xFF, x1 & 0xFF
    };
    HAL_SPI_Transmit(&FD_SPI_HANDLE, col_data, 4, HAL_MAX_DELAY);
    
    // Row address set (RASET - 0x2B)
    FD_DC_CMD();
    uint8_t raset_cmd = 0x2B;
    HAL_SPI_Transmit(&FD_SPI_HANDLE, &raset_cmd, 1, HAL_MAX_DELAY);
    
    FD_DC_DATA();
    uint8_t row_data[4] = {
        (y0 >> 8) & 0xFF, y0 & 0xFF,
        (y1 >> 8) & 0xFF, y1 & 0xFF
    };
    HAL_SPI_Transmit(&FD_SPI_HANDLE, row_data, 4, HAL_MAX_DELAY);
    
    // Memory write (RAMWR - 0x2C)
    FD_DC_CMD();
    uint8_t ramwr_cmd = 0x2C;
    HAL_SPI_Transmit(&FD_SPI_HANDLE, &ramwr_cmd, 1, HAL_MAX_DELAY);
    
    // Switch to data mode, keep CS low for streaming
    FD_DC_DATA();
}

void FD_DrawChar(uint16_t x, uint16_t y, char ch, uint16_t fg565, uint16_t bg565, const FD_Font1bpp* font) {
    if (font == NULL) return;
    
    // Get glyph data
    const uint8_t* glyph = fd_font_lookup(font, ch);
    if (glyph == NULL) return;
    
    // Clamp to screen bounds
    uint16_t char_w = font->width;
    uint16_t char_h = font->height;
    
    if (x >= fd_lcd_width || y >= fd_lcd_height) return;
    if (x + char_w > fd_lcd_width) char_w = fd_lcd_width - x;
    if (y + char_h > fd_lcd_height) char_h = fd_lcd_height - y;
    
    // Set address window
    FD_LCD_SetAddrWindow(x, y, x + char_w - 1, y + char_h - 1);
    
    // Line buffer for one row of pixels
    static uint16_t line_buf[FD_MAX_GLYPH_W];
    
    // Render each row
    for (uint16_t row = 0; row < char_h; row++) {
        const uint8_t* glyph_row = &glyph[row * font->stride_bytes];
        
        // Convert 1bpp to RGB565
        for (uint16_t col = 0; col < char_w; col++) {
            uint8_t byte_idx = col / 8;
            uint8_t bit_idx = 7 - (col % 8); // MSB first
            bool pixel = (glyph_row[byte_idx] >> bit_idx) & 1;
            line_buf[col] = pixel ? fg565 : bg565;
        }
        
        // Send row data via SPI
        #if FD_USE_DMA
        fd_spi_busy = 1;
        HAL_SPI_Transmit_DMA(&FD_SPI_HANDLE, (uint8_t*)line_buf, char_w * 2);
        fd_wait_spi_dma();
        #else
        HAL_SPI_Transmit(&FD_SPI_HANDLE, (uint8_t*)line_buf, char_w * 2, HAL_MAX_DELAY);
        #endif
    }
    
    // End transmission
    FD_CS_HIGH();
}

void FD_UpdateField(uint16_t x, uint16_t y, const char* prev, const char* curr, 
                   uint16_t maxChars, uint16_t fg565, uint16_t bg565, const FD_Font1bpp* font) {
    if (prev == NULL || curr == NULL || font == NULL) return;
    
    // Compare and update only changed characters
    for (uint16_t i = 0; i < maxChars; i++) {
        char old_ch = (i < strlen(prev)) ? prev[i] : ' ';
        char new_ch = (i < strlen(curr)) ? curr[i] : ' ';
        
        if (old_ch != new_ch) {
            uint16_t char_x = x + i * font->width;
            FD_DrawChar(char_x, y, new_ch, fg565, bg565, font);
        }
    }
}

/**
 * @brief Initialize display fields configuration
 */
void FD_Init_Display_Fields(void) {
    // Initialize sensor data fields (using Font12 for all, 128x160 layout)
    // Accelerometer (White) - Left column  
    sensor_fields[0] = (FD_Display_Field_t){2,   20, 7, 0xFFFF, 0x0000, &FD_Font12_Digits, sensor_prev[0], sensor_curr[0]}; // ax
    sensor_fields[1] = (FD_Display_Field_t){2,   35, 7, 0xFFFF, 0x0000, &FD_Font12_Digits, sensor_prev[1], sensor_curr[1]}; // ay
    sensor_fields[2] = (FD_Display_Field_t){2,   50, 7, 0xFFFF, 0x0000, &FD_Font12_Digits, sensor_prev[2], sensor_curr[2]}; // az
    
    // Gyroscope (Green) - Right column
    sensor_fields[3] = (FD_Display_Field_t){66,  20, 7, 0x07E0, 0x0000, &FD_Font12_Digits, sensor_prev[3], sensor_curr[3]}; // gx
    sensor_fields[4] = (FD_Display_Field_t){66,  35, 7, 0x07E0, 0x0000, &FD_Font12_Digits, sensor_prev[4], sensor_curr[4]}; // gy
    sensor_fields[5] = (FD_Display_Field_t){66,  50, 7, 0x07E0, 0x0000, &FD_Font12_Digits, sensor_prev[5], sensor_curr[5]}; // gz
    
    // Temperature (Red) - Center bottom of sensor area
    sensor_fields[6] = (FD_Display_Field_t){30,  70, 7, 0xF800, 0x0000, &FD_Font12_Digits, sensor_prev[6], sensor_curr[6]}; // temp
    
    // Initialize power data fields (Blue) - Bottom area
    power_fields[0] = (FD_Display_Field_t){2,  100, 7, 0x001F, 0x0000, &FD_Font12_Digits, power_prev[0], power_curr[0]}; // voltage
    power_fields[1] = (FD_Display_Field_t){66, 100, 7, 0x001F, 0x0000, &FD_Font12_Digits, power_prev[1], power_curr[1]}; // current  
    power_fields[2] = (FD_Display_Field_t){30, 115, 7, 0x001F, 0x0000, &FD_Font12_Digits, power_prev[2], power_curr[2]}; // power
    
    // Initialize previous buffers with spaces
    for(int i = 0; i < 7; i++) {
        strcpy(sensor_prev[i], "       ");
    }
    for(int i = 0; i < 3; i++) {
        strcpy(power_prev[i], "       ");
    }
}

/**
 * @brief Update display with sensor and power data
 */
void FD_Update_Display_Data(const FD_Sensor_Data_t* sensor_data, const FD_Power_Data_t* power_data) {
    if (sensor_data == NULL || power_data == NULL) return;
    
    // Format sensor data
    FD_FormatMilliFixed(sensor_curr[0], sensor_data->ax, 7, 3);  // ax
    FD_FormatMilliFixed(sensor_curr[1], sensor_data->ay, 7, 3);  // ay
    FD_FormatMilliFixed(sensor_curr[2], sensor_data->az, 7, 3);  // az
    FD_FormatMilliFixed(sensor_curr[3], sensor_data->gx, 7, 2);  // gx
    FD_FormatMilliFixed(sensor_curr[4], sensor_data->gy, 7, 2);  // gy
    FD_FormatMilliFixed(sensor_curr[5], sensor_data->gz, 7, 2);  // gz
    FD_FormatMilliFixed(sensor_curr[6], sensor_data->temp / 10, 7, 2); // temp (deci-celsius)
    
    // Format power data
    FD_FormatMilliFixed(power_curr[0], power_data->voltage, 7, 3); // voltage
    FD_FormatMilliFixed(power_curr[1], power_data->current, 7, 2); // current
    FD_FormatMilliFixed(power_curr[2], power_data->power, 7, 2);   // power
    
    // Update display using individual field updates (optimized rendering)
    for(int i = 0; i < 7; i++) {
        FD_UpdateField(sensor_fields[i].x, sensor_fields[i].y, 
                      sensor_fields[i].prev_str, sensor_fields[i].curr_str,
                      sensor_fields[i].max_chars, sensor_fields[i].fg565, 
                      sensor_fields[i].bg565, sensor_fields[i].font);
    }
    
    for(int i = 0; i < 3; i++) {
        FD_UpdateField(power_fields[i].x, power_fields[i].y,
                      power_fields[i].prev_str, power_fields[i].curr_str,
                      power_fields[i].max_chars, power_fields[i].fg565,
                      power_fields[i].bg565, power_fields[i].font);
    }
    
    // Copy current to previous for next comparison
    for(int i = 0; i < 7; i++) {
        strcpy(sensor_prev[i], sensor_curr[i]);
    }
    for(int i = 0; i < 3; i++) {
        strcpy(power_prev[i], power_curr[i]);
    }
}

/**
 * @brief Draw static labels on display
 */
void FD_Draw_Static_Labels(void) {
    // Title "ST7735" centered on 128px wide screen (6 chars * 8px = 48px, center = (128-48)/2 = 40)
    FD_DrawChar(40, 2, 'S', 0xFFFF, 0x0000, &FD_Font12_Digits);
    FD_DrawChar(48, 2, 'T', 0xFFFF, 0x0000, &FD_Font12_Digits);
    FD_DrawChar(56, 2, '7', 0xFFFF, 0x0000, &FD_Font12_Digits);
    FD_DrawChar(64, 2, '7', 0xFFFF, 0x0000, &FD_Font12_Digits);
    FD_DrawChar(72, 2, '3', 0xFFFF, 0x0000, &FD_Font12_Digits);
    FD_DrawChar(80, 2, '5', 0xFFFF, 0x0000, &FD_Font12_Digits);
}