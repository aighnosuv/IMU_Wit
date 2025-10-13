/**
 * @file font_data.c
 * @brief Font data definitions for FastDigits library
 */

#include "font16_digits.h"
#include "font12_digits.h"

// Font character map array for 16-pixel font
const uint8_t* font16_char_map[] = {
    font16_char_0,      // '0'
    font16_char_1,      // '1'
    font16_char_2,      // '2'
    font16_char_3,      // '3'
    font16_char_4,      // '4'
    font16_char_5,      // '5'
    font16_char_6,      // '6'
    font16_char_7,      // '7'
    font16_char_8,      // '8'
    font16_char_9,      // '9'
    font16_char_plus,   // '+'
    font16_char_minus,  // '-'
    font16_char_dot,    // '.'
    font16_char_space   // ' '
};

// Font character map array for 12-pixel font
const uint8_t* font12_char_map[] = {
    font12_char_0,      // '0'
    font12_char_1,      // '1'
    font12_char_2,      // '2'
    font12_char_3,      // '3'
    font12_char_4,      // '4'
    font12_char_5,      // '5'
    font12_char_6,      // '6'
    font12_char_7,      // '7'
    font12_char_8,      // '8'
    font12_char_9,      // '9'
    font12_char_plus,   // '+'
    font12_char_minus,  // '-'
    font12_char_dot,    // '.'
    font12_char_space   // ' '
};