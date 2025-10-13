/**
 * @file fastdigits_batch.h
 * @brief Batch API for updating multiple text fields efficiently
 * 
 * Batch API cho phép cập nhật nhiều field cùng lúc với coalesce đơn giản
 * và budget control để tránh overload SPI.
 */

#ifndef FASTDIGITS_BATCH_H
#define FASTDIGITS_BATCH_H

#include "fastdigits.h"

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// TYPES
// ============================================================================

/**
 * @brief Structure describing a text field for batch updates
 */
typedef struct {
    uint16_t x, y;              ///< Position on screen
    uint16_t maxChars;          ///< Maximum characters in field
    uint16_t fg565, bg565;      ///< Foreground and background colors
    const FD_Font1bpp* font;    ///< Font to use
    char* prev;                 ///< Previous content buffer (size >= maxChars+1)
    const char* curr;           ///< Current content buffer (size >= maxChars+1)
} FD_Field;

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================

/**
 * @brief SPI bandwidth budget in bytes per batch
 * @note 0 = no limit; if >0, stops rendering when budget exceeded
 * @note Each character costs approximately font->width * font->height * 2 bytes
 */
extern uint32_t fd_spi_budget_bytes;

// ============================================================================
// PUBLIC API
// ============================================================================

/**
 * @brief Render multiple text fields in batch mode
 * @param fields Array of field descriptors
 * @param count Number of fields to process
 * @note For each field:
 *       - Compares prev vs curr content
 *       - Groups consecutive changed characters into "runs"
 *       - Renders each run using FD_DrawChar
 *       - Respects fd_spi_budget_bytes if > 0
 *       - Updates prev buffer with curr content at end
 * @pre fields != NULL, count > 0
 * @pre Each field's prev/curr buffers properly sized
 * @pre Each field's font != NULL
 */
void FD_RenderBatch(FD_Field* fields, uint16_t count);

/**
 * @brief Calculate estimated SPI cost for a single character
 * @param font Font being used
 * @return Estimated bytes needed for one character
 * @note Used internally for budget calculations
 */
uint32_t FD_EstimateCharCost(const FD_Font1bpp* font);

/**
 * @brief Set SPI budget for batch operations
 * @param bytes Maximum bytes per batch (0 = unlimited)
 * @note Useful for ensuring consistent frame timing
 */
void FD_SetBudget(uint32_t bytes);

#ifdef __cplusplus
}
#endif

#endif // FASTDIGITS_BATCH_H