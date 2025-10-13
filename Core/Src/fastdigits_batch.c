/**
 * @file fastdigits_batch.c
 * @brief Implementation of batch rendering API
 */

#include "fastdigits_batch.h"
#include <string.h>

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================

/** SPI budget control - 0 means unlimited */
uint32_t fd_spi_budget_bytes = 0;

// ============================================================================
// PRIVATE FUNCTIONS
// ============================================================================

/**
 * @brief Find next run of consecutive changed characters
 * @param prev Previous string
 * @param curr Current string  
 * @param maxChars Maximum field length
 * @param start_pos Starting position to search from
 * @param run_start Output: start of run (if found)
 * @param run_end Output: end of run (exclusive)
 * @return true if run found, false if no more changes
 */
static bool fd_find_next_run(const char* prev, const char* curr, uint16_t maxChars,
                            uint16_t start_pos, uint16_t* run_start, uint16_t* run_end) {
    if (prev == NULL || curr == NULL) return false;
    
    // Find first changed character from start_pos
    uint16_t start = start_pos;
    while (start < maxChars) {
        char old_ch = (start < strlen(prev)) ? prev[start] : ' ';
        char new_ch = (start < strlen(curr)) ? curr[start] : ' ';
        if (old_ch != new_ch) break;
        start++;
    }
    
    if (start >= maxChars) return false; // No more changes found
    
    // Find end of consecutive changes
    uint16_t end = start + 1;
    while (end < maxChars) {
        char old_ch = (end < strlen(prev)) ? prev[end] : ' ';
        char new_ch = (end < strlen(curr)) ? curr[end] : ' ';
        if (old_ch == new_ch) break; // End of run
        end++;
    }
    
    *run_start = start;
    *run_end = end;
    return true;
}

// ============================================================================
// PUBLIC FUNCTIONS
// ============================================================================

uint32_t FD_EstimateCharCost(const FD_Font1bpp* font) {
    if (font == NULL) return 0;
    
    // Each pixel is 2 bytes (RGB565)
    // Plus some overhead for SPI commands
    return (uint32_t)font->width * font->height * 2 + 16;
}

void FD_SetBudget(uint32_t bytes) {
    fd_spi_budget_bytes = bytes;
}

void FD_RenderBatch(FD_Field* fields, uint16_t count) {
    if (fields == NULL || count == 0) return;
    
    uint32_t bytes_used = 0;
    
    // Process each field
    for (uint16_t field_idx = 0; field_idx < count; field_idx++) {
        FD_Field* field = &fields[field_idx];
        
        // Validate field
        if (field->prev == NULL || field->curr == NULL || field->font == NULL) {
            continue;
        }
        
        // Find and render runs of changed characters
        uint16_t search_pos = 0;
        uint16_t run_start, run_end;
        
        while (fd_find_next_run(field->prev, field->curr, field->maxChars, 
                               search_pos, &run_start, &run_end)) {
            
            // Check budget before rendering run
            if (fd_spi_budget_bytes > 0) {
                uint32_t run_cost = FD_EstimateCharCost(field->font) * (run_end - run_start);
                if (bytes_used + run_cost > fd_spi_budget_bytes) {
                    // Budget exceeded, stop processing
                    return;
                }
                bytes_used += run_cost;
            }
            
            // Render each character in the run
            for (uint16_t i = run_start; i < run_end; i++) {
                char new_ch = (i < strlen(field->curr)) ? field->curr[i] : ' ';
                uint16_t char_x = field->x + i * field->font->width;
                
                FD_DrawChar(char_x, field->y, new_ch, 
                           field->fg565, field->bg565, field->font);
            }
            
            // Continue searching after this run
            search_pos = run_end;
        }
        
        // Update prev buffer with current content
        size_t copy_len = strlen(field->curr);
        if (copy_len > field->maxChars) copy_len = field->maxChars;
        
        memcpy(field->prev, field->curr, copy_len);
        
        // Null terminate and pad with spaces if needed
        field->prev[copy_len] = '\0';
        for (uint16_t i = copy_len; i < field->maxChars; i++) {
            field->prev[i] = ' ';
        }
        field->prev[field->maxChars] = '\0';
    }
}