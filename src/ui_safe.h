// Rounded panel corners (LCD_CORNER_R in the board header). The panel simply has no pixels
// outside the rounding, so anything drawn near a corner must stay inside it. These helpers give
// the horizontal room left at a given height. LCD_CORNER_R 0 (square corners) = no inset at all.
#pragma once
#include <math.h>
#include <stdint.h>
#include "boards/board.h"

#ifndef LCD_CORNER_R
#define LCD_CORNER_R 0
#endif

// Pixels lost on each side at distance d (px) from the top or bottom edge
inline int16_t ui_corner_inset(int d) {
    constexpr int R = LCD_CORNER_R;
    if(d >= R) return 0;
    if(d < 0) d = 0;
    const float dy = (float)(R - d);
    return (int16_t)ceilf(R - sqrtf((float)(R * R) - dy * dy));
}

// Inset on each side for a row from y to y + h (screen coordinates): its worst line
inline int16_t ui_row_inset(int y, int h) {
    const int16_t top = ui_corner_inset(y);
    const int16_t bottom = ui_corner_inset(LCD_HEIGHT - (y + h));
    return top > bottom ? top : bottom;
}

// Distance from the top/bottom edge at which the corners take no more than `inset` px per side
inline int16_t ui_edge_clearance(int inset) {
    constexpr int R = LCD_CORNER_R;
    if(inset >= R) return 0;
    const float dx = (float)(R - inset);
    return (int16_t)ceilf(R - sqrtf((float)(R * R) - dx * dx));
}
