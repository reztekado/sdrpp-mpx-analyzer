#pragma once
#include <imgui.h>
#include <algorithm>
#include <vector>
#include <math.h>

// Oscilloscope phosphor: a grid of brightness cells. New traces light cells fully, which then fade exponentially
class MPXPhosphor {
public:
    // A new size clears the screen
    void resize(int newCols, int newRows) {
        if (newCols == cols && newRows == rows) { return; }
        cols = newCols;
        rows = newRows;
        cells.assign((size_t)cols * rows, 0.0f);
    }

    void clear() { std::fill(cells.begin(), cells.end(), 0.0f); }

    void fade(float factor) {
        for (auto& c : cells) { c *= factor; }
    }

    // Light a column between two heights, 0 = top and 1 = bottom of the screen
    void light(int col, float y0, float y1) {
        int a = std::clamp<int>((int)(std::min(y0, y1) * rows), 0, rows - 1);
        int b = std::clamp<int>((int)(std::max(y0, y1) * rows), 0, rows - 1);
        for (int r = a; r <= b; r++) { cells[(size_t)col * rows + r] = 1.0f; }
    }

    // color(row centre 0..1) gives the colour at full brightness. Equal neighbours are drawn as one rectangle
    template <typename Color>
    void draw(ImDrawList* dl, ImVec2 p0, ImVec2 size, Color color) const {
        float w = size.x / cols, h = size.y / rows;
        for (int c = 0; c < cols; c++) {
            int start = 0;
            int level = 0;
            ImU32 col = 0;
            for (int r = 0; r <= rows; r++) {
                int l = (r < rows) ? (int)ceilf(cells[(size_t)c * rows + r] * LEVELS - LEVELS * THRESHOLD) : 0;
                l = std::max(l, 0);
                ImU32 cur = l ? color((r + 0.5f) / rows) : 0;
                if (l == level && cur == col) { continue; }
                if (level) {
                    ImU32 alpha = std::min(255, 255 * level / (int)(LEVELS * (1.0f - THRESHOLD)));
                    dl->AddRectFilled(ImVec2(p0.x + c * w, p0.y + start * h), ImVec2(p0.x + (c + 1) * w, p0.y + r * h),
                                      (col & ~IM_COL32_A_MASK) | (alpha << IM_COL32_A_SHIFT));
                }
                start = r;
                level = l;
                col = cur;
            }
        }
    }

private:
    static constexpr int LEVELS = 8;            // Brightness steps
    static constexpr float THRESHOLD = 0.06f;   // Fainter than this is off

    std::vector<float> cells;
    int cols = 0, rows = 0;
};
