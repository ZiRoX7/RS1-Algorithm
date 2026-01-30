#pragma once

#include <array>
#include <utility>

namespace cube {

// Cube dimensions
constexpr int FACES_COUNT = 6;
constexpr int ROWS_COUNT = 3;
constexpr int COLS_COUNT = 3;

// Special positions
constexpr int CENTER_ROW = 1;
constexpr int CENTER_COL = 1;

// Row indices
constexpr int TOP_ROW = 0;
constexpr int MIDDLE_ROW = 1;
constexpr int BOTTOM_ROW = 2;

// Column indices
constexpr int LEFT_COL = 0;
constexpr int RIGHT_COL = 2;

// Border indices (for border_cells array)
constexpr int TOP_BORDER = 0;
constexpr int RIGHT_BORDER = 1;
constexpr int BOTTOM_BORDER = 2;
constexpr int LEFT_BORDER = 3;

// Face indices
constexpr int BOTTOM_FACE = 0;
constexpr int FRONT_FACE = 1;
constexpr int RIGHT_FACE = 2;
constexpr int BACK_FACE = 3;
constexpr int LEFT_FACE = 4;
constexpr int TOP_FACE = 5;

// Color visualization
constexpr const char* COLOR_LETTERS[] = {"W", "B", "R", "G", "O", "Y"};
constexpr const char* COLOR_EMOJI[] = {"⬜", "🟦", "🟥", "🟩", "🟧", "🟨"};

// Adjacent face pairs (clockwise order starting from FRONT+RIGHT)
constexpr std::array<std::pair<int, int>, 4> ADJACENT_FACE_PAIRS = {{
    {FRONT_FACE, RIGHT_FACE},
    {RIGHT_FACE, BACK_FACE},
    {BACK_FACE, LEFT_FACE},
    {LEFT_FACE, FRONT_FACE}
}};

// Edge positions on a face (top, right, bottom, left)
constexpr std::array<std::pair<int, int>, 4> EDGE_POSITIONS = {{
    {TOP_ROW, CENTER_COL},
    {MIDDLE_ROW, RIGHT_COL},
    {BOTTOM_ROW, CENTER_COL},
    {MIDDLE_ROW, LEFT_COL}
}};

// Corner positions on a face
constexpr std::array<std::pair<int, int>, 4> CORNER_POSITIONS = {{
    {TOP_ROW, LEFT_COL},
    {TOP_ROW, RIGHT_COL},
    {BOTTOM_ROW, LEFT_COL},
    {BOTTOM_ROW, RIGHT_COL}
}};

} // namespace cube
