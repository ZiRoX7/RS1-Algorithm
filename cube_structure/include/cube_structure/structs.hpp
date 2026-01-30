#pragma once

#include "cube_structure/constants.hpp"
#include <memory>

// Direction enum for neighbor lookup
enum class Direction : int {
    BOTTOM = 0,
    LEFT = 1,
    TOP = 2,
    RIGHT = 3,
    OPPOSITE = 4
};

// Face enum for identifying cube faces
enum class Face : int {
    BOTTOM = 0,
    FRONT = 1,
    RIGHT = 2,
    BACK = 3,
    LEFT = 4,
    TOP = 5
};

// Neighbor lookup table: FACE_NEIGHBORS[face][direction] = neighbor_face_index
// Directions: BOTTOM, LEFT, TOP, RIGHT, OPPOSITE
constexpr int FACE_NEIGHBORS[6][5] = {
    {3, 4, 1, 2, 5},  // BOTTOM (0)
    {0, 4, 5, 2, 3},  // FRONT (1)
    {0, 1, 5, 3, 4},  // RIGHT (2)
    {0, 2, 5, 4, 1},  // BACK (3)
    {0, 3, 5, 1, 2},  // LEFT (4)
    {1, 4, 3, 2, 0}   // TOP (5)
};

// Forward declarations
struct face_t;
struct position_t;

// Cell position within a face
struct position_t {
    face_t* face;
    int row;
    int col;
};

// Individual cell of the cube
struct cell_t {
    int color;
    cell_t* neighbor_cell = nullptr;      // Adjacent cell on neighboring face (for edges)
    cell_t* diagonal_neighbor = nullptr;  // Second neighbor (for corners)
    position_t position;
};

// Single face of the cube (3x3 grid)
struct face_t {
    std::unique_ptr<cell_t> cells[cube::ROWS_COUNT][cube::COLS_COUNT];
    face_t* adjacent_top;
    face_t* adjacent_bottom;
    face_t* adjacent_left;
    face_t* adjacent_right;
    face_t* opposite;
    cell_t* border_cells[4][cube::ROWS_COUNT];  // Border cells: {0=top, 1=right, 2=bottom, 3=left}
    int face_color;
};

// Complete cube structure with 6 faces
struct cube_t {
    std::unique_ptr<face_t> faces[cube::FACES_COUNT];
};
