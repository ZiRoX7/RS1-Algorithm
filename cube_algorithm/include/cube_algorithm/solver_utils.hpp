#pragma once

#include "cube_structure/structs.hpp"
#include "cube_structure/cube_movements.hpp"
#include "cube_structure/constants.hpp"
#include <memory>

namespace solver_utils {

/**
 * Check if a specific row of a face is complete (all same color as face color)
 * @param face The face to check
 * @param row The row index (0=top, 1=middle, 2=bottom)
 * @return true if all cells in the row match the face color
 */
bool is_row_complete(const face_t* face, int row);

/**
 * Check if a specific row is complete on all 4 side faces (front, right, back, left)
 * @param cube The cube to check
 * @param row The row index (0=top, 1=middle, 2=bottom)
 * @return true if the row is complete on all side faces
 */
bool are_side_rows_complete(const cube_t& cube, int row);

/**
 * Align the top face by rotating it so that source_face aligns with destination_face
 * @param movements Shared pointer to the CubeMovements instance
 * @param source_face The current face position
 * @param destination_face The target face position
 */
void align_top_face(
    std::shared_ptr<cube_structure::CubeMovements>& movements,
    face_t* source_face,
    face_t* destination_face);

} // namespace solver_utils
