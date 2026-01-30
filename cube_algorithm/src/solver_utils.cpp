#include "cube_algorithm/solver_utils.hpp"

namespace solver_utils {

bool is_row_complete(const face_t* face, int row) {
    return face->cells[row][cube::LEFT_COL]->color == face->cells[row][cube::CENTER_COL]->color &&
           face->cells[row][cube::CENTER_COL]->color == face->cells[row][cube::RIGHT_COL]->color &&
           face->cells[row][cube::LEFT_COL]->color == face->face_color;
}

bool are_side_rows_complete(const cube_t& cube, int row) {
    for (int i = cube::FRONT_FACE; i <= cube::LEFT_FACE; ++i) {
        if (!is_row_complete(cube.faces[i].get(), row)) {
            return false;
        }
    }
    return true;
}

void align_top_face(
    std::shared_ptr<cube_structure::CubeMovements>& movements,
    face_t* source_face,
    face_t* destination_face) {
    if (source_face->face_color != destination_face->face_color) {
        if (source_face->adjacent_left->face_color == destination_face->face_color) {
            movements->rotate_face(source_face->adjacent_top, true);
        } else if (source_face->adjacent_right->face_color == destination_face->face_color) {
            movements->rotate_face(source_face->adjacent_top, false);
        } else {
            movements->rotate_face(source_face->adjacent_top, true);
            movements->rotate_face(source_face->adjacent_top, true);
        }
    }
}

} // namespace solver_utils
