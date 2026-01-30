#include "cube_algorithm/pll_recognizer.hpp"

namespace pll {

PLLRecognizer::PLLRecognizer(cube_t& cube)
    : cube_(cube)
    , front_face_(cube.faces[cube::FRONT_FACE].get())
{
}

std::optional<PLLRecognitionResult> PLLRecognizer::recognize() {
    // If all top rows are complete, cube is already solved (no PLL needed)
    if (top_rows_complete()) {
        return std::nullopt;
    }

    // Try each category of PLL cases in order
    if (corners_positioned()) {
        return recognize_edges_permutation();
    }

    if (auto result = recognize_complete_row_cases()) {
        return result;
    }

    if (auto result = recognize_positioned_corners_cases()) {
        return result;
    }

    return recognize_diagonal_cases();
}

bool PLLRecognizer::corners_positioned() {
    face_t* face = front_face_;
    for (int i = 0; i < 4; i++) {
        int left_color = FACE_NEIGHBORS[face->cells[cube::TOP_ROW][cube::LEFT_COL]->color][static_cast<int>(Direction::LEFT)];
        if (face->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face->cells[cube::TOP_ROW][cube::RIGHT_COL]->color
            && face->adjacent_left->cells[cube::TOP_ROW][cube::RIGHT_COL]->color == left_color) {
            face = face->adjacent_left;
        } else {
            return false;
        }
    }
    return true;
}

bool PLLRecognizer::top_rows_complete() {
    face_t* face = front_face_;
    for (int i = 0; i < 4; i++) {
        if (!is_row_solved(face)) {
            return false;
        }
        face = face->adjacent_left;
    }
    return true;
}

face_t* PLLRecognizer::find_solved_face() {
    face_t* face = front_face_;
    for (int i = 0; i < 4; i++) {
        if (is_row_solved(face)) {
            return face;
        }
        face = face->adjacent_left;
    }
    return nullptr;
}

face_t* PLLRecognizer::find_corner_pair_face() {
    face_t* face = front_face_;
    for (int i = 0; i < 4; i++) {
        if (face->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face->cells[cube::TOP_ROW][cube::RIGHT_COL]->color) {
            return face;
        }
        face = face->adjacent_left;
    }
    return nullptr;
}

face_t* PLLRecognizer::find_aligned_face() {
    face_t* face = front_face_;
    for (int i = 0; i < 4; i++) {
        if (has_aligned_pair(face)) {
            return face;
        }
        face = face->adjacent_left;
    }
    return nullptr;
}

bool PLLRecognizer::has_aligned_pair(face_t* face) {
    return face->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face->cells[cube::TOP_ROW][cube::CENTER_COL]->color
        || face->cells[cube::TOP_ROW][cube::RIGHT_COL]->color == face->cells[cube::TOP_ROW][cube::CENTER_COL]->color;
}

bool PLLRecognizer::is_row_solved(face_t* face) {
    return face->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face->cells[cube::TOP_ROW][cube::CENTER_COL]->color
        && face->cells[cube::TOP_ROW][cube::CENTER_COL]->color == face->cells[cube::TOP_ROW][cube::RIGHT_COL]->color;
}

std::optional<PLLRecognitionResult> PLLRecognizer::recognize_edges_permutation() {
    // Corners are positioned, so we have edge-only permutations (H, Z, Ua, Ub)
    face_t* complete_top_face = find_solved_face();

    if (complete_top_face == nullptr) {
        // No complete top row - check for H or Z perm
        if (cube_.faces[cube::FRONT_FACE]->cells[cube::TOP_ROW][cube::CENTER_COL]->color == cube_.faces[cube::BACK_FACE]->cells[cube::TOP_ROW][cube::LEFT_COL]->color
            && cube_.faces[cube::RIGHT_FACE]->cells[cube::TOP_ROW][cube::CENTER_COL]->color == cube_.faces[cube::LEFT_FACE]->cells[cube::TOP_ROW][cube::LEFT_COL]->color) {
            // H perm - opposite edges need to swap
            return PLLRecognitionResult{&H_PERM, cube_.faces[cube::FRONT_FACE].get()};
        } else {
            // Z perm - adjacent edges need to swap
            face_t* front;
            if (cube_.faces[cube::FRONT_FACE]->cells[cube::TOP_ROW][cube::CENTER_COL]->color == cube_.faces[cube::RIGHT_FACE]->cells[cube::TOP_ROW][cube::LEFT_COL]->color
                && cube_.faces[cube::LEFT_FACE]->cells[cube::TOP_ROW][cube::CENTER_COL]->color == cube_.faces[cube::BACK_FACE]->cells[cube::TOP_ROW][cube::LEFT_COL]->color) {
                front = cube_.faces[cube::FRONT_FACE].get();
            } else {
                front = cube_.faces[cube::LEFT_FACE].get();
            }
            return PLLRecognitionResult{&Z_PERM, front};
        }
    } else {
        // One complete top row - Ua or Ub perm
        complete_top_face = complete_top_face->opposite;
        if (complete_top_face->adjacent_left->cells[cube::TOP_ROW][cube::CENTER_COL]->color == complete_top_face->cells[cube::TOP_ROW][cube::LEFT_COL]->color
            && complete_top_face->adjacent_right->cells[cube::TOP_ROW][cube::CENTER_COL]->color == complete_top_face->adjacent_left->cells[cube::TOP_ROW][cube::LEFT_COL]->color) {
            // Ua perm
            return PLLRecognitionResult{&UA_PERM, complete_top_face};
        } else {
            // Ub perm
            return PLLRecognitionResult{&UB_PERM, complete_top_face};
        }
    }
}

std::optional<PLLRecognitionResult> PLLRecognizer::recognize_complete_row_cases() {
    face_t* face_to_check = find_solved_face();
    if (face_to_check == nullptr) {
        return std::nullopt;
    }

    bool near_left = has_aligned_pair(face_to_check->adjacent_left);
    bool near_right = has_aligned_pair(face_to_check->adjacent_right);
    bool opposite = has_aligned_pair(face_to_check->opposite);

    if (!near_right && !opposite && !near_left) {
        // F perm
        return PLLRecognitionResult{&F_PERM, face_to_check};
    }

    if (face_to_check->adjacent_left->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face_to_check->adjacent_left->cells[cube::TOP_ROW][cube::CENTER_COL]->color
        && face_to_check->adjacent_right->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face_to_check->adjacent_right->cells[cube::TOP_ROW][cube::CENTER_COL]->color
        && face_to_check->adjacent_right->adjacent_right->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face_to_check->adjacent_right->adjacent_right->cells[cube::TOP_ROW][cube::CENTER_COL]->color) {
        // Ja perm
        return PLLRecognitionResult{&JA_PERM, face_to_check};
    }

    // Jb perm
    return PLLRecognitionResult{&JB_PERM, face_to_check->adjacent_right};
}

std::optional<PLLRecognitionResult> PLLRecognizer::recognize_positioned_corners_cases() {
    face_t* face_to_check = find_corner_pair_face();
    if (face_to_check == nullptr) {
        return std::nullopt;
    }

    bool near_left = has_aligned_pair(face_to_check->adjacent_left);
    bool near_right = has_aligned_pair(face_to_check->adjacent_right);
    bool opposite = has_aligned_pair(face_to_check->opposite);

    if (near_right && opposite && !near_left) {
        // Aa perm
        return PLLRecognitionResult{&AA_PERM, face_to_check->opposite};
    }

    if (!near_right && opposite && near_left) {
        // Ab perm
        return PLLRecognitionResult{&AB_PERM, face_to_check->adjacent_left};
    }

    if (near_right && !opposite && !near_left) {
        face_t* front = face_to_check->adjacent_right;
        if (face_to_check->adjacent_right->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face_to_check->adjacent_right->cells[cube::TOP_ROW][cube::CENTER_COL]->color) {
            // Ra perm
            return PLLRecognitionResult{&RA_PERM, front};
        } else {
            // Ga perm
            return PLLRecognitionResult{&GA_PERM, front};
        }
    }

    if (!near_left && opposite && !near_right) {
        face_t* front = face_to_check->adjacent_right;
        if (face_to_check->adjacent_right->adjacent_right->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face_to_check->adjacent_right->adjacent_right->cells[cube::TOP_ROW][cube::CENTER_COL]->color) {
            // Gd perm
            return PLLRecognitionResult{&GD_PERM, front};
        } else {
            // Gb perm
            return PLLRecognitionResult{&GB_PERM, front};
        }
    }

    if (near_left && !opposite && !near_right) {
        face_t* front = face_to_check->adjacent_right;
        if (face_to_check->adjacent_left->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face_to_check->adjacent_left->cells[cube::TOP_ROW][cube::CENTER_COL]->color) {
            // Gc perm
            return PLLRecognitionResult{&GC_PERM, front};
        } else {
            // Rb perm
            return PLLRecognitionResult{&RB_PERM, front};
        }
    }

    // T perm (default case for positioned corners)
    return PLLRecognitionResult{&T_PERM, face_to_check->adjacent_right};
}

std::optional<PLLRecognitionResult> PLLRecognizer::recognize_diagonal_cases() {
    face_t* face_to_check = find_aligned_face();

    if (face_to_check == nullptr) {
        // E perm - no aligned corner-edge pairs
        face_t* front;
        if (cube_.faces[cube::FRONT_FACE]->adjacent_right->cells[cube::TOP_ROW][cube::LEFT_COL]->color == cube_.faces[cube::FRONT_FACE]->cells[cube::TOP_ROW][cube::CENTER_COL]->color) {
            front = cube_.faces[cube::FRONT_FACE].get();
        } else if (cube_.faces[cube::RIGHT_FACE]->adjacent_right->cells[cube::TOP_ROW][cube::LEFT_COL]->color == cube_.faces[cube::RIGHT_FACE]->cells[cube::TOP_ROW][cube::CENTER_COL]->color) {
            front = cube_.faces[cube::RIGHT_FACE].get();
        } else if (cube_.faces[cube::LEFT_FACE]->adjacent_right->cells[cube::TOP_ROW][cube::LEFT_COL]->color == cube_.faces[cube::LEFT_FACE]->cells[cube::TOP_ROW][cube::CENTER_COL]->color) {
            front = cube_.faces[cube::LEFT_FACE].get();
        } else {
            front = cube_.faces[cube::BACK_FACE].get();
        }
        return PLLRecognitionResult{&E_PERM, front};
    }

    bool near_left = has_aligned_pair(face_to_check->adjacent_left);
    bool near_right = has_aligned_pair(face_to_check->adjacent_right);
    bool opposite = has_aligned_pair(face_to_check->opposite);

    if (near_left && opposite && near_right) {
        // Na or Nb perm
        if (face_to_check->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face_to_check->cells[cube::TOP_ROW][cube::CENTER_COL]->color
            && face_to_check->adjacent_left->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face_to_check->adjacent_left->cells[cube::TOP_ROW][cube::CENTER_COL]->color
            && face_to_check->opposite->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face_to_check->opposite->cells[cube::TOP_ROW][cube::CENTER_COL]->color
            && face_to_check->adjacent_right->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face_to_check->adjacent_right->cells[cube::TOP_ROW][cube::CENTER_COL]->color) {
            // Nb perm
            return PLLRecognitionResult{&NB_PERM, face_to_check};
        } else {
            // Na perm
            return PLLRecognitionResult{&NA_PERM, face_to_check};
        }
    }

    // V or Y perm
    if (face_to_check->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face_to_check->cells[cube::TOP_ROW][cube::CENTER_COL]->color
        && face_to_check->adjacent_left->cells[cube::TOP_ROW][cube::RIGHT_COL]->color == face_to_check->adjacent_left->cells[cube::TOP_ROW][cube::CENTER_COL]->color) {
        // V Perm
        return PLLRecognitionResult{&V_PERM, face_to_check};
    }

    if (face_to_check->cells[cube::TOP_ROW][cube::RIGHT_COL]->color == face_to_check->cells[cube::TOP_ROW][cube::CENTER_COL]->color
        && face_to_check->adjacent_right->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face_to_check->adjacent_right->cells[cube::TOP_ROW][cube::CENTER_COL]->color) {
        // V Perm
        return PLLRecognitionResult{&V_PERM, face_to_check->adjacent_right};
    }

    if (face_to_check->cells[cube::TOP_ROW][cube::RIGHT_COL]->color == face_to_check->cells[cube::TOP_ROW][cube::CENTER_COL]->color
        && face_to_check->adjacent_left->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face_to_check->adjacent_left->cells[cube::TOP_ROW][cube::CENTER_COL]->color) {
        // Y Perm
        return PLLRecognitionResult{&Y_PERM, face_to_check->adjacent_left};
    }

    if (face_to_check->cells[cube::TOP_ROW][cube::LEFT_COL]->color == face_to_check->cells[cube::TOP_ROW][cube::CENTER_COL]->color
        && face_to_check->adjacent_right->cells[cube::TOP_ROW][cube::RIGHT_COL]->color == face_to_check->adjacent_right->cells[cube::TOP_ROW][cube::CENTER_COL]->color) {
        // Y Perm
        return PLLRecognitionResult{&Y_PERM, face_to_check};
    }

    // Should not reach here if all cases are covered
    return std::nullopt;
}

} // namespace pll
