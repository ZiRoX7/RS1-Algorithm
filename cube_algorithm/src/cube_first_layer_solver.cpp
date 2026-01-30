#include "cube_algorithm/cube_first_layer_solver.hpp"

CubeFirstLayerSolver::CubeFirstLayerSolver() : Node("cube_first_layer_solver") {
    RCLCPP_DEBUG(this->get_logger(), "CubeFirstLayerSolver initialized");
}

void CubeFirstLayerSolver::solve_first_layer(cube_t& cube) {
    RCLCPP_DEBUG(this->get_logger(), "Starting first layer solve");
    std::array<corner_state_t, 4> corners{};
    for (int j = 0; j < 4; j++) {
        corners[j].is_solved = false;
    }
    for (int i = 0; i < 4; i++) {
        refresh_corner_status(cube, corners);
        cell_t* target_corner = select_next_corner(corners);
        if (!target_corner) {
            if (is_first_layer_complete(cube.faces[cube::BOTTOM_FACE].get())) {
                break;
            }
        } else {
            setup_corner(cube, target_corner);
        }
    }
    RCLCPP_DEBUG(this->get_logger(), "First layer solve completed");
}

bool CubeFirstLayerSolver::check_first_layer(cube_t& cube) {
    return solver_utils::are_side_rows_complete(cube, cube::BOTTOM_ROW);
}

bool CubeFirstLayerSolver::is_first_layer_complete(face_t* cross_face) {
    for (int i = 0; i < 3; i++) {
        if (!(cross_face->border_cells[cube::TOP_BORDER][i]->color == cross_face->adjacent_top->face_color &&
              cross_face->border_cells[cube::RIGHT_BORDER][i]->color == cross_face->adjacent_right->face_color &&
              cross_face->border_cells[cube::BOTTOM_BORDER][i]->color == cross_face->adjacent_bottom->face_color &&
              cross_face->border_cells[cube::LEFT_BORDER][i]->color == cross_face->adjacent_left->face_color)) {
            return false;
        }
    }
    return true;
}

cell_t* CubeFirstLayerSolver::select_next_corner(std::array<corner_state_t, 4>& corners) {
    corner_state_t* target_corner = nullptr;
    for (int i = 0; i < 4; i++) {
        if (!corners[i].is_solved) {
            if (corners[i].corner->position.face->face_color == cube::BOTTOM_FACE &&
                corners[i].corner->neighbor_cell->color == corners[i].corner->neighbor_cell->position.face->face_color &&
                corners[i].corner->diagonal_neighbor->color == corners[i].corner->diagonal_neighbor->position.face->face_color) {
                corners[i].is_solved = true;
            } else if (corners[i].corner->position.face->face_color != cube::TOP_FACE &&
                       corners[i].corner->position.face->face_color != cube::BOTTOM_FACE &&
                       corners[i].corner->position.row == cube::TOP_ROW) {
                corners[i].is_solved = true;
                return corners[i].corner;
            } else {
                target_corner = &corners[i];
            }
        }
    }
    if (target_corner) {
        target_corner->is_solved = true;
        return target_corner->corner;
    }
    return nullptr;
}

void CubeFirstLayerSolver::setup_corner(cube_t& cube, cell_t* target_corner) {
    int color_1 = target_corner->neighbor_cell->color;
    int color_2 = target_corner->diagonal_neighbor->color;
    int face_color = target_corner->position.face->face_color;

    if (face_color == cube::TOP_FACE) {
        orient_corner_from_top(cube, target_corner);
        insert_corner(cube, find_corner(cube, cube::BOTTOM_FACE, color_1, color_2));
        return;
    }

    if (face_color == cube::BOTTOM_FACE) {
        extract_corner_from_bottom(target_corner);
        insert_corner(cube, find_corner(cube, cube::BOTTOM_FACE, color_1, color_2));
        return;
    }

    if (target_corner->position.row == cube::BOTTOM_ROW) {
        extract_corner_from_side(cube, target_corner, color_1, color_2);
    }

    insert_corner(cube, find_corner(cube, cube::BOTTOM_FACE, color_1, color_2));
}

void CubeFirstLayerSolver::extract_corner_from_bottom(cell_t* corner) {
    bool is_left = corner->neighbor_cell->position.col == cube::LEFT_COL;
    face_t* side = is_left
        ? corner->neighbor_cell->position.face->adjacent_left
        : corner->neighbor_cell->position.face->adjacent_right;

    movements_->rotate_face(side, !is_left);
    movements_->rotate_face(corner->neighbor_cell->position.face->adjacent_top, !is_left);
    movements_->rotate_face(side, is_left);
}

void CubeFirstLayerSolver::extract_corner_from_side(cube_t& cube, cell_t* corner, int color_1, int color_2) {
    bool is_left = corner->position.col == cube::LEFT_COL;
    face_t* side = is_left
        ? corner->position.face->adjacent_left
        : corner->position.face->adjacent_right;

    movements_->rotate_face(side, !is_left);
    movements_->rotate_face(corner->position.face->adjacent_top, !is_left);
    movements_->rotate_face(side, is_left);
    orient_corner_from_top(cube, find_corner(cube, cube::BOTTOM_FACE, color_1, color_2));
}

void CubeFirstLayerSolver::orient_corner_from_top(cube_t& cube, cell_t* corner_to_position) {
    int color_1 = corner_to_position->neighbor_cell->color;
    int color_2 = corner_to_position->diagonal_neighbor->color;

    solver_utils::align_top_face(movements_, corner_to_position->neighbor_cell->position.face, cube.faces[color_2].get());
    corner_to_position = find_corner(cube, cube::BOTTOM_FACE, color_1, color_2);

    if (corner_to_position->neighbor_cell->position.col == cube::LEFT_COL) {
        movements_->rotate_face(corner_to_position->neighbor_cell->position.face->adjacent_left, false);
        movements_->rotate_face(corner_to_position->position.face, false);
        movements_->rotate_face(corner_to_position->position.face, false);
        movements_->rotate_face(corner_to_position->neighbor_cell->position.face->adjacent_left, true);
    } else {
        movements_->rotate_face(corner_to_position->neighbor_cell->position.face->adjacent_right, true);
        movements_->rotate_face(corner_to_position->position.face, false);
        movements_->rotate_face(corner_to_position->position.face, false);
        movements_->rotate_face(corner_to_position->neighbor_cell->position.face->adjacent_right, false);
    }
}

void CubeFirstLayerSolver::insert_corner(cube_t& cube, cell_t* corner_to_place) {
    int color_1 = corner_to_place->neighbor_cell->color;
    int color_2 = corner_to_place->diagonal_neighbor->color;
    cell_t* side_cell;
    cell_t* top_cell;
    if (corner_to_place->diagonal_neighbor->position.face->face_color != cube::TOP_FACE) {
        side_cell = corner_to_place->diagonal_neighbor;
        top_cell = corner_to_place->neighbor_cell;
    } else {
        side_cell = corner_to_place->neighbor_cell;
        top_cell = corner_to_place->diagonal_neighbor;
    }
    solver_utils::align_top_face(movements_, side_cell->position.face, cube.faces[top_cell->color].get());
    cell_t* current_corner = find_corner(cube, cube::BOTTOM_FACE, color_1, color_2);
    face_t* face_to_turn = current_corner->position.face->opposite;
    if (corner_to_place->position.col == cube::LEFT_COL) {
        movements_->rotate_face(face_to_turn, false);
        movements_->rotate_face(current_corner->position.face->adjacent_top, true);
        movements_->rotate_face(face_to_turn, true);
    } else {
        movements_->rotate_face(face_to_turn, true);
        movements_->rotate_face(current_corner->position.face->adjacent_top, false);
        movements_->rotate_face(face_to_turn, false);
    }
}

void CubeFirstLayerSolver::refresh_corner_status(cube_t& cube, std::array<corner_state_t, 4>& corners) {
    for (int i = 0; i < 4; i++) {
        auto [f1, f2] = cube::ADJACENT_FACE_PAIRS[i];
        corners[i].corner = find_corner(cube, cube::BOTTOM_FACE,
            cube.faces[f1]->face_color, cube.faces[f2]->face_color);
    }
}

bool CubeFirstLayerSolver::matches_colors(cell_t* cell, int color_1, int color_2) {
    return (cell->neighbor_cell->color == color_1 && cell->diagonal_neighbor->color == color_2) ||
           (cell->diagonal_neighbor->color == color_1 && cell->neighbor_cell->color == color_2);
}

cell_t* CubeFirstLayerSolver::find_corner(cube_t& cube, int cross_color, int color_1, int color_2) {
    constexpr std::array<std::pair<int, int>, 4> corner_positions = {{
        {cube::TOP_ROW, cube::LEFT_COL},
        {cube::TOP_ROW, cube::RIGHT_COL},
        {cube::BOTTOM_ROW, cube::LEFT_COL},
        {cube::BOTTOM_ROW, cube::RIGHT_COL}
    }};

    for (int i = 0; i < cube::FACES_COUNT; i++) {
        for (const auto& [row, col] : corner_positions) {
            cell_t* cell = cube.faces[i]->cells[row][col].get();
            if (cell->color == cross_color && matches_colors(cell, color_1, color_2)) {
                return cell;
            }
        }
    }
    return nullptr;
}
