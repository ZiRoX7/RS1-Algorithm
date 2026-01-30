#include "cube_algorithm/cube_oll_solver.hpp"

CubeOllSolver::CubeOllSolver() : Node("cube_oll_solver") {
    RCLCPP_DEBUG(this->get_logger(), "CubeOllSolver initialized");
}

void CubeOllSolver::solve_oll(cube_t& cube) {
    RCLCPP_DEBUG(this->get_logger(), "Starting OLL solve");
    face_t* top = cube.faces[cube::TOP_FACE].get();

    if (!has_top_cross(top)) {
        orient_edges(find_oriented_edge(top), top);
    }

    while (!is_oll_complete(top)) {
        apply_sune_for_corners(cube, top);
    }

    RCLCPP_DEBUG(this->get_logger(), "OLL solve completed");
}

bool CubeOllSolver::is_oll_complete(face_t* top_face) {
    return are_corners_oriented(top_face) && has_top_cross(top_face);
}

void CubeOllSolver::apply_sune_for_corners([[maybe_unused]] cube_t& cube, face_t* top_face) {
    cell_t* corner = find_oriented_corner(top_face);

    if (!corner) {
        sune_algorithm(top_face->adjacent_bottom);
        return;
    }

    face_t* front = get_front_face_for_corner(corner);
    face_t* target = find_sune_target(front, corner->color);
    sune_algorithm(target);
}

face_t* CubeOllSolver::get_front_face_for_corner(cell_t* corner) {
    if (corner->neighbor_cell->position.col == cube::LEFT_COL) {
        return corner->neighbor_cell->position.face;
    }
    return corner->diagonal_neighbor->position.face;
}

face_t* CubeOllSolver::find_sune_target(face_t* front, int color) {
    cell_t* left_corner = front->adjacent_left->cells[cube::TOP_ROW][cube::LEFT_COL].get();
    cell_t* right_corner = front->adjacent_right->cells[cube::TOP_ROW][cube::LEFT_COL].get();
    cell_t* opposite_corner = front->opposite->cells[cube::TOP_ROW][cube::LEFT_COL].get();

    bool left_unoriented = left_corner->neighbor_cell->color != color;
    bool right_unoriented = right_corner->neighbor_cell->color != color;
    bool opposite_unoriented = opposite_corner->neighbor_cell->color != color;

    // All 3 other corners unoriented - use current front
    if (left_unoriented && right_unoriented && opposite_unoriented) {
        return front;
    }

    // At least one adjacent corner unoriented
    if (left_unoriented || right_unoriented) {
        if (left_corner->color != color) {
            return left_corner->position.face;
        }
        if (right_corner->color != color) {
            return right_corner->position.face;
        }
        return opposite_corner->position.face;
    }

    // Default case
    return front->adjacent_bottom;
}


bool CubeOllSolver::check_oll(cube_t& cube) {
    face_t* top = cube.faces[cube::TOP_FACE].get();
    for (int row = 0; row < cube::ROWS_COUNT; row++) {
        for (int col = 0; col < cube::COLS_COUNT; col++) {
            if (top->cells[row][col]->color != top->face_color) {
                return false;
            }
        }
    }
    return true;
}

bool CubeOllSolver::are_corners_oriented(face_t* top_face) {
    for (const auto& [row, col] : cube::CORNER_POSITIONS) {
        if (top_face->cells[row][col]->color != top_face->face_color) {
            return false;
        }
    }
    return true;
}

bool CubeOllSolver::has_top_cross(face_t* top_face) {
    for (const auto& [row, col] : cube::EDGE_POSITIONS) {
        if (top_face->cells[row][col]->color != top_face->face_color) {
            return false;
        }
    }
    return true;
}

void CubeOllSolver::orient_edges(cell_t* oriented_edge, face_t* top_face) {
    if (!oriented_edge) {
        line_algorithm(top_face->adjacent_bottom);
        oriented_edge = find_oriented_edge(top_face);
        if (!oriented_edge) return;
    }

    face_t* edge_face = oriented_edge->neighbor_cell->position.face;
    cell_t* left_edge = edge_face->adjacent_left->cells[cube::TOP_ROW][cube::CENTER_COL].get();
    cell_t* right_edge = edge_face->adjacent_right->cells[cube::TOP_ROW][cube::CENTER_COL].get();

    if (left_edge->neighbor_cell->color == oriented_edge->color) {
        l_algorithm(edge_face->adjacent_left);
        return;
    }
    if (right_edge->neighbor_cell->color == oriented_edge->color) {
        l_algorithm(edge_face);
        return;
    }
    line_algorithm(edge_face->adjacent_right);
}


void CubeOllSolver::line_algorithm(face_t* front_face) {
    RCLCPP_DEBUG(this->get_logger(), "Applying OLL line algorithm");
    movements_->rotate_face(front_face, true);
    movements_->rotate_face(front_face->adjacent_right, true);
    movements_->rotate_face(front_face->adjacent_top, true);

    movements_->rotate_face(front_face->adjacent_right, false);
    movements_->rotate_face(front_face->adjacent_top, false);
    movements_->rotate_face(front_face, false);
}

void CubeOllSolver::l_algorithm(face_t* front_face) {
    RCLCPP_DEBUG(this->get_logger(), "Applying OLL L algorithm");
    movements_->rotate_face(front_face->opposite, true);
    movements_->rotate_face(front_face->adjacent_top, true);
    movements_->rotate_face(front_face->adjacent_left, true);

    movements_->rotate_face(front_face->adjacent_top, false);
    movements_->rotate_face(front_face->adjacent_left, false);
    movements_->rotate_face(front_face->opposite, false);
}

void CubeOllSolver::sune_algorithm(face_t* front_face) {
    RCLCPP_DEBUG(this->get_logger(), "Applying OLL Sune algorithm");
    movements_->rotate_face(front_face->adjacent_right, true);
    movements_->rotate_face(front_face->adjacent_top, true);
    movements_->rotate_face(front_face->adjacent_right, false);
    movements_->rotate_face(front_face->adjacent_top, true);
    movements_->rotate_face(front_face->adjacent_right, true);
    movements_->rotate_face(front_face->adjacent_top, true);
    movements_->rotate_face(front_face->adjacent_top, true);
    movements_->rotate_face(front_face->adjacent_right, false);
}

cell_t* CubeOllSolver::find_oriented_edge(face_t* top_face) {
    for (const auto& [row, col] : cube::EDGE_POSITIONS) {
        if (top_face->cells[row][col]->color == top_face->face_color) {
            return top_face->cells[row][col].get();
        }
    }
    return nullptr;
}

cell_t* CubeOllSolver::find_oriented_corner(face_t* top_face) {
    for (const auto& [row, col] : cube::CORNER_POSITIONS) {
        if (top_face->cells[row][col]->color == top_face->face_color) {
            return top_face->cells[row][col].get();
        }
    }
    return nullptr;
}
