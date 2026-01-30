#include "cube_algorithm/cube_second_layer_solver.hpp"

CubeSecondLayerSolver::CubeSecondLayerSolver() : Node("cube_second_layer_solver") {
    RCLCPP_DEBUG(this->get_logger(), "CubeSecondLayerSolver initialized");
}

bool CubeSecondLayerSolver::check_second_layer(cube_t& cube) {
    return solver_utils::are_side_rows_complete(cube, cube::MIDDLE_ROW);
}

void CubeSecondLayerSolver::solve_second_layer(cube_t& cube) {
    RCLCPP_DEBUG(this->get_logger(), "Starting second layer solve");

    if (solver_utils::are_side_rows_complete(cube, cube::MIDDLE_ROW)) {
        RCLCPP_DEBUG(this->get_logger(), "Second layer solve completed");
        return;
    }

    std::array<edge_state_t, 4> edges{};
    for (int j = 0; j < 4; j++) {
        edges[j].is_solved = false;
    }

    for (int i = 0; i < 4; i++) {
        refresh_edge_status(cube, edges);
        cell_t* target = select_next_edge(edges);

        if (!target && is_layer_complete(cube)) break;
        if (!target) continue;

        place_edge(cube, target);
    }

    RCLCPP_DEBUG(this->get_logger(), "Second layer solve completed");
}

void CubeSecondLayerSolver::place_edge(cube_t& cube, cell_t* target) {
    int color_1 = target->color;
    int color_2 = target->neighbor_cell->color;

    if (target->position.row == cube::MIDDLE_ROW) {
        insert_edge(target, true);
        target = find_edge(cube, color_1, color_2);
    }

    solver_utils::align_top_face(movements_, target->position.face, cube.faces[target->color].get());
    target = find_edge(cube, color_1, color_2);

    bool insert_left = target->position.face->adjacent_left->face_color == target->neighbor_cell->color;
    insert_edge(target, insert_left);
}

void CubeSecondLayerSolver::insert_edge(cell_t* cell_to_insert, bool left) {
    if (left) {
        movements_->rotate_face(cell_to_insert->position.face->adjacent_top, false);
        movements_->rotate_face(cell_to_insert->position.face->adjacent_left, false);
        movements_->rotate_face(cell_to_insert->position.face->adjacent_top, true);
        movements_->rotate_face(cell_to_insert->position.face->adjacent_left, true);
        movements_->rotate_face(cell_to_insert->position.face->adjacent_top, true);
        movements_->rotate_face(cell_to_insert->position.face, true);
        movements_->rotate_face(cell_to_insert->position.face->adjacent_top, false);
        movements_->rotate_face(cell_to_insert->position.face, false);
    } else {
        movements_->rotate_face(cell_to_insert->position.face->adjacent_top, true);
        movements_->rotate_face(cell_to_insert->position.face->adjacent_right, true);
        movements_->rotate_face(cell_to_insert->position.face->adjacent_top, false);
        movements_->rotate_face(cell_to_insert->position.face->adjacent_right, false);
        movements_->rotate_face(cell_to_insert->position.face->adjacent_top, false);
        movements_->rotate_face(cell_to_insert->position.face, false);
        movements_->rotate_face(cell_to_insert->position.face->adjacent_top, true);
        movements_->rotate_face(cell_to_insert->position.face, true);
    }
}

bool CubeSecondLayerSolver::is_layer_complete(cube_t& cube) {
    for (int i = cube::FRONT_FACE; i <= cube::LEFT_FACE; i++) {
        if (!(cube.faces[i]->cells[cube::MIDDLE_ROW][cube::LEFT_COL]->color == cube.faces[i]->face_color
            && cube.faces[i]->cells[cube::MIDDLE_ROW][cube::LEFT_COL]->neighbor_cell->color == cube.faces[i]->cells[cube::MIDDLE_ROW][cube::LEFT_COL]->neighbor_cell->position.face->face_color)) {
            return false;
        }
    }
    return true;
}

cell_t* CubeSecondLayerSolver::select_next_edge(std::array<edge_state_t, 4>& edges) {
    edge_state_t* target_edge = nullptr;
    for (int i = 0; i < 4; i++) {
        if (!edges[i].is_solved) {
            if (edges[i].edge->position.face->face_color != cube::TOP_FACE
                && edges[i].edge->position.row == cube::MIDDLE_ROW
                    && edges[i].edge->color == edges[i].edge->position.face->face_color
                        && edges[i].edge->neighbor_cell->color == edges[i].edge->neighbor_cell->position.face->face_color) {
                edges[i].is_solved = true;
            } else if (edges[i].edge->position.row == cube::TOP_ROW) {
                edges[i].is_solved = true;
                return edges[i].edge;
            }
            if (edges[i].edge->position.col == cube::LEFT_COL) {
                target_edge = &edges[i];
            } else {
                edges[i].edge = edges[i].edge->neighbor_cell;
                target_edge = &edges[i];
            }
        }
    }
    if (target_edge) {
        target_edge->is_solved = true;
        return target_edge->edge;
    }
    return nullptr;
}

void CubeSecondLayerSolver::refresh_edge_status(cube_t& cube, std::array<edge_state_t, 4>& edges) {
    for (int i = 0; i < 4; i++) {
        auto [f1, f2] = cube::ADJACENT_FACE_PAIRS[i];
        edges[i].edge = find_edge(cube, cube.faces[f1]->face_color, cube.faces[f2]->face_color);
    }
}

cell_t* CubeSecondLayerSolver::find_edge(cube_t& cube, int color_1, int color_2) {
    for (int i = 0; i < cube::FACES_COUNT; i++) {
        for (const auto& [row, col] : cube::EDGE_POSITIONS) {
            cell_t* cell = cube.faces[i]->cells[row][col].get();
            if (cell->color == color_1 && cell->neighbor_cell->color == color_2) {
                if (cell->position.face->face_color == cube::TOP_FACE) {
                    return cell->neighbor_cell;
                }
                return cell;
            }
        }
    }
    return nullptr;
}
