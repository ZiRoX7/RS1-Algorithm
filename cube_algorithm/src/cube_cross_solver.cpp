#include "cube_algorithm/cube_cross_solver.hpp"

CubeCrossSolver::CubeCrossSolver() : Node("cube_cross_solver") {
    RCLCPP_DEBUG(this->get_logger(), "CubeCrossSolver initialized");
}

void CubeCrossSolver::solve_cross(cube_t& cube) {
    RCLCPP_DEBUG(this->get_logger(), "Starting cross solve");
    movements_ = std::make_shared<cube_structure::CubeMovements>();

    bool is_edge_placed[4] = {false, false, false, false};
    cell_t* cross_edges[4];

    cell_t* first_cross_edge = find_edge_on(cube.faces[cube::BOTTOM_FACE].get(), cube.faces[cube::BOTTOM_FACE]->face_color);
    find_cross_edges(cube, cross_edges);

    if (first_cross_edge != nullptr) {
        mark_placed(cross_edges, is_edge_placed, first_cross_edge);
    } else {
        first_cross_edge = select_next_edge(cross_edges, is_edge_placed);
        mark_placed(cross_edges, is_edge_placed, first_cross_edge);
        insert_first_edge(first_cross_edge);
    }

    for (int i = 0; i < 3; i++) {
        find_cross_edges(cube, cross_edges);
        cell_t* best_edge = select_next_edge(cross_edges, is_edge_placed);
        cell_t* existing_edge = get_placed_edge(cross_edges, is_edge_placed);

        mark_placed(cross_edges, is_edge_placed, best_edge);
        insert_cross_edge(cube, best_edge, existing_edge);
    }

    find_cross_edges(cube, cross_edges);
    cell_t* final_edge = get_placed_edge(cross_edges, is_edge_placed);
    align_face(cube.faces[cube::BOTTOM_FACE].get(),
               final_edge->neighbor_cell->position.face,
               cube.faces[final_edge->neighbor_cell->color].get());
    RCLCPP_DEBUG(this->get_logger(), "Cross solve completed");
}

bool CubeCrossSolver::check_cross(cube_t& cube) {
    face_t* bottom = cube.faces[cube::BOTTOM_FACE].get();

    for (const auto& [row, col] : cube::EDGE_POSITIONS) {
        cell_t* edge = bottom->cells[row][col].get();
        if (edge->color != bottom->face_color) return false;
        if (edge->neighbor_cell->color != edge->neighbor_cell->position.face->face_color) return false;
    }
    return true;
}

cell_t* CubeCrossSolver::get_placed_edge(cell_t* cross_edges[4], bool is_edge_placed[4]) {
    for (int i = 0; i < 4; i++) {
        if (is_edge_placed[i]) {
            return cross_edges[i];
        }
    }
    return nullptr;
}

void CubeCrossSolver::mark_placed(cell_t* cross_edges[4], bool is_edge_placed[4], cell_t* placed_edge) {
    for (int i = 0; i < 4; i++) {
        if (cross_edges[i]->neighbor_cell->color == placed_edge->neighbor_cell->color) {
            is_edge_placed[i] = true;
            return;
        }
    }
}

void CubeCrossSolver::align_face(face_t* face_to_rotate, face_t* source_face, face_t* target_face) {
    if (source_face->face_color != target_face->face_color) {
        if (source_face->adjacent_left->face_color == target_face->face_color) {
            movements_->rotate_face(face_to_rotate, false);
        } else if (source_face->adjacent_right->face_color == target_face->face_color) {
            movements_->rotate_face(face_to_rotate, true);
        } else {
            movements_->rotate_face(face_to_rotate, true);
            movements_->rotate_face(face_to_rotate, true);
        }
    }
}

void CubeCrossSolver::align_bottom(cube_t& cube, face_t* edge_source_face, int target_color, cell_t* existing_cross_edge) {
    int neighbor_colors[4];
    face_t* existing_face = cube.faces[existing_cross_edge->neighbor_cell->color].get();

    neighbor_colors[0] = existing_face->face_color;
    neighbor_colors[1] = existing_face->adjacent_left->face_color;
    neighbor_colors[2] = existing_face->adjacent_right->face_color;
    neighbor_colors[3] = existing_face->opposite->face_color;

    int position = 0;
    for (int i = 0; i < 4; i++) {
        if (neighbor_colors[i] == target_color) {
            position = i;
            break;
        }
    }

    switch (position) {
        case 0:
            align_face(cube.faces[cube::BOTTOM_FACE].get(), existing_cross_edge->neighbor_cell->position.face, edge_source_face);
            break;
        case 1:
            align_face(cube.faces[cube::BOTTOM_FACE].get(), existing_cross_edge->neighbor_cell->position.face, edge_source_face->adjacent_right);
            break;
        case 2:
            align_face(cube.faces[cube::BOTTOM_FACE].get(), existing_cross_edge->neighbor_cell->position.face, edge_source_face->adjacent_left);
            break;
        case 3:
            align_face(cube.faces[cube::BOTTOM_FACE].get(), existing_cross_edge->neighbor_cell->position.face, edge_source_face->opposite);
            break;
        default:
            break;
    }
}

bool CubeCrossSolver::needs_bottom_move(cell_t* existing_edge, cell_t* edge_to_check) {
    int existing_color = existing_edge->neighbor_cell->color;
    int check_color = edge_to_check->neighbor_cell->color;

    if (FACE_NEIGHBORS[existing_color][static_cast<int>(Direction::LEFT)] == check_color) {
        if (existing_edge->neighbor_cell->position.face->adjacent_left->face_color ==
            edge_to_check->neighbor_cell->position.face->face_color) {
            return false;
        }
    } else if (FACE_NEIGHBORS[existing_color][static_cast<int>(Direction::RIGHT)] == check_color) {
        if (existing_edge->neighbor_cell->position.face->adjacent_right->face_color ==
            edge_to_check->neighbor_cell->position.face->face_color) {
            return false;
        }
    } else if (FACE_NEIGHBORS[existing_color][static_cast<int>(Direction::OPPOSITE)] == check_color) {
        if (existing_edge->neighbor_cell->position.face->opposite->face_color ==
            edge_to_check->neighbor_cell->position.face->face_color) {
            return false;
        }
    }
    return true;
}

void CubeCrossSolver::insert_cross_edge(cube_t& cube, cell_t* edge_to_place, cell_t* existing_cross_edge) {
    int face_color = edge_to_place->position.face->face_color;
    int neighbor_color = edge_to_place->neighbor_cell->color;

    switch (face_color) {
        case cube::TOP_FACE:
            align_bottom(cube, edge_to_place->neighbor_cell->position.face, neighbor_color, existing_cross_edge);
            movements_->rotate_face(edge_to_place->neighbor_cell->position.face, true);
            movements_->rotate_face(edge_to_place->neighbor_cell->position.face, true);
            break;

        case cube::BOTTOM_FACE:
            if (needs_bottom_move(existing_cross_edge, edge_to_place)) {
                movements_->rotate_face(edge_to_place->neighbor_cell->position.face, true);
                align_bottom(cube, edge_to_place->neighbor_cell->position.face, neighbor_color, existing_cross_edge);
                movements_->rotate_face(edge_to_place->neighbor_cell->position.face, false);
            }
            break;

        default:
            if (edge_to_place->position.row == 1) {
                align_bottom(cube, edge_to_place->neighbor_cell->position.face, neighbor_color, existing_cross_edge);
                if (edge_to_place->position.col == 0) {
                    movements_->rotate_face(edge_to_place->neighbor_cell->position.face, true);
                } else {
                    movements_->rotate_face(edge_to_place->neighbor_cell->position.face, false);
                }
            } else if (edge_to_place->position.row == 0) {
                int first_color = edge_to_place->neighbor_cell->color;
                int second_color = edge_to_place->color;

                if (!can_rotate(edge_to_place->position.face)) {
                    if (can_rotate(edge_to_place->position.face->adjacent_left)) {
                        movements_->rotate_face(edge_to_place->neighbor_cell->position.face, true);
                    } else if (can_rotate(edge_to_place->position.face->adjacent_right)) {
                        movements_->rotate_face(edge_to_place->neighbor_cell->position.face, false);
                    } else {
                        movements_->rotate_face(edge_to_place->neighbor_cell->position.face, false);
                        movements_->rotate_face(edge_to_place->neighbor_cell->position.face, false);
                    }
                }

                cell_t* updated_edge = find_edge_by(edge_to_place->neighbor_cell->position.face, first_color, second_color);
                if (updated_edge == nullptr) {
                    return;
                }

                updated_edge = updated_edge->neighbor_cell;
                movements_->rotate_face(updated_edge->position.face, true);
                align_bottom(cube, updated_edge->position.face->adjacent_right, neighbor_color, existing_cross_edge);
                movements_->rotate_face(updated_edge->position.face->adjacent_right, false);
            } else {
                movements_->rotate_face(edge_to_place->position.face, true);
                align_bottom(cube, edge_to_place->position.face->adjacent_left, neighbor_color, existing_cross_edge);
                movements_->rotate_face(edge_to_place->position.face->adjacent_left, true);
            }
            break;
    }
}

bool CubeCrossSolver::can_rotate(face_t* face) {
    return face->cells[cube::BOTTOM_ROW][cube::CENTER_COL]->neighbor_cell->color != cube::BOTTOM_FACE;
}

void CubeCrossSolver::insert_first_edge(cell_t* edge_to_place) {
    int face_color = edge_to_place->position.face->face_color;

    switch (face_color) {
        case cube::TOP_FACE:
            movements_->rotate_face(edge_to_place->neighbor_cell->position.face, true);
            movements_->rotate_face(edge_to_place->neighbor_cell->position.face, true);
            break;

        case cube::BOTTOM_FACE:
            movements_->rotate_face(edge_to_place->neighbor_cell->position.face, true);
            movements_->rotate_face(edge_to_place->neighbor_cell->position.face->adjacent_left, true);
            break;

        default:
            if (edge_to_place->position.row == 1) {
                if (edge_to_place->position.col == 0) {
                    movements_->rotate_face(edge_to_place->neighbor_cell->position.face, true);
                } else {
                    movements_->rotate_face(edge_to_place->neighbor_cell->position.face, false);
                }
            } else if (edge_to_place->position.row == 0) {
                movements_->rotate_face(edge_to_place->position.face, true);
                movements_->rotate_face(edge_to_place->position.face->adjacent_right, false);
            } else {
                movements_->rotate_face(edge_to_place->position.face, true);
                movements_->rotate_face(edge_to_place->position.face->adjacent_left, true);
            }
            break;
    }
}

cell_t* CubeCrossSolver::select_next_edge(cell_t* cross_edges[4], bool is_edge_placed[4]) {
    cell_t* best_edge = nullptr;

    for (int i = 0; i < 4; i++) {
        if (!is_edge_placed[i]) {
            int face_color = cross_edges[i]->position.face->face_color;

            if (face_color != cube::BOTTOM_FACE && face_color != cube::TOP_FACE) {
                if (cross_edges[i]->position.row == 1) {
                    return cross_edges[i];
                }
            } else if (face_color == cube::TOP_FACE) {
                best_edge = cross_edges[i];
            }
        }
    }

    if (best_edge == nullptr) {
        for (int i = 0; i < 4; i++) {
            if (!is_edge_placed[i]) {
                return cross_edges[i];
            }
        }
    }

    return best_edge;
}

void CubeCrossSolver::find_cross_edges(cube_t& cube, cell_t* cross_edges[4]) {
    face_t* bottom = cube.faces[cube::BOTTOM_FACE].get();
    cross_edges[0] = find_edge(cube, cube::BOTTOM_FACE, bottom->adjacent_top->face_color);
    cross_edges[1] = find_edge(cube, cube::BOTTOM_FACE, bottom->adjacent_right->face_color);
    cross_edges[2] = find_edge(cube, cube::BOTTOM_FACE, bottom->adjacent_bottom->face_color);
    cross_edges[3] = find_edge(cube, cube::BOTTOM_FACE, bottom->adjacent_left->face_color);
}

cell_t* CubeCrossSolver::find_edge(cube_t& cube, int first_color, int second_color) {
    for (int i = 0; i < cube::FACES_COUNT; i++) {
        for (const auto& [row, col] : cube::EDGE_POSITIONS) {
            cell_t* cell = cube.faces[i]->cells[row][col].get();
            if (cell->color == first_color && cell->neighbor_cell->color == second_color) {
                return cell;
            }
        }
    }
    return nullptr;
}

cell_t* CubeCrossSolver::find_edge_on(face_t* face, int color) {
    for (const auto& [row, col] : cube::EDGE_POSITIONS) {
        if (face->cells[row][col]->color == color) {
            return face->cells[row][col].get();
        }
    }
    return nullptr;
}

cell_t* CubeCrossSolver::find_edge_by(face_t* face, int first_color, int second_color) {
    for (const auto& [row, col] : cube::EDGE_POSITIONS) {
        cell_t* cell = face->cells[row][col].get();
        if (cell->color == first_color && cell->neighbor_cell->color == second_color) {
            return cell;
        }
    }
    return nullptr;
}
