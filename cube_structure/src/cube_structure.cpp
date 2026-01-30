#include "cube_structure/cube_structure.hpp"
#include <iostream>

namespace cube_structure {

CubeStructure::CubeStructure(const std::string& node_name) : rclcpp::Node(node_name) {
}

void CubeStructure::build_cube(json& cube_json, cube_t& cube, bool should_rearrange) {
    create_cube_faces(cube_json, cube, should_rearrange);
    link_adjacent_faces(cube);
    link_border_cells(cube);
    link_cell_neighbors(cube);
}

void CubeStructure::rotate_json_face_clockwise(json* face) {
    if (face == nullptr) {
        throw std::invalid_argument("Face matrix pointer is null");
    }
    if (face->size() != 3) {
        throw std::invalid_argument("Face matrix must be 3x3");
    }
    for (int i = 0; i < 3; i++) {
        if ((*face)[i].size() != 3) {
            throw std::invalid_argument("Face matrix must be 3x3");
        }
    }

    json temp[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            temp[i][j] = (*face)[i][j];
        }
    }
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            (*face)[i][j] = temp[2 - j][i];
        }
    }
}

void CubeStructure::align_face_to_bottom_neighbor(json& cube_json, int face_index, int bottom_face_index) {
    int current_face_color = cube_json["cube"][face_index][cube::CENTER_ROW][cube::CENTER_COL];
    int current_bottom_face = cube_json["cube"][bottom_face_index][cube::CENTER_ROW][cube::CENTER_COL];
    int expected_bottom = FACE_NEIGHBORS[current_face_color][static_cast<int>(Direction::BOTTOM)];

    if (expected_bottom != current_bottom_face) {
        int rotation_count = 0;
        for (; rotation_count < 4; rotation_count++) {
            if (current_bottom_face == FACE_NEIGHBORS[current_face_color][rotation_count]) {
                break;
            }
        }

        for (int i = 0; i < rotation_count; i++) {
            rotate_json_face_clockwise(&cube_json["cube"][face_index]);
        }
    }
}

void CubeStructure::fix_scan_rotation(json& cube_json) {
    align_face_to_bottom_neighbor(cube_json, cube::BOTTOM_FACE, cube::FRONT_FACE);
    align_face_to_bottom_neighbor(cube_json, cube::FRONT_FACE, cube::RIGHT_FACE);
    align_face_to_bottom_neighbor(cube_json, cube::RIGHT_FACE, cube::BACK_FACE);
    align_face_to_bottom_neighbor(cube_json, cube::BACK_FACE, cube::BOTTOM_FACE);
    align_face_to_bottom_neighbor(cube_json, cube::LEFT_FACE, cube::FRONT_FACE);
    align_face_to_bottom_neighbor(cube_json, cube::TOP_FACE, cube::BACK_FACE);
}

void CubeStructure::create_cube_faces(json& cube_json, cube_t& cube, bool should_rearrange) {
    for (int face = 0; face < cube::FACES_COUNT; face++) {
        int source_index = face;

        if (should_rearrange) {
            for (int i = 0; i < cube::FACES_COUNT; i++) {
                if (face == cube_json["cube"][i][cube::CENTER_ROW][cube::CENTER_COL]) {
                    source_index = i;
                    break;
                }
                if (i == cube::FACES_COUNT - 1) {
                    std::cerr << "Error: face color not found" << std::endl;
                }
            }
        }

        int face_color = cube_json["cube"][source_index][cube::CENTER_ROW][cube::CENTER_COL];
        cube.faces[face_color] = std::make_unique<face_t>();
        cube.faces[face_color]->face_color = face_color;

        for (int row = 0; row < cube::ROWS_COUNT; row++) {
            for (int col = 0; col < cube::COLS_COUNT; col++) {
                cube.faces[face_color]->cells[row][col] = std::make_unique<cell_t>();
                cube.faces[face_color]->cells[row][col]->color = cube_json["cube"][source_index][row][col];
                cube.faces[face_color]->cells[row][col]->position.face = cube.faces[face_color].get();
                cube.faces[face_color]->cells[row][col]->position.row = row;
                cube.faces[face_color]->cells[row][col]->position.col = col;
            }
        }
    }
}

void CubeStructure::link_adjacent_faces(cube_t& cube) {
    for (int face = 0; face < cube::FACES_COUNT; ++face) {
        face_t* current_face = cube.faces[face].get();

        if (face != cube::BOTTOM_FACE && face != cube::TOP_FACE) {
            current_face->adjacent_top = cube.faces[cube::TOP_FACE].get();
            current_face->adjacent_bottom = cube.faces[cube::BOTTOM_FACE].get();

            int right_face = (face + 1 == cube::TOP_FACE) ? cube::BOTTOM_FACE + 1 : face + 1;
            int left_face = (face - 1 == cube::BOTTOM_FACE) ? cube::TOP_FACE - 1 : face - 1;

            current_face->adjacent_left = cube.faces[left_face].get();
            current_face->adjacent_right = cube.faces[right_face].get();
        } else {
            current_face->adjacent_left = cube.faces[cube::LEFT_FACE].get();
            current_face->adjacent_right = cube.faces[cube::RIGHT_FACE].get();

            if (face == cube::BOTTOM_FACE) {
                current_face->adjacent_top = cube.faces[cube::FRONT_FACE].get();
                current_face->adjacent_bottom = cube.faces[cube::BACK_FACE].get();
            } else {
                current_face->adjacent_top = cube.faces[cube::BACK_FACE].get();
                current_face->adjacent_bottom = cube.faces[cube::FRONT_FACE].get();
            }
        }

        current_face->opposite = cube.faces[FACE_NEIGHBORS[face][static_cast<int>(Direction::OPPOSITE)]].get();
    }
}

void CubeStructure::link_border_cells(cube_t& cube) {
    for (int face = 0; face < cube::FACES_COUNT; ++face) {
        face_t* current_face = cube.faces[face].get();

        for (int i = 0; i < cube::ROWS_COUNT; i++) {
            if (face == cube::TOP_FACE) {
                current_face->border_cells[cube::TOP_BORDER][i] = current_face->adjacent_top->cells[cube::TOP_ROW][cube::ROWS_COUNT - 1 - i].get();
                current_face->border_cells[cube::RIGHT_BORDER][i] = current_face->adjacent_right->cells[cube::TOP_ROW][cube::ROWS_COUNT - 1 - i].get();
                current_face->border_cells[cube::BOTTOM_BORDER][i] = current_face->adjacent_bottom->cells[cube::TOP_ROW][cube::ROWS_COUNT - 1 - i].get();
                current_face->border_cells[cube::LEFT_BORDER][i] = current_face->adjacent_left->cells[cube::TOP_ROW][cube::ROWS_COUNT - 1 - i].get();
            } else if (face == cube::BOTTOM_FACE) {
                current_face->border_cells[cube::TOP_BORDER][i] = current_face->adjacent_top->cells[cube::BOTTOM_ROW][i].get();
                current_face->border_cells[cube::RIGHT_BORDER][i] = current_face->adjacent_right->cells[cube::BOTTOM_ROW][i].get();
                current_face->border_cells[cube::BOTTOM_BORDER][i] = current_face->adjacent_bottom->cells[cube::BOTTOM_ROW][i].get();
                current_face->border_cells[cube::LEFT_BORDER][i] = current_face->adjacent_left->cells[cube::BOTTOM_ROW][i].get();
            } else {
                current_face->border_cells[cube::RIGHT_BORDER][i] = current_face->adjacent_right->cells[i][cube::LEFT_COL].get();
                current_face->border_cells[cube::LEFT_BORDER][i] = current_face->adjacent_left->cells[cube::ROWS_COUNT - 1 - i][cube::RIGHT_COL].get();

                switch (face) {
                    case cube::FRONT_FACE:
                        current_face->border_cells[cube::TOP_BORDER][i] = current_face->adjacent_top->cells[cube::BOTTOM_ROW][i].get();
                        current_face->border_cells[cube::BOTTOM_BORDER][i] = current_face->adjacent_bottom->cells[cube::TOP_ROW][cube::ROWS_COUNT - 1 - i].get();
                        break;
                    case cube::RIGHT_FACE:
                        current_face->border_cells[cube::TOP_BORDER][i] = current_face->adjacent_top->cells[cube::ROWS_COUNT - 1 - i][cube::RIGHT_COL].get();
                        current_face->border_cells[cube::BOTTOM_BORDER][i] = current_face->adjacent_bottom->cells[cube::ROWS_COUNT - 1 - i][cube::RIGHT_COL].get();
                        break;
                    case cube::BACK_FACE:
                        current_face->border_cells[cube::TOP_BORDER][i] = current_face->adjacent_top->cells[cube::TOP_ROW][cube::ROWS_COUNT - 1 - i].get();
                        current_face->border_cells[cube::BOTTOM_BORDER][i] = current_face->adjacent_bottom->cells[cube::BOTTOM_ROW][i].get();
                        break;
                    case cube::LEFT_FACE:
                        current_face->border_cells[cube::TOP_BORDER][i] = current_face->adjacent_top->cells[i][cube::LEFT_COL].get();
                        current_face->border_cells[cube::BOTTOM_BORDER][i] = current_face->adjacent_bottom->cells[i][cube::LEFT_COL].get();
                        break;
                    default:
                        break;
                }
            }
        }
    }
}

void CubeStructure::link_cell_neighbors(cube_t& cube) {
    for (int face = 0; face < cube::FACES_COUNT; ++face) {
        face_t* f = cube.faces[face].get();

        f->cells[cube::TOP_ROW][cube::LEFT_COL]->neighbor_cell = f->border_cells[cube::TOP_BORDER][cube::LEFT_COL];
        f->cells[cube::TOP_ROW][cube::LEFT_COL]->diagonal_neighbor = f->border_cells[cube::LEFT_BORDER][cube::RIGHT_COL];

        f->cells[cube::TOP_ROW][cube::CENTER_COL]->neighbor_cell = f->border_cells[cube::TOP_BORDER][cube::CENTER_COL];

        f->cells[cube::TOP_ROW][cube::RIGHT_COL]->neighbor_cell = f->border_cells[cube::TOP_BORDER][cube::RIGHT_COL];
        f->cells[cube::TOP_ROW][cube::RIGHT_COL]->diagonal_neighbor = f->border_cells[cube::RIGHT_BORDER][cube::LEFT_COL];

        f->cells[cube::MIDDLE_ROW][cube::LEFT_COL]->neighbor_cell = f->border_cells[cube::LEFT_BORDER][cube::CENTER_ROW];

        f->cells[cube::MIDDLE_ROW][cube::RIGHT_COL]->neighbor_cell = f->border_cells[cube::RIGHT_BORDER][cube::CENTER_ROW];

        f->cells[cube::BOTTOM_ROW][cube::LEFT_COL]->neighbor_cell = f->border_cells[cube::BOTTOM_BORDER][cube::RIGHT_COL];
        f->cells[cube::BOTTOM_ROW][cube::LEFT_COL]->diagonal_neighbor = f->border_cells[cube::LEFT_BORDER][cube::LEFT_COL];

        f->cells[cube::BOTTOM_ROW][cube::CENTER_COL]->neighbor_cell = f->border_cells[cube::BOTTOM_BORDER][cube::CENTER_COL];

        f->cells[cube::BOTTOM_ROW][cube::RIGHT_COL]->neighbor_cell = f->border_cells[cube::BOTTOM_BORDER][cube::LEFT_COL];
        f->cells[cube::BOTTOM_ROW][cube::RIGHT_COL]->diagonal_neighbor = f->border_cells[cube::RIGHT_BORDER][cube::RIGHT_COL];
    }
}

} // namespace cube_structure
