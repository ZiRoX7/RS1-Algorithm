#include "cube_structure/cube_movements.hpp"

namespace cube_structure {

CubeMovements::CubeMovements() {
}

CubeMovements::~CubeMovements() {
}

void CubeMovements::rotate_face(face_t* face, bool clockwise) {
    if (face == nullptr) {
        std::cerr << "rotate_face: face pointer is null, skipping rotation" << std::endl;
        return;
    }

    save_command(face->face_color, clockwise);

    int saved_corner_color = face->cells[cube::TOP_ROW][cube::LEFT_COL]->color;
    int saved_edge_color = face->cells[cube::TOP_ROW][cube::CENTER_COL]->color;
    int saved_border_color;

    if (clockwise) {
        face->cells[cube::TOP_ROW][cube::LEFT_COL]->color = face->cells[cube::BOTTOM_ROW][cube::LEFT_COL]->color;
        face->cells[cube::BOTTOM_ROW][cube::LEFT_COL]->color = face->cells[cube::BOTTOM_ROW][cube::RIGHT_COL]->color;
        face->cells[cube::BOTTOM_ROW][cube::RIGHT_COL]->color = face->cells[cube::TOP_ROW][cube::RIGHT_COL]->color;
        face->cells[cube::TOP_ROW][cube::RIGHT_COL]->color = saved_corner_color;

        face->cells[cube::TOP_ROW][cube::CENTER_COL]->color = face->cells[cube::MIDDLE_ROW][cube::LEFT_COL]->color;
        face->cells[cube::MIDDLE_ROW][cube::LEFT_COL]->color = face->cells[cube::BOTTOM_ROW][cube::CENTER_COL]->color;
        face->cells[cube::BOTTOM_ROW][cube::CENTER_COL]->color = face->cells[cube::MIDDLE_ROW][cube::RIGHT_COL]->color;
        face->cells[cube::MIDDLE_ROW][cube::RIGHT_COL]->color = saved_edge_color;

        for (int i = 0; i < cube::ROWS_COUNT; i++) {
            saved_border_color = face->border_cells[cube::TOP_BORDER][i]->color;
            face->border_cells[cube::TOP_BORDER][i]->color = face->border_cells[cube::LEFT_BORDER][i]->color;
            face->border_cells[cube::LEFT_BORDER][i]->color = face->border_cells[cube::BOTTOM_BORDER][i]->color;
            face->border_cells[cube::BOTTOM_BORDER][i]->color = face->border_cells[cube::RIGHT_BORDER][i]->color;
            face->border_cells[cube::RIGHT_BORDER][i]->color = saved_border_color;
        }
    } else {
        face->cells[cube::TOP_ROW][cube::LEFT_COL]->color = face->cells[cube::TOP_ROW][cube::RIGHT_COL]->color;
        face->cells[cube::TOP_ROW][cube::RIGHT_COL]->color = face->cells[cube::BOTTOM_ROW][cube::RIGHT_COL]->color;
        face->cells[cube::BOTTOM_ROW][cube::RIGHT_COL]->color = face->cells[cube::BOTTOM_ROW][cube::LEFT_COL]->color;
        face->cells[cube::BOTTOM_ROW][cube::LEFT_COL]->color = saved_corner_color;

        face->cells[cube::TOP_ROW][cube::CENTER_COL]->color = face->cells[cube::MIDDLE_ROW][cube::RIGHT_COL]->color;
        face->cells[cube::MIDDLE_ROW][cube::RIGHT_COL]->color = face->cells[cube::BOTTOM_ROW][cube::CENTER_COL]->color;
        face->cells[cube::BOTTOM_ROW][cube::CENTER_COL]->color = face->cells[cube::MIDDLE_ROW][cube::LEFT_COL]->color;
        face->cells[cube::MIDDLE_ROW][cube::LEFT_COL]->color = saved_edge_color;

        for (int i = 0; i < cube::ROWS_COUNT; i++) {
            saved_border_color = face->border_cells[cube::TOP_BORDER][i]->color;
            face->border_cells[cube::TOP_BORDER][i]->color = face->border_cells[cube::RIGHT_BORDER][i]->color;
            face->border_cells[cube::RIGHT_BORDER][i]->color = face->border_cells[cube::BOTTOM_BORDER][i]->color;
            face->border_cells[cube::BOTTOM_BORDER][i]->color = face->border_cells[cube::LEFT_BORDER][i]->color;
            face->border_cells[cube::LEFT_BORDER][i]->color = saved_border_color;
        }
    }
}

void CubeMovements::execute_move(face_t* front_face, Move move) {
    switch (move) {
        case Move::U:
            rotate_face(front_face->adjacent_top, true);
            break;
        case Move::U_PRIME:
            rotate_face(front_face->adjacent_top, false);
            break;
        case Move::U2:
            rotate_face(front_face->adjacent_top, false);
            rotate_face(front_face->adjacent_top, false);
            break;

        case Move::D:
            rotate_face(front_face->adjacent_bottom, true);
            break;
        case Move::D_PRIME:
            rotate_face(front_face->adjacent_bottom, false);
            break;
        case Move::D2:
            rotate_face(front_face->adjacent_bottom, false);
            rotate_face(front_face->adjacent_bottom, false);
            break;

        case Move::R:
            rotate_face(front_face->adjacent_right, true);
            break;
        case Move::R_PRIME:
            rotate_face(front_face->adjacent_right, false);
            break;
        case Move::R2:
            rotate_face(front_face->adjacent_right, false);
            rotate_face(front_face->adjacent_right, false);
            break;

        case Move::L:
            rotate_face(front_face->adjacent_left, true);
            break;
        case Move::L_PRIME:
            rotate_face(front_face->adjacent_left, false);
            break;
        case Move::L2:
            rotate_face(front_face->adjacent_left, false);
            rotate_face(front_face->adjacent_left, false);
            break;

        case Move::F:
            rotate_face(front_face, true);
            break;
        case Move::F_PRIME:
            rotate_face(front_face, false);
            break;
        case Move::F2:
            rotate_face(front_face, false);
            rotate_face(front_face, false);
            break;

        case Move::B:
            rotate_face(front_face->opposite, true);
            break;
        case Move::B_PRIME:
            rotate_face(front_face->opposite, false);
            break;
        case Move::B2:
            rotate_face(front_face->opposite, false);
            rotate_face(front_face->opposite, false);
            break;

        default:
            break;
    }
}

void CubeMovements::execute_move_sequence(face_t* front_face, std::vector<Move> moves) {
    for (const auto& move : moves) {
        execute_move(front_face, move);
    }
}

bool CubeMovements::save_command(int face_color, bool clockwise) {
    try {
        std::filesystem::path json_path = COMMANDS_JSON_PATH;
        std::filesystem::path dir_path = json_path.parent_path();

        if (!std::filesystem::exists(dir_path)) {
            std::filesystem::create_directories(dir_path);
        }

        nlohmann::json commands;

        if (std::filesystem::exists(json_path)) {
            std::ifstream file(json_path);
            if (file.is_open()) {
                try {
                    file >> commands;
                } catch (const nlohmann::json::parse_error&) {
                    commands = nlohmann::json::array();
                }
                file.close();
            } else {
                std::cerr << "Cannot open JSON file for reading" << std::endl;
                return false;
            }
        } else {
            commands = nlohmann::json::array();
        }

        nlohmann::json new_command;
        new_command["face"] = face_color;
        new_command["clockwise"] = clockwise;
        commands.push_back(new_command);

        std::ofstream output_file(json_path);
        if (output_file.is_open()) {
            output_file << commands.dump(4);
            output_file.close();
            return true;
        } else {
            std::cerr << "Cannot open JSON file for writing" << std::endl;
            return false;
        }

    } catch (const nlohmann::json::exception& e) {
        std::cerr << "JSON error: " << e.what() << std::endl;
        return false;
    } catch (const std::filesystem::filesystem_error& e) {
        std::cerr << "Filesystem error: " << e.what() << std::endl;
        return false;
    } catch (const std::exception& e) {
        std::cerr << "General error: " << e.what() << std::endl;
        return false;
    }
}

nlohmann::json CubeMovements::read_all_commands() {
    try {
        if (std::filesystem::exists(COMMANDS_JSON_PATH)) {
            std::ifstream file(COMMANDS_JSON_PATH);
            if (file.is_open()) {
                nlohmann::json commands;
                file >> commands;
                file.close();
                return commands;
            }
        }
    } catch (const std::exception& e) {
        std::cerr << "Error reading commands file: " << e.what() << std::endl;
    }

    return nlohmann::json::array();
}

bool CubeMovements::clear_all_commands() {
    try {
        std::filesystem::path json_path = COMMANDS_JSON_PATH;
        std::filesystem::path dir_path = json_path.parent_path();

        if (!std::filesystem::exists(dir_path)) {
            std::filesystem::create_directories(dir_path);
        }

        std::ofstream file(COMMANDS_JSON_PATH);
        if (file.is_open()) {
            file << "[]";
            file.close();
            return true;
        }
    } catch (const std::exception& e) {
        std::cerr << "Error clearing commands: " << e.what() << std::endl;
    }
    return false;
}

} // namespace cube_structure
