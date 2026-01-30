#include "rclcpp/rclcpp.hpp"
#include <nlohmann/json.hpp>
#include <array>
#include <iostream>
#include <stdexcept>
#include <sstream>
#include <chrono>
#include <bitset>
#include <set>
#include <algorithm>
#include <utility>

#include "cube_structure/cube_structure.hpp"
#include "cube_structure/cube_movements.hpp"
#include "cube_structure/constants.hpp"

#include "cube_algorithm/cube_manager.hpp"
#include "cube_algorithm/cube_cross_solver.hpp"
#include "cube_algorithm/cube_first_layer_solver.hpp"
#include "cube_algorithm/cube_second_layer_solver.hpp"
#include "cube_algorithm/cube_oll_solver.hpp"
#include "cube_algorithm/cube_third_layer_solver.hpp"

using json = nlohmann::json;

CubeManager::CubeManager() : Node("cube_manager"){
    service_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    solve_cube_service_ = this->create_service<cube_algorithm::srv::SolveCube>(
        "solve_cube",
        std::bind(&CubeManager::on_solve_request, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_callback_group_);
}

void CubeManager::on_solve_request(
    const std::shared_ptr<cube_algorithm::srv::SolveCube::Request> request,
    std::shared_ptr<cube_algorithm::srv::SolveCube::Response> response) {

    RCLCPP_INFO(this->get_logger(), "Received cube solve request");

    try {
        std::array<int, 6> color_counts{0, 0, 0, 0, 0, 0};
        for (const auto& face : request->cube_faces) {
            for (const auto cell : face.cells) {
                if (cell < 0 || cell >= static_cast<int32_t>(color_counts.size())) {
                    RCLCPP_ERROR(this->get_logger(), "Invalid color index %d in cube data", cell);
                    response->success = false;
                    response->error_message = "Invalid color index in cube data";
                    return;
                }
                color_counts[static_cast<std::size_t>(cell)]++;
            }
        }

        bool valid_distribution = true;
        for (std::size_t i = 0; i < color_counts.size(); ++i) {
            if (color_counts[i] != 9) {
                RCLCPP_ERROR(this->get_logger(),
                             "Color %zu appears %d times (expected 9)",
                             i, color_counts[i]);
                valid_distribution = false;
            }
        }

        if (!valid_distribution) {
            RCLCPP_ERROR(this->get_logger(), "Aborting solve: cube colors distribution invalid");
            response->success = false;
            response->error_message = "Cube colors distribution invalid";
            return;
        }

        auto raw_cube_json = build_raw_cube_json(*request);
        std::string moves_json;
        std::string error_message;
        bool success = solve(raw_cube_json, moves_json, error_message);

        response->success = success;
        response->moves_json = moves_json;
        response->error_message = error_message;

        if (success) {
            RCLCPP_INFO(this->get_logger(), "Cube solved successfully");
        } else {
            RCLCPP_ERROR(this->get_logger(), "Failed to process cube state: %s", error_message.c_str());
        }
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Exception in on_solve_request: %s", e.what());
        response->success = false;
        response->error_message = std::string("Exception: ") + e.what();
    }
}

json CubeManager::build_raw_cube_json(const cube_algorithm::srv::SolveCube::Request& request) {
    json raw_cube_json;
    raw_cube_json["cube"] = json::array();

    if (request.cube_faces.size() != cube::FACES_COUNT) {
        throw std::runtime_error("Invalid number of cube faces in request");
    }

    for (std::size_t face_index = 0; face_index < request.cube_faces.size(); ++face_index) {
        const auto& face = request.cube_faces[face_index];

        if (face.cells.size() != cube::ROWS_COUNT * cube::COLS_COUNT) {
            throw std::runtime_error("Each cube face must contain exactly 9 elements");
        }

        json face_json = json::array();
        for (int row = 0; row < cube::ROWS_COUNT; ++row) {
            json row_json = json::array();
            for (int col = 0; col < cube::COLS_COUNT; ++col) {
                std::size_t index = static_cast<std::size_t>(row * cube::COLS_COUNT + col);
                row_json.push_back(face.cells[index]);
            }
            face_json.push_back(row_json);
        }
        raw_cube_json["cube"].push_back(face_json);
    }

    return raw_cube_json;
}

bool CubeManager::solve(json raw_cube_json, std::string& moves_json_out, std::string& error_message_out) {
    try {
        cube_t cube;

        auto cube_movements_instance = std::make_shared<cube_structure::CubeMovements>();
        cube_movements_instance->clear_all_commands();

        auto cube_structure_instance = std::make_shared<cube_structure::CubeStructure>("cube_structure");
        cube_structure_instance->build_cube(raw_cube_json, cube, true);

        RCLCPP_INFO(this->get_logger(), "\n🎲 ═══════════════════════════════════════════════════════════════");
        RCLCPP_INFO(this->get_logger(), "   INITIAL SCRAMBLED CUBE");
        RCLCPP_INFO(this->get_logger(), "═══════════════════════════════════════════════════════════════════");
        print_cube(cube);

        // Validate cube pieces: ensure 1 center, 4 edges, 4 corners per color.
        std::array<int, 6> centers_per_color{0, 0, 0, 0, 0, 0};
        std::array<int, 6> edges_per_color{0, 0, 0, 0, 0, 0};
        std::array<int, 6> corners_per_color{0, 0, 0, 0, 0, 0};
        std::array<std::bitset<6>, 6> edge_neighbors_seen{};
        std::array<std::set<std::pair<int, int>>, 6> corner_neighbors_seen;

        auto is_neighbor_allowed = [](std::size_t color_index, int neighbor_color) -> bool {
            for (int idx = 0; idx < 5; ++idx) {
                if (idx == 4) {
                    continue;
                }
                if (FACE_NEIGHBORS[color_index][idx] == neighbor_color) {
                    return true;
                }
            }
            return false;
        };

        for (std::size_t face_idx = 0; face_idx < cube::FACES_COUNT; ++face_idx) {
            auto face = cube.faces[face_idx].get();
            if (face == nullptr) {
                throw std::runtime_error("Cube face pointer is null");
            }

            for (int row = 0; row < cube::ROWS_COUNT; ++row) {
                for (int col = 0; col < cube::COLS_COUNT; ++col) {
                    auto* cell = face->cells[row][col].get();
                    if (cell == nullptr) {
                        throw std::runtime_error("Cube cell pointer is null");
                    }

                    int color = static_cast<int>(cell->color);
                    if (color < 0 || color >= static_cast<int>(centers_per_color.size())) {
                        throw std::runtime_error("Cube cell color index out of range");
                    }

                    bool is_center = (row == 1 && col == 1);
                    bool is_edge = (row == 1 && col != 1) || (col == 1 && row != 1);
                    bool is_corner = !is_center && !is_edge;

                    if (is_center) {
                        centers_per_color[static_cast<std::size_t>(color)]++;
                    } else if (is_edge) {
                        auto color_index = static_cast<std::size_t>(color);
                        edges_per_color[color_index]++;

                        if (cell->neighbor_cell == nullptr) {
                            throw std::runtime_error("Edge cell missing neighbor reference");
                        }

                        int near_color = cell->neighbor_cell->color;
                        if (near_color < 0 || near_color >= static_cast<int>(centers_per_color.size())) {
                            throw std::runtime_error("Edge neighbor color index out of range");
                        }

                        if (!is_neighbor_allowed(color_index, near_color)) {
                            std::ostringstream oss;
                            oss << "Edge color " << color
                                << " cannot have neighbor color " << near_color;
                            throw std::runtime_error(oss.str());
                        }

                        if (edge_neighbors_seen[color_index].test(static_cast<std::size_t>(near_color))) {
                            std::ostringstream oss;
                            oss << "Duplicate edge adjacency found for color " << color
                                << " with neighbor color " << near_color;
                            throw std::runtime_error(oss.str());
                        }

                        edge_neighbors_seen[color_index].set(static_cast<std::size_t>(near_color));
                    } else if (is_corner) {
                        auto color_index = static_cast<std::size_t>(color);
                        corners_per_color[color_index]++;

                        if (cell->neighbor_cell == nullptr || cell->diagonal_neighbor == nullptr) {
                            throw std::runtime_error("Corner cell missing neighbor reference");
                        }

                        int near_color_a = cell->neighbor_cell->color;
                        int near_color_b = cell->diagonal_neighbor->color;

                        if (near_color_a < 0 || near_color_a >= static_cast<int>(centers_per_color.size()) ||
                            near_color_b < 0 || near_color_b >= static_cast<int>(centers_per_color.size())) {
                            throw std::runtime_error("Corner neighbor color index out of range");
                        }

                        if (!is_neighbor_allowed(color_index, near_color_a) ||
                            !is_neighbor_allowed(color_index, near_color_b)) {
                            std::ostringstream oss;
                            oss << "Corner color " << color
                                << " cannot have neighbor colors " << near_color_a
                                << " and " << near_color_b;
                            throw std::runtime_error(oss.str());
                        }

                        if (near_color_a == near_color_b) {
                            std::ostringstream oss;
                            oss << "Corner color " << color
                                << " has duplicate neighbor colors " << near_color_a;
                            throw std::runtime_error(oss.str());
                        }

                        auto normalized_neighbors = std::minmax(near_color_a, near_color_b);
                        std::pair<int, int> neighbor_pair{normalized_neighbors.first, normalized_neighbors.second};

                        if (!corner_neighbors_seen[color_index].insert(neighbor_pair).second) {
                            std::ostringstream oss;
                            oss << "Duplicate corner adjacency found for color " << color
                                << " with neighbor colors " << near_color_a
                                << " and " << near_color_b;
                            throw std::runtime_error(oss.str());
                        }
                    }
                }
            }
        }

        int center_count = 0;
        std::bitset<6> center_colors_seen;

        for (std::size_t color = 0; color < centers_per_color.size(); ++color) {
            if (centers_per_color[color] == 1) {
                center_count++;
                center_colors_seen.set(color);
            }
            if (centers_per_color[color] != 1 ||
                edges_per_color[color] != 4 ||
                corners_per_color[color] != 4) {
                std::ostringstream oss;
                oss << "Invalid piece distribution for color " << color
                    << ": centers=" << centers_per_color[color]
                    << ", edges=" << edges_per_color[color]
                    << ", corners=" << corners_per_color[color];
                throw std::runtime_error(oss.str());
            }
        }

        if (center_count != 6 || center_colors_seen.count() != 6) {
            throw std::runtime_error("Centers must be exactly 6 and all different");
        }

        SolveTimings timings;
        auto total_start = std::chrono::high_resolution_clock::now();

        auto phase_start = std::chrono::high_resolution_clock::now();
        CubeCrossSolver cross_solver;
        cross_solver.solve_cross(cube);
        timings.cross_time = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::high_resolution_clock::now() - phase_start);
        if (!cross_solver.check_cross(cube)) {
            error_message_out = "The cross is not completed";
            RCLCPP_ERROR(this->get_logger(), "Aborting solve: the cross is not completed");
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "\n✝️  ═══════════════════════════════════════════════════════════════");
        RCLCPP_INFO(this->get_logger(), "   STEP 1: CROSS COMPLETED");
        RCLCPP_INFO(this->get_logger(), "═══════════════════════════════════════════════════════════════════");
        print_cube(cube);

        phase_start = std::chrono::high_resolution_clock::now();
        CubeFirstLayerSolver first_layer_solver;
        first_layer_solver.solve_first_layer(cube);
        timings.first_layer_time = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::high_resolution_clock::now() - phase_start);
        if (!first_layer_solver.check_first_layer(cube)) {
            error_message_out = "The first layer is not completed";
            RCLCPP_ERROR(this->get_logger(), "Aborting solve: the first layer is not completed");
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "\n🔲 ═══════════════════════════════════════════════════════════════");
        RCLCPP_INFO(this->get_logger(), "   STEP 2: FIRST LAYER (F2L Corners) COMPLETED");
        RCLCPP_INFO(this->get_logger(), "═══════════════════════════════════════════════════════════════════");
        print_cube(cube);

        phase_start = std::chrono::high_resolution_clock::now();
        CubeSecondLayerSolver second_layer_solver;
        second_layer_solver.solve_second_layer(cube);
        timings.second_layer_time = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::high_resolution_clock::now() - phase_start);
        if (!second_layer_solver.check_second_layer(cube)) {
            error_message_out = "The second layer is not completed";
            RCLCPP_ERROR(this->get_logger(), "Aborting solve: the second layer is not completed");
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "\n🔳 ═══════════════════════════════════════════════════════════════");
        RCLCPP_INFO(this->get_logger(), "   STEP 3: SECOND LAYER (F2L Edges) COMPLETED");
        RCLCPP_INFO(this->get_logger(), "═══════════════════════════════════════════════════════════════════");
        print_cube(cube);

        phase_start = std::chrono::high_resolution_clock::now();
        CubeOllSolver oll_solver;
        oll_solver.solve_oll(cube);
        timings.oll_time = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::high_resolution_clock::now() - phase_start);
        if (!oll_solver.check_oll(cube)) {
            error_message_out = "The top face is not completed";
            RCLCPP_ERROR(this->get_logger(), "Aborting solve: the top face is not completed");
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "\n🟨 ═══════════════════════════════════════════════════════════════");
        RCLCPP_INFO(this->get_logger(), "   STEP 4: OLL (Orientation of Last Layer) COMPLETED");
        RCLCPP_INFO(this->get_logger(), "═══════════════════════════════════════════════════════════════════");
        print_cube(cube);

        phase_start = std::chrono::high_resolution_clock::now();
        CubeThirdLayerSolver third_layer_solver;
        third_layer_solver.solve_third_layer(cube);
        timings.pll_time = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::high_resolution_clock::now() - phase_start);
        if (!third_layer_solver.check_third_layer(cube)) {
            error_message_out = "The third layer is not completed";
            RCLCPP_ERROR(this->get_logger(), "Aborting solve: the third layer is not completed");
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "\n🏆 ═══════════════════════════════════════════════════════════════");
        RCLCPP_INFO(this->get_logger(), "   STEP 5: PLL (Permutation of Last Layer) COMPLETED");
        RCLCPP_INFO(this->get_logger(), "═══════════════════════════════════════════════════════════════════");
        print_cube(cube);

        timings.total_time = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::high_resolution_clock::now() - total_start);

        if (!is_solved(cube)) {
            error_message_out = "Not all cube faces are monocolor after solving pipeline";
            RCLCPP_ERROR(this->get_logger(), "Aborting solve: not all cube faces are monocolor after solving pipeline");
            return false;
        }

        RCLCPP_INFO(this->get_logger(),
            "Solve timings: cross=%ldus, F2L=%ldus, OLL=%ldus, PLL=%ldus, total=%ldus",
            timings.cross_time.count(),
            timings.first_layer_time.count() + timings.second_layer_time.count(),
            timings.oll_time.count(),
            timings.pll_time.count(),
            timings.total_time.count());

        json cube_movements = cube_movements_instance->read_all_commands();
        moves_json_out = cube_movements.dump();
        error_message_out = "";
        return true;
    } catch (const std::exception& e) {
        error_message_out = std::string("Exception in solve: ") + e.what();
        RCLCPP_ERROR(this->get_logger(), "Exception in solve: %s", e.what());
        return false;
    }
}

bool CubeManager::is_solved(const cube_t &cube) const {
    for (std::size_t face_idx = 0; face_idx < cube::FACES_COUNT; ++face_idx) {
        auto face = cube.faces[face_idx].get();
        if (face == nullptr) {
            RCLCPP_ERROR(this->get_logger(), "Cube face pointer is null at index %zu", face_idx);
            return false;
        }

        auto* center_cell = face->cells[cube::CENTER_ROW][cube::CENTER_COL].get();
        if (center_cell == nullptr) {
            RCLCPP_ERROR(this->get_logger(), "Cube center cell is null at face index %zu", face_idx);
            return false;
        }

        const int expected_color = center_cell->color;

        for (int row = 0; row < cube::ROWS_COUNT; ++row) {
            for (int col = 0; col < cube::COLS_COUNT; ++col) {
                auto* cell = face->cells[row][col].get();
                if (cell == nullptr) {
                    RCLCPP_ERROR(this->get_logger(),
                                 "Cube cell is null at face %zu, row %d, col %d",
                                 face_idx, row, col);
                    return false;
                }

                if (cell->color != expected_color) {
                    RCLCPP_ERROR(this->get_logger(),
                                 "Cube face %zu is not monocolor: expected %d, found %d at row %d, col %d",
                                 face_idx, expected_color, cell->color, row, col);
                    return false;
                }
            }
        }
    }

    return true;
}

void CubeManager::print_face_row(std::ostringstream& oss, const face_t* face, int row) const {
    for (int col = 0; col < cube::COLS_COUNT; ++col) {
        int color_id = face->cells[row][col]->color;
        if (color_id >= 0 && color_id < cube::FACES_COUNT) {
            oss << cube::COLOR_EMOJI[color_id] << " ";
        } else {
            oss << "❓ ";
        }
    }
}

void CubeManager::print_cube(const cube_t &cube) const {
    std::ostringstream oss;
    oss << "\n";

    // TOP face
    for (int i = 0; i < cube::ROWS_COUNT; ++i) {
        oss << "       ";
        print_face_row(oss, cube.faces[cube::TOP_FACE].get(), i);
        oss << "\n\n";
    }
    oss << "\n";

    // LEFT, FRONT, RIGHT, BACK faces (middle row)
    for (int i = 0; i < cube::ROWS_COUNT; ++i) {
        print_face_row(oss, cube.faces[cube::LEFT_FACE].get(), i);
        oss << " ";
        print_face_row(oss, cube.faces[cube::FRONT_FACE].get(), i);
        oss << " ";
        print_face_row(oss, cube.faces[cube::RIGHT_FACE].get(), i);
        oss << " ";
        print_face_row(oss, cube.faces[cube::BACK_FACE].get(), i);
        oss << "\n\n";
    }
    oss << "\n";

    // BOTTOM face
    for (int i = 0; i < cube::ROWS_COUNT; ++i) {
        oss << "       ";
        print_face_row(oss, cube.faces[cube::BOTTOM_FACE].get(), i);
        oss << "\n\n";
    }

    RCLCPP_INFO(this->get_logger(), "%s", oss.str().c_str());
}
