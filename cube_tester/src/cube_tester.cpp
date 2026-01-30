#include "cube_tester/cube_tester.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>

namespace cube_tester {

CubeTester::CubeTester() : Node("cube_tester"), passed_count_(0), failed_count_(0) {
    // Initialize random number generator with current time
    auto seed = std::chrono::high_resolution_clock::now().time_since_epoch().count();
    rng_.seed(static_cast<unsigned int>(seed));

    // Create service client
    solve_client_ = this->create_client<cube_algorithm::srv::SolveCube>("solve_cube");

    // Set path for failed cubes - use current working directory
    failed_cubes_path_ = "src/cube_tester/failed_cubes";

    // Create directory if it doesn't exist
    if (!std::filesystem::exists(failed_cubes_path_)) {
        std::filesystem::create_directories(failed_cubes_path_);
    }

    RCLCPP_INFO(this->get_logger(), "CubeTester initialized");
    RCLCPP_INFO(this->get_logger(), "Number of cubes to test: %d", NUMBER_OF_CUBES);
    RCLCPP_INFO(this->get_logger(), "Number of random moves per cube: %d", NUMBER_OF_RANDOM_MOVES);
    RCLCPP_INFO(this->get_logger(), "Failed cubes will be saved to: %s", failed_cubes_path_.c_str());
}

void CubeTester::run_tests() {
    RCLCPP_INFO(this->get_logger(), "Waiting for solve_cube service...");

    if (!solve_client_->wait_for_service(std::chrono::seconds(10))) {
        RCLCPP_ERROR(this->get_logger(), "solve_cube service not available!");
        return;
    }

    RCLCPP_INFO(this->get_logger(), "Service available. Starting tests...");
    RCLCPP_INFO(this->get_logger(), "========================================");

    for (int i = 0; i < NUMBER_OF_CUBES; ++i) {
        RCLCPP_INFO(this->get_logger(), "Testing cube %d/%d...", i + 1, NUMBER_OF_CUBES);

        // Create a solved cube
        json solved_cube_json = create_solved_cube_json();

        // Build the cube structure
        cube_t cube;
        build_cube_from_json(solved_cube_json, cube);

        // Scramble the cube
        scramble_cube(cube, NUMBER_OF_RANDOM_MOVES);

        // Convert to mapped JSON (with face reordering)
        json mapped_json = cube_to_mapped_json(cube);

        // Save the cube JSON
        std::string filepath = save_cube_json(mapped_json, i);
        RCLCPP_INFO(this->get_logger(), "Saved scrambled cube to: %s", filepath.c_str());

        // Call the solve service
        bool success = call_solve_service(mapped_json);

        if (success) {
            RCLCPP_INFO(this->get_logger(), "Cube %d: PASSED", i + 1);
            delete_cube_file(filepath);
            passed_count_++;
        } else {
            RCLCPP_WARN(this->get_logger(), "Cube %d: FAILED - keeping file: %s", i + 1, filepath.c_str());
            failed_count_++;
        }

        // Cleanup cube memory
        cleanup_cube(cube);

        RCLCPP_INFO(this->get_logger(), "----------------------------------------");
    }

    RCLCPP_INFO(this->get_logger(), "========================================");
    RCLCPP_INFO(this->get_logger(), "Testing completed!");
    RCLCPP_INFO(this->get_logger(), "Passed: %d/%d", passed_count_, NUMBER_OF_CUBES);
    RCLCPP_INFO(this->get_logger(), "Failed: %d/%d", failed_count_, NUMBER_OF_CUBES);

    if (failed_count_ > 0) {
        RCLCPP_WARN(this->get_logger(), "Failed cube JSONs saved in: %s", failed_cubes_path_.c_str());
    }
}

nlohmann::json CubeTester::create_solved_cube_json() {
    json cube_json;
    cube_json["cube"] = json::array();

    for (int face = 0; face < 6; ++face) {
        json face_json = json::array();
        for (int row = 0; row < 3; ++row) {
            json row_json = json::array();
            for (int col = 0; col < 3; ++col) {
                row_json.push_back(face);
            }
            face_json.push_back(row_json);
        }
        cube_json["cube"].push_back(face_json);
    }

    return cube_json;
}

void CubeTester::build_cube_from_json(json& cube_json, cube_t& cube) {
    auto cube_structure_instance = std::make_shared<cube_structure::CubeStructure>("cube_tester_structure");
    cube_structure_instance->build_cube(cube_json, cube, false);
}

void CubeTester::scramble_cube(cube_t& cube, int num_moves) {
    auto cube_movements = std::make_shared<cube_structure::CubeMovements>();

    std::uniform_int_distribution<int> face_dist(0, 5);
    std::uniform_int_distribution<int> clockwise_dist(0, 1);

    int last_face = -1;

    for (int i = 0; i < num_moves; ++i) {
        int face_index;

        // Choose a random face, but not the same as the last one
        do {
            face_index = face_dist(rng_);
        } while (face_index == last_face);

        last_face = face_index;

        bool clockwise = clockwise_dist(rng_) == 1;

        // Rotate the face
        cube_movements->rotate_face(cube.faces[face_index].get(), clockwise);
    }

    // Clear the commands since we don't need them for scrambling
    cube_movements->clear_all_commands();
}

nlohmann::json CubeTester::cube_to_mapped_json(const cube_t& cube) {
    // Mapping: output face index -> cube.faces index
    // face 0 -> cube.faces[1]
    // face 1 -> cube.faces[5]
    // face 2 -> cube.faces[3]
    // face 3 -> cube.faces[0]
    // face 4 -> cube.faces[2]
    // face 5 -> cube.faces[4]
    const int face_mapping[6] = {1, 5, 3, 0, 2, 4};

    json cube_json;
    cube_json["cube"] = json::array();

    for (int output_face = 0; output_face < 6; ++output_face) {
        int source_face = face_mapping[output_face];
        json face_json = json::array();

        for (int row = 0; row < 3; ++row) {
            json row_json = json::array();
            for (int col = 0; col < 3; ++col) {
                row_json.push_back(cube.faces[source_face]->cells[row][col]->color);
            }
            face_json.push_back(row_json);
        }

        cube_json["cube"].push_back(face_json);
    }

    return cube_json;
}

std::string CubeTester::save_cube_json(const json& cube_json, int cube_number) {
    std::ostringstream filename;
    filename << failed_cubes_path_ << "/cube_" << std::setfill('0') << std::setw(4) << cube_number << ".json";

    std::string filepath = filename.str();

    std::ofstream file(filepath);
    if (file.is_open()) {
        file << cube_json.dump(2);
        file.close();
    } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to save cube JSON to: %s", filepath.c_str());
    }

    return filepath;
}

void CubeTester::delete_cube_file(const std::string& filepath) {
    try {
        if (std::filesystem::exists(filepath)) {
            std::filesystem::remove(filepath);
            RCLCPP_DEBUG(this->get_logger(), "Deleted file: %s", filepath.c_str());
        }
    } catch (const std::exception& e) {
        RCLCPP_WARN(this->get_logger(), "Failed to delete file %s: %s", filepath.c_str(), e.what());
    }
}

bool CubeTester::call_solve_service(const json& cube_json) {
    auto request = std::make_shared<cube_algorithm::srv::SolveCube::Request>();

    // Fill the request with cube faces
    for (size_t face_idx = 0; face_idx < 6; ++face_idx) {
        cube_algorithm::msg::CubeFace face_msg;
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
                size_t cell_idx = static_cast<size_t>(row * 3 + col);
                face_msg.cells[cell_idx] = cube_json["cube"][face_idx][row][col];
            }
        }
        request->cube_faces[face_idx] = face_msg;
    }

    // Send request and wait for response
    auto future = solve_client_->async_send_request(request);

    // Wait for the result
    if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), future, std::chrono::seconds(60)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
        RCLCPP_ERROR(this->get_logger(), "Service call timed out or failed");
        return false;
    }

    auto response = future.get();

    if (response->success) {
        RCLCPP_INFO(this->get_logger(), "✅ Solve successful!");
        RCLCPP_INFO(this->get_logger(), "📋 Moves: %s",
                    response->moves_json.empty() ? "[]" : response->moves_json.c_str());
        return true;
    } else {
        RCLCPP_ERROR(this->get_logger(), "❌ Solve failed: %s", response->error_message.c_str());
        return false;
    }
}

void CubeTester::cleanup_cube(cube_t& cube) {
    for (int face = 0; face < 6; ++face) {
        cube.faces[face].reset();
    }
}

} // namespace cube_tester
