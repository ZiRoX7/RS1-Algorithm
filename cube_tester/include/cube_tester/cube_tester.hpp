#pragma once

#include "rclcpp/rclcpp.hpp"
#include <nlohmann/json.hpp>
#include <random>
#include <filesystem>

#include "cube_structure/structs.hpp"
#include "cube_structure/cube_structure.hpp"
#include "cube_structure/cube_movements.hpp"
#include "cube_algorithm/srv/solve_cube.hpp"

namespace cube_tester {

// Constants for testing
constexpr int NUMBER_OF_CUBES = 100;
constexpr int NUMBER_OF_RANDOM_MOVES = 25;

class CubeTester : public rclcpp::Node {
public:
    CubeTester();
    void run_tests();

private:
    using json = nlohmann::json;

    // Create a solved cube (face N has all cells with color N)
    json create_solved_cube_json();

    // Build cube structure from JSON
    void build_cube_from_json(json& cube_json, cube_t& cube);

    // Scramble the cube with random moves
    void scramble_cube(cube_t& cube, int num_moves);

    // Convert cube to JSON with the required face mapping
    json cube_to_mapped_json(const cube_t& cube);

    // Save cube JSON to file
    std::string save_cube_json(const json& cube_json, int cube_number);

    // Delete cube JSON file
    void delete_cube_file(const std::string& filepath);

    // Call the solve_cube service
    bool call_solve_service(const json& cube_json);

    // Clean up cube memory
    void cleanup_cube(cube_t& cube);

    // Service client
    rclcpp::Client<cube_algorithm::srv::SolveCube>::SharedPtr solve_client_;

    // Random number generator
    std::mt19937 rng_;

    // Path to save failed cubes
    std::string failed_cubes_path_;

    // Statistics
    int passed_count_;
    int failed_count_;
};

} // namespace cube_tester
