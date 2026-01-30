/**
 * @file cube_manager.hpp
 * @brief Main ROS2 service node for solving Rubik's cubes
 */

#pragma once

#include "rclcpp/rclcpp.hpp"
#include "cube_algorithm/srv/solve_cube.hpp"
#include <iostream>
#include <sstream>
#include <chrono>
#include <nlohmann/json.hpp>

#include "cube_structure/structs.hpp"
#include "cube_structure/cube_structure.hpp"

/**
 * @brief Timing measurements for each phase of the solve pipeline
 */
struct SolveTimings {
    std::chrono::microseconds cross_time{0};
    std::chrono::microseconds first_layer_time{0};
    std::chrono::microseconds second_layer_time{0};
    std::chrono::microseconds oll_time{0};
    std::chrono::microseconds pll_time{0};
    std::chrono::microseconds total_time{0};
};

/**
 * @brief Main ROS2 node that provides the cube solving service
 *
 * CubeManager exposes a ROS2 service that accepts a scrambled cube state
 * and returns the sequence of moves needed to solve it using Layer by Layer + OLL/PLL.
 */
class CubeManager : public rclcpp::Node {
    using json = nlohmann::json;

public:
    /**
     * @brief Constructs the CubeManager node and creates the solve service
     */
    CubeManager();

private:
    /**
     * @brief Service callback that handles cube solve requests
     * @param request The service request containing the scrambled cube faces
     * @param response The service response containing success status and solution moves
     */
    void on_solve_request(const std::shared_ptr<cube_algorithm::srv::SolveCube::Request> request,
                          std::shared_ptr<cube_algorithm::srv::SolveCube::Response> response);

    /**
     * @brief Processes a cube state through the complete solving pipeline
     * @param raw_cube_json JSON representation of the cube state
     * @param moves_json_out Output parameter for the solution moves as JSON string
     * @param error_message_out Output parameter for error messages if solving fails
     * @return true if the cube was solved successfully, false otherwise
     */
    bool solve(nlohmann::json raw_cube_json, std::string& moves_json_out, std::string& error_message_out);

    /**
     * @brief Logs a visual representation of the cube using RCLCPP_DEBUG
     * @param cube The cube to print
     */
    void print_cube(const cube_t &cube) const;

    /**
     * @brief Prints a single row of a cube face to the output stream
     * @param oss The output string stream to write to
     * @param face The face to print from
     * @param row The row index to print (0-2)
     */
    void print_face_row(std::ostringstream& oss, const face_t* face, int row) const;

    /**
     * @brief Converts a SolveCube request to JSON format
     * @param request The service request containing cube face data
     * @return JSON object representing the cube state
     */
    nlohmann::json build_raw_cube_json(const cube_algorithm::srv::SolveCube::Request& request);

    /**
     * @brief Checks if all faces of the cube are monochromatic (solved)
     * @param cube The cube to check
     * @return true if all faces have a single color, false otherwise
     */
    bool is_solved(const cube_t &cube) const;

    /// Callback group for handling service operations
    rclcpp::CallbackGroup::SharedPtr service_callback_group_;

    /// The ROS2 service for solving cubes
    rclcpp::Service<cube_algorithm::srv::SolveCube>::SharedPtr solve_cube_service_;
};
