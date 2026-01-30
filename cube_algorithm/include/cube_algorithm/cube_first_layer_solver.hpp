/**
 * @file cube_first_layer_solver.hpp
 * @brief First layer corner solver for Rubik's cube
 */

#pragma once

#include "rclcpp/rclcpp.hpp"
#include <iostream>
#include <array>

#include "cube_structure/structs.hpp"
#include "cube_structure/cube_movements.hpp"
#include "cube_structure/constants.hpp"
#include "cube_algorithm/solver_utils.hpp"

/**
 * @brief Tracking structure for first layer corners
 */
struct corner_state_t {
    cell_t* corner;    ///< Pointer to the corner cell
    bool is_solved;    ///< Whether this corner is in its solved position
};

/**
 * @brief Solves the first layer corners (second step of Layer by Layer)
 *
 * After the cross is complete, this solver places the four corner pieces
 * of the bottom layer in their correct positions and orientations.
 */
class CubeFirstLayerSolver : public rclcpp::Node {
public:
    /**
     * @brief Constructs the CubeFirstLayerSolver node
     */
    CubeFirstLayerSolver();

    /**
     * @brief Solves all four corners of the first layer
     * @param cube The cube to solve
     */
    void solve_first_layer(cube_t& cube);

    /**
     * @brief Verifies that the first layer is complete
     * @param cube The cube to check
     * @return true if all corners are correctly placed and oriented
     */
    bool check_first_layer(cube_t& cube);

private:
    /// Shared pointer to cube movement operations
    std::shared_ptr<cube_structure::CubeMovements> movements_;

    /**
     * @brief Checks if the first layer is fully complete
     * @param cross_face The bottom face (cross face)
     * @return true if all corners are solved
     */
    bool is_first_layer_complete(face_t* cross_face);

    /**
     * @brief Selects the best corner to solve next
     * @param corners Array of corner tracking structures
     * @return Pointer to the best corner to solve next
     */
    cell_t* select_next_corner(std::array<corner_state_t, 4>& corners);

    /**
     * @brief Positions a corner piece above its target slot
     * @param cube The cube being solved
     * @param target_corner The corner to position
     */
    void setup_corner(cube_t& cube, cell_t* target_corner);

    /**
     * @brief Inserts a corner from the top layer into the first layer
     * @param cube The cube being solved
     * @param corner The corner to place
     */
    void insert_corner(cube_t& cube, cell_t* corner);

    /**
     * @brief Orients a corner that is on the top face with white facing up
     * @param cube The cube being solved
     * @param corner The corner to orient
     */
    void orient_corner_from_top(cube_t& cube, cell_t* corner);

    /**
     * @brief Updates the tracking array with current corner states
     * @param cube The cube to analyze
     * @param corners Array to update
     */
    void refresh_corner_status(cube_t& cube, std::array<corner_state_t, 4>& corners);

    /**
     * @brief Finds a specific corner piece anywhere in the cube
     * @param cube The cube to search
     * @param cross_color The bottom face color
     * @param color_1 First adjacent color of the corner
     * @param color_2 Second adjacent color of the corner
     * @return Pointer to the corner cell, or nullptr if not found
     */
    cell_t* find_corner(cube_t& cube, int cross_color, int color_1, int color_2);

    /**
     * @brief Checks if a corner's neighbors match the target colors (in either order)
     */
    static bool matches_colors(cell_t* cell, int color_1, int color_2);

    /**
     * @brief Extracts a corner from the bottom face to the top layer
     * @param corner The corner to extract
     */
    void extract_corner_from_bottom(cell_t* corner);

    /**
     * @brief Extracts a corner from a side face bottom row to the top layer
     * @param cube The cube being solved
     * @param corner The corner to extract
     * @param color_1 First adjacent color
     * @param color_2 Second adjacent color
     */
    void extract_corner_from_side(cube_t& cube, cell_t* corner, int color_1, int color_2);
};
