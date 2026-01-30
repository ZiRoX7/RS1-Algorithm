/**
 * @file cube_third_layer_solver.hpp
 * @brief PLL (Permutation of Last Layer) solver for Rubik's cube
 */

#pragma once

#include "rclcpp/rclcpp.hpp"
#include <iostream>

#include "cube_structure/structs.hpp"
#include "cube_structure/cube_movements.hpp"
#include "cube_structure/constants.hpp"
#include "cube_algorithm/solver_utils.hpp"
#include "cube_algorithm/pll_algorithms.hpp"
#include "cube_algorithm/pll_recognizer.hpp"

/**
 * @brief Solves PLL (Permutation of Last Layer) - final step
 *
 * After OLL is complete (top face is one color), this solver permutes the
 * pieces of the last layer to their correct positions, completing the cube.
 */
class CubeThirdLayerSolver : public rclcpp::Node {
public:
    /**
     * @brief Constructs the CubeThirdLayerSolver node
     */
    CubeThirdLayerSolver();

    /**
     * @brief Solves PLL by permuting the last layer pieces
     * @param cube The cube to solve
     */
    void solve_third_layer(cube_t& cube);

    /**
     * @brief Verifies that PLL is complete (cube is solved)
     * @param cube The cube to check
     * @return true if all pieces are in their correct positions
     */
    bool check_third_layer(cube_t& cube);

private:
    /// Shared pointer to cube movement operations
    std::shared_ptr<cube_structure::CubeMovements> movements_;
};
