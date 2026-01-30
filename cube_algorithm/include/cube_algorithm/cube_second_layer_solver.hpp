/**
 * @file cube_second_layer_solver.hpp
 * @brief Second layer edge solver for Rubik's cube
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
 * @brief Tracking structure for second layer edges
 */
struct edge_state_t {
    cell_t* edge;      ///< Pointer to the edge cell
    bool is_solved;    ///< Whether this edge is in its solved position
};

/**
 * @brief Solves the second layer edges (completes F2L)
 *
 * After the first layer is complete, this solver places the four middle
 * layer edge pieces in their correct positions and orientations.
 */
class CubeSecondLayerSolver : public rclcpp::Node {
public:
    /**
     * @brief Constructs the CubeSecondLayerSolver node
     */
    CubeSecondLayerSolver();

    /**
     * @brief Solves all four edges of the second layer
     * @param cube The cube to solve
     */
    void solve_second_layer(cube_t& cube);

    /**
     * @brief Verifies that the second layer is complete
     * @param cube The cube to check
     * @return true if all middle layer edges are correctly placed
     */
    bool check_second_layer(cube_t& cube);

private:
    /// Shared pointer to cube movement operations
    std::shared_ptr<cube_structure::CubeMovements> movements_;

    /**
     * @brief Checks if the second layer is fully complete
     * @param cube The cube to check
     * @return true if all edges are solved
     */
    bool is_layer_complete(cube_t& cube);

    /**
     * @brief Selects the best edge to solve next
     * @param edges Array of edge tracking structures
     * @return Pointer to the best edge to solve next
     */
    cell_t* select_next_edge(std::array<edge_state_t, 4>& edges);

    /**
     * @brief Updates the tracking array with current edge states
     * @param cube The cube to analyze
     * @param edges Array to update
     */
    void refresh_edge_status(cube_t& cube, std::array<edge_state_t, 4>& edges);

    /**
     * @brief Finds a specific edge piece anywhere in the cube
     * @param cube The cube to search
     * @param color_1 First color of the edge
     * @param color_2 Second color of the edge
     * @return Pointer to the edge cell, or nullptr if not found
     */
    static cell_t* find_edge(cube_t& cube, int color_1, int color_2);

    /**
     * @brief Inserts an edge into the second layer
     * @param cell_to_insert The edge to insert
     * @param left If true, inserts to the left slot; otherwise right
     */
    void insert_edge(cell_t* cell_to_insert, bool left);

    /**
     * @brief Places an edge from any position into its correct slot
     * @param cube The cube being solved
     * @param target The edge to place
     */
    void place_edge(cube_t& cube, cell_t* target);
};
