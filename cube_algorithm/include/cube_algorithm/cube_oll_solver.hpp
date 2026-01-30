/**
 * @file cube_oll_solver.hpp
 * @brief OLL (Orientation of Last Layer) solver for Rubik's cube
 */

#pragma once

#include "rclcpp/rclcpp.hpp"
#include <iostream>

#include "cube_structure/structs.hpp"
#include "cube_structure/cube_movements.hpp"
#include "cube_structure/constants.hpp"

/**
 * @brief Solves OLL (Orientation of Last Layer)
 *
 * After F2L is complete, this solver orients all pieces on the top face
 * so that the top color faces upward, creating a solid-colored top face.
 */
class CubeOllSolver : public rclcpp::Node {
public:
    /**
     * @brief Constructs the CubeOllSolver node
     */
    CubeOllSolver();

    /**
     * @brief Solves OLL to make the top face one color
     * @param cube The cube to solve
     */
    void solve_oll(cube_t& cube);

    /**
     * @brief Verifies that OLL is complete (top face is one color)
     * @param cube The cube to check
     * @return true if the top face is uniformly colored
     */
    bool check_oll(cube_t& cube);

private:
    /// Shared pointer to cube movement operations
    std::shared_ptr<cube_structure::CubeMovements> movements_;

    /**
     * @brief Checks if the top face has a cross pattern
     * @param top_face The top face to check
     * @return true if edges are oriented correctly (cross formed)
     */
    bool has_top_cross(face_t* top_face);

    /**
     * @brief Checks if all corners on the top face are oriented correctly
     * @param top_face The top face to check
     * @return true if all corners have top color facing up
     */
    bool are_corners_oriented(face_t* top_face);

    /**
     * @brief Creates the cross pattern on the top face
     * @param oriented_edge An edge that's already oriented correctly (if any)
     * @param top_face The top face to work on
     */
    void orient_edges(cell_t* oriented_edge, face_t* top_face);

    /**
     * @brief Executes the line algorithm for OLL edge orientation
     * @param front_face Reference face for the algorithm
     */
    void line_algorithm(face_t* front_face);

    /**
     * @brief Executes the L-shape algorithm for OLL edge orientation
     * @param front_face Reference face for the algorithm
     */
    void l_algorithm(face_t* front_face);

    /**
     * @brief Executes the Sune algorithm for OLL corner orientation
     * @param front_face Reference face for the algorithm
     */
    void sune_algorithm(face_t* front_face);

    /**
     * @brief Finds a correctly oriented edge on the top face
     * @param top_face The top face to search
     * @return Pointer to a correctly oriented edge, or nullptr if none
     */
    cell_t* find_oriented_edge(face_t* top_face);

    /**
     * @brief Finds a correctly oriented corner on the top face
     * @param top_face The top face to search
     * @return Pointer to a correctly oriented corner, or nullptr if none
     */
    cell_t* find_oriented_corner(face_t* top_face);

    /**
     * @brief Checks if OLL is complete (cross + corners oriented)
     * @param top_face The top face to check
     * @return true if OLL is complete
     */
    bool is_oll_complete(face_t* top_face);

    /**
     * @brief Applies sune algorithm to orient corners
     * @param cube The cube to work on
     * @param top_face The top face
     */
    void apply_sune_for_corners(cube_t& cube, face_t* top_face);

    /**
     * @brief Gets the front face reference for a corner
     * @param corner The corner cell
     * @return The appropriate front face
     */
    face_t* get_front_face_for_corner(cell_t* corner);

    /**
     * @brief Finds the target face for sune algorithm
     * @param front The current front face
     * @param color The top face color
     * @return The face to use for sune
     */
    face_t* find_sune_target(face_t* front, int color);
};
