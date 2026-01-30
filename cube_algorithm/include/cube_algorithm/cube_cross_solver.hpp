/**
 * @file cube_cross_solver.hpp
 * @brief Cross step solver for Rubik's cube
 */

#pragma once

#include "rclcpp/rclcpp.hpp"
#include <iostream>

#include "cube_structure/constants.hpp"
#include "cube_structure/structs.hpp"
#include "cube_structure/cube_movements.hpp"

/**
 * @brief Solves the cross (first step of Layer by Layer method)
 *
 * The cross solver places the four edge pieces of the bottom face
 * in their correct positions and orientations.
 */
class CubeCrossSolver : public rclcpp::Node {
public:
    /**
     * @brief Constructs the CubeCrossSolver node
     */
    CubeCrossSolver();

    /**
     * @brief Solves the cross on the bottom face
     * @param cube The cube to solve
     */
    void solve_cross(cube_t& cube);

    /**
     * @brief Verifies that the cross is complete and correctly aligned
     * @param cube The cube to check
     * @return true if the cross is complete and edges match their face centers
     */
    bool check_cross(cube_t& cube);

private:
    /// Shared pointer to cube movement operations
    std::shared_ptr<cube_structure::CubeMovements> movements_;

    /**
     * @brief Rotates a face to align source_face with target_face
     * @param face_to_rotate The face to rotate
     * @param source_face Current position of the piece
     * @param target_face Desired position of the piece
     */
    void align_face(face_t* face_to_rotate, face_t* source_face, face_t* target_face);

    /**
     * @brief Aligns the bottom face for placing an edge at target_color
     * @param cube The cube being solved
     * @param edge_source_face The face where the edge currently is
     * @param target_color The target face color for the edge
     * @param existing_cross_edge An already-placed cross edge for reference
     */
    void align_bottom(cube_t& cube, face_t* edge_source_face, int target_color, cell_t* existing_cross_edge);

    /**
     * @brief Places a single edge piece into the cross
     * @param cube The cube being solved
     * @param edge_to_place The edge cell to place
     * @param existing_cross_edge An already-placed cross edge for reference
     */
    void insert_cross_edge(cube_t& cube, cell_t* edge_to_place, cell_t* existing_cross_edge);

    /**
     * @brief Places the first edge in the cross (no reference edge needed)
     * @param edge_to_place The edge cell to place
     */
    void insert_first_edge(cell_t* edge_to_place);

    /**
     * @brief Selects the best edge to place next based on position
     * @param cross_edges Array of 4 cross edge pointers
     * @param is_edge_placed Array tracking which edges are placed
     * @return Pointer to the best edge to place next
     */
    cell_t* select_next_edge(cell_t* cross_edges[4], bool is_edge_placed[4]);

    /**
     * @brief Finds all 4 cross edges in the cube
     * @param cube The cube to search
     * @param cross_edges Output array of 4 edge pointers
     */
    void find_cross_edges(cube_t& cube, cell_t* cross_edges[4]);

    /**
     * @brief Finds an edge piece by its two colors
     * @param cube The cube to search
     * @param first_color First color of the edge
     * @param second_color Second color of the edge
     * @return Pointer to the edge cell, or nullptr if not found
     */
    cell_t* find_edge(cube_t& cube, int first_color, int second_color);

    /**
     * @brief Finds an edge on a specific face by color
     * @param face The face to search
     * @param color The color to find
     * @return Pointer to the edge cell, or nullptr if not found
     */
    cell_t* find_edge_on(face_t* face, int color);

    /**
     * @brief Marks an edge as placed in the tracking array
     * @param cross_edges Array of cross edge pointers
     * @param is_edge_placed Array tracking which edges are placed
     * @param placed_edge The edge that was just placed
     */
    void mark_placed(cell_t* cross_edges[4], bool is_edge_placed[4], cell_t* placed_edge);

    /**
     * @brief Gets any already-placed edge for reference
     * @param cross_edges Array of cross edge pointers
     * @param is_edge_placed Array tracking which edges are placed
     * @return Pointer to a placed edge, or nullptr if none placed
     */
    cell_t* get_placed_edge(cell_t* cross_edges[4], bool is_edge_placed[4]);

    /**
     * @brief Checks if a face can be rotated without disturbing placed edges
     * @param face The face to check
     * @return true if safe to rotate
     */
    bool can_rotate(face_t* face);

    /**
     * @brief Finds an edge on a face by both colors
     * @param face The face to search
     * @param first_color First color of the edge
     * @param second_color Second color of the edge
     * @return Pointer to the edge cell, or nullptr if not found
     */
    cell_t* find_edge_by(face_t* face, int first_color, int second_color);

    /**
     * @brief Determines if moving the bottom would disturb an existing edge
     * @param existing_edge An already-placed cross edge
     * @param edge_to_check Edge that might need to be moved
     * @return true if the bottom edge should be moved
     */
    bool needs_bottom_move(cell_t* existing_edge, cell_t* edge_to_check);
};
