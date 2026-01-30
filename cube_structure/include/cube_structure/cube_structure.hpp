/**
 * @file cube_structure.hpp
 * @brief Defines the CubeStructure class for building and managing Rubik's cube data structures
 */

#pragma once

#include "rclcpp/rclcpp.hpp"
#include <nlohmann/json.hpp>
#include <string>

#include "cube_structure/constants.hpp"
#include "cube_structure/structs.hpp"

namespace cube_structure {

using json = nlohmann::json;

/**
 * @brief ROS2 node that builds and manages Rubik's cube data structures
 *
 * This class is responsible for constructing a complete cube_t structure from JSON input,
 * including linking all faces, border cells, and neighbor relationships.
 */
class CubeStructure : public rclcpp::Node {
public:
    /**
     * @brief Constructs a CubeStructure node
     * @param node_name The name of the ROS2 node (default: "cube_structure")
     */
    explicit CubeStructure(const std::string& node_name = "cube_structure");

    /**
     * @brief Default virtual destructor
     */
    virtual ~CubeStructure() = default;

    /**
     * @brief Builds a complete cube structure from JSON data
     * @param cube_json JSON object containing cube face data in "cube" array
     * @param cube Output cube_t structure to be populated
     * @param should_rearrange If true, rearranges faces based on center colors
     */
    void build_cube(json& cube_json, cube_t& cube, bool should_rearrange);

private:
    /**
     * @brief Rotates a JSON face matrix 90 degrees clockwise
     * @param face Pointer to the JSON face array to rotate
     */
    void rotate_json_face_clockwise(json* face);

    /**
     * @brief Aligns a face's orientation to match its expected bottom neighbor
     * @param cube_json Reference to the cube JSON data
     * @param face_index Index of the face to align
     * @param bottom_face_index Index of the face that should be at the bottom
     */
    void align_face_to_bottom_neighbor(json& cube_json, int face_index, int bottom_face_index);

    /**
     * @brief Fixes scan rotation issues in the JSON cube data
     * @param cube_json Reference to the cube JSON data to fix
     */
    void fix_scan_rotation(json& cube_json);

    /**
     * @brief Creates cube face structures from JSON data
     * @param cube_json Reference to the cube JSON data
     * @param cube Reference to the cube structure to populate
     * @param should_rearrange If true, rearranges faces based on center colors
     */
    void create_cube_faces(json& cube_json, cube_t& cube, bool should_rearrange);

    /**
     * @brief Links adjacent face pointers for all faces
     * @param cube Reference to the cube structure
     */
    void link_adjacent_faces(cube_t& cube);

    /**
     * @brief Sets up border cell arrays for face rotation operations
     * @param cube Reference to the cube structure
     */
    void link_border_cells(cube_t& cube);

    /**
     * @brief Links neighbor_cell and diagonal_neighbor pointers for all cells
     * @param cube Reference to the cube structure
     */
    void link_cell_neighbors(cube_t& cube);
};

} // namespace cube_structure
