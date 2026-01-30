/**
 * @file cube_movements.hpp
 * @brief Defines cube movement operations and standard notation moves
 */

#pragma once

#include "rclcpp/rclcpp.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <filesystem>
#include <vector>
#include <iostream>

#include "cube_structure/constants.hpp"
#include "cube_structure/structs.hpp"

#define COMMANDS_JSON_PATH "src/cube_structure/data/cube_movements.json"

/**
 * @brief Standard cube notation moves
 *
 * Represents all 18 standard Rubik's cube moves using Singmaster notation.
 * Each face has three variants: clockwise, counter-clockwise (prime), and double.
 */
enum class Move {
    U, U_PRIME, U2,  ///< Up face moves
    R, R_PRIME, R2,  ///< Right face moves
    L, L_PRIME, L2,  ///< Left face moves
    F, F_PRIME, F2,  ///< Front face moves
    B, B_PRIME, B2,  ///< Back face moves
    D, D_PRIME, D2   ///< Down face moves
};

namespace cube_structure {

using json = nlohmann::json;

/**
 * @brief Manages cube rotation operations and command logging
 *
 * This class provides methods to rotate cube faces, execute move sequences,
 * and log all movements to a JSON file for later playback.
 */
class CubeMovements {
public:
    /**
     * @brief Default constructor
     */
    CubeMovements();

    /**
     * @brief Default destructor
     */
    ~CubeMovements();

    /**
     * @brief Rotates a single face of the cube
     * @param face Pointer to the face to rotate
     * @param clockwise If true, rotates clockwise; otherwise counter-clockwise
     */
    void rotate_face(face_t* face, bool clockwise);

    /**
     * @brief Executes a single move relative to a front face
     * @param front_face The face to use as reference for move orientation
     * @param move The move to execute (U, R, L, F, B, D and variants)
     */
    void execute_move(face_t* front_face, Move move);

    /**
     * @brief Executes a sequence of moves
     * @param front_face The face to use as reference for move orientation
     * @param moves Vector of moves to execute in order
     */
    void execute_move_sequence(face_t* front_face, std::vector<Move> moves);

    /**
     * @brief Clears all saved commands from the JSON file
     * @return true if successfully cleared, false otherwise
     */
    bool clear_all_commands();

    /**
     * @brief Reads all saved commands from the JSON file
     * @return JSON array of all saved commands
     */
    json read_all_commands();

private:
    /**
     * @brief Saves a single rotation command to the JSON file
     * @param face_color The color index of the face that was rotated
     * @param clockwise Whether the rotation was clockwise
     * @return true if successfully saved, false otherwise
     */
    bool save_command(int face_color, bool clockwise);
};

} // namespace cube_structure
