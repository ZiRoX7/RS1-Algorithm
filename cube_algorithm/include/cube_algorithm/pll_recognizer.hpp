/**
 * @file pll_recognizer.hpp
 * @brief Pattern matching system for PLL (Permutation of Last Layer) recognition
 */

#pragma once

#include "cube_structure/structs.hpp"
#include "cube_structure/constants.hpp"
#include "cube_algorithm/pll_algorithms.hpp"
#include <optional>

namespace pll {

/**
 * @brief Result of PLL pattern recognition
 */
struct PLLRecognitionResult {
    const PLLCase* algorithm;  ///< The PLL algorithm to apply
    face_t* front_face;        ///< The face to use as front reference
};

/**
 * @brief Recognizes PLL patterns and returns the appropriate algorithm
 *
 * This class encapsulates all PLL pattern recognition logic, separating
 * the recognition from the execution for better testability and maintainability.
 */
class PLLRecognizer {
public:
    /**
     * @brief Constructs a PLLRecognizer for the given cube
     * @param cube The cube to analyze
     */
    explicit PLLRecognizer(cube_t& cube);

    /**
     * @brief Attempts to recognize the current PLL case
     * @return The recognition result if a PLL case is found, nullopt if already solved
     */
    std::optional<PLLRecognitionResult> recognize();

private:
    cube_t& cube_;
    face_t* front_face_;

    // Recognition helpers
    bool corners_positioned();
    bool top_rows_complete();
    face_t* find_solved_face();
    face_t* find_corner_pair_face();
    face_t* find_aligned_face();
    bool has_aligned_pair(face_t* face);
    bool is_row_solved(face_t* face);

    // Category recognizers
    std::optional<PLLRecognitionResult> recognize_edges_permutation();
    std::optional<PLLRecognitionResult> recognize_complete_row_cases();
    std::optional<PLLRecognitionResult> recognize_positioned_corners_cases();
    std::optional<PLLRecognitionResult> recognize_diagonal_cases();
};

} // namespace pll
