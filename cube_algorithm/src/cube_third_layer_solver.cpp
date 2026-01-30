#include "cube_algorithm/cube_third_layer_solver.hpp"

CubeThirdLayerSolver::CubeThirdLayerSolver() : Node("cube_third_layer_solver") {
    RCLCPP_DEBUG(this->get_logger(), "CubeThirdLayerSolver initialized");
}

void CubeThirdLayerSolver::solve_third_layer(cube_t& cube) {
    RCLCPP_DEBUG(this->get_logger(), "Starting PLL solve");

    pll::PLLRecognizer recognizer(cube);
    auto result = recognizer.recognize();

    if (result.has_value()) {
        RCLCPP_DEBUG(this->get_logger(), "Applying PLL %s permutation", result->algorithm->name.c_str());
        movements_->execute_move_sequence(result->front_face, result->algorithm->moves);
    }

    solver_utils::align_top_face(movements_,
        cube.faces[cube::FRONT_FACE].get(),
        cube.faces[cube.faces[cube::FRONT_FACE]->cells[cube::TOP_ROW][cube::CENTER_COL]->color].get());

    RCLCPP_DEBUG(this->get_logger(), "PLL solve completed");
}

bool CubeThirdLayerSolver::check_third_layer(cube_t& cube) {
    return solver_utils::are_side_rows_complete(cube, cube::TOP_ROW);
}
