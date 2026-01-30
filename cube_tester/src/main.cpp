#include "rclcpp/rclcpp.hpp"
#include "cube_tester/cube_tester.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto tester = std::make_shared<cube_tester::CubeTester>();

    // Run the tests
    tester->run_tests();

    rclcpp::shutdown();
    return 0;
}
