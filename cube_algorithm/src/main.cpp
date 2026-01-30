#include "rclcpp/rclcpp.hpp"
#include "cube_algorithm/cube_manager.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    
    try {
        auto node = std::make_shared<CubeManager>();
        
        // Use MultiThreadedExecutor to handle callback groups
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
        executor.add_node(node);
        
        RCLCPP_INFO(node->get_logger(), "CubeManager node started with MultiThreadedExecutor");
        
        executor.spin();
        
    } catch (const std::exception& e) {
        std::cerr << "Exception in main: " << e.what() << std::endl;
    }
    
    rclcpp::shutdown();
    return 0;
}