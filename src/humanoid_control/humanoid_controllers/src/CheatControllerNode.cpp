//
// Created by pocket on 24-2-11.
//

#include "humanoid_controllers/humanoidController.h"
#include <thread>
#include <cstdlib>

using Duration = std::chrono::duration<double>;
using Clock = std::chrono::high_resolution_clock;

bool pause_flag = false;

void pauseCallback(const std_msgs::msg::Bool::SharedPtr msg){
    pause_flag = msg->data;
    std::cerr << "pause_flag: " << pause_flag << std::endl;
}

int main(int argc, char** argv){
    rclcpp::Duration elapsedTime_ = rclcpp::Duration::from_seconds(0.002);


    // Initialize ros node    
    rclcpp::init(argc, argv);
    rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared(
    "humanoid_controller_node",
    rclcpp::NodeOptions()
    .allow_undeclared_parameters(true)
    .automatically_declare_parameters_from_overrides(true));

    //create a subscriber to pauseFlag
    auto pause_sub = node->create_subscription<std_msgs::msg::Bool>("pauseFlag", 1, pauseCallback);
    humanoid_controller::humanoidCheaterController controller;
    if (!controller.init(node)) {
        RCLCPP_ERROR(node->get_logger(),"Failed to initialize the humanoid controller!");
        return -1;
    }

    auto startTime = Clock::now();
    auto startTimeROS = node->get_clock()->now();
    controller.starting(startTimeROS);
    auto lastTime = startTime;

    //create a thread to spin the node
    std::thread spin_thread([node](){
        rclcpp::spin(node);
    });
    spin_thread.detach();

    // WBC/执行环频率（默认 500 Hz）。调频实验（论文调频对照组）用 WBC_RATE_HZ 覆盖。
    // 该环同时承担状态估计、策略评估与关节伺服指令发布，改频率=执行层整体调频。
    double wbcRateHz = 500.0;
    if (const char* wbcRateEnv = std::getenv("WBC_RATE_HZ")) {
        wbcRateHz = std::atof(wbcRateEnv);
        if (wbcRateHz <= 0.0) { wbcRateHz = 500.0; }
    }
    std::cerr << "[humanoid_controller_node] WBC loop rate = " << wbcRateHz << " Hz" << std::endl;
    const Duration desiredDuration(1.0 / wbcRateHz);
    // 附加仿真（延迟注入对照，2026-12-16）：WBC_DELAY_MS 在每周期 update 后
    // 额外延迟，模拟执行环计算/通信延迟；默认 0 = 行为与原版一致。
    double wbcDelayMs = 0.0;
    if (const char* wbcDelayEnv = std::getenv("WBC_DELAY_MS")) {
        wbcDelayMs = std::atof(wbcDelayEnv);
        if (wbcDelayMs < 0.0) { wbcDelayMs = 0.0; }
    }

    while(rclcpp::ok()){
        if (!pause_flag)
        {
            const auto currentTime = Clock::now();

            // Get change in time
            Duration time_span = std::chrono::duration_cast<Duration>(currentTime - lastTime);
            elapsedTime_ = rclcpp::Duration::from_seconds(time_span.count());
            lastTime = currentTime;

            // Check cycle time for excess delay
//            const double cycle_time_error = (elapsedTime_ - ros::Duration(desiredDuration.count())).toSec();
//            if (cycle_time_error > cycleTimeErrorThreshold_) {
//                ROS_WARN_STREAM("Cycle time exceeded error threshold by: " << cycle_time_error - cycleTimeErrorThreshold_ << "s, "
//                                                                           << "cycle time: " << elapsedTime_ << "s, "
//                                                                           << "threshold: " << cycleTimeErrorThreshold_ << "s");
//            }

            // Control
            // let the controller compute the new command (via the controller manager)
            controller.update(node->get_clock()->now(), elapsedTime_);

            // 附加仿真：延迟注入（见上）
            if (wbcDelayMs > 0.0) {
                std::this_thread::sleep_for(std::chrono::duration<double, std::milli>(wbcDelayMs));
            }

            // Sleep
            const auto sleepTill = currentTime + std::chrono::duration_cast<Clock::duration>(desiredDuration);
            std::this_thread::sleep_until(sleepTill);
        }
    }



    return 0;
}