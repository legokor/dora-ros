#include "distance_control.hpp"

Distance_Control_Node::Distance_Control_Node() : Node("distance_controller") {
    twist_publisher = create_publisher<TwistStamped>("cmd_vel", 10);
    scan_subscriber = create_subscription<LaserScan>("scan", 10,
        [this](LaserScan::SharedPtr msg) {ProcessLaserScan(msg);});
    toggle_service = create_service<SetBool>("set_state",
        [this](const std::shared_ptr<SetBool::Request> request,
        const std::shared_ptr<SetBool::Response> response) {
            (void) response; // No response for now.
            SwitchToggle(request->data);
        });
};

void Distance_Control_Node::ProcessLaserScan(LaserScan::SharedPtr& msg) {
    if (!active) return;
    
    const std::complex<float> step = std::polar(1.0f, msg->angle_increment);
    std::complex<float> dir = std::polar(1.0f, msg->angle_min + rotationShift);
    std::complex<float> sumDir = std::polar(0.0f, 0.0f);
    
    if (maxDistance > msg->range_max) maxDistance = msg->range_max;
    if (minDistance > msg->range_min) minDistance = msg->range_min;
    
    size_t i = 0, pointCount = 0; 
    while (i < msg->ranges.size()) {
        float range = msg->ranges[i];
        if (std::isfinite(range) && range < maxDistance && range > minDistance) {
			sumDir += range * dir;
			pointCount++;
        }
        dir *= step;
        i++;
    }
    
    std::complex<float> avgMoveVec = sumDir / ((float) pointCount + 1.0f);
    avgMoveVec *= TransformSpeed(abs(avgMoveVec))/abs(avgMoveVec);
    
    SendTwist(avgMoveVec.real(), avgMoveVec.imag());
}

inline float Distance_Control_Node::TransformSpeed(float distance) {
    float speedScale = 1.0f-std::clamp((distance-minDistance)/(maxDistance-minDistance), 0.0f, 1.0f);
    // Clearing drift at low values
    if (abs(speedScale) < clearLimit) speedScale = 0.0f;
    return speedScale;
}

void Distance_Control_Node::SendTwist(float xDir, float yDir) {
    auto msg = TwistStamped();
    
    if (!std::isfinite(xDir)) xDir = 0.0f;
    if (!std::isfinite(yDir)) yDir = 0.0f;
    
    if (abs(xDir) < clearLimit) xDir = +0.0f;
    if (abs(yDir) < clearLimit) yDir = +0.0f;
    
    
    
    msg.twist.linear.x = -xDir;
    msg.twist.linear.y = -yDir;
    
    twist_publisher->publish(msg);
}

inline void Distance_Control_Node::SwitchToggle(bool state) {
    active = state;
}

Distance_Control_Node::~Distance_Control_Node() {
    // Empty
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    rclcpp::executors::SingleThreadedExecutor executor;
    
    auto distanceController = std::make_shared<Distance_Control_Node>();
    executor.add_node(distanceController);
    
    executor.spin();

    rclcpp::shutdown();

    return 0;
}
