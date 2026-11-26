#include "keyMovement.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/utilities.hpp"
#include <chrono>

using TwistStamped = geometry_msgs::msg::TwistStamped;
using KeyMsg = teleop_control::msg::KeyInputMsg;
using namespace rclcpp;
using namespace std::chrono_literals;

// Constructor
KeyMovementNode::KeyMovementNode() : Node("key_movement_node") {
    key_subscriber = create_subscription<KeyMsg>("key_teleop_control", 10,
			[this](KeyMsg::SharedPtr msg) {ChangeSpeed(msg);});
    movement_publisher = create_publisher<TwistStamped>("cmd_vel", 10);
    timer = create_wall_timer(50ms, [this]() {PublishSpeed();});
}

// Reacts to key input and changes the robot's speed accordingly
void KeyMovementNode::ChangeSpeed(const KeyMsg::SharedPtr& msg) {
    // Reacting to key input
    for (auto key_code : msg->keys) {
	switch(key_code) {
	    case 'w': linSpeed += linAccel; break;
	    case 'a': strafeSpeed -= linAccel; break;
	    case 's': linSpeed -= linAccel; break;
	    case 'd': strafeSpeed += linAccel; break;
	    case 'q': angSpeed -= angAccel; break;
	    case 'e': angSpeed += angAccel; break;
	    case 'r': break;
	}
    }
	
    // Clamping to limit
    linSpeed = std::clamp(linSpeed, -absSpeedLimit, absSpeedLimit);
    strafeSpeed = std::clamp(strafeSpeed, -absSpeedLimit, absSpeedLimit);
    angSpeed = std::clamp(angSpeed, -absAngLimit, absAngLimit);
}

// Publishes speed data for the robot controller and deacceleretes the robot's speed
void KeyMovementNode::PublishSpeed() {
    // Deacceleration
    linSpeed /= deaccel;
    strafeSpeed /= deaccel;
    angSpeed /= deaccel;
    
    // Clearing data to stop the wheels
    if (abs(linSpeed) < 0.001) linSpeed = 0.0;
    if (abs(strafeSpeed) < 0.001) strafeSpeed = 0.0;
    if (abs(angSpeed) < 0.001) angSpeed = 0.0;
    
    // Clamping to prevent UART errors
    linSpeed = std::clamp(linSpeed, -absSpeedLimit, absSpeedLimit);
    strafeSpeed = std::clamp(strafeSpeed, -absSpeedLimit, absSpeedLimit);
    angSpeed = std::clamp(angSpeed, -absAngLimit, absAngLimit);
    
    // Generating message
    auto new_msg = TwistStamped();
    new_msg.twist.linear.x = linSpeed;
    new_msg.twist.linear.y = strafeSpeed;
    new_msg.twist.angular.z = angSpeed;
    
    // Publishing
    movement_publisher->publish(new_msg);
}

KeyMovementNode::~KeyMovementNode() {
	// Empty for now
}

// Initilise then spin
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    // Initialising then spinning
    auto key_movement_node = std::make_shared<KeyMovementNode>();
    rclcpp::spin(key_movement_node);

    rclcpp::shutdown();
    return 0;
}
