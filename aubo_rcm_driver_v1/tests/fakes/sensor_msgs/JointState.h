#pragma once
#include <ros/ros.h>
namespace sensor_msgs {
struct JointState {
    using ConstPtr = std::shared_ptr<const JointState>;
    struct { ros::Time stamp; } header;
    std::vector<std::string> name;
    std::vector<double> position;
};
}
