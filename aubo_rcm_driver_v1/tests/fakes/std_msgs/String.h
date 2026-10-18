#pragma once
#include <ros/ros.h>
namespace std_msgs {
struct String { using ConstPtr = std::shared_ptr<const String>; std::string data; };
}
