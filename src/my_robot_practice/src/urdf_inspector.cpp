#include "rclcpp/rclcpp.hpp"
#include <urdf/model.h>
#include <cmath>
#include <limits>

namespace my_robot_practice {

// urdf joint type is an enum (number), convert it to text for logging
static const char * jointTypeName(int t)
{
    switch (t) {
        case urdf::Joint::REVOLUTE:   return "revolute";
        case urdf::Joint::CONTINUOUS: return "continuous";
        case urdf::Joint::PRISMATIC:  return "prismatic";
        case urdf::Joint::FIXED:      return "fixed";
        case urdf::Joint::FLOATING:   return "floating";
        case urdf::Joint::PLANAR:     return "planar";
        default:                      return "unknown";
    }
}

class URDFInspector : public rclcpp::Node
{
public:
    explicit URDFInspector(const rclcpp::NodeOptions & options)
    : Node("urdf_inspector", options)
    {
        RCLCPP_INFO(this->get_logger(), "URDFInspector started.");
        std::string xml = this->declare_parameter<std::string>("robot_description", "");
        if (!model.initString(xml)) {
            RCLCPP_ERROR(this->get_logger(), "Failed to initialize URDF model.");
            return;
        }
 
        for(const auto & [name, joint] : model.joints_){
                const auto & p = joint->parent_to_joint_origin_transform.position;   // x, y, z ఇక్కడ ఉన్నాయి
                RCLCPP_INFO(this->get_logger(),
                 "%s: type=%s, %s -> %s, xyz=(%.2f, %.2f, %.2f)",
                name.c_str(),
                jointTypeName(joint->type),               // type: number -> text
                joint->parent_link_name.c_str(),          // parent link పేరు
                joint->child_link_name.c_str(),           // child link పేరు
                p.x, p.y, p.z);
        }       
    }

private:
    std::string robot_description;
    urdf::Model model;
    // std::string xml = this->declare_parameter<std::string>("robot_description", "");
};

}  // namespace my_robot_practice

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(my_robot_practice::URDFInspector)