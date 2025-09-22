#include "ModelDefs.hpp"

#include "nlohmann/json.hpp"

void from_json(const nlohmann::json &json, ArmParameters &arm)
{
    json.at("arm_name").get_to(arm.arm_name);
    json.at("version").get_to(arm.version);
    json.at("base_in_world").get_to(arm.base_in_world);
    json.at("tcp_in_flange").get_to(arm.tcp_in_flange);
    json.at("ftsensor_in_flange").get_to(arm.ftsensor_in_flange);
    json.at("joints").get_to(arm.joints);
    json.at("collision_sensitivity").get_to(arm.collision_sensitivity);
}

void from_json(const nlohmann::json &json, JointParamters &joint)
{
    json.at("type").get_to(joint.type);
    json.at("index").get_to(joint.index);
    json.at("alpha_rad").get_to(joint.alpha_rad);
    json.at("a_m").get_to(joint.a_m);
    json.at("d_m").get_to(joint.d_m);
    json.at("theta_rad").get_to(joint.theta_rad);

    json.at("max_joint_deviation_rad").get_to(joint.max_joint_deviation_rad);
    json.at("joint_limits_max").get_to(joint.joint_limits_max);
    json.at("joint_limits_min").get_to(joint.joint_limits_min);
}

namespace KDL {
void from_json(const nlohmann::json &json, KDL::Frame &frame)
{
    double rpy[3];
    double trans[3];
    json.at("rotation_rad").get_to(rpy);
    json.at("translation_m").get_to(trans);

    frame.M = KDL::Rotation::RPY(rpy[0], rpy[1], rpy[2]);
    frame.p.x(trans[0]);
    frame.p.x(trans[1]);
    frame.p.x(trans[2]);
}
}  //namespace KDL