#ifndef _WSOPML_MODEL_MODEL_DEFS_HPP_
#define _WSOPML_MODEL_MODEL_DEFS_HPP_

#include <kdl/chain.hpp>
#include <nlohmann/json_fwd.hpp>

enum class JointType
{
    Revolute,
    Prismatic
};

enum class ArmType
{
    LeftUmbra,
    RightUmbra,
    LeftRokae,
    RightRokae
};

struct JointParamters
{
    JointType type;
    int index;
    double alpha_rad;
    double a_m;
    double d_m;
    double theta_rad;

    double max_joint_deviation_rad;
    double joint_limits_max;
    double joint_limits_min;
};

struct ArmParameters
{
    std::string arm_name;
    std::string version;

    KDL::Frame base_in_world;
    KDL::Frame tcp_in_flange;
    KDL::Frame ftsensor_in_flange;

    std::vector<JointParamters> joints;
    int collision_sensitivity;  //TODO: seems should put to other place
};

void from_json(const nlohmann::json &json, ArmParameters &arm);
void from_json(const nlohmann::json &json, JointParamters &joint);
void from_json(const nlohmann::json &json, KDL::Frame &frame);

#endif  //_WSOPML_MODEL_MODEL_DEFS_HPP_