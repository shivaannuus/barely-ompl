#include <Eigen/Core>
#include <Eigen/Geometry>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <set>
#include <string>
#include <vector>

#include "JsonReader.hpp"
#include "KdlArmModel.hpp"

int main()
{
    const std::string path{"/root/ws_ompl/config/kinematics_paramters_apollo.json"};

    KinematicsParamReader kmjr;
    ArmParameters ap;
    kmjr.read(path);
    kmjr.dump(ap);
    //nlohmann::json jsonData;
    //file >> jsonData;

    //ConfigureParmKinematicsParam robotInfo;
    //robotInfo = jsonData;


    std::cout << "!!" << std::endl;
}