#ifndef _WSOPML_MODEL_KDL_ARM_MODEL_HPP_
#define _WSOPML_MODEL_KDL_ARM_MODEL_HPP_

#include <kdl/chain.hpp>
#include <kdl/chainfksolver.hpp>

#include "ModelDefs.hpp"

class KdlArmModelUmbratek {
private:
    std::unordered_map<std::string, ArmParameters> arms_;
};

#endif  //_WSOPML_MODEL_KDL_ARM_MODEL_HPP_
