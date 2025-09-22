#include "JsonReader.hpp"

#include <fstream>

#include <glog/logging.h>
#include <nlohmann/json.hpp>

using nlohmann::json;

KinematicsParamReader::KinematicsParamReader()
    : file_obj_{nullptr}
    , err_line_{}
{
}

KinematicsParamReader::KinematicsParamReader(std::string_view path)
    : KinematicsParamReader()
{
    read(path);
}

bool KinematicsParamReader::read(std::string_view path)
{
    err_line_.clear();
    std::ifstream file(path.data());
    if (!file.is_open()) {
        LOG(ERROR) << "Error opening JSON file: kinematics_paramters.json.File path: " << path;
        err_line_.insert({"cannot open", path.data()});
        return false;
    }

    file_obj_ = std::make_unique<json>();

    try {
        file >> *file_obj_;
    }
    catch (const json::parse_error &e) {
        LOG(ERROR) << "JSON parse error in file " << path << ": " << e.what();
        err_line_.insert({"parse error", path.data()});
        return false;
    }

    if (file_obj_->empty()) {
        err_line_.insert({"empty file", path.data()});
        return false;
    }

    return true;
}

bool KinematicsParamReader::dump(ArmParameters &out)
{
    return false;
}
