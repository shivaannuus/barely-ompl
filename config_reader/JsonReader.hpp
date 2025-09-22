#ifndef _WSOPML_CONFIG_READER_JSON_READER_HPP_
#define _WSOPML_CONFIG_READER_JSON_READER_HPP_

#include <memory>
#include <string>
#include <unordered_map>

#include <nlohmann/json_fwd.hpp>

#include "ModelDefs.hpp"

class KinematicsParamReader {
public:
    KinematicsParamReader();
    KinematicsParamReader(std::string_view path);
    bool read(std::string_view path);
    bool dump(ArmParameters &out);


private:
    std::unique_ptr<nlohmann::json> file_obj_;
    std::unordered_map<std::string, std::string> err_line_;
};

#endif  //_WSOPML_CONFIG_READER_JSON_READER_HPP_