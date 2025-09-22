cmake_minimum_required(VERSION 3.25)
project(test_ompl VERSION 0.1.0)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(TargetName ${PROJECT_NAME}_${PROJECT_VERSION})
find_package(ompl REQUIRED)
find_package(fcl REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(glog REQUIRED)
find_package(Eigen3 REQUIRED)

# main
add_executable(${TargetName}
    main.cpp
)
target_link_libraries(${TargetName} PRIVATE 
    ompl
)
target_include_directories(${TargetName} PRIVATE 
    /usr/include/ompl-1.5
    /usr/include/eigen3
)

# playground
add_executable(${TargetName}_playground
    #KinematicChainBenchmark.cpp
    MyKinematicChainBenchmark.cpp
)
target_link_libraries(${TargetName}_playground PRIVATE 
    ompl
)
target_include_directories(${TargetName}_playground PRIVATE 
    /usr/include/ompl-1.5
    /usr/include/eigen3
)

# gptworks
add_executable(${TargetName}_gptworks
    gptworks.cpp
)
target_link_libraries(${TargetName}_gptworks PRIVATE 
    ompl
    fcl
)
target_include_directories(${TargetName}_gptworks PRIVATE 
    /usr/include/ompl-1.5
    /usr/include/eigen3
)

# a new start from kdl
add_executable(${TargetName}_kdl
    model/KdlArmModel.cpp
    model/ModelDefs.cpp
    test/TestArmModel.cpp
)

target_include_directories(${TargetName}_kdl PRIVATE
    ./
    # nlohmann/ 
    config_reader/
    model/
    test/
    /usr/include/eigen3
)

target_link_libraries(${TargetName}_kdl PRIVATE
    orocos-kdl
    glog    
)
