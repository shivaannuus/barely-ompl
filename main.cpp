#include <iostream>

#include <ompl/base/SpaceInformation.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/base/spaces/SE3StateSpace.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>

namespace ob = ompl::base;
namespace og = ompl::geometric;

bool isStateValid(const ob::State *state)
{
    const auto *se3state = state->as<ob::SE3StateSpace::StateType>();
    // const auto *pos = se3state->as<ob::RealVectorStateSpace::StateType>(0);
    // const auto *rot = se3state->as<ob::SO3StateSpace::StateType>(1);

    return se3state != nullptr;
}

void planWithSimpleSetup()
{
    // construct the state space we are planning in
    auto space = std::make_shared<ob::SE3StateSpace>();

    // cubic bounds
    auto bounds = ob::RealVectorBounds(3);
    bounds.setLow(-1);
    bounds.setHigh(1.0);
    space->setBounds(bounds);

    og::SimpleSetup ss(space);
    ss.setStateValidityChecker(isStateValid);

    ob::ScopedState<> start(space);
    start.random();

    ob::ScopedState<> goal(space);
    goal.random();

    ss.setStartAndGoalStates(start, goal);

    auto ppp = ss.getPlanner(); // nullptr
    ss.setPlanner(std::make_shared<og::RRTConnect>(ss.getSpaceInformation()));
    ob::PlannerStatus solved = ss.solve(1.0);
    std::cout << "ss.getPlanner()->getName()=" << ss.getPlanner()->getName() << std::endl;
    if (solved)
    {
        std::cout << "Found solution:" << std::endl;
        // print the path to screen
        ss.simplifySolution();
        ss.getSolutionPath().print(std::cout);
    }
}

int main()
{
    planWithSimpleSetup();
}
