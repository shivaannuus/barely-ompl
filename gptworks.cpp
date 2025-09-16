#include <array>
#include <memory>
#include <vector>
#include <unordered_set>

#include <ompl/base/SpaceInformation.h>
#include <ompl/base/ScopedState.h>
#include <ompl/base/ProblemDefinition.h>
#include <ompl/base/objectives/PathLengthOptimizationObjective.h>
#include <ompl/base/PlannerStatus.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ompl/geometric/PathSimplifier.h>
#include <fcl/fcl.h>

namespace ob = ompl::base;
namespace og = ompl::geometric;
using fcl::CollisionObjectd;
using fcl::CollisionRequestd;
using fcl::CollisionResultd;
using fcl::Quaterniond;
using fcl::Transform3d;
using fcl::Vector3d;

constexpr int DOF = 7;

// -------- 机械臂描述（占位） ----------
struct LinkGeom
{
    std::shared_ptr<fcl::CollisionGeometryd> geom;
    std::shared_ptr<CollisionObjectd> obj; // 包装了 geom
};

struct RobotModel
{
    // 关节上下限（按你的机械臂填写）
    std::array<double, DOF> qmin, qmax;
    // 连杆碰撞几何（可用 mesh：fcl::BVHModel；或几何原语 box/sphere/capsule）
    std::vector<LinkGeom> links;

    // 不检查的自碰撞对（连杆索引编码成一对 i<j）
    std::unordered_set<uint64_t> disabledPairs;

    // 环境对象（静态）
    std::vector<std::shared_ptr<CollisionObjectd>> environment;
};

// 将(i,j)编码为 64 位 key
inline uint64_t pairKey(int i, int j)
{
    if (i > j)
        std::swap(i, j);
    return (static_cast<uint64_t>(i) << 32) | static_cast<uint32_t>(j);
}

// 占位：给定 q[7]，计算每个连杆的世界位姿
// 你需用自己的 FK 实现（KDL/Pinocchio/RBDL/自写 DH）
static void forwardKinematics(const std::array<double, DOF> &q,
                              std::vector<Transform3d> &T_world_link)
{
    // 示例：全部单位变换（请替换为真实 FK）
    for (auto &T : T_world_link)
        T.setIdentity();
}

// -------- State Validity Checker ----------
class ArmValidityChecker : public ob::StateValidityChecker
{
public:
    ArmValidityChecker(const ob::SpaceInformationPtr &si, RobotModel *robot)
        : ob::StateValidityChecker(si), robot_(robot) {}

    bool isValid(const ob::State *state) const override
    {
        const auto *rv = state->as<ob::RealVectorStateSpace::StateType>();
        std::array<double, DOF> q{};
        for (int i = 0; i < DOF; ++i)
            q[i] = rv->values[i];

        // FK：更新连杆位姿
        std::vector<Transform3d> T(robot_->links.size());
        forwardKinematics(q, T);
        for (size_t i = 0; i < robot_->links.size(); ++i)
        {
            robot_->links[i].obj->setTransform(T[i]);
            robot_->links[i].obj->computeAABB();
        }

        // 自碰撞
        CollisionRequestd req;
        CollisionResultd res;
        for (int i = 0; i < (int)robot_->links.size(); ++i)
        {
            for (int j = i + 1; j < (int)robot_->links.size(); ++j)
            {
                if (robot_->disabledPairs.count(pairKey(i, j)))
                    continue;
                res.clear();
                fcl::collide(robot_->links[i].obj.get(),
                             robot_->links[j].obj.get(), req, res);
                if (res.isCollision())
                    return false;
            }
        }

        // 环境碰撞
        for (size_t i = 0; i < robot_->links.size(); ++i)
        {
            for (auto &obs : robot_->environment)
            {
                res.clear();
                fcl::collide(robot_->links[i].obj.get(), obs.get(), req, res);
                if (res.isCollision())
                    return false;
            }
        }
        return true;
    }

private:
    RobotModel *robot_;
};

// -------- 连续碰撞检查（边检查） ----------
class ArmMotionValidator : public ob::MotionValidator
{
public:
    ArmMotionValidator(const ob::SpaceInformationPtr &si,
                       const ArmValidityChecker *checker,
                       double maxDeltaPerJointRad = 1.0 * M_PI / 180.0) // 1°
        : ob::MotionValidator(si),
          checker_(checker),
          maxDelta_(maxDeltaPerJointRad)
    {
    }

    bool checkMotion(const ob::State *s1, const ob::State *s2) const override
    {
        std::vector<ob::State *> states;
        this->getStates(s1, s2, states);
        for (auto *s : states)
        {
            if (!checker_->isValid(s))
            {
                // 释放中间状态
                for (auto *p : states)
                    si_->freeState(p);
                return false;
            }
        }
        for (auto *p : states)
            si_->freeState(p);
        return true;
    }

    // 依据最大关节步长自动细分
    void getStates(const ob::State *s1, const ob::State *s2,
                   std::vector<ob::State *> &states) const
    {
        const auto *a = s1->as<ob::RealVectorStateSpace::StateType>();
        const auto *b = s2->as<ob::RealVectorStateSpace::StateType>();
        double maxDelta = 0.0;
        for (int i = 0; i < DOF; ++i)
        {
            maxDelta = std::max(maxDelta, std::abs(b->values[i] - a->values[i]));
        }
        int segments = std::max(1, (int)std::ceil(maxDelta / maxDelta_));
        states.reserve(segments + 1);
        for (int k = 0; k <= segments; ++k)
        {
            double t = double(k) / double(segments);
            auto *s = si_->allocState()->as<ob::RealVectorStateSpace::StateType>();
            for (int i = 0; i < DOF; ++i)
            {
                s->values[i] = a->values[i] + t * (b->values[i] - a->values[i]);
            }
            states.push_back(s);
        }
    }

private:
    const ArmValidityChecker *checker_;
    double maxDelta_;
};

// -------- 组装 SimpleSetup ----------
int main()
{
    // 1) 状态空间（R^7）
    auto space = std::make_shared<ob::RealVectorStateSpace>(DOF);

    // 关节限位（示例：-170°~170°）
    ob::RealVectorBounds bounds(DOF);
    for (int i = 0; i < DOF; ++i)
    {
        bounds.setLow(i, -170.0 * M_PI / 180.0);
        bounds.setHigh(i, 170.0 * M_PI / 180.0);
    }
    space->setBounds(bounds);

    og::SimpleSetup ss(space);

    // 2) 机械臂模型与环境（你需要填充）
    RobotModel robot;
    robot.links.resize(7);
    for (int i = 0; i < 7; ++i)
    {
        // 示例：每个连杆用一段 capsule（长 0.3，半径 0.04）
        auto cap = std::make_shared<fcl::Capsuled>(0.04, 0.30);
        robot.links[i].geom = cap;
        robot.links[i].obj = std::make_shared<CollisionObjectd>(cap);
    }
    // 示例环境：一个立方体障碍
    {
        auto box = std::make_shared<fcl::Boxd>(0.5, 0.5, 0.5);
        auto obs = std::make_shared<CollisionObjectd>(box);
        Transform3d T;
        T.setIdentity();
        T.translation() = Vector3d(0.5, 0.0, 0.3);
        obs->setTransform(T);
        obs->computeAABB();
        robot.environment.push_back(obs);
    }
    // 自碰撞忽略（示例：相邻对不检查）
    for (int i = 0; i < 6; ++i)
        robot.disabledPairs.insert(pairKey(i, i + 1));

    // 3) 有效性检查器 & 连续检查
    auto svc = std::make_shared<ArmValidityChecker>(ss.getSpaceInformation(), &robot);
    ss.setStateValidityChecker(svc);
    ss.getSpaceInformation()->setStateValidityCheckingResolution(0.01); // 可调
    ss.getSpaceInformation()->setMotionValidator(
        std::make_shared<ArmMotionValidator>(ss.getSpaceInformation(), svc.get(), 1.0 * M_PI / 180.0));

    // 4) 起止状态（示例）
    ob::ScopedState<> start(space), goal(space);
    for (int i = 0; i < DOF; ++i)
        start[i] = 0.0;
    goal[0] = 30.0 * M_PI / 180.0;
    goal[1] = -20.0 * M_PI / 180.0;
    goal[2] = 10.0 * M_PI / 180.0;
    goal[3] = 40.0 * M_PI / 180.0;
    goal[4] = 0.0;
    goal[5] = -30.0 * M_PI / 180.0;
    goal[6] = 15.0 * M_PI / 180.0;

    ss.setStartAndGoalStates(start, goal);

    // 5) 规划器
    auto planner = std::make_shared<og::RRTConnect>(ss.getSpaceInformation());
    planner->setRange(0.1); // 扩展步长（弧度），可调
    ss.setPlanner(planner);

    // 6) 可选：目标偏置、优化目标
    ss.getPlanner()->as<og::RRTConnect>()->setGoalBias(0.1);
    ss.setOptimizationObjective(std::make_shared<ob::PathLengthOptimizationObjective>(ss.getSpaceInformation()));

    // 7) 运行
    ob::PlannerStatus solved = ss.solve(2.0); // 秒
    if (solved)
    {
        // 8) 路径简化
        og::PathGeometric &path = ss.getSolutionPath();
        og::PathSimplifier simplifier(ss.getSpaceInformation());
        simplifier.shortcutPath(path);
        simplifier.reduceVertices(path);

        // 输出路径点
        for (std::size_t i = 0; i < path.getStateCount(); ++i)
        {
            const auto *s = path.getState(i)->as<ob::RealVectorStateSpace::StateType>();
            std::cout << "wp" << i << ": ";
            for (int j = 0; j < DOF; ++j)
                std::cout << s->values[j] << " ";
            std::cout << "\n";
        }
    }
    else
    {
        std::cerr << "No solution.\n";
    }
    return 0;
}
