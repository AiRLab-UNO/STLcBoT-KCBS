//
// Created by redwan on 3/19/25.
//

#ifndef OMPL_MULTIROBOTPLANNER_H
#define OMPL_MULTIROBOTPLANNER_H
#include "ParamManager.h"
#include "DemoSystemManager.h"
#include <ompl/tools/benchmark/Benchmark.h>
#include <ompl/util/RandomNumbers.h>
#include <ompl/base/spaces/SE2StateSpace.h>
#include <mutex>
#include <map>

// Original planner allocators
inline ompl::base::PlannerPtr rrtPlannerAllocator(const ompl::base::SpaceInformationPtr &si)
{
    const oc::SpaceInformationPtr siC = std::static_pointer_cast<ompl::control::SpaceInformation>(si);
    ompl::base::PlannerPtr planner = std::make_shared<oc::RRT>(siC);
    return planner;
}

inline ompl::base::PlannerPtr bowPlannerAllocator(const ompl::base::SpaceInformationPtr &si, const ParamPtr &pm)
{
    const oc::SpaceInformationPtr siC = std::static_pointer_cast<ompl::control::SpaceInformation>(si);
    auto planner = std::make_shared<ompl::control::BOW>(siC);
    planner->setNumSamples(pm->get_param<int>("num_samples"));
    planner->setGoalRadius(pm->get_param<double>("goal_radius"));
    planner->setPredictTime(pm->get_param<double>("predict_time"));
    planner->setPrefSpeedIndex(pm->get_param<int>("pref_speed_index"));

    return planner;
}

enum TaskPlannerType {
    KCBS = 0,
    STLCBS,
    PP
};

enum MotionPlannerType{
    RRT = 0,
    BOW
};
using ParamMap = std::unordered_map<std::string, std::pair<float, float>>;
using STD_TRAJ_VEC = std::map<int, std::vector<std::vector<double>>>;

class MultiRobotPlanner {
public:
    explicit MultiRobotPlanner(const ParamPtr& pm);
    ~MultiRobotPlanner();

    void plan(const TaskPlannerType& taskPlanner, const MotionPlannerType& motionPlanner);
    void setSaveOutput(bool saveOutput);

    double getPathLength() const;
    STD_TRAJ_VEC getTrajRobots() const;

private:
    // Member variables
    ParamPtr pm_;
    int num_robots_ = 0;
    bool saveOutput_ = false;

    static double path_length_;
    static std::mutex static_mutex_;

    std::mutex instance_mutex_; // for protecting `plan` method

    std::shared_ptr<omrc::SpaceInformation> ma_si_;
    std::shared_ptr<omrb::ProblemDefinition> ma_pdef_;
    STD_TRAJ_VEC traj_robots_;
    std::shared_ptr<STLRom::STLDriver> stl_driver_;

    // Internal helper functions
    void getLocation(const std::string& name, ParamMap& loc);
    void constructIndividualPlanner(ParamMap& start_map, ParamMap& goal_map, int idx);

    void runPPPlanner();
    void runKCBSPlanner();
    void runSTLCBSPlanner();

    void handleSolution();
    void saveResult(omrb::PlanPtr solution);
    void populateRobots(omrb::PlanPtr solution);
    void createSpecFile(const ParamPtr& pm);
};

#endif //OMPL_MULTIROBOTPLANNER_H
