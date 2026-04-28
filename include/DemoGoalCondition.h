//
// Created by redwan on 3/17/25.
//

#ifndef OMPL_DEMOGOALCONDITION_H
#define OMPL_DEMOGOALCONDITION_H
#include "DemoPropagateFunction.h"

class myDemoGoalCondition: public ob::GoalRegion
{
public:
    myDemoGoalCondition(const ob::SpaceInformationPtr &si, std::pair<float, float> goal):
        ob::GoalRegion(si), gx_(goal.first), gy_(goal.second)
    {
        threshold_ = 0.3;
    }

    double distanceGoal(const ob::State *st) const override
    {
        const auto *robot_state = st->as<ob::SE2StateSpace::StateType>();
        const double* robot_pos = robot_state->as<ob::RealVectorStateSpace::StateType>(0)->values;
        return sqrt(pow(robot_pos[0] - gx_, 2) + pow(robot_pos[1] - gy_, 2));
    }
private:
    int gx_;
    int gy_;
};

#endif //OMPL_DEMOGOALCONDITION_H
