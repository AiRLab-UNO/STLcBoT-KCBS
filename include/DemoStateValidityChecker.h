//
// Created by redwan on 3/17/25.
//

#ifndef OMPL_DEMOSTATEVALIDITYCHECKER_H
#define OMPL_DEMOSTATEVALIDITYCHECKER_H
#include "DemoGoalCondition.h"
#include "olcUTIL_QuadTree.h"
/*
When performing Multi-Robot Motion Planning, it is sometimes the case that
robots are treated as "dynamic obstacles" by other robots (e.g. Prioritized Planning and Kinodynamic Conflict-Based Search).
Thus, we have extended OMPL to account for dynamic obstacles. To do so, one must implement an additional method called
``areStatesValid" from the StateValidityChecker class. The method should return true if state1 and state2 are not in collision.
state2 is a pair consisting of the actual state and the SpaceInformation from which the state lives. The SpaceInformation object is included
so that heterogeneous robots can be properly accounted for (see the example below). Keep in mind that
time-dependence is handled generically within OMPL. Please see ob::StateValidityChecker::isValid(const State *state, const double time)
for details.
*/
class myDemoStateValidityChecker: public ob::StateValidityChecker
{
public:
    myDemoStateValidityChecker(const ob::SpaceInformationPtr &si, const ParamPtr& pm): ob::StateValidityChecker(si)
    {
        radii_ = pm->get_param<double>("robot_radius");
        auto obstacles = pm->get_ndarray<double>("obstacles");
        for (int i = 0; i < obstacles.size(); ++i)
        {
            obstacle obs;
            obs.id = i;
            obs.type = obstacles[i][0];
            obs.width = obstacles[i][3] * 2;
            obs.height = obstacles[i][4] * 2;

//            rectangle	- An axis aligned quad defined by a top left point, and a size


            obs.x = obstacles[i][1] - obs.width / 2.0;
            obs.y = obstacles[i][2] - obs.height / 2.0;

            // add this to quadtree
            olc::utils::geom2d::rect<float> rect{{obs.x, obs.y}, {obs.width, obs.height}};
            obstacles_.insert(obs, rect);
        }
    }

    // Answers the question: is the robot described by `si_` at `state` valid?
    bool isValid(const ompl::base::State *state) const override
    {
        if (!si_->satisfiesBounds(state)) {
            return false; // Ensure state is within bounds
        }
        // cast the abstract state type to the type we expect
        const auto *se2state = state->as<ob::SE2StateSpace::StateType>();

        // check if the state is valid with respect to obstacle
        obstacle obs;
        obs.id = 0;
        obs.type = 2;

        obs.width = radii_ * 2;
        obs.height = radii_ * 2;
        //            rectangle	- An axis aligned quad defined by a top left point, and a size
        obs.x = se2state->getX() - obs.width / 2.0;
        obs.y = se2state->getY() - obs.height / 2.0;

        olc::utils::geom2d::rect<float> rect{{obs.x, obs.y}, {obs.width, obs.height}};

        auto potential_collisions = obstacles_.search(rect);
        if(!potential_collisions.empty())
        {
            for(auto& it: potential_collisions)
            {
//                OMPL_DEBUG("[DemoStateValidityChecker] Collision detected with obstacle %d", it->item.id);
                return false; // collision detected
            }
        }

        // extract the first component of the state and cast it to what we expect
        const auto *pos = se2state->as<ob::RealVectorStateSpace::StateType>(0);

        // extract the second component of the state and cast it to what we expect
        const auto *rot = se2state->as<ob::SO2StateSpace::StateType>(1);

        // one must code required logic to figure out if state at pos & rot is valid.

        // this returns a value that is always true but uses the two variables we define, so we avoid compiler warnings
        return (const void*)rot != (const void*)pos;
    }

    // Answers the question: does the robot described by `si_` at `state1` avoid collision with some other robot described by a different `si` located at `state2`?
    bool areStatesValid(const ompl::base::State* state1, const std::pair<const ompl::base::SpaceInformationPtr,const ompl::base::State*> state2) const override
    {
        /* We assume robots are all disks of varying size (see myDemoStateValidityChecker::radii_) */

        // one can get the names of robots via these commands
        std::string robot1 = si_->getStateSpace()->getName();
        std::string robot2 = state2.first->getStateSpace()->getName();

        // one can get the states of robots via these commands
        const auto *robot1_state = state1->as<ob::SE2StateSpace::StateType>();
        const auto *robot2_state = state2.second->as<ob::SE2StateSpace::StateType>();

        // one must code required logic to figure out if robot1 at state1 collides with robot2 at state2
        // this example assumes all robots are disks in R^2 of varying sizes.
        double rad1 = radii_;
        double rad2 = radii_;

        const double* robot1_pos = robot1_state->as<ob::RealVectorStateSpace::StateType>(0)->values;
        const double* robot2_pos = robot2_state->as<ob::RealVectorStateSpace::StateType>(0)->values;

        double dist = sqrt(pow(robot1_pos[0] - robot2_pos[0], 2) + pow(robot1_pos[1] - robot2_pos[1], 2));

        return dist > (rad1 + rad2);
    }
private:
    double radii_ = 0.345;
    struct obstacle{
        int id;
        int type;
        float x;
        float y;
        float width;
        float height;
    };
    olc::utils::QuadTreeContainer<obstacle> obstacles_;
};

#endif //OMPL_DEMOSTATEVALIDITYCHECKER_H
