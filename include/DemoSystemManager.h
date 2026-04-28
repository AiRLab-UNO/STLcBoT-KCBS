//
// Created by redwan on 3/17/25.
//

#ifndef OMPL_DEMOSYSTEMMANAGER_H
#define OMPL_DEMOSYSTEMMANAGER_H
#include "DemoStateValidityChecker.h"
/*
Initially, K-CBS is a fully decoupled algorithm. However, in
certain scenarios, coupling sub-sets of robots are neccesssary to find plans. Thus,
K-CBS couples certain robots, as needed, while planning. The user must create this behavior based on problem specific elements.
Thus, the user may implement a SystemMerger, which returns a new omrc::SpaceInformation and omrb::ProblemDefintion pair after
coupling individuals index1 and index2 together.K-CBS calls the merge function, as needed, to find solutions. In the first case,
K-CBS is a fully coupled planner. However, experiments show that this is rarely needed and K-CBS usually finds solutions much before
this point. Nevertheless, the capabilities are possible.
*/
class myDemoSystemMerger: public omrc::SystemMerger
{
public:
    myDemoSystemMerger(const omrc::SpaceInformationPtr &si, const omrb::ProblemDefinitionPtr pdef): omrc::SystemMerger(si, pdef) {};

    virtual std::pair<const omrc::SpaceInformationPtr, const ompl::multirobot::base::ProblemDefinitionPtr> merge(const int index1, const int index2) const override
    {
        // actually perform the problem set-up here and return the SpaceInformation and ProblemDefinition -- return pair with nullptrs if unable to merge
        if (index1 > 0 && index2 > 0)
            return std::make_pair(nullptr, nullptr);
        else
            return std::make_pair(nullptr, nullptr);
    }
};

#endif //OMPL_DEMOSYSTEMMANAGER_H
