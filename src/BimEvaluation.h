#pragma once

#include "BimClassifier.h"
#include <MMM/Motion/Motion.h>

namespace MMM
{
    /**
     * @brief getCategoryName
     * @param cat
     * @return
     */
    std::string getCategoryName(MMM::BimanualLabel cat);

    class BimEvaluation
    {
    public:
        /**
         * BimEvaluation exports the ground truth data and the results from automatic segmentation as csv files
         * @param motions: current motion previously segmented and classified
         * @param referenceMotions: motion including the ground truth data
         * @param motionname: motionname typically including subject id and motion type
         * @param params: struct of all parameters needed in the pipeline
         */
        BimEvaluation(const MMM::MotionRecordingPtr& motions, const MMM::MotionRecordingPtr& referenceMotions, const std::string& motionname, BimParameters params);
        BimEvaluation(const BimEvaluation&) = delete;
        BimEvaluation& operator=(const BimEvaluation&) = delete;
        ~BimEvaluation() {
        }

    };
    typedef std::shared_ptr<BimEvaluation> BimEvaluationPtr;

}
