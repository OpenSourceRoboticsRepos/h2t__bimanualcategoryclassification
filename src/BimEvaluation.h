#ifndef BIMEVALUATION_H
#define BIMEVALUATION_H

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
        // todo: what happens if there is no segmentation
        /**
         * @brief BimEvaluation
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
        float getTotalScore(){
            return totalScore;
        }
        void printScoreCategorywise();
        std::map<BimanualLabel,float> occurance;
        std::map<BimanualLabel,float> scoreCategorywise;


    private:
        float totalScore;


    };
    typedef std::shared_ptr<BimEvaluation> BimEvaluationPtr;

}
#endif // BIMEVALUATION_H
