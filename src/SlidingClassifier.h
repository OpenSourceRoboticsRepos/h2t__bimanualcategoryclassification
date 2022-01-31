#ifndef SLIDINGCLASSIFIER_H
#define SLIDINGCLASSIFIER_H

#include "BimScene.h"
#include "BimNodeType.h"
#include "BimClassifier.h"
#include "../MMMSemanticObjectRelations/SemanticObjectRelations.h"

#include <MMM/Motion/Motion.h>
#include <SemanticObjectRelations/Shapes/shape_containers.h>
#include <SemanticObjectRelations/Spatial/SpatialGraph.h>
#include <SemanticObjectRelations/Spatial/SpatialGraph.h>
#include <SemanticObjectRelations/Spatial/SpatialRelations.h>
#include <VirtualRobot/VirtualRobot.h>
#include <VirtualRobot/SceneObject.h>


namespace MMM
{


class SlidingClassifier
{
public:
    /**
     * @brief SlidingClassifier
     * @param scene: including scene graph for each time step
     * @param params: struct including window size and defragmentation thresholds
     */
    SlidingClassifier(MMM::BimScenePtr scene, BimParameters params);
    SlidingClassifier(const SlidingClassifier&) = delete;
    SlidingClassifier& operator=(const SlidingClassifier&) = delete;
    ~SlidingClassifier() {
    }

    /**
     * @brief classifyWithSlidingWindow
     * executes the classification using the parameters set in constructor
     */
    void classifyWithSlidingWindow();

    /**
     * @brief defragmetSegmentation
     * executes defragmentation on previously computed segmentation
     */
    // todo: check that segmentation is alread performed
    void defragmetSegmentation();

    /*void setWindowSize(int size){
        this->window_size = size;
    };*/


    void getSegmentation(const MMM::MotionRecordingPtr& motions);
    int getWindowSize(){return params.window_size;}
    void printClassificationResults();


private:
    /// Struct including parameters for complete pipeline
    BimParameters params{};
    /// Scene graph for each timestep of the motion
    MMM::BimScenePtr scene;

    std::vector<MMM::BimClassifierPtr> categories;
    std::map<double, std::string> segmentation;
    std::vector<std::pair<double, BimanualLabel>> segCategories;



};

typedef std::shared_ptr<SlidingClassifier> SlidingClassifierPtr;

}

#endif //BIMCLASSIFIER_H
