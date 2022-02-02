#pragma once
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



    void getSegmentation(const MMM::MotionRecordingPtr& motions);



private:
    /// Struct including parameters for complete pipeline
    BimParameters params{};
    /// Scene graph for each timestep of the motion
    MMM::BimScenePtr scene;
    /// Categories for each timestep
    std::vector<MMM::BimClassifierPtr> categories;
    /// including the start timestep and label of each segment
    std::vector<std::pair<double, BimanualLabel>> segCategories;



};

typedef std::shared_ptr<SlidingClassifier> SlidingClassifierPtr;

}

