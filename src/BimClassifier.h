#pragma once
#include "BimScene.h"
#include "BimNodeType.h"
#include "../MMMSemanticObjectRelations/SemanticObjectRelations.h"
#include "BimParameter.h"

#include <SemanticObjectRelations/Shapes/shape_containers.h>
#include <VirtualRobot/VirtualRobot.h>
#include <VirtualRobot/SceneObject.h>
#include <SemanticObjectRelations/Spatial/SpatialGraph.h>
#include <SemanticObjectRelations/Spatial/SpatialGraph.h>
#include <SemanticObjectRelations/Spatial/SpatialRelations.h>
#include <MMM/Motion/Motion.h>
#include <MMM/Motion/Annotation/BimanualLabel/BimanualAnnotation.h>


namespace MMM
{

/**
 * @brief The BimClassifier class
 */
class BimClassifier
{
public:
    /**
     * @brief .
     * Classifies given motion segment to one of the categories in BimanualLabel
     *
     *
     * @param scene: including scene graph for each time step
     * @param t_min: minimum timestep of current window
     * @param t_max: maximum timestep of current window
     * @param params
     */
    BimClassifier(const MMM::BimScene* scene, float t_min, float t_max, BimParameters params);

    BimClassifier& operator=(const BimClassifier&) = delete;

    ~BimClassifier() {
    }

    /**
     * @brief getCategory
     * @return get classification result for this segment
     */
    BimanualLabel getCategory(){
        if (this->category == (+BimanualLabel::undefined))
        {
            throw std::runtime_error("No category set for motion in this time interval");
        }
        return category;
    }


private:
    /// initialize segment category as undefined
    BimanualLabel category = BimanualLabel::undefined;


};

typedef std::shared_ptr<BimClassifier> BimClassifierPtr;

}

