#ifndef BIMCLASSIFIER_H
#define BIMCLASSIFIER_H

#include "BimScene.h"
#include "BimNodeType.h"
#include "../MMMSemanticObjectRelations/SemanticObjectRelations.h"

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
     *
     *
     *
     * @param scene
     * @param t_min
     * @param t_max
     * @param params
     */
    BimClassifier(const MMM::BimScenePtr& scene, float t_min, float t_max, BimParameters params);

    /**
     * @brief BimClassifier
     */
    BimClassifier(const BimClassifier&) = delete;

    BimClassifier& operator=(const BimClassifier&) = delete;

    ~BimClassifier() {
    }

    /**
     * @brief getCategory
     * @return
     */
    BimanualLabel getCategory(){
        return category;
    }


private:
    MMM::BimScenePtr scene;
    BimanualLabel category = BimanualLabel::undefined;
    float vel_threshold;
    float vel_equality_threshold{};
    float offset_threshold ;

};

typedef std::shared_ptr<BimClassifier> BimClassifierPtr;

}

#endif //BIMCLASSIFIER_H
