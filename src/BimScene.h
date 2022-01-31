#ifndef BIMSCENE_H
#define BIMSCENE_H

#include "SemanticObjectRelations.h"
#include "BimNodeType.h"
#include <MMM/Motion/Motion.h>
#include <SemanticObjectRelations/Shapes/shape_containers.h>
#include <SemanticObjectRelations/Spatial/SpatialGraph.h>
#include <SemanticObjectRelations/Spatial/SpatialRelations.h>
#include <SemanticObjectRelations/Spatial/SpatialGraph.h>
#include <VirtualRobot/VirtualRobot.h>
#include <VirtualRobot/SceneObject.h>

namespace MMM
{


class BimScene
{
public:
    /**
     * @brief BimScene
     * @param sem
     * @param motions
     * @param params
     */
    BimScene(SemObjRelationsPtr sem, const MMM::MotionRecordingPtr& motions, BimParameters params);

    BimScene();

    BimScene(const BimScene&) = delete;

    BimScene& operator=(const BimScene&) = delete;

    ~BimScene() {
    }

    /**
     * @brief assignGroupIdentities
     * @param backgroundelements
     */
    void assignGroupIdentities(const std::vector<std::string>& backgroundelements);

    /**
     * @brief assignGroupIdentities
     * @param timestep
     */
    void assignGroupIdentities(float timestep);

    /**
     * @brief assignGroupIdentitiesWithoutPadding
     * @param timestep
     */
    void assignGroupIdentitiesWithoutPadding(float timestep);


    void printCurrentGroupIdentities(float timestep);
    void printHandGroupInteractions(float timestep);
    std::vector<MMM::BimNodeTypePtr> returnCurrentMembersOfGroup(const std::vector<BimNodeTypePtr> &fullgrouplist, const MMM::BimNodeType::Group group, float timestep);
    std::vector<MMM::BimNodeTypePtr> returnCurrentMembersOfGroup(const MMM::BimNodeType::Group group, float timestep);
    void extractMotionInformation(MotionRecording &motions, const std::string& motionname);
    MMM::BimNodeTypePtr getNodebyName(const std::string& name);

    int gethandGroupInteractionListSize(float t){
        return getHandGroupInteractionList(t).size();
    }
    int gethandGroupInteractionListSizeWithoutPadding(float timestep){
        float t = getNearestTimestep(timestep);
        return nopadding_handGroupInteractionLists.at(t).size();
    }
    std::vector<MMM::BimNodeTypePtr> getHandGroupInteractionList(float timestep){
        float t = getNearestTimestep(timestep);
        return handGroupInteractionLists.at(t);
    }
    std::vector<MMM::BimNodeTypePtr> findNeighborsWithContact(std::string node_name, float t);


    float getNearestTimestep(float timestep){
        auto it = std::lower_bound(timestepList.begin(), timestepList.end(), timestep);
        auto prev = std::prev(it);
        if(std::abs(*it - timestep) < std::abs(timestep - *prev)){
            return *it;
        }
        else{
            return *prev;
        }
        throw std::runtime_error("Timestep out of range");
    }

private:
    MMM::MotionRecordingPtr motions;
    std::map<float, semrel::SpatialGraph> graphs;
    std::map<float, semrel::SpatialGraph> nopadding_graphs;
    std::map<float, std::vector<MMM::BimNodeTypePtr>> nopadding_handGroupInteractionLists;
    SemObjRelationsPtr sem;
    std::map<float, std::vector<MMM::BimNodeTypePtr>> handGroupInteractionLists;
    std::vector<MMM::BimNodeTypePtr> nodeTypeList;
    std::vector<float> timestepList;
    std::vector<semrel::SpatialGraph::Vertex> findNeighborsWithRelation(const SemObjRelationsPtr &sem, semrel::SpatialGraph::Vertex vertex);
    bool boundingBoxes;

};

typedef std::shared_ptr<BimScene> BimScenePtr;

}

#endif // BIMSCENE_H
