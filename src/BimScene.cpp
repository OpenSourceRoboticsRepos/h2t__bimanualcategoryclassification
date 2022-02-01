#include "BimScene.h"
#include "BimNodeType.h"
#include "BimScene.h"

#include <MMM/Motion/MotionReaderXML.h>
#include <MMM/Motion/Plugin/KinematicPlugin/KinematicSensor.h>
#include <MMM/Motion/Plugin/ModelPosePlugin/ModelPoseSensor.h>

#include <SemanticObjectRelations/Spatial/evaluate_relations.h>
#include <SimoxUtility/math/convert.h>
#include <VirtualRobot/RobotConfig.h>
#include <VirtualRobot/RobotNodeSet.h>
#include <VirtualRobot/EndEffector/EndEffector.h>
#include <VirtualRobot/Visualization/CoinVisualization/CoinVisualization.h>
#include <VirtualRobot/SceneObject.h>
#include <VirtualRobot/Visualization/VisualizationNode.h>
#include <utility>
#include <memory>

using namespace semrel;
using namespace semrel::spatial;
using namespace MMM;


BimScene::BimScene(SemObjRelationsPtr semRel, const MotionRecordingPtr& motions, BimParameters params)
{
    this->motions = motions;
    this->sem = std::move(semRel);
    this->boundingBoxes = params.useBoxes;
    this->params = params;

    MMM_INFO << "----------------In create scene -----------------" << motions->getCommonMinTimestep() << " " << std::endl;
    float maxTimestep = motions->getFirstMotion()->getMaxTimestep();
    timestepList = motions->getReferenceModelMotion()->getTimesteps();
    std::cout << timestepList.at(0) << "  " << timestepList.at(timestepList.size()-1) << std::endl;
    for(const MMM::MotionPtr& motion : *motions){
        if(motion->getMaxTimestep() > maxTimestep){
            maxTimestep = motion->getMaxTimestep();
        }
    }

    if(boundingBoxes){
        for(float timestep : timestepList){
            semrel::SpatialGraph graph;
            graph = sem->evaluateSpatialRelations(timestep, 1);
            const semrel::SpatialRelations filter({ semrel::SpatialRelations::Type::contact,
                                                    semrel::SpatialRelations::Type::dynamic_stable});
            semrel::SpatialGraph contacts_graph = graph.filtered(filter);
            graphs.insert(std::make_pair(timestep, contacts_graph));
        }

    }else{
#if 1
        //graphs = sem->getSpatialGraphsFromContactRelation();
        graphs = sem->getSpatialGraphsFromContactRelationForInflation(params.padding);
        nopadding_graphs = sem->getSpatialGraphsFromContactRelationForInflation(params.padding_min);
#else
        for(float timestep : timestepList){
            semrel::SpatialGraph graph;
            graph = sem->getSpatialGraphsFromContactRelation(timestep);
            const semrel::SpatialRelations filter({ semrel::SpatialRelations::Type::contact,
                                                    semrel::SpatialRelations::Type::dynamic_stable});
            semrel::SpatialGraph contacts_graph = graph.filtered(filter);
            graphs.insert(std::make_pair(timestep, contacts_graph));
       }
#endif
    }

        // Keep only edges with certain relations


    //all nodes need to be present at the beginning
    for(semrel::SpatialGraph::Vertex m: graphs.begin()->second.vertices()){
        nodeTypeList.push_back(std::make_shared<MMM::BimNodeType>(sem->getMotionName(m.attrib().objectID)));
    }
}



void BimScene::assignGroupIdentities(const std::vector<std::string>& backgroundelements)
{
    float maxTimestep = motions->getFirstMotion()->getMaxTimestep();
    for(const MMM::MotionPtr& motion : *motions){
        if(motion->getMaxTimestep() > maxTimestep){
            maxTimestep = motion->getMaxTimestep();
        }
    }
    for(const std::string& name: backgroundelements){
        for(float timestep : timestepList){
            nodeTypeList.at(sem->getShapeID(name))->groupidentities[timestep] = MMM::BimNodeType::Group::background;
        }
    }
    for(float timestep : timestepList){
        assignGroupIdentitiesWithoutPadding(timestep);
    }
    for(float timestep : timestepList){
        assignGroupIdentities(timestep);
    }

}

void BimScene::assignGroupIdentities(float timestep)
{
    for(const MMM::BimNodeTypePtr& node: nodeTypeList){
        if(node->groupidentities[timestep] != MMM::BimNodeType::Group::background){
            node->groupidentities[timestep] = MMM::BimNodeType::Group::undefined;
        }
    }
    getNodebyName("left_hand")->groupidentities[timestep] = MMM::BimNodeType::Group::left_hand;
    getNodebyName("right_hand")->groupidentities[timestep] = MMM::BimNodeType::Group::right_hand;


    // check if hand groups of previous state are still true
    float previous;
    if(timestep != timestepList.at(0)){


        for(float t : timestepList){
            if(t == timestep){
                break;
            }
            previous = t;
        }
        std::vector<MMM::BimNodeTypePtr> rightListOld = returnCurrentMembersOfGroup(nodeTypeList, MMM::BimNodeType::Group::right_hand, previous);
        std::vector<MMM::BimNodeTypePtr> leftListOld = returnCurrentMembersOfGroup(nodeTypeList, MMM::BimNodeType::Group::left_hand, previous);


        auto& graph = graphs.at(timestep);
        if (graph.numVertices() == 0)
        {
            std::cout << "Graph has no vertices for timestep: " << timestep;
            throw std::runtime_error("");
        }

        // check if hand groups of previous state are still true
        ShapeID shapeID(sem->getShapeID("right_hand"));
        if (!graph.hasVertex(shapeID))
        {
            std::cout << "Graph at timestap " << timestep << " does not have vertex "
                      << shapeID << " with name " << "right_hand";
            throw std::runtime_error("");
        }

        auto member_vertex = graph.vertex(shapeID);
        std::vector<semrel::SpatialGraph::Vertex> vertexNeighborListRight = findNeighborsWithRelation(sem, member_vertex);
        MMM_INFO << "vertexNeighborListRight.size() = " << vertexNeighborListRight.size();

        for(const MMM::BimNodeTypePtr& element: rightListOld){
            if(element->name != "right_hand"){
                for(semrel::SpatialGraph::Vertex neighborVertex : vertexNeighborListRight){
                    if(nodeTypeList.at(neighborVertex.attrib().objectID) == element){
                        getNodebyName(element->name)->groupidentities[timestep] = MMM::BimNodeType::Group::right_hand;
                    }
                }
            }
        }

        // check if hand groups of previous state are still true
        ShapeID shapeID_left(sem->getShapeID("left_hand"));
        if (!graph.hasVertex(shapeID_left))
        {
            std::cout << "Graph at timestap " << timestep << " does not have vertex "
                      << shapeID_left << " with name " << "right_hand";
            throw std::runtime_error("");
        }

        auto member_vertex_left = graph.vertex(shapeID);
        std::vector<semrel::SpatialGraph::Vertex> vertexNeighborListLeft = findNeighborsWithRelation(sem, member_vertex_left);

        for(const MMM::BimNodeTypePtr& element: leftListOld){
            if(element->name != "left_hand"){
                for(semrel::SpatialGraph::Vertex neighborVertex : vertexNeighborListRight){
                    if(nodeTypeList.at(neighborVertex.attrib().objectID) == element){
                        getNodebyName(element->name)->groupidentities[timestep] = MMM::BimNodeType::Group::left_hand;
                    }
                }
            }
        }


    }


    auto& handGroupInteractionList = handGroupInteractionLists[timestep];
    handGroupInteractionList.clear();
    bool addedNewVertex = true;
    while(addedNewVertex){
        addedNewVertex = false;
        std::vector<MMM::BimNodeTypePtr> rightList = returnCurrentMembersOfGroup(nodeTypeList, MMM::BimNodeType::Group::right_hand, timestep);
        std::vector<MMM::BimNodeTypePtr> leftList = returnCurrentMembersOfGroup(nodeTypeList, MMM::BimNodeType::Group::left_hand, timestep);
        for(MMM::BimNodeTypePtr const& member: leftList)
        {
            auto& graph = graphs.at(timestep);
            if (graph.numVertices() == 0)
            {
                std::cout << "Graph has no vertices for timestep: " << timestep;
                throw std::runtime_error("");
            }

            ShapeID shapeID(sem->getShapeID(member->name));
            if (!graph.hasVertex(shapeID))
            {
                std::cout << "Graph at timestap " << timestep << " does not have vertex "
                          << shapeID << " with name " << member->name;
                throw std::runtime_error("");
            }

            auto member_vertex = graph.vertex(shapeID);
            std::vector<semrel::SpatialGraph::Vertex> vertexNeighborListRight = findNeighborsWithRelation(sem, member_vertex);
            MMM_INFO << "vertexNeighborListRight.size() = " << vertexNeighborListRight.size();
            for(auto vertex: vertexNeighborListRight){
                BimNodeType::Group& group = nodeTypeList.at(vertex.attrib().objectID)->groupidentities[timestep];
                if (group == MMM::BimNodeType::Group::undefined){
                    group = MMM::BimNodeType::Group::left_hand;
                    addedNewVertex = true;
                }else if(group == MMM::BimNodeType::Group::right_hand){
                    if(std::find(handGroupInteractionList.begin(), handGroupInteractionList.end(), nodeTypeList.at(vertex.attrib().objectID)) == handGroupInteractionList.end()){
                        handGroupInteractionList.push_back(nodeTypeList.at(vertex.attrib().objectID));
                        // evaluate Interaction contact
                    }
                }
            }
        }
        for(const MMM::BimNodeTypePtr& member: rightList){
            ShapeID shapeID(sem->getShapeID(member->name));
            auto member_vertex = graphs[timestep].vertex(shapeID);
            std::vector<semrel::SpatialGraph::Vertex> vertexNeighborListLeft = findNeighborsWithRelation(sem, member_vertex);
            MMM_INFO << "vertexNeighborListLeft.size() = " << vertexNeighborListLeft.size();
            for(auto vertex: vertexNeighborListLeft){
                BimNodeType::Group& group = nodeTypeList.at(vertex.attrib().objectID)->groupidentities[timestep];
                if (group == MMM::BimNodeType::Group::undefined){
                    group = MMM::BimNodeType::Group::right_hand;
                    addedNewVertex = true;
                }else if(group == MMM::BimNodeType::Group::left_hand){
                    if(std::find(handGroupInteractionList.begin(), handGroupInteractionList.end(), nodeTypeList.at(vertex.attrib().objectID)) == handGroupInteractionList.end()){
                        handGroupInteractionList.push_back(nodeTypeList.at(vertex.attrib().objectID));
                        // evaluate Interaction contact
                    }
                }
            }
        }


    }
    std::cout << "C" << std::endl;
    for(const MMM::BimNodeTypePtr& m: nodeTypeList){
        if (m->groupidentities[timestep] == MMM::BimNodeType::Group::undefined){
            m->groupidentities[timestep] = MMM::BimNodeType::Group::scene;
        }
    }
}

void BimScene::printCurrentGroupIdentities(float t)
{
    // show current group identities
    t = getNearestTimestep(t);
    for(const MMM::BimNodeTypePtr& m: nodeTypeList){
        std::cout << m->name << " has group identity: " << m->getGroupidentityAsString(t) << std::endl;//<< std::string(m->groupidentity);
    }


}

void BimScene::printHandGroupInteractions(float t)
{
    t = getNearestTimestep(t);
    MMM_INFO << "Element for hand group interaction" << std::endl;
    for(const MMM::BimNodeTypePtr& m: handGroupInteractionLists[t]){
        std::cout << m->name << " has group identity: " << m->getGroupidentityAsString(t) << std::endl;//<< std::string(m->groupidentity);
    }
}

std::vector<BimNodeTypePtr> BimScene::returnCurrentMembersOfGroup(std::vector<BimNodeTypePtr> const& fullgrouplist, BimNodeType::Group const group, float timestep)
{
    std::vector<MMM::BimNodeTypePtr> outputList;
    for(const MMM::BimNodeTypePtr& node: fullgrouplist){
        if(node->groupidentities[getNearestTimestep(timestep)] == group){
            outputList.push_back(node);
        }
    }
    return outputList;
}

void BimScene::extractMotionInformation(MMM::MotionRecording& motions, const std::string& motionname)
{
    for(auto const& motion : motions){
        MMM::BimNodeTypePtr currentNode;
        for(float t : timestepList){
            VirtualRobot::RobotPtr robot = motion->getModel();
            if (motion->hasSensor(ModelPoseSensor::TYPE) && motion->hasSensor(KinematicSensor::TYPE)) {
                // look for node to human
                motion->initializeModel(robot, t); // updates robot
                // todo: bad procedure should be capsuled
                currentNode = getNodebyName("left_hand");
                currentNode->positions.insert(std::make_pair(t, robot->getRobotNode("Hand L TCP")->getGlobalPosition()));
                currentNode->orientations.insert(std::make_pair(t, robot->getRobotNode("Hand L TCP")->getGlobalOrientation()));
                currentNode = getNodebyName("right_hand");
                currentNode->positions.insert(std::make_pair(t, robot->getRobotNode("Hand R TCP")->getGlobalPosition()));
                currentNode->orientations.insert(std::make_pair(t, robot->getRobotNode("Hand R TCP")->getGlobalOrientation()));
            }else{
                currentNode = getNodebyName(motion->getName());
                currentNode->positions.insert(std::make_pair(t, motion->getRootPose(t).block<3,1>(0,3)));
                currentNode->orientations.insert(std::make_pair(t, motion->getRootPose(t).block<3,3>(0,0)));
            }
        }
        for(const auto& node: nodeTypeList){
            node->calcVelocityData();
            if(this->params.motionDataExport){
                node->exportMotionDataCSV(motionname, params);
            }
        }
    }
}


std::vector<MMM::BimNodeTypePtr> BimScene::findNeighborsWithContact(std::string node_name, float t)
{
    float nearestT = getNearestTimestep(t);
    auto& graph = graphs.at(nearestT);
    ShapeID shapeID(sem->getShapeID(std::move(node_name)));
    if (!graph.hasVertex(shapeID))
    {
        throw std::runtime_error("Graph does not have shape with ID " + std::to_string(shapeID));
    }
    std::vector<semrel::SpatialGraph::Vertex> neighborNodes = findNeighborsWithRelation(sem, graph.vertex(shapeID));

    std::vector<MMM::BimNodeTypePtr> result;
    result.reserve(neighborNodes.size()); for(semrel::SpatialGraph::Vertex vertex: neighborNodes){
        // check for contact
        result.push_back(nodeTypeList.at(vertex.attrib().objectID));
    }
    return result;
}

BimNodeTypePtr BimScene::getNodebyName(const std::string& name)
{
    for (BimNodeTypePtr member: nodeTypeList){
        if (member->name == name){
            return member;
        }

    }
    throw std::runtime_error("No with name " + name + " was found.");
}


std::vector<BimNodeTypePtr> BimScene::returnCurrentMembersOfGroup(BimNodeType::Group const group, float timestep)
{
    return returnCurrentMembersOfGroup(this->nodeTypeList, group, timestep);
}

std::vector<SpatialGraph::Vertex> BimScene::findNeighborsWithRelation(const SemObjRelationsPtr &sem, SpatialGraph::Vertex vertex)
{
    MMM_INFO << "Finds neighbors with certain relation" << std::endl;
    auto outEdges = vertex.outEdges();
    auto& attrib = vertex.attrib();
    std::string name = sem->getMotionName(attrib.objectID);
    std::vector<semrel::SpatialGraph::Vertex> vertexNeighborList;
    for (semrel::SpatialGraph::Edge edge : outEdges)
    {
        //MMM_INFO << "Checking: " << sem->getMotionName(int(edge.target().attrib().objectID)) << std::endl;
        if (edge.attrib().relations.get(semrel::SpatialRelations::Type::contact))
        {
            semrel::SpatialGraph::Vertex target = edge.target();
            vertexNeighborList.push_back(target);
            MMM_INFO << "Has contact with: " << sem->getMotionName(int(target.attrib().objectID)) << std::endl; // not completely sure if this works
        }
    }
    if(vertexNeighborList.empty()){
        MMM_ERROR << "No neighbors with this relation" << std::endl;
    }
    return vertexNeighborList;
}


void BimScene::assignGroupIdentitiesWithoutPadding(float timestep)
{
    for(const MMM::BimNodeTypePtr& node: nodeTypeList){
        if(node->groupidentities[timestep] != MMM::BimNodeType::Group::background){
            node->groupidentities[timestep] = MMM::BimNodeType::Group::undefined;
        }
    }
    getNodebyName("left_hand")->groupidentities[timestep] = MMM::BimNodeType::Group::left_hand;
    getNodebyName("right_hand")->groupidentities[timestep] = MMM::BimNodeType::Group::right_hand;


    // check if hand groups of previous state are still true
    float previous;
    if(timestep != timestepList.at(0)){


        for(float t : timestepList){
            if(t == timestep){
                break;
            }
            previous = t;
        }
        std::vector<MMM::BimNodeTypePtr> rightListOld = returnCurrentMembersOfGroup(nodeTypeList, MMM::BimNodeType::Group::right_hand, previous);
        std::vector<MMM::BimNodeTypePtr> leftListOld = returnCurrentMembersOfGroup(nodeTypeList, MMM::BimNodeType::Group::left_hand, previous);


        auto& graph = nopadding_graphs.at(timestep);
        if (graph.numVertices() == 0)
        {
            std::cout << "Graph has no vertices for timestep: " << timestep;
            throw std::runtime_error("");
        }

        // check if hand groups of previous state are still true
        ShapeID shapeID(sem->getShapeID("right_hand"));
        if (!graph.hasVertex(shapeID))
        {
            std::cout << "Graph at timestap " << timestep << " does not have vertex "
                      << shapeID << " with name " << "right_hand";
            throw std::runtime_error("");
        }

        auto member_vertex = graph.vertex(shapeID);
        std::vector<semrel::SpatialGraph::Vertex> vertexNeighborListRight = findNeighborsWithRelation(sem, member_vertex);
        MMM_INFO << "vertexNeighborListRight.size() = " << vertexNeighborListRight.size();

        for(const MMM::BimNodeTypePtr& element: rightListOld){
            if(element->name != "right_hand"){
                for(semrel::SpatialGraph::Vertex neighborVertex : vertexNeighborListRight){
                    if(nodeTypeList.at(neighborVertex.attrib().objectID) == element){
                        getNodebyName(element->name)->groupidentities[timestep] = MMM::BimNodeType::Group::right_hand;
                    }
                }
            }
        }

        // check if hand groups of previous state are still true
        ShapeID shapeID_left(sem->getShapeID("left_hand"));
        if (!graph.hasVertex(shapeID_left))
        {
            std::cout << "Graph at timestap " << timestep << " does not have vertex "
                      << shapeID_left << " with name " << "right_hand";
            throw std::runtime_error("");
        }

        auto member_vertex_left = graph.vertex(shapeID);
        std::vector<semrel::SpatialGraph::Vertex> vertexNeighborListLeft = findNeighborsWithRelation(sem, member_vertex_left);

        for(const MMM::BimNodeTypePtr& element: leftListOld){
            if(element->name != "left_hand"){
                for(semrel::SpatialGraph::Vertex neighborVertex : vertexNeighborListRight){
                    if(nodeTypeList.at(neighborVertex.attrib().objectID) == element){
                        getNodebyName(element->name)->groupidentities[timestep] = MMM::BimNodeType::Group::left_hand;
                    }
                }
            }
        }


    }






    std::cout << "Find neighbor vertices" << std::endl;

    auto& handGroupInteractionList = nopadding_handGroupInteractionLists[timestep];
    handGroupInteractionList.clear();
    bool addedNewVertex = true;
    while(addedNewVertex){
        addedNewVertex = false;
        std::vector<MMM::BimNodeTypePtr> rightList = returnCurrentMembersOfGroup(nodeTypeList, MMM::BimNodeType::Group::right_hand, timestep);
        std::vector<MMM::BimNodeTypePtr> leftList = returnCurrentMembersOfGroup(nodeTypeList, MMM::BimNodeType::Group::left_hand, timestep);
        for(MMM::BimNodeTypePtr const& member: leftList)
        {
            auto& graph = nopadding_graphs.at(timestep);
            if (graph.numVertices() == 0)
            {
                std::cout << "Graph has no vertices for timestep: " << timestep;
                throw std::runtime_error("");
            }

            ShapeID shapeID(sem->getShapeID(member->name));
            if (!graph.hasVertex(shapeID))
            {
                std::cout << "Graph at timestap " << timestep << " does not have vertex "
                          << shapeID << " with name " << member->name;
                throw std::runtime_error("");
            }

            auto member_vertex = graph.vertex(shapeID);
            std::vector<semrel::SpatialGraph::Vertex> vertexNeighborListRight = findNeighborsWithRelation(sem, member_vertex);
            MMM_INFO << "vertexNeighborListRight.size() = " << vertexNeighborListRight.size();
            for(auto vertex: vertexNeighborListRight){
                BimNodeType::Group& group = nodeTypeList.at(vertex.attrib().objectID)->groupidentities[timestep];
                if (group == MMM::BimNodeType::Group::undefined){
                    group = MMM::BimNodeType::Group::left_hand;
                    addedNewVertex = true;
                }else if(group == MMM::BimNodeType::Group::right_hand){
                    if(std::find(handGroupInteractionList.begin(), handGroupInteractionList.end(), nodeTypeList.at(vertex.attrib().objectID)) == handGroupInteractionList.end()){
                        handGroupInteractionList.push_back(nodeTypeList.at(vertex.attrib().objectID));
                        // evaluate Interaction contact
                    }
                }
            }
        }
        for(const MMM::BimNodeTypePtr& member: rightList){
            ShapeID shapeID(sem->getShapeID(member->name));
            auto member_vertex = nopadding_graphs[timestep].vertex(shapeID);
            std::vector<semrel::SpatialGraph::Vertex> vertexNeighborListLeft = findNeighborsWithRelation(sem, member_vertex);
            MMM_INFO << "vertexNeighborListLeft.size() = " << vertexNeighborListLeft.size();
            for(auto vertex: vertexNeighborListLeft){
                BimNodeType::Group& group = nodeTypeList.at(vertex.attrib().objectID)->groupidentities[timestep];
                if (group == MMM::BimNodeType::Group::undefined){
                    group = MMM::BimNodeType::Group::right_hand;
                    addedNewVertex = true;
                }else if(group == MMM::BimNodeType::Group::left_hand){
                    if(std::find(handGroupInteractionList.begin(), handGroupInteractionList.end(), nodeTypeList.at(vertex.attrib().objectID)) == handGroupInteractionList.end()){
                        handGroupInteractionList.push_back(nodeTypeList.at(vertex.attrib().objectID));
                        // evaluate Interaction contact
                    }
                }
            }
        }


    }
    std::cout << "C" << std::endl;
    for(const MMM::BimNodeTypePtr& m: nodeTypeList){
        if (m->groupidentities[timestep] == MMM::BimNodeType::Group::undefined){
            m->groupidentities[timestep] = MMM::BimNodeType::Group::scene;
        }
    }
}






