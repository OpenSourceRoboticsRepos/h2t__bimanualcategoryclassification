#include "externaldataset.h"

#include <Eigen/Geometry>

#include <SimoxUtility/json/io.h>
#include <SimoxUtility/json/json.hpp>

// STD/STL
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <thread>


namespace OTHERDATASET
{

ExternalDataset::ExternalDataset(MMM::BimParameters params)
{
    this->params = params;
}

ExternalDataset::ExternalDataset()
{

}

/*MMM::BimScene ExternalDataset::createScene()
{
    std::string path = "test"; // TODO!!!
    importData(path);
    evaluateContacts(path);
    MMM::BimScene scene(nodeTypeMap, handGroupInteractionLists, params);
    return scene;


}*/

void ExternalDataset::importData(std::string path)
{
    int subject_number = 1;
    int take_number = 0;
    // 3D Object including hands
    std::string path3DObjectPoses = "/home/krebs/data/bimacs_derived_data_3d_objects/bimacs_derived_data";
    std::string pathSpatialRelations = "/home/krebs/data/bimacs_derived_data_spatial_relations/bimacs_derived_data";

    std::string pathCurrent = path3DObjectPoses + "subject_" + std::to_string(subject_number);

    std::string task = "task_1_k_cooking";
    std::string take = "take_" + std::to_string(take_number);

    bool first = true;
    int frame = 0;
    for(int i = 0; i < 10; i ++, frame++){ // TODO: iterate over all frames
        // read json
        nlohmann::json j = nlohmann::read_json(path);
        //Objects3D obj;
        std::vector<Objects3D> objectsInFrame;
        j.get_to(objectsInFrame);
        // create node type list
        if(first){

            for(Objects3D obj: objectsInFrame){
                //nodeTypeList.push_back(std::make_unique<MMM::BimNode>(obj.className));
                nodeTypeMap[obj.className] = std::make_unique<MMM::BimNode>(obj.className);
            }
            first = false;
        }
        // extract motion information (positions)
        for(Objects3D obj: objectsInFrame){
            Eigen::Vector3f position1(obj.boundingBox.x1, obj.boundingBox.y1, obj.boundingBox.z1);
            Eigen::Vector3f position0(obj.boundingBox.x0, obj.boundingBox.y0, obj.boundingBox.z0);
            Eigen::Vector3f position = position0 + 0.5*(position1-position0);
            nodeTypeMap[obj.className]->positions.insert(std::make_pair(frame, position));
        }
    }

    // extract motion information (velocities)
    for(const auto& node: nodeTypeMap){
        node.second->calcVelocityData();
        /*if(this->params.motionDataExport){
            node->exportMotionDataCSV(motionname, params);
        }*/
    }

}

void ExternalDataset::evaluateContacts(std::string path)
{
    int subject_number = 1;
    int take_number = 0;
    // 3D Object including hands
    std::string path3DObjectPoses = "/home/krebs/data/bimacs_derived_data_3d_objects/bimacs_derived_data";
    std::string pathSpatialRelations = "/home/krebs/data/bimacs_derived_data_spatial_relations/bimacs_derived_data";

    std::string pathCurrent = path3DObjectPoses + "subject_" + std::to_string(subject_number);

    std::string task = "task_1_k_cooking";
    std::string take = "take_" + std::to_string(take_number);

    int frame = 0;
    for(int i = 0; i < 10; i ++, frame++){ // TODO: iterate over all frames
        // read json
        nlohmann::json j = nlohmann::read_json(pathSpatialRelations);
        std::vector<SpatialRelation> rels;
        j.get_to(rels);

        nlohmann::json j2 = nlohmann::read_json(path3DObjectPoses);
        std::vector<Objects3D> objects;
        j2.get_to(objects);

        //for(const std::unique_ptr<MMM::BimNode> &node: nodeTypeList){// todo should iterate over nodetypemap
        for(auto &node: nodeTypeMap){
            if(node.second->groupIdentities[frame] != MMM::BimNode::Group::background){
                if(node.second->name == "right_hand"){
                    node.second->groupIdentities[frame] = MMM::BimNode::Group::right_hand;
                }else if(node.second->name == "left_hand"){
                    node.second->groupIdentities[frame] = MMM::BimNode::Group::left_hand;
                }else{
                    node.second->groupIdentities[frame] = MMM::BimNode::Group::undefined;
                }
            }
        }

        // directly assign group identities here
        bool changed = true;
        while(changed){
            changed = false;
            for(SpatialRelation rel: rels){
                if(rel.relationName == "contact"){ // Question: is contact relation given once or twice?? In both directions? Currently assumed that both are given, therefore we only check one direction
                    if(objects.at(rel.objectIndex).className == "left_hand"){
                        std::string contactObject = objects.at(rel.subjectIndex).className;
                        if(nodeTypeMap[contactObject]->groupIdentities[frame] == MMM::BimNode::Group::undefined){
                            nodeTypeMap[contactObject]->groupIdentities[frame] = MMM::BimNode::Group::left_hand;
                            changed = true;
                        }else if(nodeTypeMap[contactObject]->groupIdentities[frame] == MMM::BimNode::Group::right_hand) {
                            // add to hand group interaction list
                            handGroupInteractionLists[frame].push_back(&*nodeTypeMap[contactObject]); // WHAT????
                            // add to hand group interaction list
                            // changed? I do not think so..
                        }
                    }
                    if(objects.at(rel.objectIndex).className == "right_hand"){
                        std::string contactObject = objects.at(rel.subjectIndex).className;
                        if(nodeTypeMap[contactObject]->groupIdentities[frame] == MMM::BimNode::Group::undefined){
                            nodeTypeMap[contactObject]->groupIdentities[frame] = MMM::BimNode::Group::right_hand;
                            changed = true;
                        }else if(nodeTypeMap[contactObject]->groupIdentities[frame] == MMM::BimNode::Group::left_hand) {
                            // add to hand group interaction list
                            handGroupInteractionLists[frame].push_back(&*nodeTypeMap[contactObject]); // WHAT????
                            // changed? I do not think so..
                        }
                    }
                }
            }
        }


    }
}
}
