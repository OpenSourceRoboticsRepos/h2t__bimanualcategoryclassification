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

MMM::BimScene ExternalDataset::createScene()
{
    std::string path = "test"; // TODO!!!
    importData(path);
    evaluateContacts(path);
    // filter node TypeMap and remove small elements.
    // remove objects that occur in less than 20 % of frames
    std::cout << "No of elements before:  " << nodeTypeMap.size() << std::endl;
    unsigned int cutoff_occurance = std::round(0.2*fileCount);
    /*for(const auto& node: nodeTypeMap){
        if(node.second->positions.size() < cutoff_occurance){
            nodeTypeMap.erase(node.first);
            for(auto& list: handGroupInteractionLists){
               remove also in hand group interaction list
            }
        }
    }*/
    std::cout << "No of elements after:  " << nodeTypeMap.size() << std::endl;

    MMM::BimScene scene(nodeTypeMap, handGroupInteractionLists, params);
    //MMM::BimScene scene(nodeTypeMap, handGroupInteractionLists, params);
    return scene;


}

void ExternalDataset::importData(std::string path)
{
    int subject_number = 1;
    int take_number = 0;
    // 3D Object including hands // todo: use params
    std::string path3DObjectPoses = "/home/krebs/data/bimacs_derived_data_3d_objects/bimacs_derived_data";
    std::string pathSpatialRelations = "/home/krebs/data/bimacs_derived_data_spatial_relations/bimacs_derived_data";

    std::string pathCurrent = path3DObjectPoses + "/subject_" + std::to_string(subject_number);

    std::string task = "/task_1_k_cooking";
    std::string take = "/take_" + std::to_string(take_number);

    path = pathCurrent + task + take + "/3d_objects";

    bool first = true;
    int frame = 0;

    // count number of files
    auto dirIter = std::filesystem::directory_iterator(path);
    fileCount = 0;

    for (auto& entry : dirIter)
    {
        if (entry.is_regular_file())
        {
            ++fileCount;
        }
    }


    for(int i = 0; i < fileCount; i ++, frame++){ // TODO: iterate over all frames
        // read json
        std::string filepath = path + "/frame_" + std::to_string(i) + ".json";
        std::cout << "FILEPATH:  " << filepath << std::endl;
        nlohmann::json j = nlohmann::read_json(filepath);
        //Objects3D obj;
        std::vector<Objects3D> objectsInFrame;
        j.get_to(objectsInFrame);
        // create node type list
        if(first){

            for(Objects3D obj: objectsInFrame){
                //nodeTypeList.push_back(std::make_unique<MMM::BimNode>(obj.className));
                if(obj.className == "LeftHand"){
                    obj.className = "left_hand";
                }
                if(obj.className == "RightHand"){
                    obj.className = "right_hand";
                }
                nodeTypeMap[obj.className] = std::make_unique<MMM::BimNode>(obj.className);
            }
            first = false;
        }

        // extract motion information (positions)
        for(Objects3D obj: objectsInFrame){
            if(obj.className == "LeftHand"){
                obj.className = "left_hand";
            }
            if(obj.className == "RightHand"){
                obj.className = "right_hand";
            }
            Eigen::Vector3f position1(obj.boundingBox.x1, obj.boundingBox.y1, obj.boundingBox.z1);
            Eigen::Vector3f position0(obj.boundingBox.x0, obj.boundingBox.y0, obj.boundingBox.z0);
            Eigen::Vector3f position = position0 + 0.5*(position1-position0);
            std::cout << "OBJECT:  "<< obj.className << "POSITION:  " << position << std::endl;
            if(nodeTypeMap.count(obj.className) == 0){

                nodeTypeMap[obj.className] = std::make_unique<MMM::BimNode>(obj.className);
            }
            nodeTypeMap[obj.className]->positions.insert(std::make_pair(frame, position));
        }
    }


    // extract motion information (velocities)
    std::cout << "CALCULATE VELCOITIES:  " << std::endl;
    for(const auto& node: nodeTypeMap){
        node.second->calcVelocityData();
    }

}

void ExternalDataset::evaluateContacts(std::string path)
{

    int subject_number = 1;
    int take_number = 0;
    // 3D Object including hands // todo: use params
    std::string path3DObjectPoses = "/home/krebs/data/bimacs_derived_data_3d_objects/bimacs_derived_data";
    std::string pathSpatialRelations = "/home/krebs/data/bimacs_derived_data_spatial_relations/bimacs_derived_data";

    //std::string pathCurrent = path3DObjectPoses + "/subject_" + std::to_string(subject_number);

    std::string task = "/task_1_k_cooking";
    std::string take = "/take_" + std::to_string(take_number);

    std::string path3dobjects = path3DObjectPoses + "/subject_" + std::to_string(subject_number) + task + take + "/3d_objects";
    std::string pathRelations = pathSpatialRelations + "/subject_" + std::to_string(subject_number) + task + take + "/spatial_relations";

    // count number of files
    auto dirIter = std::filesystem::directory_iterator(path3dobjects);
    int fileCount = 0;

    for (auto& entry : dirIter)
    {
        if (entry.is_regular_file())
        {
            ++fileCount;
        }
    }


    int frame = 0;
    for(int i = 0; i < fileCount; i ++, frame++){ // TODO: iterate over all frames
        // read json
        std::string pathSpatialRelations = pathRelations + "/frame_" + std::to_string(i) + ".json";
        std::cout << "FILEPATH:  " << pathSpatialRelations << std::endl;
        nlohmann::json j = nlohmann::read_json(pathSpatialRelations);
        std::vector<SpatialRelation> rels;
        j.get_to(rels);

        std::string path3DObjectPoses = path3dobjects + "/frame_" + std::to_string(i) + ".json";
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

        // filter all relevant spatial relation
        std::vector<SpatialRelation> rels_filtered;
        for(SpatialRelation rel: rels){
            if(rel.relationName == "contact" || rel.relationName == "fixed moving together" || rel.relationName == "halting together" || rel.relationName == "moving together" || rel.relationName == "surround" || rel.relationName == "inside"){
                rels_filtered.push_back((rel));
            }
            /*if(rel.relationName == "contact"){
                rels_filtered.push_back((rel));
            }*/
        }
        // todo: now neccessary to check both directions
        if(frame == 116){
            std::cout << "here" << std::endl;
        }

        // put hands in respective groups
        //nodeTypeMap["left_hand"]->groupIdentities[frame] = MMM::BimNode::Group::left_hand;
        //nodeTypeMap["right_hand"]->groupIdentities[frame] = MMM::BimNode::Group::right_hand;

        // directly assign group identities here
        bool changed = true;
        while(changed){
            changed = false;
            handGroupInteractionLists[frame];
            for(SpatialRelation rel: rels_filtered){
                // fixed moving together, halting together, moving together, surround, inside
                //if(rel.relationName == "contact"){ // Question: is contact relation given once or twice?? In both directions? Currently assumed that both are given, therefore we only check one direction
                std::string nodeName = objects.at(rel.objectIndex).className;
                nodeName = checkName(nodeName);
                if(nodeTypeMap[nodeName]->groupIdentities[frame] == MMM::BimNode::Group::left_hand){
                    // todo check contact object for right/left problem
                    std::string contactObject = objects.at(rel.subjectIndex).className;
                    contactObject = checkName(contactObject);
                    if(nodeTypeMap[contactObject]->groupIdentities[frame] == MMM::BimNode::Group::undefined){
                        nodeTypeMap[contactObject]->groupIdentities[frame] = MMM::BimNode::Group::left_hand;
                        changed = true;
                    }else if(nodeTypeMap[contactObject]->groupIdentities[frame] == MMM::BimNode::Group::right_hand) {
                        // add to hand group interaction list
                        handGroupInteractionLists[frame].push_back(&*nodeTypeMap[contactObject]); // WHAT????
                    }
                }
                if(nodeTypeMap[nodeName]->groupIdentities[frame] == MMM::BimNode::Group::right_hand){
                    // todo check contact object for right/left problem
                    std::string contactObject = objects.at(rel.subjectIndex).className;
                    contactObject = checkName(contactObject);
                    if(nodeTypeMap[contactObject]->groupIdentities[frame] == MMM::BimNode::Group::undefined){
                        nodeTypeMap[contactObject]->groupIdentities[frame] = MMM::BimNode::Group::right_hand;
                        changed = true;
                    }else if(nodeTypeMap[contactObject]->groupIdentities[frame] == MMM::BimNode::Group::left_hand) {
                        // add to hand group interaction list
                        handGroupInteractionLists[frame].push_back(&*nodeTypeMap[contactObject]); // WHAT????
                    }
                }
            }
        }
        for(auto &node: nodeTypeMap){
            if(node.second->groupIdentities[frame] == MMM::BimNode::Group::undefined){
                node.second->groupIdentities[frame] = MMM::BimNode::Group::scene;
            }
        }


    }
}

std::string ExternalDataset::checkName(std::string name)
{
    if(name == "RightHand"){
        name = "right_hand";
    }else if(name == "LeftHand"){
        name = "left_hand";
    }
    return name;
}
}
