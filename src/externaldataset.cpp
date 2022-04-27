#include "externaldataset.h"

#include <Eigen/Geometry>
//#include <ArmarXGui/libraries/StructuralJson/JPathNavigator.h>
//#include <ArmarXGui/libraries/StructuralJson/StructuralJsonParser.h>
//#include <RobotAPI/libraries/SimpleJsonLogger/SimpleJsonLoggerEntry.h>

#include <SimoxUtility/json/io.h>
#include <SimoxUtility/json/json.hpp>



// STD/STL
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <thread>

// Boost
//#include <boost/algorithm/string.hpp>
//#include <boost/algorithm/string/split.hpp>

// JSON
//#include <nlohmann/json.hpp>

// ArmarX
//#include <ArmarXCore/core/exceptions/local/ExpressionException.h>

// VisionX
//#include <VisionX/interface/components/OpenPoseEstimationInterface.h>
//#include <VisionX/tools/ImageUtil.h>


namespace OTHERDATASET
{

ExternalDataset::ExternalDataset()
{

}

void ExternalDataset::createScene()
{

    // for all each frame in folder, or do this is import Data?

    // fill nodeTypeList

    // vgl. bimScene->extractMotionInformation

    // fill handGroupInteractionList


}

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
                nodeTypeList.push_back(std::make_unique<MMM::BimNode>(obj.className));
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

    bool first = true;
    int frame = 0;
    for(int i = 0; i < 10; i ++, frame++){ // TODO: iterate over all frames
        // read json
        nlohmann::json j = nlohmann::read_json(pathSpatialRelations);
        std::vector<SpatialRelation> rels;
        j.get_to(rels);

        nlohmann::json j2 = nlohmann::read_json(path3DObjectPoses);
        std::vector<Objects3D> objects;
        j2.get_to(objects);

        for(SpatialRelation rel: rels){
            if(rel.relationName == "contact"){
                // add to contact graph
                //objects.at(rel.objectIndex)
                //objects.at(rel.subjectIndex)
            }
        }


    }
}
}
