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
    nlohmann::json j = nlohmann::read_json(path);
    Objects3D obj;
    bool first = true;
    for(int i = 0; i < 10; i ++){ // TODO: iterate over all frames
        // create node type list
        if(first){
            std::vector<Objects3D> objectsInFrame;
            for(Objects3D obj: objectsInFrame){
                nodeTypeList.push_back(std::make_unique<MMM::BimNode>(obj.className));
                nodeTypeMap[obj.className] = std::make_unique<MMM::BimNode>(obj.className);
            }
            first = false;
        }
        // extract motion information

    }





    //j.get_to(obj);

    {
        std::scoped_lock lock(jsonMutex);
        /*j.get_to(savedStatesOther);
        for (auto state : savedStatesOther["Left"])
        {
            availablePosesLeft.append(state.first);
            availablePosesLeft.append(", ");
        }
        for (auto state : savedStatesOther["Right"])
        {
            availablePosesRight.append(state.first);
            availablePosesRight.append(", ");
        }*/

    }

}
