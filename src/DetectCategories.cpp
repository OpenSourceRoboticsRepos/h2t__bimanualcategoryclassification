#include "BimParameter.h"
#include "DetectCategoriesConfiguration.h"
#include "BimNodeType.h"
#include "BimScene.h"
#include "BimClassifier.h"
#include "BimEvaluation.h"
#include "SlidingClassifier.h"
#include "HandleMotionsWithoutModel.h"
#include "../MMMSemanticObjectRelations/../common/ApplicationBaseConfiguration.h"
#include <MMM/Motion/MotionReaderXML.h>
#include <MMM/Motion/Plugin/ModelPosePlugin/ModelPoseSensor.h>
#include <MMM/Motion/Plugin/KinematicPlugin/KinematicSensor.h>

#include <VirtualRobot/Robot.h>
#include <VirtualRobot/RobotNodeSet.h>

#include <memory>
#include <string>
#include <vector>
#include <tuple>



using namespace MMM;


void checkBimanualCategoryDetectionParameters(BimParameters params){
    // check if set

    // check if path is valid
    if(!std::filesystem::exists(params.segmentationResultsPath)){
        throw std::runtime_error("No valid path for segmentation_results_path set");
    }
    if(!std::filesystem::exists(params.motionDataPath)){
        throw std::runtime_error("No valid path for motion_data_path set");
    }
}

int main(int argc, char *argv[]) {
    std::cout << " --- Bimanual Category Detection --- " << std::endl;
    auto* configuration = new MMMBimCategoryDetectionConfiguration();
    if (!configuration->processCommandLine(argc, argv)) {
        std::cout << "Error while processing command line, aborting..." << std::endl;
        return -1;
    }

    // Setting parameters
    struct BimParameters params{};
    params.windowSize = 10;
    params.useBoxes = false;  // switch here between using bounding boxes and more precise contacts
    params.motionDataExport = true; // motion data should be exported
    params.velThreshold = 20.0;
    params.offsetThreshold = 1.0;
    params.defragmentThreshold = 0.1;
    params.defragmentThresholdMin = 0.02;
    params.padding = 8.0;
    params.paddingMin = 3.0;
    params.segmentationResultsPath = "/home/krebs/mounts/share/Vicon_Data/Vicon/OML/Bimanual_Manipulation_Dataset_Motion_Primitives/1723/BimanualSegmentation/Evaluation";
    params.motionDataPath = "/home/krebs/mounts/share/Vicon_Data/Vicon/OML/Bimanual_Manipulation_Dataset_Motion_Primitives/1723/BimanualSegmentation/data";


    try {
        MMM::MotionReaderXMLPtr motionReader(new MMM::MotionReaderXML(true, false));
        motionReader->setHandleMissingModelFile(handleMissingModelFilePath);
        std::filesystem::path motionInputPath = configuration->inputMotionPath;
        std::filesystem::path referenceMotionPath = configuration->inputMotionPath; //motionInputPath.parent_path().parent_path() / "Manual" / motionInputPath.filename();
        MMM::MotionRecordingPtr motions = motionReader->loadMotionRecording(configuration->inputMotionPath);

        // check if parameters are set
        checkBimanualCategoryDetectionParameters(params);

        // Get spatial relations
        std::cout << " --- Get spatial relations --- " << std::endl;
        double timestepDelta = 2.0 / 100.0;
        bool endEffectors = true;
        SemObjRelations sem(motions, timestepDelta, endEffectors, params.useBoxes);

        // Extract Bimanual Scene
        MMM::BimScene bimScene(&sem, motions, params);

        // Extract Motion Information
        std::filesystem::path input(configuration->inputMotionPath);
        bimScene.extractMotionInformation(*motions, input.stem());

        std::vector<std::string> backgroundobjects;
        backgroundobjects.emplace_back("kitchen_sideboard");
        bimScene.assignGroupIdentities(backgroundobjects);
        // Print group identites and nodes in handGroupInteractionList at timestep= 0
        //bimScene->printCurrentGroupIdentities(0);
        //bimScene->printHandGroupInteractions(0);

        // Classification
        std::cout << " --- Get categories --- " << std::endl;
        MMM::SlidingClassifier sliClas(&bimScene, params);
        sliClas.classifyWithSlidingWindow();
        sliClas.getSegmentation(motions);

        // Compare results to reference solution
        MMM::MotionRecordingPtr referencemotion = motionReader->loadMotionRecording(referenceMotionPath);
        MMM::BimEvaluation evaluation(motions, referencemotion, input.stem(), params);

    }
    catch (std::exception const& e)
    {
        MMM_ERROR << e.what() << std::endl;
        return -2;
    }
}





