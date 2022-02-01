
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


int main(int argc, char *argv[]) {
    std::cout << " --- Bimanual Category Detection --- " << std::endl;
    auto* configuration = new MMMBimCategoryDetectionConfiguration();
    if (!configuration->processCommandLine(argc, argv)) {
        MMM_ERROR << "Error while processing command line, aborting..." << std::endl;
        return -1;
    }

    // Setting parameters
    struct BimParameters params{};
    params.window_size = 10;
    params.useBoxes = false;  // switch here between using bounding boxes and more precise contacts
    params.motionDataExport = true; // motion data should be exported
    params.vel_threshold = 20.0;
    params.offset_threshold = 1.0;
    params.defragment_threshold = 0.1;
    params.defragment_threshold_min = 0.02;
    params.padding = 8.0;
    params.padding_min = 3.0;
    params.segmentation_results_path = "/home/krebs/mounts/share/Vicon_Data/Vicon/OML/Bimanual_Manipulation_Dataset_Motion_Primitives/1723/BimanualSegmentation/Evaluation";
    params.motion_data_path = "/home/krebs/mounts/share/Vicon_Data/Vicon/OML/Bimanual_Manipulation_Dataset_Motion_Primitives/1723/BimanualSegmentation/data";
    params.motionDataExport = true;

    try {
        MMM::MotionReaderXMLPtr motionReader(new MMM::MotionReaderXML(true, false));
        motionReader->setHandleMissingModelFile(handleMissingModelFilePath);
        std::filesystem::path motionInputPath = configuration->inputMotionPath;
        std::filesystem::path referenceMotionPath = motionInputPath.parent_path().parent_path() / "Manual" / motionInputPath.filename();
        MMM::MotionRecordingPtr motions = motionReader->loadMotionRecording(configuration->inputMotionPath);

        // Get spatial relations
        std::cout << " --- Get spatial relations --- " << std::endl;
        // Create spatial graph
        std::cout << " TIMESTEP FREQUENCY " << std::get<0>(motions->getCommonTimestepInterval()) << " " << std::get<1>(motions->getCommonTimestepInterval()) << std::endl;

        double timeFrequency = 1.0 / 100.0; // todo: Should be calculated!!
        bool endEffectors = true;
        SemObjRelationsPtr sem(new SemObjRelations(motions, timeFrequency, endEffectors, params.useBoxes));

        // Extract Bimanual Scene
        MMM::BimScenePtr bimScene = std::make_shared<MMM::BimScene>(sem, motions, params);

        // Extract Motion Information
        std::filesystem::path input(configuration->inputMotionPath);
        bimScene->extractMotionInformation(*motions, input.stem());

        std::vector<std::string> backgroundobjects;
        backgroundobjects.emplace_back("kitchen_sideboard");
        bimScene->assignGroupIdentities(backgroundobjects);
        // Print group identites and nodes in handGroupInteractionList at timestep= 0
        bimScene->printCurrentGroupIdentities(0);
        bimScene->printHandGroupInteractions(0);

        // Classification
        std::cout << " --- Get categories --- " << std::endl;
        MMM::SlidingClassifierPtr sliClas = std::make_shared<MMM::SlidingClassifier>(bimScene, params);
        sliClas->classifyWithSlidingWindow();
        sliClas->getSegmentation(motions);

        // Compare results to reference solution
        MMM::MotionRecordingPtr referencemotion = motionReader->loadMotionRecording(referenceMotionPath);
        MMM::BimEvaluationPtr evaluation = std::make_shared<MMM::BimEvaluation>(motions, referencemotion, input.stem(), params);

        std::cout << " TIMESTEP FREQUENCY " << std::get<0>(motions->getCommonTimestepInterval()) << " " << std::get<1>(motions->getCommonTimestepInterval()) << std::endl;
        std::cout << " TIMESTEP FREQUENCY " << motions->getFirstMotion()->getTimesteps().at(1) << " " << motions->getFirstMotion()->getTimesteps().at(0) << std::endl;
        std::cout << " TIMESTEP FREQUENCY " << motions->getFirstMotion()->getTimesteps().at(1) - motions->getFirstMotion()->getTimesteps().at(0) << std::endl;

    }
    catch (std::exception const& e)
    {
        MMM_ERROR << e.what() << std::endl;
        return -2;
    }
}





