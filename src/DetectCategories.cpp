
#include "DetectCategoriesConfiguration.h"
#include "BimNodeType.h"
#include "BimScene.h"
#include "BimClassifier.h"
#include "BimEvaluation.h"
#include "SlidingClassifier.h"
#include "HandleMotionsWithoutModel.h"
//#include "../../common/HandleMotionsWithoutModel.h"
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
    MMM_INFO << " --- Bimanual Category Detection --- " << std::endl;
    auto* configuration = new MMMBimCategoryDetectionConfiguration();
    if (!configuration->processCommandLine(argc, argv)) {
        MMM_ERROR << "Error while processing command line, aborting..." << std::endl;
        return -1;
    }

    // Setting parameters
    struct BimParameters params{};
    params.window_size = 10;
    params.useBoxes = false;  // switch here between using bounding boxes and more precise contacts
    params.vel_threshold = 20.0;
    params.offset_threshold = 1.0;
    params.defragment_threshold = 0.1;
    params.defragment_threshold_min = 0.02;
    params.padding = 8.0;
    params.padding_min = 3.0;


    try {
        MMM::MotionReaderXMLPtr motionReader(new MMM::MotionReaderXML(true, false));
        motionReader->setHandleMissingModelFile(handleMissingModelFilePath);
        std::filesystem::path motionInputPath = configuration->inputMotionPath;
        std::filesystem::path referenceMotionPath = motionInputPath.parent_path().parent_path() / "Manual" / motionInputPath.filename();
        MMM::MotionRecordingPtr motions = motionReader->loadMotionRecording(configuration->inputMotionPath);

        // Get spatial relations
        MMM_INFO << " --- Get spatial relations --- " << std::endl;
        // create spatial graph
        double timeFrequency = 1.0 / 100.0; // TODO: Should be calculated!!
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
        bimScene->printCurrentGroupIdentities(0);
        bimScene->printHandGroupInteractions(0);

        // Classification
        MMM_INFO << " --- Get categories --- " << std::endl;
        MMM::SlidingClassifierPtr sliClas = std::make_shared<MMM::SlidingClassifier>(bimScene, params);
        sliClas->classifyWithSlidingWindow();
        sliClas->printClassificationResults();
        sliClas->getSegmentation(motions);

        // Compare results to reference solution
        MMM::MotionRecordingPtr referencemotion = motionReader->loadMotionRecording(referenceMotionPath);
        MMM::BimEvaluationPtr evaluation = std::make_shared<MMM::BimEvaluation>(motions, referencemotion, input.stem(), params);
        MMM_INFO << "total score: " << evaluation->getTotalScore() << std::endl;
        evaluation->printScoreCategorywise();






    }
    catch (std::exception const& e)
    {
        MMM_ERROR << e.what() << std::endl;
        return -2;
    }
}





