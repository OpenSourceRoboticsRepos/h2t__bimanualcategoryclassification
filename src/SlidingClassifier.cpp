#include "SlidingClassifier.h"

#include <MMM/Motion/Segmentation/AbstractMotionSegment.h>
#include <MMM/Motion/Segmentation/MotionSegment.h>
#include <MMM/Motion/Segmentation/Segmentation.h>
#include <MMM/Motion/MotionRecording.h>
#include <MMM/Motion/Segmentation/MotionRecordingSegment.h>
#include <MMM/Motion/Annotation/ActionLabel/ActionLabelAnnotation.h>
#include <MMM/Motion/Annotation/BimanualLabel/BimanualAnnotation.h>
#include <MMM/Motion/Plugin/KinematicPlugin/KinematicSensor.h>
#include <MMM/Motion/Plugin/ModelPosePlugin/ModelPoseSensor.h>
#include <MMM/Motion/MotionReaderXML.h>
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

std::string getTimeAsString(){
    auto t = std::time(nullptr);
    auto tm = *std::localtime(&t);

    std::ostringstream oss;
    oss << std::put_time(&tm, "%d-%m-%Y %H-%M-%S");
    return oss.str();
}

SlidingClassifier::SlidingClassifier(MMM::BimScenePtr scene, BimParameters params)
{
    this->scene = std::move(scene);
    this->params = params;
}

void SlidingClassifier::classifyWithSlidingWindow()
{
    // iterate over time
    std::vector<double> timesteps;
    for(const auto& timestep : scene->getNodebyName("left_hand")->positions){
        timesteps.push_back(timestep.first);
    }
    categories.clear();
    for(int i = 0; i < (int(timesteps.size())-this->params.window_size-1); i++){
        MMM::BimClassifierPtr classifier = std::make_shared<MMM::BimClassifier>(scene, timesteps[i], timesteps[i+this->params.window_size], params);
        categories.push_back(classifier);
    }
}

void SlidingClassifier::printClassificationResults()
{
    for(MMM::BimClassifierPtr cat: categories){
        //std::cout << "Category: " << cat->getCategoryName() << std::endl;
    }
}

void SlidingClassifier::getSegmentation(const MMM::MotionRecordingPtr& motions)
{
    std::vector<double> timesteps;
    for(const auto& timestep : scene->getNodebyName("left_hand")->positions){
        timesteps.push_back(timestep.first);
    }
    int t = 0;
    BimanualLabel prevCategory = BimanualLabel::undefined;
    bool first = true;
    for(const MMM::BimClassifierPtr& cat: categories){
        if(first){
            prevCategory = cat->getCategory();
            segCategories.emplace_back(timesteps[t], prevCategory);
            first = false;
        }
        if(cat->getCategory() != prevCategory){
            prevCategory = cat->getCategory();
            segCategories.emplace_back(timesteps[t], prevCategory);
        }
        t++;
    }

    defragmetSegmentation();

    // create result map
    std::string prevCategoryName;
    for(auto & segCategorie : segCategories){
        if(prevCategoryName.empty()){
            prevCategoryName = segCategorie.second._to_string();
            segmentation.insert(std::make_pair(segCategorie.first, prevCategoryName));
        }
        if(segCategorie.second._to_string() != prevCategoryName){
            prevCategoryName = segCategorie.second._to_string();
            segmentation.insert(std::make_pair(segCategorie.first, prevCategoryName));
        }
    }
    for (const auto& element: segmentation){
        std::cout << element.first << "    " << element.second << std::endl;
    }

    // put in MMM segment type
    MMM::MotionRecordingSegmentPtr mosegment(new MMM::MotionRecordingSegment(motions));
    MMM::MotionSegmentationPtr fullSegmentation(new MMM::MotionSegmentation(mosegment, MotionSegmentation::MANUAL_SEGMENTATION_TYPE));
    first = true;
    float prevStart;
    std::string prevName;

    for (const auto& element: segmentation){
        if(first){
            prevStart = element.first;
            prevName = element.second;
            first = false;
        }else{
            MMM::MotionSegmentPtr subseg = fullSegmentation->addSegment(prevStart, element.first, prevName);
            auto annotations = subseg->getDerivedAnnotations<BimanualAnnotation>();
            auto annotation = std::make_shared<BimanualAnnotation>(BimanualLabel::_from_string(prevName.c_str()));
            subseg->addAnnotation(annotation);
            prevStart = element.first;
            prevName = element.second;
        }

    }
    MMM::MotionSegmentPtr subseg = fullSegmentation->addSegment(prevStart, timesteps.back());
    auto annotations = subseg->getDerivedAnnotations<BimanualAnnotation>();
    auto annotation = std::make_shared<BimanualAnnotation>(BimanualLabel::_from_string(prevName.c_str()));
    subseg->addAnnotation(annotation);

    mosegment->addSegmentation(fullSegmentation);
    motions->setMotionSegment(mosegment);

        try {
            motions->saveXML(motions->getOriginFilePath().parent_path().parent_path()/ "OutputData" / (getTimeAsString() + "_" + motions->getOriginFilePath().filename().string()));
        } catch (MMM::Exception::MMMException &e) {
            MMM_ERROR << "Saving motion failed: " << e.what() << std::endl;
        }


}

void SlidingClassifier::defragmetSegmentation()
{
    double starttime = 0;
    double endtime = 0;
    BimanualLabel prevSegment = BimanualLabel::undefined;
    BimanualLabel currentSegment = BimanualLabel::undefined;
    BimanualLabel nextSegment = BimanualLabel::undefined;
    for(std::size_t i = 1; i < segCategories.size()-1; i++){
        prevSegment = segCategories[i-1].second;
        currentSegment = segCategories[i].second;
        nextSegment = segCategories[i+1].second;
        starttime = segCategories[i].first;
        endtime = segCategories[i+1].first;
        if((endtime-starttime < params.defragment_threshold)){
            if((+prevSegment) == (+nextSegment)){
                segCategories[i].second = segCategories[i+1].second;
            }
        }

    }
    for(std::size_t i = 1; i < segCategories.size()-1; i++){
        prevSegment = segCategories[i-1].second;
        currentSegment = segCategories[i].second;
        nextSegment = segCategories[i+1].second;
        starttime = segCategories[i].first;
        endtime = segCategories[i+1].first;
        if((endtime-starttime < params.defragment_threshold_min)){
            segCategories[i].second = segCategories[i+1].second;

        }

    }

}












