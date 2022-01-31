#include "BimEvaluation.h"
#include <MMM/Motion/Segmentation/AbstractMotionSegment.h>
#include <MMM/Motion/Segmentation/MotionSegment.h>
#include <MMM/Motion/Segmentation/Segmentation.h>
#include <MMM/Motion/MotionRecording.h>
#include <MMM/Motion/Segmentation/MotionRecordingSegment.h>
#include <MMM/Motion/Annotation/ActionLabel/ActionLabelAnnotation.h>
#include <MMM/Motion/Annotation/BimanualLabel/BimanualAnnotation.h>




MMM::BimEvaluation::BimEvaluation(const MMM::MotionRecordingPtr& motions, const MMM::MotionRecordingPtr& referenceMotions, const std::string& motionname, BimParameters params)
{
    int window_size = params.window_size;
    occurance.insert(std::pair<BimanualLabel,float>(BimanualLabel::no_motion, 0.0));
    occurance.insert(std::pair<BimanualLabel,float>(BimanualLabel::loosely_coupled, 0.0));
    occurance.insert(std::pair<BimanualLabel,float>(BimanualLabel::tightly_coupled_sym, 0.0));
    occurance.insert(std::pair<BimanualLabel,float>(BimanualLabel::tightly_coupled_asym_l, 0.0));
    occurance.insert(std::pair<BimanualLabel,float>(BimanualLabel::tightly_coupled_asym_r, 0.0));
    occurance.insert(std::pair<BimanualLabel,float>(BimanualLabel::unimanual_left, 0.0));
    occurance.insert(std::pair<BimanualLabel,float>(BimanualLabel::unimanual_right, 0.0));

    scoreCategorywise.insert(std::pair<BimanualLabel,float>(BimanualLabel::no_motion, 0.0));
    scoreCategorywise.insert(std::pair<BimanualLabel,float>(BimanualLabel::loosely_coupled, 0.0));
    scoreCategorywise.insert(std::pair<BimanualLabel,float>(BimanualLabel::tightly_coupled_sym, 0.0));
    scoreCategorywise.insert(std::pair<BimanualLabel,float>(BimanualLabel::tightly_coupled_asym_l, 0.0));
    scoreCategorywise.insert(std::pair<BimanualLabel,float>(BimanualLabel::tightly_coupled_asym_r, 0.0));
    scoreCategorywise.insert(std::pair<BimanualLabel,float>(BimanualLabel::unimanual_left, 0.0));
    scoreCategorywise.insert(std::pair<BimanualLabel,float>(BimanualLabel::unimanual_right, 0.0));

    std::cout << "---------------IN EVALUATION -------------------------" << std::endl;
    this->totalScore = 0;
    MMM::MotionRecordingSegmentPtr mosegment = motions->getSegment();//morecording->getSegment();
    std::cout << "get motion segment name (automatic): " << mosegment->getName() << std::endl;
    MMM::MotionSegmentationList mosegmentationList = mosegment->getSegmentations();
    std::map<float, MotionSegmentPtr> currentSegmentMap;
    for(const MotionSegmentationPtr& segmentation: mosegmentationList){
        // determine kind of segmentation
        auto annList = segmentation->getLastSegment()->getDerivedAnnotations<BimanualAnnotation>();
        if(!annList.empty()){
            // process only bimanual segmentation
           //std::cout << "Segmentation annotation type: " << segmentation->getFirstSegment()->getAnnotationAsXML() << std::endl;
           currentSegmentMap = segmentation->getSegments(); // important part of current motion
           for(const std::pair<float, MotionSegmentPtr>& segment: currentSegmentMap){
               std::cout << segment.first << " " << segment.second->getName() << std::endl;
           }
        }

    }


    // get manually labelled reference segmentation
    MMM::MotionRecordingSegmentPtr mosegment_ref = referenceMotions->getSegment();//morecording->getSegment();
    std::cout << "get motion segment name (manual ground truth):" << mosegment_ref->getName() << std::endl;
    MMM::MotionSegmentationList mosegmentationList_ref = mosegment_ref->getSegmentations();
    std::map<float, MotionSegmentPtr> currentSegmentMap_ref;
    for(const MotionSegmentationPtr& segmentation: mosegmentationList_ref){
        // determine kind of segmentation
        auto annList = segmentation->getLastSegment()->getDerivedAnnotations<BimanualAnnotation>();
        if(!annList.empty()){
            // process only bimanual segmentation
           //std::cout << "Segmentation annotation type: " << segmentation->getFirstSegment()->getAnnotationAsXML() << std::endl;
           currentSegmentMap_ref = segmentation->getSegments(); // important part of current motion
           for(const std::pair<float, MotionSegmentPtr>& segment: currentSegmentMap_ref){
               std::cout << segment.first;
               auto annotationList = segment.second->getDerivedAnnotations<BimanualAnnotation>();
               for(const auto& i : annotationList){
                   std::cout <<  " " << i->getLabel() << std::endl;
               }

           }
        }

    }
    // export long lists for python analysis
    std::vector<float> timestepList = motions->getReferenceModelMotion()->getTimesteps();
    std::filesystem::path output = "/home/krebs/mounts/share/Vicon_Data/Vicon/OML/Bimanual_Manipulation_Dataset_Motion_Primitives/1723/BimanualSegmentation/Evaluation" ;


    std::filesystem::path basepath = std::filesystem::current_path();
    std::filesystem::current_path(output);
    std::filesystem::create_directory(motionname);
    std::filesystem::path motionpath = output / motionname;
    std::filesystem::current_path(basepath);





    std::filesystem::path posFileName = motionpath / "prediction.csv";
    std::ofstream posFile (posFileName.string());
    int timestep = 0;
    std::string label;
    bool first3 = true;
    for(const auto& cat : currentSegmentMap_ref){
        if(first3){
            label = cat.second->getDerivedAnnotations<BimanualAnnotation>().at(0)->getLabel()._to_string();
            first3 = false;
        }else{
            while(timestepList.at(timestep) < cat.first && timestep < int(timestepList.size())-window_size-1){
                posFile << label << std::endl;
                timestep++;
            }
            label = cat.second->getDerivedAnnotations<BimanualAnnotation>().at(0)->getLabel()._to_string();
        }
    }
    while(timestep < int(timestepList.size())-window_size-1){ //int(timesteps.size())-window_size-1
        posFile << label << std::endl;
        timestep++;
    }
    posFile.close();

    std::filesystem::path posFileName2 = motionpath /  "true.csv";
    std::ofstream posFile2 (posFileName2.string());
    int timestep2 = 0;
    std::string label2;
    bool first2 = true;
    for(const auto& cat : currentSegmentMap){
        if(first2){
            label2 = cat.second->getDerivedAnnotations<BimanualAnnotation>().at(0)->getLabel()._to_string();
            first2 = false;
        }else{
            while(timestepList.at(timestep2) < cat.first){
                posFile2 << label2 << std::endl;
                timestep2++;
            }
            label2 = cat.second->getDerivedAnnotations<BimanualAnnotation>().at(0)->getLabel()._to_string();
        }
    }
    while(timestep2 < int(timestepList.size())-window_size-1){
        posFile2 << label2 << std::endl;
        timestep2++;
    }
    posFile2.close();



    // comparison

    /*float totalDuration = motions->getMaxTimestep() - motions->getMinTimestep();
    std::cout << "Total duration: " << totalDuration << std::endl;

    std::vector<float> automaticSegmentTimes;
    for(std::pair<float, MotionSegmentPtr> segment: currentSegmentMap){
        automaticSegmentTimes.push_back(segment.first);
    }
    // for each segment in reference solution
    float startTime;
    float endTime;
    MMM::BimanualLabel currentLabel = BimanualLabel::undefined;
    bool first = true;
    for(std::pair<float, MotionSegmentPtr> segment_ref: currentSegmentMap_ref){
        float correctnessRefSegment = 0;
        if(first){
            startTime = segment_ref.first;
            auto annotationList = segment_ref.second->getDerivedAnnotations<BimanualAnnotation>();
            for(auto i : annotationList){
                currentLabel = i->getLabel();
                std::cout <<  " " << i->getLabel() << std::endl;
            }
            first = false;
        }
        else{
            endTime = segment_ref.first;

            // get data about same segment from automatic labels
            bool wasInThereAlready = false;
            bool firstInSegment = true;
            MMM::BimanualLabel previousAutomaticLabel = MMM::BimanualLabel::undefined;
            int i = 0;
            for(std::pair<float, MotionSegmentPtr> segment: currentSegmentMap){
                auto annotationList = segment.second->getDerivedAnnotations<BimanualAnnotation>();
                MMM::BimanualLabel automaticLabel = MMM::BimanualLabel::undefined;
                for(auto i : annotationList){
                    automaticLabel = i->getLabel();
                }
                // check if start time within current ground truth segment
                if(automaticSegmentTimes.at(i) >= startTime && automaticSegmentTimes.at(i) <= endTime){

                    if(firstInSegment){
                        float ratioOfSegment = (automaticSegmentTimes.at(i)-startTime)/(endTime - startTime);
                        if(currentLabel == previousAutomaticLabel) correctnessRefSegment += ratioOfSegment;
                        firstInSegment = false;
                    }
                    else{

                        if(automaticSegmentTimes.at(i+1) >= startTime && automaticSegmentTimes.at(i+1) <= endTime){
                            // current segment is completely within reference segement
                            // evaluation for current segment
                            float ratioOfSegment = (automaticSegmentTimes.at(i+1)-automaticSegmentTimes.at(i))/(endTime - startTime);
                            if(currentLabel == automaticLabel) correctnessRefSegment += ratioOfSegment;
                            wasInThereAlready = true;
                        }else{
                            float ratioOfSegment = (endTime-automaticSegmentTimes.at(i))/(endTime - startTime);
                            if(currentLabel == automaticLabel) correctnessRefSegment += ratioOfSegment;
                            if(wasInThereAlready) break; // break out of loop for this reference segment

                        }
                    }
                }else{
                    // the reference segment is fully within one automatic segment
                    if(automaticSegmentTimes.at(i) > endTime){
                        if(currentLabel == previousAutomaticLabel) correctnessRefSegment = 1;
                        break;
                    }

                }
                previousAutomaticLabel = automaticLabel;
                i++;
            }

            // save to specific label type and add to total
            this->totalScore += (endTime - startTime)/ totalDuration * correctnessRefSegment;
            BimanualLabel currentCategory = currentLabel;//getCategoryFromLabel(currentLabel);
            float total_ratio = this->occurance[currentCategory] + (endTime - startTime)/totalDuration;
            this->scoreCategorywise[currentCategory] = this->occurance[currentCategory] * this->scoreCategorywise[currentCategory]/total_ratio + ((endTime - startTime)/totalDuration)/total_ratio * correctnessRefSegment;
            this->occurance[currentCategory] += (endTime - startTime)/totalDuration;


            // set data for next segment
            startTime = segment_ref.first;
            auto annotationList = segment_ref.second->getDerivedAnnotations<BimanualAnnotation>();
            for(auto i : annotationList){
                currentLabel = i->getLabel();
                std::cout <<  " " << i->getLabel() << std::endl;
            }
        }
    }*/


}

void MMM::BimEvaluation::printScoreCategorywise()
{
    std::cout <<  "occurance: " << std::endl;
    for(auto category: this->occurance){
        std::cout << category.first._to_string() << " " << category.second << std::endl;
    }
    std::cout <<  "scores: " << std::endl;
    for(auto category: this->scoreCategorywise){
        std::cout << category.first._to_string() << " " << category.second << std::endl;
    }

}







