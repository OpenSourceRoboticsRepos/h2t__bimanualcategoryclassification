#include "BimClassifier.h"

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


using namespace semrel;
using namespace semrel::spatial;
using namespace MMM;


BimClassifier::BimClassifier(const MMM::BimScenePtr& scene, float t_min, float t_max, BimParameters params)
{
    this->scene = scene;
    this->vel_threshold = params.vel_threshold;
    this->offset_threshold = params.offset_threshold;
    bool unimanual_left = false;

    //
    // unimanual/ bimanual
    // classifies: unimanual_left, unimanual_right, no_motion
    //
    if (scene->gethandGroupInteractionListSize(t_min) == 0){  // no hand group interaction
        Eigen::Vector3f avg_vel_right = Eigen::Vector3f::Zero();;
        int timestep_counter = 0;
        std::vector<MMM::BimNodeTypePtr> rightGroup = scene->returnCurrentMembersOfGroup(MMM::BimNodeType::Group::right_hand, t_min);
        std::vector<MMM::BimNodeTypePtr> leftGroup = scene->returnCurrentMembersOfGroup(MMM::BimNodeType::Group::left_hand, t_min);
        MMM::BimNodeTypePtr right;
        for(const MMM::BimNodeTypePtr& node: rightGroup){
            if(node->name == "right_hand"){
                right = node;
            }
        }
        for(const auto& timestep : right->velocities){
            if(timestep.first >= t_min && timestep.first < t_max){
                avg_vel_right += timestep.second;
                timestep_counter++;
            }
        }
        avg_vel_right = avg_vel_right/timestep_counter;
        if(avg_vel_right.norm() < vel_threshold){ // not moving
            if(rightGroup.size() == 1){
                this->category = BimanualLabel::unimanual_left;
                unimanual_left = true;
            }

        }

        Eigen::Vector3f avg_vel_left = Eigen::Vector3f::Zero();
        timestep_counter = 0;

        MMM::BimNodeTypePtr left;
        for(const MMM::BimNodeTypePtr& node: leftGroup){
            if(node->name == "left_hand"){
                left = node;
            }
        }
        for(const auto& timestep : left->velocities){
            if(timestep.first >= t_min && timestep.first < t_max){
                avg_vel_left += timestep.second;
                timestep_counter++;
            }
        }

        avg_vel_left = avg_vel_left/timestep_counter;
        if(avg_vel_left.norm() < vel_threshold){
            if(unimanual_left){
                this->category = BimanualLabel::no_motion;
            }else{
                if(leftGroup.size() == 1){
                    this->category = BimanualLabel::unimanual_right;
                }

            }

        }
        if(category == (+BimanualLabel::undefined)){
            this->category = BimanualLabel::loosely_coupled;
        }
    }
    //
    // loosely coupled/ tightly coupled
    //
    // if not already part of other group
    else{
            // get element of hand group interaction list which has contact which belongs to group left_hand
            std::vector<MMM::BimNodeTypePtr> leftHandgroupInteraction = scene->returnCurrentMembersOfGroup(
                        MMM::BimNodeType::Group::left_hand, t_min);
            std::vector<MMM::BimNodeTypePtr> rightHandgroupInteraction = scene->returnCurrentMembersOfGroup(
                        MMM::BimNodeType::Group::right_hand, t_min);

            MMM::BimNodeTypePtr mainHandNode;
            std::string otherHandName;
            BimanualLabel mainCategory = BimanualLabel::undefined;
            BimanualLabel otherCategory = BimanualLabel::undefined;



            if (!rightHandgroupInteraction.empty())
            {

                for(const auto& node: rightHandgroupInteraction){
                    if(node->name == "right_hand"){
                        mainHandNode = node;
                    }
                }
                if(mainHandNode == nullptr){
                    throw std::runtime_error("Right hand group interaction list is empty");
                }

                mainCategory = BimanualLabel::tightly_coupled_asym_r;
                otherCategory = BimanualLabel::tightly_coupled_asym_l;
                otherHandName = "left_hand";
            }else{
                throw std::runtime_error("Right hand group interaction list is empty");
            }
            for(const MMM::BimNodeTypePtr& node: leftHandgroupInteraction){
                std::string test = node->getGroupidentityAsString(scene->getNearestTimestep(t_min));
                if(node->getGroupidentityAsString(scene->getNearestTimestep(t_min)) == otherHandName){
                    // initialize all values
                    Eigen::Vector3f avg_vel_diff = Eigen::Vector3f::Zero();
                    float avg_vel_diff_norm = 0.0;
                    Eigen::Vector3f avg_abs_vel_other = Eigen::Vector3f::Zero();
                    float avg_ang_vel_other = 0;
                    Eigen::Vector3f avg_abs_vel_main = Eigen::Vector3f::Zero();
                    float avg_ang_vel_main = 0;
                    Eigen::Vector3f  hand_offset = mainHandNode->positions.at(t_min) - node->positions.at(t_min);
                    float abs_hand_offset = hand_offset.norm();
                    float diff_hand_offset = 0;
                    int counter = 0;
                    for(const auto& timestep : node->velocities){
                        if(timestep.first >= t_min && timestep.first < t_max){
                            counter++;
                            avg_abs_vel_other += timestep.second.cwiseAbs();
                            avg_ang_vel_other += std::abs(node->angvelocities.at(timestep.first));
                            avg_abs_vel_main += mainHandNode->velocities.at(timestep.first).cwiseAbs();
                            avg_ang_vel_main += std::abs(mainHandNode->angvelocities.at(timestep.first));
                            avg_vel_diff += (timestep.second - mainHandNode->velocities.at(timestep.first)).cwiseAbs();
                            Eigen::Vector3f  current_hand_offset = mainHandNode->positions.at(timestep.first) - node->positions.at(timestep.first);
                            diff_hand_offset += std::abs(current_hand_offset.norm() - abs_hand_offset);
                            avg_vel_diff_norm += std::abs((timestep.second.norm() - mainHandNode->velocities.at(timestep.first).norm()));

                        }
                    }
                    avg_vel_diff = avg_vel_diff/counter;
                    avg_abs_vel_main = avg_abs_vel_main/counter;
                    avg_abs_vel_other = avg_abs_vel_other/counter;

                    diff_hand_offset = diff_hand_offset/counter;
                    avg_ang_vel_other = avg_ang_vel_other/counter;
                    avg_ang_vel_main = avg_ang_vel_main/counter;
                    float ang_factor = 100;
                    avg_vel_diff_norm = avg_vel_diff_norm/counter;
                    //avg_vel_diff_norm += std::abs(avg_ang_vel_other-avg_ang_vel_main)*1000;
                    if(diff_hand_offset < offset_threshold && scene->gethandGroupInteractionListSizeWithoutPadding(t_min) > 0){ //TODO: not yet tested!
                    //if(avg_vel_diff.norm() < vel_equality_threshold){
                    //if(avg_vel_diff_norm < vel_equality_threshold){
                        this->category = BimanualLabel::tightly_coupled_sym;
                    }else if((avg_abs_vel_main.norm() + ang_factor*avg_ang_vel_main) < (avg_abs_vel_other.norm() + ang_factor*avg_ang_vel_other)){
                      //}else if((avg_abs_vel_main.norm()) < (avg_abs_vel_other.norm())){
                        // determine dominant hand
                        this->category = otherCategory;
                    }else{
                        this->category = mainCategory;
                    }
                }
            }
            if (this->category == (+BimanualLabel::undefined))
            {
                throw std::runtime_error("No category set for " + mainHandNode->name);
            }

        }

    }















