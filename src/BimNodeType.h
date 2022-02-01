#pragma once

#include <MMM/Motion/Motion.h>
#include <SemanticObjectRelations/Shapes/shape_containers.h>
#include <SemanticObjectRelations/Spatial/SpatialGraph.h>
#include <VirtualRobot/VirtualRobot.h>
#include <VirtualRobot/SceneObject.h>

/**
 * @brief The BimParameters struct
 * includes all parameters needed fo the bimanual category detection pipeline
 */
struct BimParameters {
    /// boolean determining whether bounding boxes are used for contact detection
    bool useBoxes;
    /// boolean determining if motion data for all objects are saved as csv
    bool motionDataExport = false;
    /// window size in frames for sliding window classifier
    int window_size;
    /// velocity threshold to detect motion onset
    float vel_threshold;
    /// threshold for the average difference of the hand offset (to determine symmetrical motions)
    float offset_threshold;
    /// threshold to remove segment if smaller and segment before and after have same type
    float defragment_threshold;
    /// threshold to remove all segements which are smaller
    float defragment_threshold_min;
    /// padding added on top of object to investigate basic contact
    float padding;
    /// padding added on top of object to investigate close contact
    float padding_min;
    /// path where .csv with segmentation results are exported to
    std::filesystem::path segmentation_results_path;
    /// path where motion data for all objects is stored
    std::filesystem::path motion_data_path;
};

namespace MMM
{


class BimNodeType
{
public:
    /**
     * @brief BimNodeType
     * @param name
     */
    BimNodeType(std::string name);
    BimNodeType(const BimNodeType&) = delete;
    BimNodeType& operator=(const BimNodeType&) = delete;
    ~BimNodeType() {
    }

    /**
     * @brief The Group enum
     */
    enum class Group : int
    {
        /// Left hand and objects in contact with it
        left_hand = 0,
        /// Right hand and objects in contact with it
        right_hand = 1,
        /// Objects in the scene which are fixed and can not be manipulated e.g. wall, table. These have to be set manually.
        background = 2,
        /// Objects which are not defined as background or in contact with the hands
        scene = 3,
        /// Undefined group identity
        undefined = 4
    };

    /**
     * @brief calcVelocityData
     * calculate translational and angular velocity data based on smoothed position data
     */
    void calcVelocityData();

    /**
     * @brief exportMotionDataCSV
     * @param motionname: defines name of directory where motion data is exported to
     */
    void exportMotionDataCSV(const std::string& motionname, BimParameters params);


    /**
     * @brief getGroupidentityAsString
     * @param t timestep
     * @return name of the group identity of the node at time t
     */
    std::string getGroupidentityAsString(double t); // todo: not input double but use othter option


    /// unique node name
    std::string name;
    /// group identity of node for each timestep
    std::map<double, Group> groupidentities;
    /// motion data for each timestep
    std::map<double, Eigen::Vector3f> positions;
    std::map<double, Eigen::Matrix3f> orientations;
    std::map<double, Eigen::Vector3f> velocities;
    std::map<double, float> angvelocities;


private:


};

typedef std::shared_ptr<BimNodeType> BimNodeTypePtr;

}

