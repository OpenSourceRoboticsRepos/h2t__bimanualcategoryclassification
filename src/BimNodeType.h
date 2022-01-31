#ifndef BIMNODETYPE_H
#define BIMNODETYPE_H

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
    /// window size in frames for sliding window classifier
    int window_size;
    float vel_threshold;
    float offset_threshold;
    float defragment_threshold;
    float defragment_threshold_min;
    float padding;
    float padding_min;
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
     */
    void calcVelocityData();

    /**
     * @brief exportMotionDataCSV
     * @param motionname
     */
    void exportMotionDataCSV(const std::string& motionname);


    /**
     * @brief getGroupidentityAsString
     * @param t timestep
     * @return name of the group identity of the node at time t
     */
    std::string getGroupidentityAsString(double t); // todo: not input double but use othter option



    std::string name;
    std::map<double, Group> groupidentities;
    std::map<double, Eigen::Vector3f> positions;
    std::map<double, Eigen::Matrix3f> orientations;
    std::map<double, Eigen::Vector3f> velocities;
    std::map<double, float> angvelocities;


private:
};

typedef std::shared_ptr<BimNodeType> BimNodeTypePtr;

}

#endif // BIMNODETYPE_H
