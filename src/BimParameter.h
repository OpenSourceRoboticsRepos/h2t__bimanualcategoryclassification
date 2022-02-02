#ifndef BIMPARAMETER_H
#define BIMPARAMETER_H
#include <filesystem>

namespace MMM
{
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
        int windowSize;
        /// velocity threshold to detect motion onset
        float velThreshold;
        /// threshold for the average difference of the hand offset (to determine symmetrical motions)
        float offsetThreshold;
        /// threshold to remove segment if smaller and segment before and after have same type
        float defragmentThreshold;
        /// threshold to remove all segements which are smaller
        float defragmentThresholdMin;
        /// padding added on top of object to investigate basic contact
        float padding;
        /// padding added on top of object to investigate close contact
        float paddingMin;
        /// path where .csv with segmentation results are exported to
        std::filesystem::path segmentationResultsPath;
        /// path where motion data for all objects is stored
        std::filesystem::path motionDataPath;
    };
}
#endif // BIMPARAMETER_H
