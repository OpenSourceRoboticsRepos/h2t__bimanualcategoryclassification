#ifndef EXTERNALDATASET_H
#define EXTERNALDATASET_H

#include <mutex>
#include <SimoxUtility/json/json.hpp>
#include "BimParameter.h"
#include "BimScene.h"

using json = nlohmann::json;
namespace OTHERDATASET
{
struct MotionData{
    int subject_number;
    int take_number;
    std::string task;
};

struct SpatialRelation{
    int objectIndex;
    std::string relationName;
    int subjectIndex;
};

inline void to_json(json& j, const SpatialRelation sr)
{
    j = json
    {
        {"object_index", sr.objectIndex},
        {"relation_name", sr.relationName},
        {"subject_index", sr.subjectIndex}
    };
}

inline void from_json(const json& j, SpatialRelation& sr)
{
    j["object_index"].get_to(sr.objectIndex);
    j["relation_name"].get_to(sr.relationName);
    j["subject_index"].get_to(sr.subjectIndex);
}

struct BoundingBox3D
{
    float x0;
    float y0;
    float z0;
    float x1;
    float y1;
    float z1;
};

struct Color{
    int r;
    int g;
    int b;
};

struct Objects3D
{
    BoundingBox3D boundingBox;
    float certainty;
    int classIndex;
    std::string className;
    std::vector<int> color;
    std::string instanceName;
    BoundingBox3D pastBoundingBox;
};

inline void to_json(json& j, const BoundingBox3D bb)
{
    j = json
    {
        {"x0", bb.x0},
        {"y0", bb.y0},
        {"z0", bb.z0},
        {"x1", bb.x1},
        {"y1", bb.y1},
        {"z1", bb.z1}
    };
}

inline void from_json(const json& j, BoundingBox3D& bb)
{
    j["x0"].get_to(bb.x0);
    j["y0"].get_to(bb.y0);
    j["z0"].get_to(bb.z0);
    j["x1"].get_to(bb.x1);
    j["y1"].get_to(bb.y1);
    j["z1"].get_to(bb.z1);
}

inline void to_json(json& j, const Objects3D obj)
{
    j = json
    {
        {"bounding_box", obj.boundingBox},
        {"certainty", obj.certainty},
        {"class_index", obj.classIndex},
        {"class_name", obj.className},
        {"colour", obj.color},
        {"instance_name", obj.instanceName},
        {"past_bounding_box", obj.pastBoundingBox}
    };
}

inline void from_json(const json& j, Objects3D& obj)
{
    j["bounding_box"].get_to(obj.boundingBox);
    j["certainty"].get_to(obj.certainty);
    j["class_index"].get_to(obj.classIndex);
    j["class_name"].get_to(obj.className);
    j["colour"].get_to(obj.color);
    j["instance_name"].get_to(obj.instanceName);
    j["past_bounding_box"].get_to(obj.pastBoundingBox);
}

class ExternalDataset
{
public:
    ExternalDataset(MMM::BimParameters params, MotionData data);
    //ExternalDataset();

    MMM::BimScene createScene();


private:

    void importData();
    void evaluateContacts();
    std::string checkName(std::string name);

    //MMM::BimScene bimScene;
    //std::vector<std::unique_ptr<MMM::BimNode>> nodeTypeList;
    std::map<std::string, std::unique_ptr<MMM::BimNode>> nodeTypeMap;
    std::map<float, std::vector<MMM::BimNode*>> handGroupInteractionLists;
    std::mutex jsonMutex;
    MMM::BimParameters params;
    std::string motionname;
    int fileCount;
    MotionData motionData;
};
}
#endif // EXTERNALDATASET_H
