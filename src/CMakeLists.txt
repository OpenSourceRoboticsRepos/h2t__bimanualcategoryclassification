cmake_minimum_required(VERSION 3.10.2)

###########################################################
#### Project configuration                             ####
###########################################################

project(MMMBimCaDetection)

###########################################################
#### Source configuration                              ####
###########################################################

set(SOURCE_FILES
    DetectCategories.cpp
    BimNode.cpp
    BimScene.cpp
    SlidingClassifier.cpp
    SemanticObjectRelations.cpp
    externaldataset.cpp
)

set(HEADER_FILES
    DetectCategoriesConfiguration.h
    BimNode.h
    BimScene.h
    SlidingClassifier.h
    HandleMotionsWithoutModel.h
    SemanticObjectRelations.h
    BimParameter.h
    ExportResults.h
    externaldataset.h
)

###########################################################
#### CMake package configuration                       ####
###########################################################
#find_package(VisionX REQUIRED)
#set(EXTERNAL_LIBRARY_DIRS ${EXTERNAL_LIBRARY_DIRS} VisionXInterfaces VisionXCore VisionXPointCloud VisionXPointCloudTools)

find_package(MMMCore REQUIRED)
set(EXTERNAL_LIBRARY_DIRS ${EXTERNAL_LIBRARY_DIRS} MMMCore ModelPoseSensor KinematicSensor)

find_package(Simox REQUIRED)
set(EXTERNAL_LIBRARY_DIRS ${EXTERNAL_LIBRARY_DIRS} VirtualRobot)

find_package(PCL 1.8 QUIET REQUIRED COMPONENTS common features io sample_consensus)

#set(EXTERNAL_LIBRARY_DIRS ${EXTERNAL_LIBRARY_DIRS} SemanticObjectRelations)
set(EXTERNAL_INCLUDE_DIRS ${EXTERNAL_INCLUDE_DIRS} ${SemanticObjectRelations_INCLUDE_DIRS})

find_package(Graphviz 2.36.0)
if(GRAPHVIZ_FOUND)
    #set(EXTERNAL_INCLUDE_DIRS ${EXTERNAL_INCLUDE_DIRS} ${Graphviz_INCLUDE_DIR})
    set(EXTERNAL_LIBRARY_DIRS ${EXTERNAL_LIBRARY_DIRS} ${Graphviz_LIBRARIES})
endif(GRAPHVIZ_FOUND)

set(EXTERNAL_LIBRARY_DIRS ${EXTERNAL_LIBRARY_DIRS}
    MMMSemanticObjectRelations
    )


###########################################################
#### Project build configuration                       ####
###########################################################

add_executable(${PROJECT_NAME} ${SOURCE_FILES} ${HEADER_FILES})
target_link_libraries(${PROJECT_NAME} PUBLIC ${EXTERNAL_LIBRARY_DIRS} dl)

set(MMMBimCatDetection_BASE_DIR ${PROJECT_SOURCE_DIR} CACHE INTERNAL "" )
add_definitions(-DMMMBimCatDetection_BASE_DIR="${MMMBimCatDetection_BASE_DIR}" -D_SCL_SECURE_NO_WARNINGS)

install(
    TARGETS ${PROJECT_NAME}
    EXPORT "${CMAKE_PROJECT_NAME}Targets"
    #LIBRARY DESTINATION lib
    #ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    #INCLUDES DESTINATION include
    COMPONENT bin
)

add_definitions(-DMMMTools_LIB_DIR="${MMMTools_LIB_DIR}")
add_definitions(-DMMMTools_SRC_DIR="${MMMTools_SOURCE_DIR}")


###########################################################
#### Compiler configuration                            ####
###########################################################

include_directories(${EXTERNAL_INCLUDE_DIRS})
link_directories(${EXTERNAL_LIBRARY_DIRS})
add_definitions(${EXTERNAL_LIBRARY_FLAGS})

###########################################################
#### Motion Handler Plugin                             ####
###########################################################

#add_subdirectory(MotionHandlerPlugin)
