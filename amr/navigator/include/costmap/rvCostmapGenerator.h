/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef RV_COSTMAP_GENERATOR_H_
#define RV_COSTMAP_GENERATOR_H_

/***************************************************************************/ /**
 @file
    rvCostmapGenerator.h

 @detailed
    Robot Vision.
    To determine the costmap for global path planner and local path planner

 @section Overview
 *******************************************************************************/

#include "type.h"

#ifdef __GNUC__
#ifdef BUILDING_SO
// MACRO enables function to be visible in shared-library case.
#define RV_API __attribute__((visibility("default")))
#else
// MACRO empty for non-shared-library case.
#define RV_API
#endif
#else

#ifdef WIN32
// MACRO enables function to be visible in shared-library case.
#define RV_API __declspec(dllexport)
#else
// MACRO empty for non-shared-library case.
#define RV_API
#endif
#endif

//==============================================================================
// Declarations
//==============================================================================

#ifdef __cplusplus
extern "C" {
#endif
/************************************************************************/ /**
 @detailed
    Costmap generation
 ****************************************************************************/
typedef struct rvCOSTMAP rvCOSTMAP;

/************************************************************************/ /**
 @detailed
    Initialize rvAE.
 @param root_path
    The root path of configuration file
 @returns
    Pointer to rvAE object; returns NULL if failed.
 ****************************************************************************/
RV_API rvCOSTMAP* rvCOSTMAP_Initialize(const char* root_path);

/************************************************************************/ /**
 @detailed
    Determine the current goal given the map and the current robot pose
 @param pObj
    Pointer to rvAE object.
 @param map
    Input parameter of map information.
 @param curPos
    Input parameter of current robot position.
 @param goal
    Output parameter of the current determined goal <pose>.
 @param result
    Output parameter of the action.
 @returns
    Successful or not. If failed, means there is no goal and the map completed
 ****************************************************************************/
RV_API MapInfo rvCOSTMAP_Generator(rvCOSTMAP* obj, Pose2D& curRobotPose, MapInfo& gridMap,
                                   std::vector<Pointcloud2D>& pointCloud);

RV_API void rvCOSTMAP_Deinitialize(rvCOSTMAP* obj);

#ifdef __cplusplus
}
#endif

#endif
