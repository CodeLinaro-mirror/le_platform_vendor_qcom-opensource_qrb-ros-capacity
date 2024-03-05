/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NARROW_LOCAL_DEMO_EXTRACT_LINE_FEATURE_H
#define NARROW_LOCAL_DEMO_EXTRACT_LINE_FEATURE_H

#include "struct_data.h"

#include <iostream>
#include <stdio.h>
#include <math.h>


//#define PI 3.1415926535898
//#define t(a) a*PI/180 //Angle radian conversion
//Identification module definition
//#define threshold_a 6     //Cluster Multiplier
//#define distance(a1,a2,b1,b2) sqrt((a1-b1)*(a1-b1)+(a2-b2)*(a2-b2))
//#define max(a,b) a>b?a:b

namespace navigator
{

    class LineFeature
    {
    public:
        LineFeature();
        //
        ~LineFeature();
        //Subfunction declaration
        //Set the bearing, just set it once
        void setCosSinData(const std::vector<double>&, const std::vector<double>&,const std::vector<double>&, const std::vector<unsigned int>&);
        //Set the range and pass the range message every time,
        //which is done through the callback function of the main entry function
        void setRangeData(const std::vector<double>&);
        //Return the result of line segmentation
        void extractLines(std::vector<line>&,std::vector<gline>&);
        //Set parameters
        void set_angle_increment(double);
        void set_angle_start(double);
        void set_least_threshold(double);
        void set_min_line_length(double);
        void set_predict_distance(double);
        void set_min_line_points(unsigned int);
        void set_seed_line_points(unsigned int);
    private:
        //Detecting seed points and sub functions for obstacle clustering
        //bool detectseed(PoinT );
        //Obstacle detection, area growth
        //int regiongrow(int);
        //Solving linear equations using the first and last index values of laser data
        least leastsquare(int,int,int);
        //Detecting seed lines
        bool detectline(const int,const int);
        //Reconstruct the entire line through the seed line and perform the final determination
        int detectfulline(const int);
        //Organize the entire line
        void cleanline();
        //Delete line segments below the length threshold
        bool delete_short_line(const int,const int);
        //
        void generate(std::vector<gline>& temp_line2);
    private:
        CSdata cs_data_;
        Rangedata range_data_;
        Params params_;
        std::vector<unsigned int> point_num_;
        //Line segment structure information
        std::vector<line> m_line;
        //Linear fitting intermediate transfer variable, set as global variable
        least m_least;
        //Fitting intermediate variables
        double mid1;
        double mid2;
        double mid3;
        double mid4;
        double mid5;
    };

}//namespace line_feature

#endif //NARROW_LOCAL_DEMO_EXTRACT_LINE_FEATURE_H
