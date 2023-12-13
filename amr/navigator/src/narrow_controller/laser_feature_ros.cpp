/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "laser_feature_ros.h"

namespace navigator
{
    using std::placeholders::_1;

    LaserFeatureROS::LaserFeatureROS(std::shared_ptr<navigator::TwistPublisher>& publisher)
      : Node("lineExtractor"), vel_publisher_(publisher)
    {
      /*auto ret = rcutils_logging_set_logger_level(get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG);
      if (ret != RCUTILS_RET_OK) {
        RCLCPP_ERROR(get_logger(), "Error setting severity: %s", rcutils_get_error_string().str);
        rcutils_reset_error();
      }*/

      com_bearing_flag = false;
      narrow_navigating_ = false;
      checking_anchor_point_ = false;
      amr_exception_ = false;
      narrow_nav_ready_ = false;
      preparing_narrow_navigation_ = false;

      load_params();
      scan_subscriber_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
              scan_topic_,
              rclcpp::SensorDataQoS(),
              std::bind(&LaserFeatureROS::scanValues, this, _1));

      filter_point_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud>("filter_point", 10);

      if (show_lines_)
      {
        marker_publisher_ = this->create_publisher<visualization_msgs::msg::Marker>("publish_line_markers", 1);
      }
      marker_path_publisher_ =this->create_publisher<visualization_msgs::msg::Marker>("publish_path_markers", 1);

      anchor_point_publisher_ =this->create_publisher<visualization_msgs::msg::Marker>("anchor_point_markers", 1);

      robot_position_publisher_ =this->create_publisher<visualization_msgs::msg::Marker>("robot_position_markers", 1);

      point_publisher_ =this->create_publisher<visualization_msgs::msg::Marker>("point_markers", 1);

      init_tf();
    }

    LaserFeatureROS::~LaserFeatureROS()
    {
    }

    void LaserFeatureROS::update_current_point(point_2d& point)
    {
      RCLCPP_DEBUG(this->get_logger(), "update current point");
      acquire_point_lock();
      current_point_.x = point.x;
      current_point_.y = point.y;
      current_point_.angle = point.angle;
      release_point_lock();
    }

    void LaserFeatureROS::get_current_point(point_2d& point)
    {
      acquire_point_lock();
      point.x = current_point_.x;
      point.y = current_point_.y;
      point.angle = current_point_.angle;
      release_point_lock();
    }

    void LaserFeatureROS::set_end_point(point_2d& point)
    {
      RCLCPP_DEBUG(this->get_logger(), "update current point");
      acquire_point_lock();
      end_point_.x = point.x;
      end_point_.y = point.y;
      end_point_.angle = point.angle;
      release_point_lock();
    }

    void LaserFeatureROS::get_end_point(point_2d& point)
    {
      acquire_point_lock();
      point.x = end_point_.x;
      point.y = end_point_.y;
      point.angle = end_point_.angle;
      release_point_lock();
    }

    void LaserFeatureROS::preparing_narrow_navigation(bool val)
    {
      preparing_narrow_navigation_ = val;
    }

    bool LaserFeatureROS::can_narrow_nav()
    {
      return narrow_nav_ready_;
    }

    bool LaserFeatureROS::start_narrow_navigation()
    {
      RCLCPP_INFO(this->get_logger(), "Start narrow navigation");
      com_bearing_flag = false;
      narrow_navigating_ = true;
      //adjust angle until to find the anchor point
      send_velocity(0, 0.1);
    }

    void LaserFeatureROS::finish_narrow_navigation()
    {
      RCLCPP_INFO(this->get_logger(), "Finish narrow navigation");
      narrow_navigating_ = false;
    }

    void LaserFeatureROS::notify_amr_exception(bool exception)
    {
      RCLCPP_INFO(this->get_logger(), "Receive the amr exception state:%d", exception);
      amr_exception_ = exception;
    }

    bool LaserFeatureROS::check_anchor_point()
    {
      RCLCPP_INFO(this->get_logger(), "Check anchor point");
      com_bearing_flag = false;
      checking_anchor_point_ = true;

      std::unique_lock<std::mutex> lck(check_mtx_);
      std::cv_status timeout = check_cv_.wait_for(lck, std::chrono::seconds(CHECK_ANCHOR_POINT_TIMEOUT));
      if (timeout == std::cv_status::timeout) {
        RCLCPP_WARN(this->get_logger(), "Check anchor point timeout");
        checking_anchor_point_ = false;
        return false;
      }
      checking_anchor_point_ = false;
      return true;
    }

    void LaserFeatureROS::send_velocity(double linear_vel, double angular_vel)
    {
      if (linear_vel != 0) {
        RCLCPP_INFO(this->get_logger(), "=========Moving by local narrow planner=========");
      }
      geometry_msgs::msg::Twist velocity;
      velocity.linear.x = linear_vel;
      velocity.linear.y = 0;
      velocity.angular.z = angular_vel;
      vel_publisher_->send_velocity(velocity);
    }

    void LaserFeatureROS::compute_bearing(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg)
    {
      double angle_increment_, angle_start_;
      angle_increment_ = scan_msg->angle_increment;
      angle_start_ = scan_msg->angle_min;

      line_feature_.set_angle_increment(angle_increment_);
      line_feature_.set_angle_start(angle_start_);

      std::vector<double> bearings, cos_bearings, sin_bearings;
      std::vector<unsigned int> index;
      unsigned int i = 0;
      for (double b = scan_msg->angle_min; b <= scan_msg->angle_max; b += scan_msg->angle_increment)
      {
        bearings.push_back(b);
        cos_bearings.push_back(cos(b));
        sin_bearings.push_back(sin(b));
        index.push_back(i);
        i++;
      }

      line_feature_.setCosSinData(bearings, cos_bearings, sin_bearings, index);
      RCLCPP_DEBUG(this->get_logger(), "Data has been cached.");
    }

    void LaserFeatureROS::scanValues(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg)
    {
      if (!narrow_navigating_ && !checking_anchor_point_ && !preparing_narrow_navigation_) {
        return;
      }

      if (amr_exception_) {
        return;
      }
RCLCPP_DEBUG(this->get_logger(), "----------scanValues");
      if (!com_bearing_flag)
      {
        compute_bearing(scan_msg);
        com_bearing_flag = true;
      }

      std::vector<double> scan_ranges_doubles_filter(scan_msg->ranges.begin(), scan_msg->ranges.end());

      sensor_msgs::msg::PointCloud pointsFromScan;
      pointsFromScan.header = scan_msg->header;

      for (int i = 0; i < scan_ranges_doubles_filter.size(); ++i) {
        //filter
        if (scan_ranges_doubles_filter[i]>distance_filter_max_ || scan_ranges_doubles_filter[i]<distance_filter_min_)
        {
          // std::cout << " " << i << " " << scan_msg->ranges[i];
          scan_ranges_doubles_filter[i] = std::numeric_limits<double>::infinity();
          continue;
        }

        double angle_each = scan_msg->angle_min + scan_msg->angle_increment * i;
        //// TODO
        if (angle_each < angle_filter_max_ && angle_each > angle_filter_min_) {
          scan_ranges_doubles_filter[i] = std::numeric_limits<double>::infinity();
          continue;
        }
        if(show_pointCloud_){
          geometry_msgs::msg::Point32 p_32;
          p_32.x = scan_ranges_doubles_filter[i] * cos(angle_each);
          p_32.y = scan_ranges_doubles_filter[i] * sin(angle_each);
          p_32.z = 0;
          pointsFromScan.points.push_back(p_32);
        }
      }
      if(show_pointCloud_){
        filter_point_publisher_->publish(pointsFromScan);
      }

      line_feature_.setRangeData(scan_ranges_doubles_filter);

      startgame();
    }

    void LaserFeatureROS::publishMarkerMsg(
      const std::vector<gline> &m_gline, visualization_msgs::msg::Marker &marker_msg)
    {
      marker_msg.ns = "line_extraction";
      marker_msg.id = 0;
      marker_msg.type = visualization_msgs::msg::Marker::LINE_LIST;
      marker_msg.scale.x = 0.1;
      marker_msg.color.r = 1.0;
      marker_msg.color.g = 0.0;
      marker_msg.color.b = 0.0;
      marker_msg.color.a = 1.0;

      for (std::vector<gline>::const_iterator cit = m_gline.begin(); cit != m_gline.end(); ++cit)
      {
        geometry_msgs::msg::Point p_start;
        p_start.x = cit->x1;
        p_start.y = cit->y1;
        p_start.z = 0;
        marker_msg.points.push_back(p_start);
        geometry_msgs::msg::Point p_end;
        p_end.x = cit->x2;
        p_end.y = cit->y2;
        p_end.z = 0;
        marker_msg.points.push_back(p_end);
      }
      marker_msg.header.frame_id = "laser";
      marker_msg.header.stamp = this->get_clock()->now();
    }

    void LaserFeatureROS::publishPointMarkerMsg(
      const std::vector<POINT>& Points, visualization_msgs::msg::Marker &marker_msg)
    {
      marker_msg.ns = "path_extraction";
      marker_msg.id = 0;
      marker_msg.type = visualization_msgs::msg::Marker::POINTS;
      marker_msg.scale.z = 0.1;
      marker_msg.scale.y = 0.1;
      marker_msg.scale.x = 0.1;
      marker_msg.color.r = 0.0;
      marker_msg.color.g = 0.0;
      marker_msg.color.b = 1.0;
      marker_msg.color.a = 1.0;

      for (auto cit = Points.begin(); cit != Points.end(); ++cit)
      {
        geometry_msgs::msg::Point p_start;
        p_start.x = cit->x;
        p_start.y = cit->y;
        p_start.z = 0;
        marker_msg.points.push_back(p_start);
        RCLCPP_DEBUG(this->get_logger(), "Publish: point: (%f, %f)." , p_start.x, p_start.y);
      }
      marker_msg.header.frame_id = "laser";
      marker_msg.header.stamp = this->get_clock()->now();
      RCLCPP_DEBUG(this->get_logger(), "Publish Narrow path ");
    }

    void LaserFeatureROS::parse_anchor_point(POINT& point, visualization_msgs::msg::Marker& marker_msg)
    {
      marker_msg.ns = "anchor_extraction";
      marker_msg.id = 0;
      marker_msg.type = visualization_msgs::msg::Marker::POINTS;
      marker_msg.scale.z = 0.03;
      marker_msg.scale.y = 0.03;
      marker_msg.scale.x = 0.03;
      marker_msg.color.r = 0.0;
      marker_msg.color.g = 1.0;
      marker_msg.color.b = 1.0;
      marker_msg.color.a = 1.0;

      geometry_msgs::msg::Point p_start;
      p_start.x = point.x;
      p_start.y = point.y;
      p_start.z = 0;
      marker_msg.points.push_back(p_start);
      RCLCPP_INFO(this->get_logger(), "Publish anchor point: (%f, %f)" , p_start.x, p_start.y);

      marker_msg.header.frame_id = "laser";
      marker_msg.header.stamp = this->get_clock()->now();
      RCLCPP_DEBUG(this->get_logger(), "Publish anchor point");
    }

    void LaserFeatureROS::parse_point(POINT& point, visualization_msgs::msg::Marker& marker_msg)
    {
      marker_msg.ns = "point_extraction";
      marker_msg.id = 0;
      marker_msg.type = visualization_msgs::msg::Marker::POINTS;
      marker_msg.scale.z = 0.03;
      marker_msg.scale.y = 0.03;
      marker_msg.scale.x = 0.03;
      marker_msg.color.r = 1.0;
      marker_msg.color.g = 1.0;
      marker_msg.color.b = 0.0;
      marker_msg.color.a = 1.0;

      geometry_msgs::msg::Point p_start;
      p_start.x = point.x;
      p_start.y = point.y;
      p_start.z = 0;
      marker_msg.points.push_back(p_start);
      RCLCPP_INFO(this->get_logger(), "Publish base point: (%f, %f)" , p_start.x, p_start.y);

      marker_msg.header.frame_id = "laser";
      marker_msg.header.stamp = this->get_clock()->now();
      RCLCPP_DEBUG(this->get_logger(), "Publish base point");
    }

    void LaserFeatureROS::parse_robot_position(visualization_msgs::msg::Marker& marker_msg)
    {
      marker_msg.ns = "robot_extraction";
      marker_msg.id = 0;
      marker_msg.type = visualization_msgs::msg::Marker::POINTS;
      marker_msg.scale.z = 0.03;
      marker_msg.scale.y = 0.03;
      marker_msg.scale.x = 0.03;
      marker_msg.color.r = 0.0;
      marker_msg.color.g = 1.0;
      marker_msg.color.b = 0.0;
      marker_msg.color.a = 1.0;

      geometry_msgs::msg::Point p_start;
      //robot position is origin point
      p_start.x = 0;
      p_start.y = 0;
      p_start.z = 0;
      marker_msg.points.push_back(p_start);
      geometry_msgs::msg::Point p_end;
      p_end.x = 0.1;
      p_end.y = 0;
      p_end.z = 0;
      marker_msg.points.push_back(p_end);

      marker_msg.header.frame_id = "laser";
      marker_msg.header.stamp = this->get_clock()->now();

      if (SHOW_BY_MAP) {
        convert_to_map_coordinate(marker_msg);
      }
      RCLCPP_DEBUG(this->get_logger(), "Publish robot position");
    }

    void LaserFeatureROS::convert_to_map_coordinate(visualization_msgs::msg::Marker& marker_msg)
    {
    }

    // 主函数
    void LaserFeatureROS::startgame()
    {
      std::vector<line> lines;
      std::vector<gline> glines;
      line_feature_.extractLines(lines, glines);

      std::vector<line> lines_filtered;
      std::vector<gline> glines_filtered;

      if (lines.size() != glines.size()) {
        RCLCPP_ERROR(this->get_logger(), "lines.size() != glines.size()");
      }

      lineFilter(lines, glines, lines_filtered, glines_filtered);
      // Also publish markers if parameter publish_markers is set to true

      uint32_t lines_len = lines_filtered.size();
      RCLCPP_INFO(this->get_logger(), "----------lines_filtered=%d", lines_len);
      if (lines_len == 2) {
        visualization_msgs::msg::Marker marker_msg;
        path_start.x = (lines_filtered[0].p1.x + lines_filtered[1].p2.x) * 0.5;
        path_start.y = (lines_filtered[0].p1.y + lines_filtered[1].p2.y) * 0.5;
        path_end.x = (lines_filtered[0].p2.x + lines_filtered[1].p1.x) * 0.5;
        path_end.y = (lines_filtered[0].p2.y + lines_filtered[1].p1.y) * 0.5;
        publishPointMarkerMsg({path_start, path_end}, marker_msg);
        marker_path_publisher_->publish(marker_msg);
      }

      if (lines_len == 2) {
        visualization_msgs::msg::Marker marker_msg;
        double theta;
        adjust_local_narrow_path(path_start, path_end);
        get_anchor_point(path_start, path_end, anchor_point, theta);
        parse_anchor_point(anchor_point, marker_msg);
        anchor_point_publisher_->publish(marker_msg);

        double linear_vel, angular_vel;
        //the scope of angle -PI/4 ~ PI/4
        if (theta > M_PI_4) {
          linear_vel = 0;
          angular_vel = 0.1;
          RCLCPP_INFO(this->get_logger(), "Rotate when angle(%f) > PI/4", theta);
        } else if (theta < -M_PI_4) {
          linear_vel = 0;
          angular_vel = 0.1;
          RCLCPP_INFO(this->get_logger(), "Rotate when angle(%f) < -PI/4", theta);
        } else {
          coumpte_velocity(anchor_point, theta, linear_vel, angular_vel);
        }
        if (checking_anchor_point_) {
          RCLCPP_INFO(this->get_logger(), "Checked anchor point");
          check_cv_.notify_one();
          return;
        }

        if (preparing_narrow_navigation_) {
          double dist = hypot(anchor_point.x, anchor_point.y);
          if (dist != 0) {
            narrow_nav_ready_ = true;
          } else {
            narrow_nav_ready_ = false;
          }
        }
        if (narrow_navigating_) {
          send_velocity(linear_vel, angular_vel);
        }
        if (DEBUG_NARROW) {
          drawer_.draw_narrow(glines_filtered, path_start, path_end, base_point, anchor_point);
        }
      } else {
        if (preparing_narrow_navigation_) {
          narrow_nav_ready_ = false;
        }
      }

      visualization_msgs::msg::Marker marker_msg;
      parse_robot_position(marker_msg);
      robot_position_publisher_->publish(marker_msg);

      if (show_lines_) {
        visualization_msgs::msg::Marker marker_msg;
        publishMarkerMsg(glines_filtered, marker_msg);
        marker_publisher_->publish(marker_msg);
      }
    }

    /*     end ^
     *         |\anchor_point
     *         | \base_point: the shortest distance from robot to path
     *         | /\            path: start point to end point, narrow path
     * ________|/__\______>
     *    robot     start
     */
    void LaserFeatureROS::get_anchor_point(
      POINT& start, POINT& end, POINT& anchor_point, double& theta)
    {
      //TODO: confirm end is end point? maybe error, so switch
      double x1, y1, x2, y2;  //point2 is start, point1 is end
      x2 = start.x;
      y2 = start.y;
      x1 = end.x;
      y1 = end.y;
      // switch start and end points
      start.x = x1;
      start.y = y1;
      end.x = x2;
      end.y = y2;

      double path_slope = 0;  // slope of path
      double a = 0;           // y = path_slope * x + a
      double base_slope = 0;  // slope of base line, y = base_slope * x
      double forward_dist = 0.2; // the distance from base point to anchor point


      if (x1 == x2) {
        base_point.x = x1;
        base_point.y = 0;
      } else {
        path_slope = (y1 - y2) / (x1 - x2);
        if (path_slope == 0) {
          base_point.x = 0;
          base_point.y = y1;
        } else {
          base_slope = -1 / path_slope;
          a = y1 - path_slope * x1;
          base_point.x = a / (base_slope - path_slope);
          base_point.y = base_point.x * base_slope;
        }
      }

      //TODO: method1, the theta is wrong sometimes for this method
      /*double dist = sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2));
      if (dist != 0) {
        theta = asin((y2 - y1) / dist);
      } else {
        RCLCPP_ERROR(this->get_logger(), "Start point is the same with the end point");
        theta = 0;
      }

      anchor_point.x = base_point.x + forward_dist * cos(theta);
      anchor_point.y = base_point.y + forward_dist * sin(theta);*/

      /* TODO: method2, get the middle point
       *  b1 ---> anchor point is p1 or the middle point between b1 and p1
       *  b2 ---> anchor point is p2 or the middle point between p1 and p2
       *  b3 ---> anchor point is p2 or the middle point between b3 and p2
       *  b4 ---> never happen
       *  b5 ---> never happen
       *      b1   b2     b3   b4    b5
       *  ----------|----------|---------->
       *  start_point(p1)      end_point(p2)
       */
      // angle scope is -PI/4 ~ PI/4, linear velocity = 0.1, angular velocity = 0.1
      // so duration of angle rotation is 8 seconds, and then distance is 0.8
      /*double dist_base_2_anchor = 0.8;
      double dist_base_2_start = sqrt((x1 - base_point.x) * (x1 - base_point.x) +
                                        (y1 - base_point.y) * (y1 - base_point.y));
      double dist_start_2_end = sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2));
      double dist_base_2_end = sqrt((x2 - base_point.x) * (x2 - base_point.x) +
                                    (y2 - base_point.y) * (y2 - base_point.y));
      if ((dist_base_2_start < dist_base_2_end) &&
          (dist_base_2_end > dist_start_2_end)) { // b1
        if (dist_base_2_start < dist_base_2_anchor) {
          anchor_point.x = x1;
          anchor_point.y = y1;
        } else {
          anchor_point.x = (base_point.x + x1) / 2;
          anchor_point.y = (base_point.y + y1) / 2;
        }
      } else if (dist_base_2_start == 0) { // b2
        if (dist_start_2_end < dist_base_2_anchor) {
          anchor_point.x = x2;
          anchor_point.y = y2;
        } else {
          anchor_point.x = (x1 + x2) / 2;
          anchor_point.y = (y1 + y2) / 2;
        }
      } else if ((dist_base_2_start < dist_start_2_end) &&
                 (dist_base_2_end < dist_start_2_end)) { //b3
        if (dist_base_2_end < dist_base_2_anchor) {
          anchor_point.x = x2;
          anchor_point.y = y2;
        } else {
          anchor_point.x = (base_point.x + x2) / 2;
          anchor_point.y = (base_point.y + y2) / 2;
        }
      } else { //b4 or b5
        RCLCPP_ERROR(this->get_logger(), "Anchor point is invalid, dist_base_2_start = %.2f,"
                     " dist_start_2_end = %.2f, dist_base_2_end = %.2f",
                     dist_base_2_start, dist_start_2_end, dist_base_2_end);
        anchor_point.x = 0;
        anchor_point.y = 0;
      }*/

      /* TODO: method3, get the middle point
       *  b1 ---> anchor point is the middle point between p1 and p2
       *  b2 ---> anchor point is the middle point between p1 and p2
       *  b3 ---> anchor point is p2 or the middle point between b3 and p2
       *  b4 ---> never happen
       *  b5 ---> never happen
       *      b1   b2     b3   b4    b5
       *  ----------|----------|---------->
       *  start_point(p1)      end_point(p2)
       */
      // angle scope is -PI/4 ~ PI/4, linear velocity = 0.1, angular velocity = 0.1
      // so duration of angle rotation is 8 seconds, and then distance is 0.8
      double dist_base_2_anchor = 0.8;
      double dist_base_2_start = sqrt((x1 - base_point.x) * (x1 - base_point.x) +
                                        (y1 - base_point.y) * (y1 - base_point.y));
      double dist_start_2_end = sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2));
      double dist_base_2_end = sqrt((x2 - base_point.x) * (x2 - base_point.x) +
                                    (y2 - base_point.y) * (y2 - base_point.y));
      if ((dist_base_2_start < dist_base_2_end) &&
          (dist_base_2_end > dist_start_2_end)) { // b1
        anchor_point.x = (x1 + x2) / 2;
        anchor_point.y = (y1 + y2) / 2;
      } else if (dist_base_2_start == 0) { // b2
        anchor_point.x = (x1 + x2) / 2;
        anchor_point.y = (y1 + y2) / 2;
      } else if ((dist_base_2_start < dist_start_2_end) &&
                 (dist_base_2_end < dist_start_2_end)) { //b3
        if (dist_base_2_end < dist_base_2_anchor) {
          anchor_point.x = x2;
          anchor_point.y = y2;
        } else {
          anchor_point.x = (base_point.x + x2) / 2;
          anchor_point.y = (base_point.y + y2) / 2;
        }
      } else { //b4 or b5
        RCLCPP_ERROR(this->get_logger(), "Anchor point is invalid, dist_base_2_start = %.2f,"
                     " dist_start_2_end = %.2f, dist_base_2_end = %.2f",
                     dist_base_2_start, dist_start_2_end, dist_base_2_end);
        anchor_point.x = 0;
        anchor_point.y = 0;
      }

      //compute theta
      double val;
      double delta_x = anchor_point.x;
      double delta_y = anchor_point.y;
      double delta_xy = hypot(delta_x, delta_y);
      RCLCPP_INFO(this->get_logger(), "anchor point(%.2f,%.2f), delta_x=%.2f, delta_y=%.2f, delta_xy=%.2f",
                  anchor_point.x, anchor_point.y, delta_x, delta_y, delta_xy);
      if (delta_xy != 0) {
        val = asin(delta_y / delta_xy);
      } else {
        val = 0;
      }
      if ((delta_x < 0) && (delta_y >= 0)) {
        //Quadrant 2
        theta = M_PI - val;
      } else if ((delta_x < 0) && (delta_y < 0)) {
        //Quadrant 3
        theta = -M_PI - val;
      } else {
        //Quadrant 1&4
        theta = val;
      }

      visualization_msgs::msg::Marker marker_msg;
      parse_point(base_point, marker_msg);
      point_publisher_->publish(marker_msg);
    }

    void LaserFeatureROS::coumpte_velocity(
      POINT& anchor_point, double angle, double& linear_vel, double& angular_vel)
    {
      if (anchor_point.x < 0) {
        RCLCPP_ERROR(this->get_logger(), "The robot is ready to back off, rotate...");
        linear_vel = 0;
        angular_vel = 0.1;
        return;
      }

      double dist = hypot(anchor_point.x, anchor_point.y);
      if (dist == 0) {
        RCLCPP_ERROR(this->get_logger(), "Anchor point is robot position, rotate...");
        linear_vel = 0;
        angular_vel = 0.1;
        return;
      }

      //compute the velocity from robot(0,0) to anchor point
      linear_vel = 0.1;

      double duration = dist / linear_vel;
      angular_vel = angle / duration;

      RCLCPP_INFO(this->get_logger(), "coumpte_velocity(%.2f, %.2f), dist=%f, duration=%f, angle=%f",
                 linear_vel, angular_vel, dist, duration, angle);
    }

    void LaserFeatureROS::init_tf()
    {
      tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
      auto timerInterface = std::make_shared<tf2_ros::CreateTimerROS>(get_node_base_interface(),
                                                                      get_node_timers_interface());
      tf_buffer_->setCreateTimerInterface(timerInterface);
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    }

    // Load ROS parameters
    void LaserFeatureROS::load_params()
    {
      RCLCPP_DEBUG(this->get_logger(), "*************************************");
      RCLCPP_DEBUG(this->get_logger(), "PARAMETERS:");

      frame_id_ = this->declare_parameter<std::string>("frame_id_", "laser");
      RCLCPP_DEBUG(this->get_logger(), "frame_id: %s", frame_id_.c_str());

      scan_topic_ = this->declare_parameter<std::string>("scan_topic_", "scan");
      RCLCPP_DEBUG(this->get_logger(), "scan_topic: %s", scan_topic_.c_str());

      show_lines_ = this->declare_parameter<bool>("show_lines_", true);
      RCLCPP_DEBUG(this->get_logger(), "show_lines: %s", show_lines_ ? "true" : "false");

      show_pointCloud_ = this->declare_parameter<bool>("show_pointCloud_", true);
      RCLCPP_DEBUG(this->get_logger(), "show_pointCloud_: %s", show_pointCloud_ ? "true" : "false");
      // Parameters used by the line extraction algorithm

      angle_filter_min_ = this->declare_parameter<double>("angle_filter_min_", -0.5);
      RCLCPP_DEBUG(this->get_logger(), "angle_filter_min_: %f", angle_filter_min_);

      angle_filter_max_ = this->declare_parameter<double>("angle_filter_max_", 0.5);
      RCLCPP_DEBUG(this->get_logger(),"angle_filter_max_: %lf", angle_filter_max_);

      distance_filter_min_ = this->declare_parameter<double>("distance_filter_min_", 0.0);
      RCLCPP_DEBUG(this->get_logger(),"distance_filter_min_: %lf", distance_filter_min_);

      distance_filter_max_ = this->declare_parameter<double>("distance_filter_max_", 0.8);
      RCLCPP_DEBUG(this->get_logger(),"distance_filter_max_: %lf", distance_filter_max_);

      thresh_slope_ = this->declare_parameter<double>("thresh_slope_", 0.7);
      RCLCPP_DEBUG(this->get_logger(),"thresh_slope_: %lf", thresh_slope_);

      int min_line_points, seed_line_points;
      double least_thresh, min_line_length, predict_distance;

      least_thresh = this->declare_parameter<double>("least_thresh", 0.02);
      line_feature_.set_least_threshold(least_thresh);
      RCLCPP_DEBUG(this->get_logger(),"least_thresh: %lf", least_thresh);

      min_line_length = this->declare_parameter<double>("min_line_length", 0.2);
      line_feature_.set_min_line_length(min_line_length);
      RCLCPP_DEBUG(this->get_logger(),"min_line_length: %lf", min_line_length);

      predict_distance = this->declare_parameter<double>("predict_distance", 0.1);
      line_feature_.set_predict_distance(predict_distance);
      RCLCPP_DEBUG(this->get_logger(), "predict_distance: %lf", predict_distance);

      seed_line_points = this->declare_parameter<int>("seed_line_points", 6);
      line_feature_.set_seed_line_points(seed_line_points);
      RCLCPP_DEBUG(this->get_logger(),"seed_line_points: %d", seed_line_points);

      min_line_points = this->declare_parameter<int>("min_line_points", 12);
      line_feature_.set_min_line_points(min_line_points);
      RCLCPP_DEBUG(this->get_logger(),"min_line_points: %d", min_line_points);

      RCLCPP_DEBUG(this->get_logger(),"*************************************");
    }

    // line filter
    void LaserFeatureROS::lineFilter(const std::vector<line>& lines, const std::vector<gline>& glines,
                                     std::vector<line>& lines_out, std::vector<gline>& glines_out)
    {
      for (int i = 0; i < lines.size(); ++i) {
        if (abs(lines[i].a) > thresh_slope_){
          RCLCPP_DEBUG(this->get_logger(), "This line slope is %f , over thresh_slope: %f ... Remove it ", lines[i].a, thresh_slope_);
          continue;
        }
        lines_out.push_back(lines[i]);
        glines_out.push_back(glines[i]);

      }

    }

    void LaserFeatureROS::acquire_point_lock()
    {
      point_mtx_.lock();
    }

    void LaserFeatureROS::release_point_lock()
    {
      point_mtx_.unlock();
    }

    void LaserFeatureROS::adjust_local_narrow_path(POINT& start, POINT& end)
    {
      //x1,y1 is start point in laser coordinate
      double x1 = start.x;
      double y1 = start.y;
      //x2,y2 is end point in laser coordinate
      double x2 = end.x;
      double y2 = end.y;

      //current point is end point in map coordinate
      point_2d current_point;
      get_current_point(current_point);

      /*
       *  y ^
       *    |          ^ y
       *    |          |    laser coordinate ---> map coordinate
       *    |          |---- P(x, y) ---> (current_point.x + x, current_point.y + y)
       *    |  --------|----|---> x
       *    |          |origin(0, 0) ---> (current_point.x, current_point.y)
       *    |          |
       *    |
       *    |-----------------------> x
       */
      double map_x1 = current_point.x + x1;
      double map_y1 = current_point.y + y1;
      double map_x2 = current_point.x + x2;
      double map_y2 = current_point.y + y2;

      //end point is end point of narrow path in map coordinate
      point_2d end_point;
      get_end_point(end_point);
      //the shorter distance to end point of map coordinate is the end point of narrow path
      /*
       *  p2(map_x2, map_y2)   p1(map_x1, map_y1)
       *           /            /
       *          /____________/
       *    -----|-------------------
       *     end point
       */
      double dist_p2_to_end_point = hypot(map_x2 - end_point.x, map_y2 - end_point.y);
      double dist_p1_to_end_point = hypot(map_x1 - end_point.x, map_y1 - end_point.y);
      if (dist_p2_to_end_point < dist_p1_to_end_point) {
        RCLCPP_INFO(this->get_logger(), "Start and end point are right, ignore adjustment");
      } else {
        RCLCPP_INFO(this->get_logger(), "Switch the start and end point");
        start.x = x2;
        start.y = y2;
        end.x = x1;
        end.y = y1;
      }
    }
}
