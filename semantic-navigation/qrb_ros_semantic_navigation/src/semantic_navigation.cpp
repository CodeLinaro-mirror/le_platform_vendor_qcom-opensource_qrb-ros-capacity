/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#include "semantic_navigation/semantic_navigation.hpp"
#include <functional>
#include <memory>
#include <list>
#include <vector>

using namespace std::chrono_literals;

SemanticNavigationNode::SemanticNavigationNode(std::string node_name)
  : Node(node_name)
{
  // get the configuration file path
  this->declare_parameter("config_path", "/root/senav.yaml");
  config_file_path_ = this->get_parameter("config_path").as_string();
  this->declare_parameter( "costmap_topic", "/global_costmap/static_costmap" );
  costmap_topic_ = this->get_parameter( "costmap_topic" ).as_string();
  this->declare_parameter( "log_level", 0 );
  this->get_parameter( "log_level", log_level_ );
  this->get_logger().set_level( (rclcpp::Logger::Level)log_level_ );

  RCLCPP_INFO(rclcpp::get_logger(node_name), "configuration file path is %s ", config_file_path_.c_str());
  node_name_ = node_name;

  // do the semantic navigation initilization
  senav_obj_ptr_ = rvSeNav_Initialize(config_file_path_.c_str());
  if(senav_obj_ptr_ == nullptr)
  {
    RCLCPP_ERROR(rclcpp::get_logger(node_name_), "Failed to initilize the semantic navigation.");
    return;
  }

  // subscribe the costmap
  costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>( costmap_topic_, 10, std::bind(&SemanticNavigationNode::costmap_callback, this, std::placeholders::_1));
  costmap_locker_.lock();
  costmap_.info.width = 0;
  costmap_.info.height = 0;
  costmap_locker_.unlock();

  // subscribe the tf for the robot pose
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(get_node_base_interface(), get_node_timers_interface());
  tf_buffer_->setCreateTimerInterface(timer_interface);
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // initilize semantic navigation server
  query_service_ = nullptr;
  query_service_ = this->create_service<semantic_navigation_service_msgs::srv::SemanticNavigation>("semantic_navigation_service", std::bind(&SemanticNavigationNode::query, this, std::placeholders::_1, std::placeholders::_2));

  if(query_service_ == nullptr)
  {
    RCLCPP_ERROR(rclcpp::get_logger(node_name_), "Failed to start the semantic navigation service");
    if(senav_obj_ptr_ != nullptr)
    {
      rvSeNav_Deinitialize(senav_obj_ptr_);
      senav_obj_ptr_ = nullptr;
    }
    return;
  }

  // create the map service client
  node_ = rclcpp::Node::make_shared("map_query_service");
  map_query_service_client_ = node_->create_client<map_service_interface::srv::MapQueryService>("/semantic_map_service/map_query_service");

  RCLCPP_INFO(rclcpp::get_logger(node_name_), "Finish semantic navigation node initialization.");
}


SemanticNavigationNode::~SemanticNavigationNode()
{
  if(nullptr == senav_obj_ptr_)
  {
    rvSeNav_Deinitialize(senav_obj_ptr_);
    senav_obj_ptr_ = nullptr;
  }
}


void SemanticNavigationNode::query(const std::shared_ptr<semantic_navigation_service_msgs::srv::SemanticNavigation::Request> request,
                                   std::shared_ptr<semantic_navigation_service_msgs::srv::SemanticNavigation::Response>      response)
{
  RCLCPP_INFO(rclcpp::get_logger(node_name_), "TEST LOG: TIME---START");
  //RCLCPP_INFO(rclcpp::get_logger(node_name_), "Incoming request: search %ld items", request->item_names.size());
  //RCLCPP_INFO(rclcpp::get_logger(node_name_), "Incoming request: search %s items", request->item_names[0].c_str());
  response->item_num = 0;
  response->nav_pos.clear();

  ////// check the input request////////////
  if(request->item_names.size() <= 0)
  {
    RCLCPP_ERROR(rclcpp::get_logger(node_name_), "No input and will return!");
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "TEST LOG: TIME---END");
    return;
  }
  else if( request->item_names.size() == 1)
  {
    std::string str = request->item_names[0];

    bool isBlank = true; //std::all_of(item_name.begin(), item_name.end, ::isspace);
    char ref = str[0];
    for(unsigned int i = 0; i < str.size(); i++)
    {
      if(str[i] != ref)
      {
        isBlank = false;
      }
    }

    if(str.empty() || isBlank)
    {
      RCLCPP_ERROR(rclcpp::get_logger(node_name_), "Invalid request input and will return!");
      RCLCPP_INFO(rclcpp::get_logger(node_name_), "TEST LOG: TIME---END");
      return;
    }
  }

  //////// check whether the costmap is ready//////////////
  MapInfo * current_costmap = nullptr; //new MapInfo[1];
  costmap_locker_.lock();
  RCLCPP_INFO(rclcpp::get_logger(node_name_), "cosotmap_ size is %d %d\n", costmap_.info.width, costmap_.info.height);

  if( costmap_.info.height > 0 && costmap_.info.width > 0)
  {
    current_costmap = new MapInfo[1];
    current_costmap->height = costmap_.info.height;
    current_costmap->width = costmap_.info.width;

    current_costmap->mapdata = new unsigned char[current_costmap->height * current_costmap->width];

    for(unsigned int row = 0; row < current_costmap->height; row++)
    {
      for(unsigned int col = 0; col < current_costmap->width; col++)
      {
        unsigned int idx = row * current_costmap->width + col;

        if(costmap_.data[idx] == -1) // unknown
        {
          current_costmap->mapdata[idx] = 128;
        }
        else if(costmap_.data[idx] == 0) // free
        {
          current_costmap->mapdata[idx] = 0;
        }
        else //if(costmap_.data[idx] == 99 || costmap_.data[idx] == 100) // occupied
        {
          current_costmap->mapdata[idx] = 254;
        }
      }
    }
    current_costmap->resolution = costmap_.info.resolution;
    current_costmap->originx = costmap_.info.origin.position.x;
    current_costmap->originy = costmap_.info.origin.position.y;
  }
  costmap_locker_.unlock();

  if(current_costmap == nullptr)
  {
    RCLCPP_ERROR(rclcpp::get_logger(node_name_), "Invalid costmap and will return!");
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "TEST LOG: TIME---END");
    return;
  }
  else
  {
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "Get the costmap!");
  }

  //////// check whether the robot pose is ready//////
  geometry_msgs::msg::TransformStamped pose;
  try
  {
    pose = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePoint(), tf2::durationFromSec(100.0));
  }
  catch (tf2::LookupException& ex)
  {
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "Failed to get the robot pose!");

    if( current_costmap != nullptr)
    {
      delete []current_costmap->mapdata;
      current_costmap->mapdata = nullptr;

      delete []current_costmap;
      current_costmap = nullptr;
    }

    RCLCPP_INFO(rclcpp::get_logger(node_name_), "TEST LOG: TIME---END");
    return;
  }
  RCLCPP_INFO(rclcpp::get_logger(node_name_), "Get the robot pose!");

  //////// get the request items's location from the semantic map///// 
  std::vector<ReqSeNavGoal> reqItemList;
  bool isEndFound = false;
  rvPose6DYPRT end;
  bool isFoundItem = get_item_info( request->item_names, reqItemList, end);
  if( !isFoundItem )
  { 
     RCLCPP_INFO( rclcpp::get_logger( node_name_ ), "Failed to get the item information from map server!" );

     if( current_costmap != nullptr )
     {
        delete[]current_costmap->mapdata;
        current_costmap->mapdata = nullptr;

        delete[]current_costmap;
        current_costmap = nullptr;
     }

     RCLCPP_INFO( rclcpp::get_logger( node_name_ ), "TEST LOG: TIME---END" );
     return;
  }

  ////// determine the start ///////
  std::vector<FeedbackSeNavGoal> item_list;
  rvPose6DYPRT start;
  double qx, qy, qz, qw;
  start.translation[0] = pose.transform.translation.x;
  start.translation[1] = pose.transform.translation.y;

  // Z-Y-X order to compute the euler
  qx = pose.transform.rotation.x;
  qy = pose.transform.rotation.y;
  qz = pose.transform.rotation.z;
  qw = pose.transform.rotation.w;
  start.euler[2] = atan2( 2 * (qx * qy + qw * qz), qw * qw + qx * qx - qy * qy - qz * qz );

  RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST DEBUG: before goal determination" );
  for(int i = 0; i < reqItemList.size(); i++)
  {
    RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST DEBUG: %s", reqItemList[i].lable.c_str() );
    RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST DEBUG: bb: %f %f %f %f %f %f", reqItemList[i].bb[0],reqItemList[i].bb[1],reqItemList[i].bb[2],reqItemList[i].bb[3],reqItemList[i].bb[4],reqItemList[i].bb[5] );
    RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST DEBUG: aisle: %f %f %f %f", reqItemList[i].aisle[0], reqItemList[i].aisle[1], reqItemList[i].aisle[2], reqItemList[i].aisle[3] );
    RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST DEBUG: %f", reqItemList[i].virtualID );
  }

  RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST DEBUG: start %f %f", start.translation[0], start.translation[1] );
  RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST DEBUG: end %f %f", end.translation[0], end.translation[1] );
  ///////// request the semantic navigation goals /////////
  bool resultdd = rvSeNav_DetermineGoals( senav_obj_ptr_, current_costmap, start, end, reqItemList );
  RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST DEBUG: after goal determination" );

  if( !resultdd )
  {
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "Failed to determine the goals!");

    if( current_costmap != nullptr)
    {
      delete []current_costmap->mapdata;
      current_costmap->mapdata = nullptr;

      delete []current_costmap;
      current_costmap = nullptr;
    }

    RCLCPP_INFO(rclcpp::get_logger(node_name_), "TEST LOG: TIME---END");
    return;
  }
  else
  {
    rvSeNav_GetResult(senav_obj_ptr_, item_list );

    // fill the result to the response
    response->item_num = item_list.size();
    for(unsigned int i = 0; i < item_list.size(); i++)
    {
       semantic_navigation_service_msgs::msg::ItemNav item_nav;
       item_nav.item_name = item_list[i].lable;

       RCLCPP_INFO(rclcpp::get_logger(node_name_), "lable is %s", item_nav.item_name.c_str());

       item_nav.item_pos.position.x = item_list[i].itemPos.translation[0];
       item_nav.item_pos.position.y = item_list[i].itemPos.translation[1];
       item_nav.item_pos.position.z = item_list[i].itemPos.translation[2];
       item_nav.item_pos.orientation.x = 0;
       item_nav.item_pos.orientation.y = 0;
       item_nav.item_pos.orientation.z = sin( item_list[i].itemPos.euler[2] / 2 );
       item_nav.item_pos.orientation.w = cos( item_list[i].itemPos.euler[2] / 2 );

       item_nav.nav_pos.position.x = item_list[i].navGoal.translation[0];
       item_nav.nav_pos.position.y = item_list[i].navGoal.translation[1];
       item_nav.nav_pos.position.z = item_list[i].navGoal.translation[2];
       item_nav.nav_pos.orientation.x = 0;
       item_nav.nav_pos.orientation.y = 0;
       item_nav.nav_pos.orientation.z = sin( item_list[i].navGoal.euler[2] / 2 );
       item_nav.nav_pos.orientation.w = cos( item_list[i].navGoal.euler[2] / 2 );

       for(unsigned int m = 0; m < item_list[i].path.size(); m++)
       {
          geometry_msgs::msg::Pose pathpoint;
          pathpoint.position.x = item_list[i].path[m].x * current_costmap->resolution + current_costmap->originx;
          pathpoint.position.y = item_list[i].path[m].y * current_costmap->resolution + current_costmap->originy;
          pathpoint.position.z = 0.0;

          item_nav.path.push_back(pathpoint);
       }

       response->nav_pos.push_back(item_nav);
    }
  }

  if( current_costmap != nullptr)
  {
    delete []current_costmap->mapdata;
    current_costmap->mapdata = nullptr;

    delete []current_costmap;
    current_costmap = nullptr;
  }

  RCLCPP_INFO(rclcpp::get_logger(node_name_), "TEST LOG: TIME---END");
}


void SemanticNavigationNode::costmap_callback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr &costmap_ptr)
{
  //RCLCPP_INFO(rclcpp::get_logger(node_name_), "Costmap is coming!");

  // check the costmap
  int32_t len = costmap_ptr->info.width * costmap_ptr->info.height;
  if(len <= 0)
  {
    RCLCPP_ERROR(rclcpp::get_logger(node_name_), "Invalid costmap as input!");
    return;
  }

  // save it to the local
  costmap_locker_.lock();
  costmap_.info.resolution = costmap_ptr->info.resolution;
  costmap_.info.origin.position.x = costmap_ptr->info.origin.position.x;
  costmap_.info.origin.position.y = costmap_ptr->info.origin.position.y;
  costmap_.info.origin.position.z = costmap_ptr->info.origin.position.z;
  costmap_.info.origin.orientation.w = costmap_ptr->info.origin.orientation.w;
  costmap_.info.height = costmap_ptr->info.height;
  costmap_.info.width = costmap_ptr->info.width;

  costmap_.data.resize(len);
  memcpy(&(costmap_.data[0]), &(costmap_ptr->data[0]), len * sizeof(char));
  costmap_locker_.unlock();
}

bool SemanticNavigationNode::covert_item_name( const std::vector<std::string> input, std::vector<std::string>& output_area, std::vector<std::string>& output_asile )
//bool SemanticNavigationNode::covert_item_name( const std::vector<std::string> input, std::vector<std::string>& output )
{
   if( input.size() <= 0 )
   {
      RCLCPP_INFO( rclcpp::get_logger( node_name_ ), "Empty input to covert_item_name and will return!" );
      return false;
   }

   for( unsigned int i = 0; i < input.size(); i++ )
   {
      output_area.push_back( input[i] + "_area" );
      output_asile.push_back( "aisle" );
   }

   return true;
}


bool SemanticNavigationNode::get_item_info( const std::vector<std::string> input_items, std::vector<ReqSeNavGoal>& reqItemList, rvPose6DYPRT & end )
{
   reqItemList.clear();

   if( input_items.size() <= 0 )
      return false;

   auto map_service_request = std::make_shared<map_service_interface::srv::MapQueryService::Request>();

   // get the item's bb and aisle
   std::vector<std::string> item_name_in_map;
   std::vector<std::string> item_alise;
   covert_item_name( input_items, item_name_in_map, item_alise );
   map_service_request->method = 1;
   map_service_request->item_num = input_items.size();
   map_service_request->item_list = item_name_in_map;
   map_service_request->item_place = item_alise;

   //DEBUG ONLY
   for( unsigned int i = 0; i < map_service_request->item_list.size(); i++ )
   {
      RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "The %dth item is %s %s", i, map_service_request->item_list[i].c_str(), map_service_request->item_place[i].c_str() );
   }

   // need to wait for the map service to be ready before doing the query work
   while( !map_query_service_client_->wait_for_service( 1s ) )
   {
      if( !rclcpp::ok() )
      {
         RCLCPP_ERROR( rclcpp::get_logger( this->node_name_ ), "Interrupted while waiting for the service. Exiting." );
         RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST LOG: TIME---END" );
         return false;
      }

      RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "Map service server not available, waiting again..." );
   }

   auto map_query_result = map_query_service_client_->async_send_request( map_service_request );
   if( rclcpp::spin_until_future_complete( node_, map_query_result ) == rclcpp::FutureReturnCode::SUCCESS )
   {
      RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "Successfully to get the result from map query service" );
   }
   else
   {
      RCLCPP_ERROR( rclcpp::get_logger( this->node_name_ ), "Failed to get the result from map query service" );
      RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST LOG: TIME---END" );
      return false;
   }

   // covert the result from map service for non ros
   auto map_service_response = map_query_result.get();
   //rv_ms::Node node;
   RCLCPP_INFO( rclcpp::get_logger(this->node_name_ ), "%ld areas are found", map_service_response->nodes1.label.size() );
   for(size_t nodeid = 0; nodeid < map_service_response->nodes1.label.size(); ++nodeid)
   {

      //reqItemList.clear();
      ReqSeNavGoal tmp;

      {
         rv_ms::Node node;
         node.layer = map_service_response->nodes1.layer[nodeid];
         node.label = map_service_response->nodes1.label[nodeid];
         map_service_interface::msg::Attributes attributes;
         attributes = map_service_response->nodes1.attributes[nodeid];
         std::list<rv_ms::Attribute> attributes_;
         for(size_t attriId = 0; attriId < attributes.description.size(); ++ attriId)
         {
            if( attributes.description[attriId] == "point" )
            {
               rv_ms::Attribute attribute;
               attribute.description = attributes.description[attriId];
               attribute.type = attributes.type[attriId];
               attribute.length = attributes.length[attriId];
               map_service_interface::msg::AttributeData dataint8;
               dataint8 = attributes.data[attriId];
               std::vector<int8_t> dataPre;
               for( size_t dataId = 0; dataId < dataint8.dataint8.size(); ++dataId )
               {
                  dataPre.push_back( dataint8.dataint8[dataId] );
               }
               attribute.data = dataPre;
               attributes_.push_back( attribute );
               std::vector<float> item_area;
               transforInt8toFloat( attribute.data, item_area, attribute.length );

               tmp.aisle[0] = item_area[0];
               tmp.aisle[1] = item_area[1];
               tmp.aisle[2] = item_area[2];
               tmp.aisle[3] = item_area[3];
            }
            else if( attributes.description[attriId] == "virtualId" )
            {
               rv_ms::Attribute attribute;
               attribute.description = attributes.description[attriId];
               attribute.type = attributes.type[attriId];
               attribute.length = attributes.length[attriId];
               map_service_interface::msg::AttributeData dataint8;
               dataint8 = attributes.data[attriId];
               std::vector<int8_t> dataPre;
               for( size_t dataId = 0; dataId < dataint8.dataint8.size(); ++dataId )
               {
                  dataPre.push_back( dataint8.dataint8[dataId] );
               }
               attribute.data = dataPre;
               attributes_.push_back( attribute );
               std::vector<float> item_id;
               transforInt8toFloat( attribute.data, item_id, attribute.length );

               tmp.virtualID = (unsigned int)item_id[0];
            }

         }
         node.attributes = attributes_;
      }

      {
         rv_ms::Node node;
         node.layer = map_service_response->nodes2.layer[nodeid];
         node.label = map_service_response->nodes2.label[nodeid];
         map_service_interface::msg::Attributes attributes;
         attributes = map_service_response->nodes2.attributes[nodeid];
         std::list<rv_ms::Attribute> attributes_;
         for(size_t attriId = 0; attriId < attributes.description.size(); ++ attriId)
         {
            rv_ms::Attribute attribute;
            attribute.description = attributes.description[attriId];
            attribute.type = attributes.type[attriId];
            attribute.length = attributes.length[attriId];
            map_service_interface::msg::AttributeData dataint8;
            dataint8 = attributes.data[attriId];
            std::vector<int8_t> dataPre;
            for(size_t dataId = 0;dataId<dataint8.dataint8.size(); ++ dataId)
            {
               dataPre.push_back(dataint8.dataint8[dataId]);
            }
            attribute.data = dataPre;
            attributes_.push_back(attribute);
            std::vector<float> item_area;
            transforInt8toFloat(attribute.data, item_area, attribute.length); 

            std::string name = node.label.c_str();
            int k = name.find( "_area" );
            tmp.lable = name.substr( 0, k );
            tmp.bb[0] = item_area[0];
            tmp.bb[1] = item_area[1];
            tmp.bb[2] = item_area[2];
            tmp.bb[3] = item_area[3];
            tmp.bb[4] = item_area[4];
            tmp.bb[5] = item_area[5];
         }

         node.attributes = attributes_;
      } 

      RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST LOG: ailse: %f %f %f %f\n ", tmp.aisle[0], tmp.aisle[1], tmp.aisle[2], tmp.aisle[3] );
      RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST LOG: bb: %f %f %f %f %f %f\n ", tmp.bb[0], tmp.bb[1], tmp.bb[2], tmp.bb[3], tmp.bb[4], tmp.bb[5] );
      reqItemList.push_back( tmp );
   }   

   // get the counter's information
   bool isEndFound = false;
   //rvPose6DYPRT end;  
   map_service_request->method = 0;
   map_service_request->item_num = 1;
   map_service_request->item_list.clear();
   map_service_request->item_list.push_back("counter");

   //DEBUG ONLY
   for( unsigned int i = 0; i < map_service_request->item_list.size(); i++ )
   {
      RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "The %dth item is %s", i, map_service_request->item_list[i].c_str() );
   }
    
   RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST DEBUG: before calling the map service" );

   // need to wait for the map service to be ready before doing the query work
   while( !map_query_service_client_->wait_for_service( 1s ) )
   {
      if( !rclcpp::ok() )
      {
         RCLCPP_ERROR( rclcpp::get_logger( this->node_name_ ), "Interrupted while waiting for the service. Exiting." );
         RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST LOG: TIME---END" );
         return false;
      }

      RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "Map service server not available, waiting again..." );
   }

   map_query_result = map_query_service_client_->async_send_request( map_service_request );
   if( rclcpp::spin_until_future_complete( node_, map_query_result ) == rclcpp::FutureReturnCode::SUCCESS )
   {
      RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "Successfully to get the result from map query service" );
   }
   else
   {
      RCLCPP_ERROR( rclcpp::get_logger( this->node_name_ ), "Failed to get the result from map query service" );
      RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST LOG: TIME---END" );
      return false;
   }

   // covert the result from map service for non ros  
   map_service_response = map_query_result.get();
   //rv_ms::Node node;
   RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "%ld areas are found", map_service_response->nodes1.nodeid.size() );
   for( size_t nodeid = 0; nodeid < map_service_response->nodes1.nodeid.size(); ++nodeid )
   {
      rv_ms::Node node;
      node.layer = map_service_response->nodes1.layer[nodeid];
      node.label = map_service_response->nodes1.label[nodeid];
      uint64_t id = map_service_response->nodes1.nodeid[nodeid];
      map_service_interface::msg::Attributes attributes;
      attributes = map_service_response->nodes1.attributes[nodeid];
      std::list<rv_ms::Attribute> attributes_;
      for( size_t attriId = 0; attriId < attributes.description.size(); ++attriId )
      {
         rv_ms::Attribute attribute;
         attribute.description = attributes.description[attriId];
         attribute.type = attributes.type[attriId];
         attribute.length = attributes.length[attriId];
         map_service_interface::msg::AttributeData dataint8;
         dataint8 = attributes.data[attriId];
         std::vector<int8_t> dataPre;

         for( size_t dataId = 0; dataId < dataint8.dataint8.size(); ++dataId )
         {
            dataPre.push_back( dataint8.dataint8[dataId] );
         }

         attribute.data = dataPre;
         attributes_.push_back( attribute );
         std::vector<float> item_area;
         transforInt8toFloat( attribute.data, item_area, attribute.length );

         if( node.label.compare( "counter" ) == 0 ) // counter
         {
            end.translation[0] = item_area[0];
            end.translation[1] = item_area[1];
            end.translation[2] = item_area[2];
            RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST LOG: counter is located at %f %f %f\n ", end.translation[0], end.translation[1], end.translation[2] );

            isEndFound = true;
         } 
      }

      node.attributes = attributes_;
   }

   RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST DEBUG: after getting the map service" );

   if( !isEndFound )
   {
      RCLCPP_ERROR( rclcpp::get_logger( this->node_name_ ), "Failed to get the counter from map service" );
      RCLCPP_INFO( rclcpp::get_logger( this->node_name_ ), "TEST LOG: TIME---END" );
      return false;
   }

   return true;
}
