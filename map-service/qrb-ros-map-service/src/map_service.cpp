//Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
//SPDX-License-Identifier: BSD-3-Clause-Clear
#include "map_service/map_service.hpp"
#include <functional>
#include <memory>
#include <list>
#include <vector>
#include <filesystem>

MapServiceNode::MapServiceNode(std::string node_name) 
  : Node(node_name), inited_(false), node_name_(node_name), obj_layer_(2)
{
  this->declare_parameter("semantic_map_path", "./semantic_map.json");
  this->declare_parameter("save_path", "./semantic_map.json");
  this->declare_parameter("add_object_threshold", 0.15);
  this->declare_parameter("delete_object_threshold", 0.05);


  map_file_path_ = this->get_parameter("semantic_map_path").as_string();
  RCLCPP_INFO(rclcpp::get_logger(node_name_), "Loading semantic map from %s", map_file_path_.c_str());
  if(!std::filesystem::exists(map_file_path_))
  {
    RCLCPP_ERROR(rclcpp::get_logger(node_name_), "Semantic map path is invalid");
    return;
  }

  save_map_path_ = this->get_parameter("save_path").as_string();
  if(save_map_path_ == "") // if save map path is empty, use map_file_path_
    save_map_path_ = map_file_path_;
  RCLCPP_INFO(rclcpp::get_logger(node_name_), "Will save semantic map to %s", save_map_path_.c_str());

  add_thresh_ = this->get_parameter("add_object_threshold").as_double();
  RCLCPP_INFO(rclcpp::get_logger(node_name_), "add threshhold is %f", add_thresh_);
  if(add_thresh_<0.0)
  {
    RCLCPP_ERROR(rclcpp::get_logger(node_name_), "Invalid add threshhold %f", add_thresh_);
    return;
  }

  delete_thresh_ = this->get_parameter("delete_object_threshold").as_double();
  RCLCPP_INFO(rclcpp::get_logger(node_name_), "Delete threshhold is %f", delete_thresh_);
  if(delete_thresh_<0.0)
  {
    RCLCPP_ERROR(rclcpp::get_logger(node_name_), "Invalid delete threshhold %f", delete_thresh_);
    return;
  }

  map_srv_ = rv_ms::CreateMapService(add_thresh_, delete_thresh_);

  if(map_srv_!=nullptr)
  {
    inited_ = true;
  }

  if(map_file_path_.empty())
  {
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "Semantic map file path is empty");
  }
  else
  {
    bool ret = map_srv_->loadMap(map_file_path_);
    if(!ret)
    {
      RCLCPP_ERROR(rclcpp::get_logger(node_name_), "Failed to load semantic map from %s", map_file_path_.c_str());
      return;
    }
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "Loaded semantic map from %s", map_file_path_.c_str());
  }

  query_service_ = this->create_service<map_service_interface::srv::MapQueryService>("/semantic_map_service/map_query_service", std::bind(&MapServiceNode::query, this, std::placeholders::_1, std::placeholders::_2));
  update_service_ = this->create_service<map_service_interface::srv::MapUpdateService>("/semantic_map_service/map_update_service", std::bind(&MapServiceNode::update, this, std::placeholders::_1, std::placeholders::_2));

  RCLCPP_INFO(rclcpp::get_logger(node_name_), "Semantic Map Service is ready.");
}

MapServiceNode::~MapServiceNode()
{
  // map_srv_->saveMap(map_file_path_);
  inited_ = false;
}

void MapServiceNode::query(const std::shared_ptr<map_service_interface::srv::MapQueryService::Request> request,
          std::shared_ptr<map_service_interface::srv::MapQueryService::Response>      response)
{
  RCLCPP_INFO(rclcpp::get_logger(node_name_), "Incoming request: search %d items using method %d",
                request->item_num, request->method);
  if(!inited_)
  {
    RCLCPP_ERROR(rclcpp::get_logger(node_name_), "Semantic map service is not initialized!");
    return;
  }

  //save current time for performance profiling
  auto start_time_seconds = rclcpp::Clock{}.now().seconds();

  if(request->method > 1)
  {
    RCLCPP_ERROR(rclcpp::get_logger(node_name_), "We only support method 0 and 1 in current stage");
    return;
  }

  if(request->item_num < 1)
  {
    RCLCPP_ERROR(rclcpp::get_logger(node_name_), "No valid item number");
    return;
  }
  response->method = request->method;

  if(request->item_num == 1 && request->item_list[0] == "*" && request->method == 0)
  {
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "Semantic map service, query all nodes");
    std::unordered_map<rv_ms::NodeId, rv_ms::Node> nodes;
    bool queryM = map_srv_->queryNode(request->item_list[0], request->item_list[0], nodes);
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "map_service: get %d nodes, query status %d", nodes.size(), queryM);

    if( nodes.size() == 0 || queryM == false)
    {
      response->item_found.push_back(false);
      return;
    }
    response->item_found.push_back(true);
    for(auto it = nodes.begin(); it != nodes.end(); ++it)
    {
      response->nodes1.nodeid.push_back(it->first);
      response->nodes1.label.push_back(it->second.label);
      response->nodes1.layer.push_back(it->second.layer);
      map_service_interface::msg::Attributes attributes;
      for(auto attriIt = it->second.attributes.begin(); attriIt != it->second.attributes.end(); ++attriIt)
      {
          map_service_interface::msg::AttributeData dataint8;
          for(auto dataId = 0; dataId < attriIt->data.size(); ++dataId)
          { 
            dataint8.dataint8.push_back(attriIt->data[dataId]);
          }
          attributes.description.push_back(attriIt->description);
          attributes.type.push_back(attriIt->type);
          attributes.length.push_back(attriIt->length);
          attributes.data.push_back(dataint8);
      }
      response->nodes1.attributes.push_back(attributes);
    }
  }

  if(request->item_num > 0 && request->item_list.size() == request->item_num && request->method == 0 && request->item_list[0] != "*")
  {
    std::unordered_map<rv_ms::NodeId, rv_ms::Node> nodes;
    for(auto item_id = 0; item_id < request->item_list.size(); ++item_id)
    {
      RCLCPP_INFO(rclcpp::get_logger(node_name_), "Query %s", request->item_list[item_id].c_str());
      std::unordered_map<rv_ms::NodeId, rv_ms::Node> nodesPre;
      bool queryM = map_srv_->queryNode(request->item_list[item_id], "*", nodesPre);
      RCLCPP_INFO(rclcpp::get_logger(node_name_), "map_service: get %d nodes, query status %d", nodesPre.size(), queryM);

      if( nodesPre.size() == 0 || queryM == false)
      {
        response->item_found.push_back(false);
        RCLCPP_INFO(rclcpp::get_logger(node_name_), "Not found");
        continue;
      }
      RCLCPP_INFO(rclcpp::get_logger(node_name_), "Found");
      nodes.insert(nodesPre.begin(), nodesPre.end());
      response->item_found.push_back(true);
    }
    for(auto it = nodes.begin(); it != nodes.end(); ++it)
    {
      RCLCPP_INFO(rclcpp::get_logger(node_name_), "nodeid %d label %s layer %d", it->first, it->second.label.c_str(), it->second.layer);
      response->nodes1.nodeid.push_back(it->first);
      response->nodes1.label.push_back(it->second.label);
      response->nodes1.layer.push_back(it->second.layer);
      map_service_interface::msg::Attributes attributes;
      for(auto attriIt = it->second.attributes.begin(); attriIt != it->second.attributes.end(); ++attriIt)
      {
          map_service_interface::msg::AttributeData dataint8;
          for(auto dataId = 0; dataId < attriIt->data.size(); ++dataId)
          {
            dataint8.dataint8.push_back(attriIt->data[dataId]);
          }
          attributes.description.push_back(attriIt->description);
          attributes.type.push_back(attriIt->type);
          attributes.length.push_back(attriIt->length);
          attributes.data.push_back(dataint8);
      }
      response->nodes1.attributes.push_back(attributes);
    }
  }

  if(request->method == 1 && request->item_num == 1  && request->item_place.size() == 1 && request->item_place[0] == "*")
  {
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "query all edges");
    std::unordered_map<rv_ms::NodeId, std::unordered_map<rv_ms::NodeId, rv_ms::Edge>> edges;
    map_srv_->queryAllEdge(edges);
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "map_service: get %ld edges\n", edges.size());
    if( edges.size() == 0)
      return;
    for(auto it = edges.begin(); it != edges.end(); ++it)
    {
      for(auto it1 = it->second.begin(); it1 != it->second.end(); ++it1)
      {
          response->edges.start.push_back(it->first);
          response->edges.end.push_back(it1->first);
          map_service_interface::msg::Attributes attributes;
          for(auto attriIt = it1->second.attributes.begin(); attriIt != it1->second.attributes.end(); ++attriIt)
          {
              map_service_interface::msg::AttributeData dataint8;
              for(auto dataId = 0; dataId < attriIt->data.size(); ++dataId)
              { 
                dataint8.dataint8.push_back(attriIt->data[dataId]);
              }
              attributes.description.push_back(attriIt->description);
              attributes.type.push_back(attriIt->type);
              attributes.length.push_back(attriIt->length);
              attributes.data.push_back(dataint8);
          }
          response->edges.attributes.push_back(attributes);
      }
    }
  }

  if( (request->method == 1) && request->item_num > 0 && request->item_place.size() == request->item_num && request->item_num == request->item_list.size() && 
          request->item_place[0] != "*" )
  {
    std::vector<std::pair<rv_ms::Node, rv_ms::Node>> edges;
    std::vector<std::string> item_place, item_list;
    for(size_t i = 0; i < request->item_place.size(); ++i)
    {
        item_place.push_back(request->item_place[i]);
        item_list.push_back(request->item_list[i]);
    }
    bool queryM = map_srv_->queryEdge(item_place, item_list, edges);
    if( edges.size() == 0 || queryM == false)
      return;
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "edges number is %ld", edges.size());
    for(size_t edgeId = 0; edgeId < edges.size(); ++edgeId)
    {
      auto nodes = edges[edgeId].first;
      //response->nodes1.nodeid.push_back(nodes->first);
      response->nodes1.label.push_back(nodes.label);
      response->nodes1.layer.push_back(nodes.layer);
      map_service_interface::msg::Attributes attributes;
      for(auto attriIt = nodes.attributes.begin(); attriIt != nodes.attributes.end(); ++attriIt)
      {
          map_service_interface::msg::AttributeData dataint8;
          for(auto dataId = 0; dataId < attriIt->data.size(); ++dataId)
          { 
            dataint8.dataint8.push_back(attriIt->data[dataId]);
          }
          attributes.description.push_back(attriIt->description);
          attributes.type.push_back(attriIt->type);
          attributes.length.push_back(attriIt->length);
          attributes.data.push_back(dataint8);
      }
      response->nodes1.attributes.push_back(attributes);

      auto nodes1 = edges[edgeId].second;
      //response->nodes2.nodeit.push_back(nodes1->first);
      response->nodes2.label.push_back(nodes1.label);
      response->nodes2.layer.push_back(nodes1.layer);
      map_service_interface::msg::Attributes attributes1;
      for(auto attriIt = nodes1.attributes.begin(); attriIt != nodes1.attributes.end(); ++attriIt)
      {
          map_service_interface::msg::AttributeData dataint8;
          for(auto dataId = 0; dataId < attriIt->data.size(); ++dataId)
          { 
            dataint8.dataint8.push_back(attriIt->data[dataId]);
          }
          attributes1.description.push_back(attriIt->description);
          attributes1.type.push_back(attriIt->type);
          attributes1.length.push_back(attriIt->length);
          attributes1.data.push_back(dataint8);
      }
      response->nodes2.attributes.push_back(attributes1);
    }
  }

  //save current time for performance profiling
  auto end_time_seconds = rclcpp::Clock{}.now().seconds();
  RCLCPP_INFO(rclcpp::get_logger(node_name_), "Map Service query takes %lf seconds", end_time_seconds - start_time_seconds);
}

void MapServiceNode::update(const std::shared_ptr<map_service_interface::srv::MapUpdateService::Request> request,
          std::shared_ptr<map_service_interface::srv::MapUpdateService::Response>      response)
{
  //save current time for performance profiling
  auto start_time_seconds = rclcpp::Clock{}.now().seconds();

  RCLCPP_INFO(rclcpp::get_logger(node_name_), "update operation is: %d, object number is: %d",
                request->operation, request->item_num);
  if(!inited_)
  {
    RCLCPP_ERROR(rclcpp::get_logger(node_name_), "Semantic map service is not initialized!");
    return;
  }

  bool ret;

  response->operation = request->operation;

  //Add objects
  if(request->operation == 0)
  {
    size_t count = 0;
    for (int i=0; i<request->item_num; i++)
    {
      if(request->quantity_list.empty())
      {
        RCLCPP_INFO(rclcpp::get_logger(node_name_), "Semantic map service, request attribute quantity list is empty");
        response->results.push_back(false);
        break;
      }

      if(request->nodes.attributes[i].description.empty())
      {
        RCLCPP_INFO(rclcpp::get_logger(node_name_), "Semantic map service, request description attribute list is empty");
        response->results.push_back(false);
        break;
      }

      if(request->nodes.attributes[i].type.empty())
      {
        RCLCPP_INFO(rclcpp::get_logger(node_name_), "Semantic map service, request type attribute list is empty");
        response->results.push_back(false);
        break;
      }

      if(request->nodes.attributes[i].length.empty())
      {
        RCLCPP_INFO(rclcpp::get_logger(node_name_), "Semantic map service, request length attribute list is empty");
        response->results.push_back(false);
        break;
      }

      if(request->nodes.layer.empty())
      {
        RCLCPP_INFO(rclcpp::get_logger(node_name_), "Semantic map service, request layer attribute list is empty");
        response->results.push_back(false);
        break;
      }

      if(request->nodes.label.empty())
      {
        RCLCPP_INFO(rclcpp::get_logger(node_name_), "Semantic map service, request label attribute list is empty");
        response->results.push_back(false);
        break;
      }

      //RCLCPP_INFO(rclcpp::get_logger(node_name_), "update %d %s", request->quantity_list[i], request->item_list[i].c_str());
      RCLCPP_INFO(rclcpp::get_logger(node_name_), "add object %s", request->nodes.label[i].c_str());
      std::list<rv_ms::Attribute> attributes;
      for(auto attriId = 0; attriId < request->nodes.attributes[i].description.size(); ++attriId)
      {
        rv_ms::Attribute attribute;
        attribute.description = request->nodes.attributes[i].description[attriId];
        attribute.type = request->nodes.attributes[i].type[attriId];
        attribute.length = request->nodes.attributes[i].length[attriId];
        std::vector<int8_t> dataint8;
        for(auto dataId = 0; dataId < request->nodes.attributes[i].data[attriId].dataint8.size(); ++dataId)
        { 
          dataint8.push_back(request->nodes.attributes[i].data[attriId].dataint8[dataId]);
        }
        attribute.data = dataint8;
        attributes.push_back(attribute);
      }
      ret = map_srv_->addNode(request->nodes.layer[i], request->nodes.label[i], attributes);
      if(!ret)
            RCLCPP_INFO(rclcpp::get_logger(node_name_), "add object %s  failed", request->nodes.label[i].c_str());
      else
            RCLCPP_INFO(rclcpp::get_logger(node_name_), "add object %s  succeeded", request->nodes.label[i].c_str());
      response->results.push_back(ret);
    }
    //save current time for addition performance profiling
    auto end_time_seconds = rclcpp::Clock{}.now().seconds();
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "Map Service addition takes %lf seconds", end_time_seconds - start_time_seconds);
  }
  else if(request->operation == 1)    //delete objects
  {
    size_t count = 0;
    for (int i=0; i<request->item_num; i++)
    {
       if(request->quantity_list.empty())
      {
        RCLCPP_INFO(rclcpp::get_logger(node_name_), "Semantic map service, request attribute quantity list is empty");
        response->results.push_back(false);
        break;
      }

      if(request->nodes.attributes[i].description.empty())
      {
        RCLCPP_INFO(rclcpp::get_logger(node_name_), "Semantic map service, request description attribute list is empty");
        response->results.push_back(false);
        break;
      }

      if(request->nodes.attributes[i].type.empty())
      {
        RCLCPP_INFO(rclcpp::get_logger(node_name_), "Semantic map service, request type attribute list is empty");
        response->results.push_back(false);
        break;
      }

      if(request->nodes.attributes[i].length.empty())
      {
        RCLCPP_INFO(rclcpp::get_logger(node_name_), "Semantic map service, request length attribute list is empty");
        response->results.push_back(false);
        break;
      }

      if(request->nodes.layer.empty())
      {
        RCLCPP_INFO(rclcpp::get_logger(node_name_), "Semantic map service, request layer attribute list is empty");
        response->results.push_back(false);
        break;
      }

      if(request->nodes.label.empty())
      {
        RCLCPP_INFO(rclcpp::get_logger(node_name_), "Semantic map service, request label attribute list is empty");
        response->results.push_back(false);
        break;
      }


      //RCLCPP_INFO(rclcpp::get_logger(node_name_), "update %d %s", request->quantity_list[i], request->item_list[i].c_str());
      RCLCPP_INFO(rclcpp::get_logger(node_name_), "delete object %s", request->nodes.label[i].c_str());
      std::list<rv_ms::Attribute> attributes;
      for(auto attriId = 0; attriId < request->nodes.attributes[i].description.size(); ++attriId)
      {
        rv_ms::Attribute attribute;
        attribute.description = request->nodes.attributes[i].description[attriId];
        attribute.type = request->nodes.attributes[i].type[attriId];
        attribute.length = request->nodes.attributes[i].length[attriId];
        std::vector<int8_t> dataint8;
        for(auto dataId = 0; dataId < request->nodes.attributes[i].data[attriId].dataint8.size(); ++dataId)
        { 
          dataint8.push_back(request->nodes.attributes[i].data[attriId].dataint8[dataId]);
        }
        attribute.data = dataint8;
        attributes.push_back(attribute);
      }
      ret = map_srv_->deleteNode(request->nodes.label[i], attributes);
      if(!ret)
            RCLCPP_INFO(rclcpp::get_logger(node_name_), "delete object %s  failed", request->nodes.label[i].c_str());
      else
            RCLCPP_INFO(rclcpp::get_logger(node_name_), "delete object %s  succeeded", request->nodes.label[i].c_str());
      response->results.push_back(ret);
    }
    //save current time for delete performance profiling
    auto end_time_seconds = rclcpp::Clock{}.now().seconds();
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "Map Service delete takes %lf seconds", end_time_seconds - start_time_seconds);
  }
  else if(request->operation == 2)    //save map
  {
    bool ret = map_srv_->saveMap(save_map_path_);
    if(ret)
    {
      RCLCPP_INFO(rclcpp::get_logger(node_name_), "Map is saved");
    }
    else
    {
      RCLCPP_ERROR(rclcpp::get_logger(node_name_), "Failed to save the map");
    }
    response->results.push_back(ret);

    //save current time for map saving performance profiling
    auto end_time_seconds = rclcpp::Clock{}.now().seconds();
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "Map Service map saving takes %lf seconds", end_time_seconds - start_time_seconds);
  }
  else if(request->operation == 3)    //add nodes from mapping
  {
    map_srv_->clearNodes();
    for(size_t nodeId = 0; nodeId < request->nodes.nodeid.size(); ++nodeId)
    {
       rv_ms::NodeId nodeUId = request->nodes.nodeid[nodeId];
       rv_ms::Node node;
       node.layer = request->nodes.layer[nodeId];
       node.label = request->nodes.label[nodeId];
       for(auto attriId = 0; attriId < request->nodes.attributes[nodeId].description.size(); ++attriId)
       {
          rv_ms::Attribute attribute;
          attribute.description = request->nodes.attributes[nodeId].description[attriId];
          attribute.type = request->nodes.attributes[nodeId].type[attriId];
          attribute.length = request->nodes.attributes[nodeId].length[attriId];
          std::vector<int8_t> data;
          for(size_t dataId = 0; dataId < request->nodes.attributes[nodeId].data[attriId].dataint8.size(); ++dataId)
          {
             data.push_back(request->nodes.attributes[nodeId].data[attriId].dataint8[dataId]);
          }
          attribute.data = data;
          node.attributes.push_back(attribute);
       }
       map_srv_->addNode(nodeUId, node);
    }
    response->operation = 3;
    auto end_time_seconds = rclcpp::Clock{}.now().seconds();
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "Map Service map adding node from map takes %lf seconds", end_time_seconds - start_time_seconds);
  }
  else if(request->operation == 4)    //add edges from mapping
  {
    for(size_t edgeId = 0; edgeId < request->edges.start.size(); ++edgeId)
    {
       NodeId start = request->edges.start[edgeId];
       NodeId end = request->edges.end[edgeId];
       rv_ms::Edge edge;
       for(auto attriId = 0; attriId < request->edges.attributes[edgeId].description.size(); ++attriId)
       {
          rv_ms::Attribute attribute;
          attribute.description = request->edges.attributes[edgeId].description[attriId];
          attribute.type = request->edges.attributes[edgeId].type[attriId];
          attribute.length = request->edges.attributes[edgeId].length[attriId];
          std::vector<int8_t> data;
          for(size_t dataId = 0; dataId < request->edges.attributes[edgeId].data[attriId].dataint8.size(); ++dataId)
          {
             data.push_back(request->edges.attributes[edgeId].data[attriId].dataint8[dataId]);
          }
          attribute.data = data;
          edge.attributes.push_back(attribute);
       }
       map_srv_->addEdge(start, end, edge);
    }
    auto end_time_seconds = rclcpp::Clock{}.now().seconds();
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "Map Service map adding edge from map takes %lf seconds", end_time_seconds - start_time_seconds);
  }
}
