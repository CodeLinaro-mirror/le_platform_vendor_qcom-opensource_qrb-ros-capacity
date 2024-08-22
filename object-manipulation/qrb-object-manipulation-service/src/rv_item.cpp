// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "object_manipulation_service/rv_item.hpp"
#include <yaml-cpp/yaml.h>

#include <fstream>
#include <sstream>
#include <iostream>
#include <cstdlib>
#include <cstdio>


namespace rv_prod
{

ProductItem::ProductItem()
{
    this->label = "";
    this->shape = ItemShape::UNDEFINED;
    this->height = 0;
    this->length = 0;
    this->width = 0;
    this->diameter = 0;
}

ProductItem::ProductItem(const std::string& label)
{
    this->label = label; // set.
    this->shape = ItemShape::UNDEFINED;
    this->height = 0;
    this->length = 0;
    this->width = 0;
    this->diameter = 0;
}

ProductItem::ProductItem(const std::string& label, ItemShape sh, float height, float length, float width)
{
    if( sh== ItemShape::CUBE)
    {
        this->label = label;
        this->shape = sh;
        this->height = height;
        this->length = length;
        this->width = width;
        this->diameter = 0; 
    }
    else
    {
        ProductItem(label);
    }

}

ProductItem::ProductItem(const std::string& label, ItemShape sh, float height, float diameter)
{
    if( sh== ItemShape::CYLINDER)
    {
        this->label = label;
        this->shape = sh;
        this->height = height;
        this->length = 0;
        this->width = 0;
        this->diameter = diameter; 
    }
    else
    {
        ProductItem(label);
    }
}

std::string ProductItem::toStr()
{
    std::stringstream ss;
    std::string sh1;
    if( shape== rv_prod::CYLINDER)  sh1 = "CYLI";
    else if( shape== rv_prod::CUBE) sh1 = "CUBE";
    else sh1 = "UNDE";

    ss << label << "," << sh1 << "," << height << ", ";
    ss << length << "," << width << "," << diameter;
    return ss.str();
    
}
//////////////////////////////////////////////////////////////

static YAML::Node item2Yaml(const ProductItem& t) {
    YAML::Node node;
    node["label"] = t.label;
    node["shape"] = static_cast<int>(t.shape);
    node["height"] = t.height;
    node["length"] = t.length;
    node["width"] = t.width;
    node["diameter"] = t.diameter;
    return node;
}


static ProductItem yaml2Item(const YAML::Node& node) {
    ProductItem t;
    int sh = node["shape"].as<int>();
    t.label = node["label"].as<std::string>();
    t.height = node["height"].as<float>();
    t.length = node["length"].as<float>();
    t.width = node["width"].as<float>();
    t.diameter = node["diameter"].as<float>();

    switch (sh) {
        case 1:
            t.shape = rv_prod::CYLINDER;
            break;
        case 2:
            t.shape = rv_prod::CUBE;
            break;
        default:
            t.shape = rv_prod::UNDEFINED;
            break;
    }
    return t;
}



//////////////////////////////////////////////////////////////
std::unordered_set<std::string> ProductTable::label_set = {
    "apple pie",        // 1
    "banana milk",      // 2
    "beer",             // 3
    "candy",            // 4
    "chocolate cookies",// 5
    "coconut water",    // 6
    "coffee",           // 7
    "cola",             // 8
    "cracker",          // 9
    "energy drink",     // 10
    "green tea",        // 11
    "gum",              // 12
    "honey",            // 13
    "iced tea",         // 14
    "ketchup",          // 15
    "milk",             // 16
    "mixed juice",      // 17
    "mixed nuts",       // 18
    "muesli",           // 19 
    "orange juice",     // 20
    "popcorn",          // 21
    "potato chips",     // 22
    "purified water",   // 23
    "red wine",         // 24
    "salad dressing",   // 25
    "salami",           // 26
    "sausage",          // 27
    "soda water",       // 28
    "toaster pastry",   // 29
    "waffle",           // 30
    "whiskey",          // 31
    "yogurt",           // 32
};

ProductTable::ProductTable()
{

}

ProductTable::~ProductTable()
{

}

bool ProductTable::loadYaml(const std::string& yaml_path) {
    std::ifstream fin(yaml_path.c_str());
    if (!fin.is_open()) {
        std::cerr << "Not found the file " << yaml_path << std::endl;
        return false;
    }

    YAML::Node doc = YAML::Load(fin);
    for(YAML::const_iterator it = doc["product_table"].begin(); it != doc["product_table"].end(); ++it) 
    {
        ProductItem t = yaml2Item(*it);
        if (label_set.count(t.label) == 0) continue;

        item_map[t.label] = t;
    }
    return true;
}

bool ProductTable::dumpYaml(const std::string& yaml_path) {
    std::ofstream fout(yaml_path.c_str());
    if (!fout.is_open()) {
        std::cerr << "Couldn't create the file " << yaml_path << std::endl;
        return false;
    }

    YAML::Emitter out;
    out << YAML::BeginMap;
    out << YAML::Key << "product_table";
    out << YAML::Value << YAML::BeginSeq;
    for (const auto& pair : item_map) {
        out << item2Yaml(pair.second);
    }
    out << YAML::EndSeq;
    out << YAML::EndMap;

    fout << out.c_str();
    fout.close();
    return true;
}

void ProductTable::printAll()
{
    printf("------ table size %d--------\n", size());
    std::cout << "label, shape, height, lenght, width, diameter"<< std::endl;
    std::unordered_map<std::string, ProductItem>::iterator p;
    for(p= item_map.begin(); p!=item_map.end(); p++)
    {
        std::cout << (p->second.toStr()) << std::endl;
    }
}

int ProductTable::size()
{
    return item_map.size();
}

bool ProductTable::addItem(const ProductItem& it)
{
    if( label_set.count(it.label)==0)
    {
        // printf("Item label must be label_set. Please update your item label.\n"); 
        return false;
    }
    else{
        if( item_map.count( it.label)==0) item_map.insert({it.label, it});
        else item_map[it.label] = it;
        return true;
    }
}

bool ProductTable::delItem(const std::string& label)
{
    if( item_map.count( label)!=0)
    {
        item_map.erase( label);
    }
    return true;
}

bool ProductTable::modifyItem(const std::string& label, const ProductItem& it)
{
    if( label_set.count(label)==0)
    {
        // printf("Couldn't modify illegal item. Please check item label.\n");
        return false;
    }

    if( item_map.count( label)==0)
    {
        // printf("No item with label %s. Please check it.\n", label.c_str());
        return false;
    }
    else{
        item_map[label] = it;
        return true;
    }
}

bool ProductTable::getItem(const std::string& label, ProductItem& it)
{
    if( item_map.count( label)==0)
    {
        // printf("Not item with label %s\n", label.c_str());
        return false;
    }
    it = item_map[label];
    return true;
}




} // namespace rv_prod