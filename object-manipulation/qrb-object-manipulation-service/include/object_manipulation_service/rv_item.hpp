// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef _RV_PRODUCT_ITEM_HPP_
#define _RV_PRODUCT_ITEM_HPP_

#include <vector>
#include <string>
#include <unordered_map>
#include <unordered_set>


namespace rv_prod
{

enum ItemShape
{
    UNDEFINED = 0,
    CYLINDER = 1,
    CUBE = 2,
};

struct ProductItem
{
    std::string label;
    ItemShape shape;
    float height;
    float length;
    float width;
    float diameter;
    
    ProductItem();
    ProductItem(const std::string& label);
    ProductItem(const std::string& label, ItemShape sh, float height, float length, float width);
    ProductItem(const std::string& label, ItemShape sh, float height, float diameter);
    std::string toStr();
};


class ProductTable
{
public:
    ProductTable();
    ~ProductTable();
    bool loadYaml(const std::string& file_path);
    bool dumpYaml(const std::string& file_path);
    void printAll();
    int size();

    bool addItem(const ProductItem& it);
    bool delItem(const std::string& label);
    bool modifyItem(const std::string& label, const ProductItem& it);
    bool getItem(const std::string& label, ProductItem& it);

private:
    static std::unordered_set<std::string> label_set;
    std::unordered_map<std::string, ProductItem> item_map;
};

}
#endif