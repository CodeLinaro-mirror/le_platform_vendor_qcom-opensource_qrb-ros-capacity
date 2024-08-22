// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "object_manipulation_service/rv_item.hpp"
#include <yaml-cpp/yaml.h>

#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <vector>
#include <string>
#include <ament_index_cpp/get_package_share_directory.hpp>


void genProductTable(std::string save_path)
{
    std::vector<rv_prod::ProductItem> vec;
    rv_prod::ProductTable pt;
    pt.addItem(rv_prod::ProductItem("apple pie", rv_prod::CUBE, 0.12, 0.06, 0.06));  // cube.
    pt.addItem(rv_prod::ProductItem("banana milk", rv_prod::CYLINDER, 0.14, 0.059));
    pt.addItem(rv_prod::ProductItem("beer",rv_prod::CYLINDER, 0.147, 0.057));
    pt.addItem(rv_prod::ProductItem("candy", rv_prod::CUBE, 0.15, 0.06, 0.06)); // cube
    pt.addItem(rv_prod::ProductItem("chocolate cookies", rv_prod::CUBE, 0.15, 0.06, 0.06)); // cube

    pt.addItem(rv_prod::ProductItem("coconut water",rv_prod::CYLINDER, 0.115, 0.065));
    pt.addItem(rv_prod::ProductItem("coffee",rv_prod::CYLINDER, 0.14, 0.059));
    pt.addItem(rv_prod::ProductItem("cola",rv_prod::CYLINDER, 0.167, 0.068));
    pt.addItem(rv_prod::ProductItem("cracker", rv_prod::CUBE, 0.12, 0.06, 0.06));  // cube.
    pt.addItem(rv_prod::ProductItem("energy drink",rv_prod::CYLINDER, 0.146, 0.057));

    pt.addItem(rv_prod::ProductItem("green tea",rv_prod::CYLINDER, 0.167, 0.065));
    pt.addItem(rv_prod::ProductItem("gum", rv_prod::CUBE, 0.15, 0.06, 0.06));  // cube
    pt.addItem(rv_prod::ProductItem("honey",rv_prod::CYLINDER, 0.185, 0.049));
    pt.addItem(rv_prod::ProductItem("iced tea",rv_prod::CYLINDER, 0.167, 0.067));
    pt.addItem(rv_prod::ProductItem("ketchup",rv_prod::CYLINDER, 0.185, 0.049));

    pt.addItem(rv_prod::ProductItem("milk",rv_prod::CYLINDER, 0.115, 0.062));
    pt.addItem(rv_prod::ProductItem("mixed juice",rv_prod::CYLINDER, 0.165, 0.064));
    pt.addItem(rv_prod::ProductItem("mixed nuts", rv_prod::CUBE, 0.15, 0.06, 0.06));  // cube.
    pt.addItem(rv_prod::ProductItem("muesli", rv_prod::CUBE, 0.12, 0.06, 0.06));  // cube
    pt.addItem(rv_prod::ProductItem("orange juice",rv_prod::CYLINDER, 0.115, 0.065));

    pt.addItem(rv_prod::ProductItem("popcorn", rv_prod::CUBE, 0.15, 0.06, 0.06)); // cube
    pt.addItem(rv_prod::ProductItem("potato chips",rv_prod::CYLINDER, 0.168, 0.065));
    pt.addItem(rv_prod::ProductItem("purified water",rv_prod::CYLINDER, 0.193, 0.058));
    pt.addItem(rv_prod::ProductItem("red wine",rv_prod::CYLINDER, 0.165, 0.064));
    pt.addItem(rv_prod::ProductItem("salad dressing",rv_prod::CYLINDER, 0.185, 0.049));

    pt.addItem(rv_prod::ProductItem("salami", rv_prod::CUBE, 0.15, 0.06, 0.06)); // cube
    pt.addItem(rv_prod::ProductItem("sausage", rv_prod::CUBE, 0.12, 0.06, 0.06)); // cube
    pt.addItem(rv_prod::ProductItem("soda water",rv_prod::CYLINDER, 0.146, 0.056));
    pt.addItem(rv_prod::ProductItem("toaster pastry",rv_prod::CUBE, 0.15, 0.06, 0.06)); // cube
    pt.addItem(rv_prod::ProductItem("waffle", rv_prod::CUBE, 0.12, 0.06, 0.06)); // cube

    pt.addItem(rv_prod::ProductItem("whiskey",rv_prod::CYLINDER, 0.167, 0.065));
    pt.addItem(rv_prod::ProductItem("yogurt",rv_prod::CYLINDER, 0.14, 0.059));


    pt.printAll();
    pt.dumpYaml(save_path);    
    printf("generate product table.\n");
}



void queryProduct(std::string load_path, std::string save_path)
{
    rv_prod::ProductTable prod_tab;
    prod_tab.loadYaml(load_path);
    prod_tab.printAll();


    prod_tab.dumpYaml(save_path);
    printf("query product ok.\n");
}



int main(int argc, char** argv)
{
    std::string package_share_directory = ament_index_cpp::get_package_share_directory("object_manipulation_service");
    std::string save_path = package_share_directory + "/config/product.yaml";
    std::string test_path = package_share_directory + "/config/test.yaml";
    std::cout << save_path << std::endl;
    genProductTable(save_path);
    queryProduct(save_path, test_path);

    return 0;
}