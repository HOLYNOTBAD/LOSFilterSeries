#include "dc_mscekf/bbox_filter_node.h"
#include <iostream>
int main(int argc, char** argv) {
  ros::init(argc, argv, "dc_mscekf");
  try { BBoxMscEkfNode node; ros::spin(); }
  catch (const std::exception& error) { std::cerr << error.what() << std::endl; return 1; }
  return 0;
}
