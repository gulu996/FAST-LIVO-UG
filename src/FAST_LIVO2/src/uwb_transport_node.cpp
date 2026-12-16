#include "uwb_manager.h"

// Optional diagnostic host for the SAME UwbManager when FAST-LIVO is absent.
// A running FAST-LIVO UwbManager must be reused instead of starting this node.
int main(int argc, char **argv) {
  ros::init(argc, argv, "uwb_transport");
  ros::NodeHandle node;
  bool factors = false, diagnostics = false;
  std::string mode, directory;
  node.param("rtk_backend/uwb_factor_backend_en", factors, false);
  node.param("rtk_backend/uwb_diagnostics_en", diagnostics, false);
  node.param<std::string>("uwb/input_mode", mode, "disabled");
  node.param<std::string>("uwb/audit_directory", directory, "");
  if (factors || !diagnostics || mode != "external_topic" || directory.empty()) {
    ROS_FATAL("Diagnostic transport requires factors off, external_topic and an audit directory");
    return 1;
  }
  try {
    UwbManager manager;
    if (!manager.initialize(node, directory + "/")) return 1;
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL_STREAM(error.what());
    return 1;
  }
  return 0;
}
