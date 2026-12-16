#include "gnss_fusion_policy.h"

#include <cassert>
#include <iostream>

int main(int argc, char **argv)
{
  GnssFusionPolicy legacy;
  assert(legacy.componentEnabled(true));
  assert(!legacy.componentEnabled(false));

  GnssFusionPolicy disabled;
  disabled.managed = true;
  disabled.enabled = false;
  assert(!disabled.componentEnabled(true));

  GnssFusionPolicy enabled;
  enabled.managed = true;
  enabled.enabled = true;
  assert(enabled.componentEnabled(true));

  if (argc == 2 && std::string(argv[1]) == "--ros") {
    ros::init(argc, argv, "gnss_policy_test", ros::init_options::AnonymousName);
    ros::NodeHandle nh("~");
    GnssFusionPolicy policy;
    nh.setParam("use_gnss_fusion_enable", false);
    assert(loadGnssFusionPolicy(nh, policy) && policy.componentEnabled(true));
    nh.setParam("gnss_fusion/enable", false);
    assert(loadGnssFusionPolicy(nh, policy) && !policy.componentEnabled(true));
    nh.setParam("use_gnss_fusion_enable", true);
    assert(loadGnssFusionPolicy(nh, policy) && !policy.componentEnabled(true));
    nh.setParam("gnss_fusion/enable", true);
    assert(loadGnssFusionPolicy(nh, policy) && policy.componentEnabled(true));
    nh.deleteParam("gnss_fusion/enable");
    nh.deleteParam("use_gnss_fusion_enable");
    std::cout << "ROS policy loading: PASS\n";
  }

  std::cout << "gnss_fusion_policy_self_test: PASS\n";
  return 0;
}
