// Run with an isolated ROS master, mapping/calibration/camera parameters loaded,
// and a new temporary directory as argv[1]. Exercises the production writer.
#include "LIVMapper.h"
#include <filesystem>

static void check(bool ok, const char *message)
{
  if (!ok) throw std::runtime_error(message);
}

int main(int argc, char **argv)
{
  ros::init(argc, argv, "pcd_save_self_test");
  try
  {
    check(argc == 2, "new temporary output directory required");
    namespace fs = std::filesystem;
    check(!fs::exists(argv[1]), "test output already exists");
    ros::NodeHandle nh;
    nh.setParam("gnss_fusion/enable", false);
    nh.setParam("common/img_en", 0);
    nh.setParam("pcd_save/save_log_en", false);
    nh.setParam("pcd_save/save_path", std::string(argv[1]));
    LIVMapper m(nh);
    m.img_en = 0;
    m.pcd_save_en = true;
    m.global_map_pub = false;
    m.pcd_cache_max_points = 5;
    m.pcd_save_interval = 100;
    const std::string directory = m.save_path;
    auto publisher = nh.advertise<sensor_msgs::PointCloud2>("/pcd_save_fixture", 1);
    int next_id = 0;
    auto frame = [&](int count) {
      for (int i = 0; i < count; ++i)
      {
        PointType p{};
        p.x = next_id++;
        p.intensity = p.x + 10;
        m.pcl_w_wait_pub->push_back(p);
      }
      m.publish_frame_world(publisher, publisher, m.vio_manager);
    };
    auto verify = [&](int index, int first, int count) {
      PointCloudXYZI cloud;
      check(pcl::io::loadPCDFile(directory + std::to_string(index) + ".pcd", cloud) == 0, "missing PCD");
      check(cloud.size() == static_cast<size_t>(count), "lost or duplicated points");
      for (int i = 0; i < count; ++i)
        check(cloud[i].x == first + i && cloud[i].intensity == first + i + 10, "payload changed");
    };
    frame(3);
    check(m.pcd_index == 0, "flushed too early");
    frame(3);
    verify(1, 0, 6); // Must retain the oldest points and the entire crossing frame.
    frame(1);
    m.savePCD();
    verify(2, 6, 1); // Positive-interval shutdown tail.
    m.savePCD();
    check(m.pcd_index == 2, "empty final flush duplicated data");
    m.pcd_cache_max_points = 0;
    m.pcd_save_interval = 2;
    frame(2);
    check(m.pcd_index == 2, "interval counter not reset");
    frame(2);
    verify(3, 7, 4);
    m.pcd_save_interval = -1;
    m.pcd_cache_max_points = 5;
    frame(7);
    verify(4, 11, 7); // Oversized frame and negative-interval capacity flush.
    frame(1);
    m.save_path = directory + "missing/";
    m.savePCD();
    check(m.pcd_index == 4 && m.pcl_wait_save_intensity->size() == 1, "failed write dropped cache");
    m.save_path = directory;
    m.pcd_index = 3; // Existing filename collision must never overwrite.
    m.savePCD();
    verify(4, 11, 7);
    check(m.pcl_wait_save_intensity->size() == 1, "collision dropped cache");
    m.pcd_index = 4;
    m.pcd_save_en = false; // Pending cache still needs flushing on shutdown.
    m.savePCD();
    verify(5, 18, 1);
    m.pcd_save_en = true;
    m.pcd_save_interval = 100;
    for (int i = 0; i < 6; ++i)
    {
      PointTypeRGB p{};
      p.x = i;
      p.rgba = 0xff123400u + i;
      m.pcl_wait_save->push_back(p);
    }
    m.savePCD(false);
    PointCloudXYZRGB rgb;
    check(pcl::io::loadPCDFile(directory + "6.pcd", rgb) == 0 && rgb.size() == 6, "RGB capacity flush failed");
    for (int i = 0; i < 6; ++i)
      check(rgb[i].x == i && rgb[i].rgba == 0xff123400u + i, "RGB bits changed");
    PointTypeRGB tail{};
    tail.x = 42;
    m.pcl_wait_save->push_back(tail);
    m.savePCD();
    check(pcl::io::loadPCDFile(directory + "7.pcd", rgb) == 0 && rgb.size() == 1 && rgb[0].x == 42,
          "RGB final tail failed");
    std::cout << "PASS: production append, full-frame capacity flush, interval, shutdown tail, RGB/intensity payload, failure retention, no overwrite\n";
    return 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
