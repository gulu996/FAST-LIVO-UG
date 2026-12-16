#pragma once
#include "IMU_Processing.h"
#include <array>
#include <cstdlib>
#include <fstream>
#include <iomanip>
namespace time_order_probe {
inline void record(int phase, bool image, uint64_t scan, double target, double scheduler,
                   double begin, double end, const ImuProcess& imu, const StatesGroup& state,
                   const std::deque<sensor_msgs::ImuConstPtr>& input, uint64_t accepted) {
  const char* path=std::getenv("IMU_TIME_PROBE"); if(!path) return;
  using Row=std::array<double,15>;
  static std::array<Row,64> ring{}; static size_t count=0;
  static std::ofstream events(std::string(path)+"/events.bin",std::ios::binary);
  static std::ofstream states(std::string(path)+"/states.bin",std::ios::binary);
  Row row{{double(phase),double(image),double(scan),target,imu.coverageStateTime(),scheduler,
           imu.coverageCarryTime(),begin,end,double(input.size()),input.empty()?0:input.front()->header.stamp.toSec(),
           input.empty()?0:input.back()->header.stamp.toSec(),double(accepted),double(imu.imu_need_init),
           double(imu.coveragePredictionComplete(imu.coverageStateTime()))}};
  ring[count++%ring.size()]=row; events.write(reinterpret_cast<const char*>(row.data()),sizeof(row));
  if(phase==1) {
    states.write(reinterpret_cast<const char*>(row.data()),sizeof(row));
    auto put=[&](const double* p,size_t n){states.write(reinterpret_cast<const char*>(p),n*sizeof(double));};
    put(state.rot_end.data(),9);put(state.pos_end.data(),3);put(state.vel_end.data(),3);
    put(state.bias_g.data(),3);put(state.bias_a.data(),3);put(state.gravity.data(),3);
    put(&state.inv_expo_time,1);put(state.cov.data(),state.cov.size());
  }
  if(phase==0 && target<imu.coverageStateTime()) {
    events.flush();states.flush();std::ofstream f(std::string(path)+"/failure_ring.csv");
    f<<"phase,image,scan,target,persistent,scheduler,carry,scan_begin,scan_end,imu_count,imu_first,imu_last,vio_accepted,initializing,coverage_complete,delta_ns\n"<<std::setprecision(17);
    for(size_t i=count>64?count-64:0;i<count;++i){const auto& a=ring[i%64];for(double x:a)f<<x<<',';f<<(a[3]-a[4])*1e9<<'\n';}
  }
}
}
