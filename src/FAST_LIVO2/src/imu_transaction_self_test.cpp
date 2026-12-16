#include "imu_transaction_interface.h"
#include <iostream>

namespace {
void check(bool condition, const char *message)
{
  if (!condition) throw std::runtime_error(message);
}
sensor_msgs::ImuConstPtr sample(double time)
{
  auto imu = boost::make_shared<sensor_msgs::Imu>();
  imu->header.stamp.fromSec(time);
  imu->linear_acceleration.z = 9.81;
  return imu;
}
}

int main()
{
  try
  {
    ImuProcess imu;
    StatesGroup state;
    LidarMeasureGroup group;
    group.lio_vio_flg = LIO;
    MeasureGroup measurement;
    measurement.lio_time = 10.102;
    for (int i = 0; i <= 20; ++i) measurement.imu.push_back(sample(10.0 + i * .005));
    group.measures.push_back(measurement);
    PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
    imu.Process2(group, state, cloud);
    const double anchor = sample(10.1)->header.stamp.toSec();
    check(!imu.imu_need_init && imu.coverageStateTime() == anchor, "initialization anchor");
    const auto prior = state;
    const auto before = imu.causalCaptureSnapshot();
    std::deque<sensor_msgs::ImuConstPtr> received;
    // A near-equal older image is still older; the scheduler must discard it.
    check(imu_transaction::view(received, imu, anchor).ready,
          "equal-time image remains a valid zero-dt query");
    bool stale_rejected = false;
    try { imu_transaction::view(received, imu, anchor - 5e-7); }
    catch (const std::invalid_argument &) { stale_rejected = true; }
    check(stale_rejected, "sub-microsecond backward query must be rejected");
    check(!imu_transaction::view(received, imu, 10.102).ready, "missing support must wait");
    received.push_back(sample(10.105));
    const auto view = imu_transaction::view(received, imu, 10.102);
    check(view.ready && view.right_support && view.eligible == 0, "real right support");
    group.lio_vio_flg = VIO;
    group.measures.back().vio_time = 10.102;
    group.measures.back().imu = view.samples;
    imu_transaction::WorkingCheckpoint query;
    query.begin(state, imu);
    imu.Process2(group, state, cloud);
    check(imu.coveragePredictionComplete(10.102), "query coverage");
    query.finish(state, imu, false, false);
    check((state.cov.array() == prior.cov.array()).all(), "rollback complete covariance");
    check((state.pos_end.array() == prior.pos_end.array()).all(), "rollback position");
    const auto after = imu.causalCaptureSnapshot();
    check(after.last_propagation_end_time == before.last_propagation_end_time &&
          after.last_imu.header.stamp == before.last_imu.header.stamp &&
          after.imu_pose.size() == before.imu_pose.size(), "rollback time/carry/history");
    check(received.size() == 1, "query must not consume input");
    imu_transaction::release(received, anchor);
    check(received.size() == 1, "release must preserve future support");
    bool rejected = false;
    try { query.finish(state, imu, false, false); }
    catch (const std::logic_error &) { rejected = true; }
    check(rejected, "double finish must fail");
    // Equality is a zero-dt query, but even one representable backward step
    // remains invalid. Tiny positive steps require real right support.
    const double tiny=std::nextafter(anchor,INFINITY);
    std::deque<sensor_msgs::ImuConstPtr> empty;
    check(imu_transaction::view(empty,imu,anchor).ready,"equal timestamp must be ready");
    check(!imu_transaction::view(empty,imu,tiny).ready,"tiny forward query needs coverage");
    for(double backward:{std::nextafter(anchor,-INFINITY),anchor-.1}) {
      bool failed=false;try{imu_transaction::view(received,imu,backward);}catch(const std::invalid_argument&){failed=true;}
      check(failed,"real backward query must remain rejected");
    }
    for(double target:{anchor,tiny}) {
      const auto selected=imu_transaction::view(received,imu,target);
      check(selected.ready,"covered query ready");
      group.measures.back().vio_time=target;group.measures.back().imu=selected.samples;
      query.begin(state,imu);imu.Process2(group,state,cloud);
      check(imu.coveragePredictionComplete(target),"equal/tiny prediction incomplete");
      query.finish(state,imu,false,false);
      check(imu.coverageStateTime()==anchor&&(state.cov.array()==prior.cov.array()).all(),"equal/tiny rollback changed persistent state");
    }
    // A valid complete scan still commits after rejected image predictions.
    group.lio_vio_flg=LIO;group.measures.back().lio_time=10.102;
    group.measures.back().imu=imu_transaction::view(received,imu,10.102).samples;
    query.begin(state,imu);imu.Process2(group,state,cloud);query.finish(state,imu,false,true);
    check(imu.coverageStateTime()==10.102&&imu.coveragePredictionComplete(10.102),"normal LIO failed after VIO rollback");
    check(state.cov.allFinite(),"post-LIO covariance nonfinite");

    // A VIO correction at the endpoint must not create a jump in deskew history.
    imu.beginLidarScan(10.102, state);
    group.lio_vio_flg = VIO;
    group.measures.back().vio_time = 10.104;
    group.measures.back().imu = imu_transaction::view(received, imu, 10.104).samples;
    imu.Process2(group, state, cloud);
    state.pos_end.x() += 1.;
    state.vel_end.x() += 2.;
    imu.updateLidarScanPose(10.104, state);
    const auto poses = imu.causalCaptureSnapshot().imu_pose;
    check(poses.size() == 2 && std::abs(poses.front().pos[0] - .996) < 1e-10 &&
          poses.front().vel[0] == 2. && poses.back().pos[0] == 1., "VIO scan history transport");

    std::cout << "IMU_TRANSACTION_SELF_TEST_PASS\n";
    return 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
