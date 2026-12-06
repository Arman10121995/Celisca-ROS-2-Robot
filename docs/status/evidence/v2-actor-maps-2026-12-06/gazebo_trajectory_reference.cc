// Prints ignition-common4 actor trajectory poses (t, x, y, yaw) for the tensioned case in
// src/robot_lab_utils/test/test_actor_motion.py (TENSED_REFERENCE). Build:
// g++ -std=c++17 gazebo_trajectory_reference.cc -I/usr/include/ignition/common4 -I/usr/include/ignition/math6 \
//   -I/usr/include/ignition/utils1 -lignition-common4 -lignition-common4-graphics
#include <ignition/common/Animation.hh>
#include <ignition/common/KeyFrame.hh>
#include <ignition/math/Pose3.hh>
#include <iostream>
#include <map>
#include <chrono>
using TP = std::chrono::steady_clock::time_point;
int main(){
  std::map<TP, ignition::math::Pose3d> w;
  auto add=[&](double t,double x,double y,double yaw){w[TP(std::chrono::milliseconds((int)(t*1000)))]=ignition::math::Pose3d(x,y,0,0,0,yaw);};
  add(0,-5,-6.5,0); add(4,-1,-6,0.4); add(12,5,-6.5,0); add(13,5,-6.5,3.14159); add(25,-5,-6.5,3.14159); add(26,-5,-6.5,0);
  ignition::common::TrajectoryInfo info; info.SetWaypoints(w, 0.3);
  for(double t=0;t<=26.0001;t+=1.3){
    info.Waypoints()->Time(t);
    ignition::common::PoseKeyFrame f(0.0); info.Waypoints()->InterpolatedKeyFrame(f);
    auto e=f.Rotation().Euler();
    std::cout<<t<<" "<<f.Translation().X()<<" "<<f.Translation().Y()<<" "<<e.Z()<<"\n";}
}
