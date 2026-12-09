#ifndef EKF_IMU_HPP
#define EKF_IMU_HPP

#include "tools.hpp"
#include <deque>
#include <stdexcept>
#include <sensor_msgs/msg/imu.hpp>

class IMUEKF
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  bool init_flag;
  double pcl_beg_time, pcl_end_time, last_pcl_end_time;
  int init_num;
  Eigen::Vector3d mean_acc, mean_gyr;
  using ImuSample=sensor_msgs::msg::Imu;
  using SamplePtr=ImuSample::SharedPtr;
  SamplePtr last_imu, right_imu;

  // Linear interpolation of the two physical measurements bracketing a
  // boundary. Do not change raw samples retained by the input queue.
  static SamplePtr interpolate(const SamplePtr &a,const SamplePtr &b,double t)
  {
    const double ta=toSec(a->header.stamp), tb=toSec(b->header.stamp);
    if(t==ta) return a;
    if(t==tb) return b;
    if(!(ta<t && t<tb)) throw std::invalid_argument("IMU interpolation outside interval");
    const double alpha=(t-ta)/(tb-ta);
    auto out=std::make_shared<ImuSample>(*a);
    fromSec(out->header.stamp,t);
    auto blend=[alpha](double x,double y){return x+alpha*(y-x);};
    out->angular_velocity.x=blend(a->angular_velocity.x,b->angular_velocity.x);
    out->angular_velocity.y=blend(a->angular_velocity.y,b->angular_velocity.y);
    out->angular_velocity.z=blend(a->angular_velocity.z,b->angular_velocity.z);
    out->linear_acceleration.x=blend(a->linear_acceleration.x,b->linear_acceleration.x);
    out->linear_acceleration.y=blend(a->linear_acceleration.y,b->linear_acceleration.y);
    out->linear_acceleration.z=blend(a->linear_acceleration.z,b->linear_acceleration.z);
    return out;
  }

  // raw contains samples strictly after begin and no later than end.
  // The two boundary measurements are shared with the preintegration.
  std::deque<SamplePtr> clipped_interval(const std::deque<SamplePtr> &raw,double begin,double end) const
  {
    if(raw.empty() || !last_imu || !right_imu || !(end>begin))
      throw std::invalid_argument("Incomplete IMU interval");
    std::deque<SamplePtr> segment;
    segment.push_back(interpolate(last_imu,raw.front(),begin));
    for(const auto &m:raw)
    {
      const double t=toSec(m->header.stamp);
      if(t>begin && t<end) segment.push_back(m);
    }
    segment.push_back(interpolate(raw.back(),right_imu,end));
    return segment;
  }
  int min_init_num = 30;
  Eigen::Vector3d angvel_last, acc_s_last;

  Eigen::Vector3d cov_acc, cov_gyr;
  Eigen::Vector3d cov_bias_gyr, cov_bias_acc;
  // Eigen::Matrix<double, DIM, DIM> cov, cov_inv;

  Eigen::Matrix3d Lid_rot_to_IMU;
  Eigen::Vector3d Lid_offset_to_IMU;

  double scale_gravity = 1.0;
  vector<IMUST> imu_poses;
  string imu_topic = "/livox/imu";

  int point_notime = 0;
  bool single_deskew=true;

  IMUEKF()
  {
    init_flag = false;
    init_num = 0;
    mean_acc.setZero(); mean_gyr.setZero();
    angvel_last.setZero(); acc_s_last.setZero();
  }

  void motion_blur(IMUST &xc, pcl::PointCloud<PointType> &pcl_in, deque<sensor_msgs::msg::Imu::SharedPtr> &imus)
  {
    imus.push_front(last_imu);

    // sync_packages has already validated both scan boundaries.
    imu_poses.clear();
    // imu_poses.emplace_back(0, xc.R, xc.p, xc.v, angvel_last, acc_s_last);

    Eigen::Vector3d acc_imu, angvel_avr, acc_avr, vel_imu(xc.v), pos_imu(xc.p);
    Eigen::Matrix3d R_imu(xc.R);
    Eigen::Matrix<double, DIM, DIM> F_x, cov_w;

    double dt = 0;
    for(auto it_imu=imus.begin(); it_imu!=imus.end()-1; it_imu++)
    {
      sensor_msgs::msg::Imu &head = **(it_imu);
      sensor_msgs::msg::Imu &tail = **(it_imu+1);

      if(toSec(tail.header.stamp) < last_pcl_end_time) continue;

      angvel_avr << 0.5*(head.angular_velocity.x + tail.angular_velocity.x),
                    0.5*(head.angular_velocity.y + tail.angular_velocity.y),
                    0.5*(head.angular_velocity.z + tail.angular_velocity.z);
      acc_avr << 0.5*(head.linear_acceleration.x + tail.linear_acceleration.x),
                 0.5*(head.linear_acceleration.y + tail.linear_acceleration.y),
                 0.5*(head.linear_acceleration.z + tail.linear_acceleration.z);

      angvel_avr -= xc.bg;
      acc_avr = acc_avr * scale_gravity - xc.ba;
      acc_imu = R_imu * acc_avr + xc.g;

      // if(toSec(head.header.stamp) < last_pcl_end_time)
      //   dt = toSec(tail.header.stamp) - last_pcl_end_time;
      // else
      //   dt = toSec(tail.header.stamp) - toSec(head.header.stamp);
      double cur_time = toSec(head.header.stamp);
      if(cur_time < last_pcl_end_time)
        cur_time = last_pcl_end_time;
      dt = toSec(tail.header.stamp) - cur_time;

      double offt = cur_time - pcl_beg_time;
      imu_poses.emplace_back(offt, R_imu, pos_imu, vel_imu, angvel_avr, acc_imu);

      Eigen::Matrix3d acc_avr_skew = hat(acc_avr);
      Eigen::Matrix3d Exp_f = Exp(angvel_avr, dt);

      F_x.setIdentity();
      cov_w.setZero();

      F_x.block<3,3>(0,0)  = Exp(angvel_avr, - dt);
      F_x.block<3,3>(0,9)  = -I33 * dt;
      F_x.block<3,3>(3,6)  = I33 * dt;
      F_x.block<3,3>(6,0)  = - R_imu * acc_avr_skew * dt;
      F_x.block<3,3>(6,12) = - R_imu * dt;
      cov_w.block<3,3>(0,0).diagonal() = cov_gyr * dt * dt;
      cov_w.block<3,3>(6,6) = R_imu * cov_acc.asDiagonal() * R_imu.transpose() * dt * dt;
      cov_w.block<3,3>(9,9).diagonal()   = cov_bias_gyr * dt * dt;
      cov_w.block<3,3>(12,12).diagonal() = cov_bias_acc * dt * dt;

      xc.cov = F_x * xc.cov * F_x.transpose() + cov_w;
      // R_imu = R_imu * Exp_f;
      // acc_imu = R_imu * acc_avr + xc.g;
      pos_imu = pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt;
      vel_imu = vel_imu + acc_imu * dt;
      R_imu = R_imu * Exp_f;

      // double offt = toSec(tail.header.stamp) - pcl_beg_time;
      // double offt = max(toSec(head.header.stamp) - pcl_beg_time, 0.0);
      // imu_poses.emplace_back(offt, R_imu, pos_imu, vel_imu, angvel_avr, acc_imu);
    }

    double imu_end_time = toSec(imus.back()->header.stamp);
    double note = pcl_end_time > imu_end_time ? 1.0 : -1.0;
    dt = note * (pcl_end_time - imu_end_time);
    xc.v = vel_imu + note * acc_imu * dt;
    xc.R = R_imu * Exp(note*angvel_avr, dt);
    xc.p = pos_imu + note * vel_imu * dt + note * 0.5 * acc_imu * dt * dt;
    xc.t = pcl_end_time;

    sensor_msgs::msg::Imu::SharedPtr imu1(new sensor_msgs::msg::Imu(*imus.front()));
    sensor_msgs::msg::Imu::SharedPtr imu2(new sensor_msgs::msg::Imu(*imus.back()));
    fromSec(imu1->header.stamp, last_pcl_end_time);
    fromSec(imu2->header.stamp, pcl_end_time);
    // imus.pop_front();
    last_imu = imus.back();
    last_pcl_end_time = pcl_end_time;
    imus.front() = imu1;
    imus.back()  = imu2;

    if(point_notime)
      return;

    auto it_pcl = pcl_in.end() - 1;
    for(int i=imu_poses.size()-1; i>=0; i--)
    {
      IMUST &head = imu_poses[i];
      R_imu = head.R;
      acc_imu = head.ba;
      vel_imu = head.v;
      pos_imu = head.p;
      angvel_avr = head.bg;

      for(; it_pcl->curvature > head.t || (single_deskew && it_pcl->curvature==head.t); it_pcl--)
      {
        dt = it_pcl->curvature - head.t;

        Eigen::Matrix3d R_i = R_imu * Exp(angvel_avr, dt);
        Eigen::Vector3d T_ei = pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt - xc.p;

        Eigen::Vector3d P_i(it_pcl->x, it_pcl->y, it_pcl->z);
        Eigen::Vector3d P_compensate = Lid_rot_to_IMU.transpose() * (xc.R.transpose() * (R_i * (Lid_rot_to_IMU * P_i + Lid_offset_to_IMU) + T_ei) - Lid_offset_to_IMU);

        it_pcl->x = P_compensate(0);
        it_pcl->y = P_compensate(1);
        it_pcl->z = P_compensate(2);
        if(it_pcl == pcl_in.begin()) { if(single_deskew) return; break; }
      }
    }

  }

  void IMU_init(deque<sensor_msgs::msg::Imu::SharedPtr> &imus)
  {
    Eigen::Vector3d cur_acc, cur_gyr;
    for(sensor_msgs::msg::Imu::SharedPtr imu: imus)
    {
      cur_acc << imu->linear_acceleration.x,
                 imu->linear_acceleration.y,
                 imu->linear_acceleration.z;
      cur_gyr << imu->angular_velocity.x,
                 imu->angular_velocity.y,
                 imu->angular_velocity.z;

      if(init_num != 0)
      {
        mean_acc += (cur_acc - mean_acc) / init_num;
        mean_gyr += (cur_gyr - mean_gyr) / init_num;
      }
      else
      {
        mean_acc = cur_acc; // modify
        mean_gyr = cur_gyr;
        init_num = 1;
      }

      init_num++;
    }

    last_imu = imus.back();
  }

  int process(IMUST &x_curr, pcl::PointCloud<PointType> &pcl_in, deque<sensor_msgs::msg::Imu::SharedPtr> &imus)
  {
    if(!init_flag)
    {
      IMU_init(imus);
      // scale_gravity is an explicit input contract, independent of topic names.
      printf("scale_gravity: %lf %lf %d\n", scale_gravity, mean_acc.norm(), init_num);
      x_curr.g = -mean_acc * scale_gravity;
      if(init_num > min_init_num) init_flag = true;
      last_pcl_end_time = pcl_end_time;

      return 0;
    }

    motion_blur(x_curr, pcl_in, imus);
    return 1;
  }

};

#endif
