#include "voxelslam.hpp"
#include "gis_tracking.hpp"
#include "gis_geometry.hpp"

using namespace std;

class ResultOutput
{
public:
  static ResultOutput &instance()
  {
    static ResultOutput inst;
    return inst;
  }

  void pub_localtraj(const PLV(3) &world,const IMUST &x)
  {
    navigation.publish(x);
    if(!wanted(pub_scan)) return;
    pcl::PointCloud<PointType> scan; scan.reserve(world.size());
    for(const auto &p:world) {
      PointType v{}; v.x=p.x(); v.y=p.y(); v.z=p.z(); scan.push_back(v);
    }
    pub_pl_func(scan,pub_scan,x.t);
  }

  void pub_localmap(int mgsize, int cur_session, vector<PVecPtr> &pvec_buf, vector<IMUST> &x_buf)
  {
    pcl::PointCloud<PointType> pcl_send;
    if(!navigation.increment || !wanted(pub_cmap)) return;
    for(int i=0; i<mgsize; i++)
    {
      for(int j=0; j<pvec_buf[i]->size(); j+=3)
      {
        pointVar &pv = pvec_buf[i]->at(j);
        Eigen::Vector3d pvec = x_buf[i].R*pv.pnt + x_buf[i].p;
        PointType ap;
        ap.x = pvec[0];
        ap.y = pvec[1];
        ap.z = pvec[2];
        ap.intensity = cur_session;
        pcl_send.push_back(ap);
      }
    }

    pub_pl_func(pcl_send, pub_cmap, x_buf[mgsize-1].t);
  }

  // A single bounded snapshot, independent of the legacy chunked map topics.
  void pub_final_snapshot(const vector<vector<Keyframe*>*> &submaps,const vector<int> &ids)
  {
    if(!pub_final_map || !rclcpp::ok()) return;
    size_t total=0;
    for(int id:ids) for(const auto *kf:*submaps.at(id)) total+=kf->plptr->size();
    const size_t cap=static_cast<size_t>(final_map_max_points);
    const size_t stride=std::max<size_t>(1,total/cap+(total%cap!=0));
    pcl::PointCloud<pcl::PointXYZI> cloud; cloud.reserve(std::min(total,cap));
    size_t index=0;
    for(int id:ids) for(const auto *kf:*submaps.at(id)) for(const auto &p:kf->plptr->points) {
      if(index++%stride) continue;
      const Eigen::Vector3d w=kf->x0.R*Eigen::Vector3d(p.x,p.y,p.z)+kf->x0.p;
      if(!w.allFinite()) continue;
      pcl::PointXYZI out{}; out.x=w.x(); out.y=w.y(); out.z=w.z(); out.intensity=id;
      cloud.push_back(out);
    }
    cloud.width=cloud.size(); cloud.height=1;
    sensor_msgs::msg::PointCloud2 msg; pcl::toROSMsg(cloud,msg);
    msg.header.frame_id=g_world_frame; msg.header.stamp=g_node->now();
    pub_final_map->publish(msg);
    RCLCPP_INFO(g_node->get_logger(),"Final optimized keyframe snapshot: %zu of %zu points (stride %zu)",cloud.size(),total,stride);
  }

  void pub_globalmap(vector<vector<Keyframe*>*> &relc_submaps, vector<int> &ids, PubCloud &pub)
  {
    if(!navigation.global_map || !wanted(pub)) return;
    pcl::PointCloud<pcl::PointXYZI> pl;
    pub_pl_func(pl, pub);
    pcl::PointXYZI pp;

    const size_t interval_size = 5000000;
    size_t psize = 0;
    for(int id: ids)
    {
      vector<Keyframe*> &smps = *(relc_submaps[id]);
      for(int i=0; i<smps.size(); i++)
        psize += smps[i]->plptr->size();
    }
    int jump = psize / (10 * interval_size) + 1;

    for(int id: ids)
    {
      pp.intensity = id;
      vector<Keyframe*> &smps = *(relc_submaps[id]);
      for(int i=0; i<smps.size(); i++)
      {
        IMUST xx = smps[i]->x0;
        for(int j=0; j<smps[i]->plptr->size(); j+=jump)
        // for(int j=0; j<smps[i]->plptr->size(); j+=1)
        {
          PointType &ap = smps[i]->plptr->points[j];
          Eigen::Vector3d vv(ap.x, ap.y, ap.z);
          vv = xx.R * vv + xx.p;
          pp.x = vv[0]; pp.y = vv[1]; pp.z = vv[2];
          pl.push_back(pp);
        }

        if(pl.size() > interval_size)
        {
          pub_pl_func(pl, pub);
          std::this_thread::sleep_for(std::chrono::duration<double>(0.05));
          pl.clear();
        }
      }
    }
    pub_pl_func(pl, pub);
  }

};

class FileReaderWriter
{
public:
  static FileReaderWriter &instance()
  {
    static FileReaderWriter inst;
    return inst;
  }

  bool save_pcd(PVecPtr pptr, IMUST &xx, int count, const string &savename)
  {
    pcl::PointCloud<pcl::PointXYZI> pl_save;
    for(pointVar &pw: *pptr)
    {
      pcl::PointXYZI ap;
      ap.x = pw.pnt[0]; ap.y = pw.pnt[1]; ap.z = pw.pnt[2];
      pl_save.push_back(ap);
    }
    string pcdname = savename + "/" + to_string(count) + ".pcd";
    if(pcl::io::savePCDFileBinary(pcdname, pl_save)!=0) {
      RCLCPP_ERROR(g_node->get_logger(),"Failed to write PCD: %s",pcdname.c_str());
      return false;
    }
    return true;
  }

  void save_pose(vector<ScanPose*> &bbuf, string &fname, string posename, string &savepath)
  {
    if(bbuf.empty()) return;
    int topsize = bbuf.size();

    ofstream posfile(savepath + fname + posename);
    if(!posfile) throw std::runtime_error("Cannot open pose file: "+savepath+fname+posename);
    for(int i=0; i<topsize; i++)
    {
      IMUST &xx = bbuf[i]->x;
      Eigen::Quaterniond qq(xx.R);
      posfile << fixed << setprecision(6) << xx.t << " ";
      posfile << setprecision(7) << xx.p[0] << " " << xx.p[1] << " " << xx.p[2] << " ";
      posfile << qq.x() << " " << qq.y() << " " << qq.z() << " " << qq.w();
      posfile << " " << xx.v[0] << " " << xx.v[1] << " " << xx.v[2];
      posfile << " " << xx.bg[0] << " " << xx.bg[1] << " " << xx.bg[2];
      posfile << " " << xx.ba[0] << " " << xx.ba[1] << " " << xx.ba[2];
      posfile << " " << xx.g[0] << " " << xx.g[1] << " " << xx.g[2];
      for(int j=0; j<6; j++) posfile << " " << bbuf[i]->v6[j];
      posfile << endl;
    }
    posfile.close();
    if(!posfile) throw std::runtime_error("Failed to write pose file: "+savepath+fname+posename);

  }

  // The loop clousure edges of multi sessions
  void pgo_edges_io(PGO_Edges &edges, vector<string> &fnames, int io, string &savepath, string &bagname)
  {
    static vector<string> seq_absent;
    Eigen::Matrix<double, 6, 1> v6_init;
    v6_init << 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6;
    if(io == 0) // read
    {
      ifstream infile(savepath + "edge.txt");
      string lineStr, str;
      vector<string> sts;
      while(getline(infile, lineStr))
      {
        sts.clear();
        stringstream ss(lineStr);
        while(ss >> str)
          sts.push_back(str);

        if(sts.empty()) continue;
        if(sts.size()!=11) throw std::runtime_error("Invalid edge.txt record: "+lineStr);
        int mp[2] = {-1, -1};
        for(int i=0; i<2; i++)
        for(int j=0; j<fnames.size(); j++)
        if(sts[i] == fnames[j])
        {
          mp[i] = j;
          break;
        }

        if(mp[0] != -1 && mp[1] != -1)
        {
          int id1 = stoi(sts[2]);
          int id2 = stoi(sts[3]);
          Eigen::Vector3d v3;
          v3 << stod(sts[4]), stod(sts[5]), stod(sts[6]);
          Eigen::Quaterniond qq(stod(sts[10]), stod(sts[7]), stod(sts[8]), stod(sts[9]));
          if(id1<0 || id2<0 || !v3.allFinite() || !qq.coeffs().allFinite() ||
             std::abs(qq.norm()-1.0)>1e-4) throw std::runtime_error("Invalid saved graph edge");
          qq.normalize();
          Eigen::Matrix3d rot(qq.matrix());
          if(mp[0] <= mp[1])
            edges.push(mp[0], mp[1], id1, id2, rot, v3, v6_init);
          else
          {
            v3 = -rot.transpose() * v3;
            rot = qq.matrix().transpose();
            edges.push(mp[1], mp[0], id2, id1, rot, v3, v6_init);
          }
        }
        else
        {
          if(sts[0] != bagname && sts[1] != bagname)
            seq_absent.push_back(lineStr);
        }

      }
    }
    else // write
    {
      ofstream outfile(savepath + "edge.txt");
      if(!outfile) { RCLCPP_ERROR(g_node->get_logger(),"Cannot open edge.txt for writing"); return; }
      for(string &str: seq_absent)
        outfile << str << endl;

      for(PGO_Edge &edge: edges.edges)
      {
        for(int i=0; i<edge.rots.size(); i++)
        {
          outfile << fnames[edge.m1] << " ";
          outfile << fnames[edge.m2] << " ";
          outfile << edge.ids1[i] << " ";
          outfile << edge.ids2[i] << " ";
          Eigen::Vector3d v(edge.tras[i]);
          outfile << setprecision(7) << v[0] << " " << v[1] << " " << v[2] << " ";
          Eigen::Quaterniond qq(edge.rots[i]);
          outfile << qq.x() << " " << qq.y() << " " << qq.z() << " " << qq.w() << endl;
        }
      }
      outfile.close();
      if(!outfile) RCLCPP_ERROR(g_node->get_logger(),"Failed to write edge.txt");
    }

  }

  // loading the offline map
  void previous_map_names(rclcpp::Node::SharedPtr n, vector<string> &fnames, vector<double> &juds)
  {
    string premap;
    get_param<string>(n, "General/previous_map", premap, "");
    premap.erase(remove_if(premap.begin(), premap.end(), ::isspace), premap.end());
    stringstream ss(premap);
    string str;
    while(getline(ss, str, ','))
    {
      stringstream ss2(str);
      vector<string> strs;
      while(getline(ss2, str, ':'))
        strs.push_back(str);

      if(strs.size() != 2)
      {
        printf("previous map name wrong\n");
        return;
      }

      if(strs[0][0] != '#')
      {
        fnames.push_back(strs[0]);
        juds.push_back(stod(strs[1]));
      }
    }

  }

  void previous_map_read(vector<STDescManager*> &std_managers, vector<vector<ScanPose*>*> &multimap_scanPoses, vector<vector<Keyframe*>*> &multimap_keyframes, ConfigSetting &config_setting, PGO_Edges &edges, rclcpp::Node::SharedPtr n, vector<string> &fnames, vector<double> &juds, string &savepath, int win_size)
  {
    int acsize = 10; int mgsize = 5;
    get_param<int>(n, "Loop/acsize", acsize, 10);
    get_param<int>(n, "Loop/mgsize", mgsize, 5);

    if(acsize<1 || mgsize<1 || mgsize>acsize) throw std::invalid_argument("Invalid previous-map grouping");
    for(int fn=0; fn<fnames.size() && rclcpp::ok(); fn++)
    {
      string fname = savepath + fnames[fn];
      vector<ScanPose*>* bl_tem = new vector<ScanPose*>();
      vector<Keyframe*>* keyframes_tem = new vector<Keyframe*>();
      STDescManager *std_manager = new STDescManager(config_setting);

      std_managers.push_back(std_manager);
      multimap_scanPoses.push_back(bl_tem);
      multimap_keyframes.push_back(keyframes_tem);
      read_lidarstate(fname+"/alidarState.txt", *bl_tem);

      cout << "Reading " << fname << ": " << bl_tem->size() << " scans." << "\n";
      deque<pcl::PointCloud<pcl::PointXYZI>::Ptr> plbuf;
      deque<IMUST> xxbuf;
      pcl::PointCloud<PointType> pl_lc;
      pcl::PointCloud<pcl::PointXYZI>::Ptr pl_btc(new pcl::PointCloud<pcl::PointXYZI>());

      for(int i=0; i<bl_tem->size() && rclcpp::ok(); i++)
      {
        IMUST &xc = bl_tem->at(i)->x;
        string pcdname = fname + "/" + to_string(i) + ".pcd";
        pcl::PointCloud<pcl::PointXYZI>::Ptr pl_tem(new pcl::PointCloud<pcl::PointXYZI>());
        if(pcl::io::loadPCDFile(pcdname, *pl_tem)<0 || pl_tem->empty())
          throw std::runtime_error("Missing or empty saved PCD: "+pcdname);

        xxbuf.push_back(xc);
        plbuf.push_back(pl_tem);

        if(xxbuf.size() < win_size)
          continue;

        pl_lc.clear();
        Keyframe *smp = new Keyframe(xc);
        smp->id = i;
        PointType pt;
        for(int j=0; j<win_size; j++)
        {
          Eigen::Vector3d delta_p = xc.R.transpose() * (xxbuf[j].p - xc.p);
          Eigen::Matrix3d delta_R = xc.R.transpose() *  xxbuf[j].R;

          for(pcl::PointXYZI pp: plbuf[j]->points)
          {
            Eigen::Vector3d v3(pp.x, pp.y, pp.z);
            v3 = delta_R * v3 + delta_p;
            pt.x = v3[0]; pt.y = v3[1]; pt.z = v3[2];
            pl_lc.push_back(pt);
          }
        }

        down_sampling_voxel(pl_lc, voxel_size/10);
        smp->plptr->reserve(pl_lc.size());
        for(PointType &pp: pl_lc.points)
          smp->plptr->push_back(pp);
        keyframes_tem->push_back(smp);

        for(int j=0; j<win_size; j++)
        {
          plbuf.pop_front(); xxbuf.pop_front();
        }
      }

      cout << "Generating BTC descriptors..." << "\n";

      int subsize = keyframes_tem->size();
      for(int i=0; i+acsize<subsize && rclcpp::ok(); i+=mgsize)
      {
        int up = i + acsize;
        pl_btc->clear();
        IMUST &xc = keyframes_tem->at(up - 1)->x0;
        for(int j=i; j<up; j++)
        {
          IMUST &xj = keyframes_tem->at(j)->x0;
          Eigen::Vector3d delta_p = xc.R.transpose() * (xj.p - xc.p);
          Eigen::Matrix3d delta_R = xc.R.transpose() *  xj.R;
          pcl::PointXYZI pp;
          for(PointType ap: keyframes_tem->at(j)->plptr->points)
          {
            Eigen::Vector3d v3(ap.x, ap.y, ap.z);
            v3 = delta_R * v3 + delta_p;
            pp.x = v3[0]; pp.y = v3[1]; pp.z = v3[2];
            pl_btc->push_back(pp);
          }
        }

        vector<STD> stds_vec;
        std_manager->GenerateSTDescs(pl_btc, stds_vec, keyframes_tem->at(up-1)->id);
        std_manager->AddSTDescs(stds_vec);
      }
      std_manager->config_setting_.skip_near_num_ = -(std_manager->plane_cloud_vec_.size()+10);

      cout << "Read " << fname << " done." << "\n\n";
    }

    // Reject invalid cross-session graph indices before building GTSAM factors.
    if(rclcpp::ok()) for(const auto &edge:edges.edges) {
      if(edge.m1<0 || edge.m2<0 || size_t(edge.m1)>=multimap_scanPoses.size() ||
         size_t(edge.m2)>=multimap_scanPoses.size()) throw std::runtime_error("Invalid saved edge session");
      for(size_t i=0;i<edge.ids1.size();++i)
        if(edge.ids1[i]<0 || edge.ids2[i]<0 || size_t(edge.ids1[i])>=multimap_scanPoses[edge.m1]->size() ||
           size_t(edge.ids2[i])>=multimap_scanPoses[edge.m2]->size())
          throw std::runtime_error("Invalid saved edge pose index");
    }
    vector<int> ids_all;
    for(int fn=0; fn<fnames.size() && rclcpp::ok(); fn++)
      ids_all.push_back(fn);

    // gtsam::Values initial;
    // gtsam::NonlinearFactorGraph graph;
    // vector<int> ids_cnct, stepsizes;
    // Eigen::Matrix<double, 6, 1> v6_init;
    // v6_init << 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4;
    // gtsam::noiseModel::Diagonal::shared_ptr odom_noise = gtsam::noiseModel::Diagonal::Variances(gtsam::Vector(v6_init));
    // build_graph(initial, graph, ids_all.back(), edges, odom_noise, ids_cnct, stepsizes, 1);

    // gtsam::ISAM2Params parameters;
    // parameters.relinearizeThreshold = 0.01;
    // parameters.relinearizeSkip = 1;
    // gtsam::ISAM2 isam(parameters);
    // isam.update(graph, initial);

    // for(int i=0; i<5; i++) isam.update();
    // gtsam::Values results = isam.calculateEstimate();
    // int resultsize = results.size();
    // int idsize = ids_cnct.size();
    // for(int ii=0; ii<idsize; ii++)
    // {
    //   int tip = ids_cnct[ii];
    //   for(int j=stepsizes[ii]; j<stepsizes[ii+1]; j++)
    //   {
    //     int ord = j - stepsizes[ii];
    //     multimap_scanPoses[tip]->at(ord)->set_state(results.at(j).cast<gtsam::Pose3>());
    //   }
    // }
    // for(int ii=0; ii<idsize; ii++)
    // {
    //   int tip = ids_cnct[ii];
    //   for(Keyframe *kf: *multimap_keyframes[tip])
    //     kf->x0 = multimap_scanPoses[tip]->at(kf->id)->x;
    // }

    ResultOutput::instance().pub_globalmap(multimap_keyframes, ids_all, pub_pmap);

    printf("All the maps are loaded\n");
  }

};

class Initialization
{
public:
  static Initialization &instance()
  {
    static Initialization inst;
    return inst;
  }

  void align_gravity(vector<IMUST> &xs)
  {
    Eigen::Vector3d g0 = xs[0].g;
    if(!(g0.norm()>0) || !g0.allFinite()) return;
    Eigen::Vector3d n0 = g0 / g0.norm();
    Eigen::Vector3d n1(0, 0, 1);
    if(n0[2] < 0)
      n1[2] = -1;

    Eigen::Vector3d rotvec = n0.cross(n1);
    double rnorm = rotvec.norm();
    if(rnorm == 0.0) return;  // already aligned
    rotvec = rotvec / rnorm;

    Eigen::AngleAxisd angaxis(asin(std::min(1.0,rnorm)), rotvec);
    Eigen::Matrix3d rot = angaxis.matrix();
    g0 = rot * g0;

    Eigen::Vector3d p0 = xs[0].p;
    for(int i=0; i<xs.size(); i++)
    {
      xs[i].p = rot * (xs[i].p - p0) + p0;
      xs[i].R = rot * xs[i].R;
      xs[i].v = rot * xs[i].v;
      xs[i].g = g0;
      if(correct_covariance) {
        // Conditional on the estimated alignment transform being held fixed.
        Eigen::Matrix<double,DIM,DIM> A=Eigen::Matrix<double,DIM,DIM>::Identity();
        A.block<3,3>(3,3)=rot; A.block<3,3>(6,6)=rot;
        xs[i].cov=(A*xs[i].cov*A.transpose()).eval();
      }
    }

  }

  bool single_deskew=true;
  void motion_blur(pcl::PointCloud<PointType> &pl, PVec &pvec, IMUST xc, IMUST xl, deque<sensor_msgs::msg::Imu::SharedPtr> &imus, double pcl_beg_time, IMUST &extrin_para)
  {
    xc.bg = xl.bg; xc.ba = xl.ba;
    Eigen::Vector3d acc_imu, angvel_avr, acc_avr, vel_imu(xc.v), pos_imu(xc.p);
    Eigen::Matrix3d R_imu(xc.R);
    vector<IMUST> imu_poses;

    for(auto it_imu=imus.end()-1; it_imu!=imus.begin(); it_imu--)
    {
      sensor_msgs::msg::Imu &head = **(it_imu-1);
      sensor_msgs::msg::Imu &tail = **(it_imu);

      angvel_avr << 0.5*(head.angular_velocity.x + tail.angular_velocity.x),
                    0.5*(head.angular_velocity.y + tail.angular_velocity.y),
                    0.5*(head.angular_velocity.z + tail.angular_velocity.z);
      acc_avr << 0.5*(head.linear_acceleration.x + tail.linear_acceleration.x),
                 0.5*(head.linear_acceleration.y + tail.linear_acceleration.y),
                 0.5*(head.linear_acceleration.z + tail.linear_acceleration.z);

      angvel_avr -= xc.bg;
      acc_avr = acc_avr * imupre_scale_gravity - xc.ba;

      double dt = toSec(head.header.stamp) - toSec(tail.header.stamp);
      // Invert the forward step: acceleration was evaluated at R_head,
      // not R_tail. dt here is negative.
      R_imu = R_imu * Exp(angvel_avr, dt);
      acc_imu = R_imu * acc_avr + xc.g;
      pos_imu = pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt;
      vel_imu = vel_imu + acc_imu * dt;

      double offt = toSec(head.header.stamp) - pcl_beg_time;
      imu_poses.emplace_back(offt, R_imu, pos_imu, vel_imu, angvel_avr, acc_imu);
    }

    pointVar pv; pv.var.setIdentity();
    if(point_notime)
    {
      for(PointType &ap: pl.points)
      {
        pv.pnt << ap.x, ap.y, ap.z;
        pv.pnt = extrin_para.R * pv.pnt + extrin_para.p;
        pvec.push_back(pv);
      }
      return;
    }
    auto it_pcl = pl.end() - 1;
    // for(auto it_kp=imu_poses.end(); it_kp!=imu_poses.begin(); it_kp--)
    for(auto it_kp=imu_poses.begin(); it_kp!=imu_poses.end(); it_kp++)
    {
      // IMUST &head = *(it_kp - 1);
      IMUST &head = *it_kp;
      R_imu = head.R;
      acc_imu = head.ba;
      vel_imu = head.v;
      pos_imu = head.p;
      angvel_avr = head.bg;

      for(; it_pcl->curvature > head.t || (single_deskew && it_pcl->curvature==head.t); it_pcl--)
      {
        double dt = it_pcl->curvature - head.t;
        Eigen::Matrix3d R_i = R_imu * Exp(angvel_avr, dt);
        Eigen::Vector3d T_ei = pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt - xc.p;

        Eigen::Vector3d P_i(it_pcl->x, it_pcl->y, it_pcl->z);
        Eigen::Vector3d P_compensate = xc.R.transpose() * (R_i * (extrin_para.R * P_i + extrin_para.p) + T_ei);

        pv.pnt = P_compensate;
        pvec.push_back(pv);
        if(it_pcl == pl.begin()) { if(single_deskew) return; break; }
      }

    }
  }

  int motion_init(vector<pcl::PointCloud<PointType>::Ptr> &pl_origs, vector<deque<sensor_msgs::msg::Imu::SharedPtr>> &vec_imus, vector<double> &beg_times, Eigen::MatrixXd *hess, LidarFactor &voxhess, vector<IMUST> &x_buf, unordered_map<VOXEL_LOC, OctoTree*> &surf_map, unordered_map<VOXEL_LOC, OctoTree*> &surf_map_slide, vector<PVecPtr> &pvec_buf, int win_size, vector<vector<SlideWindow*>> &sws, IMUST &x_curr, deque<IMU_PRE*> &imu_pre_buf, IMUST &extrin_para)
  {
    PLV(3) pwld;
    double last_g_norm = x_buf[0].g.norm();
    int converge_flag = 0;

    double min_eigen_value_orig = min_eigen_value;
    vector<double> eigen_value_array_orig = plane_eigen_value_thre;

    min_eigen_value = 0.02;
    for(double &iter: plane_eigen_value_thre)
      iter = 1.0 / 4;

    double t0 = get_time_sec();
    double converge_thre = 0.05;
    int converge_times = 0;
    double cost0=NAN,cost1=NAN;
    int checked=0,stop=0,attemptIters=0;
    bool is_degrade = true;
    Eigen::Vector3d eigvalue; eigvalue.setZero();
    for(int iterCnt = 0; iterCnt < 10; iterCnt++)
    {
      if(converge_flag == 1)
      {
        min_eigen_value = min_eigen_value_orig;
        plane_eigen_value_thre = eigen_value_array_orig;
      }

      vector<OctoTree*> octos;
      for(auto iter=surf_map.begin(); iter!=surf_map.end(); ++iter)
      {
        iter->second->tras_ptr(octos);
        iter->second->clear_slwd(sws[0]);
        delete iter->second;
      }
      for(int i=0; i<octos.size(); i++)
        delete octos[i];
      surf_map.clear(); octos.clear(); surf_map_slide.clear();

      for(int i=0; i<win_size; i++)
      {
        pwld.clear();
        pvec_buf[i]->clear();
        int l = i==0 ? i : i - 1;
        motion_blur(*pl_origs[i], *pvec_buf[i], x_buf[i], x_buf[l], vec_imus[i], beg_times[i], extrin_para);

        if(converge_flag == 1)
        {
          for(pointVar &pv: *pvec_buf[i])
          {
            if(correct_covariance) {
              // motion_blur returns points in the end IMU frame. The noise
              // model uses the compensated ray in the end LiDAR frame.
              Eigen::Vector3d ray=extrin_para.R.transpose()*(pv.pnt-extrin_para.p);
              calcBodyVar(ray,dept_err,beam_err,pv.var);
              pv.var=extrin_para.R*pv.var*extrin_para.R.transpose();
            } else calcBodyVar(pv.pnt,dept_err,beam_err,pv.var);
          }
          pvec_update(pvec_buf[i], x_buf[i], pwld);
        }
        else
        {
          for(pointVar &pv: *pvec_buf[i])
            pwld.push_back(x_buf[i].R * pv.pnt + x_buf[i].p);
        }

        cut_voxel(surf_map, pvec_buf[i], i, surf_map_slide, win_size, pwld, sws[0]);
      }

      // LidarFactor voxhess(win_size);
      voxhess.clear(); voxhess.win_size = win_size;
      for(auto iter=surf_map.begin(); iter!=surf_map.end(); ++iter)
      {
        iter->second->recut(win_size, x_buf, sws[0]);
        iter->second->tras_opt(voxhess);
      }

      ++attemptIters;
      if(voxhess.plvec_voxels.size() < 10) {stop=1;break;}
      LI_BA_OptimizerGravity opt_lsv;
      vector<double> resis;
      opt_lsv.damping_iter(x_buf, voxhess, imu_pre_buf, resis, hess, 3);
      if(hess->size()==0 || resis.size()<2 || !std::isfinite(resis[0]) ||
         !std::isfinite(resis[1]) || resis[0]==0) { stop=2;converge_flag=0; break; }
      cost0=resis[0];cost1=resis[1];
      jump::trace.emit("init_iter",iterCnt,voxhess.plvec_voxels.size(),cost0,cost1,x_buf[0].g.norm());
      Eigen::Matrix3d nnt; nnt.setZero();

      printf("%d: %lf %lf %lf: %lf %lf\n", iterCnt, x_buf[0].g[0], x_buf[0].g[1], x_buf[0].g[2], x_buf[0].g.norm(), fabs(resis[0] - resis[1]) / resis[0]);

      for(int i=0; i<win_size-1; i++)
        delete imu_pre_buf[i];
      imu_pre_buf.clear();

      for(int i=1; i<win_size; i++)
      {
        imu_pre_buf.push_back(new IMU_PRE(x_buf[i-1].bg, x_buf[i-1].ba));
        imu_pre_buf.back()->push_imu(vec_imus[i]);
      }

      if(fabs(resis[0] - resis[1]) / resis[0] < converge_thre && iterCnt >= 2)
      {
        for(Eigen::Matrix3d &iter: voxhess.eig_vectors)
        {
          Eigen::Vector3d v3 = iter.col(0);
          nnt += v3 * v3.transpose();
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(nnt);
        ++checked; eigvalue = saes.eigenvalues();
        is_degrade = eigvalue[0] < 15 ? true : false;

        converge_thre = 0.01;
        if(converge_flag == 0)
        {
          align_gravity(x_buf);
          converge_flag = 1;
          continue;
        }
        else
          break;
      }
    }

    min_eigen_value=min_eigen_value_orig;
    plane_eigen_value_thre=eigen_value_array_orig;
    x_curr = x_buf[win_size - 1];
    double gnm = x_curr.g.norm();
    jump::trace.emit("init_result",win_size,imu_pre_buf.size(),voxhess.plvec_voxels.size(),
        eigvalue,gnm,cost0,cost1,converge_flag,int(is_degrade),checked,stop,attemptIters,beg_times.front());
    if(!std::isfinite(gnm) || is_degrade || gnm < 9.6 || gnm > 10.0)
    {
      converge_flag = 0;
    }
    if(converge_flag == 0)
    {
      vector<OctoTree*> octos;
      for(auto iter=surf_map.begin(); iter!=surf_map.end(); ++iter)
      {
        iter->second->tras_ptr(octos);
        iter->second->clear_slwd(sws[0]);
        delete iter->second;
      }
      for(int i=0; i<octos.size(); i++)
        delete octos[i];
      surf_map.clear(); octos.clear(); surf_map_slide.clear();
    }

    printf("mn: %lf %lf %lf\n", eigvalue[0], eigvalue[1], eigvalue[2]);
    Eigen::Vector3d angv(vec_imus[0][0]->angular_velocity.x, vec_imus[0][0]->angular_velocity.y, vec_imus[0][0]->angular_velocity.z);
    Eigen::Vector3d acc(vec_imus[0][0]->linear_acceleration.x, vec_imus[0][0]->linear_acceleration.y, vec_imus[0][0]->linear_acceleration.z);
    acc *= 9.8;

    pl_origs.clear(); vec_imus.clear(); beg_times.clear();
    double t1 = get_time_sec();
    printf("init time: %lf\n", t1 - t0);

    // align_gravity(x_buf);
    if(wanted(pub_init)) {
    pcl::PointCloud<PointType> pcl_send; PointType pt;
    for(int i=0; i<win_size; i++)
    for(pointVar &pv: *pvec_buf[i])
    {
      Eigen::Vector3d vv = x_buf[i].R * pv.pnt + x_buf[i].p;
      pt.x = vv[0]; pt.y = vv[1]; pt.z = vv[2];
      pcl_send.push_back(pt);
    }
    pub_pl_func(pcl_send, pub_init);
    }

    return converge_flag;
  }

};

class VOXEL_SLAM
{
public:

  IMUST x_curr, extrin_para;
  IMUEKF odom_ekf;
  bool static_init=false, stationary_confirmed=false;
  review::StaticLimits limits;
  review::StationaryWindow stationary;
  vector<pcl::PointCloud<PointType>::Ptr> stationary_clouds;
  vector<deque<ImuPtr>> stationary_intervals;
  vector<double> stationary_ends;
  int matched=0;
  bool gis_diagnostics=false, gis_project=false, gis_keep_tracking=false;
  bool gis_legacy_normal_gate=false;
  int gis_min_rank=4, gis_min_matches=30, gis_partial_max_scans=20;
  double gis_length_m=1.0, gis_relative=0.01, gis_absolute=1e-6;
  gis::Spectrum gis_spectrum;
  int delay_scans=0;
  bool frozen_delay=false;
  static size_t planeLeaves(const OctoTree* root) {
    if(!root->octo_state) return root->plane.is_plane;
    size_t total=0;
    for(auto child:root->leaves) if(child) total+=planeLeaves(child);
    return total;
  }
  int gis_projected_iterations=0, gis_invalid_iterations=0;
  Eigen::Vector3d normal_eigenvalues=Eigen::Vector3d::Zero();

  void latch_failure(const string &reason) {
    { std::lock_guard<std::mutex> guard(mBuf); input_fault=reason; }
    report_status("fault:"+reason+":restart_required",true);
  }
  bool valid_state(const IMUST &x) {
    if(!(std::isfinite(x.t) && review::rigid(x.R) && x.p.allFinite() && x.v.allFinite() &&
         x.bg.allFinite() && x.ba.allFinite() && x.g.allFinite() && x.cov.allFinite())) return false;
#ifndef NDEBUG
    if(!x.cov.isApprox(x.cov.transpose(),1e-7)) return false;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,DIM,DIM>> es(x.cov,Eigen::EigenvaluesOnly);
    if(es.info()!=Eigen::Success || es.eigenvalues().minCoeff() < -1e-10) return false;
#endif
    return true;
  }

  unordered_map<VOXEL_LOC, OctoTree*> surf_map, surf_map_slide;
  double down_size;

  int win_size;
  vector<IMUST> x_buf;
  vector<PVecPtr> pvec_buf;
  deque<IMU_PRE*> imu_pre_buf;
  int win_count = 0, win_base = 0;
  vector<vector<SlideWindow*>> sws;

  vector<ScanPose*> *scanPoses;
  mutex mtx_loop;
  deque<ScanPose*> buf_lba2loop, buf_lba2loop_tem;
  vector<Keyframe*> *keyframes;
  std::atomic<int> loop_detect{0};
  unordered_map<VOXEL_LOC, OctoTree*> map_loop;
  IMUST dx;
  pcl::PointCloud<PointType>::Ptr pl_kdmap;
  pcl::KdTreeFLANN<PointType> kd_keyframes;
  std::atomic<int> history_kfsize{0};
  vector<OctoTree*> octos_release;
  std::atomic<int> reset_flag{0};
  std::atomic<int> g_update{0};
  int thread_num = 5;
  int gba_thread_num = 5;
  int degrade_bound = 10;
  vector<double> configured_plane_ratios;
  double configured_min_eigen=0;

  vector<vector<ScanPose*>*> multimap_scanPoses;
  vector<vector<Keyframe*>*> multimap_keyframes;
  std::atomic<int> gba_flag{0};
  std::atomic<bool> loop_done{false}, sessions_ready{false}, gba_stopped{false};
  int gba_size = 0;
  vector<int> cnct_map;
  mutex mtx_keyframe;
  PGO_Edges gba_edges1, gba_edges2;
  std::atomic<bool> is_finish{false}, odometry_stopped{false};

  vector<string> sessionNames;
  string bagname, savepath;
  int is_save_map;

  VOXEL_SLAM(rclcpp::Node::SharedPtr n)
  {
    double cov_gyr, cov_acc, rand_walk_gyr, rand_walk_acc;
    vector<double> vecR(9), vecT(3);
    scanPoses = new vector<ScanPose*>();
    keyframes = new vector<Keyframe*>();

    auto &tr=jump::trace;
    get_param<bool>(n,"Trace/enabled",tr.active,false);
    get_param<bool>(n,"Trace/common_gate",tr.common,false);
    get_param<int>(n,"Trace/first",tr.first,160);
    get_param<int>(n,"Trace/last",tr.last,299);
    get_param<string>(n,"Trace/path",tr.path,"");
    get_param<string>(n,"Trace/dataset",tr.dataset,"");
    get_param<int>(n,"Trace/delay_scans",delay_scans,0);
    get_param<bool>(n,"Trace/frozen",frozen_delay,false);
    if(delay_scans<0 || delay_scans>30 || (delay_scans && !tr.active))
      throw std::invalid_argument("finite diagnostic only");
    tr.start();
    get_param<bool>(n,"Model/single_deskew",odom_ekf.single_deskew,true);
    Initialization::instance().single_deskew=odom_ekf.single_deskew;
    get_param<bool>(n,"Model/correct_covariance",correct_covariance,true);
    get_param<bool>(n,"GIS/diagnostics",gis_diagnostics,false);
    get_param<bool>(n,"GIS/project_weak_directions",gis_project,false);
    get_param<bool>(n,"GIS/keep_tracking_in_degeneracy",gis_keep_tracking,false);
    get_param<bool>(n,"GIS/legacy_normal_gate",gis_legacy_normal_gate,false);
    get_param<int>(n,"GIS/min_rank_for_tracking",gis_min_rank,4);
    get_param<int>(n,"GIS/min_matches",gis_min_matches,30);
    get_param<int>(n,"GIS/partial_max_scans",gis_partial_max_scans,20);
    get_param<double>(n,"GIS/rotation_length_m",gis_length_m,1.0);
    get_param<double>(n,"GIS/relative_eigen_threshold",gis_relative,0.01);
    get_param<double>(n,"GIS/absolute_eigen_threshold",gis_absolute,1e-6);
    get_param<bool>(n,"GIS/curvature_refinement",gis::surface.enabled,false);
    get_param<double>(n,"GIS/radius_m",gis::surface.radius_m,0.0);
    get_param<double>(n,"GIS/max_sagitta_m",gis::surface.max_sagitta_m,0.005);
    get_param<double>(n,"GIS/max_plane_rms_m",gis::surface.max_rms_m,0.02);
    get_param<int>(n,"GIS/min_refinement_support",gis::surface.min_support,40);
    if(!std::isfinite(gis_length_m) || !(gis_length_m>0) ||
       !std::isfinite(gis_relative) || gis_relative<0 || gis_relative>=1 ||
       !std::isfinite(gis_absolute) || gis_absolute<0 ||
       gis_min_rank<1 || gis_min_rank>6 || gis_min_matches<1 ||
       gis_partial_max_scans<0 || gis_partial_max_scans>1000000 ||
       !std::isfinite(gis::surface.radius_m) || gis::surface.radius_m<0 ||
       !std::isfinite(gis::surface.max_sagitta_m) || !(gis::surface.max_sagitta_m>0) ||
       !std::isfinite(gis::surface.max_rms_m) || !(gis::surface.max_rms_m>0) ||
       gis::surface.min_support<3 || (gis_keep_tracking && !gis_project) ||
       (gis_legacy_normal_gate && (!gis_project || gis_keep_tracking)))
      throw std::invalid_argument("Invalid GIS research configuration");
    n->declare_parameter<bool>("finish",false);
    string lid_topic, imu_topic;
    get_param<string>(n, "General/lid_topic", lid_topic, "/livox/lidar");
    get_param<string>(n, "General/imu_topic", imu_topic, "/livox/imu");
    get_param<string>(n, "General/bagname", bagname, "site3_handheld_4");
    get_param<string>(n, "General/save_path", savepath, "");
    get_param<int>(n, "General/lidar_type", feat.lidar_type, 0);
    get_param<double>(n, "General/blind", feat.blind, 0.1);
    get_param<int>(n, "General/point_filter_num", feat.point_filter_num, 3);
    double blind_m=-1;
    get_param<double>(n,"General/blind_m",blind_m,-1.0);
    if(!std::isfinite(blind_m) || (blind_m<0 && blind_m!=-1)) throw std::invalid_argument("Invalid blind_m");
    if(blind_m>=0) feat.blind=blind_m; // both inputs are metres; squared once below
    get_param<vector<double>>(n, "General/extrinsic_tran", vecT, vector<double>());
    get_param<vector<double>>(n, "General/extrinsic_rota", vecR, vector<double>());
    get_param<int>(n, "General/is_save_map", is_save_map, 0);

    get_param<int>(n,"General/reject_tag_mask",feat.reject_tag_mask,0);
    get_param<bool>(n,"Sync/verify_timebase",feat.verify_timebase,true);
    get_param<int>(n,"Sync/timebase_tolerance_ns",feat.timebase_tolerance_ns,1000);
    get_param<string>(n,"Sync/pc2_time_field",feat.pc2_time_field,"timestamp");
    get_param<string>(n,"Sync/pc2_time_format",feat.pc2_time_format,"absolute_ns");
    if(feat.timebase_tolerance_ns<0 || feat.timebase_tolerance_ns>1000000 ||
       feat.pc2_time_field.empty() ||
       (feat.pc2_time_format!="absolute_ns" && feat.pc2_time_format!="absolute_s" &&
        feat.pc2_time_format!="relative_ns" && feat.pc2_time_format!="relative_s"))
      throw std::invalid_argument("Invalid Livox time configuration");
    if(feat.reject_tag_mask<0 || feat.reject_tag_mask>255) throw std::invalid_argument("Invalid Livox tag mask");
    get_param<double>(n,"Sync/max_imu_gap_s",max_imu_gap_s,0.02);
    get_param<double>(n,"Sync/max_scan_s",max_scan_s,0.11);
    feat.max_scan_duration=max_scan_s;
    get_param<double>(n,"Sync/max_overlap_s",feat.max_overlap_s,0.001);
    if(!std::isfinite(feat.max_overlap_s) || feat.max_overlap_s<0 || feat.max_overlap_s>=max_scan_s)
      throw std::invalid_argument("Invalid scan overlap tolerance");
    get_param<double>(n,"Sync/stream_timeout_s",stream_timeout_s,1.0);
    if(!std::isfinite(stream_timeout_s) || !(stream_timeout_s>0))
      throw std::invalid_argument("Sync.stream_timeout_s must be finite and positive");
    if(feat.lidar_type<LIVOX || feat.lidar_type>LIVOX_LEGACY || vecT.size()!=3 || vecR.size()!=9 || feat.point_filter_num<=0 || !(feat.blind>=0) ||
       !(max_imu_gap_s>0 && max_scan_s>0))
      throw std::invalid_argument("Invalid extrinsic dimensions, sampling or timing");
    string imu_reliability,lidar_reliability;
    get_param<string>(n,"Sync/imu_reliability",imu_reliability,"reliable");
    get_param<string>(n,"Sync/lidar_reliability",lidar_reliability,"reliable");
    auto input_qos=[](size_t depth,const string &mode) {
      rclcpp::QoS qos{rclcpp::KeepLast(depth)};
      if(mode=="best_effort") qos.best_effort();
      else if(mode=="reliable") qos.reliable();
      else throw std::invalid_argument("Invalid input reliability");
      return qos;
    };
    const auto lidar_qos=input_qos(10,lidar_reliability);
    sub_imu = n->create_subscription<sensor_msgs::msg::Imu>(
      imu_topic,input_qos(400,imu_reliability),
      [](const sensor_msgs::msg::Imu::ConstSharedPtr msg){ imu_handler(msg); });
    if(feat.lidar_type == LIVOX)
#ifdef VOXELSLAM_WITH_LIVOX
      sub_pcl_livox = n->create_subscription<livox_ros_driver2::msg::CustomMsg>(
        lid_topic,lidar_qos,
        [](const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg){ pcl_handler(msg); });
#else
    {
      RCLCPP_FATAL(n->get_logger(),
        "lidar_type 0 (Livox CustomMsg) requested, but voxel_slam was built "
        "without livox_ros_driver2. Rebuild with the driver available.");
      exit(1);
    }
#endif
    else if(feat.lidar_type==LIVOX_LEGACY) {
#ifdef VOXELSLAM_WITH_LEGACY_LIVOX
      sub_pcl_livox_legacy=n->create_subscription<livox_interfaces::msg::CustomMsg>(lid_topic,lidar_qos,
        [](const livox_interfaces::msg::CustomMsg::ConstSharedPtr msg){pcl_handler(msg);});
#else
      throw std::invalid_argument("lidar_type 7 requires -DVOXELSLAM_ENABLE_LEGACY_LIVOX=ON and livox_interfaces");
#endif
    }
    else
      sub_pcl = n->create_subscription<sensor_msgs::msg::PointCloud2>(
        lid_topic,lidar_qos,
        [](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg){ pcl_handler(msg); });
    string unit;
    get_param<string>(n,"General/accel_unit",unit,"g");
    if(unit!="g" && unit!="mps2") throw std::invalid_argument("Specify accel_unit g or mps2");
    odom_ekf.scale_gravity=(unit=="g" ? G_m_s2 : 1.0);
    get_param<bool>(n,"General/static_init",static_init,false);
    get_param<bool>(n,"General/stationary_confirmed",stationary_confirmed,false);
    get_param<double>(n,"Static/mean_rate",limits.mean_rate,0.03);
    get_param<double>(n,"Static/rate_std",limits.rate_std,0.02);
    get_param<double>(n,"Static/gravity_error",limits.gravity_error,0.30);
    get_param<double>(n,"Static/accel_std",limits.accel_std,0.20);
    get_param<int>(n,"Static/samples",limits.samples,100);
    if(static_init && !stationary_confirmed)
      throw std::invalid_argument("Static initialization requires external General.stationary_confirmed=true");
    if(!(limits.mean_rate>0 && limits.rate_std>0 && limits.gravity_error>0 &&
         limits.gravity_error<G_m_s2 && limits.accel_std>0 && limits.samples>=2))
      throw std::invalid_argument("Invalid stationary-window limits");

    get_param<double>(n, "Odometry/cov_gyr", cov_gyr, 0.1);
    get_param<double>(n, "Odometry/cov_acc", cov_acc, 0.1);
    get_param<double>(n, "Odometry/rdw_gyr", rand_walk_gyr, 1e-4);
    get_param<double>(n, "Odometry/rdw_acc", rand_walk_acc, 1e-4);
    get_param<double>(n, "Odometry/down_size", down_size, 0.1);
    get_param<double>(n, "Odometry/dept_err", dept_err, 0.02);
    get_param<double>(n, "Odometry/beam_err", beam_err, 0.05);
    get_param<double>(n, "Odometry/voxel_size", voxel_size, 1);
    get_param<double>(n, "Odometry/min_eigen_value", min_eigen_value, 0.0025);
    get_param<int>(n, "Odometry/degrade_bound", degrade_bound, 10);
    get_param<int>(n, "Odometry/point_notime", point_notime, 0);
    odom_ekf.point_notime = point_notime;

    const auto positive_finite=[](double x){return std::isfinite(x) && x>0;};
    for(double value : {cov_gyr,cov_acc,rand_walk_gyr,rand_walk_acc,down_size,dept_err,beam_err,voxel_size,min_eigen_value})
      if(!positive_finite(value)) throw std::invalid_argument("Invalid odometry noise or geometry parameter");
    if(!std::isfinite(feat.blind) || !std::isfinite(max_scan_s) || !std::isfinite(max_imu_gap_s))
      throw std::invalid_argument("Invalid input limits");
    feat.blind = feat.blind * feat.blind;
    odom_ekf.cov_gyr << cov_gyr, cov_gyr, cov_gyr;
    odom_ekf.cov_acc << cov_acc, cov_acc, cov_acc;
    odom_ekf.cov_bias_gyr << rand_walk_gyr, rand_walk_gyr, rand_walk_gyr;
    odom_ekf.cov_bias_acc << rand_walk_acc, rand_walk_acc, rand_walk_acc;
    odom_ekf.Lid_offset_to_IMU  << vecT[0], vecT[1], vecT[2];
    odom_ekf.Lid_rot_to_IMU << vecR[0], vecR[1], vecR[2],
                            vecR[3], vecR[4], vecR[5],
                            vecR[6], vecR[7], vecR[8];
    extrin_para.R = odom_ekf.Lid_rot_to_IMU;
    extrin_para.p = odom_ekf.Lid_offset_to_IMU;
    if(!extrin_para.R.allFinite() || !extrin_para.p.allFinite() ||
       !(extrin_para.R.transpose()*extrin_para.R).isApprox(Eigen::Matrix3d::Identity(),1e-6) ||
       std::abs(extrin_para.R.determinant()-1)>1e-6)
      throw std::invalid_argument("LiDAR-to-IMU extrinsic must be a rigid transform");
    navigation.configure(n,extrin_para);
    get_param<bool>(n,"Performance/enabled",review::perf.enabled,false);
    get_param<double>(n,"Performance/interval_s",review::perf.interval,5.0);
    if(!(review::perf.interval>0)) throw std::invalid_argument("Performance.interval_s must be positive");
    review::perf.since=get_time_sec();
    min_point << 5, 5, 5, 5;

    get_param<int>(n, "LocalBA/win_size", win_size, 10);
    get_param<int>(n, "LocalBA/max_layer", max_layer, 2);
    get_param<double>(n, "LocalBA/cov_gyr", cov_gyr, 0.1);
    get_param<double>(n, "LocalBA/cov_acc", cov_acc, 0.1);
    get_param<double>(n, "LocalBA/rdw_gyr", rand_walk_gyr, 1e-4);
    get_param<double>(n, "LocalBA/rdw_acc", rand_walk_acc, 1e-4);
    get_param<vector<double>>(n, "LocalBA/plane_eigen_value_thre", plane_eigen_value_thre, vector<double>({1, 1, 1, 1}));
    get_param<double>(n, "LocalBA/imu_coef", imu_coef, 1e-4);
    get_param<int>(n, "LocalBA/thread_num", thread_num, 5);
    get_param<int>(n, "GBA/thread_num", gba_thread_num, 5);
    if(gba_thread_num<1) throw std::invalid_argument("GBA.thread_num must be positive");

    if(win_size<3 || max_layer<0 || max_layer>3 || thread_num<1 ||
       plane_eigen_value_thre.size()<=size_t(max_layer) || !(down_size>0 && voxel_size>0) ||
       !(imu_coef>0) || degrade_bound<0 ||
       !std::all_of(plane_eigen_value_thre.begin(),plane_eigen_value_thre.end(),[](double v){return std::isfinite(v) && v>0;}))
      throw std::invalid_argument("Invalid window, noise weight, voxel or layer configuration");
    for(double &iter: plane_eigen_value_thre) iter = 1.0 / iter;
    // for(double &iter: plane_eigen_value_thre) iter = 1.0 / iter;

    configured_plane_ratios=plane_eigen_value_thre;
    configured_min_eigen=min_eigen_value;
    for(double value : {cov_gyr,cov_acc,rand_walk_gyr,rand_walk_acc,imu_coef})
      if(!positive_finite(value)) throw std::invalid_argument("Invalid local BA noise or weight");
    noiseMeas.setZero(); noiseWalk.setZero();
    noiseMeas.diagonal() << cov_gyr, cov_gyr, cov_gyr,
                            cov_acc, cov_acc, cov_acc;
    noiseWalk.diagonal() <<
    rand_walk_gyr, rand_walk_gyr, rand_walk_gyr,
    rand_walk_acc, rand_walk_acc, rand_walk_acc;


    if(savepath.empty()) throw std::invalid_argument("General.save_path must be set");
    if(savepath.back()!='/') savepath+='/';
    if(bagname.empty() || bagname=="." || bagname==".." || bagname.find('/')!=string::npos)
      throw std::invalid_argument("Use a single session name");
    if(is_save_map && !std::filesystem::create_directories(savepath+bagname))
      throw std::runtime_error("Map session exists. Choose a new General.bagname");
    sws.resize(thread_num);
    cout << "bagname: " << bagname << endl;
  }

  // The point-to-plane alignment for odometry
  bool lio_state_estimation(PVecPtr pptr)
  {
    IMUST x_prop = x_curr;
    auto &tr=jump::trace; if(tr.active) {
      tr.state("prop",x_prop);
      size_t count=0;
      for(auto &root:surf_map) count+=planeLeaves(root.second);
      tr.emit("population",pptr->size(),count);
    }

    const int num_max_iter = 4;
    bool EKF_stop_flg = 0, flg_EKF_converged = 0;
    Eigen::Matrix<double, DIM, DIM> G, H_T_H, I_STATE;
    G.setZero(); H_T_H.setZero(); I_STATE.setIdentity();
    int rematch_num = 0;
    int match_num = 0;

    int psize = pptr->size();
    vector<OctoTree*> octos;
    octos.resize(psize, nullptr);

    Eigen::Matrix3d nnt;
    Eigen::Matrix<double, DIM, DIM> cov_inv = x_curr.cov.inverse();
    gis_projected_iterations=0;
    gis_invalid_iterations=0;
    for(int iterCount=0; iterCount<num_max_iter; iterCount++)
    {
      Eigen::Matrix<double, 6, 6> HTH; HTH.setZero();
      Eigen::Matrix<double, 6, 1> HTz; HTz.setZero();
      Eigen::Matrix3d rot_var = x_curr.cov.block<3, 3>(0, 0);
      Eigen::Matrix3d tsl_var = x_curr.cov.block<3, 3>(3, 3);
      match_num = 0;
      nnt.setZero();

      for(int i=0; i<psize; i++)
      {
        pointVar &pv = pptr->at(i);
        Eigen::Matrix3d phat = hat(pv.pnt);
        Eigen::Matrix3d var_world = correct_covariance ? review::point_covariance(x_curr.R,pv.var,phat,x_curr.cov.block<6,6>(0,0))
              : Eigen::Matrix3d(x_curr.R * pv.var * x_curr.R.transpose() + phat * rot_var * phat.transpose() + tsl_var);
        Eigen::Vector3d wld = x_curr.R * pv.pnt + x_curr.p;

        double sigma_d = 0;
        Plane* pla = nullptr;
        int flag = 0;
        if(octos[i] != nullptr && octos[i]->inside(wld))
        {
          double max_prob = 0;
          flag = octos[i]->match(wld, pla, max_prob, var_world, sigma_d, octos[i]);
        }
        else
        {
          flag = match(surf_map, wld, pla, var_world, sigma_d, octos[i]);
        }

        if(flag)
        // if(pla != nullptr)
        {
          Plane &pp = *pla;
          double R_inv = 1.0 / (0.0005 + sigma_d);
          double resi = pp.normal.dot(wld - pp.center);

          Eigen::Matrix<double, 6, 1> jac;
          jac.head(3) = phat * x_curr.R.transpose() * pp.normal;
          jac.tail(3) = pp.normal;
          HTH += R_inv * jac * jac.transpose();
          HTz -= R_inv * jac * resi;
          nnt += pp.normal * pp.normal.transpose();
          if(tr.active) tr.match(i,octos[i]->voxel_center,4*octos[i]->quater_length,pv.pnt,pp.normal,pp.center,resi,R_inv);
          match_num++;
        }

      }

      if(tr.active) {
        tr.it=iterCount;tr.summarize();tr.state("before",x_curr);
        tr.emit("raw_lidar",match_num,HTH,HTz,nnt,gis_length_m,gis_relative,gis_absolute,int(gis_project));
      }
      if(gis_diagnostics || gis_project) {
        gis_spectrum=gis::analyze(HTH,HTz,match_num,gis_length_m,gis_relative,gis_absolute,gis_project);
        if(gis_project && gis_spectrum.valid && gis_spectrum.rank<6) ++gis_projected_iterations;
        if(gis_project && !gis_spectrum.valid) {
          ++gis_invalid_iterations;
          HTH.setZero(); HTz.setZero();
        }
      }
      if(tr.active && (gis_diagnostics||gis_project))
        tr.emit("spectrum",int(gis_spectrum.valid),gis_spectrum.rank,gis_spectrum.eigenvalues,gis_spectrum.directions);
      H_T_H.block<6, 6>(0, 0) = HTH;
      Eigen::Matrix<double, DIM, DIM> K_1 = (H_T_H + cov_inv).inverse();
      G.block<DIM, 6>(0, 0) = K_1.block<DIM, 6>(0, 0) * HTH;
      Eigen::Matrix<double, DIM, 1> vec = x_prop - x_curr;
      Eigen::Matrix<double, DIM, 1> solution = K_1.block<DIM, 6>(0, 0) * HTz + vec - G.block<DIM, 6>(0, 0) * vec.block<6, 1>(0, 0);

      if(tr.active) tr.emit("solve",HTH,HTz,cov_inv,K_1,vec,solution);
      x_curr += solution;
      Eigen::Vector3d rot_add = solution.block<3, 1>(0, 0);
      Eigen::Vector3d tra_add = solution.block<3, 1>(3, 0);

      EKF_stop_flg = false;
      flg_EKF_converged = false;

      if ((rot_add.norm() * 57.3 < 0.01) && (tra_add.norm() * 100 < 0.015))
        flg_EKF_converged = true;

      if(flg_EKF_converged || ((rematch_num==0) && (iterCount==num_max_iter-2)))
      {
        rematch_num++;
      }

      if(rematch_num >= 2 || (iterCount == num_max_iter-1))
      {
        x_curr.cov = (I_STATE - G) * x_curr.cov;
        EKF_stop_flg = true;
      }

      if(tr.active) tr.state("after",x_curr);
      if(EKF_stop_flg) break;
    }

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(nnt);
    Eigen::Vector3d evalue = saes.eigenvalues();
    // printf("eva %d: %lf\n", match_num, evalue[0]);

    matched=match_num; normal_eigenvalues=evalue;
    if(tr.active) {tr.it=-1;tr.emit("normal",evalue);}
    if(tr.common) return evalue[0]>=14;
    if(gis_project) {
      // Diagnostic control: preserve the original normal gate but reject
      // invalid or empty projected measurements. Do not claim observability.
      if(gis_legacy_normal_gate)
        return gis_spectrum.valid && gis_invalid_iterations==0 &&
               gis_spectrum.rank>0 && matched>=gis_min_matches && evalue[0]>=14;
      return gis_spectrum.valid && gis_spectrum.rank==6 && matched>=gis_min_matches;
    }
    if(evalue[0] < 14)
      return false;
    else
      return true;
  }

  // The point-to-plane alignment for initialization
  pcl::PointCloud<PointType>::Ptr pl_tree;
  void lio_state_estimation_kdtree(PVecPtr pptr)
  {
    static pcl::KdTreeFLANN<PointType> kd_map;
    if(pl_tree->size() < 100)
    {
      for(pointVar pv: *pptr)
      {
        PointType pp;
        pv.pnt = x_curr.R * pv.pnt + x_curr.p;
        pp.x = pv.pnt[0]; pp.y = pv.pnt[1]; pp.z = pv.pnt[2];
        pl_tree->push_back(pp);
      }
      kd_map.setInputCloud(pl_tree);
      return;
    }

    const int num_max_iter = 4;
    IMUST x_prop = x_curr;
    int psize = pptr->size();
    bool EKF_stop_flg = 0, flg_EKF_converged = 0;
    Eigen::Matrix<double, DIM, DIM> G, H_T_H, I_STATE;
    G.setZero(); H_T_H.setZero(); I_STATE.setIdentity();

    double max_dis = 2*2;
    vector<float> sqdis(NMATCH); vector<int> nearInd(NMATCH);
    PLV(3) vecs(NMATCH);
    int rematch_num = 0;
    Eigen::Matrix<double, DIM, DIM> cov_inv = x_curr.cov.inverse();

    Eigen::Matrix<double, NMATCH, 1> b;
    b.setOnes();
    b *= -1.0f;

    vector<double> ds(psize, -1);
    PLV(3) directs(psize);
    bool refind = true;

    for(int iterCount=0; iterCount<num_max_iter; iterCount++)
    {
      Eigen::Matrix<double, 6, 6> HTH; HTH.setZero();
      Eigen::Matrix<double, 6, 1> HTz; HTz.setZero();
      int valid = 0;
      for(int i=0; i<psize; i++)
      {
        pointVar &pv = pptr->at(i);
        Eigen::Matrix3d phat = hat(pv.pnt);
        Eigen::Vector3d wld = x_curr.R * pv.pnt + x_curr.p;

        if(refind)
        {
          PointType apx;
          apx.x = wld[0]; apx.y = wld[1]; apx.z = wld[2];
          if(kd_map.nearestKSearch(apx, NMATCH, nearInd, sqdis) != NMATCH) continue;

          Eigen::Matrix<double, NMATCH, 3> A;
          for(int i=0; i<NMATCH; i++)
          {
            PointType &pp = pl_tree->points[nearInd[i]];
            A.row(i) << pp.x, pp.y, pp.z;
          }
          Eigen::Vector3d direct = A.colPivHouseholderQr().solve(b);
          bool check_flag = false;
          for(int i=0; i<NMATCH; i++)
          {
            if(fabs(direct.dot(A.row(i)) + 1.0) > 0.1)
              check_flag = true;
          }

          if(check_flag)
          {
            ds[i] = -1;
            continue;
          }

          double d = 1.0 / direct.norm();
          // direct *= d;
          ds[i] = d;
          directs[i] = direct * d;
        }

        if(ds[i] >= 0)
        {
          double pd2 = directs[i].dot(wld) + ds[i];
          Eigen::Matrix<double, 6, 1> jac_s;
          jac_s.head(3) = phat * x_curr.R.transpose() * directs[i];
          jac_s.tail(3) = directs[i];

          HTH += jac_s * jac_s.transpose();
          HTz += jac_s * (-pd2);
          valid++;
        }
      }
      jump::trace.emit("kd",valid);

      H_T_H.block<6, 6>(0, 0) = HTH;
      Eigen::Matrix<double, DIM, DIM> K_1 = (H_T_H + cov_inv / 1000).inverse();
      G.block<DIM, 6>(0, 0) = K_1.block<DIM, 6>(0, 0) * HTH;
      Eigen::Matrix<double, DIM, 1> vec = x_prop - x_curr;
      Eigen::Matrix<double, DIM, 1> solution = K_1.block<DIM, 6>(0, 0) * HTz + vec - G.block<DIM, 6>(0, 0) * vec.block<6, 1>(0, 0);

      x_curr += solution;
      Eigen::Vector3d rot_add = solution.block<3, 1>(0, 0);
      Eigen::Vector3d tra_add = solution.block<3, 1>(3, 0);

      refind = false;
      if ((rot_add.norm() * 57.3 < 0.01) && (tra_add.norm() * 100 < 0.015))
      {
        refind = true;
        flg_EKF_converged = true;
        rematch_num++;
      }

      if(iterCount == num_max_iter-2 && !flg_EKF_converged)
      {
        refind = true;
      }

      if(rematch_num >= 2 || (iterCount == num_max_iter-1))
      {
        x_curr.cov = (I_STATE - G) * x_curr.cov;
        EKF_stop_flg = true;
      }

      if(EKF_stop_flg) break;
    }

    double tt1 = get_time_sec();
    for(pointVar pv: *pptr)
    {
      pv.pnt = x_curr.R * pv.pnt + x_curr.p;
      PointType ap;
      ap.x = pv.pnt[0]; ap.y = pv.pnt[1]; ap.z = pv.pnt[2];
      pl_tree->push_back(ap);
    }
    down_sampling_voxel(*pl_tree, 0.5);
    kd_map.setInputCloud(pl_tree);
    double tt2 = get_time_sec();
  }

  // After detecting loop closure, refine current map and states
  void loop_update()
  {
    printf("loop update: %zu\n", sws[0].size());
    double t1 = get_time_sec();
    for(auto iter=surf_map.begin(); iter!=surf_map.end(); iter++)
    {
      // octos_release.push_back(iter->second);
      iter->second->tras_ptr(octos_release);
      iter->second->clear_slwd(sws[0]);
      delete iter->second; iter->second = nullptr;
    }
    surf_map.clear(); surf_map_slide.clear();
    surf_map.swap(map_loop);

    printf("scanPoses: %zu %zu %zu %d %d %zu\n", scanPoses->size(), buf_lba2loop.size(), x_buf.size(), win_base, win_count, sws[0].size());

    navigation.closure(dx);
    for(ScanPose *bl: buf_lba2loop) bl->update(dx);

    for(int i=0; i<win_count; i++)
    {
      IMUST &x = x_buf[i];
      x.v = dx.R * x.v;
      x.p = dx.R * x.p + dx.p;
      x.R = dx.R * x.R;
      if(g_update == 1)
        x.g = dx.R * x.g;
    }

    x_curr.R = x_buf[win_count-1].R;
    x_curr.p = x_buf[win_count-1].p;
    x_curr.v = dx.R * x_curr.v;
    x_curr.g = x_buf[win_count-1].g;
    if(correct_covariance) {
      // A global rigid change rotates world p/v errors, not right angle/bias errors.
      Eigen::Matrix<double,DIM,DIM> A=Eigen::Matrix<double,DIM,DIM>::Identity();
      A.block<3,3>(3,3)=dx.R; A.block<3,3>(6,6)=dx.R;
      x_curr.cov=A*x_curr.cov*A.transpose();
      for(auto &x:x_buf) x.cov=A*x.cov*A.transpose();
      auto rotate_points=[&](const PVecPtr &pts){
        for(auto &pv:*pts) pv.var=dx.R*pv.var*dx.R.transpose();
      };
      for(auto &pts:pvec_buf) rotate_points(pts);
      for(auto *bl:buf_lba2loop) rotate_points(bl->pvec);
    }

    for(int i=0; i<win_size; i++)
      mp[i] = i;

    for(ScanPose *bl: buf_lba2loop)
    {
      IMUST xx = bl->x;
      PVec pvec_tem = *(bl->pvec);
      for(pointVar &pv: pvec_tem)
        pv.pnt = xx.R * pv.pnt + xx.p;
      cut_voxel(surf_map, pvec_tem, win_size, 0);
    }

    PLV(3) pwld;
    for(int i=0; i<win_count; i++)
    {
      pwld.clear();
      for(pointVar &pv: *pvec_buf[i])
        pwld.push_back(x_buf[i].R * pv.pnt + x_buf[i].p);
      cut_voxel(surf_map, pvec_buf[i], i, surf_map_slide, win_size, pwld, sws[0]);
    }

    for(auto iter=surf_map.begin(); iter!=surf_map.end(); ++iter)
      iter->second->recut(win_count, x_buf, sws[0]);

    if(g_update == 1) g_update = 2;
    loop_detect = 0;
    double t2 = get_time_sec();
    printf("loop head: %lf %zu\n", t2 - t1, sws[0].size());
  }

  // load the previous keyframe in the local voxel map
  void keyframe_loading(double jour)
  {
    if(history_kfsize <= 0) return;
    std::lock_guard<std::mutex> map_lock(mtx_keyframe);
    if(history_kfsize <= 0 || loop_detect) return;
    double tt1 = get_time_sec();
    PointType ap_curr;
    ap_curr.x = x_curr.p[0];
    ap_curr.y = x_curr.p[1];
    ap_curr.z = x_curr.p[2];
    vector<int> vec_idx;
    vector<float> vec_dis;
    kd_keyframes.radiusSearch(ap_curr, 10, vec_idx, vec_dis);

    for(int id: vec_idx)
    {
      int ord_kf = pl_kdmap->points[id].curvature;
      if(keyframes->at(id)->exist)
      {
        Keyframe &kf = *(keyframes->at(id));
        IMUST &xx = kf.x0;
        PVec pvec; pvec.reserve(kf.plptr->size());

        pointVar pv; pv.var.setZero();
        int plsize = kf.plptr->size();
        // for(int j=0; j<plsize; j+=2)
        for(int j=0; j<plsize; j++)
        {
          PointType ap = kf.plptr->points[j];
          pv.pnt << ap.x, ap.y, ap.z;
          pv.pnt = xx.R * pv.pnt + xx.p;
          pvec.push_back(pv);
        }

        cut_voxel(surf_map, pvec, win_size, jour);
        kf.exist = 0;
        history_kfsize--;
        break;
      }
    }

  }

  // One externally confirmed stationary interval only. Do not infer rest
  // from an inertial window alone or reuse confirmation after a reset.
  int initialize_stationary(deque<ImuPtr> &imus,LidarFactor &voxhess,
                            const pcl::PointCloud<PointType>::Ptr &cloud)
  {
    report_status("checking_stationary_window");
    for(const auto &m:imus) {
      const auto &a=m->linear_acceleration, &w=m->angular_velocity;
      if(!stationary.add(toSec(m->header.stamp),Eigen::Vector3d(a.x,a.y,a.z)*odom_ekf.scale_gravity,
                         Eigen::Vector3d(w.x,w.y,w.z),max_imu_gap_s)) {
        latch_failure("invalid_stationary_interval"); return 0;
      }
    }
    const double end=odom_ekf.pcl_end_time;
    if(!stationary_ends.empty()) {
      stationary_intervals.push_back(odom_ekf.clipped_interval(imus,stationary_ends.back(),end));
    }
    odom_ekf.last_imu=imus.back();
    stationary_ends.push_back(end); stationary_clouds.push_back(cloud);
    if(int(stationary_ends.size())<win_size) return 0;
    if(!stationary.accepts(stationary_confirmed,limits,G_m_s2)) {
      latch_failure("stationary_window_rejected"); return 0;
    }
    x_curr.setZero(); // retain official initial covariance and zero ba prior
    x_curr.bg=stationary.gyro;
    x_curr.g=Eigen::Vector3d(0,0,-G_m_s2);
    x_curr.R=Eigen::Quaterniond::FromTwoVectors(stationary.accel,-x_curr.g).normalized().toRotationMatrix();
    imupre_scale_gravity=odom_ekf.scale_gravity;
    for(int i=0;i<win_size;++i) {
      x_curr.t=stationary_ends[i];
      x_buf.push_back(x_curr);
      auto pl=*stationary_clouds[i];
      down_sampling_close(pl,down_size);
      if(pl.size()<1000) { pl=*stationary_clouds[i]; down_sampling_close(pl,down_size/2); }
      PVecPtr pts(new PVec);
      var_init(extrin_para,pl,pts,dept_err,beam_err);
      if(pts->empty()) { latch_failure("no_valid_stationary_rays"); return 0; }
      PLV(3) world; world.reserve(pts->size());
      pvec_update(pts,x_curr,world); pvec_buf.push_back(pts);
      if(i>0) {
        imu_pre_buf.push_back(new IMU_PRE(x_curr.bg,x_curr.ba));
        imu_pre_buf.back()->push_imu(stationary_intervals[i-1]);
      }
      cut_voxel(surf_map,pts,i,surf_map_slide,win_size,world,sws[0]);
    }
    win_count=win_size;
    voxhess.clear(); voxhess.win_size=win_size;
    for(auto &cell:surf_map) {
      cell.second->recut(win_count,x_buf,sws[0]);
      cell.second->tras_opt(voxhess);
    }
    if(voxhess.plvec_voxels.size()<10) {
      latch_failure("insufficient_startup_planes"); return 0;
    }
    odom_ekf.last_pcl_end_time=end; odom_ekf.init_flag=true;
    stationary_intervals.clear(); stationary_clouds.clear(); stationary_ends.clear();
    return 1;
  }

  int initialization(deque<sensor_msgs::msg::Imu::SharedPtr> &imus, Eigen::MatrixXd &hess, LidarFactor &voxhess, PLV(3) &pwld, pcl::PointCloud<PointType>::Ptr pcl_curr)
  {
    static vector<pcl::PointCloud<PointType>::Ptr> pl_origs;
    static vector<double> beg_times;
    static vector<deque<sensor_msgs::msg::Imu::SharedPtr>> vec_imus;

    pcl::PointCloud<PointType>::Ptr orig;
    if(odom_ekf.init_flag) orig.reset(new pcl::PointCloud<PointType>(*pcl_curr));
    if(odom_ekf.process(x_curr, *pcl_curr, imus) == 0) {
      if(odom_ekf.init_flag && !(x_curr.g.norm()>0))
        latch_failure("invalid_gravity");
      return 0;
    }

    if(!valid_state(x_curr)) { latch_failure("invalid_initial_propagation"); return 0; }
    if(win_count == 0)
      imupre_scale_gravity = odom_ekf.scale_gravity;

    PVecPtr pptr(new PVec);
    double downkd = down_size >= 0.5 ? down_size : 0.5;
    down_sampling_voxel(*pcl_curr, downkd);
    var_init(extrin_para, *pcl_curr, pptr, dept_err, beam_err);
    if(pptr->empty()) { latch_failure("no_valid_initial_rays"); return 0; }
    lio_state_estimation_kdtree(pptr);
    if(!valid_state(x_curr)) { latch_failure("invalid_initial_alignment"); return 0; }

    pwld.clear();
    pvec_update(pptr, x_curr, pwld);

    win_count++;
    x_buf.push_back(x_curr);
    pvec_buf.push_back(pptr);
    // Do not export tentative initialization poses as odometry.

    if(win_count > 1)
    {
      imu_pre_buf.push_back(new IMU_PRE(x_buf[win_count-2].bg, x_buf[win_count-2].ba));
      imu_pre_buf[win_count-2]->push_imu(imus);
    }

    pcl::PointCloud<PointType> pl_mid = *orig;
    down_sampling_close(*orig, down_size);
    if(orig->size() < 1000)
    {
      *orig = pl_mid;
      down_sampling_close(*orig, down_size / 2);
    }

    sort(orig->begin(), orig->end(), [](PointType &x, PointType &y)
    {return x.curvature < y.curvature;});

    pl_origs.push_back(orig);
    beg_times.push_back(odom_ekf.pcl_beg_time);
    vec_imus.push_back(imus);

    int is_success = 0;
    if(win_count >= win_size)
    {
      is_success = Initialization::instance().motion_init(pl_origs, vec_imus, beg_times, &hess, voxhess, x_buf, surf_map, surf_map_slide, pvec_buf, win_size, sws, x_curr, imu_pre_buf, extrin_para);

      if(is_success == 0)
        return -1;
      return 1;
    }
    return 0;
  }

  void system_reset(deque<sensor_msgs::msg::Imu::SharedPtr> &imus)
  {
    for(auto iter=surf_map.begin(); iter!=surf_map.end(); iter++)
    {
      iter->second->tras_ptr(octos_release);
      iter->second->clear_slwd(sws[0]);
      delete iter->second;
    }
    surf_map.clear(); surf_map_slide.clear();

    x_curr.setZero();
    x_curr.p = Eigen::Vector3d(0, 0, 30); // official session-origin convention
    odom_ekf.mean_acc.setZero();
    odom_ekf.init_num = 0;
    odom_ekf.IMU_init(imus);
    x_curr.g = -odom_ekf.mean_acc * imupre_scale_gravity;

    for(int i=0; i<imu_pre_buf.size(); i++)
      delete imu_pre_buf[i];
    x_buf.clear(); pvec_buf.clear(); imu_pre_buf.clear();
    pl_tree->clear();

    for(int i=0; i<win_size; i++)
      mp[i] = i;
    win_base = 0; win_count = 0; navigation.reset();
    if(jump::trace.active){jump::trace.state("reset",x_curr);++jump::trace.session;}
    report_status("reset",true);
    if(static_init) latch_failure("renew_stationary_confirmation");
    RCLCPP_WARN(g_node->get_logger(), "Reset");
  }

  // After local BA, update the map and marginalize the points of oldest scan
  // multi means multiple thread
  void multi_margi(unordered_map<VOXEL_LOC, OctoTree*> &feat_map, double jour, int win_count, vector<IMUST> &xs, LidarFactor &voxopt, vector<SlideWindow*> &sw)
  {
    // for(auto iter=feat_map.begin(); iter!=feat_map.end();)
    // {
    //   iter->second->jour = jour;
    //   iter->second->margi(win_count, 1, xs, voxopt);
    //   if(iter->second->isexist)
    //     iter++;
    //   else
    //   {
    //     iter->second->clear_slwd(sw);
    //     feat_map.erase(iter++);
    //   }
    // }
    // return;

    if(feat_map.empty()) return;
    int thd_num = std::min<int>(thread_num,feat_map.size());
    vector<vector<OctoTree*>*> octs;
    for(int i=0; i<thd_num; i++)
      octs.push_back(new vector<OctoTree*>());

    int g_size = feat_map.size();
    if(g_size < thd_num) return;
    vector<thread*> mthreads(thd_num);
    double part = 1.0 * g_size / thd_num;
    int cnt = 0;
    for(auto iter=feat_map.begin(); iter!=feat_map.end(); iter++)
    {
      iter->second->jour = jour;
      octs[cnt]->push_back(iter->second);
      if(octs[cnt]->size() >= part && cnt < thd_num-1)
        cnt++;
    }

    auto margi_func = [](int win_cnt, vector<OctoTree*> *oct, vector<IMUST> &xxs, LidarFactor &voxhess)
    {
      for(OctoTree *oc: *oct)
      {
        oc->margi(win_cnt, 1, xxs, voxhess);
      }
    };

    for(int i=1; i<thd_num; i++)
    {
      mthreads[i] = new thread(margi_func, win_count, octs[i], ref(xs), ref(voxopt));
    }

    for(int i=0; i<thd_num; i++)
    {
      if(i == 0)
      {
        margi_func(win_count, octs[i], xs, voxopt);
      }
      else
      {
        mthreads[i]->join();
        delete mthreads[i];
      }
    }

    for(auto iter=feat_map.begin(); iter!=feat_map.end();)
    {
      if(iter->second->isexist)
        iter++;
      else
      {
        iter->second->clear_slwd(sw);
        feat_map.erase(iter++);
      }
    }

    for(int i=0; i<thd_num; i++)
      delete octs[i];

  }

  // Determine the plane and recut the voxel map in octo-tree
  void multi_recut(unordered_map<VOXEL_LOC, OctoTree*> &feat_map, int win_count, vector<IMUST> &xs, LidarFactor &voxopt, vector<vector<SlideWindow*>> &sws)
  {
    // for(auto iter=feat_map.begin(); iter!=feat_map.end(); iter++)
    // {
    //   iter->second->recut(win_count, xs, sws[0]);
    //   iter->second->tras_opt(voxopt);
    // }

    if(feat_map.empty()) return;
    int thd_num = std::min<int>(thread_num,feat_map.size());
    vector<vector<OctoTree*>> octss(thd_num);
    int g_size = feat_map.size();
    if(g_size < thd_num) return;
    vector<thread*> mthreads(thd_num);
    double part = 1.0 * g_size / thd_num;
    int cnt = 0;
    for(auto iter=feat_map.begin(); iter!=feat_map.end(); iter++)
    {
      octss[cnt].push_back(iter->second);
      if(octss[cnt].size() >= part && cnt < thd_num-1)
        cnt++;
    }

    auto recut_func = [](int win_count, vector<OctoTree*> &oct, vector<IMUST> &xxs, vector<SlideWindow*> &sw)
    {
      for(OctoTree *oc: oct)
        oc->recut(win_count, xxs, sw);
    };

    for(int i=1; i<thd_num; i++)
    {
      mthreads[i] = new thread(recut_func, win_count, ref(octss[i]), ref(xs), ref(sws[i]));
    }

    for(int i=0; i<thd_num; i++)
    {
      if(i == 0)
      {
        recut_func(win_count, octss[i], xs, sws[i]);
      }
      else
      {
        mthreads[i]->join();
        delete mthreads[i];
      }
    }

    for(int i=1; i<sws.size(); i++)
    {
      sws[0].insert(sws[0].end(), sws[i].begin(), sws[i].end());
      sws[i].clear();
    }

    for(auto iter=feat_map.begin(); iter!=feat_map.end(); iter++)
      iter->second->tras_opt(voxopt);

  }

  // The main thread of odometry and local mapping
  void thd_odometry_localmapping(rclcpp::Node::SharedPtr n)
  {
    PLV(3) pwld;
    double down_sizes[3] = {0.1, 0.2, 0.4};
    Eigen::Vector3d last_pos(0, 0 ,0);
    double jour = 0;
    int counter = 0;

    pcl::PointCloud<PointType>::Ptr pcl_curr(new pcl::PointCloud<PointType>());
    int motion_init_flag = 1;
    pl_tree.reset(new pcl::PointCloud<PointType>());
    vector<pcl::PointCloud<PointType>::Ptr> pl_origs;
    vector<double> beg_times;
    vector<deque<sensor_msgs::msg::Imu::SharedPtr>> vec_imus;
    bool release_flag = false;
    int degrade_cnt = 0;
    int trigger=-1;
    bool delay_used=false;
    gis::TrackingBudget tracking_budget;
    LidarFactor voxhess(win_size);
    const int mgsize = 1;
    Eigen::MatrixXd hess;
    while(rclcpp::ok())
    {
      if(!sessions_ready || reset_flag) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2)); continue;
      }
      if(loop_detect == 1 && win_count>0)
      {
        if(jump::trace.active) jump::trace.state("loop_begin",x_curr);
        loop_update(); last_pos = x_curr.p; jour = 0;
        if(jump::trace.active) jump::trace.state("loop_end",x_curr);
      }

      if(n->get_parameter("finish").as_bool()) is_finish=true;
      if(is_finish)
      {
        break;
      }

      deque<sensor_msgs::msg::Imu::SharedPtr> imus;
      const double sync_start=review::perf.enabled ? get_time_sec() : 0;
      if(!sync_packages(pcl_curr, imus, odom_ekf))
      {
        if(octos_release.size() != 0)
        {
          int msize = octos_release.size();
          if(msize > 1000) msize = 1000;
          for(int i=0; i<msize; i++)
          {
            delete octos_release.back();
            octos_release.pop_back();
          }
          malloc_trim(0);
        }
        else if(release_flag)
        {
          release_flag = false;
          vector<OctoTree*> octos;
          for(auto iter=surf_map.begin(); iter!=surf_map.end();)
          {
            int dis = jour - iter->second->jour;
            if(dis < 700)
            // if(dis < 200)
            {
              iter++;
            }
            else
            {
              octos.push_back(iter->second);
              iter->second->tras_ptr(octos);
              surf_map.erase(iter++);
            }
          }
          int ocsize = octos.size();
          for(int i=0; i<ocsize; i++)
            delete octos[i];
          octos.clear();
          malloc_trim(0);
        }
        else if(sws[0].size() > 10000)
        {
          for(int i=0; i<500; i++)
          {
            delete sws[0].back();
            sws[0].pop_back();
          }
          malloc_trim(0);
        }

        std::this_thread::sleep_for(std::chrono::duration<double>(0.001));
        continue;
      }

      auto &tr=jump::trace;
      if(tr.active){tr.begin(odom_ekf.pcl_end_time);tr.emit("input",pcl_curr->size(),imus.size());tr.emit("sync",int(motion_init_flag),win_count,backlog,navigation.map_odom.matrix());}
      using T=review::Timings;
      review::perf.elapsed(T::Sync,sync_start);
      review::perf.add(T::Backlog,backlog-1);
      const bool was_initializing=motion_init_flag;
      double t0 = get_time_sec();
      double t1=0, t2=0, t3=0, t4=0, t5=0, t6=0;

      if(motion_init_flag)
      {
        if(!static_init) report_status("initializing");
        int init = static_init ? initialize_stationary(imus,voxhess,pcl_curr)
                               : initialization(imus,hess,voxhess,pwld,pcl_curr);

        if(tr.active) tr.emit("init",init);
        if(init == 1)
        {
          motion_init_flag = 0;
          report_status("initialized");
        }
        else
        {
          if(init == -1)
            system_reset(imus);
          continue;
        }
      }
      else
      {
        if(odom_ekf.process(x_curr, *pcl_curr, imus) == 0)
          continue;

        const double imu_end=get_time_sec();
        review::perf.add(T::Imu,1000*(imu_end-t0));
        pcl::PointCloud<PointType> pl_down = *pcl_curr;
        down_sampling_voxel(pl_down, down_size);

        if(pl_down.size() < 500)
        {
          pl_down = *pcl_curr;
          down_sampling_voxel(pl_down, down_size / 2);
        }

        PVecPtr pptr(new PVec);
        var_init(extrin_para, pl_down, pptr, dept_err, beam_err);
        if(pptr->empty()) { latch_failure("no_valid_rays"); continue; }

        if(!valid_state(x_curr)) { latch_failure("propagation_state"); continue; }
        const double lio_start=get_time_sec();
        review::perf.add(T::Preprocess,1000*(lio_start-imu_end));
        bool geometry_ok=lio_state_estimation(pptr);
        review::perf.elapsed(T::Lio,lio_start);
        if(navigation.debug) {
          RCLCPP_INFO_THROTTLE(g_node->get_logger(),*g_node->get_clock(),1000,
            "scan %.6f matches=%d normal_eigen=[%.3f %.3f %.3f] degraded=%d",
            x_curr.t,matched,normal_eigenvalues[0],normal_eigenvalues[1],normal_eigenvalues[2],int(!geometry_ok));
        }
        if(!valid_state(x_curr) || !normal_eigenvalues.allFinite()) { latch_failure("invalid_lio"); continue; }
        if(gis_diagnostics || gis_project) {
          const auto &e=gis_spectrum.eigenvalues;
          const auto weak=gis_spectrum.directions.col(0);
          printf("GIS_DATA %.9f %d %d %d %d %d %d %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g\n",
            x_curr.t,gis_spectrum.rank,int(gis_spectrum.valid),matched,int(!geometry_ok),
            gis_projected_iterations,gis_invalid_iterations,e[0],e[1],e[2],e[3],e[4],e[5],
            weak[0],weak[1],weak[2],weak[3],weak[4],weak[5]);
        }
        // Rank loss is not itself a failed state estimate. The opt-in grace
        // policy is bounded and requires a valid spectrum and enough matches.
        // Invalid iterations are not eligible for grace. Strict mode is unchanged.
        const bool eligible=gis_keep_tracking && gis_project && gis_spectrum.valid &&
          gis_invalid_iterations==0 && gis_spectrum.rank>=gis_min_rank && matched>=gis_min_matches;
        const bool full_quality=geometry_ok && (!gis_keep_tracking || gis_invalid_iterations==0);
        const bool partial_tracking=gis_keep_tracking &&
          tracking_budget.allow_partial(full_quality,eligible,gis_partial_max_scans);
        if(full_quality || partial_tracking)
        {
          if(degrade_cnt > 0) degrade_cnt--;
        }
        else
          degrade_cnt++;

        if(gis_diagnostics || gis_project)
          printf("GIS_TRACK %.9f full=%d partial=%d since_full=%d degrade_cnt=%d reset_bound=%d invalid=%d\n",
                 x_curr.t,int(full_quality),int(partial_tracking),tracking_budget.since_full,
                 degrade_cnt,degrade_bound,gis_invalid_iterations);
        if(tr.active) {tr.emit("gate",int(full_quality),int(partial_tracking),degrade_cnt,degrade_bound);tr.state("online",x_curr);}
        if(!delay_used && delay_scans && degrade_cnt>degrade_bound) {
          trigger=tr.scan;
          delay_used=true;
        }
        const bool holding=trigger>=0 && tr.scan-trigger<delay_scans;
        if(trigger>=0) {
          tr.emit("hold",trigger,tr.scan-trigger,int(frozen_delay),int(degrade_cnt>degrade_bound));
          if(!x_curr.cov.isApprox(x_curr.cov.transpose(),1e-6) ||
             Eigen::MatrixXd(x_curr.cov).llt().info()!=Eigen::Success || x_curr.v.norm()>100 ||
             !gis_spectrum.valid || !valid_state(x_curr)) {
            std::fflush(tr.out); throw std::runtime_error("unsafe diagnostic state");
          }
        }
        report_status(trigger>=0 ? "diagnostic_hold" : (full_quality ? "tracking" : "degraded"));
        if(holding && frozen_delay) continue;
        pwld.clear();
        pvec_update(pptr, x_curr, pwld);
        ResultOutput::instance().pub_localtraj(pwld,x_curr);

        t1 = get_time_sec();

        win_count++;
        x_buf.push_back(x_curr);
        pvec_buf.push_back(pptr);
        if(win_count > 1)
        {
          imu_pre_buf.push_back(new IMU_PRE(x_buf[win_count-2].bg, x_buf[win_count-2].ba));
          imu_pre_buf[win_count-2]->push_imu(imus);
        }

        keyframe_loading(jour);
        voxhess.clear(); voxhess.win_size = win_size;

        // cut_voxel(surf_map, pvec_buf[win_count-1], win_count-1, surf_map_slide, win_size, pwld, sws[0]);
        cut_voxel_multi(surf_map, pvec_buf[win_count-1], win_count-1, surf_map_slide, win_size, pwld, sws);
        t2 = get_time_sec();

        multi_recut(surf_map_slide, win_count, x_buf, voxhess, sws);
        if(tr.active) tr.emit("map",win_count,surf_map.size(),voxhess.plvec_voxels.size());
        t3 = get_time_sec();

        if(!holding && (trigger>=0 || degrade_cnt > degrade_bound))
        {
          trigger=-1;
          tracking_budget.reset();
          degrade_cnt = 0;
          system_reset(imus);

          last_pos = x_curr.p; jour = 0;

          mtx_loop.lock();
          buf_lba2loop_tem.swap(buf_lba2loop);
          mtx_loop.unlock();
          reset_flag = 1;

          motion_init_flag = 1;
          history_kfsize = 0;

          continue;
        }
      }

      if(win_count >= win_size)
      {
        t4 = get_time_sec();

        if(tr.active) tr.state("ba0",x_buf[win_count-1]);
        if(g_update == 2)
        {
          LI_BA_OptimizerGravity opt_lsv;
          vector<double> resis;
          opt_lsv.damping_iter(x_buf, voxhess, imu_pre_buf, resis, &hess, 5);
          printf("g update: %lf %lf %lf: %lf\n", x_buf[0].g[0], x_buf[0].g[1], x_buf[0].g[2], x_buf[0].g.norm());
          g_update = 0;
          x_curr.g = x_buf[win_count-1].g;
        }
        else
        {
          LI_BA_Optimizer opt_lsv;
          opt_lsv.damping_iter(x_buf, voxhess, imu_pre_buf, &hess);
        }

        if(hess.rows()<2*DIM || hess.cols()<2*DIM || !hess.allFinite() || !std::all_of(x_buf.begin(),x_buf.end(),[this](const IMUST &x){return valid_state(x);})) {
          latch_failure("invalid_local_ba"); continue;
        }
        const Eigen::Matrix<double,6,1> edge_diagonal=hess.block<6,6>(0,DIM).diagonal();
        const Eigen::Matrix<double,6,1> edge_variance=edge_diagonal.cwiseAbs().cwiseInverse();
        if(!edge_variance.allFinite() || (edge_variance.array()<=0).any()) {
          latch_failure("undefined_graph_weight"); continue;
        }
        ScanPose *bl = new ScanPose(x_buf[0], pvec_buf[0]);
        bl->v6 = edge_variance;
        mtx_loop.lock();
        buf_lba2loop.push_back(bl);
        mtx_loop.unlock();

        if(tr.active){tr.state("ba1",x_buf[win_count-1]);tr.state("write0",x_curr);}
        x_curr.R = x_buf[win_count-1].R;
        x_curr.p = x_buf[win_count-1].p;
        if(tr.active) tr.state("write1",x_curr);
        t5 = get_time_sec();

        ResultOutput::instance().pub_localmap(mgsize, sessionNames.size()-1, pvec_buf, x_buf);

        multi_margi(surf_map_slide, jour, win_count, x_buf, voxhess, sws[0]);
        if(tr.active) tr.emit("margi",win_base,mgsize,surf_map.size(),surf_map_slide.size());
        t6 = get_time_sec();
        review::perf.add(T::LocalBA,1000*(t5-t4));
        if(!was_initializing) review::perf.add(T::Map,1000*((t3-t1)+(t6-t5)));

        if((win_base + win_count) % 10 == 0)
        {
          double spat = (x_curr.p - last_pos).norm();
          if(spat > 0.5)
          {
            jour += spat;
            last_pos = x_curr.p;
            release_flag = true;
          }
        }

        if(is_save_map)
        {
          for(int i=0; i<mgsize; i++)
            if(!FileReaderWriter::instance().save_pcd(pvec_buf[i], x_buf[i], win_base + i, savepath + bagname))
              latch_failure("map_write_failed");
        }

        for(int i=0; i<win_size; i++)
        {
          mp[i] += mgsize;
          if(mp[i] >= win_size) mp[i] -= win_size;
        }

        for(int i=mgsize; i<win_count; i++)
        {
          x_buf[i-mgsize] = x_buf[i];
          PVecPtr pvec_tem = pvec_buf[i-mgsize];
          pvec_buf[i-mgsize] = pvec_buf[i];
          pvec_buf[i] = pvec_tem;
        }

        for(int i=win_count-mgsize; i<win_count; i++)
        {
          x_buf.pop_back();
          pvec_buf.pop_back();

          delete imu_pre_buf.front();
          imu_pre_buf.pop_front();
        }

        win_base += mgsize; win_count -= mgsize;
      }

      if(gis::surface.enabled)
        printf("VOXEL_DATA %.9f %zu %lu %lu %lu %lu\n",x_curr.t,surf_map.size(),
          gis::rms_splits.load(std::memory_order_relaxed),gis::sagitta_splits.load(std::memory_order_relaxed),
          gis::depth_limits.load(std::memory_order_relaxed),gis::support_limits.load(std::memory_order_relaxed));
      if(!was_initializing) review::perf.elapsed(T::Frame,sync_start);
      const auto stats=review::perf.report();
      if(!stats.empty()) RCLCPP_INFO(g_node->get_logger(),"%s",stats.c_str());
    }

    // The remaining window has no validated pose-graph edge weights. Preserve
    // it separately on explicit finish; never append it to alidarState.txt.
    if(is_finish && is_save_map && !motion_init_flag && !x_buf.empty()) {
      const string tail=savepath+bagname+"/unmarginalized_tail";
      std::filesystem::create_directories(tail);
      ofstream poses(tail+"/tail_poses.txt");
      if(!poses) RCLCPP_ERROR(g_node->get_logger(),"Cannot open tail pose file");
      else {
        poses << "# pre-final-PGO; local PCDs; not part of the saved graph\n";
        poses << "# id time x y z qx qy qz qw\n";
        for(size_t i=0;i<x_buf.size() && i<pvec_buf.size();++i) {
          IMUST &x=x_buf[i];
          if(!FileReaderWriter::instance().save_pcd(pvec_buf[i],x,win_base+i,tail)) continue;
          const Eigen::Quaterniond q(x.R);
          poses << win_base+i << " " << std::setprecision(17) << x.t << " " << x.p.transpose()
                << " " << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << "\n";
        }
        poses.close();
        if(!poses) RCLCPP_ERROR(g_node->get_logger(),"Failed to write tail pose file");
      }
    }
    vector<OctoTree *> octos;
    for(auto iter=surf_map.begin(); iter!=surf_map.end(); iter++)
    {
      iter->second->tras_ptr(octos);
      iter->second->clear_slwd(sws[0]);
      delete iter->second;
    }

    for(int i=0; i<octos.size(); i++)
      delete octos[i];
    octos.clear();

    for(auto *pre:imu_pre_buf) delete pre;
    imu_pre_buf.clear();
    for(auto *oc:octos_release) delete oc;
    octos_release.clear();
    for(int i=0; i<sws[0].size(); i++)
      delete sws[0][i];
    sws[0].clear();
    malloc_trim(0);
  }

  // Build the pose graph in loop closure
  void build_graph(gtsam::Values &initial, gtsam::NonlinearFactorGraph &graph, int cur_id, PGO_Edges &lp_edges, gtsam::noiseModel::Diagonal::shared_ptr default_noise, vector<int> &ids, vector<int> &stepsizes, int lpedge_enable)
  {
    initial.clear(); graph = gtsam::NonlinearFactorGraph();
    ids.clear();
    lp_edges.connect(cur_id, ids);

    stepsizes.clear(); stepsizes.push_back(0);
    for(int i=0; i<ids.size(); i++)
      stepsizes.push_back(stepsizes.back() + multimap_scanPoses[ids[i]]->size());

    for(int ii=0; ii<ids.size(); ii++)
    {
      int bsize = stepsizes[ii], id = ids[ii];
      for(int j=bsize; j<stepsizes[ii+1]; j++)
      {
        IMUST &xc = multimap_scanPoses[id]->at(j-bsize)->x;
        gtsam::Pose3 pose3(gtsam::Rot3(xc.R), gtsam::Point3(xc.p));
        initial.insert(j, pose3);
        if(j > bsize)
        {
          gtsam::Vector samv6(6);
          samv6 = multimap_scanPoses[ids[ii]]->at(j-1-bsize)->v6;
          gtsam::noiseModel::Diagonal::shared_ptr v6_noise = gtsam::noiseModel::Diagonal::Variances(samv6);
          add_edge(j-1, j, multimap_scanPoses[id]->at(j-1-bsize)->x, multimap_scanPoses[id]->at(j-bsize)->x, graph, v6_noise);
          // add_edge(j-1, j, multimap_scanPoses[id]->at(j-1-bsize)->x, multimap_scanPoses[id]->at(j-bsize)->x, graph, default_noise);
        }
      }
    }

    if(multimap_scanPoses[ids[0]]->size() != 0)
    {
      int ceil = multimap_scanPoses[ids[0]]->size();
      // if(ceil > 10) ceil = 10;
      ceil = 1;
      for(int i=0; i<ceil; i++)
      {
        Eigen::Matrix<double, 6, 1> v6_fixd;
        v6_fixd << 1e-9, 1e-9, 1e-9, 1e-9, 1e-9, 1e-9;
        gtsam::noiseModel::Diagonal::shared_ptr fixd_noise = gtsam::noiseModel::Diagonal::Variances(gtsam::Vector(v6_fixd));
        IMUST xf = multimap_scanPoses[ids[0]]->at(i)->x;
        gtsam::Pose3 pose3 = gtsam::Pose3(gtsam::Rot3(xf.R), gtsam::Point3(xf.p));
        graph.addPrior(i, pose3, fixd_noise);
      }
    }

    if(lpedge_enable == 1)
    for(PGO_Edge &edge: lp_edges.edges)
    {
      vector<int> step(2);
      if(edge.is_adapt(ids, step))
      {
        int mp[2] = {stepsizes[step[0]], stepsizes[step[1]]};
        for(int i=0; i<edge.rots.size(); i++)
        {
          int id1 = mp[0] + edge.ids1[i];
          int id2 = mp[1] + edge.ids2[i];
          add_edge(id1, id2, edge.rots[i], edge.tras[i], graph, default_noise);
        }
      }
    }

  }

  // The main thread of loop clousre
  // The topDownProcess of HBA is also run here
  void thd_loop_closure(rclcpp::Node::SharedPtr n)
  {
    pl_kdmap.reset(new pcl::PointCloud<PointType>);
    vector<STDescManager*> std_managers;
    PGO_Edges lp_edges;

    double jud_default = 0.45, icp_eigval = 14;
    double ratio_drift = 0.05;
    int curr_halt = 10, prev_halt = 30;
    int isHighFly = 0;
    get_param<double>(n, "Loop/jud_default", jud_default, 0.45);
    get_param<double>(n, "Loop/icp_eigval", icp_eigval, 14);
    get_param<double>(n, "Loop/ratio_drift", ratio_drift, 0.05);
    get_param<int>(n, "Loop/curr_halt", curr_halt, 10);
    get_param<int>(n, "Loop/prev_halt", prev_halt, 30);
    get_param<int>(n, "Loop/isHighFly", isHighFly, 0);
    ConfigSetting config_setting;
    read_parameters(config_setting, isHighFly);

    vector<double> juds;
    FileReaderWriter::instance().previous_map_names(n, sessionNames, juds);
    FileReaderWriter::instance().pgo_edges_io(lp_edges, sessionNames, 0, savepath, bagname);
    FileReaderWriter::instance().previous_map_read(std_managers, multimap_scanPoses, multimap_keyframes, config_setting, lp_edges, n, sessionNames, juds, savepath, win_size);

    // Do not overwrite previously loaded maps when archiving this run.
    const size_t first_live_session = sessionNames.size();
    STDescManager *std_manager = new STDescManager(config_setting);
    sessionNames.push_back(bagname);
    std_managers.push_back(std_manager);
    multimap_scanPoses.push_back(scanPoses);
    multimap_keyframes.push_back(keyframes);
    juds.push_back(jud_default);
    vector<double> jours(std_managers.size(), 0);

    sessions_ready=true;
    vector<int> relc_counts(std_managers.size(), prev_halt);

    deque<ScanPose*> bl_local;
    Eigen::Matrix<double, 6, 1> v6_init, v6_fixd;
    v6_init << 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4;
    v6_fixd << 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6;
    gtsam::noiseModel::Diagonal::shared_ptr odom_noise = gtsam::noiseModel::Diagonal::Variances(gtsam::Vector(v6_init));
    gtsam::noiseModel::Diagonal::shared_ptr fixd_noise = gtsam::noiseModel::Diagonal::Variances(gtsam::Vector(v6_fixd));
    gtsam::Values initial;
    gtsam::NonlinearFactorGraph graph;

    vector<int> ids(1, std_managers.size() - 1), stepsizes(2, 0);
    pcl::PointCloud<pcl::PointXYZI>::Ptr plbtc(new pcl::PointCloud<pcl::PointXYZI>);
    IMUST x_key;
    int buf_base = 0;

    while(rclcpp::ok())
    {
      if(reset_flag == 1)
      {
        std::unique_lock<std::mutex> reset_guard(mtx_keyframe);
        // A closure computed for the previous session cannot transform the new window.
        if(loop_detect) {
          vector<OctoTree*> stale;
          for(auto &entry:map_loop) { entry.second->tras_ptr(stale); delete entry.second; }
          for(auto *node:stale) delete node;
          map_loop.clear(); loop_detect=0;
        }
        history_kfsize=0; g_update=0;
        scanPoses->insert(scanPoses->end(), buf_lba2loop_tem.begin(), buf_lba2loop_tem.end());
        for(ScanPose *bl: buf_lba2loop_tem) bl->pvec = nullptr;
        buf_lba2loop_tem.clear();

        keyframes = new vector<Keyframe*>();
        multimap_keyframes.push_back(keyframes);
        scanPoses = new vector<ScanPose*>();
        multimap_scanPoses.push_back(scanPoses);

        bl_local.clear(); buf_base = 0;
        std_manager->config_setting_.skip_near_num_ = -(std_manager->plane_cloud_vec_.size()+10);
        std_manager = new STDescManager(config_setting);
        std_managers.push_back(std_manager);
        relc_counts.push_back(prev_halt);
        sessionNames.push_back(bagname + to_string(sessionNames.size()));
        juds.push_back(jud_default);
        jours.push_back(0);

        bagname = sessionNames.back();
        if(is_save_map && !std::filesystem::create_directories(savepath+bagname))
          throw std::runtime_error("Map session already exists after reset");

        ResultOutput::instance().pub_globalmap(multimap_keyframes, ids, pub_pmap);

        reset_guard.unlock();
        reset_flag=0;
        initial.clear(); graph = gtsam::NonlinearFactorGraph();
        ids.clear(); ids.push_back(std_managers.size()-1);
        stepsizes.clear(); stepsizes.push_back(0); stepsizes.push_back(0);
      }

      bool queue_empty;
      { std::lock_guard<std::mutex> guard(mtx_loop); queue_empty=buf_lba2loop.empty(); }
      if(is_finish && queue_empty)
      {
        break;
      }

      if(queue_empty || (loop_detect == 1 && !is_finish))
      {
        std::this_thread::sleep_for(std::chrono::duration<double>(0.01)); continue;
      }
      ScanPose *bl_head = nullptr;
      mtx_loop.lock();
      if(!buf_lba2loop.empty())
      {
        bl_head = buf_lba2loop.front();
        buf_lba2loop.pop_front();
      }
      mtx_loop.unlock();
      if(bl_head == nullptr) continue;

      review::StageTimer loop_timer(review::Timings::Loop);
      int cur_id = std_managers.size() - 1;
      scanPoses->push_back(bl_head);
      bl_local.push_back(bl_head);
      IMUST xc = bl_head->x;
      gtsam::Pose3 pose3(gtsam::Rot3(xc.R), gtsam::Point3(xc.p));
      int g_pos = stepsizes.back();
      initial.insert(g_pos, pose3);

      if(g_pos > 0)
      {
        gtsam::Vector samv6(scanPoses->at(buf_base-1)->v6);
        gtsam::noiseModel::Diagonal::shared_ptr v6_noise = gtsam::noiseModel::Diagonal::Variances(samv6);
        add_edge(g_pos-1, g_pos, scanPoses->at(buf_base-1)->x, xc, graph, v6_noise);
      }
      else
      {
        gtsam::Pose3 pose3(gtsam::Rot3(xc.R), gtsam::Point3(xc.p));
        graph.addPrior(0, pose3, fixd_noise);
      }

      if(buf_base == 0) x_key = xc;
      buf_base++; stepsizes.back() += 1;

      if(bl_local.size() < win_size) continue;
      double ang = Log(x_key.R.transpose() * xc.R).norm() * 57.3;
      double len = (xc.p - x_key.p).norm();
      if(ang < 5 && len < 0.1 && buf_base > win_size)
      {
        bl_local.front()->pvec = nullptr;
        bl_local.pop_front();
        continue;
      }
      for(double &jour: jours)
        jour += len;
      x_key = xc;

      PVecPtr pptr(new PVec);
      for(int i=0; i<win_size; i++)
      {
        ScanPose &bl = *bl_local[i];
        Eigen::Vector3d delta_p = xc.R.transpose() * (bl.x.p - xc.p);
        Eigen::Matrix3d delta_R = xc.R.transpose() *  bl.x.R;
        for(pointVar pv: *(bl.pvec))
        {
          pv.pnt = delta_R * pv.pnt + delta_p;
          pptr->push_back(pv);
        }
      }
      for(int i=0; i<win_size; i++)
      {
        bl_local.front()->pvec = nullptr;
        bl_local.pop_front();
      }

      Keyframe *smp = new Keyframe(xc);
      smp->id = buf_base - 1;
      smp->jour = jours[cur_id];
      down_sampling_pvec(*pptr, voxel_size/10, *(smp->plptr));

      plbtc->clear();
      pcl::PointXYZI ap;
      for(pointVar &pv: *pptr)
      {
        Eigen::Vector3d &wld = pv.pnt;
        ap.x = wld[0]; ap.y = wld[1]; ap.z = wld[2];
        plbtc->push_back(ap);
      }
      mtx_keyframe.lock();
      keyframes->push_back(smp);
      mtx_keyframe.unlock();

      vector<STD> stds_vec;
      std_manager->GenerateSTDescs(plbtc, stds_vec, buf_base-1);
      pair<int, double> search_result(-1, 0);
      pair<Eigen::Vector3d, Eigen::Matrix3d> loop_transform;
      vector<pair<STD, STD>> loop_std_pair;

      bool isGraph = false, isOpt = false;
      int match_num = 0;
      for(int id=0; id<=cur_id; id++)
      {
        std_managers[id]->SearchLoop(stds_vec, search_result, loop_transform, loop_std_pair, std_manager->plane_cloud_vec_.back());

        if(search_result.first >= 0)
        {
          printf("Find Loop in session%d: %d %d\n", id, buf_base, search_result.first);
          printf("score: %lf\n", search_result.second);
        }

        if(search_result.first >= 0 && search_result.second > juds[id])
        {
          if(icp_normal(*(std_manager->plane_cloud_vec_.back()), *(std_managers[id]->plane_cloud_vec_[search_result.first]), loop_transform, icp_eigval))
          {
            int ord_bl = std_managers[id]->plane_cloud_vec_[search_result.first]->header.seq;

            IMUST &xx = multimap_scanPoses[id]->at(ord_bl)->x;
            double drift_p = (xx.R * loop_transform.first + xx.p - xc.p).norm();

            bool isPush = false;
            int step = -1;
            if(id == cur_id)
            {
              double span = smp->jour - keyframes->at(search_result.first)->jour;
              printf("drift: %lf %lf\n", drift_p, span);

              if(drift_p / span < ratio_drift)
              {
                isPush = true;
                step = stepsizes.size() - 2;

                if(relc_counts[id] > curr_halt && drift_p > 0.10)
                {
                  isOpt = true;
                  for(int &cnt: relc_counts) cnt = 0;
                }
              }
            }
            else
            {
              for(int i=0; i<ids.size(); i++)
                if(id == ids[i])
                  step = i;

              printf("drift: %lf %lf\n", drift_p, jours[id]);

              if(step == -1)
              {
                isGraph = true;
                isOpt = true;
                relc_counts[id] = 0;
                g_update = 1;
                isPush = true;
                jours[id] = 0;
              }
              else
              {
                if(drift_p / jours[id] < 0.05)
                {
                  jours[id] = 1e-6; // set to 0
                  isPush = true;
                  if(relc_counts[id] > prev_halt && drift_p > 0.25)
                  {
                    isOpt = true;
                    for(int &cnt: relc_counts) cnt = 0;
                  }
                }
              }

            }

            if(isPush)
            {
              match_num++;
              lp_edges.push(id, cur_id, ord_bl, buf_base-1, loop_transform.second, loop_transform.first, v6_init);
              if(step > -1)
              {
                int id1 = stepsizes[step] + ord_bl;
                int id2 = stepsizes.back() - 1;
                add_edge(id1, id2, loop_transform.second, loop_transform.first, graph, odom_noise);
                printf("addedge: (%d %d) (%d %d)\n", id, cur_id, ord_bl, buf_base-1);
              }
            }

            // if(isPush)
            // {
            // }

          }
        }

      }
      for(int &it: relc_counts) it++;
      std_manager->AddSTDescs(stds_vec);

      if(isGraph)
      {
        build_graph(initial, graph, cur_id, lp_edges, odom_noise, ids, stepsizes, 1);
      }

      if(isOpt)
      {
        gtsam::ISAM2Params parameters;
        parameters.relinearizeThreshold = 0.01;
        parameters.relinearizeSkip = 1;
        gtsam::ISAM2 isam(parameters);
        isam.update(graph, initial);

        for(int i=0; i<5; i++) isam.update();
        gtsam::Values results = isam.calculateEstimate();
        int resultsize = results.size();

        IMUST x1 = scanPoses->at(buf_base-1)->x;
        int idsize = ids.size();

        std::unique_lock<std::mutex> keyframe_guard(mtx_keyframe);
        history_kfsize = 0;
        for(int ii=0; ii<idsize; ii++)
        {
          int tip = ids[ii];
          for(int j=stepsizes[ii]; j<stepsizes[ii+1]; j++)
          {
            int ord = j - stepsizes[ii];
            multimap_scanPoses[tip]->at(ord)->set_state(results.at(j).cast<gtsam::Pose3>());
          }
        }
        for(int ii=0; ii<idsize; ii++)
        {
          int tip = ids[ii];
          for(Keyframe *kf: *multimap_keyframes[tip])
            kf->x0 = multimap_scanPoses[tip]->at(kf->id)->x;
        }

        initial.clear();
        for(int i=0; i<resultsize; i++)
          initial.insert(i, results.at(i).cast<gtsam::Pose3>());

        IMUST x3 = scanPoses->at(buf_base-1)->x;
        dx.p = x3.p - x3.R * x1.R.transpose() * x1.p;
        dx.R = x3.R * x1.R.transpose();
        x_key = x3;

        PVec pvec_tem;
        int subsize = keyframes->size();
        int init_num = 5;
        for(int i=subsize-init_num; i<subsize; i++)
        {
          if(i < 0) continue;
          Keyframe &sp = *(keyframes->at(i));
          sp.exist = 0;
          // Each keyframe is inserted once, not cumulatively on every pass.
          pvec_tem.clear();
          pvec_tem.reserve(sp.plptr->size());
          pointVar pv; pv.var.setZero();
          for(PointType &ap: sp.plptr->points)
          {
            pv.pnt << ap.x, ap.y, ap.z;
            pv.pnt = sp.x0.R * pv.pnt + sp.x0.p;
            for(int j=0; j<3; j++)
              pv.var(j, j) = ap.normal[j];
            pvec_tem.push_back(pv);
          }
          cut_voxel(map_loop, pvec_tem, win_size, 0);
        }

        if(subsize > init_num)
        {
          pl_kdmap->clear();
          for(int i=0; i<subsize-init_num; i++)
          {
            Keyframe &kf = *(keyframes->at(i));
            kf.exist = 1;
            PointType pp;
            pp.x = kf.x0.p[0]; pp.y = kf.x0.p[1]; pp.z = kf.x0.p[2];
            pp.intensity = cur_id; pp.curvature = i;
            pl_kdmap->push_back(pp);
          }

          kd_keyframes.setInputCloud(pl_kdmap);
          history_kfsize = pl_kdmap->size();
        }
        loop_detect = 1;
        keyframe_guard.unlock();

        vector<int> ids2 = ids; ids2.pop_back();
        ResultOutput::instance().pub_globalmap(multimap_keyframes, ids2, pub_pmap);
        ids2.clear(); ids2.push_back(ids.back());
        ResultOutput::instance().pub_globalmap(multimap_keyframes, ids2, pub_cmap);

      }

    }

    for(int i=0; i<std_managers.size(); i++)
      delete std_managers[i];
    malloc_trim(0);

    if(is_finish)
    {
      // Preserve each live session in its own gauge before final graph selection.
      // These poses correspond to saved marginalized PCD indices, NOT GBA poses.
      if(is_save_map) {
        for(size_t i=first_live_session; i<multimap_scanPoses.size(); ++i)
          FileReaderWriter::instance().save_pose(*multimap_scanPoses[i], sessionNames[i], "/session_local_poses.txt", savepath);
      }
      if(keyframes->empty())
      {
        std::lock_guard<std::mutex> end_guard(mtx_keyframe);
        for(auto *bl:*scanPoses) delete bl;
        delete scanPoses; delete keyframes;
        sessionNames.pop_back();
        std_managers.pop_back();
        multimap_scanPoses.pop_back();
        multimap_keyframes.pop_back();
        juds.pop_back();
        jours.pop_back();
        relc_counts.pop_back();
      }

      if(multimap_keyframes.empty())
      {
        printf("no data\n"); return;
      }

      int cur_id = std_managers.size() - 1;
      build_graph(initial, graph, cur_id, lp_edges, odom_noise, ids, stepsizes, 0);

      topDownProcess(initial, graph, ids, stepsizes);
      ResultOutput::instance().pub_final_snapshot(multimap_keyframes,ids);
    }

    if(is_save_map)
    {
      for(int i=0; i<ids.size(); i++)
        FileReaderWriter::instance().save_pose(*(multimap_scanPoses[ids[i]]), sessionNames[ids[i]], "/alidarState.txt", savepath);

      FileReaderWriter::instance().pgo_edges_io(lp_edges, sessionNames, 1, savepath, bagname);
    }

    loop_done=true;
    while(!odometry_stopped) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    while(!gba_stopped) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    for(int i=0; i<multimap_scanPoses.size(); i++)
    {
      for(int j=0; j<multimap_scanPoses[i]->size(); j++)
        delete multimap_scanPoses[i]->at(j);
      delete multimap_scanPoses[i];
    }
    for(int i=0; i<multimap_keyframes.size(); i++)
    {
      for(int j=0; j<multimap_keyframes[i]->size(); j++)
        delete multimap_keyframes[i]->at(j);
      delete multimap_keyframes[i];
    }

    malloc_trim(0);
  }

  // The top down process of HBA
  void topDownProcess(gtsam::Values &initial, gtsam::NonlinearFactorGraph &graph, vector<int> &ids, vector<int> &stepsizes)
  {
    cnct_map = ids;
    gba_size = multimap_keyframes.back()->size();
    gba_flag = 1;

    pcl::PointCloud<PointType> pl0;
    pub_pl_func(pl0, pub_pmap);
    pub_pl_func(pl0, pub_cmap);
    pub_pl_func(pl0, pub_scan);

    double t0 = get_time_sec();
    while(gba_flag && rclcpp::ok()) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    if(!rclcpp::ok()) return;

    for(PGO_Edge &edge: gba_edges1.edges)
    {
      vector<int> step(2);
      if(edge.is_adapt(ids, step))
      {
        int mp[2] = {stepsizes[step[0]], stepsizes[step[1]]};
        for(int i=0; i<edge.rots.size(); i++)
        {
          int id1 = mp[0] + edge.ids1[i];
          int id2 = mp[1] + edge.ids2[i];
          gtsam::noiseModel::Diagonal::shared_ptr v6_noise = gtsam::noiseModel::Diagonal::Variances(gtsam::Vector(edge.covs[i]));
          add_edge(id1, id2, edge.rots[i], edge.tras[i], graph, v6_noise);
        }
      }
    }

    for(PGO_Edge &edge: gba_edges2.edges)
    {
      vector<int> step(2);
      if(edge.is_adapt(ids, step))
      {
        int mp[2] = {stepsizes[step[0]], stepsizes[step[1]]};
        for(int i=0; i<edge.rots.size(); i++)
        {
          int id1 = mp[0] + edge.ids1[i];
          int id2 = mp[1] + edge.ids2[i];
          gtsam::noiseModel::Diagonal::shared_ptr v6_noise = gtsam::noiseModel::Diagonal::Variances(gtsam::Vector(edge.covs[i]));
          add_edge(id1, id2, edge.rots[i], edge.tras[i], graph, v6_noise);
        }
      }
    }

    gtsam::ISAM2Params parameters;
    parameters.relinearizeThreshold = 0.01;
    parameters.relinearizeSkip = 1;
    gtsam::ISAM2 isam(parameters);
    isam.update(graph, initial);

    for(int i=0; i<5; i++) isam.update();
    gtsam::Values results = isam.calculateEstimate();
    int resultsize = results.size();

    int idsize = ids.size();
    for(int ii=0; ii<idsize; ii++)
    {
      int tip = ids[ii];
      for(int j=stepsizes[ii]; j<stepsizes[ii+1]; j++)
      {
        int ord = j - stepsizes[ii];
        multimap_scanPoses[tip]->at(ord)->set_state(results.at(j).cast<gtsam::Pose3>());
      }
    }

    double t1 = get_time_sec();
    printf("GBA opt: %lfs\n", t1 - t0);

    for(int ii=0; ii<idsize; ii++)
    {
      int tip = ids[ii];
      for(Keyframe *smp: *multimap_keyframes[tip])
        smp->x0 = multimap_scanPoses[tip]->at(smp->id)->x;
    }

    vector<int> ids2 = ids; ids2.pop_back();
    ResultOutput::instance().pub_globalmap(multimap_keyframes, ids2, pub_pmap);
    ids2.clear(); ids2.push_back(ids.back());
    ResultOutput::instance().pub_globalmap(multimap_keyframes, ids2, pub_cmap);
  }

  // The bottom up to add edge in HBA
  void HBA_add_edge(vector<IMUST> &p_xs, vector<Keyframe*> &p_smps, PGO_Edges &gba_edges, vector<int> &maps, int max_iter, int thread_num, pcl::PointCloud<PointType>::Ptr plptr = nullptr)
  {
    review::StageTimer hba_timer(review::Timings::HBA);
    bool is_display = false;
    if(plptr == nullptr) is_display = true;

    double t0 = get_time_sec();
    vector<Keyframe*> smps;
    vector<IMUST> xs;
    int last_mp = -1, isCnct = 0;
    for(int i=0; i<p_smps.size(); i++)
    {
      Keyframe *smp = p_smps[i];
      if(smp->mp != last_mp)
      {
        isCnct = 0;
        for(int &m: maps)
        if(smp->mp == m)
        {
          isCnct = 1; break;
        }
        last_mp = smp->mp;
      }

      if(isCnct)
      {
        smps.push_back(smp);
        xs.push_back(p_xs[i]);
      }
    }

    int wdsize = smps.size();
    if(!wdsize) return;
    if(wdsize==1) {
      if(plptr) *plptr=*smps[0]->plptr;
      return; // no pair of poses to constrain
    }
    Eigen::MatrixXd hess;
    vector<double> gba_eigen_value_array_orig = gba_eigen_value_array;
    double gba_min_eigen_value_orig = gba_min_eigen_value;
    double gba_voxel_size_orig = gba_voxel_size;

    int up = 4;
    int converge_flag = 0;
    double converge_thre = 0.05;

    for(int iterCnt = 0; iterCnt < max_iter; iterCnt++)
    {
      if(converge_flag == 1 || iterCnt == max_iter-1)
      {
        // if(plptr == nullptr)
        // {
        //   break;
        // }

        gba_voxel_size = voxel_size;
        gba_eigen_value_array = configured_plane_ratios;
        gba_min_eigen_value = configured_min_eigen;
      }

      unordered_map<VOXEL_LOC, OctreeGBA*> oct_map;
      for(int i=0; i<wdsize; i++)
        OctreeGBA::cut_voxel(oct_map, xs[i], smps[i]->plptr, i, wdsize);

      LidarFactor voxhess(wdsize);
      OctreeGBA_multi_recut(oct_map, voxhess, thread_num);

      if(voxhess.plvec_voxels.empty()) {
        RCLCPP_WARN(g_node->get_logger(),"No shared planes for this HBA batch");
        hess.resize(0,0); break;
      }
      Lidar_BA_Optimizer opt_lsv;
      opt_lsv.thd_num = thread_num;
      vector<double> resis;
      bool is_converge = opt_lsv.damping_iter(xs, voxhess, &hess, resis, up, is_display);
      if(hess.size()==0 || resis.size()<2 || !std::isfinite(resis[0]) ||
         !std::isfinite(resis[1]) || resis[0]==0) {
        RCLCPP_WARN(g_node->get_logger(),"No valid HBA solve for this batch");
        hess.resize(0,0); break;
      }
      if(is_display)
        printf("%lf\n", fabs(resis[0] - resis[1]) / resis[0]);
      if((fabs(resis[0] - resis[1]) / resis[0] < converge_thre && is_converge) || (iterCnt == max_iter-2 && converge_flag == 0))
      {
        converge_thre = 0.01;
        if(converge_flag == 0)
        {
          converge_flag = 1;
        }
        else if(converge_flag == 1)
        {
          break;
        }
      }
    }

    gba_eigen_value_array = gba_eigen_value_array_orig;
    gba_min_eigen_value = gba_min_eigen_value_orig;
    gba_voxel_size = gba_voxel_size_orig;

    for(int i=0; hess.size()!=0 && i<wdsize - 1; i++)
    for(int j=i+1; j<wdsize; j++)
    {
      bool isAdd = true;
      Eigen::Matrix<double, 6, 1> v6;
      for(int k=0; k<6; k++)
      {
        double hc = fabs(hess(6*i+k, 6*j+k));
        if(!std::isfinite(hc) || hc < 1e-6) // original threshold
        {
          isAdd = false; break;
        }
        v6[k] = 1.0 / hc;
      }

      if(isAdd)
      {
        Keyframe &s1 = *smps[i]; Keyframe &s2 = *smps[j];
        Eigen::Vector3d tra = xs[i].R.transpose() * (xs[j].p - xs[i].p);
        Eigen::Matrix3d rot = xs[i].R.transpose() *  xs[j].R;
        gba_edges.push(s1.mp, s2.mp, s1.id, s2.id, rot, tra, v6);
      }
    }

    if(plptr != nullptr)
    {
      pcl::PointCloud<PointType> pl;
      IMUST xc = xs[0];
      for(int i=0; i<wdsize; i++)
      {
        Eigen::Vector3d dp = xc.R.transpose() * (xs[i].p - xc.p);
        Eigen::Matrix3d dR = xc.R.transpose() *  xs[i].R;
        for(PointType ap: smps[i]->plptr->points)
        {
          Eigen::Vector3d v3(ap.x, ap.y, ap.z);
          v3 = dR * v3 + dp;
          ap.x = v3[0]; ap.y = v3[1]; ap.z = v3[2];
          ap.intensity = smps[i]->mp;
          pl.push_back(ap);
        }
      }

      down_sampling_voxel(pl, voxel_size / 8);
      plptr->clear(); plptr->reserve(pl.size());
      for(PointType &ap: pl.points)
        plptr->push_back(ap);
    }
    else
    {
      // pcl::PointCloud<PointType> pl, path;
      // for(int i=0; i<wdsize; i++)
      // {
      //   PointType pt;
      //   pt.x = xs[i].p[0]; pt.y = xs[i].p[1]; pt.z = xs[i].p[2];
      //   path.push_back(pt);
      //   for(int j=1; j<smps[i]->plptr->size(); j+=2)
      //   {
      //     PointType ap = smps[i]->plptr->points[j];
      //     Eigen::Vector3d v3(ap.x, ap.y, ap.z);
      //     v3 = xs[i].R * v3 + xs[i].p;
      //     ap.x = v3[0]; ap.y = v3[1]; ap.z = v3[2];
      //     ap.intensity = smps[i]->mp;
      //     pl.push_back(ap);

      //     if(pl.size() > 1e7)
      //     {
      //       pl.clear();
      //       std::this_thread::sleep_for(std::chrono::duration<double>(0.05));
      //     }
      //   }
      // }
      // return;
    }

  }

  // The main thread of bottom up in global mapping
  void thd_globalmapping(rclcpp::Node::SharedPtr n)
  {
    get_param<double>(n, "GBA/voxel_size", gba_voxel_size, 1.0);
    get_param<double>(n, "GBA/min_eigen_value", gba_min_eigen_value, 0.01);
    get_param<vector<double>>(n, "GBA/eigen_value_array", gba_eigen_value_array, vector<double>());
    if(gba_eigen_value_array.size()<4 || !std::isfinite(gba_voxel_size) || !(gba_voxel_size>0) ||
       !std::isfinite(gba_min_eigen_value) || !(gba_min_eigen_value>0) ||
       !std::all_of(gba_eigen_value_array.begin(),gba_eigen_value_array.end(),[](double v){return std::isfinite(v) && v>0;}))
      throw std::invalid_argument("Invalid GBA configuration");
    for(double &iter: gba_eigen_value_array) iter = 1.0 / iter;
    int total_max_iter = 1;
    get_param<int>(n, "GBA/total_max_iter", total_max_iter, 1);

    if(total_max_iter<1) throw std::invalid_argument("GBA.total_max_iter must be positive");
    vector<Keyframe*> gba_submaps;
    deque<int> localID;

    int smp_mp = 0;
    int buf_base = 0;
    int wdsize = 10;
    int mgsize = 5;
    const int thread_num = gba_thread_num;

    while(rclcpp::ok() && !loop_done)
    {
      if(!sessions_ready || (is_finish && !gba_flag)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5)); continue;
      }
      std::unique_lock<std::mutex> table_guard(mtx_keyframe);
      if(multimap_keyframes.empty() || smp_mp>=int(multimap_keyframes.size()))
      {
        table_guard.unlock(); std::this_thread::sleep_for(std::chrono::milliseconds(20)); continue;
      }

      int smp_flag = 0;
      if(smp_mp+1 < multimap_keyframes.size() && !multimap_keyframes.back()->empty())
        smp_flag = 1;

      vector<Keyframe*> &smps = *multimap_keyframes[smp_mp];
      int total_ba = 0;
      if(gba_flag == 1 && smp_mp >= cnct_map.back() && gba_size <= buf_base)
      {
        printf("gba_flag enter: %d\n", gba_flag.load());
        total_ba = 1;
      }
      else if(smps.size() <= buf_base)
      {
        if(smp_flag == 0)
        {
          table_guard.unlock(); std::this_thread::sleep_for(std::chrono::milliseconds(20)); continue;
        }
      }
      else
      {
        smps[buf_base]->mp = smp_mp;
        localID.push_back(buf_base);

        buf_base++;
        if(localID.size() < wdsize)
        {
          table_guard.unlock(); std::this_thread::sleep_for(std::chrono::milliseconds(20)); continue;
        }
      }

      vector<IMUST> xs;
      vector<Keyframe*> smp_local;
      for(int i: localID)
      {
        xs.push_back(multimap_keyframes[smp_mp]->at(i)->x0);
        smp_local.push_back(multimap_keyframes[smp_mp]->at(i));
      }
      const bool session_end=smp_flag && int(smps.size())<=buf_base;
      table_guard.unlock();
      if(smp_local.empty()) {
        if(total_ba) gba_flag=0;
        else if(session_end) { ++smp_mp; buf_base=0; localID.clear(); }
        continue;
      }

      double tg1 = get_time_sec();

      // Use the state snapshot captured while table_guard was held.
      Keyframe *gba_smp = new Keyframe(xs[0]);
      vector<int> mps{smp_mp};
      HBA_add_edge(xs, smp_local, gba_edges1, mps, 1, 2, gba_smp->plptr);
      gba_smp->id = smp_local[0]->id;
      gba_smp->mp = smp_mp;
      gba_submaps.push_back(gba_smp);

      if(total_ba == 1)
      {
        printf("GBAsize: %d\n", gba_size);
        vector<IMUST> xs;
        mtx_keyframe.lock();
        for(Keyframe *smp: gba_submaps)
        {
          xs.push_back(multimap_scanPoses[smp->mp]->at(smp->id)->x);
        }
        mtx_keyframe.unlock();
        gba_edges2.edges.clear(); gba_edges2.mates.clear();
        HBA_add_edge(xs, gba_submaps, gba_edges2, cnct_map, total_max_iter, thread_num);

        if(is_finish)
        {
          for(int i=0; i<gba_submaps.size(); i++)
            delete gba_submaps[i];
        }
        gba_submaps.clear();

        malloc_trim(0);
        gba_flag = 0;
      }
      else if(session_end)
      {
        smp_mp++; buf_base = 0; localID.clear();
        // printf("switch: %d\n", smp_mp);
      }
      else
      {
        for(int i=0; i<mgsize; i++)
          localID.pop_front();
      }

    }
    for(auto *smp:gba_submaps) delete smp;
  }

};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::All);
  g_node = std::make_shared<rclcpp::Node>("voxelslam");
  g_tf_br = std::make_shared<tf2_ros::TransformBroadcaster>(g_node);

  auto qos = rclcpp::QoS(rclcpp::KeepLast(3));
  VOXEL_SLAM vs(g_node);
  if(navigation.increment || navigation.global_map)
    pub_cmap=g_node->create_publisher<sensor_msgs::msg::PointCloud2>("/map_cmap",qos);
  if(navigation.global_map)
    pub_pmap=g_node->create_publisher<sensor_msgs::msg::PointCloud2>("/map_pmap",qos);
  bool final_snapshot=false;
  get_param<bool>(g_node,"Output/final_snapshot",final_snapshot,false);
  get_param<int>(g_node,"Output/final_map_max_points",final_map_max_points,1000000);
  if(final_map_max_points<1 || final_map_max_points>5000000) throw std::invalid_argument("Invalid final_map_max_points");
  if(final_snapshot) pub_final_map=g_node->create_publisher<sensor_msgs::msg::PointCloud2>("/map_global",rclcpp::QoS(1).reliable().transient_local());
  if(navigation.scan)
    pub_scan=g_node->create_publisher<sensor_msgs::msg::PointCloud2>("/map_scan",qos);
  if(navigation.debug)
    pub_init=g_node->create_publisher<sensor_msgs::msg::PointCloud2>("/map_init",qos);
  mp = new int[vs.win_size];
  for(int i=0; i<vs.win_size; i++)
    mp[i] = i;

  pub_odom=g_node->create_publisher<nav_msgs::msg::Odometry>("/Odometry",10);
  pub_status=g_node->create_publisher<std_msgs::msg::String>("/slam/status",rclcpp::QoS(1).transient_local());
  std::atomic<bool> worker_failed{false};
  {
    // Spin the node in a dedicated thread so subscription callbacks fire while
    // the three worker threads run (they used to call ros::spinOnce()).
    // rclcpp installs SIGINT/SIGTERM handlers (SignalHandlerOptions::All) that
    // call rclcpp::shutdown(); that makes rclcpp::ok() false, so every
    // while(rclcpp::ok()) worker loop breaks and the executor's spin() returns.
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(g_node);
    thread spin_thread([&exec](){ exec.spin(); });

    // A worker exception must not terminate the process without a diagnostic.
    auto worker_failure=[&vs,&worker_failed](const char *name,const std::exception &e){
      worker_failed=true;
      RCLCPP_ERROR(g_node->get_logger(),"%s failed: %s",name,e.what());
      vs.loop_done=true;
      if(rclcpp::ok()) rclcpp::shutdown();
    };
    thread thread_loop([&](){
      try { vs.thd_loop_closure(g_node); }
      catch(const std::exception &e) { worker_failure("loop closure",e); }
    });
    thread thread_gba([&](){
      try { vs.thd_globalmapping(g_node); }
      catch(const std::exception &e) { worker_failure("global mapping",e); }
      vs.gba_stopped=true;
    });
    try { vs.thd_odometry_localmapping(g_node); }
    catch(const std::exception &e) { worker_failure("odometry",e); }
    vs.odometry_stopped=true;

    thread_loop.join();
    vs.loop_done=true;
    thread_gba.join();

    if(pub_final_map && rclcpp::ok() && !worker_failed &&
       !pub_final_map->wait_for_all_acked(std::chrono::seconds(2)))
      RCLCPP_WARN(g_node->get_logger(),"Final map acknowledgement timed out; use saved map files");
    exec.cancel();
    spin_thread.join();
    exec.remove_node(g_node);

  }
  if(review::perf.enabled) std::cout<<review::perf.report(true)<<std::endl;
  sub_imu.reset(); sub_pcl.reset();
#ifdef VOXELSLAM_WITH_LIVOX
  sub_pcl_livox.reset();
#endif
#ifdef VOXELSLAM_WITH_LEGACY_LIVOX
  sub_pcl_livox_legacy.reset();
#endif
  pub_scan.reset(); pub_cmap.reset(); pub_init.reset(); pub_pmap.reset(); pub_final_map.reset();
  pub_odom.reset(); pub_status.reset();
  navigation=Navigation{};
  g_tf_br.reset(); g_node.reset();
  for(auto *bl:vs.buf_lba2loop) delete bl;
  for(auto *bl:vs.buf_lba2loop_tem) delete bl;
  vector<OctoTree*> remaining;
  for(auto &entry:vs.map_loop) { entry.second->tras_ptr(remaining); delete entry.second; }
  for(auto *node:remaining) delete node;
  delete[] mp;
  if(rclcpp::ok()) rclcpp::shutdown();
  return worker_failed ? 1 : 0;
}
