#include <fstream>
#include <math.h>
#include <vector>
#include <mutex>
#include <queue>
#include <set>
#include <thread>
#include <iostream>
#include <string>
#include <optional>
#include <map>
#include <stdexcept>

#include <cstdlib>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/impl/search.hpp>
#include <pcl/range_image/range_image.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/registration/icp.h>
#include <pcl/features/normal_3d_omp.h>
#include <pcl/common/io.h>
#include <pcl/io/pcd_io.h>
#include <filesystem>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/octree/octree_pointcloud_voxelcentroid.h>
#include <pcl/filters/crop_box.h> 
#include <pcl_conversions/pcl_conversions.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <eigen3/Eigen/Dense>

#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot2.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <deque>
#include <atomic>

#include "aloam_velodyne/common.h"
#include "aloam_velodyne/tic_toc.h"

#include "scancontext/Scancontext.h"

using namespace gtsam;

using std::cout;
using std::endl;

double keyframeMeterGap;
double keyframeDegGap, keyframeRadGap;
double translationAccumulated = 1000000.0; // large value means must add the first given frame.
double rotaionAccumulated = 1000000.0; // large value means must add the first given frame.

bool isNowKeyFrame = false; 

Pose6D odom_pose_prev {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}; // init 
Pose6D odom_pose_curr {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}; // init pose is zero 

std::queue<nav_msgs::msg::Odometry::SharedPtr> odometryBuf;
std::queue<sensor_msgs::msg::PointCloud2::SharedPtr> fullResBuf;
std::queue<sensor_msgs::msg::NavSatFix::SharedPtr> gpsBuf;
std::queue<std::pair<int, int> > scLoopICPBuf;

std::mutex mBuf;
std::mutex mKF;
// Mutex protecting scManager during concurrent insertion and loop search.
std::mutex mSC;

double timeLaserOdometry = 0.0;
double timeLaser = 0.0;

pcl::PointCloud<PointType>::Ptr laserCloudFullRes(new pcl::PointCloud<PointType>());
pcl::PointCloud<PointType>::Ptr laserCloudMapAfterPGO(new pcl::PointCloud<PointType>());

std::vector<pcl::PointCloud<PointType>::Ptr> keyframeLaserClouds; 
// Finer copy of every keyframe (loop_refine_voxel) for the fine loop ICP.
std::vector<pcl::PointCloud<PointType>::Ptr> keyframeLaserCloudsFine;
std::vector<Pose6D> keyframePoses;
std::vector<Pose6D> keyframePosesUpdated;
std::vector<double> keyframeTimes;
int recentIdxUpdated = 0;

gtsam::NonlinearFactorGraph gtSAMgraph;
bool gtSAMgraphMade = false;
gtsam::Values initialEstimate;
gtsam::ISAM2 *isam;
gtsam::Values isamCurrentEstimate;

noiseModel::Diagonal::shared_ptr priorNoise;
noiseModel::Diagonal::shared_ptr odomNoise;
noiseModel::Base::shared_ptr robustLoopNoise;
noiseModel::Base::shared_ptr robustGPSNoise;

pcl::VoxelGrid<PointType> downSizeFilterScancontext;
SCManager scManager;
double scDistThres, scMaximumRadius;
double loopFitnessScoreThreshold;
double loopMaxOdomDistance;
double icpMaxCorrespondenceDistance;
double loopNoiseScore;
double odomRotationVariance;
double odomTranslationVariance;
// Per-axis variances. A value <= 0 means "same as the base variance above",
// so leaving them unset keeps the original isotropic noise models.
double odomZVariance;          // odometry edge, translation z
double odomRollPitchVariance;  // odometry edge, roll and pitch
double loopZVariance;          // loop edge, translation z
double loopRollPitchVariance;  // loop edge, roll and pitch
std::ofstream loopLogStream;   // accepted loops: prev curr fitness x y z roll pitch yaw
// Two-stage loop ICP. After the coarse point-to-point ICP passes the fitness
// gate, the loop is refined with point-to-plane ICP on finer clouds (max correspondence
// loop_refine_corr_1 then loop_refine_corr_2). Off = the original single ICP.
bool loopRefine;
double loopRefineVoxel, loopRefineCorr1, loopRefineCorr2;
int loopRefineNormalK;
bool loopYawInit = false;       // Initialize loop ICP yaw from Scan Context
bool loopGateUpdated = false;   // Distance gate using optimized keyframe poses
bool loopGateFirst = false;     // Apply distance gate before top-K ring-key search
double loopCauchyC = 1.0;       // Robust kernel scale for loop factors (whitened units)
int lastOptimizedIdx = -1;      // Highest keyframe index in the current iSAM2 estimate
std::map<std::pair<int, int>, float> loopYawGuess;   // Scan Context yaw per queued loop pair

pcl::VoxelGrid<PointType> downSizeFilterICP;
std::mutex mtxICP;
std::mutex mtxPosegraph;
std::mutex mtxRecentPose;

// Optional attitude (gravity tilt) prior per keyframe from the Xsens AHRS roll/pitch
// (IMU only, never RTK). Pose3AttitudeFactor: R_wb * bRef ~ n_w, yaw free.
//   bRef = B * up_xsens, up_xsens = R_ahrs^T * e_z;  B = fixed rotation LIO body <- Xsens frame
//   (identity when extrinsic_R is right); n_w = LIO world 'up', averaged over the first keyframes.
double attitudeSigmaDeg = 0.0;   // 0 = off
int attitudeEvery = 1;
int attitudeInitKeyframes = 20;
Eigen::Matrix3d attitudeB = Eigen::Matrix3d::Identity();
std::mutex mImu;
std::deque<std::pair<double, Eigen::Quaterniond>> imuOrientationBuf;
std::vector<std::pair<int, Eigen::Vector3d>> attitudePending;  // (node, up in body) before n_w is known
std::vector<Eigen::Vector3d> attitudeInitWorldUp;
bool attitudeReady = false;
Eigen::Vector3d attitudeWorldUp(0, 0, 1);
noiseModel::Diagonal::shared_ptr attitudeNoise;
int attitudeFactorCount = 0;

// Odometry edge across a LIO jump / data gap (consecutive keyframes further apart than
// odom_gap_step m; normal spacing is keyframe_meter_gap) gets a loose noise, so loops can re-place the
// trajectory after it instead of bending everything before it. 0 = off.
std::string loopKernel = "cauchy";  // "cauchy" (default) or "dcs" (dynamic covariance scaling)
double odomGapStep = 0.0;
double odomGapRotVariance = 0.1;
double odomGapTransVariance = 100.0;
noiseModel::Diagonal::shared_ptr odomGapNoise;
int odomGapCount = 0;

// Freeze the pose graph if an odometry step exceeds odom_lost_step or iSAM2 throws;
// subsequent keyframes are extrapolated rigidly from the last optimized pose.
double odomLostStep = 0.0;   // 0 = off
std::atomic<bool> isamFrozen{false};

pcl::PointCloud<PointType>::Ptr laserCloudMapPGO(new pcl::PointCloud<PointType>());
pcl::VoxelGrid<PointType> downSizeFilterMapPGO;
bool laserCloudMapPGORedraw = true;

// Disabled: GNSS/RTK is not fused into the pose graph.
bool useGPS = false;
sensor_msgs::msg::NavSatFix::SharedPtr currGPS;
bool hasGPSforThisKF = false;
bool gpsOffsetInitialized = false; 
double gpsAltitudeInitOffset = 0.0;
double recentOptimizedX = 0.0;
double recentOptimizedY = 0.0;

std::shared_ptr<rclcpp::Node> g_node;
std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubMapAftPGO;
rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftPGO;
rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPathAftPGO;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLoopScanLocal;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLoopSubmapLocal;
rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomRepubVerifier;

std::string save_directory;
std::string pgKITTIformat, pgScansDirectory;
std::string odomKITTIformat;
std::fstream pgTimeSaveStream;

double stampToSec(const builtin_interfaces::msg::Time &stamp) {
    return rclcpp::Time(stamp).seconds();
}

builtin_interfaces::msg::Time secToStamp(double seconds) {
    const int64_t nanoseconds = static_cast<int64_t>(seconds * 1e9);
    builtin_interfaces::msg::Time stamp;
    stamp.sec = static_cast<int32_t>(nanoseconds / 1000000000LL);
    stamp.nanosec = static_cast<uint32_t>(nanoseconds % 1000000000LL);
    return stamp;
}

std::string padZeros(int val, int num_digits = 6) {
  std::ostringstream out;
  out << std::internal << std::setfill('0') << std::setw(num_digits) << val;
  return out.str();
}

gtsam::Pose3 Pose6DtoGTSAMPose3(const Pose6D& p)
{
    return gtsam::Pose3( gtsam::Rot3::RzRyRx(p.roll, p.pitch, p.yaw), gtsam::Point3(p.x, p.y, p.z) );
} // Pose6DtoGTSAMPose3

void saveOdometryVerticesKITTIformat(std::string _filename)
{
    // ref from gtsam's original code "dataset.cpp"
    std::vector<Pose6D> posesSnapshot;
    mKF.lock();
    posesSnapshot = keyframePoses;
    mKF.unlock();
    std::fstream stream(_filename.c_str(), std::fstream::out);
    for(const auto& _pose6d: posesSnapshot) {
        gtsam::Pose3 pose = Pose6DtoGTSAMPose3(_pose6d);
        Point3 t = pose.translation();
        Rot3 R = pose.rotation();
        auto col1 = R.column(1); // Point3
        auto col2 = R.column(2); // Point3
        auto col3 = R.column(3); // Point3

        stream << col1.x() << " " << col2.x() << " " << col3.x() << " " << t.x() << " "
               << col1.y() << " " << col2.y() << " " << col3.y() << " " << t.y() << " "
               << col1.z() << " " << col2.z() << " " << col3.z() << " " << t.z() << std::endl;
    }
}

void saveOptimizedVerticesKITTIformat(gtsam::Values _estimates, std::string _filename)
{
    using namespace gtsam;

    // ref from gtsam's original code "dataset.cpp"
    std::fstream stream(_filename.c_str(), std::fstream::out);

    for(const auto& key_value: _estimates) {
        auto p = dynamic_cast<const GenericValue<Pose3>*>(&key_value.value);
        if (!p) continue;

        const Pose3& pose = p->value();

        Point3 t = pose.translation();
        Rot3 R = pose.rotation();
        auto col1 = R.column(1); // Point3
        auto col2 = R.column(2); // Point3
        auto col3 = R.column(3); // Point3

        stream << col1.x() << " " << col2.x() << " " << col3.x() << " " << t.x() << " "
               << col1.y() << " " << col2.y() << " " << col3.y() << " " << t.y() << " "
               << col1.z() << " " << col2.z() << " " << col3.z() << " " << t.z() << std::endl;
    }
    // Extrapolate remaining keyframes rigidly when the pose graph is frozen.
    if (isamFrozen && _estimates.size() > 0) {
        std::vector<Pose6D> raw;
        { std::lock_guard<std::mutex> lk(mKF); raw = keyframePoses; }
        const size_t n = _estimates.size();
        if (n <= raw.size() && _estimates.exists(n - 1)) {
            const Pose3 corr = _estimates.at<Pose3>(n - 1) * Pose6DtoGTSAMPose3(raw[n - 1]).inverse();
            for (size_t k = n; k < raw.size(); ++k) {
                const Pose3 pose = corr * Pose6DtoGTSAMPose3(raw[k]);
                const Point3 t = pose.translation();
                const Eigen::Matrix3d R = pose.rotation().matrix();
                stream << R(0,0) << " " << R(0,1) << " " << R(0,2) << " " << t.x() << " "
                       << R(1,0) << " " << R(1,1) << " " << R(1,2) << " " << t.y() << " "
                       << R(2,0) << " " << R(2,1) << " " << R(2,2) << " " << t.z() << std::endl;
            }
        }
    }
}

void laserOdometryHandler(nav_msgs::msg::Odometry::SharedPtr _laserOdometry)
{
	mBuf.lock();
	odometryBuf.push(_laserOdometry);
	mBuf.unlock();
} // laserOdometryHandler

void laserCloudFullResHandler(sensor_msgs::msg::PointCloud2::SharedPtr _laserCloudFullRes)
{
	mBuf.lock();
	fullResBuf.push(_laserCloudFullRes);
	mBuf.unlock();
} // laserCloudFullResHandler

void gpsHandler(sensor_msgs::msg::NavSatFix::SharedPtr _gps)
{
    if(useGPS) {
        mBuf.lock();
        gpsBuf.push(_gps);
        mBuf.unlock();
    }
} // gpsHandler

void imuOrientationHandler(sensor_msgs::msg::Imu::SharedPtr _imu)
{
    const auto &q = _imu->orientation;
    if (q.w == 0.0 && q.x == 0.0 && q.y == 0.0 && q.z == 0.0)
        return;
    const double t = _imu->header.stamp.sec + 1e-9 * _imu->header.stamp.nanosec;
    std::lock_guard<std::mutex> lock(mImu);
    if (!imuOrientationBuf.empty() && t <= imuOrientationBuf.back().first)
        return;
    imuOrientationBuf.emplace_back(t, Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized());
    while (imuOrientationBuf.size() > 1 && imuOrientationBuf.back().first - imuOrientationBuf.front().first > 30.0)
        imuOrientationBuf.pop_front();
} // imuOrientationHandler

// AHRS 'up' direction in the Xsens frame at time t (slerp between the bracketing samples).
std::optional<Eigen::Vector3d> ahrsUpAt(double t)
{
    std::lock_guard<std::mutex> lock(mImu);
    if (imuOrientationBuf.size() < 2 || t < imuOrientationBuf.front().first || t > imuOrientationBuf.back().first)
        return std::nullopt;
    auto it = std::lower_bound(imuOrientationBuf.begin(), imuOrientationBuf.end(), t,
                               [](const std::pair<double, Eigen::Quaterniond> &a, double v) { return a.first < v; });
    if (it == imuOrientationBuf.begin())
        ++it;
    const auto &a = *(it - 1), &b = *it;
    if (b.first - a.first > 0.1)
        return std::nullopt;
    const double u = (t - a.first) / (b.first - a.first);
    const Eigen::Quaterniond q = a.second.slerp(u, b.second);
    return q.toRotationMatrix().transpose() * Eigen::Vector3d::UnitZ();
}

// Called from process_pg after node `idx` (pose R_wb) is in the graph. Caller holds no graph lock.
void addAttitudeForKeyframe(int idx, const gtsam::Pose3 &pose, double t)
{
    if (attitudeSigmaDeg <= 0.0 || idx % attitudeEvery != 0)
        return;
    const auto up_x = ahrsUpAt(t);
    if (!up_x)
        return;
    const Eigen::Vector3d up_b = (attitudeB * (*up_x)).normalized();
    std::lock_guard<std::mutex> lock(mtxPosegraph);
    auto add = [&](int k, const Eigen::Vector3d &ub) {
        gtSAMgraph.add(gtsam::Pose3AttitudeFactor(k, gtsam::Unit3(attitudeWorldUp), attitudeNoise, gtsam::Unit3(ub)));
        ++attitudeFactorCount;
    };
    if (attitudeReady) {
        add(idx, up_b);
        return;
    }
    attitudePending.emplace_back(idx, up_b);
    attitudeInitWorldUp.push_back(pose.rotation().matrix() * up_b);
    if (static_cast<int>(attitudeInitWorldUp.size()) >= attitudeInitKeyframes) {
        Eigen::Vector3d m = Eigen::Vector3d::Zero();
        for (const auto &v : attitudeInitWorldUp) m += v;
        attitudeWorldUp = m.normalized();
        attitudeReady = true;
        for (const auto &pk : attitudePending) add(pk.first, pk.second);
        attitudePending.clear();
        RCLCPP_INFO(g_node->get_logger(), "attitude factors on: world up (%.4f %.4f %.4f), sigma %.2f deg",
                    attitudeWorldUp.x(), attitudeWorldUp.y(), attitudeWorldUp.z(), attitudeSigmaDeg);
    }
}

void initNoises( void )
{
    gtsam::Vector priorNoiseVector6(6);
    priorNoiseVector6 << 1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12;
    priorNoise = noiseModel::Diagonal::Variances(priorNoiseVector6);

    gtsam::Vector odomNoiseVector6(6);
    // GTSAM Pose3 tangent order is rotation (rad^2), then translation (m^2).
    // Order: roll, pitch, yaw, x, y, z (local frame of the edge).
    const double odomRP = odomRollPitchVariance > 0.0 ? odomRollPitchVariance : odomRotationVariance;
    const double odomZ = odomZVariance > 0.0 ? odomZVariance : odomTranslationVariance;
    odomNoiseVector6 << odomRP, odomRP, odomRotationVariance,
                        odomTranslationVariance, odomTranslationVariance, odomZ;
    odomNoise = noiseModel::Diagonal::Variances(odomNoiseVector6);

    gtsam::Vector robustNoiseVector6(6); // gtsam::Pose3 factor has 6 elements (6D)
    const double loopRP = loopRollPitchVariance > 0.0 ? loopRollPitchVariance : loopNoiseScore;
    const double loopZ = loopZVariance > 0.0 ? loopZVariance : loopNoiseScore;
    robustNoiseVector6 << loopRP, loopRP, loopNoiseScore, loopNoiseScore, loopNoiseScore, loopZ;
    gtsam::noiseModel::mEstimator::Base::shared_ptr loopEstimator;
    if (loopKernel == "dcs")
        loopEstimator = gtsam::noiseModel::mEstimator::DCS::Create(loopCauchyC);
    else if (loopKernel == "cauchy")
        loopEstimator = gtsam::noiseModel::mEstimator::Cauchy::Create(loopCauchyC);
    else
        throw std::runtime_error("loop_kernel must be cauchy or dcs");
    robustLoopNoise = gtsam::noiseModel::Robust::Create(
                    loopEstimator, gtsam::noiseModel::Diagonal::Variances(robustNoiseVector6) );

    double bigNoiseTolerentToXY = 1000000000.0; // 1e9
    double gpsAltitudeNoiseScore = 250.0; // if height is misaligned after loop clsosing, use this value bigger
    gtsam::Vector robustNoiseVector3(3); // gps factor has 3 elements (xyz)
    robustNoiseVector3 << bigNoiseTolerentToXY, bigNoiseTolerentToXY, gpsAltitudeNoiseScore; // means only caring altitude here. (because LOAM-like-methods tends to be asymptotically flyging)
    robustGPSNoise = gtsam::noiseModel::Robust::Create(
                    gtsam::noiseModel::mEstimator::Cauchy::Create(1), // optional: replacing Cauchy by DCS or GemanMcClure is okay but Cauchy is empirically good.
                    gtsam::noiseModel::Diagonal::Variances(robustNoiseVector3) );

    {
        gtsam::Vector v(6);
        v << odomGapRotVariance, odomGapRotVariance, odomGapRotVariance,
             odomGapTransVariance, odomGapTransVariance, odomGapTransVariance;
        odomGapNoise = noiseModel::Diagonal::Variances(v);
    }
    if (attitudeSigmaDeg > 0.0)
        attitudeNoise = noiseModel::Isotropic::Sigma(2, attitudeSigmaDeg * M_PI / 180.0);
} // initNoises

Pose6D getOdom(nav_msgs::msg::Odometry::SharedPtr _odom)
{
    auto tx = _odom->pose.pose.position.x;
    auto ty = _odom->pose.pose.position.y;
    auto tz = _odom->pose.pose.position.z;

    double roll, pitch, yaw;
    geometry_msgs::msg::Quaternion quat = _odom->pose.pose.orientation;
    tf2::Matrix3x3(tf2::Quaternion(quat.x, quat.y, quat.z, quat.w)).getRPY(roll, pitch, yaw);

    return Pose6D{tx, ty, tz, roll, pitch, yaw}; 
} // getOdom

Pose6D diffTransformation(const Pose6D& _p1, const Pose6D& _p2)
{
    Eigen::Affine3f SE3_p1 = pcl::getTransformation(_p1.x, _p1.y, _p1.z, _p1.roll, _p1.pitch, _p1.yaw);
    Eigen::Affine3f SE3_p2 = pcl::getTransformation(_p2.x, _p2.y, _p2.z, _p2.roll, _p2.pitch, _p2.yaw);
    Eigen::Matrix4f SE3_delta0 = SE3_p1.matrix().inverse() * SE3_p2.matrix();
    Eigen::Affine3f SE3_delta; SE3_delta.matrix() = SE3_delta0;
    float dx, dy, dz, droll, dpitch, dyaw;
    pcl::getTranslationAndEulerAngles (SE3_delta, dx, dy, dz, droll, dpitch, dyaw);
    // std::cout << "delta : " << dx << ", " << dy << ", " << dz << ", " << droll << ", " << dpitch << ", " << dyaw << std::endl;

    return Pose6D{double(abs(dx)), double(abs(dy)), double(abs(dz)), double(abs(droll)), double(abs(dpitch)), double(abs(dyaw))};
} // SE3Diff

pcl::PointCloud<PointType>::Ptr local2global(const pcl::PointCloud<PointType>::Ptr &cloudIn, const Pose6D& tf)
{
    pcl::PointCloud<PointType>::Ptr cloudOut(new pcl::PointCloud<PointType>());

    int cloudSize = cloudIn->size();
    cloudOut->resize(cloudSize);

    Eigen::Affine3f transCur = pcl::getTransformation(tf.x, tf.y, tf.z, tf.roll, tf.pitch, tf.yaw);
    
    int numberOfCores = 16;
    #pragma omp parallel for num_threads(numberOfCores)
    for (int i = 0; i < cloudSize; ++i)
    {
        const auto &pointFrom = cloudIn->points[i];
        cloudOut->points[i].x = transCur(0,0) * pointFrom.x + transCur(0,1) * pointFrom.y + transCur(0,2) * pointFrom.z + transCur(0,3);
        cloudOut->points[i].y = transCur(1,0) * pointFrom.x + transCur(1,1) * pointFrom.y + transCur(1,2) * pointFrom.z + transCur(1,3);
        cloudOut->points[i].z = transCur(2,0) * pointFrom.x + transCur(2,1) * pointFrom.y + transCur(2,2) * pointFrom.z + transCur(2,3);
        cloudOut->points[i].intensity = pointFrom.intensity;
    }

    return cloudOut;
}

void pubPath( void )
{
    // pub odom and path 
    nav_msgs::msg::Odometry odomAftPGO;
    nav_msgs::msg::Path pathAftPGO;
    pathAftPGO.header.frame_id = "camera_init";
    mKF.lock(); 
    // for (int node_idx=0; node_idx < int(keyframePosesUpdated.size()) - 1; node_idx++) // -1 is just delayed visualization (because sometimes mutexed while adding(push_back) a new one)
    for (int node_idx=0; node_idx < recentIdxUpdated; node_idx++) // -1 is just delayed visualization (because sometimes mutexed while adding(push_back) a new one)
    {
        const Pose6D& pose_est = keyframePosesUpdated.at(node_idx); // upodated poses
        // const gtsam::Pose3& pose_est = isamCurrentEstimate.at<gtsam::Pose3>(node_idx);

        nav_msgs::msg::Odometry odomAftPGOthis;
        odomAftPGOthis.header.frame_id = "camera_init";
        odomAftPGOthis.child_frame_id = "/aft_pgo";
        odomAftPGOthis.header.stamp = secToStamp(keyframeTimes.at(node_idx));
        odomAftPGOthis.pose.pose.position.x = pose_est.x;
        odomAftPGOthis.pose.pose.position.y = pose_est.y;
        odomAftPGOthis.pose.pose.position.z = pose_est.z;
        tf2::Quaternion q;
        q.setRPY(pose_est.roll, pose_est.pitch, pose_est.yaw);
        odomAftPGOthis.pose.pose.orientation = tf2::toMsg(q);
        odomAftPGO = odomAftPGOthis;

        geometry_msgs::msg::PoseStamped poseStampAftPGO;
        poseStampAftPGO.header = odomAftPGOthis.header;
        poseStampAftPGO.pose = odomAftPGOthis.pose.pose;

        pathAftPGO.header.stamp = odomAftPGOthis.header.stamp;
        pathAftPGO.header.frame_id = "camera_init";
        pathAftPGO.poses.push_back(poseStampAftPGO);
    }
    mKF.unlock(); 
    pubOdomAftPGO->publish(odomAftPGO); // last pose 
    pubPathAftPGO->publish(pathAftPGO); // poses 

    geometry_msgs::msg::TransformStamped transform;
    transform.header = odomAftPGO.header;
    transform.header.frame_id = "camera_init";
    transform.child_frame_id = "aft_pgo";
    transform.transform.translation.x = odomAftPGO.pose.pose.position.x;
    transform.transform.translation.y = odomAftPGO.pose.pose.position.y;
    transform.transform.translation.z = odomAftPGO.pose.pose.position.z;
    transform.transform.rotation = odomAftPGO.pose.pose.orientation;
    tf_broadcaster->sendTransform(transform);
} // pubPath

void updatePoses(void)
{
    mKF.lock(); 
    for (int node_idx=0; node_idx < int(isamCurrentEstimate.size()); node_idx++)
    {
        Pose6D& p =keyframePosesUpdated[node_idx];
        p.x = isamCurrentEstimate.at<gtsam::Pose3>(node_idx).translation().x();
        p.y = isamCurrentEstimate.at<gtsam::Pose3>(node_idx).translation().y();
        p.z = isamCurrentEstimate.at<gtsam::Pose3>(node_idx).translation().z();
        p.roll = isamCurrentEstimate.at<gtsam::Pose3>(node_idx).rotation().roll();
        p.pitch = isamCurrentEstimate.at<gtsam::Pose3>(node_idx).rotation().pitch();
        p.yaw = isamCurrentEstimate.at<gtsam::Pose3>(node_idx).rotation().yaw();
    }
    lastOptimizedIdx = int(isamCurrentEstimate.size()) - 1;
    mKF.unlock();

    mtxRecentPose.lock();
    const gtsam::Pose3& lastOptimizedPose = isamCurrentEstimate.at<gtsam::Pose3>(int(isamCurrentEstimate.size())-1);
    recentOptimizedX = lastOptimizedPose.translation().x();
    recentOptimizedY = lastOptimizedPose.translation().y();

    recentIdxUpdated = int(keyframePosesUpdated.size()) - 1;

    mtxRecentPose.unlock();
} // updatePoses

void runISAM2opt(void)
{
    // called when a variable added 
    if (isamFrozen) {
        gtSAMgraph.resize(0);
        initialEstimate.clear();
        return;
    }
    try {
        isam->update(gtSAMgraph, initialEstimate);
        isam->update();
    } catch (const std::exception &e) {
        isamFrozen = true;
        RCLCPP_ERROR(g_node->get_logger(), "iSAM2 update failed (%s); pose graph frozen at %zu nodes",
                     e.what(), static_cast<size_t>(isamCurrentEstimate.size()));
        gtSAMgraph.resize(0);
        initialEstimate.clear();
        return;
    }
    
    gtSAMgraph.resize(0);
    initialEstimate.clear();

    isamCurrentEstimate = isam->calculateEstimate();
    updatePoses();
}

pcl::PointCloud<PointType>::Ptr transformPointCloud(pcl::PointCloud<PointType>::Ptr cloudIn, gtsam::Pose3 transformIn)
{
    pcl::PointCloud<PointType>::Ptr cloudOut(new pcl::PointCloud<PointType>());

    int cloudSize = cloudIn->size();
    cloudOut->resize(cloudSize);

    Eigen::Affine3f transCur = pcl::getTransformation(
                                    transformIn.translation().x(), transformIn.translation().y(), transformIn.translation().z(), 
                                    transformIn.rotation().roll(), transformIn.rotation().pitch(), transformIn.rotation().yaw() );
    
    int numberOfCores = 8; // TODO move to yaml 
    #pragma omp parallel for num_threads(numberOfCores)
    for (int i = 0; i < cloudSize; ++i)
    {
        const PointType *pointFrom = &cloudIn->points[i];
        cloudOut->points[i].x = transCur(0,0) * pointFrom->x + transCur(0,1) * pointFrom->y + transCur(0,2) * pointFrom->z + transCur(0,3);
        cloudOut->points[i].y = transCur(1,0) * pointFrom->x + transCur(1,1) * pointFrom->y + transCur(1,2) * pointFrom->z + transCur(1,3);
        cloudOut->points[i].z = transCur(2,0) * pointFrom->x + transCur(2,1) * pointFrom->y + transCur(2,2) * pointFrom->z + transCur(2,3);
        cloudOut->points[i].intensity = pointFrom->intensity;
    }
    return cloudOut;
} // transformPointCloud

void loopFindNearKeyframesCloud(pcl::PointCloud<PointType>::Ptr& nearKeyframes,
                                const int& key, const int& submap_size,
                                const int& root_idx, bool fine = false)
{
    // Build a local submap in root_idx's frame. Each scan must use its own
    // optimized pose relative to the root; applying the root pose to every
    // neighboring scan collapses/warps the target submap and corrupts ICP.
    nearKeyframes->clear();
    std::vector<pcl::PointCloud<PointType>::Ptr> cloudSnapshot;
    std::vector<Pose6D> poseSnapshot;
    mKF.lock();
    cloudSnapshot = fine ? keyframeLaserCloudsFine : keyframeLaserClouds;
    poseSnapshot = keyframePosesUpdated;
    mKF.unlock();

    if (root_idx < 0 || root_idx >= static_cast<int>(poseSnapshot.size()))
        return;
    const gtsam::Pose3 rootPose = Pose6DtoGTSAMPose3(poseSnapshot[root_idx]);
    for (int i = -submap_size; i <= submap_size; ++i) {
        int keyNear = key + i;
        if (keyNear < 0 || keyNear >= static_cast<int>(cloudSnapshot.size()) ||
            keyNear >= static_cast<int>(poseSnapshot.size()))
            continue;

        const gtsam::Pose3 keyPose = Pose6DtoGTSAMPose3(poseSnapshot[keyNear]);
        const gtsam::Pose3 root_T_key = rootPose.between(keyPose);
        *nearKeyframes += *transformPointCloud(cloudSnapshot[keyNear], root_T_key);
    }

    if (nearKeyframes->empty())
        return;

    // downsample near keyframes
    pcl::PointCloud<PointType>::Ptr cloud_temp(new pcl::PointCloud<PointType>());
    // Thread-local voxel filter for fine submap downsampling.
    pcl::VoxelGrid<PointType> fineFilter;
    fineFilter.setLeafSize(loopRefineVoxel, loopRefineVoxel, loopRefineVoxel);
    pcl::VoxelGrid<PointType>& filter = fine ? fineFilter : downSizeFilterICP;
    filter.setInputCloud(nearKeyframes);
    filter.filter(*cloud_temp);
    *nearKeyframes = *cloud_temp;
} // loopFindNearKeyframesCloud


std::optional<gtsam::Pose3> doICPVirtualRelative( int _loop_kf_idx, int _curr_kf_idx, float _yaw_guess = 0.0f )
{
    // parse pointclouds
    int historyKeyframeSearchNum = 25; // enough. ex. [-25, 25] covers submap length of 50x1 = 50m if every kf gap is 1m
    pcl::PointCloud<PointType>::Ptr cureKeyframeCloud(new pcl::PointCloud<PointType>());
    pcl::PointCloud<PointType>::Ptr targetKeyframeCloud(new pcl::PointCloud<PointType>());
    loopFindNearKeyframesCloud(cureKeyframeCloud, _curr_kf_idx, 0, _curr_kf_idx);
    loopFindNearKeyframesCloud(targetKeyframeCloud, _loop_kf_idx, historyKeyframeSearchNum, _loop_kf_idx); 

    if (cureKeyframeCloud->empty() || targetKeyframeCloud->empty())
        return std::nullopt;

    // loop verification 
    sensor_msgs::msg::PointCloud2 cureKeyframeCloudMsg;
    pcl::toROSMsg(*cureKeyframeCloud, cureKeyframeCloudMsg);
    cureKeyframeCloudMsg.header.frame_id = "camera_init";
    pubLoopScanLocal->publish(cureKeyframeCloudMsg);

    sensor_msgs::msg::PointCloud2 targetKeyframeCloudMsg;
    pcl::toROSMsg(*targetKeyframeCloud, targetKeyframeCloudMsg);
    targetKeyframeCloudMsg.header.frame_id = "camera_init";
    pubLoopSubmapLocal->publish(targetKeyframeCloudMsg);

    // ICP Settings
    pcl::IterativeClosestPoint<PointType, PointType> icp;
    icp.setMaxCorrespondenceDistance(icpMaxCorrespondenceDistance);
    icp.setMaximumIterations(100);
    icp.setTransformationEpsilon(1e-6);
    icp.setEuclideanFitnessEpsilon(1e-6);
    icp.setRANSACIterations(0);

    // Align pointclouds
    icp.setInputSource(cureKeyframeCloud);
    icp.setInputTarget(targetKeyframeCloud);
    pcl::PointCloud<PointType>::Ptr unused_result(new pcl::PointCloud<PointType>());
    // Initialize ICP yaw from Scan Context sector shift when enabled.
    Eigen::Matrix4f icpGuess = Eigen::Matrix4f::Identity();
    if (loopYawInit) {
        icpGuess.block<3, 3>(0, 0) = Eigen::AngleAxisf(_yaw_guess, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    }
    icp.align(*unused_result, icpGuess);
 
    if (icp.hasConverged() == false || icp.getFitnessScore() > loopFitnessScoreThreshold) {
        std::cout << "[SC loop] ICP fitness test failed (" << icp.getFitnessScore() << " > " << loopFitnessScoreThreshold << "). Reject this SC loop." << std::endl;
        return std::nullopt;
    } else {
        std::cout << "[SC loop] ICP fitness test passed (" << icp.getFitnessScore() << " < " << loopFitnessScoreThreshold << "). Add this SC loop." << std::endl;
    }

    // Get pose transformation
    float x, y, z, roll, pitch, yaw;
    Eigen::Affine3f correctionLidarFrame;
    correctionLidarFrame = icp.getFinalTransformation();
    if (loopRefine) {
        pcl::PointCloud<PointType>::Ptr fineSource(new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr fineTarget(new pcl::PointCloud<PointType>());
        loopFindNearKeyframesCloud(fineSource, _curr_kf_idx, 0, _curr_kf_idx, true);
        loopFindNearKeyframesCloud(fineTarget, _loop_kf_idx, historyKeyframeSearchNum, _loop_kf_idx, true);
        auto withNormals = [](const pcl::PointCloud<PointType>::Ptr& in) {
            pcl::NormalEstimationOMP<PointType, pcl::Normal> ne;
            pcl::PointCloud<pcl::Normal> normals;
            ne.setInputCloud(in);
            ne.setKSearch(loopRefineNormalK);
            ne.compute(normals);
            pcl::PointCloud<pcl::PointXYZINormal>::Ptr out(new pcl::PointCloud<pcl::PointXYZINormal>());
            pcl::concatenateFields(*in, normals, *out);
            std::vector<int> keep;
            pcl::removeNaNNormalsFromPointCloud(*out, *out, keep);
            return out;
        };
        if (fineSource->size() > 100 && fineTarget->size() > 100) {
            auto src = withNormals(fineSource);
            auto tgt = withNormals(fineTarget);
            Eigen::Matrix4f guess = correctionLidarFrame.matrix();
            bool ok = true;
            for (double maxCorr : {loopRefineCorr1, loopRefineCorr2}) {
                pcl::IterativeClosestPointWithNormals<pcl::PointXYZINormal, pcl::PointXYZINormal> fineIcp;
                fineIcp.setMaxCorrespondenceDistance(maxCorr);
                fineIcp.setMaximumIterations(50);
                fineIcp.setTransformationEpsilon(1e-6);
                fineIcp.setEuclideanFitnessEpsilon(1e-6);
                fineIcp.setInputSource(src);
                fineIcp.setInputTarget(tgt);
                pcl::PointCloud<pcl::PointXYZINormal> aligned;
                fineIcp.align(aligned, guess);
                if (!fineIcp.hasConverged()) { ok = false; break; }
                guess = fineIcp.getFinalTransformation();
            }
            if (ok) {
                const Eigen::Vector3f delta = guess.block<3, 1>(0, 3) - correctionLidarFrame.translation();
                std::cout << "[SC loop] refined: translation changed by " << delta.norm() << " m" << std::endl;
                correctionLidarFrame = Eigen::Affine3f(guess);
            } else {
                std::cout << "[SC loop] refinement did not converge; keeping the coarse ICP" << std::endl;
            }
        }
    }
    pcl::getTranslationAndEulerAngles (correctionLidarFrame, x, y, z, roll, pitch, yaw);
    const gtsam::Pose3 sourceToTarget(
        Rot3::RzRyRx(roll, pitch, yaw), Point3(x, y, z));
    if (loopLogStream.is_open()) {
        loopLogStream << _loop_kf_idx << " " << _curr_kf_idx << " " << icp.getFitnessScore() << " "
                      << x << " " << y << " " << z << " " << roll << " " << pitch << " " << yaw
                      << std::endl;
    }
    // Source is expressed in the current keyframe frame and target in the
    // loop keyframe frame, so ICP returns exactly T_loop_current required by
    // GTSAM's BetweenFactor(loop, current).
    return sourceToTarget;
} // doICPVirtualRelative

void process_pg()
{
    while(rclcpp::ok())
    {
		while ( !odometryBuf.empty() && !fullResBuf.empty() )
        {
            //
            // pop and check keyframe is or not  
            // 
			mBuf.lock();       
            while (!odometryBuf.empty() && stampToSec(odometryBuf.front()->header.stamp) < stampToSec(fullResBuf.front()->header.stamp))
                odometryBuf.pop();
            if (odometryBuf.empty())
            {
                mBuf.unlock();
                break;
            }

            // Time equal check
            timeLaserOdometry = stampToSec(odometryBuf.front()->header.stamp);
            timeLaser = stampToSec(fullResBuf.front()->header.stamp);
            // TODO

            laserCloudFullRes->clear();
            pcl::PointCloud<PointType>::Ptr thisKeyFrame(new pcl::PointCloud<PointType>());
            pcl::fromROSMsg(*fullResBuf.front(), *thisKeyFrame);
            fullResBuf.pop();

            Pose6D pose_curr = getOdom(odometryBuf.front());
            odometryBuf.pop();

            // find nearest gps 
            double eps = 0.1; // find a gps topioc arrived within eps second 
            while (!gpsBuf.empty()) {
                auto thisGPS = gpsBuf.front();
                auto thisGPSTime = stampToSec(thisGPS->header.stamp);
                if( abs(thisGPSTime - timeLaserOdometry) < eps ) {
                    currGPS = thisGPS;
                    hasGPSforThisKF = true; 
                    break;
                } else {
                    hasGPSforThisKF = false;
                }
                gpsBuf.pop();
            }
            mBuf.unlock(); 

            //
            // Early reject by counting local delta movement (for equi-spereated kf drop)
            // 
            odom_pose_prev = odom_pose_curr;
            odom_pose_curr = pose_curr;
            Pose6D dtf = diffTransformation(odom_pose_prev, odom_pose_curr); // dtf means delta_transform

            double delta_translation = sqrt(dtf.x*dtf.x + dtf.y*dtf.y + dtf.z*dtf.z); // note: absolute value. 
            translationAccumulated += delta_translation;
            rotaionAccumulated += (dtf.roll + dtf.pitch + dtf.yaw); // sum just naive approach.  

            if( translationAccumulated > keyframeMeterGap || rotaionAccumulated > keyframeRadGap ) {
                isNowKeyFrame = true;
                translationAccumulated = 0.0; // reset 
                rotaionAccumulated = 0.0; // reset 
            } else {
                isNowKeyFrame = false;
            }

            if( ! isNowKeyFrame ) 
                continue; 

            if( !gpsOffsetInitialized ) {
                if(hasGPSforThisKF) { // if the very first frame 
                    gpsAltitudeInitOffset = currGPS->altitude;
                    gpsOffsetInitialized = true;
                } 
            }

            //
            // Save data and Add consecutive node 
            //
            pcl::PointCloud<PointType>::Ptr thisKeyFrameDS(new pcl::PointCloud<PointType>());
            downSizeFilterScancontext.setInputCloud(thisKeyFrame);
            downSizeFilterScancontext.filter(*thisKeyFrameDS);

            pcl::PointCloud<PointType>::Ptr thisKeyFrameFine(new pcl::PointCloud<PointType>());
            if (loopRefine) {
                pcl::VoxelGrid<PointType> keyframeFineFilter;  // thread-local, see above
                keyframeFineFilter.setLeafSize(loopRefineVoxel, loopRefineVoxel, loopRefineVoxel);
                keyframeFineFilter.setInputCloud(thisKeyFrame);
                keyframeFineFilter.filter(*thisKeyFrameFine);
            }

            mKF.lock(); 
            keyframeLaserClouds.push_back(thisKeyFrameDS);
            keyframeLaserCloudsFine.push_back(thisKeyFrameFine);
            keyframePoses.push_back(pose_curr);
            keyframePosesUpdated.push_back(pose_curr); // init
            keyframeTimes.push_back(timeLaserOdometry);

            {
                std::lock_guard<std::mutex> scLock(mSC);
                scManager.makeAndSaveScancontextAndKeys(*thisKeyFrameDS);
            }

            laserCloudMapPGORedraw = true;
            mKF.unlock(); 

            const int prev_node_idx = keyframePoses.size() - 2; 
            const int curr_node_idx = keyframePoses.size() - 1; // becuase cpp starts with 0 (actually this index could be any number, but for simple implementation, we follow sequential indexing)
            if( ! gtSAMgraphMade /* prior node */) {
                const int init_node_idx = 0; 
                gtsam::Pose3 poseOrigin = Pose6DtoGTSAMPose3(keyframePoses.at(init_node_idx));
                // auto poseOrigin = gtsam::Pose3(gtsam::Rot3::RzRyRx(0.0, 0.0, 0.0), gtsam::Point3(0.0, 0.0, 0.0));

                mtxPosegraph.lock();
                {
                    // prior factor 
                    gtSAMgraph.add(gtsam::PriorFactor<gtsam::Pose3>(init_node_idx, poseOrigin, priorNoise));
                    initialEstimate.insert(init_node_idx, poseOrigin);
                    // runISAM2opt();          
                }   
                mtxPosegraph.unlock();

                gtSAMgraphMade = true; 

                cout << "posegraph prior node " << init_node_idx << " added" << endl;
            } else /* consecutive node (and odom factor) after the prior added */ { // == keyframePoses.size() > 1 
                gtsam::Pose3 poseFrom = Pose6DtoGTSAMPose3(keyframePoses.at(prev_node_idx));
                gtsam::Pose3 poseTo = Pose6DtoGTSAMPose3(keyframePoses.at(curr_node_idx));

                mtxPosegraph.lock();
                {
                    // odom factor
                    const double step = (poseTo.translation() - poseFrom.translation()).norm();
                    if (!isamFrozen && odomLostStep > 0.0 && step > odomLostStep) {
                        isamFrozen = true;
                        RCLCPP_ERROR(g_node->get_logger(), "LIO lost? keyframe step %d -> %d = %.1f m > %.1f m: "
                                     "pose graph frozen", prev_node_idx, curr_node_idx, step, odomLostStep);
                    }
                    const bool gapEdge = odomGapStep > 0.0 && step > odomGapStep;
                    if (gapEdge) {
                        ++odomGapCount;
                        RCLCPP_WARN(g_node->get_logger(), "odometry gap edge %d -> %d (%.2f m): loose noise",
                                    prev_node_idx, curr_node_idx, step);
                    }
                    gtSAMgraph.add(gtsam::BetweenFactor<gtsam::Pose3>(prev_node_idx, curr_node_idx, poseFrom.between(poseTo),
                                                                      gapEdge ? odomGapNoise : odomNoise));

                    // gps factor 
                    if(hasGPSforThisKF) {
                        double curr_altitude_offseted = currGPS->altitude - gpsAltitudeInitOffset;
                        mtxRecentPose.lock();
                        gtsam::Point3 gpsConstraint(recentOptimizedX, recentOptimizedY, curr_altitude_offseted); // in this example, only adjusting altitude (for x and y, very big noises are set) 
                        mtxRecentPose.unlock();
                        gtSAMgraph.add(gtsam::GPSFactor(curr_node_idx, gpsConstraint, robustGPSNoise));
                        cout << "GPS factor added at node " << curr_node_idx << endl;
                    }
                    initialEstimate.insert(curr_node_idx, poseTo);                
                    // runISAM2opt();
                }
                mtxPosegraph.unlock();

                if(curr_node_idx % 100 == 0)
                    cout << "posegraph odom node " << curr_node_idx << " added." << endl;
            }
            // Attitude prior (off unless attitude_sigma_deg > 0)
            addAttitudeForKeyframe(curr_node_idx, Pose6DtoGTSAMPose3(keyframePoses.at(curr_node_idx)), timeLaserOdometry);
            // if want to print the current graph, use gtSAMgraph.print("\nFactor Graph:\n");

            // save utility 
            std::string curr_node_idx_str = padZeros(curr_node_idx);
            pcl::io::savePCDFileBinary(pgScansDirectory + curr_node_idx_str + ".pcd", *thisKeyFrame); // scan 
            pgTimeSaveStream << timeLaser << std::endl; // path 
        }

        // ps. 
        // scan context detector is running in another thread (in constant Hz, e.g., 1 Hz)
        // pub path and point cloud in another thread

        // wait (must required for running the while loop)
        std::chrono::milliseconds dura(2);
        std::this_thread::sleep_for(dura);
    }
} // process_pg

void performSCLoopClosure(void)
{
    static std::set<std::pair<int, int>> attemptedLoopPairs;

    if( int(keyframePoses.size()) < scManager.NUM_EXCLUDE_RECENT) // do not try too early 
        return;

    Pose6D current_pose;
    std::vector<Pose6D> pose_snapshot;
    int lastOpt = -1;
    std::vector<Pose6D> raw_snapshot;
    mKF.lock();
    current_pose = keyframePoses.back();
    raw_snapshot = keyframePoses;
    pose_snapshot = loopGateUpdated ? keyframePosesUpdated : keyframePoses;
    lastOpt = std::min<int>(lastOptimizedIdx, int(keyframePosesUpdated.size()) - 1);
    mKF.unlock();
    if (loopGateUpdated && lastOpt >= 0) {
        // Gate candidates on optimized poses, chaining unoptimized keyframes via odometry.
        const gtsam::Pose3 corr = Pose6DtoGTSAMPose3(pose_snapshot[lastOpt]) *
                                  Pose6DtoGTSAMPose3(raw_snapshot[lastOpt]).inverse();
        auto chained = [&](int i) {
            const gtsam::Pose3 p = corr * Pose6DtoGTSAMPose3(raw_snapshot[i]);
            return Pose6D{p.x(), p.y(), p.z(), p.rotation().roll(), p.rotation().pitch(), p.rotation().yaw()};
        };
        for (int i = lastOpt + 1; i < int(pose_snapshot.size()); ++i)
            pose_snapshot[i] = chained(i);
        current_pose = pose_snapshot.back();
    } else if (loopGateUpdated) {
        pose_snapshot = raw_snapshot;
    }

    // Scan Context can confuse repeated urban structures.  Retain its top-K
    // search, but only compare places which odometry says are spatially
    // plausible loop candidates.
    auto candidate_valid = [&](int candidate_idx) {
        if (candidate_idx < 0 || candidate_idx >= int(pose_snapshot.size()))
            return false;
        const Pose6D& candidate = pose_snapshot[candidate_idx];
        const double dx = current_pose.x - candidate.x;
        const double dy = current_pose.y - candidate.y;
        const double dz = current_pose.z - candidate.z;
        return std::sqrt(dx * dx + dy * dy + dz * dz) <= loopMaxOdomDistance;
    };
    std::pair<int, float> detectResult;
    {
        std::lock_guard<std::mutex> scLock(mSC);
        detectResult = scManager.detectLoopClosureID(candidate_valid, loopGateFirst); // first: nn index, second: yaw diff
    }
    int SCclosestHistoryFrameID = detectResult.first;
    if( SCclosestHistoryFrameID != -1 ) { 
        const int prev_node_idx = SCclosestHistoryFrameID;
        const int curr_node_idx = keyframePoses.size() - 1; // because cpp starts 0 and ends n-1
        const std::pair<int, int> loop_pair(prev_node_idx, curr_node_idx);
        if (!attemptedLoopPairs.insert(loop_pair).second) {
            return;
        }
        cout << "Loop detected! - between " << prev_node_idx << " and " << curr_node_idx << "" << endl;

        mBuf.lock();
        scLoopICPBuf.push(loop_pair);
        {
            // Convert Scan Context sector shift to relative yaw in the loop keyframe frame.
            float y = -detectResult.second;
            while (y > M_PI) y -= 2.0f * M_PI;
            while (y < -M_PI) y += 2.0f * M_PI;
            loopYawGuess[loop_pair] = y;
        }
        // addding actual 6D constraints in the other thread, icp_calculation.
        mBuf.unlock();
    }
} // performSCLoopClosure

void process_lcd(void)
{
    float loopClosureFrequency = 1.0; // can change 
    rclcpp::Rate rate(loopClosureFrequency);
    while (rclcpp::ok())
    {
        rate.sleep();
        performSCLoopClosure();
        // performRSLoopClosure(); // TODO
    }
} // process_lcd

void process_icp(void)
{
    while(rclcpp::ok())
    {
		while ( !scLoopICPBuf.empty() )
        {
            if( scLoopICPBuf.size() > 30 ) {
                RCLCPP_WARN(g_node->get_logger(), "Too many loop closure candidates are waiting for ICP");
            }

            mBuf.lock(); 
            std::pair<int, int> loop_idx_pair = scLoopICPBuf.front();
            scLoopICPBuf.pop();
            float yawGuess = 0.0f;
            auto yg = loopYawGuess.find(loop_idx_pair);
            if (yg != loopYawGuess.end()) { yawGuess = yg->second; loopYawGuess.erase(yg); }
            mBuf.unlock(); 

            const int prev_node_idx = loop_idx_pair.first;
            const int curr_node_idx = loop_idx_pair.second;
            auto relative_pose_optional = doICPVirtualRelative(prev_node_idx, curr_node_idx, yawGuess);
            if(relative_pose_optional) {
                gtsam::Pose3 relative_pose = relative_pose_optional.value();
                mtxPosegraph.lock();
                gtSAMgraph.add(gtsam::BetweenFactor<gtsam::Pose3>(prev_node_idx, curr_node_idx, relative_pose, robustLoopNoise));
                // runISAM2opt();
                mtxPosegraph.unlock();
            } 
        }

        // wait (must required for running the while loop)
        std::chrono::milliseconds dura(2);
        std::this_thread::sleep_for(dura);
    }
} // process_icp

void process_viz_path(void)
{
    float hz = 10.0; 
    rclcpp::Rate rate(hz);
    while (rclcpp::ok()) {
        rate.sleep();
        if(recentIdxUpdated > 1) {
            pubPath();
        }
    }
}

void process_isam(void)
{
    float hz = 1; 
    rclcpp::Rate rate(hz);
    while (rclcpp::ok()) {
        rate.sleep();
        if( gtSAMgraphMade ) {
            mtxPosegraph.lock();
            runISAM2opt();
            cout << "running isam2 optimization ..." << endl;
            mtxPosegraph.unlock();

            // Write pose files only when the graph estimate changes.
            static size_t lastSavedNodes = 0, lastSavedFactors = 0;
            const size_t nodes = isamCurrentEstimate.size(), factors = isam->getFactorsUnsafe().size();
            if (nodes != lastSavedNodes || factors != lastSavedFactors) {
                saveOptimizedVerticesKITTIformat(isamCurrentEstimate, pgKITTIformat); // pose
                saveOdometryVerticesKITTIformat(odomKITTIformat); // pose
                lastSavedNodes = nodes;
                lastSavedFactors = factors;
            }
        }
    }
}

void pubMap(bool publish_ros = true)
{
    int SKIP_FRAMES = 2; // sparse map visulalization to save computations 
    int counter = 0;

    laserCloudMapPGO->clear();

    // Snapshot cloud pointers and poses under lock before transforming.
    std::vector<pcl::PointCloud<PointType>::Ptr> cloudsSnapshot;
    std::vector<Pose6D> posesSnapshot;
    mKF.lock();
    const int nMap = std::min<int>(recentIdxUpdated, keyframePosesUpdated.size());
    cloudsSnapshot.assign(keyframeLaserClouds.begin(), keyframeLaserClouds.begin() + nMap);
    posesSnapshot.assign(keyframePosesUpdated.begin(), keyframePosesUpdated.begin() + nMap);
    mKF.unlock();
    for (int node_idx=0; node_idx < nMap; node_idx++) {
        if(counter % SKIP_FRAMES == 0) {
            *laserCloudMapPGO += *local2global(cloudsSnapshot[node_idx], posesSnapshot[node_idx]);
        }
        counter++;
    }

    downSizeFilterMapPGO.setInputCloud(laserCloudMapPGO);
    downSizeFilterMapPGO.filter(*laserCloudMapPGO);

    // During shutdown the ROS context is already stopped. Still assemble the
    // final map for disk export, but do not publish through invalid handles.
    if (publish_ros && rclcpp::ok()) {
        sensor_msgs::msg::PointCloud2 laserCloudMapPGOMsg;
        pcl::toROSMsg(*laserCloudMapPGO, laserCloudMapPGOMsg);
        laserCloudMapPGOMsg.header.frame_id = "camera_init";
        pubMapAftPGO->publish(laserCloudMapPGOMsg);
    }
}

void process_viz_map(void)
{
    // Wake once per second so Ctrl-C is handled promptly; publish every 10 s.
    rclcpp::Rate rate(1.0);
    int ticks = 0;
    while (rclcpp::ok()) {
        rate.sleep();
        if(++ticks >= 10 && recentIdxUpdated > 1) {
            pubMap();
            ticks = 0;
        }
    }
} // pointcloud_viz


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    g_node = std::make_shared<rclcpp::Node>("scan_context_pgo");
    tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(g_node);

    save_directory = g_node->declare_parameter<std::string>("save_directory", "/tmp/fastlio2_pgo/");
    if (!save_directory.empty() && save_directory.back() != '/') save_directory += '/';
    std::filesystem::create_directories(save_directory);
    pgKITTIformat = save_directory + "optimized_poses.txt";
    odomKITTIformat = save_directory + "odom_poses.txt";
    pgTimeSaveStream = std::fstream(save_directory + "times.txt", std::fstream::out); 
    pgTimeSaveStream.precision(std::numeric_limits<double>::max_digits10);
    pgScansDirectory = save_directory + "Scans/";
    std::filesystem::remove_all(pgScansDirectory);
    std::filesystem::create_directories(pgScansDirectory);

    keyframeMeterGap = g_node->declare_parameter<double>("keyframe_meter_gap", 1.0);
    keyframeDegGap = g_node->declare_parameter<double>("keyframe_deg_gap", 10.0);
    keyframeRadGap = deg2rad(keyframeDegGap);

    scDistThres = g_node->declare_parameter<double>("sc_dist_thres", 0.45);
    scMaximumRadius = g_node->declare_parameter<double>("sc_max_radius", 80.0);
    loopFitnessScoreThreshold = g_node->declare_parameter<double>("loop_fitness_thres", 0.25);
    loopMaxOdomDistance = g_node->declare_parameter<double>("loop_max_odom_distance", 20.0);
    icpMaxCorrespondenceDistance = g_node->declare_parameter<double>("icp_max_correspondence_distance", 5.0);
    loopNoiseScore = g_node->declare_parameter<double>("loop_noise_score", 0.1);
    odomRotationVariance = g_node->declare_parameter<double>("odom_rotation_variance", 1e-6);
    odomTranslationVariance = g_node->declare_parameter<double>("odom_translation_variance", 1e-4);
    odomZVariance = g_node->declare_parameter<double>("odom_z_variance", -1.0);
    odomRollPitchVariance = g_node->declare_parameter<double>("odom_roll_pitch_variance", -1.0);
    loopZVariance = g_node->declare_parameter<double>("loop_z_variance", -1.0);
    loopRollPitchVariance = g_node->declare_parameter<double>("loop_roll_pitch_variance", -1.0);
    loopRefine = g_node->declare_parameter<bool>("loop_refine", false);
    loopRefineVoxel = g_node->declare_parameter<double>("loop_refine_voxel", 0.2);
    loopRefineCorr1 = g_node->declare_parameter<double>("loop_refine_corr_1", 1.0);
    loopRefineCorr2 = g_node->declare_parameter<double>("loop_refine_corr_2", 0.3);
    loopRefineNormalK = g_node->declare_parameter<int>("loop_refine_normal_k", 20);
    loopYawInit = g_node->declare_parameter<bool>("loop_yaw_init", false);
    loopGateUpdated = g_node->declare_parameter<bool>("loop_gate_updated", false);
    loopGateFirst = g_node->declare_parameter<bool>("loop_gate_first", false);
    loopCauchyC = g_node->declare_parameter<double>("loop_cauchy_c", 1.0);
    loopKernel = g_node->declare_parameter<std::string>("loop_kernel", "cauchy");
    RCLCPP_INFO(g_node->get_logger(), "loop robust kernel: %s, width %.2f (loop_cauchy_c)", loopKernel.c_str(), loopCauchyC);
    odomGapStep = g_node->declare_parameter<double>("odom_gap_step", 0.0);
    odomLostStep = g_node->declare_parameter<double>("odom_lost_step", 0.0);
    odomGapRotVariance = g_node->declare_parameter<double>("odom_gap_rot_variance", 0.1);
    odomGapTransVariance = g_node->declare_parameter<double>("odom_gap_trans_variance", 100.0);
    RCLCPP_INFO(g_node->get_logger(), "odometry gap edges: step > %.2f m (0 = off) -> variances rot %.3g, trans %.3g",
                odomGapStep, odomGapRotVariance, odomGapTransVariance);
    attitudeSigmaDeg = g_node->declare_parameter<double>("attitude_sigma_deg", 0.0);
    attitudeEvery = std::max(1, static_cast<int>(g_node->declare_parameter<int>("attitude_every", 1)));
    attitudeInitKeyframes = std::max(1, static_cast<int>(g_node->declare_parameter<int>("attitude_init_keyframes", 20)));
    {
        const auto b = g_node->declare_parameter<std::vector<double>>("attitude_B_zyx_deg", {0.0, 0.0, 0.0});
        if (b.size() != 3) throw std::runtime_error("attitude_B_zyx_deg needs 3 values (Z, Y, X in deg)");
        const double d = M_PI / 180.0;
        attitudeB = (Eigen::AngleAxisd(b[0] * d, Eigen::Vector3d::UnitZ()) *
                     Eigen::AngleAxisd(b[1] * d, Eigen::Vector3d::UnitY()) *
                     Eigen::AngleAxisd(b[2] * d, Eigen::Vector3d::UnitX())).toRotationMatrix();
        RCLCPP_INFO(g_node->get_logger(), "attitude prior: sigma %.2f deg (0 = off), every %d kf, B zyx %.2f %.2f %.2f deg",
                    attitudeSigmaDeg, attitudeEvery, b[0], b[1], b[2]);
    }
    RCLCPP_INFO(g_node->get_logger(), "loop yaw init %d, gate on updated poses %d, gate before top-K %d, Cauchy c %.2f",
                loopYawInit, loopGateUpdated, loopGateFirst, loopCauchyC);
    RCLCPP_INFO(g_node->get_logger(), "loop refinement: %s (voxel %.2f, corr %.2f -> %.2f m, normal k %d)",
                loopRefine ? "on" : "off", loopRefineVoxel, loopRefineCorr1, loopRefineCorr2, loopRefineNormalK);
    loopLogStream.open(save_directory + "loops.txt");

    if (odomRotationVariance <= 0.0 || odomTranslationVariance <= 0.0 || loopNoiseScore <= 0.0) {
        throw std::runtime_error("PGO noise variances must be strictly positive");
    }
    RCLCPP_INFO(g_node->get_logger(),
                "PGO variances: odom rot=%.6g rad^2, odom trans=%.6g m^2, loop=%.6g; "
                "odom z=%.6g, odom roll/pitch=%.6g, loop z=%.6g, loop roll/pitch=%.6g (<=0: same as base)",
                odomRotationVariance, odomTranslationVariance, loopNoiseScore,
                odomZVariance, odomRollPitchVariance, loopZVariance, loopRollPitchVariance);

    ISAM2Params parameters;
    parameters.relinearizeThreshold = 0.01;
    parameters.relinearizeSkip = 1;
    isam = new ISAM2(parameters);
    initNoises();

    scManager.setSCdistThres(scDistThres);
    scManager.setMaximumRadius(scMaximumRadius);

    float filter_size = 0.4; 
    downSizeFilterScancontext.setLeafSize(filter_size, filter_size, filter_size);
    downSizeFilterICP.setLeafSize(filter_size, filter_size, filter_size);

    double mapVizFilterSize;
    mapVizFilterSize = g_node->declare_parameter<double>("mapviz_filter_size", 0.4);
    downSizeFilterMapPGO.setLeafSize(mapVizFilterSize, mapVizFilterSize, mapVizFilterSize);

    auto qos = rclcpp::SensorDataQoS().keep_last(100);
    const auto cloudTopic = g_node->declare_parameter<std::string>(
        "cloud_topic", "/cloud_registered_lidar");
    auto subLaserCloudFullRes = g_node->create_subscription<sensor_msgs::msg::PointCloud2>(
        cloudTopic, qos, laserCloudFullResHandler);
    auto subLaserOdometry = g_node->create_subscription<nav_msgs::msg::Odometry>(
        "/Odometry", qos, laserOdometryHandler);
    auto subGPS = g_node->create_subscription<sensor_msgs::msg::NavSatFix>(
        "/gps/fix", qos, gpsHandler);
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subImu;
    if (attitudeSigmaDeg > 0.0) {
        const auto imuTopic = g_node->declare_parameter<std::string>("attitude_topic", "/imu/data");
        subImu = g_node->create_subscription<sensor_msgs::msg::Imu>(
            imuTopic, rclcpp::SensorDataQoS().keep_last(2000), imuOrientationHandler);
    }

    pubOdomAftPGO = g_node->create_publisher<nav_msgs::msg::Odometry>("/aft_pgo_odom", 10);
    pubOdomRepubVerifier = g_node->create_publisher<nav_msgs::msg::Odometry>("/repub_odom", 10);
    pubPathAftPGO = g_node->create_publisher<nav_msgs::msg::Path>("/aft_pgo_path", 10);
    pubMapAftPGO = g_node->create_publisher<sensor_msgs::msg::PointCloud2>("/aft_pgo_map", 10);
    pubLoopScanLocal = g_node->create_publisher<sensor_msgs::msg::PointCloud2>("/loop_scan_local", 10);
    pubLoopSubmapLocal = g_node->create_publisher<sensor_msgs::msg::PointCloud2>("/loop_submap_local", 10);

	std::thread posegraph_slam {process_pg}; // pose graph construction
	std::thread lc_detection {process_lcd}; // loop closure detection 
	std::thread icp_calculation {process_icp}; // loop constraint calculation via icp 
	std::thread isam_update {process_isam}; // if you want to call less isam2 run (for saving redundant computations and no real-time visulization is required), uncommment this and comment all the above runisam2opt when node is added. 

	std::thread viz_map {process_viz_map}; // visualization - map (low frequency because it is heavy)
	std::thread viz_path {process_viz_path}; // visualization - path (high frequency)

    rclcpp::spin(g_node);

    // All worker threads must be joined before leaving main.  Otherwise the
    // destructors of joinable std::threads call std::terminate on Ctrl-C.
    posegraph_slam.join();
    lc_detection.join();
    icp_calculation.join();
    isam_update.join();
    viz_map.join();
    viz_path.join();

    // Final optimisation and pose save, so the keyframes added after the last 1 Hz
    // iSAM2 tick are not missing from optimized_poses.txt.
    if (gtSAMgraphMade) {
        mtxPosegraph.lock();
        runISAM2opt();
        mtxPosegraph.unlock();
        saveOptimizedVerticesKITTIformat(isamCurrentEstimate, pgKITTIformat);
        saveOdometryVerticesKITTIformat(odomKITTIformat);
    }

    // Persist the map built from the optimized keyframe poses.  Keeping this
    // separate from FAST-LIO's raw map makes A/B comparison straightforward.
    if (recentIdxUpdated > 1) {
        pubMap(false);
        const std::string optimizedMapFile = save_directory + "optimized_map.pcd";
        if (pcl::io::savePCDFileBinary(optimizedMapFile, *laserCloudMapPGO) == 0) {
            RCLCPP_INFO(g_node->get_logger(), "Saved optimized PGO map: %s (%zu points)",
                        optimizedMapFile.c_str(), laserCloudMapPGO->size());
        } else {
            RCLCPP_ERROR(g_node->get_logger(), "Could not save optimized PGO map: %s",
                         optimizedMapFile.c_str());
        }
    }

    // Close output files and exit after worker threads have joined.
    pgTimeSaveStream.close();
    loopLogStream.close();
    RCLCPP_INFO(g_node->get_logger(), "odometry gap edges: %d", odomGapCount);
    if (attitudeSigmaDeg > 0.0)
        RCLCPP_INFO(g_node->get_logger(), "attitude factors added: %d of %zu keyframes",
                    attitudeFactorCount, keyframePoses.size());
    RCLCPP_INFO(g_node->get_logger(), "SC-PGO finished cleanly");
    rclcpp::shutdown();
    std::cout << std::flush;
    std::cerr << std::flush;
    std::_Exit(0);
}
