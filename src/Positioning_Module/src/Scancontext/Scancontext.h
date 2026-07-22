#pragma once

#include <ctime>
#include <cassert>
#include <cmath>
#include <utility>
#include <vector>
#include <algorithm> 
#include <cstdlib>
#include <memory>
#include <iostream>
#include <limits>

#include <Eigen/Dense>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>

#include "nanoflann.hpp"
#include "KDTreeVectorOfVectorsAdaptor.h"

#include "tictoc.h"

using namespace Eigen;
using namespace nanoflann;

using std::cout;
using std::endl;
using std::make_pair;

using std::atan2;
using std::cos;
using std::sin;

using SCPointType = pcl::PointXYZI; // using xyz only. but a user can exchange the original bin encoding function (i.e., max hegiht) to max intensity (for detail, refer 20 ICRA Intensity Scan Context)
using KeyMat = std::vector<std::vector<float> >;
using InvKeyTree = KDTreeVectorOfVectorsAdaptor< KeyMat, float >;

struct SCManagerConfig
{
    double lidar_height = 2.0;
    int num_rings = 20;
    int num_sectors = 60;
    double max_radius = 80.0;
    int exclude_recent_num = 50;
    int num_candidates_from_tree = 10;
    int top_k_candidates = 1;
    int min_match_valid_sectors = 0;
    double search_ratio = 0.1;
    double distance_threshold = 0.13;
    int tree_making_period = 50;
    bool verbose = false;
};

struct SCDistanceResult
{
    double distance = std::numeric_limits<double>::infinity();
    int sector_shift = 0;
    int valid_sectors = 0;
};

struct SCDetectionResult
{
    int loop_id = -1;
    float yaw_diff_rad = 0.0f;
    double distance = std::numeric_limits<double>::infinity();
    int sector_shift = 0;
    int valid_sectors = 0;
};


// namespace SC2
// {

void coreImportTest ( void );


// sc param-independent helper functions 
float xy2theta( const float & _x, const float & _y );
MatrixXd circshift( MatrixXd &_mat, int _num_shift );
std::vector<float> eig2stdvec( MatrixXd _eigmat );


class SCManager
{
public: 
    SCManager( ) = default; // reserving data space (of std::vector) could be considered. but the descriptor is lightweight so don't care.
    explicit SCManager( const SCManagerConfig &_config );

    void configure( const SCManagerConfig &_config );
    const SCManagerConfig & config( void ) const { return config_; }

    Eigen::MatrixXd makeScancontext( pcl::PointCloud<SCPointType> & _scan_down );
    Eigen::MatrixXd makeRingkeyFromScancontext( Eigen::MatrixXd &_desc );
    Eigen::MatrixXd makeSectorkeyFromScancontext( Eigen::MatrixXd &_desc );

    int fastAlignUsingVkey ( MatrixXd & _vkey1, MatrixXd & _vkey2 ); 
    double distDirectSC ( MatrixXd &_sc1, MatrixXd &_sc2 ); // "d" (eq 5) in the original paper (IROS 18)
    double distDirectSC ( MatrixXd &_sc1, MatrixXd &_sc2, int &_valid_sectors );
    std::pair<double, int> distanceBtnScanContext ( MatrixXd &_sc1, MatrixXd &_sc2 ); // "D" (eq 6) in the original paper (IROS 18)
    SCDistanceResult distanceBtnScanContextDetailed ( MatrixXd &_sc1, MatrixXd &_sc2 );

    // User-side API
    void makeAndSaveScancontextAndKeys( pcl::PointCloud<SCPointType> & _scan_down );
    void saveScancontextAndKeys( Eigen::MatrixXd _sc );
    // 返回 KNN 重排后的原始候选（包含未通过距离/有效扇区门者），供上层持久化调试。
    std::vector<SCDetectionResult> rankLoopClosureCandidates( std::size_t max_results = 0 );
    // 返回按 SC 距离升序排列的多个候选；max_results=0 时使用配置中的 top_k_candidates。
    std::vector<SCDetectionResult> detectLoopClosures( std::size_t max_results = 0 );
    SCDetectionResult detectLoopClosure( void );
    std::pair<int, float> detectLoopClosureID( void ); // int: nearest node index, float: relative yaw  

public:
    // hyper parameters ()
    double LIDAR_HEIGHT = 2.0; // lidar height : add this for simply directly using lidar scan in the lidar local coord (not robot base coord) / if you use robot-coord-transformed lidar scans, just set this as 0.

    int    PC_NUM_RING = 20; // 20 in the original paper (IROS 18)
    int    PC_NUM_SECTOR = 60; // 60 in the original paper (IROS 18)
    double PC_MAX_RADIUS = 80.0; // 80 meter max in the original paper (IROS 18)
    double PC_UNIT_SECTORANGLE = 360.0 / double(PC_NUM_SECTOR);
    double PC_UNIT_RINGGAP = PC_MAX_RADIUS / double(PC_NUM_RING);

    // tree
    int    NUM_EXCLUDE_RECENT = 50; // simply just keyframe gap, but node position distance-based exclusion is ok. 
    int    NUM_CANDIDATES_FROM_TREE = 10; // 10 is enough. (refer the IROS 18 paper)
    int    TOP_K_CANDIDATES = 1;
    int    MIN_MATCH_VALID_SECTORS = 0;

    // loop thres
    double SEARCH_RATIO = 0.1; // for fast comparison, no Brute-force, but search 10 % is okay. // not was in the original conf paper, but improved ver.
    double SC_DIST_THRES = 0.13; // empirically 0.1-0.2 is fine (rare false-alarms) for 20x60 polar context (but for 0.15 <, DCS or ICP fit score check (e.g., in LeGO-LOAM) should be required for robustness)
    // const double SC_DIST_THRES = 0.5; // 0.4-0.6 is good choice for using with robust kernel (e.g., Cauchy, DCS) + icp fitness threshold / if not, recommend 0.1-0.15

    // config 
    int    TREE_MAKING_PERIOD_ = 50; // i.e., remaking tree frequency, to avoid non-mandatory every remaking, to save time cost / if you want to find a very recent revisits use small value of it (it is enough fast ~ 5-50ms wrt N.).
    int          tree_making_period_conter = 0;
    bool         verbose = false;

    // data 
    std::vector<double> polarcontexts_timestamp_; // optional.
    std::vector<Eigen::MatrixXd> polarcontexts_;
    std::vector<Eigen::MatrixXd> polarcontext_invkeys_;
    std::vector<Eigen::MatrixXd> polarcontext_vkeys_;

    KeyMat polarcontext_invkeys_mat_;
    KeyMat polarcontext_invkeys_to_search_;
    std::unique_ptr<InvKeyTree> polarcontext_tree_;

private:
    SCManagerConfig config_;

}; // SCManager

// } // namespace SC2
