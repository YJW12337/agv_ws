#include "Scancontext.h"

// namespace SC2
// {

void coreImportTest (void)
{
    cout << "scancontext lib is successfully imported." << endl;
} // coreImportTest

SCManager::SCManager( const SCManagerConfig &_config )
{
    configure(_config);
}

void SCManager::configure( const SCManagerConfig &_config )
{
    config_ = _config;
    LIDAR_HEIGHT = config_.lidar_height;
    PC_NUM_RING = config_.num_rings;
    PC_NUM_SECTOR = config_.num_sectors;
    PC_MAX_RADIUS = config_.max_radius;
    PC_UNIT_SECTORANGLE = 360.0 / double(PC_NUM_SECTOR);
    PC_UNIT_RINGGAP = PC_MAX_RADIUS / double(PC_NUM_RING);
    NUM_EXCLUDE_RECENT = config_.exclude_recent_num;
    NUM_CANDIDATES_FROM_TREE = config_.num_candidates_from_tree;
    TOP_K_CANDIDATES = config_.top_k_candidates;
    MIN_MATCH_VALID_SECTORS = config_.min_match_valid_sectors;
    SEARCH_RATIO = config_.search_ratio;
    SC_DIST_THRES = config_.distance_threshold;
    TREE_MAKING_PERIOD_ = config_.tree_making_period;
    verbose = config_.verbose;
}


float rad2deg(float radians)
{
    return radians * 180.0 / M_PI;
}

float deg2rad(float degrees)
{
    return degrees * M_PI / 180.0;
}


float xy2theta( const float & _x, const float & _y )
{
    // 使用 atan2 覆盖四象限和 x=0 的情况，输出范围保持为 [0, 360) 度。
    float theta = rad2deg(std::atan2(_y, _x));
    if (theta < 0.0f)
        theta += 360.0f;
    return theta;
} // xy2theta


MatrixXd circshift( MatrixXd &_mat, int _num_shift )
{
    // shift columns to right direction 
    assert(_num_shift >= 0);

    if( _num_shift == 0 )
    {
        MatrixXd shifted_mat( _mat );
        return shifted_mat; // Early return 
    }

    MatrixXd shifted_mat = MatrixXd::Zero( _mat.rows(), _mat.cols() );
    for ( int col_idx = 0; col_idx < _mat.cols(); col_idx++ )
    {
        int new_location = (col_idx + _num_shift) % _mat.cols();
        shifted_mat.col(new_location) = _mat.col(col_idx);
    }

    return shifted_mat;

} // circshift


std::vector<float> eig2stdvec( MatrixXd _eigmat )
{
    std::vector<float> vec( _eigmat.data(), _eigmat.data() + _eigmat.size() );
    return vec;
} // eig2stdvec


double SCManager::distDirectSC ( MatrixXd &_sc1, MatrixXd &_sc2 )
{
    int valid_sectors = 0;
    return distDirectSC(_sc1, _sc2, valid_sectors);
} // distDirectSC


double SCManager::distDirectSC ( MatrixXd &_sc1, MatrixXd &_sc2, int &_valid_sectors )
{
    int num_eff_cols = 0; // 两个描述子均非空的扇区才算有效匹配支持。
    double sum_sector_similarity = 0;
    for ( int col_idx = 0; col_idx < _sc1.cols(); col_idx++ )
    {
        VectorXd col_sc1 = _sc1.col(col_idx);
        VectorXd col_sc2 = _sc2.col(col_idx);
        
        if( col_sc1.norm() == 0 || col_sc2.norm() == 0 )
            continue; // don't count this sector pair. 

        double sector_similarity = col_sc1.dot(col_sc2) / (col_sc1.norm() * col_sc2.norm());

        sum_sector_similarity = sum_sector_similarity + sector_similarity;
        num_eff_cols = num_eff_cols + 1;
    }
    
    _valid_sectors = num_eff_cols;
    if (num_eff_cols == 0)
        return 1.0;

    double sc_sim = sum_sector_similarity / num_eff_cols;
    return 1.0 - sc_sim;

} // distDirectSC


int SCManager::fastAlignUsingVkey( MatrixXd & _vkey1, MatrixXd & _vkey2)
{
    int argmin_vkey_shift = 0;
    double min_veky_diff_norm = 10000000;
    for ( int shift_idx = 0; shift_idx < _vkey1.cols(); shift_idx++ )
    {
        MatrixXd vkey2_shifted = circshift(_vkey2, shift_idx);

        MatrixXd vkey_diff = _vkey1 - vkey2_shifted;

        double cur_diff_norm = vkey_diff.norm();
        if( cur_diff_norm < min_veky_diff_norm )
        {
            argmin_vkey_shift = shift_idx;
            min_veky_diff_norm = cur_diff_norm;
        }
    }

    return argmin_vkey_shift;

} // fastAlignUsingVkey


std::pair<double, int> SCManager::distanceBtnScanContext( MatrixXd &_sc1, MatrixXd &_sc2 )
{
    const auto result = distanceBtnScanContextDetailed(_sc1, _sc2);
    return make_pair(result.distance, result.sector_shift);
} // distanceBtnScanContext


SCDistanceResult SCManager::distanceBtnScanContextDetailed( MatrixXd &_sc1, MatrixXd &_sc2 )
{
    SCDistanceResult result;

    // 1. fast align using variant key (not in original IROS18)
    MatrixXd vkey_sc1 = makeSectorkeyFromScancontext( _sc1 );
    MatrixXd vkey_sc2 = makeSectorkeyFromScancontext( _sc2 );
    int argmin_vkey_shift = fastAlignUsingVkey( vkey_sc1, vkey_sc2 );

    const int SEARCH_RADIUS = round( 0.5 * SEARCH_RATIO * _sc1.cols() ); // a half of search range 
    std::vector<int> shift_idx_search_space { argmin_vkey_shift };
    for ( int ii = 1; ii < SEARCH_RADIUS + 1; ii++ )
    {
        shift_idx_search_space.push_back( (argmin_vkey_shift + ii + _sc1.cols()) % _sc1.cols() );
        shift_idx_search_space.push_back( (argmin_vkey_shift - ii + _sc1.cols()) % _sc1.cols() );
    }
    std::sort(shift_idx_search_space.begin(), shift_idx_search_space.end());

    // 2. fast columnwise diff 
    int max_valid_sectors = 0;
    for ( int num_shift: shift_idx_search_space )
    {
        MatrixXd sc2_shifted = circshift(_sc2, num_shift);
        int valid_sectors = 0;
        double cur_sc_dist = distDirectSC( _sc1, sc2_shifted, valid_sectors );
        max_valid_sectors = std::max(max_valid_sectors, valid_sectors);

        // 有效扇区不足时不允许该旋转对齐参与最优距离竞争。
        if (valid_sectors < MIN_MATCH_VALID_SECTORS)
            continue;

        if( cur_sc_dist < result.distance )
        {
            result.sector_shift = num_shift;
            result.distance = cur_sc_dist;
            result.valid_sectors = valid_sectors;
        }
    }

    // 没有任何旋转满足有效扇区门时，保留最大支持数用于上层调试。
    if (!std::isfinite(result.distance))
        result.valid_sectors = max_valid_sectors;

    return result;

} // distanceBtnScanContextDetailed


MatrixXd SCManager::makeScancontext( pcl::PointCloud<SCPointType> & _scan_down )
{
    TicToc t_making_desc;

    int num_pts_scan_down = _scan_down.points.size();

    // main
    const int NO_POINT = -1000;
    MatrixXd desc = NO_POINT * MatrixXd::Ones(PC_NUM_RING, PC_NUM_SECTOR);

    SCPointType pt;
    float azim_angle, azim_range; // wihtin 2d plane
    int ring_idx, sctor_idx;
    for (int pt_idx = 0; pt_idx < num_pts_scan_down; pt_idx++)
    {
        pt.x = _scan_down.points[pt_idx].x; 
        pt.y = _scan_down.points[pt_idx].y;
        pt.z = _scan_down.points[pt_idx].z + LIDAR_HEIGHT; // naive adding is ok (all points should be > 0).

        // xyz to ring, sector
        azim_range = sqrt(pt.x * pt.x + pt.y * pt.y);
        azim_angle = xy2theta(pt.x, pt.y);

        // if range is out of roi, pass
        if( azim_range > PC_MAX_RADIUS )
            continue;

        ring_idx = std::max( std::min( PC_NUM_RING, int(ceil( (azim_range / PC_MAX_RADIUS) * PC_NUM_RING )) ), 1 );
        sctor_idx = std::max( std::min( PC_NUM_SECTOR, int(ceil( (azim_angle / 360.0) * PC_NUM_SECTOR )) ), 1 );

        // taking maximum z 
        if ( desc(ring_idx-1, sctor_idx-1) < pt.z ) // -1 means cpp starts from 0
            desc(ring_idx-1, sctor_idx-1) = pt.z; // update for taking maximum value at that bin
    }

    // reset no points to zero (for cosine dist later)
    for ( int row_idx = 0; row_idx < desc.rows(); row_idx++ )
        for ( int col_idx = 0; col_idx < desc.cols(); col_idx++ )
            if( desc(row_idx, col_idx) == NO_POINT )
                desc(row_idx, col_idx) = 0;

    t_making_desc.toc("PolarContext making");

    return desc;
} // SCManager::makeScancontext


MatrixXd SCManager::makeRingkeyFromScancontext( Eigen::MatrixXd &_desc )
{
    /* 
     * summary: rowwise mean vector
    */
    Eigen::MatrixXd invariant_key(_desc.rows(), 1);
    for ( int row_idx = 0; row_idx < _desc.rows(); row_idx++ )
    {
        Eigen::MatrixXd curr_row = _desc.row(row_idx);
        invariant_key(row_idx, 0) = curr_row.mean();
    }

    return invariant_key;
} // SCManager::makeRingkeyFromScancontext


MatrixXd SCManager::makeSectorkeyFromScancontext( Eigen::MatrixXd &_desc )
{
    /* 
     * summary: columnwise mean vector
    */
    Eigen::MatrixXd variant_key(1, _desc.cols());
    for ( int col_idx = 0; col_idx < _desc.cols(); col_idx++ )
    {
        Eigen::MatrixXd curr_col = _desc.col(col_idx);
        variant_key(0, col_idx) = curr_col.mean();
    }

    return variant_key;
} // SCManager::makeSectorkeyFromScancontext


void SCManager::makeAndSaveScancontextAndKeys( pcl::PointCloud<SCPointType> & _scan_down )
{
    Eigen::MatrixXd sc = makeScancontext(_scan_down); // v1 
    saveScancontextAndKeys( sc );

} // SCManager::makeAndSaveScancontextAndKeys


void SCManager::saveScancontextAndKeys( Eigen::MatrixXd _sc )
{
    Eigen::MatrixXd sc = _sc;
    Eigen::MatrixXd ringkey = makeRingkeyFromScancontext( sc );
    Eigen::MatrixXd sectorkey = makeSectorkeyFromScancontext( sc );
    std::vector<float> polarcontext_invkey_vec = eig2stdvec( ringkey );

    polarcontexts_.push_back( sc ); 
    polarcontext_invkeys_.push_back( ringkey );
    polarcontext_vkeys_.push_back( sectorkey );
    polarcontext_invkeys_mat_.push_back( polarcontext_invkey_vec );

    // cout <<polarcontext_vkeys_.size() << endl;

} // SCManager::saveScancontextAndKeys


std::vector<SCDetectionResult> SCManager::rankLoopClosureCandidates ( std::size_t max_results )
{
    std::vector<SCDetectionResult> results;

    if ( polarcontext_invkeys_mat_.empty() || polarcontexts_.empty() )
    {
        return results;
    }

    auto curr_key = polarcontext_invkeys_mat_.back(); // current observation (query)
    auto curr_desc = polarcontexts_.back(); // current observation (query)

    /* 
     * step 1: candidates from ringkey tree_
     */
    if( polarcontext_invkeys_mat_.size() < static_cast<std::size_t>(NUM_EXCLUDE_RECENT + 1))
    {
        return results; // Early return
    }

    const std::size_t searchable_size = polarcontext_invkeys_mat_.size() - NUM_EXCLUDE_RECENT;
    const bool tree_has_too_few_candidates =
        polarcontext_invkeys_to_search_.size() <
          std::min<std::size_t>(static_cast<std::size_t>(NUM_CANDIDATES_FROM_TREE), searchable_size);
    // 候选库尚未达到 KNN 数量时每帧重建，避免刚启动后几十帧一直只搜索到第一个历史帧。
    const bool rebuild_tree =
        !polarcontext_tree_ || tree_has_too_few_candidates ||
        tree_making_period_conter % TREE_MAKING_PERIOD_ == 0;
    if(rebuild_tree) // 候选库稳定后仍按周期重建，控制计算开销。
    {
        TicToc t_tree_construction;

        polarcontext_invkeys_to_search_.clear();
        polarcontext_invkeys_to_search_.assign( polarcontext_invkeys_mat_.begin(), polarcontext_invkeys_mat_.end() - NUM_EXCLUDE_RECENT ) ;

        polarcontext_tree_.reset(); 
        polarcontext_tree_ = std::make_unique<InvKeyTree>(PC_NUM_RING /* dim */, polarcontext_invkeys_to_search_, 10 /* max leaf */ );
        // tree_ptr_->index->buildIndex(); // inernally called in the constructor of InvKeyTree (for detail, refer the nanoflann and KDtreeVectorOfVectorsAdaptor)
        t_tree_construction.toc("Tree construction");
    }
    tree_making_period_conter = tree_making_period_conter + 1;
        
    // knn search
    const int num_candidates = std::min(
        NUM_CANDIDATES_FROM_TREE,
        static_cast<int>(polarcontext_invkeys_to_search_.size()));
    if (num_candidates <= 0)
    {
        return results;
    }
    std::vector<size_t> candidate_indexes( num_candidates ); 
    std::vector<float> out_dists_sqr( num_candidates );

    TicToc t_tree_search;
    nanoflann::KNNResultSet<float> knnsearch_result( num_candidates );
    knnsearch_result.init( &candidate_indexes[0], &out_dists_sqr[0] );
    polarcontext_tree_->index->findNeighbors( knnsearch_result, &curr_key[0] /* query */, nanoflann::SearchParams(10) ); 
    t_tree_search.toc("Tree search");

    /*
     * step 2: 对 KNN 返回的候选逐个计算旋转对齐后的 SC 距离。
     * 保留全部结果再统一排序；上层可据此区分有效扇区不足和距离超限。
     */
    TicToc t_calc_dist;   
    for ( int candidate_iter_idx = 0; candidate_iter_idx < num_candidates; candidate_iter_idx++ )
    {
        MatrixXd polarcontext_candidate = polarcontexts_[ candidate_indexes[candidate_iter_idx] ];
        const auto sc_dist_result = distanceBtnScanContextDetailed(curr_desc, polarcontext_candidate);

        SCDetectionResult candidate;
        candidate.loop_id = static_cast<int>(candidate_indexes[candidate_iter_idx]);
        candidate.sector_shift = sc_dist_result.sector_shift;
        candidate.yaw_diff_rad =
            deg2rad(sc_dist_result.sector_shift * PC_UNIT_SECTORANGLE);
        candidate.distance = sc_dist_result.distance;
        candidate.valid_sectors = sc_dist_result.valid_sectors;
        results.push_back(candidate);
    }
    t_calc_dist.toc("Distance calc");

    std::sort(results.begin(), results.end(), [](const auto & lhs, const auto & rhs) {
        if (lhs.distance != rhs.distance)
            return lhs.distance < rhs.distance;
        return lhs.loop_id < rhs.loop_id;
    });

    const std::size_t result_limit = max_results > 0 ? max_results :
        static_cast<std::size_t>(std::max(1, NUM_CANDIDATES_FROM_TREE));
    if (results.size() > result_limit)
        results.resize(result_limit);

    if (verbose)
    {
        if (results.empty())
        {
            cout << "[SC rank] No searchable candidate for "
                 << polarcontexts_.size()-1 << "." << endl;
        }
        else
        {
            for (const auto & candidate : results)
            {
                cout << "[SC rank] distance=" << candidate.distance
                     << " current=" << polarcontexts_.size()-1
                     << " candidate=" << candidate.loop_id
                     << " yaw=" << candidate.sector_shift * PC_UNIT_SECTORANGLE
                     << " deg valid_sectors=" << candidate.valid_sectors << endl;
            }
        }
    }

    return results;

} // SCManager::rankLoopClosureCandidates


std::vector<SCDetectionResult> SCManager::detectLoopClosures ( std::size_t max_results )
{
    const auto ranked = rankLoopClosureCandidates(
        static_cast<std::size_t>(std::max(1, NUM_CANDIDATES_FROM_TREE)));
    std::vector<SCDetectionResult> accepted;
    const std::size_t result_limit = max_results > 0 ? max_results :
        static_cast<std::size_t>(std::max(1, TOP_K_CANDIDATES));
    accepted.reserve(std::min(result_limit, ranked.size()));
    for (const auto & candidate : ranked)
    {
        if (!std::isfinite(candidate.distance) ||
            candidate.valid_sectors < MIN_MATCH_VALID_SECTORS ||
            candidate.distance >= SC_DIST_THRES)
        {
            continue;
        }
        accepted.push_back(candidate);
        if (accepted.size() >= result_limit)
            break;
    }
    return accepted;
} // SCManager::detectLoopClosures


SCDetectionResult SCManager::detectLoopClosure ( void )
{
    const auto results = detectLoopClosures(1);
    return results.empty() ? SCDetectionResult{} : results.front();

} // SCManager::detectLoopClosure


std::pair<int, float> SCManager::detectLoopClosureID ( void )
{
    const auto result = detectLoopClosure();
    return {result.loop_id, result.yaw_diff_rad};

} // SCManager::detectLoopClosureID

// } // namespace SC2
