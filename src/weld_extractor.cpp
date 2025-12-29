// weld_extractor.cpp
#include "weld_extractor.h"
#include <limits>
#include <cmath>

using namespace pcl;

WeldExtractor::CloudPtr WeldExtractor::preprocess(const CloudPtr& input) {
    CloudPtr cloud_filtered(new CloudT);

    CloudPtr cloud_passthrough(new CloudT);
    *cloud_passthrough = *input;

    // 2) VoxelGrid 下采样
    CloudPtr cloud_voxel(new CloudT);
    VoxelGrid<PointT> vg;
    vg.setInputCloud(cloud_passthrough);
    vg.setLeafSize(params_.voxel_leaf_size,
                   params_.voxel_leaf_size,
                   params_.voxel_leaf_size);
    vg.filter(*cloud_voxel);

    // 3) 统计滤波去噪
    StatisticalOutlierRemoval<PointT> sor;
    sor.setInputCloud(cloud_voxel);
    sor.setMeanK(params_.sor_mean_k);
    sor.setStddevMulThresh(params_.sor_stddev_mul);
    sor.filter(*cloud_filtered);

    return cloud_filtered;
}

WeldExtractor::NormalCloudPtr WeldExtractor::estimateNormals(const CloudPtr& cloud) {
    NormalCloudPtr normals(new NormalCloudT);

    pcl::NormalEstimationOMP<PointT, NormalT> ne;
    ne.setInputCloud(cloud);
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>());
    ne.setSearchMethod(tree);
    ne.setKSearch(20); // 邻域大小可调
    ne.compute(*normals);

    return normals;
}

bool WeldExtractor::fitCylinder(const CloudPtr& cloud,
                               const NormalCloudPtr& normals,
                               pcl::PointIndices::Ptr& inliers,
                               pcl::ModelCoefficients::Ptr& coefficients) {
    // 使用点+法向拟合圆柱
    pcl::SACSegmentationFromNormals<PointT, NormalT> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_CYLINDER);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setNormalDistanceWeight(0.1);
    seg.setMaxIterations(1000);
    seg.setDistanceThreshold(params_.cylinder_dist_thresh);
    seg.setRadiusLimits(params_.cylinder_radius_min,
                        params_.cylinder_radius_max);

    seg.setInputCloud(cloud);
    seg.setInputNormals(normals);

    inliers.reset(new pcl::PointIndices);
    coefficients.reset(new pcl::ModelCoefficients);

    seg.segment(*inliers, *coefficients);

    if (inliers->indices.empty()) {
        return false;
    }
    return true;
}

// 圆柱系数格式: [x0, y0, z0, dx, dy, dz, radius]
float WeldExtractor::pointHeightOverCylinder(
    const PointT& p,
    const pcl::ModelCoefficients& coeffs) {

    const std::vector<float>& c = coeffs.values;
    if (c.size() < 7) return 0.0f;

    Eigen::Vector3f p0(c[0], c[1], c[2]);  // 轴上一点
    Eigen::Vector3f v(c[3], c[4], c[5]);   // 轴方向
    float radius = c[6];

    Eigen::Vector3f pt(p.x, p.y, p.z);

    Eigen::Vector3f v_norm = v.normalized();
    Eigen::Vector3f p0_to_p = pt - p0;

    // 点线距求法，||(pt-p0)×v_norm||
    Eigen::Vector3f cross_vec = p0_to_p.cross(v_norm);
    float dist_to_axis = cross_vec.norm();

    // 高度差 = 实际到轴距离 - 圆柱半径
    float h = dist_to_axis - radius;
    return h;
}

WeldExtractor::CloudPtr WeldExtractor::extractWeldCandidates(const CloudPtr& cloud,
                                    const pcl::ModelCoefficients& coeffs) {
    CloudPtr candidates(new CloudT);
    candidates->reserve(cloud->size());

    for (const auto& p : cloud->points) {
        float h = pointHeightOverCylinder(p, coeffs);
        if (h > params_.weld_height_min && h < params_.weld_height_max) {
            candidates->points.push_back(p);
        }
    }
    candidates->width  = static_cast<uint32_t>(candidates->points.size());
    candidates->height = 1;
    candidates->is_dense = false;

    return candidates;
}

WeldExtractor::CloudPtr WeldExtractor::extractMainWeldCluster(const CloudPtr& candidates) {
    if (candidates->empty()) {
        return CloudPtr(new CloudT);
    }

    // 聚类前建 KD 树
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>);
    tree->setInputCloud(candidates);

    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<PointT> ec;
    ec.setClusterTolerance(params_.cluster_tolerance);
    ec.setMinClusterSize(params_.cluster_min_size);
    ec.setMaxClusterSize(params_.cluster_max_size);
    ec.setSearchMethod(tree);
    ec.setInputCloud(candidates);
    ec.extract(cluster_indices);

    if (cluster_indices.empty()) {
        return CloudPtr(new CloudT);
    }

    size_t best_idx = 0;
    size_t best_size = 0;
    for (size_t i = 0; i < cluster_indices.size(); ++i) {
        if (cluster_indices[i].indices.size() > best_size) {
            best_size = cluster_indices[i].indices.size();
            best_idx = i;
        }
        std::cout << "Cluster " << i << " size: " << cluster_indices[i].indices.size() << std::endl;
    }

    CloudPtr weld_cloud(new CloudT);
    weld_cloud->reserve(best_size);
    for (int idx : cluster_indices[best_idx].indices) {
        weld_cloud->points.push_back(candidates->points[idx]);
    }
    weld_cloud->width = static_cast<uint32_t>(weld_cloud->points.size());
    weld_cloud->height = 1;
    weld_cloud->is_dense = false;

    return weld_cloud;
}

bool WeldExtractor::projectPoint(const PointT& p, int& u, int& v) const {
    if (!intrinsics_) return false;
    if (p.z <= 0) return false;

    float x = p.x;
    float y = p.y;
    float z = p.z;

    float uf = intrinsics_->fx * x / z + intrinsics_->cx;
    float vf = intrinsics_->fy * y / z + intrinsics_->cy;

    u = static_cast<int>(std::round(uf));
    v = static_cast<int>(std::round(vf));

    if (u < 0 || u >= 2 * intrinsics_->cx ||
        v < 0 || v >= 2 * intrinsics_->cy) {
        return false;
    }
    return true;
}

bool WeldExtractor::projectToImage(const CloudPtr& weld_cloud,
                                  BoundingBox2D& roi) const {
    if (!intrinsics_ || weld_cloud->empty()) return false;

    int u_min = std::numeric_limits<int>::max();
    int v_min = std::numeric_limits<int>::max();
    int u_max = 0;
    int v_max = 0;

    bool any = false;
    for (const auto& p : weld_cloud->points) {
        int u, v;
        if (!projectPoint(p, u, v)) {
            continue;
        }
        any = true;
        if (u < u_min) u_min = u;
        if (v < v_min) v_min = v;
        if (u > u_max) u_max = u;
        if (v > v_max) v_max = v;
    }

    if (!any) return false;

    // 加一点边界裕量
    u_min = std::max(0, u_min - params_.roi_margin_pixels);
    v_min = std::max(0, v_min - params_.roi_margin_pixels);
    u_max = std::min((int)round(2 * intrinsics_->cx - 1),
                     u_max + params_.roi_margin_pixels);
    v_max = std::min((int)round(2 * intrinsics_->cy - 1),
                     v_max + params_.roi_margin_pixels);

    roi.u_min = u_min;
    roi.v_min = v_min;
    roi.u_max = u_max;
    roi.v_max = v_max;
    return true;
}

bool WeldExtractor::process(const CloudPtr& input_cloud,
                           CloudPtr& weld_cloud_out,
                           BoundingBox2D* roi_2d_out) {
    if (!input_cloud || input_cloud->empty()) {
        if (debug_) {
            std::cerr << "[WeldDetector] Input cloud is empty!" << std::endl;
        }
        return false;
    }

    if(debug_) {
        std::cout << "[WeldDetector] Input cloud size: " << input_cloud->size() << std::endl;
    }

    CloudPtr cloud_pre = preprocess(input_cloud);
    if (cloud_pre->empty()) {
        if (debug_) {
            std::cerr << "[WeldDetector] Preprocessed cloud is empty!" << std::endl;
        }
        return false;
    }

    if(debug_) {
        std::cout << "[WeldDetector] Preprocessed cloud size: " << cloud_pre->size() << std::endl;
    }

    NormalCloudPtr normals = estimateNormals(cloud_pre);
    if(debug_) {
        std::cout << "[WeldDetector] Normals computed, size: " << normals->size() << std::endl;
    }

    // 拟合圆柱
    pcl::PointIndices::Ptr cyl_inliers;
    pcl::ModelCoefficients::Ptr cyl_coeffs;
    if (!fitCylinder(cloud_pre, normals, cyl_inliers, cyl_coeffs)) {
        if (debug_) {
            std::cerr << "[WeldDetector] Cylinder fitting failed!" << std::endl;
        }
        return false;
    }
    if(debug_) {
        std::cout << "[WeldDetector] Cylinder fitting successful, inliers: " << cyl_inliers->indices.size() << std::endl;
        std::cout << "[WeldDetector] Cylinder coefficients (x0, y0, z0, dx, dy, dz, R): ";
        for(auto v: cyl_coeffs->values) {
            std::cout << v << " ";
        }
        std::cout << std::endl;
    }

    // 提取焊缝候选点云（按高度差阈值）
    CloudPtr weld_candidates = extractWeldCandidates(cloud_pre, *cyl_coeffs);
    if (weld_candidates->empty()) {
        if (debug_) {
            std::cerr << "[WeldDetector] no weld candidates, check weld_height_min or cylinder fit" << std::endl;
        }
        return false;
    }
    if(debug_) {
        std::cout << "[WeldDetector] Weld candidates size: " << weld_candidates->size() << std::endl;
    }

    // 聚类选主簇
    weld_cloud_out = extractMainWeldCluster(weld_candidates);
    if (!weld_cloud_out || weld_cloud_out->empty()) {
        if (debug_) {
            std::cerr << "[WeldDetector] extractMainWeldCluster returned empty" << std::endl;
        }
        return false;
    }
    if(debug_) {
        std::cout << "[WeldDetector] Main weld cluster size: " << weld_cloud_out->size() << std::endl;
    }

    // 6) 可选：生成 2D ROI
    if (roi_2d_out) {
        BoundingBox2D roi;
        if (!projectToImage(weld_cloud_out, roi)) {
            if (debug_) {
                std::cerr << "[WeldDetector] projectToImage failed" << std::endl;
            }
            return false; // 如果你希望即使没有 ROI 也返回成功，可以改成不返回 false
        }
        *roi_2d_out = roi;
        if(debug_) {
            std::cout << "[WeldDetector] ROI: u_min=" << roi.u_min << ", v_min=" << roi.v_min
                      << ", u_max=" << roi.u_max << ", v_max=" << roi.v_max << std::endl;
        }
    }

    return true;
}
