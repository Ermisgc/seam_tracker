#ifndef WELD_DETECTOR_H_
#define WELD_DETECTOR_H_

#include <memory>
#include <vector>
#include <Eigen/Dense>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/features/normal_3d_omp.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/segmentation/extract_clusters.h>
#include "utils.h"

struct BoundingBox2D {
    int u_min = 0;
    int v_min = 0;
    int u_max = 0;
    int v_max = 0;
};

class WeldExtractor {
public:
    using PointT = pcl::PointXYZRGB;
    using CloudT = pcl::PointCloud<PointT>;
    using CloudPtr = CloudT::Ptr;
    using NormalT = pcl::Normal;
    using NormalCloudT = pcl::PointCloud<NormalT>;
    using NormalCloudPtr = NormalCloudT::Ptr;

    struct Params {
        // 预裁剪
        float pass_x_min = -0.5f;
        float pass_x_max =  0.5f;
        float pass_y_min = -0.5f;
        float pass_y_max =  0.5f;
        float pass_z_min =  0.1f;
        float pass_z_max =  0.6f;

        // 体素下采样大小（米）
        float voxel_leaf_size = 0.001f; // TODO:调整下采样尺寸

        // 统计滤波参数
        int   sor_mean_k = 30;
        float sor_stddev_mul = 1.0f;

        // 圆柱拟合参数
        float cylinder_radius_min = 0.12f; // 直径 0.24m
        float cylinder_radius_max = 0.20f; // 直径 0.40m
        float cylinder_dist_thresh = 0.003f; // 3 mm

        // 焊缝高度阈值（点到圆柱面的距离-半径）
        float weld_height_min = 0.002f; // 2 mm 以上认为可能是焊缝
        float weld_height_max = 0.015f; // 15 mm 以下认为是焊缝

        // 聚类参数
        float cluster_tolerance = 0.01f; // 1 cm
        int   cluster_min_size = 50;
        int   cluster_max_size = 100000;

        // 投影到图像时的边界冗余
        int roi_margin_pixels = 5;
    };

    explicit WeldExtractor(const Params& params,
                          const CameraIntrinsics* intr = nullptr)
        : params_(params), intrinsics_(intr) {}

    /**
     * @brief 主入口：输入原始点云，输出焊缝点云（3D），以及 2D ROI
     * 
     * @param src 输入原始点云
     * @param dest 输出焊缝点云（3D）
     * @param roi_2d_out 输出 2D ROI（可选）
     * @return true 成功
     * @return false 失败
     */
    bool process(const CloudPtr& src,
                 CloudPtr& dest,
                 BoundingBox2D* roi_2d_out = nullptr);

    /**
     * @brief 设置是否开启调试模式
     * 
     * @param debug 是否开启调试模式
     */
    void setDebug(bool debug) { debug_ = debug; }  

private:
    Params params_;
    const CameraIntrinsics* intrinsics_ = nullptr;
    bool debug_ = false;

    /**
     * @brief 预处理：体素下采样、统计滤波、预裁剪
     * 
     * @param input 输入点云
     * @return CloudPtr 预处理后的点云
     */
    CloudPtr preprocess(const CloudPtr& input);

    /**
     * @brief 估计法向
     * 
     * @param cloud 输入点云
     * @return NormalCloudPtr 法向点云
     */
    NormalCloudPtr estimateNormals(const CloudPtr& cloud);

    /**
     * @brief 拟合圆柱（输出内点索引和圆柱参数）
     * 
     * @param cloud 输入点云
     * @param normals 输入法向点云
     * @param inliers 输出内点索引
     * @param coefficients 输出圆柱参数
     * @return true 成功
     * @return false 失败
     */
    bool fitCylinder(const CloudPtr& cloud,
                     const NormalCloudPtr& normals,
                     pcl::PointIndices::Ptr& inliers,
                     pcl::ModelCoefficients::Ptr& coefficients);

    /**
     * @brief 根据圆柱参数计算点到圆柱面的“高度差 h”
     * 
     * @param p 输入点
     * @param coeffs 圆柱参数
     * @return float 高度差 h
     */
    float pointHeightOverCylinder(const PointT& p,
                                  const pcl::ModelCoefficients& coeffs);

    /**
     * @brief 提取焊缝候选点云（按高度阈值）
     * 
     * @param cloud 输入点云
     * @param coeffs 圆柱参数
     * @return CloudPtr 焊缝候选点云
     */
    CloudPtr extractWeldCandidates(const CloudPtr& cloud,
                                   const pcl::ModelCoefficients& coeffs);

    /**
     * @brief 聚类，选择最可能的焊缝簇
     * 
     * @param candidates 输入焊缝候选点云
     * @return CloudPtr 最可能的焊缝簇点云
     */
    CloudPtr extractMainWeldCluster(const CloudPtr& candidates);

    /**
     * @brief 投影焊缝点云到图像，生成 2D ROI
     * 
     * @param weld_cloud 输入焊缝点云
     * @param roi 输出 2D ROI
     * @return true 成功
     * @return false 失败
     */
    bool projectToImage(const CloudPtr& weld_cloud,
                        BoundingBox2D& roi) const;

    /**
     * @brief 辅助：3D 点投影到像素坐标
     * 
     * @param p 输入点
     * @param u 输出 u 坐标
     * @param v 输出 v 坐标
     * @return true 成功
     * @return false 失败
     */
    bool projectPoint(const PointT& p, int& u, int& v) const;
};

#endif // WELD_DETECTOR_H_