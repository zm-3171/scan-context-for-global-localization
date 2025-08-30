#include <memory>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/registration/icp.h>

#include "Scancontext.h"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"

#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

typedef pcl::PointXYZI PointType;

struct PointXYZIRPYT
{
    PCL_ADD_POINT4D
    PCL_ADD_INTENSITY; // preferred way of adding a XYZ+padding
    float roll;
    float pitch;
    float yaw;
    double time;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW // make sure our new allocators are aligned
} EIGEN_ALIGN16;                    // enforce SSE padding for correct memory alignment

POINT_CLOUD_REGISTER_POINT_STRUCT(PointXYZIRPYT,
                                  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(float, roll, roll)(float, pitch, pitch)(float, yaw, yaw)(double, time, time))

typedef PointXYZIRPYT PointTypePose;

class SCLocator : public rclcpp::Node
{
public:
    SCLocator() : Node("sc_locator"), broadcaster_(std::make_shared<tf2_ros::StaticTransformBroadcaster>(this))
    {
        worldmap_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/worldmap_pointcloud", 10);
        submap_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/submap_pointcloud", 10);
        tfd_query_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/query_pointcloud", 10);
        
        declareParameter();
        getParameter();
        loadMap();
        publish_tf_for_visualization();

        estimate_request_ = this->create_subscription<std_msgs::msg::String>("/requireinitialpose", 10,
                                                                             std::bind(&SCLocator::setEstimationState, this, std::placeholders::_1));
        query_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(pointcloudTopic, 10,
                                                                          std::bind(&SCLocator::estimatePose, this, std::placeholders::_1));
        publisher_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 10);

        
    }

private:
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr estimate_request_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr query_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr publisher_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr worldmap_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr submap_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr tfd_query_publisher_;

    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;

    geometry_msgs::msg::PoseWithCovarianceStamped estimate_pose;
    bool estimateComplete = false;
    std::string map_path;
    std::string submap_tf = "transformations.pcd";
    std::string worldmap_path = "GlobalMap.pcd";

    std::string pointcloudTopic;

    float ICP_threshold = 0.3;

    pcl::PointCloud<PointTypePose> submapPoses6D;
    SCManager sc_manager;

    void publish_tf_for_visualization()
    {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.frame_id = "map";
        transform.child_frame_id = "world";
        transform.transform.translation.x = 0.0;
        transform.transform.translation.y = 0.0;
        transform.transform.translation.z = 0.0;
        transform.transform.rotation.x = 0.0;
        transform.transform.rotation.y = 0.0;
        transform.transform.rotation.z = 0.0;
        transform.transform.rotation.w = 1.0;

        broadcaster_->sendTransform(transform);
        
        transform.child_frame_id = "world_frame";
        broadcaster_->sendTransform(transform);

        transform.child_frame_id = "livox_frame";
        broadcaster_->sendTransform(transform);

        transform.child_frame_id = "submap_frame";
        broadcaster_->sendTransform(transform);
        
        transform.child_frame_id = "query_frame";
        broadcaster_->sendTransform(transform);
    }

    void setEstimationState(const std_msgs::msg::String msg)
    {
        estimateComplete = false;
    }

    void loadMap()
    {
        int mapInd = 0;
        submap_tf = map_path + submap_tf;
        worldmap_path = map_path + worldmap_path;

        std::cout << worldmap_path << std::endl;
        // ----------------visualize world map in rviz------------------------------------------------
        pcl::PointCloud<pcl::PointXYZI>::Ptr world_cloud(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::io::loadPCDFile(worldmap_path.c_str(), *world_cloud);

        std::cout << "world map loaded" << std::endl;

        sensor_msgs::msg::PointCloud2 world_cloud_msg;
        pcl::toROSMsg(*world_cloud, world_cloud_msg);

        world_cloud_msg.header.frame_id = "world_frame"; 
        world_cloud_msg.header.stamp = this->get_clock()->now();
        worldmap_publisher_->publish(world_cloud_msg);
        
        std::cout << "world map published" << std::endl;
        // -------------------------------------------------------------------------------------------

        // -------------load submap and generate descriptor database----------------------------------
        if (access(submap_tf.c_str(), F_OK) != 0)
        {
            std::cout << "did not find submap pose file in " << submap_tf << std::endl;
            return;
        }
        std::cout << "loading submap" << std::endl;
        pcl::io::loadPCDFile(submap_tf.c_str(), submapPoses6D);

        while (1)
        {
            std::string filename = std::to_string(mapInd);
            filename = map_path + std::string(6 - filename.length(), '0') + filename + ".pcd";

            if (access(filename.c_str(), F_OK) != 0)
            {
                std::cout << "load map finish" << std::endl;
                break;
            }

            pcl::PointCloud<PointType>::Ptr current_cloud(new pcl::PointCloud<PointType>);
            pcl::PointCloud<PointType>::Ptr temp_cloud(new pcl::PointCloud<PointType>);

            pcl::io::loadPCDFile(filename, *current_cloud);

            sc_manager.makeAndSaveScancontextAndKeys(*current_cloud);

            current_cloud->clear();
            mapInd++;
        }
        RCLCPP_INFO(this->get_logger(), "Load submap with %d frame", mapInd);

        sc_manager.constructKDTree();
        // -------------load submap and generate descriptor database----------------------------------
    }

    void estimatePose(const sensor_msgs::msg::PointCloud2::SharedPtr query_pc)
    {
        if (estimateComplete == true)
            return;
        // pcl::PointCloud<pcl::PointXYZI>::Ptr current_cloud_origin(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::PointCloud<pcl::PointXYZI>::Ptr current_cloud(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::PointCloud<pcl::PointXYZI>::Ptr temp_cloud(new pcl::PointCloud<pcl::PointXYZI>());

        pcl::fromROSMsg(*query_pc, *current_cloud);

/*
        pcl::fromROSMsg(*query_pc, *current_cloud_origin);
        pcl::PointCloud<PointType>::Ptr current_cloud(new pcl::PointCloud<PointType>());

        // 创建体素栅格滤波器对象
        pcl::VoxelGrid<PointType> voxel_filter;
        voxel_filter.setInputCloud(current_cloud_origin);

        // 设置体素大小，单位与点云相同（例如米）
        float leaf_size = 0.1f;  // 5cm的体素大小，可以根据需要调整
        voxel_filter.setLeafSize(leaf_size, leaf_size, leaf_size);

        // 执行滤波
        voxel_filter.filter(*current_cloud);
*/

        for (auto pv : current_cloud->points)
        {
            temp_cloud->points.push_back(pv);
        }

        Eigen::MatrixXd query_sc = sc_manager.makeScancontext(*temp_cloud);
        Eigen::MatrixXd query_ringkey = sc_manager.makeRingkeyFromScancontext(query_sc);
        std::vector<float> query_ringkey_vec = eig2stdvec(query_ringkey);

        std::pair<int, float> detectResult;
        detectResult = sc_manager.searchInPrebuiltMap(query_ringkey_vec, query_sc);

        int submap_idx = detectResult.first;
        float yawDiffRad = detectResult.second;

        if (submap_idx == -1)
        {
            std::ofstream res_file;
            res_file.open("/home/c/dataset/sc_result.txt", std::ios::out | std::ios::app);
            res_file << -1 << std::endl;
            res_file.close();
            std::cout << "fail to find correspondence place " << std::endl;
            return;
        }
        else
        {
            std::cout << "find correspond place " << submap_idx << std::endl;
        }

        pcl::PointCloud<PointType>::Ptr submap_cloud(new pcl::PointCloud<PointType>());
        std::string filename = std::to_string(submap_idx);
        filename = map_path + std::string(6 - filename.length(), '0') + filename + ".pcd";
        pcl::io::loadPCDFile(filename, *submap_cloud);

        // ICP Settings
        static pcl::IterativeClosestPoint<PointType, PointType> icp;
        icp.setMaxCorrespondenceDistance(80); // giseop , use a value can cover 2*historyKeyframeSearchNum range in meter
        icp.setMaximumIterations(300);
        icp.setTransformationEpsilon(1e-6);
        icp.setEuclideanFitnessEpsilon(1e-6);
        icp.setRANSACIterations(0);

        Eigen::Matrix4f initial_tf = Eigen::Matrix4f::Identity();

        // Apply the yaw rotation to the initial transform
        initial_tf(0, 0) = std::cos(yawDiffRad);
        initial_tf(0, 1) = -std::sin(yawDiffRad);
        initial_tf(1, 0) = std::sin(yawDiffRad);
        initial_tf(1, 1) = std::cos(yawDiffRad);

        // Align clouds
        icp.setInputSource(current_cloud);
        icp.setInputTarget(submap_cloud);
        pcl::PointCloud<PointType>::Ptr aligned_cloud(new pcl::PointCloud<PointType>());
        icp.align(*aligned_cloud, initial_tf);

        if (icp.hasConverged() == false || icp.getFitnessScore() > ICP_threshold)
        {
            std::cout << "ICP fitness test failed (" << icp.getFitnessScore() << " > " << ICP_threshold << "). Reject this SC loop." << std::endl;
            return;
        }
        else
        {
            std::cout << "ICP fitness test passed (" << icp.getFitnessScore() << " < " << ICP_threshold << "). Add this SC loop." << std::endl;
        }

        // Get pose transformation
        float x, y, z, roll, pitch, yaw;
        float map_x = submapPoses6D.points[submap_idx].x;
        float map_y = submapPoses6D.points[submap_idx].y;
        float map_z = submapPoses6D.points[submap_idx].z;
        float map_roll = submapPoses6D.points[submap_idx].roll;
        float map_pitch = submapPoses6D.points[submap_idx].pitch;
        float map_yaw = submapPoses6D.points[submap_idx].yaw;

        Eigen::Affine3f submapTransform;
        submapTransform = pcl::getTransformation(map_x, map_y, map_z, map_roll, map_pitch, map_yaw); // submap相对世界

        pcl::transformPointCloud(*aligned_cloud, *aligned_cloud, submapTransform);

        sensor_msgs::msg::PointCloud2 query_cloud_msg;
        pcl::toROSMsg(*aligned_cloud, query_cloud_msg);
        query_cloud_msg.header.frame_id = "query_frame"; 
        query_cloud_msg.header.stamp = this->get_clock()->now();
        tfd_query_publisher_->publish(query_cloud_msg);
/*
        sensor_msgs::msg::PointCloud2 submap_cloud_msg;
        pcl::toROSMsg(*submap_cloud, submap_cloud_msg);
        submap_cloud_msg.header.frame_id = "submap_frame";  
        submap_cloud_msg.header.stamp = this->get_clock()->now();
        submap_publisher_->publish(submap_cloud_msg);
*/

        Eigen::Affine3f correctionLidarFrame;
        correctionLidarFrame = icp.getFinalTransformation();
/*
        // visualize in rviz
        pcl::transformPointCloud(*current_cloud, *current_cloud, correctionLidarFrame);
*/

        // --------------------------------------------------------------------------------------

        Eigen::Affine3f CurTransformInTheWorld = submapTransform * correctionLidarFrame; // zxl
        pcl::getTranslationAndEulerAngles(CurTransformInTheWorld, x, y, z, roll, pitch, yaw);

        std::ofstream res_file;
        res_file.open("/home/c/dataset/sc_result.txt", std::ios::out | std::ios::app);
        res_file << submap_idx << " " << x << " " << y << " " << z << " "
                 << roll << " " << pitch << " " << yaw << " " << std::endl;
        res_file.close();

        Eigen::Vector3d transform(x, y, z);
        Eigen::Vector3d eulerAngle(yaw, pitch, roll);
        Eigen::AngleAxisd rollAngle(AngleAxisd(eulerAngle(2), Vector3d::UnitX()));
        Eigen::AngleAxisd pitchAngle(AngleAxisd(eulerAngle(1), Vector3d::UnitY()));
        Eigen::AngleAxisd yawAngle(AngleAxisd(eulerAngle(0), Vector3d::UnitZ()));

        Eigen::Matrix3d rotation_matrix;
        rotation_matrix = yawAngle * pitchAngle * rollAngle;

        publishPose(transform, rotation_matrix);
    }

    void declareParameter()
    {
        this->declare_parameter<std::string>("map_path", "/home/c/dataset/std_locator/");
        this->declare_parameter<std::string>("pointcloudTopic", "/liovx/lidar");
    }

    void getParameter()
    {
        this->get_parameter<std::string>("map_path", map_path);
        this->get_parameter<std::string>("pointcloudTopic", pointcloudTopic);
    }

    void publishPose(Eigen::Vector3d &v, Eigen::Matrix3d &R)
    {
        Eigen::Quaterniond quaternion(R);

        estimate_pose.header.frame_id = "map";
        estimate_pose.header.stamp = this->get_clock()->now();

        estimate_pose.pose.pose.position.x = v[0];
        estimate_pose.pose.pose.position.y = v[1];
        estimate_pose.pose.pose.position.z = v[2];
        estimate_pose.pose.pose.orientation.x = quaternion.x();
        estimate_pose.pose.pose.orientation.y = quaternion.y();
        estimate_pose.pose.pose.orientation.z = quaternion.z();
        estimate_pose.pose.pose.orientation.w = quaternion.w();

        for (int i = 0; i < 36; ++i)
        {
            estimate_pose.pose.covariance[i] = 0;
        }
        estimate_pose.pose.covariance[0] = 0.25;
        estimate_pose.pose.covariance[7] = 0.25;
        estimate_pose.pose.covariance[14] = 0.25;
        estimate_pose.pose.covariance[21] = 0.01;
        estimate_pose.pose.covariance[28] = 0.01;
        estimate_pose.pose.covariance[35] = 0.01;

        publisher_->publish(estimate_pose);
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto initial_pose_estimator = std::make_shared<SCLocator>();

    rclcpp::spin(initial_pose_estimator);

    rclcpp::shutdown();
    return 0;
}
