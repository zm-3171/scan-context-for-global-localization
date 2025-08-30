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

class SCLocator : public rclcpp::Node
{
public:
    SCLocator() : Node("sc_locator")
    {
        loadMap();
        matchQuery();
    }

private:
    std::string map_path = "/home/c/dataset/eva/labmap/";
    std::string query_path = "/home/c/dataset/eva/labquery/";
    SCManager sc_manager;

    void loadMap()
    {
        int mapInd = 0;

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
            pcl::io::loadPCDFile(filename, *current_cloud);

            sc_manager.makeAndSaveScancontextAndKeys(*current_cloud);

            current_cloud->clear();
            mapInd = mapInd + 20;
        }
        RCLCPP_INFO(this->get_logger(), "Load submap with %d frame", mapInd);

        sc_manager.constructKDTree();
        // -------------load submap and generate descriptor database----------------------------------
    }

    void matchQuery()
    {
        int mapInd = 0;

        while (1)
        {
            if(mapInd % 20 == 0)
                mapInd ++;
            std::string filename = std::to_string(mapInd);
            filename = query_path + std::string(6 - filename.length(), '0') + filename + ".pcd";

            if (access(filename.c_str(), F_OK) != 0)
            {
                std::cout << "infer query finish, total " << mapInd << " frame." << std::endl;
                break;
            }

            pcl::PointCloud<PointType>::Ptr current_cloud(new pcl::PointCloud<PointType>);
            pcl::io::loadPCDFile(filename, *current_cloud);

            Eigen::MatrixXd query_sc = sc_manager.makeScancontext(*current_cloud);
            Eigen::MatrixXd query_ringkey = sc_manager.makeRingkeyFromScancontext(query_sc);
            std::vector<float> query_ringkey_vec = eig2stdvec(query_ringkey);

            std::pair<int, float> detectResult;
            detectResult = sc_manager.eva(query_ringkey_vec, query_sc);

            int submap_idx = detectResult.first;
            float score = detectResult.second;

            std::ofstream res_file;
            res_file.open("/home/c/dataset/eva/sc.txt", std::ios::out | std::ios::app);
            res_file << mapInd << " " << submap_idx << " " << score << std::endl;
            res_file.close();

            current_cloud->clear();
            mapInd++;
        }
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
