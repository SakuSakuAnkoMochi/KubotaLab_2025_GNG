#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <queue>
#include <atomic>
#include <cmath>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include "GNG2/ExtendGNG.hpp"
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/random_sample.h>
#include <chrono> // 必須

class Ros2GNG : public rclcpp::Node
{
public:
    Ros2GNG() : Node("Ros2GNG"), running_(true)
    {
        using namespace std::placeholders;
        publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("marker_array", 10);
        // publisher_ = this->create_publisher<visualization_msgs::msg::Marker>("marker", 10);
        //  subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan> ("scan", rclcpp::SensorDataQoS(), std::bind (&Ros2GNG::topic_callback, this, _1));
        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("Laser_map", 10, std::bind(&Ros2GNG::topic_callback2, this, _1));
        worker_ = std::thread(&Ros2GNG::worker_thread, this);
        RCLCPP_INFO(this->get_logger(), "Ros2GNG node has been started.");
        gng.init();
    }
    ~Ros2GNG()
    {
        running_ = false;
        cv_.notify_all();
        if (worker_.joinable())
        {
            worker_.join();
        }
    }

private:
    GNG gng;

    void topic_callback2(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        {
            std::lock_guard<std::mutex> lock(mtx_);
            input_queue_.push(msg);
        }
        cv_.notify_one();
    }
    void worker_thread()
    {
        while (running_)
        {

            sensor_msgs::msg::PointCloud2::SharedPtr msg;
            {
                std::unique_lock<std::mutex> lock(mtx_);
                cv_.wait(lock, [this]()
                        { return !input_queue_.empty() || !running_; });
                if (!running_)
                    break;
                msg = input_queue_.front();
                input_queue_.pop();
            }

            // --- ここからが真の処理時間 ---
            auto s = std::chrono::steady_clock::now();

            // 1. 高速な1段階変換
            pcl::PointCloud<pcl::PointXYZ>::Ptr current_cloud(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::fromROSMsg(*msg, *current_cloud);

            // 2. VoxelGrid (PointXYZポインタで直接処理)
            // LeafSizeを0.1から0.2にするだけで計算量は約1/8になります
            pcl::VoxelGrid<pcl::PointXYZ> sor;
            sor.setInputCloud(current_cloud);
            sor.setLeafSize(0.2f, 0.2f, 0.2f);
            sor.filter(*current_cloud);

            // 3. Random Sample (点数をさらに絞るなら)
            // 10000点はGNGの学習にはまだ多すぎるかもしれません。1000〜2000点でも十分です。
            if (current_cloud->size() > 2000)
            {
                pcl::RandomSample<pcl::PointXYZ> rs;
                rs.setInputCloud(current_cloud);
                rs.setSample(2000);
                rs.filter(*current_cloud);
            }

            // 4. GNG Update
            for (const auto &point : current_cloud->points)
            {
                gng.update({point.x, point.y, point.z});
            }

            auto e2 = std::chrono::steady_clock::now();
            std::chrono::duration<double, std::milli> elapsed2 = e2 - s;
            RCLCPP_INFO(this->get_logger(), "Pure processing time: %f ms", elapsed2.count());

            auto delete_marker = visualization_msgs::msg::Marker();
            delete_marker.action = visualization_msgs::msg::Marker::DELETEALL;

            visualization_msgs::msg::MarkerArray delete_array;
            delete_array.markers.push_back(delete_marker);
            publisher_->publish(delete_array);

            auto publisher_msg = visualization_msgs::msg::MarkerArray();
            publisher_msg.markers.reserve(gng.getNodes().size());
            // Just publish the first node for demonstration
            // 1. 開始時間を記録
            auto start = std::chrono::steady_clock::now();
            for (auto &nodeID : gng.getNodes())
            {
                auto marker = visualization_msgs::msg::Marker();
                marker.header.frame_id = "map";
                marker.header.stamp = this->now();
                marker.ns = "gng_nodes";
                marker.id = nodeID.first;
                marker.type = visualization_msgs::msg::Marker::SPHERE;
                marker.action = visualization_msgs::msg::Marker::ADD;
                marker.scale.x = 0.1;
                marker.scale.y = 0.1;
                marker.scale.z = 0.1;
                marker.pose.position.x = nodeID.second.position.x;
                marker.pose.position.y = nodeID.second.position.y;
                marker.pose.position.z = nodeID.second.position.z;
                marker.pose.orientation.x = 0.0;
                marker.pose.orientation.y = 0.0;
                marker.pose.orientation.z = 0.0;
                marker.pose.orientation.w = 1.0;
                marker.color.r = nodeID.second.color == 1 ? 1.0 : 0.0;
                marker.color.g = nodeID.second.color == 1 ? 0.0 : 1.0;
                marker.color.b = nodeID.second.color == 1 ? 0.0 : 1.0;
                marker.color.a = 1.0;
                marker.lifetime = rclcpp::Duration::from_seconds(0.0);
                publisher_msg.markers.emplace_back(marker);
            }
            auto end = std::chrono::steady_clock::now();
            std::chrono::duration<double, std::milli> elapsed = end - start;
            RCLCPP_INFO(this->get_logger(), "Publishing markers took %f ms", elapsed.count());

            auto e = std::chrono::steady_clock::now();
            std::chrono::duration<double, std::milli> elapsed_all = e - s;
            RCLCPP_INFO(this->get_logger(), "Total processing time for this cloud: %f ms", elapsed_all.count());

            publisher_->publish(publisher_msg);
        }
    }

    // rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher_;
    // rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher_;

    std::thread worker_;
    std::mutex mtx_;
    std::condition_variable cv_;
    std::queue<sensor_msgs::msg::PointCloud2::SharedPtr> input_queue_;
    std::atomic<bool> running_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Ros2GNG>());
    rclcpp::shutdown();
    return 0;
}