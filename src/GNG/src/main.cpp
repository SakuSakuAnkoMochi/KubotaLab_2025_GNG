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
    int count = 0;
    // void topic_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    // {
    //     const float angle_min = msg->angle_min;
    //     const float angle_increment = msg->angle_increment;
    //     for (unsigned long i = 0; i < msg->ranges.size(); ++i)
    //     {
    //         count++;
    //         if (count % 60 == 0)
    //         {
    //             float position[3];
    //             position[0] = msg->ranges[i] * cos(angle_min + i * angle_increment);
    //             position[1] = msg->ranges[i] * sin(angle_min + i * angle_increment);
    //             position[2] = 0.0f;
    //             if (isinf(position[0]) || isinf(position[1]))
    //             {
    //                 continue;
    //             }

    //             // RCLCPP_INFO(this->get_logger(), "Processing point %lu: [%f, %f, %f]", i, position[0], position[1], position[2]);
    //             gng.update(position);
    //         }
    //     }
    //     auto publisher_msg = visualization_msgs::msg::MarkerArray();
    //     // Just publish the first node for demonstration
    //     for (auto &nodeID : gng.getNodes())
    //     {
    //         auto marker = visualization_msgs::msg::Marker();
    //         marker.header.frame_id = "map";
    //         marker.header.stamp = this->now();
    //         marker.ns = "gng_nodes";
    //         marker.id = nodeID.first;
    //         marker.type = visualization_msgs::msg::Marker::SPHERE;
    //         marker.action = visualization_msgs::msg::Marker::ADD;
    //         marker.scale.x = 0.1;
    //         marker.scale.y = 0.1;
    //         marker.scale.z = 0.1;
    //         marker.pose.position.x = nodeID.second.position[0];
    //         marker.pose.position.y = nodeID.second.position[1];
    //         marker.pose.position.z = nodeID.second.position[2];
    //         marker.pose.orientation.x = 0.0;
    //         marker.pose.orientation.y = 0.0;
    //         marker.pose.orientation.z = 0.0;
    //         marker.pose.orientation.w = 1.0;
    //         marker.color.r = 0.0;
    //         marker.color.g = 1.0;
    //         marker.color.b = 1.0;
    //         marker.color.a = 1.0;
    //         marker.lifetime = rclcpp::Duration::from_seconds(0.0);
    //         publisher_msg.markers.emplace_back(marker);
    //     }

    //     publisher_->publish(publisher_msg);
    // }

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
            auto s = std::chrono::steady_clock::now();
            sensor_msgs::msg::PointCloud2::SharedPtr msg;
            {
                std::unique_lock<std::mutex> lock(mtx_);
                cv_.wait(lock, [this]()
                         { return !input_queue_.empty() || !running_; });
                if (!running_)
                {
                    break;
                }
                msg = input_queue_.front();
                input_queue_.pop();
            }

            // pcl::PointCloud<pcl::PointXYZ> cloud;
            // pcl::fromROSMsg(*msg, cloud);
            // 1. ROSメッセージを「軽い」PCL形式へ変換（中身を詳しく解析しない変換）
            pcl::PCLPointCloud2::Ptr temp_cloud(new pcl::PCLPointCloud2);
            pcl_conversions::toPCL(*msg, *temp_cloud);

            // 2. VoxelGrid でダウンサンプリング
            pcl::PCLPointCloud2::Ptr cloud_filtered(new pcl::PCLPointCloud2);
            pcl::VoxelGrid<pcl::PCLPointCloud2> sor;
            sor.setInputCloud(temp_cloud);
            sor.setLeafSize(0.1f, 0.1f, 0.1f); // 10cm単位で間引く
            sor.filter(*cloud_filtered);

            // 3. 最後に必要な形式（PointXYZ）に変換
            pcl::PointCloud<pcl::PointXYZ> final_cloud;
            pcl::fromPCLPointCloud2(*cloud_filtered, final_cloud);

            // 2. 無効な値（NaN や Inf）を削除
            std::vector<int> indices; // 削除された点のインデックスを格納する箱（今回は使わなくてもOK）
            // 第1引数: 入力, 第2引数: 出力（同じ変数にすると上書き保存される）, 第3引数: インデックス
            pcl::removeNaNFromPointCloud(final_cloud, final_cloud, indices);
            // --- ここから Random Sampling を追加 ---
            // 点数が100点より多い場合のみ実行
            if (final_cloud.points.size() > 10000)
            {
                pcl::RandomSample<pcl::PointXYZ> rs;
                // PCLのフィルタはポインタを要求するため、一時的にSharedPtrを作成する
                rs.setInputCloud(final_cloud.makeShared());
                rs.setSample(10000);      // 最終的に抽出したい点数
                rs.filter(final_cloud); // 結果を final_cloud に上書き
            }

            auto e2 = std::chrono::steady_clock::now();
            std::chrono::duration<double, std::milli> elapsed_all2 = e2 - s;
            RCLCPP_INFO(this->get_logger(), "cloud processing time for this cloud: %f ms", elapsed_all2.count());

            for (const auto &point : final_cloud.points)
            {
                Point position = {point.x, point.y, point.z};
                gng.update(position);
            }


            // auto publisher_msg = visualization_msgs::msg::Marker();
            // publisher_msg.header.frame_id = "map";
            // publisher_msg.header.stamp = this->now();
            // publisher_msg.ns = "gng_nodes";
            // publisher_msg.id = 0;
            // publisher_msg.type = visualization_msgs::msg::Marker::POINTS;
            // publisher_msg.action = visualization_msgs::msg::Marker::ADD;
            // publisher_msg.scale.x = 0.1;
            // publisher_msg.scale.y = 0.1;
            // publisher_msg.scale.z = 0.1;
            // // Just publish the first node for demonstration
            // publisher_msg.points.reserve(gng.getNodes().size());
            // for (auto &nodeID : gng.getNodes())
            // {
            //     geometry_msgs::msg::Point p;
            //     p.x = nodeID.second.position.x;
            //     p.y = nodeID.second.position.y;
            //     p.z = nodeID.second.position.z;
            //     publisher_msg.points.emplace_back(p);
            //     // geometry_msgs::msg::Quaternion q;
            //     // q.x = 0.0;
            //     // q.y = 0.0;
            //     // q.z = 0.0;
            //     // q.w = 1.0;
            //     // std_msgs::msg::ColorRGBA color;
            //     // color.r = nodeID.second.color == 1 ? 1.0 : 0.0;
            //     // color.g = nodeID.second.color == 1 ? 0.0 : 1.0;
            //     // color.b = nodeID.second.color == 1 ? 0.0 : 1.0;
            //     // color.a = 1.0;
            //     // publisher_msg.colors.emplace_back(color);
            // }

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

            // int counter = 0;
            // for (int i = -20; i <= 20; i += 2)
            // {
            //     counter++;
            //     auto marker = visualization_msgs::msg::Marker();
            //     marker.header.frame_id = "map";
            //     marker.header.stamp = this->now();
            //     marker.ns = "lines";
            //     marker.id = counter;
            //     marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
            //     marker.action = visualization_msgs::msg::Marker::ADD;
            //     marker.color.r = 0.0;
            //     marker.color.g = 1.0;
            //     marker.color.b = 0.0;
            //     marker.color.a = 1.0;
            //     marker.scale.x = 0.05;
            //     geometry_msgs::msg::Point point_1;
            //     point_1.x = -30.0;
            //     point_1.y = i;
            //     point_1.z = 0.0;
            //     geometry_msgs::msg::Point point_2;
            //     point_2.x = 30.0;
            //     point_2.y = i;
            //     point_2.z = 0.0;
            //     marker.points.push_back(point_1);
            //     marker.points.push_back(point_2);
            //     publisher_msg.markers.emplace_back(marker);
            // }
            // for (int i = -30; i <= 30; i += 2)
            // {
            //     counter++;
            //     auto marker = visualization_msgs::msg::Marker();
            //     marker.header.frame_id = "map";
            //     marker.header.stamp = this->now();
            //     marker.ns = "lines";
            //     marker.id = counter;
            //     marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
            //     marker.action = visualization_msgs::msg::Marker::ADD;
            //     marker.color.r = 0.0;
            //     marker.color.g = 1.0;
            //     marker.color.b = 0.0;
            //     marker.color.a = 1.0;
            //     marker.scale.x = 0.05;
            //     geometry_msgs::msg::Point point_1;
            //     point_1.x = i;
            //     point_1.y = -20.0;
            //     point_1.z = 0.0;
            //     geometry_msgs::msg::Point point_2;
            //     point_2.x = i;
            //     point_2.y = 20.0;
            //     point_2.z = 0.0;
            //     marker.points.push_back(point_1);
            //     marker.points.push_back(point_2);
            //     publisher_msg.markers.emplace_back(marker);
            // }
            // {
            //     counter++;
            //     auto marker = visualization_msgs::msg::Marker();
            //     marker.header.frame_id = "map";
            //     marker.header.stamp = this->now();
            //     marker.ns = "lines";
            //     marker.id = counter;
            //     marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
            //     marker.action = visualization_msgs::msg::Marker::ADD;
            //     marker.color.r = 0.0;
            //     marker.color.g = 1.0;
            //     marker.color.b = 0.0;
            //     marker.color.a = 1.0;
            //     marker.scale.x = 0.05;
            //     geometry_msgs::msg::Point point_1;
            //     point_1.x = 0.0;
            //     point_1.y = 0.0;
            //     point_1.z = -5.0;
            //     geometry_msgs::msg::Point point_2;
            //     point_2.x = 0.0;
            //     point_2.y = 0.0;
            //     point_2.z = 5.0;
            //     marker.points.push_back(point_1);
            //     marker.points.push_back(point_2);
            //     publisher_msg.markers.emplace_back(marker);
            // }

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