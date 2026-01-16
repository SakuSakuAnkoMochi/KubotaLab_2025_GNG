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
    const double target_fps = 60.0;
    const std::chrono::duration<double> frame_duration{1.0 / target_fps};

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
            auto start_time = std::chrono::high_resolution_clock::now();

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

            // auto delete_marker = visualization_msgs::msg::Marker();
            //     delete_marker.action = visualization_msgs::msg::Marker::DELETEALL;

            //     visualization_msgs::msg::MarkerArray delete_array;
            //     delete_array.markers.push_back(delete_marker);
            //     publisher_->publish(delete_array);
            //     auto publisher_msg = visualization_msgs::msg::MarkerArray();
            //     publisher_msg.markers.reserve(gng.getNodes().size() + gng.getEdges().size());
            //     //publisher_msg.markers.reserve(gng.getNodes().size());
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
            //         marker.pose.position.x = nodeID.second.position.x;
            //         marker.pose.position.y = nodeID.second.position.y;
            //         marker.pose.position.z = nodeID.second.position.z;
            //         marker.pose.orientation.x = 0.0;
            //         marker.pose.orientation.y = 0.0;
            //         marker.pose.orientation.z = 0.0;
            //         marker.pose.orientation.w = 1.0;
            //         marker.color.r = nodeID.second.color == 1 ? 1.0 : 0.0;
            //         marker.color.g = nodeID.second.color == 1 ? 0.0 : 1.0;
            //         marker.color.b = nodeID.second.color == 1 ? 0.0 : 1.0;
            //         marker.color.a = 1.0;
            //         marker.lifetime = rclcpp::Duration::from_seconds(0.0);
            //         publisher_msg.markers.emplace_back(marker);
            //     }
            //     for (auto &edgeID : gng.getEdges())
            //     {
            //         auto edge_marker = visualization_msgs::msg::Marker();
            //         edge_marker.header.frame_id = "map";
            //         edge_marker.header.stamp = this->now();
            //         edge_marker.ns = "gng_edges";
            //         edge_marker.id = edgeID.first+gng.getNodes().size(); // ノードIDと被らないようにする
            //         edge_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
            //         edge_marker.action = visualization_msgs::msg::Marker::ADD;
            //         edge_marker.scale.x = 0.05;
            //         edge_marker.pose.orientation.w = 1.0;
            //         auto nodes = gng.getNodes();
            //         auto &node_start = nodes[edgeID.second.a];
            //         auto &node_end = nodes[edgeID.second.b];
            //         geometry_msgs::msg::Point p_start;
            //         p_start.x = node_start.position.x;
            //         p_start.y = node_start.position.y;
            //         p_start.z = node_start.position.z;
            //         geometry_msgs::msg::Point p_end;
            //         p_end.x = node_end.position.x;
            //         p_end.y = node_end.position.y;
            //         p_end.z = node_end.position.z;
            //         edge_marker.points.push_back(p_start);
            //         edge_marker.points.push_back(p_end);
            //         edge_marker.color.r = 0.0;
            //         edge_marker.color.g = 0.0;
            //         edge_marker.color.b = 1.0;
            //         edge_marker.color.a = 1.0;
            //         edge_marker.lifetime = rclcpp::Duration::from_seconds(0.0);
            //         publisher_msg.markers.emplace_back(edge_marker);
            //     }
            //     publisher_->publish(publisher_msg);

            auto marker_array = visualization_msgs::msg::MarkerArray();

            // --- ノード（点）のマーカー ---
            visualization_msgs::msg::Marker nodes_marker;
            nodes_marker.header.frame_id = "map";
            nodes_marker.ns = "gng_nodes";
            nodes_marker.id = 0; // 常に0番を上書き
            nodes_marker.type = visualization_msgs::msg::Marker::POINTS;
            nodes_marker.action = visualization_msgs::msg::Marker::ADD;
            nodes_marker.scale.x = 0.05; // 点のサイズ
            nodes_marker.scale.y = 0.05;
            nodes_marker.color.r = 1.0;
            nodes_marker.color.a = 1.0; // 赤色

            // --- エッジ（線）のマーカー ---
            visualization_msgs::msg::Marker edges_marker;
            edges_marker.header.frame_id = "map";
            edges_marker.ns = "gng_edges";
            edges_marker.id = 1; // 常に1番を上書き
            edges_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
            edges_marker.action = visualization_msgs::msg::Marker::ADD;
            edges_marker.scale.x = 0.01; // 線の太さ
            edges_marker.color.g = 1.0;
            edges_marker.color.a = 0.8; // 緑色

            // GNGのデータから座標を詰める
            for (const auto &node : gng.getNodes())
            {
                geometry_msgs::msg::Point p;
                p.x = node.second.position.x;
                p.y = node.second.position.y;
                p.z = node.second.position.z;
                nodes_marker.points.push_back(p);
            }

            for (const auto &edge : gng.getEdges())
            {
                // LINE_LISTは2点ペアで1本の線になる
                geometry_msgs::msg::Point p1, p2;
                auto nodes = gng.getNodes();
                p1.x = nodes[edge.second.a].position.x;
                p1.y = nodes[edge.second.a].position.y;
                p1.z = nodes[edge.second.a].position.z;
                p2.x = nodes[edge.second.b].position.x;
                p2.y = nodes[edge.second.b].position.y;
                p2.z = nodes[edge.second.b].position.z;
                edges_marker.points.push_back(p1);
                edges_marker.points.push_back(p2);
            }

            marker_array.markers.push_back(nodes_marker);
            marker_array.markers.push_back(edges_marker);

            publisher_->publish(marker_array);
            auto end_time = std::chrono::high_resolution_clock::now();
            std::chrono::duration<double> elapsed = end_time - start_time;
            RCLCPP_INFO(this->get_logger(), "Processing time for this frame: %f seconds", elapsed.count());
            if (elapsed < frame_duration)
            {
                // 残り時間を計算してスリープ
                std::this_thread::sleep_for(frame_duration - elapsed);
            }
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher_;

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