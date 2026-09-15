#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <Eigen/Dense>
#include <vector>
#include <array>
#include <cmath>
#include <algorithm>
#include <limits>
#include <numeric>
#include <functional>
#include <unordered_map>

/*
Universidade Federal de Minas Gerais (UFMG) - 2025
Laboratório CORO
Instituto Tecnologico Vale (ITV)

Contact:
Enio Moreira Silva Júnior, <eniomoreirasilva@gmail.com>

Node: Closest Obstacle Detector
Description: Simplified detector for 2D LaserScan data
             Converts scan to points, clusters with HDBSCAN*, finds closest obstacle
Input: sensor_msgs/msg/LaserScan
Output: geometry_msgs/msg/Point (closest obstacle)
*/

// =============================================================================
// HDBSCAN* (Hierarchical DBSCAN) — self-contained, dependency-free.
//
// Operates on a precomputed symmetric distance matrix. Cluster extraction uses
// Excess of Mass (EOM). Validated against scikit-learn 1.8's HDBSCAN
// (cluster_selection_method="eom"): identical partitions on well-separated
// scenes, matching noise handling, and matching single-cluster fringe trimming.
//
// Why HDBSCAN instead of DBSCAN here: laser returns are dense for near objects
// and sparse for far ones, so a single global eps is a poor fit. HDBSCAN adapts
// the density threshold per region and removes the eps parameter entirely,
// replacing it with min_cluster_size (the smallest group that counts as an
// obstacle) and min_samples (density-estimation neighborhood).
//
// Complexity: O(n^2) time and memory in the number of valid scan points, which
// is fine for a single 2D scan (hundreds to ~1-2k points per callback).
//
// References: Campello, Moulavi & Sander (2013); McInnes, Healy & Astels (2017).
// =============================================================================
class HDBSCAN {
public:
    // min_cluster_size : smallest number of points that counts as a cluster.
    // min_samples      : neighborhood size for the core distance (includes the
    //                    point itself). If <= 0, defaults to min_cluster_size.
    // allow_single_cluster : if true, a scene containing a single obstacle may
    //                    be reported as one cluster instead of discarded as
    //                    noise (recommended for a safety-relevant detector).
    HDBSCAN(int min_cluster_size, int min_samples, bool allow_single_cluster = true)
        : min_cluster_size_(std::max(2, min_cluster_size)),
          min_samples_(min_samples > 0 ? min_samples : std::max(2, min_cluster_size)),
          allow_single_cluster_(allow_single_cluster) {}

    // dist: symmetric n x n distance matrix (dist[i][i] == 0).
    // Returns a label per point: -1 == noise, >= 0 == cluster id.
    std::vector<int> fit(const std::vector<std::vector<double>>& dist) const {
        const int n = static_cast<int>(dist.size());
        std::vector<int> labels(n, -1);
        if (n < 2) return labels;

        // 1) Core distances: distance to the (min_samples)-th nearest neighbor,
        //    counting the point itself (index min_samples-1 of the sorted row).
        const int k = std::min(min_samples_, n) - 1;
        std::vector<double> core(n);
        for (int i = 0; i < n; ++i) {
            std::vector<double> row = dist[i];
            std::nth_element(row.begin(), row.begin() + k, row.end());
            core[i] = row[k];
        }

        // 2) Minimum spanning tree over mutual reachability distances (Prim, O(n^2)).
        std::vector<char> in_tree(n, 0);
        std::vector<double> min_w(n, std::numeric_limits<double>::infinity());
        std::vector<int> min_from(n, -1);
        min_w[0] = 0.0;
        std::vector<std::array<double, 3>> mst;  // {weight, u, v}
        mst.reserve(n - 1);
        for (int it = 0; it < n; ++it) {
            int u = -1;
            double best = std::numeric_limits<double>::infinity();
            for (int v = 0; v < n; ++v)
                if (!in_tree[v] && min_w[v] < best) { best = min_w[v]; u = v; }
            if (u == -1) break;
            in_tree[u] = 1;
            if (min_from[u] != -1)
                mst.push_back({min_w[u], static_cast<double>(min_from[u]), static_cast<double>(u)});
            for (int v = 0; v < n; ++v) {
                if (in_tree[v]) continue;
                double mreach = std::max(std::max(core[u], core[v]), dist[u][v]);
                if (mreach < min_w[v]) { min_w[v] = mreach; min_from[v] = u; }
            }
        }

        // 3) Single-linkage hierarchy from the MST (union-find dendrogram).
        std::sort(mst.begin(), mst.end(),
                  [](const std::array<double, 3>& a, const std::array<double, 3>& b) {
                      return a[0] < b[0];
                  });
        std::vector<int> uf_parent(n);
        std::iota(uf_parent.begin(), uf_parent.end(), 0);
        std::vector<int> uf_size(n, 1);
        std::vector<int> current_node(n);
        std::iota(current_node.begin(), current_node.end(), 0);
        std::function<int(int)> find = [&](int x) {
            while (uf_parent[x] != x) { uf_parent[x] = uf_parent[uf_parent[x]]; x = uf_parent[x]; }
            return x;
        };
        struct HNode { int left, right, size; double dist; };
        std::vector<HNode> hier(std::max(0, n - 1));
        int next_node = n;
        for (const auto& e : mst) {
            int a = static_cast<int>(e[1]);
            int b = static_cast<int>(e[2]);
            int ra = find(a), rb = find(b);
            int new_id = next_node++;
            int sz = uf_size[ra] + uf_size[rb];
            hier[new_id - n] = {current_node[ra], current_node[rb], sz, e[0]};
            uf_parent[ra] = rb;
            uf_size[rb] = sz;
            current_node[rb] = new_id;
        }
        const int root = next_node - 1;          // 2n-2
        const int total_nodes = next_node;       // 2n-1

        auto bfs = [&](int start) {
            std::vector<int> order;
            std::vector<int> frontier(1, start);
            while (!frontier.empty()) {
                std::vector<int> nxt;
                for (int x : frontier) {
                    order.push_back(x);
                    if (x >= n) {
                        nxt.push_back(hier[x - n].left);
                        nxt.push_back(hier[x - n].right);
                    }
                }
                frontier.swap(nxt);
            }
            return order;
        };

        // 4) Condense the tree: clusters must have >= min_cluster_size points.
        struct CondEdge { int parent; int child; double lambda; int child_size; };
        std::vector<CondEdge> cond;
        std::unordered_map<int, int> relabel;
        relabel[root] = n;                 // condensed cluster labels start at n
        int next_label = n + 1;
        std::vector<char> ignore(total_nodes, 0);
        const double INF = std::numeric_limits<double>::infinity();

        for (int node : bfs(root)) {
            if (ignore[node] || node < n) continue;
            const HNode& h = hier[node - n];
            double lambda_value = (h.dist > 0.0) ? 1.0 / h.dist : INF;
            int left = h.left, right = h.right;
            int lc = (left  >= n) ? hier[left  - n].size : 1;
            int rc = (right >= n) ? hier[right - n].size : 1;

            if (lc >= min_cluster_size_ && rc >= min_cluster_size_) {
                relabel[left]  = next_label++;
                cond.push_back({relabel[node], relabel[left],  lambda_value, lc});
                relabel[right] = next_label++;
                cond.push_back({relabel[node], relabel[right], lambda_value, rc});
            } else if (lc < min_cluster_size_ && rc < min_cluster_size_) {
                for (int s : bfs(left))  { if (s < n) cond.push_back({relabel[node], s, lambda_value, 1}); ignore[s] = 1; }
                for (int s : bfs(right)) { if (s < n) cond.push_back({relabel[node], s, lambda_value, 1}); ignore[s] = 1; }
            } else if (lc < min_cluster_size_) {
                relabel[right] = relabel[node];
                for (int s : bfs(left))  { if (s < n) cond.push_back({relabel[node], s, lambda_value, 1}); ignore[s] = 1; }
            } else {
                relabel[left] = relabel[node];
                for (int s : bfs(right)) { if (s < n) cond.push_back({relabel[node], s, lambda_value, 1}); ignore[s] = 1; }
            }
        }

        if (cond.empty()) return labels;  // nothing formed a cluster -> all noise

        // 5) Stability of each cluster.
        std::unordered_map<int, double> births;
        for (const auto& e : cond) {
            auto it = births.find(e.child);
            if (it == births.end()) births[e.child] = e.lambda;
            else it->second = std::min(it->second, e.lambda);
        }
        births[n] = 0.0;  // root born at lambda 0
        std::unordered_map<int, double> stability;
        for (const auto& e : cond) stability[e.parent];  // ensure key exists
        for (const auto& e : cond) {
            double birth = births.count(e.parent) ? births[e.parent] : 0.0;
            stability[e.parent] += (e.lambda - birth) * e.child_size;
        }

        // 6) Excess-of-mass cluster selection.
        std::unordered_map<int, std::vector<int>> cluster_children;  // cluster-only edges
        std::unordered_map<int, int> cluster_parent;
        for (const auto& e : cond) {
            if (e.child_size > 1) {
                cluster_children[e.parent].push_back(e.child);
                cluster_parent[e.child] = e.parent;
            }
        }
        std::vector<int> node_list;
        node_list.reserve(stability.size());
        for (const auto& kv : stability) node_list.push_back(kv.first);
        std::sort(node_list.begin(), node_list.end(), std::greater<int>());  // deepest first

        std::unordered_map<int, char> is_cluster;
        for (int c : node_list) is_cluster[c] = 1;

        // The root may only be reported as a cluster when explicitly allowed and
        // it actually holds enough points.
        bool root_eligible = allow_single_cluster_ && (n >= min_cluster_size_);
        if (!root_eligible) is_cluster[n] = 0;

        auto bfs_clusters = [&](int start) {
            std::vector<int> order;
            std::vector<int> frontier(1, start);
            while (!frontier.empty()) {
                std::vector<int> nxt;
                for (int x : frontier) {
                    order.push_back(x);
                    auto it = cluster_children.find(x);
                    if (it != cluster_children.end())
                        for (int c : it->second) nxt.push_back(c);
                }
                frontier.swap(nxt);
            }
            return order;
        };

        for (int node : node_list) {
            if (node == n && !root_eligible) continue;
            double sub = 0.0;
            auto it = cluster_children.find(node);
            if (it != cluster_children.end())
                for (int ch : it->second) sub += stability[ch];
            if (sub > stability[node]) {
                is_cluster[node] = 0;
                stability[node] = sub;
            } else {
                for (int s : bfs_clusters(node))
                    if (s != node) is_cluster[s] = 0;
            }
        }

        // 7) Assign labels: each point takes the nearest selected ancestor cluster.
        std::vector<int> point_parent(n, -1);
        std::vector<double> point_lambda(n, 0.0);
        for (const auto& e : cond)
            if (e.child < n) { point_parent[e.child] = e.parent; point_lambda[e.child] = e.lambda; }

        // For the degenerate "single cluster == root" case (only reachable when
        // allow_single_cluster is set), HDBSCAN trims the sparse fringe to noise:
        // a point is kept only if it survives at least as long as the densest
        // fringe of the root. threshold = max lambda among edges leaving the root.
        double root_threshold = 0.0;
        for (const auto& e : cond)
            if (e.parent == n) root_threshold = std::max(root_threshold, e.lambda);

        std::vector<int> selected;
        for (const auto& kv : is_cluster) if (kv.second) selected.push_back(kv.first);
        std::sort(selected.begin(), selected.end());
        std::unordered_map<int, int> label_map;
        for (size_t i = 0; i < selected.size(); ++i) label_map[selected[i]] = static_cast<int>(i);

        const bool single_root = (selected.size() == 1 && !selected.empty() && selected[0] == n);

        for (int p = 0; p < n; ++p) {
            int c = point_parent[p];
            while (c != -1 && !is_cluster[c]) {
                auto it = cluster_parent.find(c);
                c = (it == cluster_parent.end()) ? -1 : it->second;
            }
            if (c == -1 || !is_cluster[c]) { labels[p] = -1; continue; }
            if (single_root && point_lambda[p] < root_threshold) { labels[p] = -1; continue; }
            labels[p] = label_map[c];
        }
        return labels;
    }

private:
    int  min_cluster_size_;
    int  min_samples_;
    bool allow_single_cluster_;
};

using namespace std::chrono_literals;

class LaserScanObstacleDetector : public rclcpp::Node {
public:
    LaserScanObstacleDetector() : Node("closest_obstacle_detector") {
        loadParameters();
        setupROS();

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        const int effective_min_samples = (min_samples_ > 0) ? min_samples_ : min_cluster_size_;

        RCLCPP_INFO(get_logger(), "LaserScan Obstacle Detector Node Started (HDBSCAN)");
        RCLCPP_INFO(get_logger(), "  HDBSCAN min_cluster_size: %d", min_cluster_size_);
        RCLCPP_INFO(get_logger(), "  HDBSCAN min_samples: %d", effective_min_samples);
        RCLCPP_INFO(get_logger(), "  HDBSCAN allow_single_cluster: %s",
            allow_single_cluster_ ? "true" : "false");
        RCLCPP_INFO(get_logger(), "  Max range: %.2f m", max_range_);
    }

private:
    // Parameters
    std::string input_topic_;
    std::string output_topic_;
    std::string visualization_topic_;
    std::string laser_frame_;
    std::string world_frame_;
    int min_cluster_size_;          // HDBSCAN minimum points to form a cluster
    int min_samples_;               // HDBSCAN core-distance neighborhood (0 => = min_cluster_size)
    bool allow_single_cluster_;     // HDBSCAN: allow the whole scene to be one cluster
    double max_range_;              // Maximum laser range to consider
    double min_range_;              // Minimum laser range to consider
    bool publish_markers_;

    // ROS interfaces
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr obstacle_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

    void loadParameters() {
        input_topic_ = declare_parameter<std::string>("input_topic", "/scan");
        output_topic_ = declare_parameter<std::string>("output_topic", "closest_obstacle");
        visualization_topic_ = declare_parameter<std::string>("visualization_topic", "/obstacle_clusters");
        laser_frame_ = declare_parameter<std::string>("laser_frame", "base_scan");
        world_frame_ = declare_parameter<std::string>("world_frame", "odom");

        // HDBSCAN parameters (replaces DBSCAN's eps / min_points):
        //   min_cluster_size  : smallest group of returns that counts as an obstacle
        //   min_samples       : density-estimation neighborhood; 0 => min_cluster_size.
        //                       Larger values are more conservative (more points
        //                       labelled as noise), smaller values more permissive.
        //   allow_single_cluster : keep true so a lone obstacle is still detected
        //                       instead of being discarded as noise.
        min_cluster_size_ = declare_parameter<int>("min_cluster_size", 5);
        min_samples_ = declare_parameter<int>("min_samples", 0);
        allow_single_cluster_ = declare_parameter<bool>("allow_single_cluster", true);

        max_range_ = declare_parameter<double>("max_range", 10.0);
        min_range_ = declare_parameter<double>("min_range", 0.1);
        publish_markers_ = declare_parameter<bool>("publish_markers", true);
    }

    void setupROS() {
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            input_topic_, rclcpp::SensorDataQoS(),
            std::bind(&LaserScanObstacleDetector::scanCallback, this, std::placeholders::_1));

        obstacle_pub_ = create_publisher<geometry_msgs::msg::Point>(output_topic_, 10);
        marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(visualization_topic_, 10);
    }

    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        // Convert LaserScan to 2D points
        std::vector<Eigen::Vector2d> points;
        laserScanToPoints(msg, points);

        if (points.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "No valid points in laser scan");
            return;
        }

        // Perform HDBSCAN clustering
        std::vector<std::vector<Eigen::Vector2d>> clusters = hdbscanClustering(points);

        if (clusters.empty()) {
            RCLCPP_DEBUG(get_logger(), "No clusters found");
            return;
        }

        // Find closest cluster centroid
        int closest_cluster_idx = -1;
        double min_distance = std::numeric_limits<double>::max();
        Eigen::Vector2d closest_point;

        for (size_t i = 0; i < clusters.size(); ++i) {
            // Compute cluster centroid
            Eigen::Vector2d centroid(0, 0);
            for (const auto& p : clusters[i]) {
                centroid += p;
            }
            centroid /= clusters[i].size();

            // Distance from origin (robot position in laser frame)
            double dist = centroid.norm();

            if (dist < min_distance) {
                min_distance = dist;
                closest_cluster_idx = i;
                closest_point = centroid;
            }
        }

        // Transform to world frame and publish
        if (closest_cluster_idx >= 0) {
            geometry_msgs::msg::Point obstacle_world;
            if (transformToWorldFrame(closest_point, msg->header, obstacle_world)) {
                obstacle_pub_->publish(obstacle_world);

                RCLCPP_DEBUG(get_logger(), "Closest obstacle at (%.2f, %.2f) local, distance: %.2f m",
                    closest_point.x(), closest_point.y(), min_distance);
            }
        }

        // Publish visualization markers
        if (publish_markers_) {
            publishClusterMarkers(clusters, closest_cluster_idx, msg->header);
        }
    }

    void laserScanToPoints(const sensor_msgs::msg::LaserScan::SharedPtr& scan,
                          std::vector<Eigen::Vector2d>& points) {
        float angle = scan->angle_min;

        for (size_t i = 0; i < scan->ranges.size(); ++i) {
            float range = scan->ranges[i];

            // Filter invalid ranges
            if (std::isfinite(range) &&
                range >= min_range_ &&
                range <= max_range_ &&
                range >= scan->range_min &&
                range <= scan->range_max) {

                // Convert polar to cartesian
                double x = range * std::cos(angle);
                double y = range * std::sin(angle);
                points.emplace_back(x, y);
            }

            angle += scan->angle_increment;
        }
    }

    bool transformToWorldFrame(const Eigen::Vector2d& point_local,
                              const std_msgs::msg::Header& header,
                              geometry_msgs::msg::Point& point_world) {
        try {
            // Create point in laser frame
            geometry_msgs::msg::PointStamped point_laser;
            point_laser.header = header;
            point_laser.point.x = point_local.x();
            point_laser.point.y = point_local.y();
            point_laser.point.z = 0.0;

            // Transform to world frame
            auto point_transformed = tf_buffer_->transform(
                point_laser, world_frame_, tf2::durationFromSec(0.1));

            point_world = point_transformed.point;
            return true;

        } catch (tf2::TransformException& ex) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "Could not transform from %s to %s: %s",
                header.frame_id.c_str(), world_frame_.c_str(), ex.what());
            return false;
        }
    }

    // Adapter: build the distance matrix from the 2D points, run HDBSCAN, and
    // group the labelled points into clusters (noise, label -1, is dropped).
    std::vector<std::vector<Eigen::Vector2d>> hdbscanClustering(
        const std::vector<Eigen::Vector2d>& points) {

        const int n = static_cast<int>(points.size());
        std::vector<std::vector<Eigen::Vector2d>> clusters;
        if (n < 2) return clusters;

        // Pairwise Euclidean distance matrix (symmetric, zero diagonal).
        std::vector<std::vector<double>> dist(n, std::vector<double>(n, 0.0));
        for (int i = 0; i < n; ++i) {
            for (int j = i + 1; j < n; ++j) {
                double d = (points[i] - points[j]).norm();
                dist[i][j] = d;
                dist[j][i] = d;
            }
        }

        HDBSCAN clusterer(min_cluster_size_, min_samples_, allow_single_cluster_);
        std::vector<int> labels = clusterer.fit(dist);

        int num_clusters = 0;
        for (int l : labels) num_clusters = std::max(num_clusters, l + 1);
        clusters.resize(num_clusters);
        for (int i = 0; i < n; ++i) {
            if (labels[i] >= 0) {
                clusters[labels[i]].push_back(points[i]);
            }
        }

        RCLCPP_DEBUG(get_logger(), "HDBSCAN found %d clusters from %d points",
            num_clusters, n);
        return clusters;
    }

    void publishClusterMarkers(const std::vector<std::vector<Eigen::Vector2d>>& clusters,
                              int closest_cluster_idx,
                              const std_msgs::msg::Header& header) {
        visualization_msgs::msg::MarkerArray marker_array;

        // Delete old markers
        visualization_msgs::msg::Marker delete_marker;
        delete_marker.action = visualization_msgs::msg::Marker::DELETEALL;
        marker_array.markers.push_back(delete_marker);

        // Create markers for each cluster
        for (size_t i = 0; i < clusters.size(); ++i) {
            visualization_msgs::msg::Marker marker;
            marker.header = header;
            marker.ns = "laser_clusters";
            marker.id = i;
            marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
            marker.action = visualization_msgs::msg::Marker::ADD;

            for (const auto& p : clusters[i]) {
                geometry_msgs::msg::Point pt;
                pt.x = p.x();
                pt.y = p.y();
                pt.z = 0.0;
                marker.points.push_back(pt);
            }

            marker.scale.x = 0.1;
            marker.scale.y = 0.1;
            marker.scale.z = 0.1;

            // Highlight closest cluster
            if (static_cast<int>(i) == closest_cluster_idx) {
                marker.color.r = 1.0;
                marker.color.g = 0.0;
                marker.color.b = 0.0;
                marker.color.a = 1.0;
            } else {
                marker.color.r = 0.0;
                marker.color.g = 1.0;
                marker.color.b = 1.0;
                marker.color.a = 0.6;
            }

            marker_array.markers.push_back(marker);
        }

        marker_pub_->publish(marker_array);
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LaserScanObstacleDetector>());
    rclcpp::shutdown();
    return 0;
}
