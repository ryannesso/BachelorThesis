#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <algorithm>
#include <cmath>
#include <deque>
#include <geometry_msgs/PointStamped.h>
#include <limits>
#include <obstacle_detector/Obstacles.h>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <string>
#include <tf/transform_listener.h>
#include <tracked_obstacle_msgs/TrackedCircle.h>
#include <tracked_obstacle_msgs/TrackedCircleArray.h>
#include <vector>
#include <visualization_msgs/MarkerArray.h>

struct Cluster {
  std::vector<int>   indices;
  std::vector<float> xs;
  std::vector<float> ys;
};

struct SpatialMemory {
  ros::Time last_seen;
  float x, y;
  float vx, vy;
  float radius;
  bool  updated_this_frame;
  int   id;
  int   tracker_id;
};

struct FilterTarget {
  float x1, y1;
  float x2, y2;
  float radius;
};

struct BufferedScan {
  sensor_msgs::LaserScan scan;
  ros::Time              receive_time;
};

class ScanCleaner {
public:
  ros::Publisher dynamic_mask_pub_;

  ScanCleaner() {
    ros::NodeHandle pnh("~");

    pnh.param("speed_threshold",    speed_threshold_,    0.08);
    pnh.param("radius_buffer",      radius_buffer_,      0.4);
    pnh.param("proximity_threshold",proximity_threshold_, 0.3);
    pnh.param("max_tilt_angle",     max_tilt_angle_,     0.08);
    pnh.param("gap_threshold",      gap_threshold_,      0.25);
    pnh.param("max_cluster_span",   max_cluster_span_,   1.5);
    pnh.param("dilation_rays",      dilation_rays_,      3);

    pnh.param("slam_radius_mult",         slam_radius_mult_,         3.0);
    pnh.param("slam_prediction_horizon",  slam_prediction_horizon_,  0.5);
    pnh.param("slam_extra_dilation",      slam_extra_dilation_,      5);

    pnh.param("slam_delay",              slam_delay_,               0.35);

    scan_sub_      = nh_.subscribe("/scan",      1, &ScanCleaner::scanCallback,      this);
    obstacles_sub_ = nh_.subscribe("/obstacles", 1, &ScanCleaner::obstaclesCallback, this);

    filtered_pub_   = nh_.advertise<sensor_msgs::LaserScan>("/scan_cleaned", 1);
    slam_pub_       = nh_.advertise<sensor_msgs::LaserScan>("/scan_for_slam", 1);
    viz_pub_        = nh_.advertise<visualization_msgs::MarkerArray>("/scan_cleaner_viz", 1);
    tracked_pub_    = nh_.advertise<tracked_obstacle_msgs::TrackedCircleArray>("/obstacles_tracked", 1);
    dynamic_mask_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/dynamic_mask", 1);

    has_obstacles_     = false;
    memory_id_counter_ = 1000;
  }

private:
  ros::NodeHandle nh_;
  ros::Subscriber scan_sub_;
  ros::Subscriber obstacles_sub_;
  ros::Publisher  filtered_pub_;
  ros::Publisher  slam_pub_;
  ros::Publisher  viz_pub_;
  ros::Publisher  tracked_pub_;
  tf::TransformListener tf_listener_;

  double speed_threshold_;
  double radius_buffer_;
  double proximity_threshold_;
  double max_tilt_angle_;
  double gap_threshold_;
  double max_cluster_span_;
  int    dilation_rays_;

  double slam_radius_mult_;
  double slam_prediction_horizon_;
  int    slam_extra_dilation_;

  double slam_delay_;
  std::deque<BufferedScan> slam_buffer_;

  obstacle_detector::Obstacles       latest_obs_msg_;
  std::vector<SpatialMemory>         memories_;
  int                                memory_id_counter_;
  bool                               has_obstacles_;

  float distToSegment(float px, float py,
                      float x1, float y1, float x2, float y2) {
    float l2 = (x1-x2)*(x1-x2) + (y1-y2)*(y1-y2);
    if (l2 == 0.0f) return std::hypot(px-x1, py-y1);
    float t = std::max(0.0f, std::min(1.0f,
        ((px-x1)*(x2-x1) + (py-y1)*(y2-y1)) / l2));
    return std::hypot(px - (x1 + t*(x2-x1)), py - (y1 + t*(y2-y1)));
  }

  void applyFilter(sensor_msgs::LaserScan &scan_out,
                   const sensor_msgs::LaserScan &scan_in,
                   const std::vector<FilterTarget> &targets,
                   float radius_multiplier,
                   int extra_dilation) {

    float clear_val = std::numeric_limits<float>::infinity();
    int total_dilation = dilation_rays_ + extra_dilation;

    if (targets.empty()) return;

    std::vector<Cluster> clusters;
    Cluster current;
    float prev_x = 0, prev_y = 0;
    bool  prev_valid = false;

    auto finishCluster = [&]() {
      if (!current.indices.empty()) {
        clusters.push_back(current);
        current.indices.clear();
        current.xs.clear();
        current.ys.clear();
      }
    };

    for (size_t i = 0; i < scan_in.ranges.size(); ++i) {
      float r = scan_out.ranges[i];
      if (std::isnan(r) || std::isinf(r) ||
          r < scan_in.range_min || r > scan_in.range_max) {
        finishCluster();
        prev_valid = false;
        continue;
      }

      float angle = scan_in.angle_min + (float)i * scan_in.angle_increment;
      float x = r * cosf(angle);
      float y = r * sinf(angle);

      float adaptive_gap = (float)gap_threshold_ +
                           r * std::abs(scan_in.angle_increment) * 1.5f;
      if (prev_valid && std::hypot(x - prev_x, y - prev_y) > adaptive_gap)
        finishCluster();

      current.indices.push_back((int)i);
      current.xs.push_back(x);
      current.ys.push_back(y);
      prev_x = x;
      prev_y = y;
      prev_valid = true;
    }
    finishCluster();

    std::vector<bool> global_delete_mask(scan_out.ranges.size(), false);

    for (const auto &cluster : clusters) {
      float min_x = cluster.xs[0], max_x = cluster.xs[0];
      float min_y = cluster.ys[0], max_y = cluster.ys[0];
      std::vector<bool> local_mask(cluster.xs.size(), false);
      bool has_dynamic_points = false;

      for (size_t i = 0; i < cluster.xs.size(); ++i) {
        min_x = std::min(min_x, cluster.xs[i]);
        max_x = std::max(max_x, cluster.xs[i]);
        min_y = std::min(min_y, cluster.ys[i]);
        max_y = std::max(max_y, cluster.ys[i]);

        for (const auto &t : targets) {
          float dist = distToSegment(cluster.xs[i], cluster.ys[i],
                                     t.x1, t.y1, t.x2, t.y2);
          float effective_r = t.radius * radius_multiplier + (float)radius_buffer_;
          if (dist < effective_r) {
            local_mask[i]     = true;
            has_dynamic_points = true;
            break;
          }
        }
      }

      if (!has_dynamic_points) continue;

      float cluster_span   = std::max(max_x - min_x, max_y - min_y);
      bool  is_huge_cluster = (cluster_span > (float)max_cluster_span_);

      if (is_huge_cluster) {
        for (size_t i = 0; i < cluster.xs.size(); ++i) {
          if (local_mask[i]) {
            int start_idx = std::max(0, (int)i - total_dilation);
            int end_idx   = std::min((int)cluster.xs.size()-1, (int)i + total_dilation);
            for (int j = start_idx; j <= end_idx; ++j)
              global_delete_mask[cluster.indices[j]] = true;
          }
        }
      } else {
        for (int idx : cluster.indices)
          global_delete_mask[idx] = true;
      }
    }

    for (size_t i = 0; i < scan_out.ranges.size(); ++i) {
      if (global_delete_mask[i])
        scan_out.ranges[i] = clear_val;
    }
  }

  std::vector<FilterTarget> buildTargets(
      const sensor_msgs::LaserScan::ConstPtr &scan_in,
      const std::string &laser_frame,
      const std::string &obs_frame,
      ros::Time scan_time,
      double dt_msg,
      float radius_scale,
      float prediction_sec,
      std::vector<std::pair<float,float>> *out_dynamic_points = nullptr)
  {
    std::vector<FilterTarget> targets;

    for (const auto &circle : latest_obs_msg_.circles) {
      float vx = std::isnan(circle.velocity.x) ? 0.0f : (float)circle.velocity.x;
      float vy = std::isnan(circle.velocity.y) ? 0.0f : (float)circle.velocity.y;
      float r  = std::isnan(circle.radius)     ? 0.3f : (float)circle.radius;
      float cx = (float)circle.center.x;
      float cy = (float)circle.center.y;
      float speed    = std::hypot(vx, vy);
      bool  is_moving = (speed > (float)speed_threshold_);

      SpatialMemory *best_match = nullptr;
      float          best_dist  = -1.f;

      for (auto &m : memories_) {
        if (m.updated_this_frame) continue;
        double dt_mem = std::max(0.0, (scan_time - m.last_seen).toSec());
        float gx = m.x + m.vx*(float)dt_mem;
        float gy = m.y + m.vy*(float)dt_mem;
        float dist_sq = std::min(
            std::pow(cx - m.x, 2) + std::pow(cy - m.y, 2),
            std::pow(cx - gx, 2) + std::pow(cy - gy, 2));
        float match_limit = (float)proximity_threshold_ + r + m.radius;
        if (dist_sq < match_limit * match_limit) {
          if (best_match == nullptr || dist_sq < best_dist) {
            best_match = &m;
            best_dist  = dist_sq;
          }
        }
      }

      if (best_match != nullptr || is_moving) {
        if (best_match != nullptr) {
          best_match->last_seen          = scan_time;
          best_match->x                  = cx;
          best_match->y                  = cy;
          best_match->vx                 = vx;
          best_match->vy                 = vy;
          best_match->radius             = r;
          best_match->tracker_id         = circle.id;
          best_match->updated_this_frame = true;
        } else {
          SpatialMemory nm;
          nm.last_seen          = scan_time;
          nm.x                  = cx;
          nm.y                  = cy;
          nm.vx                 = vx;
          nm.vy                 = vy;
          nm.radius             = r;
          nm.updated_this_frame = true;
          nm.id                 = memory_id_counter_++;
          nm.tracker_id         = circle.id;
          memories_.push_back(nm);
          best_match = &memories_.back();
        }

        float effective_radius = r + std::min(speed * 0.3f, 0.4f);

        effective_radius *= radius_scale;

        geometry_msgs::Point p_start = circle.center;
        geometry_msgs::Point p_end   = circle.center;
        if (is_moving) {
          float forward_time = (float)dt_msg + 0.15f + prediction_sec;
          p_end.x += vx * forward_time;
          p_end.y += vy * forward_time;
        }

        float x1, y1, x2, y2;
        if (transformPointToLaser(p_start, obs_frame, laser_frame, scan_time, x1, y1) &&
            transformPointToLaser(p_end,   obs_frame, laser_frame, scan_time, x2, y2)) {
          targets.push_back({x1, y1, x2, y2, effective_radius});
          if (out_dynamic_points) {
            out_dynamic_points->emplace_back(x1, y1);
            if (is_moving) out_dynamic_points->emplace_back(x2, y2);
          }
        }
      }
    }

    return targets;
  }

  void obstaclesCallback(const obstacle_detector::Obstacles::ConstPtr &msg) {
    latest_obs_msg_ = *msg;
    has_obstacles_  = true;
  }

  void scanCallback(const sensor_msgs::LaserScan::ConstPtr &scan_in) {
    if (!has_obstacles_) {
      filtered_pub_.publish(scan_in);

      slam_pub_.publish(scan_in);
      return;
    }

    ros::Time   scan_time   = scan_in->header.stamp;
    std::string laser_frame = scan_in->header.frame_id;
    std::string obs_frame   = latest_obs_msg_.header.frame_id;

    double dt_msg = std::max(0.0,
        std::min((scan_time - latest_obs_msg_.header.stamp).toSec(), 0.5));

    for (auto &m : memories_)
      m.updated_this_frame = false;

    std::vector<std::pair<float,float>> dynamic_points;
    std::vector<FilterTarget> costmap_targets = buildTargets(
        scan_in, laser_frame, obs_frame, scan_time, dt_msg,
      1.0f,
      0.0f,
        &dynamic_points);

    for (auto it = memories_.begin(); it != memories_.end(); ) {
      if (!it->updated_this_frame) {
        it = memories_.erase(it);
        continue;
      }
      ++it;
    }

    sensor_msgs::LaserScan scan_out = *scan_in;
    applyFilter(scan_out, *scan_in, costmap_targets, 1.0f, 0);
    filtered_pub_.publish(scan_out);

    std::vector<FilterTarget> slam_targets = buildSlamTargets(
        scan_in, laser_frame, obs_frame, scan_time, dt_msg);

    sensor_msgs::LaserScan scan_slam = *scan_in;
    applyFilter(scan_slam, *scan_in, slam_targets,
                (float)slam_radius_mult_, slam_extra_dilation_);

    BufferedScan bs;
    bs.scan = scan_slam;
    bs.receive_time = ros::Time::now();
    slam_buffer_.push_back(bs);

    flushSlamBuffer();

    publishTrackedObstacles(scan_time, obs_frame);
    publishVisualization(costmap_targets, memories_, laser_frame, obs_frame, scan_time);
    publishDynamicMask(dynamic_points, scan_in, laser_frame, scan_time);
  }

  std::vector<FilterTarget> buildSlamTargets(
      const sensor_msgs::LaserScan::ConstPtr &scan_in,
      const std::string &laser_frame,
      const std::string &obs_frame,
      ros::Time scan_time,
      double dt_msg)
  {
    std::vector<FilterTarget> targets;

    for (const auto &m : memories_) {
      float speed = std::hypot(m.vx, m.vy);
      bool is_moving = (speed > (float)speed_threshold_);

      float effective_radius = m.radius + std::min(speed * 0.3f, 0.4f);

      geometry_msgs::Point p_start;
      p_start.x = m.x;
      p_start.y = m.y;
      p_start.z = 0;

      geometry_msgs::Point p_end = p_start;
      if (is_moving) {

        float forward_time = (float)dt_msg + 0.15f + (float)slam_prediction_horizon_;
        p_end.x += m.vx * forward_time;
        p_end.y += m.vy * forward_time;
      }

      float x1, y1, x2, y2;
      if (transformPointToLaser(p_start, obs_frame, laser_frame, scan_time, x1, y1) &&
          transformPointToLaser(p_end,   obs_frame, laser_frame, scan_time, x2, y2)) {
        targets.push_back({x1, y1, x2, y2, effective_radius});
      }
    }

    return targets;
  }

  void flushSlamBuffer() {
    ros::Time now = ros::Time::now();
    ros::Duration delay(slam_delay_);

    while (!slam_buffer_.empty()) {
      BufferedScan &front = slam_buffer_.front();
      if ((now - front.receive_time) < delay)
        break;

      if (has_obstacles_) {
        std::string laser_frame = front.scan.header.frame_id;
        std::string obs_frame   = latest_obs_msg_.header.frame_id;
        ros::Time   scan_time   = front.scan.header.stamp;

        std::vector<FilterTarget> current_targets;
        for (const auto &m : memories_) {

          double dt = std::max(0.0, (scan_time - m.last_seen).toSec());
          float ex = m.x + m.vx * (float)std::max(0.0, std::min(dt, 2.0));
          float ey = m.y + m.vy * (float)std::max(0.0, std::min(dt, 2.0));

          float speed = std::hypot(m.vx, m.vy);
          float r = m.radius + std::min(speed * 0.3f, 0.4f) + 0.15f;

          geometry_msgs::Point p;
          p.x = ex; p.y = ey; p.z = 0;

          geometry_msgs::Point p_end = p;
          if (speed > (float)speed_threshold_) {
            p_end.x += m.vx * (float)slam_prediction_horizon_;
            p_end.y += m.vy * (float)slam_prediction_horizon_;
          }

          float x1, y1, x2, y2;
          if (transformPointToLaser(p, obs_frame, laser_frame, scan_time, x1, y1) &&
              transformPointToLaser(p_end, obs_frame, laser_frame, scan_time, x2, y2)) {
            current_targets.push_back({x1, y1, x2, y2, r});
          }
        }

        applyFilter(front.scan, front.scan, current_targets,
                    (float)slam_radius_mult_, slam_extra_dilation_);
      }

      slam_pub_.publish(front.scan);
      slam_buffer_.pop_front();
    }
  }

  void publishDynamicMask(const std::vector<std::pair<float,float>> &points,
                          const sensor_msgs::LaserScan::ConstPtr &scan_in,
                          const std::string &frame, const ros::Time &stamp) {
    if (points.empty()) return;
    sensor_msgs::PointCloud2 cloud;
    cloud.header.stamp   = stamp;
    cloud.header.frame_id = frame;
    cloud.height = 1;
    cloud.width  = points.size();
    cloud.is_dense     = false;
    cloud.is_bigendian = false;
    cloud.fields.resize(3);
    for (int i = 0; i < 3; ++i) {
      cloud.fields[i].datatype = sensor_msgs::PointField::FLOAT32;
      cloud.fields[i].count    = 1;
      cloud.fields[i].offset   = i * 4;
    }
    cloud.fields[0].name = "x";
    cloud.fields[1].name = "y";
    cloud.fields[2].name = "z";
    cloud.point_step = 12;
    cloud.row_step   = cloud.point_step * cloud.width;
    cloud.data.resize(cloud.row_step);
    for (size_t i = 0; i < points.size(); ++i) {
      float x = points[i].first, y = points[i].second, z = 0.0f;
      memcpy(&cloud.data[i*12+0], &x, 4);
      memcpy(&cloud.data[i*12+4], &y, 4);
      memcpy(&cloud.data[i*12+8], &z, 4);
    }
    dynamic_mask_pub_.publish(cloud);
  }

  void publishTrackedObstacles(const ros::Time &stamp, const std::string &frame) {
    tracked_obstacle_msgs::TrackedCircleArray msg;
    msg.header.stamp    = stamp;
    msg.header.frame_id = frame;

    for (const auto &m : memories_) {
      double elapsed  = 0.0;

      tracked_obstacle_msgs::TrackedCircle tc;
      tc.center.x      = m.x + m.vx * (float)elapsed;
      tc.center.y      = m.y + m.vy * (float)elapsed;
      tc.center.z      = 0;
      tc.velocity.x    = m.vx;
      tc.velocity.y    = m.vy;
      tc.velocity.z    = 0;
      tc.radius        = m.radius;
      tc.id            = m.tracker_id;
      tc.is_ghost      = false;
      tc.is_unstable   = false;
      tc.memory_id     = m.id;
      tc.time_since_seen = (float)elapsed;
      msg.circles.push_back(tc);
    }
    tracked_pub_.publish(msg);
  }

  bool transformPointToLaser(const geometry_msgs::Point &pt,
                             const std::string &from, const std::string &to,
                             const ros::Time &time, float &out_x, float &out_y) {
    geometry_msgs::PointStamped in, out;
    in.header.frame_id = from;
    in.header.stamp    = time;
    in.point = pt;
    try {
      if (tf_listener_.waitForTransform(to, from, time, ros::Duration(0.04))) {
        tf_listener_.transformPoint(to, in, out);
        out_x = (float)out.point.x;
        out_y = (float)out.point.y;
        return true;
      }
    } catch (tf::TransformException &) {}
    return false;
  }

  void publishVisualization(const std::vector<FilterTarget>   &targets,
                            const std::vector<SpatialMemory>  &memories,
                            const std::string &laser_frame,
                            const std::string &obs_frame,
                            ros::Time          stamp) {
    visualization_msgs::MarkerArray msg;
    visualization_msgs::Marker clear;
    clear.action = 3;
    msg.markers.push_back(clear);

    int marker_id = 0;

    for (const auto &t : targets) {
      visualization_msgs::Marker m;
      m.header.frame_id = laser_frame;
      m.header.stamp    = stamp;
      m.ns              = "masks";
      m.id              = marker_id++;
      m.type            = visualization_msgs::Marker::SPHERE_LIST;
      m.action          = visualization_msgs::Marker::ADD;

      geometry_msgs::Point p1, p2;
      p1.x = t.x1; p1.y = t.y1; p1.z = 0;
      p2.x = t.x2; p2.y = t.y2; p2.z = 0;
      m.points.push_back(p1);
      m.points.push_back(p2);

      double limit = t.radius + radius_buffer_;
      m.scale.x = limit * 2.0;
      m.scale.y = limit * 2.0;
      m.scale.z = 0.1;
      m.color.r = 0.0; m.color.g = 1.0; m.color.b = 1.0; m.color.a = 0.3;
      msg.markers.push_back(m);
    }

    for (const auto &mem : memories) {
      visualization_msgs::Marker text;
      text.header.frame_id = obs_frame;
      text.header.stamp    = stamp;
      text.ns              = "db_state";
      text.id              = mem.id;
      text.type            = visualization_msgs::Marker::TEXT_VIEW_FACING;
      text.pose.position.x = mem.x;
      text.pose.position.y = mem.y;
      text.pose.position.z = 1.2;
      text.scale.z         = 0.4;
      text.color.a         = 1.0;

      text.color.r = 0.0; text.color.g = 1.0; text.color.b = 0.0;
      text.text = "[OK] ID:" + std::to_string(mem.id);
      msg.markers.push_back(text);
    }
    viz_pub_.publish(msg);
  }
};

int main(int argc, char **argv) {
  ros::init(argc, argv, "scan_cleaner_node");
  ScanCleaner cleaner;
  ros::spin();
  return 0;
}