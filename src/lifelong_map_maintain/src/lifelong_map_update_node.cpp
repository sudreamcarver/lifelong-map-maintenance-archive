#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <unistd.h>

#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Float32MultiArray.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "lifelong_map_maintain/core.hpp"

namespace lmm = lifelong_map_maintain;

class LifelongMapUpdateNode
{
  public:
    LifelongMapUpdateNode () : private_nh_ ("~"), tf_listener_ (tf_buffer_)
    {
        loadParameters ();
        map_sub_ = nh_.subscribe (map_topic_, 1,
                                  &LifelongMapUpdateNode::mapCallback, this);
        scan_sub_ = nh_.subscribe (scan_topic_, 100,
                                   &LifelongMapUpdateNode::scanCallback, this);
        localization_pub_ = private_nh_.advertise<nav_msgs::OccupancyGrid> (
            "localization_map", 1, true);
        reference_pub_ = private_nh_.advertise<nav_msgs::OccupancyGrid> (
            "reference_map", 1, true);
        planning_pub_ = private_nh_.advertise<nav_msgs::OccupancyGrid> (
            "planning_map", 1, true);
        stability_pub_ = private_nh_.advertise<std_msgs::Float32MultiArray> (
            "stability_mask", 1, true);
        delta_pub_ = private_nh_.advertise<std_msgs::String> ("semantic_delta",
                                                              10, false);
        session_result_pub_ = private_nh_.advertise<std_msgs::String> (
            "session_result", 10, false);
        save_map_service_ = private_nh_.advertiseService (
            "save_map", &LifelongMapUpdateNode::saveMapCallback, this);
        timer_ = nh_.createTimer (ros::Duration (0.5),
                                  &LifelongMapUpdateNode::timerCallback, this);
        ROS_INFO ("Lifelong map updater started; waiting for map topic '%s' "
                  "and scan topic '%s'",
                  nh_.resolveName (map_topic_).c_str (),
                  nh_.resolveName (scan_topic_).c_str ());
    }

  private:
    template <typename T>
    void
    param (const std::string &name, T *value)
    {
        private_nh_.param (name, *value, *value);
    }

    void
    unsignedParam (const std::string &name, std::uint32_t *value)
    {
        int loaded = static_cast<int> (*value);
        private_nh_.param (name, loaded, loaded);
        *value = static_cast<std::uint32_t> (std::max (1, loaded));
    }

    void
    loadParameters ()
    {
        // ROS adapter parameters plus the complete AlgorithmParameters set.
        // Keep this list synchronized with types.hpp, default.yaml, and
        // docs/CORE_ALGORITHM_REFERENCE.md.
        private_nh_.param ("config_schema_version", config_schema_version_,
                           std::string ("1.0"));
        private_nh_.param ("run_id", run_id_, std::string ("development"));
        private_nh_.param ("scenario_id", scenario_id_,
                           std::string ("manual"));
        private_nh_.param ("method_id", method_id_, std::string ("proposed"));
        int random_seed = 1;
        private_nh_.param ("random_seed", random_seed, random_seed);
        random_seed_ = static_cast<std::uint32_t> (std::max (0, random_seed));
        private_nh_.param ("map_topic", map_topic_, std::string ("map"));
        private_nh_.param ("scan_topic", scan_topic_, std::string ("scan"));
        private_nh_.param ("map_frame", map_frame_, std::string ("map"));
        private_nh_.param ("session_duration", session_duration_, 60.0);
        private_nh_.param ("registration_quality", registration_quality_, 1.0);
        private_nh_.param ("algorithm_version", algorithm_version_,
                           std::string ("v1"));
        private_nh_.param ("map_output_prefix", map_output_prefix_,
                           std::string ("/tmp/lifelong_updated_map"));
        private_nh_.param ("auto_save_map_versions",
                           auto_save_map_versions_, false);
        param ("pose_quality_min", &params_.pose_quality_min);
        param ("accept_quality_min", &params_.accept_quality_min);
        param ("quarantine_quality_min", &params_.quarantine_quality_min);
        param ("relocalize_translation", &params_.relocalize_translation);
        param ("relocalize_rotation", &params_.relocalize_rotation);
        param ("hit_weight", &params_.hit_weight);
        param ("free_weight", &params_.free_weight);
        param ("hit_endpoint_clearance",
               &params_.hit_endpoint_clearance);
        param ("boundary_uncertainty_radius",
               &params_.boundary_uncertainty_radius);
        param ("boundary_evidence_weight",
               &params_.boundary_evidence_weight);
        param ("visibility_weight", &params_.visibility_weight);
        param ("u_min", &params_.u_min);
        param ("u0", &params_.u0);
        param ("h_min_direct", &params_.h_min_direct);
        param ("f_min_direct", &params_.f_min_direct);
        param ("h_conflict", &params_.h_conflict);
        param ("f_conflict", &params_.f_conflict);
        param ("rho_conflict", &params_.rho_conflict);
        param ("rho_occ", &params_.rho_occ);
        param ("rho_free", &params_.rho_free);
        param ("alpha0", &params_.alpha0);
        param ("beta0", &params_.beta0);
        param ("kappa0", &params_.kappa0);
        param ("p_init_occ", &params_.p_init_occ);
        param ("p_init_free", &params_.p_init_free);
        param ("theta_occ", &params_.theta_occ);
        param ("theta_free", &params_.theta_free);
        param ("dwell_gap_max", &params_.dwell_gap_max);
        param ("p_add", &params_.p_add);
        param ("p_remove", &params_.p_remove);
        param ("c_min", &params_.c_min);
        param ("area_min", &params_.area_min);
        param ("consistency_min", &params_.consistency_min);
        param ("current_spatial_conflict_max",
               &params_.current_spatial_conflict_max);
        param ("tau_iou", &params_.tau_iou);
        param ("tau_valid_episode_fraction",
               &params_.tau_valid_episode_fraction);
        param ("tau_cell_coverage", &params_.tau_cell_coverage);
        param ("revisit_min_gap", &params_.revisit_min_gap);
        param ("tau_visible_time", &params_.tau_visible_time);
        param ("tau_revisit_consistency",
               &params_.tau_revisit_consistency);
        param ("contradictory_visit_min_gap",
               &params_.contradictory_visit_min_gap);
        param ("candidate_stale_timeout",
               &params_.candidate_stale_timeout);
        param ("tau_baseline_region_fraction",
               &params_.tau_baseline_region_fraction);
        param ("tau_coverage", &params_.tau_coverage);
        param ("tau_support", &params_.tau_support);
        param ("tau_semi_span", &params_.tau_semi_span);
        param ("tau_static_span", &params_.tau_static_span);
        param ("tau_switch_rate", &params_.tau_switch_rate);
        param ("tau_max_gap", &params_.tau_max_gap);
        param ("theta_long_confidence", &params_.theta_long_confidence);
        param ("theta_fresh", &params_.theta_fresh);
        param ("tau_spatial", &params_.tau_spatial);
        param ("tau_promotion", &params_.tau_promotion);
        param ("theta_plan_occ", &params_.theta_plan_occ);
        param ("theta_plan_free", &params_.theta_plan_free);
        param ("localization_candidate_weight",
               &params_.localization_candidate_weight);
        unsignedParam ("tau_consecutive_conflict",
                       &params_.tau_consecutive_conflict);
        unsignedParam ("tau_cell_episode_support",
                       &params_.tau_cell_episode_support);
        unsignedParam ("tau_distinct_visits",
                       &params_.tau_distinct_visits);
        unsignedParam ("tau_contradictory_visits",
                       &params_.tau_contradictory_visits);
        unsignedParam ("tau_baseline_consecutive",
                       &params_.tau_baseline_consecutive);
        unsignedParam ("tau_baseline_total", &params_.tau_baseline_total);
        unsignedParam ("tau_sessions", &params_.tau_sessions);
        unsignedParam ("stable_additional_decisions",
                       &params_.stable_additional_decisions);
        unsignedParam ("stable_removal_decisions",
                       &params_.stable_removal_decisions);
        unsignedParam ("ordinary_decisions", &params_.ordinary_decisions);
        std::vector<double> taus;
        if (private_nh_.getParam ("scale_taus", taus) && !taus.empty ())
            params_.scale_taus = taus;

        ROS_INFO ("Experiment identity: run=%s scenario=%s method=%s seed=%u "
                  "algorithm=%s config_schema=%s",
                  run_id_.c_str (), scenario_id_.c_str (), method_id_.c_str (),
                  random_seed_, algorithm_version_.c_str (),
                  config_schema_version_.c_str ());
    }

    void
    mapCallback (const nav_msgs::OccupancyGridConstPtr &message)
    {
        if (engine_)
            return;
        if (message->data.size ()
            != message->info.width * message->info.height)
            {
                ROS_ERROR ("Initial occupancy grid dimensions do not match "
                           "data size");
                return;
            }
        engine_.reset (new lmm::LifelongMapEngine (
            *message, message->header.stamp.toSec (), params_,
            algorithm_version_));
        ROS_INFO ("Initialized lifelong memory with %zu managed cells",
                  engine_->memory ().size ());
        publishMaps (ros::Time::now ().toSec ());
    }

    void
    scanCallback (const sensor_msgs::LaserScanConstPtr &message)
    {
        if (!engine_)
            return;
        geometry_msgs::TransformStamped transform;
        try
            {
                transform = tf_buffer_.lookupTransform (
                    map_frame_, message->header.frame_id,
                    message->header.stamp, ros::Duration (0.1));
            }
        catch (const tf2::TransformException &exception)
            {
                ROS_WARN_THROTTLE (5.0,
                                   "Skipping scan without map transform: %s",
                                   exception.what ());
                return;
            }
        lmm::SessionScan scan;
        scan.timestamp = message->header.stamp.toSec ();
        scan.pose.x = transform.transform.translation.x;
        scan.pose.y = transform.transform.translation.y;
        scan.pose.theta = tf2::getYaw (transform.transform.rotation);
        scan.pose_quality = registration_quality_;
        scan.ranges = message->ranges;
        scan.range_min = message->range_min;
        scan.range_max = message->range_max;
        scan.angles.reserve (message->ranges.size ());
        for (std::size_t i = 0; i < message->ranges.size (); ++i)
            scan.angles.push_back (message->angle_min
                                   + i * message->angle_increment);
        if (session_scans_.empty ())
            session_start_ = scan.timestamp;
        session_scans_.push_back (std::move (scan));
    }

    void
    timerCallback (const ros::TimerEvent &)
    {
        if (!engine_ || session_scans_.empty ())
            {
                if (!engine_)
                    ROS_WARN_THROTTLE (
                        10.0, "Waiting for initial occupancy grid on '%s'",
                        nh_.resolveName (map_topic_).c_str ());
                else
                    ROS_WARN_THROTTLE (
                        10.0,
                        "Map initialized; waiting for laser scans on '%s'",
                        nh_.resolveName (scan_topic_).c_str ());
                return;
            }
        const double newest = session_scans_.back ().timestamp;
        if (newest - session_start_ < session_duration_)
            return;
        lmm::RegistrationResult registration;
        registration.quality = registration_quality_;
        lmm::SemanticDelta delta;
        std::string error;
        const std::uint64_t session_id = next_session_id_++;
        const std::size_t scan_count = session_scans_.size ();
        const double start_time = session_start_;
        const auto wall_start = std::chrono::steady_clock::now ();
        if (!engine_->processSession (session_scans_, session_id,
                                      registration, &delta, &error))
            {
                ROS_ERROR ("Session update failed atomically: %s",
                           error.c_str ());
            }
        else
            {
                if (!delta.entries.empty ())
                    publishDelta (delta);
                publishMaps (newest);
                const std::uint64_t current_version
                    = engine_->mapStore ().currentVersion ();
                if (auto_save_map_versions_
                    && current_version > last_auto_saved_version_)
                    {
                        std::ostringstream versioned;
                        versioned << map_output_prefix_ << "_v" << std::setw (6)
                                  << std::setfill ('0') << current_version;
                        std::string save_error;
                        if (saveCurrentMap (versioned.str (), &save_error))
                            {
                                last_auto_saved_version_ = current_version;
                                ROS_INFO ("Saved map version %llu to %s",
                                          static_cast<unsigned long long> (
                                              current_version),
                                          versioned.str ().c_str ());
                            }
                        else
                            ROS_ERROR ("Could not auto-save map version: %s",
                                       save_error.c_str ());
                    }
                const auto elapsed = std::chrono::duration<double, std::milli> (
                    std::chrono::steady_clock::now () - wall_start);
                publishSessionResult (session_id, start_time, newest,
                                      scan_count, delta, elapsed.count ());
                ROS_INFO ("Processed session: scans=%zu quality=%d "
                          "delta_entries=%zu map_version=%llu",
                          session_scans_.size (),
                          static_cast<int> (engine_->lastSessionQuality ()),
                          delta.entries.size (),
                          static_cast<unsigned long long> (
                              engine_->mapStore ().currentVersion ()));
            }
        session_scans_.clear ();
        session_start_ = 0.0;
    }

    void
    publishMaps (double now)
    {
        auto maps = engine_->publishedMaps (
            {}, engine_->lastConfirmedFreeCells (), now);
        const ros::Time stamp (now);
        maps.localization.header.stamp = stamp;
        maps.planning.header.stamp = stamp;
        auto reference = engine_->mapStore ().currentMap ();
        reference.header.stamp = stamp;
        reference_pub_.publish (reference);
        localization_pub_.publish (maps.localization);
        planning_pub_.publish (maps.planning);
        std_msgs::Float32MultiArray mask;
        mask.data = maps.stability_mask;
        stability_pub_.publish (mask);
    }

    void
    publishDelta (const lmm::SemanticDelta &delta)
    {
        std::ostringstream stream;
        stream << "{\"transaction_id\":" << delta.transaction_id
               << ",\"source_session_id\":" << delta.source_session_id
               << ",\"parent_map_version\":" << delta.parent_map_version
               << ",\"new_map_version\":" << delta.new_map_version
               << ",\"algorithm_version\":\"" << delta.algorithm_version
               << "\",\"entry_count\":" << delta.entries.size ()
               << ",\"entries\":[";
        for (std::size_t i = 0; i < delta.entries.size (); ++i)
            {
                const auto &entry = delta.entries[i];
                if (i)
                    stream << ',';
                stream << "{\"cell_id\":" << entry.cell_id
                       << ",\"old_publish_state\":"
                       << static_cast<int> (entry.old_publish_state)
                       << ",\"new_publish_state\":"
                       << static_cast<int> (entry.new_publish_state)
                       << ",\"old_reference_state\":"
                       << static_cast<int> (entry.old_reference_state)
                       << ",\"new_reference_state\":"
                       << static_cast<int> (entry.new_reference_state)
                       << ",\"polarity\":"
                       << static_cast<int> (entry.polarity)
                       << ",\"region_id\":" << entry.region_id << '}';
            }
        stream << "]}";
        std_msgs::String message;
        message.data = stream.str ();
        delta_pub_.publish (message);
    }

    void
    publishSessionResult (std::uint64_t session_id, double start_time,
                          double end_time, std::size_t scan_count,
                          const lmm::SemanticDelta &delta, double update_ms)
    {
        std::array<std::size_t, 7> state_counts{};
        for (const auto &pair : engine_->memory ())
            {
                const std::size_t state
                    = static_cast<std::size_t> (pair.second.publish_state);
                if (state < state_counts.size ())
                    ++state_counts[state];
            }
        const auto &statistics = engine_->lastSessionStatistics ();
        std::ostringstream stream;
        // Session times may be Unix epoch timestamps (~1e9 seconds).  The
        // default stream precision keeps only six significant digits, which
        // can shift such timestamps by hundreds of seconds and prevents the
        // session logger from matching them to map snapshot headers.
        stream << std::setprecision (17)
               << "{\"schema_version\":\"1.0\",\"run_id\":\""
               << run_id_ << "\",\"scenario_id\":\"" << scenario_id_
               << "\",\"method_id\":\"" << method_id_
               << "\",\"session_id\":" << session_id
               << ",\"start_time\":" << start_time
               << ",\"end_time\":" << end_time
               << ",\"scan_count\":" << scan_count
               << ",\"quality\":"
               << static_cast<int> (engine_->lastSessionQuality ())
               << ",\"observations\":{\"observed_cells\":"
               << statistics.observed_cells
               << ",\"occupied_cells\":"
               << statistics.occupied_evidence_cells
               << ",\"free_cells\":" << statistics.free_evidence_cells
               << ",\"uncertain_cells\":"
               << statistics.uncertain_evidence_cells
               << ",\"occluded_cells\":" << statistics.occluded_cells
               << "},\"candidates\":{\"addition_cells\":"
               << statistics.addition_candidate_cells
               << ",\"removal_cells\":"
               << statistics.removal_candidate_cells
               << "},\"regions\":{\"addition\":"
               << statistics.addition_regions
               << ",\"removal\":" << statistics.removal_regions
               << "},\"publish_state_counts\":[";
        for (std::size_t i = 0; i < state_counts.size (); ++i)
            {
                if (i)
                    stream << ',';
                stream << state_counts[i];
            }
        stream << ']'
               << ",\"delta_entries\":" << delta.entries.size ()
               << ",\"map_version\":"
               << engine_->mapStore ().currentVersion ()
               << ",\"update_ms\":" << update_ms
               << ",\"algorithm_rss_bytes\":" << residentSetBytes () << '}';
        std_msgs::String message;
        message.data = stream.str ();
        session_result_pub_.publish (message);
    }

    static std::uint64_t
    residentSetBytes ()
    {
        std::ifstream stream ("/proc/self/statm");
        std::uint64_t total_pages = 0, resident_pages = 0;
        if (!(stream >> total_pages >> resident_pages))
            return 0;
        (void) total_pages;
        const long page_size = ::sysconf (_SC_PAGESIZE);
        return page_size > 0
                   ? resident_pages * static_cast<std::uint64_t> (page_size)
                   : 0;
    }

    static std::string
    baseName (const std::string &path)
    {
        const std::size_t separator = path.find_last_of ("/\\");
        return separator == std::string::npos ? path
                                               : path.substr (separator + 1);
    }

    bool
    saveCurrentMap (const std::string &prefix, std::string *error) const
    {
        if (!engine_)
            {
                if (error)
                    *error = "map engine has not received a reference map";
                return false;
            }
        if (prefix.empty ())
            {
                if (error)
                    *error = "map_output_prefix is empty";
                return false;
            }
        const auto &map = engine_->mapStore ().currentMap ();
        if (map.info.width == 0 || map.info.height == 0
            || map.data.size () != map.info.width * map.info.height)
            {
                if (error)
                    *error = "current map geometry is invalid";
                return false;
            }
        const std::string pgm_path = prefix + ".pgm";
        const std::string yaml_path = prefix + ".yaml";
        const std::string pgm_temp = pgm_path + ".tmp";
        const std::string yaml_temp = yaml_path + ".tmp";
        {
            std::ofstream pgm (pgm_temp,
                               std::ios::out | std::ios::binary
                                   | std::ios::trunc);
            if (!pgm)
                {
                    if (error)
                        *error = "cannot open temporary PGM: " + pgm_temp;
                    return false;
                }
            pgm << "P5\n# lifelong_map_maintain version "
                << engine_->mapStore ().currentVersion () << "\n"
                << map.info.width << ' ' << map.info.height << "\n255\n";
            for (int row = static_cast<int> (map.info.height) - 1; row >= 0;
                 --row)
                for (std::uint32_t column = 0; column < map.info.width;
                     ++column)
                    {
                        const std::int8_t value
                            = map.data[row * map.info.width + column];
                        const unsigned char pixel
                            = value < 0 ? 205
                                        : (value >= 65 ? 0
                                                       : (value <= 19 ? 254
                                                                      : 205));
                        pgm.write (reinterpret_cast<const char *> (&pixel), 1);
                    }
            if (!pgm)
                {
                    if (error)
                        *error = "failed while writing PGM: " + pgm_temp;
                    std::remove (pgm_temp.c_str ());
                    return false;
                }
        }
        {
            const double yaw = 2.0
                               * std::atan2 (
                                   map.info.origin.orientation.z,
                                   map.info.origin.orientation.w);
            std::ofstream yaml (yaml_temp, std::ios::out | std::ios::trunc);
            if (!yaml)
                {
                    if (error)
                        *error = "cannot open temporary YAML: " + yaml_temp;
                    std::remove (pgm_temp.c_str ());
                    return false;
                }
            yaml << std::setprecision (10)
                 << "image: " << baseName (prefix) << ".pgm\n"
                 << "resolution: " << map.info.resolution << "\n"
                 << "origin: [" << map.info.origin.position.x << ", "
                 << map.info.origin.position.y << ", " << yaw << "]\n"
                 << "negate: 0\noccupied_thresh: 0.65\n"
                 << "free_thresh: 0.196\n"
                 << "map_version: "
                 << engine_->mapStore ().currentVersion () << "\n"
                 << "algorithm_version: " << algorithm_version_ << "\n";
            if (!yaml)
                {
                    if (error)
                        *error = "failed while writing YAML: " + yaml_temp;
                    std::remove (pgm_temp.c_str ());
                    std::remove (yaml_temp.c_str ());
                    return false;
                }
        }
        if (std::rename (pgm_temp.c_str (), pgm_path.c_str ()) != 0
            || std::rename (yaml_temp.c_str (), yaml_path.c_str ()) != 0)
            {
                if (error)
                    *error = "failed to atomically rename map output files";
                std::remove (pgm_temp.c_str ());
                std::remove (yaml_temp.c_str ());
                return false;
            }
        return true;
    }

    bool
    saveMapCallback (std_srvs::Trigger::Request &,
                     std_srvs::Trigger::Response &response)
    {
        std::string error;
        response.success = saveCurrentMap (map_output_prefix_, &error);
        response.message
            = response.success
                  ? "saved " + map_output_prefix_ + ".pgm and .yaml"
                  : error;
        return true;
    }

    ros::NodeHandle nh_, private_nh_;
    ros::Subscriber map_sub_, scan_sub_;
    ros::Publisher reference_pub_, localization_pub_, planning_pub_, stability_pub_,
        delta_pub_, session_result_pub_;
    ros::ServiceServer save_map_service_;
    ros::Timer timer_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    std::unique_ptr<lmm::LifelongMapEngine> engine_;
    lmm::AlgorithmParameters params_;
    std::vector<lmm::SessionScan> session_scans_;
    std::string map_topic_, scan_topic_, map_frame_, algorithm_version_;
    std::string config_schema_version_, run_id_, scenario_id_, method_id_;
    std::string map_output_prefix_;
    std::uint32_t random_seed_{ 1 };
    double session_duration_{ 60.0 }, registration_quality_{ 1.0 },
        session_start_{ 0.0 };
    bool auto_save_map_versions_{ false };
    std::uint64_t last_auto_saved_version_{ 0 };
    std::uint64_t next_session_id_{ 1 };
};

int
main (int argc, char **argv)
{
    ros::init (argc, argv, "lifelong_map_update");
    LifelongMapUpdateNode node;
    ros::spin ();
    return 0;
}
