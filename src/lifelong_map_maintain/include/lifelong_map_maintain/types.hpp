#pragma once

#include <cstdint>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include <geometry_msgs/Pose2D.h>
#include <nav_msgs/OccupancyGrid.h>

namespace lifelong_map_maintain
{

using CellId = std::uint32_t;
constexpr double kNoTime = std::numeric_limits<double>::quiet_NaN ();

enum class EvidenceStatus
{
    OBSERVED_OCCUPIED,
    OBSERVED_FREE,
    UNCERTAIN,
    UNVISITED,
    OCCLUDED
};
enum class SessionQuality
{
    ACCEPT,
    QUARANTINE,
    REJECT,
    RELOCALIZE
};
enum class DiscreteState
{
    FREE,
    OCCUPIED,
    UNCERTAIN
};
enum class ReferenceState
{
    FREE,
    OCCUPIED
};
enum class EpisodePolarity
{
    ADDITION,
    REMOVAL,
    NONE
};
enum class PublishState
{
    STABLE_FREE,
    ADD_CANDIDATE,
    SEMI_STATIC_OCCUPIED,
    STABLE_OCCUPIED,
    REMOVE_CANDIDATE,
    SEMI_STATIC_FREE,
    UNCERTAIN
};

struct SessionScan
{
    double timestamp{ 0.0 };
    geometry_msgs::Pose2D pose;
    double pose_quality{ 1.0 };
    std::vector<float> ranges;
    std::vector<float> angles;
    float range_min{ 0.0F };
    float range_max{ 0.0F };
};

struct RegistrationResult
{
    double quality{ 1.0 };
    double translational_error{ 0.0 };
    double rotational_error{ 0.0 };
    bool relocalization_recommended{ false };
};

struct CellEvidence
{
    CellId cell_id{ 0 };
    std::uint64_t session_id{ 0 };
    double t_start{ 0.0 };
    double t_end{ 0.0 };
    double h{ 0.0 };
    double f{ 0.0 };
    double u{ 0.0 };
    double rho{ 0.5 };
    EvidenceStatus status{ EvidenceStatus::UNVISITED };
    double pose_quality{ 0.0 };
    double consistency{ 0.0 };
};

using EvidenceMap = std::unordered_map<CellId, CellEvidence>;

struct TemporalScaleState
{
    double tau{ 1.0 };
    double p_mean{ 0.5 };
    double confidence_at_last_observation{ 0.0 };
    double alpha{ 0.0 };
    double beta{ 0.0 };
    double last_evidence_time{ 0.0 };
    double last_valid_discrete_time{ 0.0 };
    DiscreteState last_valid_discrete_state{ DiscreteState::UNCERTAIN };
    bool last_session_valid_for_dwell{ false };
    std::uint32_t episode_switch_count{ 0 };
    std::uint32_t adjacent_valid_count{ 0 };
    bool episode_has_valid_discrete{ false };
    double switch_rate{ 0.0 };
    double current_dwell_time{ 0.0 };
};

struct TemporalCellState
{
    CellId cell_id{ 0 };
    ReferenceState initial_state{ ReferenceState::FREE };
    ReferenceState reference_state{ ReferenceState::FREE };
    PublishState publish_state{ PublishState::STABLE_FREE };
    std::vector<TemporalScaleState> scales;
    std::uint64_t life_occ_sessions{ 0 };
    std::uint64_t life_free_sessions{ 0 };
    EpisodePolarity current_episode_polarity{ EpisodePolarity::NONE };
    std::uint32_t episode_occ_sessions{ 0 };
    std::uint32_t episode_free_sessions{ 0 };
    std::uint32_t episode_support_sessions{ 0 };
    std::uint32_t episode_contradiction_sessions{ 0 };
    std::uint32_t consecutive_contradiction_sessions{ 0 };
    std::uint32_t support_visit_count{ 0 };
    std::uint32_t contradiction_visit_count{ 0 };
    std::uint32_t baseline_support_sessions{ 0 };
    std::uint32_t consecutive_baseline_support_sessions{ 0 };
    double episode_start_time{ kNoTime };
    double last_episode_support_time{ kNoTime };
    double last_support_visit_time{ kNoTime };
    double last_contradiction_visit_time{ kNoTime };
    double accumulated_visible_time{ 0.0 };
    double last_change_time{ 0.0 };
    double max_observation_gap{ 0.0 };
    bool has_pending_region_target{ false };
    PublishState pending_region_target{ PublishState::UNCERTAIN };
    std::uint32_t consecutive_region_decisions{ 0 };
};

using TemporalMemory = std::unordered_map<CellId, TemporalCellState>;

struct RegionCandidate
{
    std::uint64_t region_id{ 0 };
    std::set<CellId> cell_ids;
    EpisodePolarity polarity{ EpisodePolarity::NONE };
    double area{ 0.0 };
    double perimeter{ 0.0 };
    double aspect_ratio{ 0.0 };
    double boundary_continuity{ 0.0 };
    double cell_state_consistency{ 0.0 };
    double session_support{ 0.0 };
    double current_spatial_conflict_ratio{ 0.0 };
    double spatial_score{ 0.0 };
    std::set<CellId> commit_mask;
    bool has_associated_previous{ false };
    std::uint64_t associated_previous_region_id{ 0 };
};

struct DeltaEntry
{
    CellId cell_id{ 0 };
    PublishState old_publish_state{ PublishState::UNCERTAIN };
    PublishState new_publish_state{ PublishState::UNCERTAIN };
    ReferenceState old_reference_state{ ReferenceState::FREE };
    ReferenceState new_reference_state{ ReferenceState::FREE };
    EpisodePolarity polarity{ EpisodePolarity::NONE };
    std::uint64_t region_id{ 0 };
};

struct SemanticDelta
{
    std::uint64_t transaction_id{ 0 };
    std::uint64_t source_session_id{ 0 };
    double timestamp{ 0.0 };
    std::uint64_t parent_map_version{ 0 };
    std::uint64_t new_map_version{ 0 };
    std::string algorithm_version;
    std::vector<DeltaEntry> entries;
};

struct PublishedMaps
{
    nav_msgs::OccupancyGrid localization;
    nav_msgs::OccupancyGrid planning;
    std::vector<float> stability_mask;
};

struct AlgorithmParameters
{
    // Session evidence.
    double pose_quality_min{ 0.4 };
    double accept_quality_min{ 0.6 };
    double quarantine_quality_min{ 0.4 };
    double relocalize_translation{ 0.5 };
    double relocalize_rotation{ 0.35 };
    double hit_weight{ 1.0 };
    double free_weight{ 1.0 };
    double hit_endpoint_clearance{ 0.15 };
    double boundary_uncertainty_radius{ 0.10 };
    double boundary_evidence_weight{ 0.10 };
    double visibility_weight{ 1.0 };
    double u_min{ 1.0 };
    double u0{ 10.0 };
    double h_min_direct{ 0.0 };
    double f_min_direct{ 0.0 };
    double h_conflict{ 1.0 };
    double f_conflict{ 1.0 };
    double rho_conflict{ 0.15 };
    double rho_occ{ 0.65 };
    double rho_free{ 0.35 };

    // Temporal memory.
    std::vector<double> scale_taus{ 3600.0, 86400.0, 604800.0 };
    double alpha0{ 1.0 };
    double beta0{ 1.0 };
    double kappa0{ 2.0 };
    double p_init_occ{ 0.9 };
    double p_init_free{ 0.1 };
    double theta_occ{ 0.65 };
    double theta_free{ 0.35 };
    double dwell_gap_max{ 86400.0 };
    std::uint32_t tau_consecutive_conflict{ 2 };

    // Candidate and region decisions.
    double p_add{ 0.62 };
    double p_remove{ 0.38 };
    double c_min{ 0.2 };
    double area_min{ 0.04 };
    double consistency_min{ 0.5 };
    double current_spatial_conflict_max{ 0.5 };
    double tau_iou{ 0.3 };
    double tau_valid_episode_fraction{ 0.5 };
    double tau_cell_coverage{ 1.0 };
    std::uint32_t tau_cell_episode_support{ 2 };
    double revisit_min_gap{ 0.0 };
    std::uint32_t tau_distinct_visits{ 1 };
    double tau_visible_time{ 0.0 };
    double tau_revisit_consistency{ 0.0 };
    double contradictory_visit_min_gap{ 0.0 };
    std::uint32_t tau_contradictory_visits{ 2 };
    double candidate_stale_timeout{ 0.0 };
    std::uint32_t tau_baseline_consecutive{ 2 };
    std::uint32_t tau_baseline_total{ 2 };
    double tau_baseline_region_fraction{ 0.6 };
    double tau_coverage{ 0.6 };
    double tau_support{ 0.6 };
    std::uint32_t tau_sessions{ 2 };
    double tau_semi_span{ 3600.0 };
    double tau_static_span{ 86400.0 };
    double tau_switch_rate{ 0.25 };
    double tau_max_gap{ 172800.0 };
    double theta_long_confidence{ 0.1 };
    double theta_fresh{ 172800.0 };
    double tau_spatial{ 0.5 };
    double tau_promotion{ 0.7 };
    std::uint32_t stable_additional_decisions{ 2 };
    std::uint32_t stable_removal_decisions{ 3 };
    std::uint32_t ordinary_decisions{ 1 };

    // Planning publication.
    double theta_plan_occ{ 0.2 };
    double theta_plan_free{ 0.4 };
    float localization_candidate_weight{ 0.2F };
};

} // namespace lifelong_map_maintain
