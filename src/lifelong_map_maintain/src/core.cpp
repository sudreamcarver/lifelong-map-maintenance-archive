#include "lifelong_map_maintain/core.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <numeric>
#include <queue>
#include <stdexcept>
#include <utility>

namespace lifelong_map_maintain
{
namespace
{

constexpr int8_t kOccupiedThreshold = 50;

template <typename T>
T
Quantile (std::vector<T> values, double q)
{
    if (values.empty ())
        return T{};
    q = std::max (0.0, std::min (1.0, q));
    const std::size_t index
        = static_cast<std::size_t> (q * (values.size () - 1));
    std::nth_element (values.begin (), values.begin () + index, values.end ());
    return values[index];
}

bool
IsOccupied (const nav_msgs::OccupancyGrid &grid, CellId id)
{
    return id < grid.data.size () && grid.data[id] >= kOccupiedThreshold;
}

ReferenceState
ReferenceFromValue (int8_t value)
{
    return value >= kOccupiedThreshold ? ReferenceState::OCCUPIED
                                       : ReferenceState::FREE;
}

PublishState
StableFromReference (ReferenceState state)
{
    return state == ReferenceState::OCCUPIED ? PublishState::STABLE_OCCUPIED
                                             : PublishState::STABLE_FREE;
}

EpisodePolarity
ExpectedPolarity (ReferenceState state)
{
    return state == ReferenceState::FREE ? EpisodePolarity::ADDITION
                                         : EpisodePolarity::REMOVAL;
}

bool
IsActive (PublishState state)
{
    return state == PublishState::ADD_CANDIDATE
           || state == PublishState::SEMI_STATIC_OCCUPIED
           || state == PublishState::REMOVE_CANDIDATE
           || state == PublishState::SEMI_STATIC_FREE
           || state == PublishState::UNCERTAIN;
}

bool
SupportsEpisode (DiscreteState state, EpisodePolarity polarity)
{
    return (polarity == EpisodePolarity::ADDITION
            && state == DiscreteState::OCCUPIED)
           || (polarity == EpisodePolarity::REMOVAL
               && state == DiscreteState::FREE);
}

bool
EvidenceMatchesReference (const TemporalCellState &state,
                          const CellEvidence &evidence)
{
    return (state.reference_state == ReferenceState::FREE
            && evidence.status == EvidenceStatus::OBSERVED_FREE)
           || (state.reference_state == ReferenceState::OCCUPIED
               && evidence.status == EvidenceStatus::OBSERVED_OCCUPIED);
}

bool
EvidenceOpposesReference (const TemporalCellState &state,
                          const CellEvidence &evidence)
{
    return (state.reference_state == ReferenceState::FREE
            && evidence.status == EvidenceStatus::OBSERVED_OCCUPIED)
           || (state.reference_state == ReferenceState::OCCUPIED
               && evidence.status == EvidenceStatus::OBSERVED_FREE);
}

void
ResetScaleEpisode (TemporalScaleState *scale)
{
    scale->episode_switch_count = 0;
    scale->adjacent_valid_count = 0;
    scale->episode_has_valid_discrete = false;
    scale->switch_rate = 0.0;
    scale->current_dwell_time = 0.0;
    scale->last_session_valid_for_dwell = false;
}

void
StartEpisode (TemporalCellState *state, EpisodePolarity polarity, double time)
{
    ResetCurrentEpisode (state);
    state->current_episode_polarity = polarity;
    state->episode_start_time = time;
    state->last_episode_support_time = time;
}

void
UpdateEpisode (TemporalCellState *state, const CellEvidence &evidence,
               double time, const AlgorithmParameters &params)
{
    bool support = false;
    bool contradiction = false;
    if (evidence.status == EvidenceStatus::OBSERVED_OCCUPIED)
        {
            ++state->life_occ_sessions;
            if (state->reference_state == ReferenceState::FREE)
                {
                    if (state->current_episode_polarity
                        != EpisodePolarity::ADDITION)
                        StartEpisode (state, EpisodePolarity::ADDITION, time);
                    ++state->episode_occ_sessions;
                    ++state->episode_support_sessions;
                    state->consecutive_contradiction_sessions = 0;
                    support = true;
                }
            else if (state->current_episode_polarity
                     == EpisodePolarity::REMOVAL)
                {
                    ++state->episode_occ_sessions;
                    ++state->episode_contradiction_sessions;
                    contradiction = true;
                }
        }
    else if (evidence.status == EvidenceStatus::OBSERVED_FREE)
        {
            ++state->life_free_sessions;
            if (state->reference_state == ReferenceState::OCCUPIED)
                {
                    if (state->current_episode_polarity
                        != EpisodePolarity::REMOVAL)
                        StartEpisode (state, EpisodePolarity::REMOVAL, time);
                    ++state->episode_free_sessions;
                    ++state->episode_support_sessions;
                    state->consecutive_contradiction_sessions = 0;
                    support = true;
                }
            else if (state->current_episode_polarity
                     == EpisodePolarity::ADDITION)
                {
                    ++state->episode_free_sessions;
                    ++state->episode_contradiction_sessions;
                    contradiction = true;
                }
        }

    if (contradiction)
        {
            const bool new_visit
                = !IsValidTime (state->last_contradiction_visit_time)
                  || time - state->last_contradiction_visit_time
                         >= params.contradictory_visit_min_gap;
            if (new_visit)
                {
                    ++state->contradiction_visit_count;
                    ++state->consecutive_contradiction_sessions;
                    state->last_contradiction_visit_time = time;
                    if (IsActive (state->publish_state)
                        && EvidenceMatchesReference (*state, evidence))
                        {
                            ++state->baseline_support_sessions;
                            ++state->consecutive_baseline_support_sessions;
                        }
                }
        }
    if (state->current_episode_polarity != EpisodePolarity::NONE
        && state->consecutive_contradiction_sessions
               >= params.tau_contradictory_visits)
        {
            ResetCurrentEpisode (state);
            state->last_change_time = time;
            return;
        }
    if (support)
        {
            if (IsActive (state->publish_state)
                && EvidenceOpposesReference (*state, evidence))
                state->consecutive_baseline_support_sessions = 0;
            const bool new_visit
                = !IsValidTime (state->last_support_visit_time)
                  || time - state->last_support_visit_time
                         >= params.revisit_min_gap;
            if (new_visit)
                {
                    ++state->support_visit_count;
                    state->last_support_visit_time = time;
                }
            state->accumulated_visible_time
                += std::max (0.0, evidence.t_end - evidence.t_start);
            if (IsValidTime (state->last_episode_support_time))
                {
                    state->max_observation_gap
                        = std::max (state->max_observation_gap,
                                    time - state->last_episode_support_time);
                }
            state->last_episode_support_time = time;
        }
}

double
EpisodeConflictRatio (const TemporalCellState &state)
{
    const double total = state.episode_support_sessions
                         + state.episode_contradiction_sessions;
    return state.episode_contradiction_sessions / std::max (1.0, total);
}

double
CellSwitchRate (const TemporalCellState &state)
{
    double result = 0.0;
    for (const auto &scale : state.scales)
        result = std::max (result, scale.switch_rate);
    return result;
}

std::vector<PublishState>
Path (EpisodePolarity polarity)
{
    if (polarity == EpisodePolarity::ADDITION)
        {
            return { PublishState::STABLE_FREE, PublishState::ADD_CANDIDATE,
                     PublishState::SEMI_STATIC_OCCUPIED,
                     PublishState::STABLE_OCCUPIED };
        }
    return { PublishState::STABLE_OCCUPIED, PublishState::REMOVE_CANDIDATE,
             PublishState::SEMI_STATIC_FREE, PublishState::STABLE_FREE };
}

PublishState
CandidateFor (EpisodePolarity polarity)
{
    return polarity == EpisodePolarity::ADDITION
               ? PublishState::ADD_CANDIDATE
               : PublishState::REMOVE_CANDIDATE;
}

std::uint32_t
RequiredDecisions (PublishState from, PublishState to,
                   const AlgorithmParameters &params)
{
    if (to == PublishState::STABLE_OCCUPIED
        && from != PublishState::STABLE_OCCUPIED)
        return params.stable_additional_decisions;
    if (to == PublishState::STABLE_FREE && from != PublishState::STABLE_FREE)
        return params.stable_removal_decisions;
    return params.ordinary_decisions;
}

double
IoU (const RegionCandidate &a, const RegionCandidate &b)
{
    std::size_t intersection = 0;
    for (CellId id : a.cell_ids)
        if (b.cell_ids.count (id))
            ++intersection;
    const std::size_t uni
        = a.cell_ids.size () + b.cell_ids.size () - intersection;
    return uni ? static_cast<double> (intersection) / uni : 0.0;
}

struct EpisodeStats
{
    bool can_promote{ false };
    double valid_fraction{ 0.0 };
    double conflict_ratio{ 0.0 };
    double support_fraction{ 0.0 };
    double sessions{ 0.0 };
    double coverage{ 0.0 };
    double span{ 0.0 };
    double long_confidence{ 0.0 };
    double switch_rate{ 0.0 };
    double max_gap{ 0.0 };
    double last_support_time{ 0.0 };
    double visits{ 0.0 };
    double visible_time{ 0.0 };
    double revisit_consistency{ 0.0 };
};

EpisodeStats
Aggregate (const RegionCandidate &region, const TemporalMemory &memory,
           double now, const AlgorithmParameters &params)
{
    EpisodeStats stats;
    std::vector<const TemporalCellState *> valid;
    std::vector<double> all_conflicts;
    for (CellId id : region.cell_ids)
        {
            const auto it = memory.find (id);
            if (it == memory.end ())
                continue;
            all_conflicts.push_back (EpisodeConflictRatio (it->second));
            if (it->second.current_episode_polarity == region.polarity
                && IsValidTime (it->second.episode_start_time)
                && IsValidTime (it->second.last_episode_support_time))
                valid.push_back (&it->second);
        }
    stats.valid_fraction
        = static_cast<double> (valid.size ())
          / std::max<std::size_t> (1, region.cell_ids.size ());
    stats.conflict_ratio = Quantile (all_conflicts, 0.8);
    if (stats.valid_fraction < params.tau_valid_episode_fraction
        || valid.empty ())
        return stats;
    stats.can_promote = true;
    std::vector<double> sessions, spans, confidence, switches, gaps,
        support_times, visits, visible_times, revisit_consistencies;
    std::size_t supported = 0;
    for (const auto *cell : valid)
        {
            const double revisit_consistency
                = static_cast<double> (cell->support_visit_count)
                  / std::max (
                      1.0,
                      static_cast<double> (cell->support_visit_count
                                           + cell->contradiction_visit_count));
            if (cell->episode_support_sessions
                    >= params.tau_cell_episode_support
                && cell->support_visit_count >= params.tau_distinct_visits
                && cell->accumulated_visible_time >= params.tau_visible_time
                && revisit_consistency >= params.tau_revisit_consistency)
                ++supported;
            sessions.push_back (cell->episode_support_sessions);
            spans.push_back (cell->last_episode_support_time
                             - cell->episode_start_time);
            confidence.push_back (
                cell->scales.empty ()
                    ? 0.0
                    : EffectiveConfidence (cell->scales.back (), now));
            switches.push_back (CellSwitchRate (*cell));
            gaps.push_back (cell->max_observation_gap);
            support_times.push_back (cell->last_episode_support_time);
            visits.push_back (cell->support_visit_count);
            visible_times.push_back (cell->accumulated_visible_time);
            revisit_consistencies.push_back (revisit_consistency);
        }
    stats.support_fraction
        = static_cast<double> (supported)
          / std::max<std::size_t> (1, region.cell_ids.size ());
    stats.sessions = Quantile (sessions, 0.2);
    stats.coverage = stats.valid_fraction;
    stats.span = Quantile (spans, 0.2);
    stats.long_confidence = Quantile (confidence, 0.2);
    stats.switch_rate = Quantile (switches, 0.8);
    stats.max_gap = Quantile (gaps, 0.8);
    stats.last_support_time = Quantile (support_times, 0.2);
    stats.visits = Quantile (visits, 0.2);
    stats.visible_time = Quantile (visible_times, 0.2);
    stats.revisit_consistency = Quantile (revisit_consistencies, 0.2);
    return stats;
}

PublishState
EvaluateRegion (const RegionCandidate &region, const TemporalMemory &memory,
                double now, const AlgorithmParameters &params)
{
    const EpisodeStats stats = Aggregate (region, memory, now, params);
    const PublishState candidate = CandidateFor (region.polarity);
    if (!stats.can_promote || stats.coverage < params.tau_coverage
        || stats.support_fraction < params.tau_support
        || stats.sessions < params.tau_sessions)
        return candidate;

    const double freshness
        = std::max (0.0, 1.0
                             - (now - stats.last_support_time)
                                   / std::max (1.0, params.theta_fresh));
    const double score = 0.30 * stats.support_fraction
                         + 0.25 * (1.0 - stats.conflict_ratio)
                         + 0.25 * region.spatial_score + 0.20 * freshness;
    if (stats.span > params.tau_static_span
        && stats.max_gap < params.tau_max_gap
        && stats.long_confidence > params.theta_long_confidence
        && now - stats.last_support_time < params.theta_fresh
        && region.spatial_score > params.tau_spatial
        && score > params.tau_promotion)
        {
            return region.polarity == EpisodePolarity::ADDITION
                       ? PublishState::STABLE_OCCUPIED
                       : PublishState::STABLE_FREE;
        }
    if (stats.span > params.tau_semi_span
        && stats.switch_rate < params.tau_switch_rate)
        {
            return region.polarity == EpisodePolarity::ADDITION
                       ? PublishState::SEMI_STATIC_OCCUPIED
                       : PublishState::SEMI_STATIC_FREE;
        }
    return candidate;
}

std::set<CellId>
ActiveCells (const RegionCandidate &region, const TemporalMemory &memory)
{
    std::set<CellId> result;
    for (CellId id : region.cell_ids)
        {
            const auto it = memory.find (id);
            if (it != memory.end () && IsActive (it->second.publish_state)
                && ExpectedPolarity (it->second.reference_state)
                       == region.polarity)
                result.insert (id);
        }
    return result;
}

std::set<CellId>
BaselineSupportedCells (const std::set<CellId> &active,
                        const TemporalMemory &memory,
                        const AlgorithmParameters &params)
{
    std::set<CellId> supported;
    for (CellId id : active)
        {
            const auto &cell = memory.at (id);
            if (cell.consecutive_baseline_support_sessions
                    >= params.tau_baseline_consecutive
                && cell.baseline_support_sessions >= params.tau_baseline_total)
                supported.insert (id);
        }
    return supported;
}

bool
IsMatureCoreForPolarity (PublishState state, EpisodePolarity polarity)
{
    return (polarity == EpisodePolarity::ADDITION
            && state == PublishState::SEMI_STATIC_OCCUPIED)
           || (polarity == EpisodePolarity::REMOVAL
               && state == PublishState::SEMI_STATIC_FREE);
}

} // namespace

double
Clamp01 (double value)
{
    return std::max (0.0, std::min (1.0, value));
}
bool
IsValidTime (double value)
{
    return std::isfinite (value);
}

CellId
CellIndex (const nav_msgs::OccupancyGrid &grid, int x, int y)
{
    return static_cast<CellId> (y * static_cast<int> (grid.info.width) + x);
}

bool
CellCoordinates (const nav_msgs::OccupancyGrid &grid, CellId id, int *x,
                 int *y)
{
    if (id >= grid.data.size () || !x || !y || grid.info.width == 0)
        return false;
    *x = id % grid.info.width;
    *y = id / grid.info.width;
    return true;
}

bool
WorldToCell (const nav_msgs::OccupancyGrid &grid, double wx, double wy,
             CellId *id)
{
    if (!id || grid.info.resolution <= 0.0)
        return false;
    const double yaw = 2.0
                       * std::atan2 (grid.info.origin.orientation.z,
                                     grid.info.origin.orientation.w);
    const double dx = wx - grid.info.origin.position.x;
    const double dy = wy - grid.info.origin.position.y;
    const double local_x = std::cos (yaw) * dx + std::sin (yaw) * dy;
    const double local_y = -std::sin (yaw) * dx + std::cos (yaw) * dy;
    const int x
        = static_cast<int> (std::floor (local_x / grid.info.resolution));
    const int y
        = static_cast<int> (std::floor (local_y / grid.info.resolution));
    if (x < 0 || y < 0 || x >= static_cast<int> (grid.info.width)
        || y >= static_cast<int> (grid.info.height))
        return false;
    *id = CellIndex (grid, x, y);
    return true;
}

void
CellCenter (const nav_msgs::OccupancyGrid &grid, CellId id, double *wx,
            double *wy)
{
    int x = 0, y = 0;
    if (!CellCoordinates (grid, id, &x, &y) || !wx || !wy)
        return;
    const double lx = (x + 0.5) * grid.info.resolution;
    const double ly = (y + 0.5) * grid.info.resolution;
    const double yaw = 2.0
                       * std::atan2 (grid.info.origin.orientation.z,
                                     grid.info.origin.orientation.w);
    *wx = grid.info.origin.position.x + std::cos (yaw) * lx
          - std::sin (yaw) * ly;
    *wy = grid.info.origin.position.y + std::sin (yaw) * lx
          + std::cos (yaw) * ly;
}

std::vector<CellId>
RaycastCells (const nav_msgs::OccupancyGrid &grid, double x0, double y0,
              double x1, double y1)
{
    CellId start, end;
    if (!WorldToCell (grid, x0, y0, &start))
        return {};
    if (!WorldToCell (grid, x1, y1, &end))
        {
            // Clip a beam ending outside the grid to its last in-map sample.
            // This is especially important for +inf/max-range beams near map
            // boundaries.
            bool found = false;
            for (int sample = 999; sample >= 0; --sample)
                {
                    const double ratio = static_cast<double> (sample) / 1000.0;
                    const double x = x0 + ratio * (x1 - x0);
                    const double y = y0 + ratio * (y1 - y0);
                    if (WorldToCell (grid, x, y, &end))
                        {
                            found = true;
                            break;
                        }
                }
            if (!found)
                return {};
        }
    int sx, sy, ex, ey;
    CellCoordinates (grid, start, &sx, &sy);
    CellCoordinates (grid, end, &ex, &ey);
    std::vector<CellId> cells;
    int dx = std::abs (ex - sx), step_x = sx < ex ? 1 : -1;
    int dy = -std::abs (ey - sy), step_y = sy < ey ? 1 : -1;
    int error = dx + dy, x = sx, y = sy;
    while (true)
        {
            cells.push_back (CellIndex (grid, x, y));
            if (x == ex && y == ey)
                break;
            const int twice = 2 * error;
            if (twice >= dy)
                {
                    error += dy;
                    x += step_x;
                }
            if (twice <= dx)
                {
                    error += dx;
                    y += step_y;
                }
        }
    return cells;
}

SessionQuality
EvaluateSessionQuality (const RegistrationResult &r,
                        const AlgorithmParameters &p)
{
    if (r.relocalization_recommended
        || r.translational_error > p.relocalize_translation
        || r.rotational_error > p.relocalize_rotation)
        return SessionQuality::RELOCALIZE;
    if (r.quality >= p.accept_quality_min)
        return SessionQuality::ACCEPT;
    if (r.quality >= p.quarantine_quality_min)
        return SessionQuality::QUARANTINE;
    return SessionQuality::REJECT;
}

std::unordered_set<CellId>
BoundaryUncertaintyCells (const nav_msgs::OccupancyGrid &reference,
                          double radius)
{
    std::unordered_set<CellId> result;
    if (radius <= 0.0 || reference.info.resolution <= 0.0)
        return result;
    const int cells = static_cast<int> (
        std::ceil (radius / reference.info.resolution));
    const double radius_squared
        = std::pow (radius / reference.info.resolution, 2.0);
    for (int y = 0; y < static_cast<int> (reference.info.height); ++y)
        for (int x = 0; x < static_cast<int> (reference.info.width); ++x)
            {
                const CellId id = CellIndex (reference, x, y);
                if (reference.data[id] < 0)
                    continue;
                const bool occupied = IsOccupied (reference, id);
                bool boundary = false;
                for (int dy = -cells; dy <= cells && !boundary; ++dy)
                    for (int dx = -cells; dx <= cells; ++dx)
                        {
                            if (dx * dx + dy * dy > radius_squared)
                                continue;
                            const int nx = x + dx, ny = y + dy;
                            if (nx < 0 || ny < 0
                                || nx >= static_cast<int> (
                                       reference.info.width)
                                || ny >= static_cast<int> (
                                       reference.info.height))
                                continue;
                            const CellId neighbor
                                = CellIndex (reference, nx, ny);
                            if (reference.data[neighbor] >= 0
                                && IsOccupied (reference, neighbor)
                                       != occupied)
                                {
                                    boundary = true;
                                    break;
                                }
                        }
                if (boundary)
                    result.insert (id);
            }
    return result;
}

EvidenceMap
BuildSessionEvidence (const std::vector<SessionScan> &scans,
                      std::uint64_t session_id,
                      const nav_msgs::OccupancyGrid &grid,
                      const nav_msgs::OccupancyGrid &reference,
                      const RegistrationResult &registration,
                      const AlgorithmParameters &p, SessionQuality *quality)
{
    const SessionQuality q = EvaluateSessionQuality (registration, p);
    if (quality)
        *quality = q;
    EvidenceMap result;
    if (q == SessionQuality::REJECT || scans.empty ())
        return result;
    const auto boundary_cells = BoundaryUncertaintyCells (
        reference, p.boundary_uncertainty_radius);
    const double start = scans.front ().timestamp,
                 end = scans.back ().timestamp;
    std::unordered_set<CellId> geometrically_occluded;
    auto ensure = [&] (CellId id) -> CellEvidence &
        {
            auto inserted = result.emplace (id, CellEvidence{});
            auto &e = inserted.first->second;
            e.cell_id = id;
            e.session_id = session_id;
            e.t_start = start;
            e.t_end = end;
            return e;
        };
    for (const auto &scan : scans)
        {
            if (scan.pose_quality < p.pose_quality_min)
                continue;
            const std::size_t count
                = std::min (scan.ranges.size (), scan.angles.size ());
            for (std::size_t b = 0; b < count; ++b)
                {
                    const float range = scan.ranges[b];
                    if (std::isnan (range) || range < scan.range_min)
                        continue;
                    const bool hit
                        = std::isfinite (range) && range < scan.range_max;
                    const double ray_range = hit ? range : scan.range_max;
                    const double angle = scan.pose.theta + scan.angles[b];
                    const double ex
                        = scan.pose.x + std::cos (angle) * ray_range;
                    const double ey
                        = scan.pose.y + std::sin (angle) * ray_range;
                    auto cells = RaycastCells (grid, scan.pose.x, scan.pose.y,
                                               ex, ey);
                    if (cells.empty ())
                        continue;
                    CellId endpoint = cells.back ();
                    std::size_t free_count = cells.size ();
                    if (hit)
                        {
                            // A hit can fall one or more raster cells inside
                            // a thick reference wall. Do not interpret the
                            // endpoint neighbourhood as evidence that the
                            // wall's near face has been removed. A real
                            // removal remains observable when a ray travels
                            // farther than this clearance beyond the old wall.
                            const std::size_t clearance_cells
                                = static_cast<std::size_t> (std::ceil (
                                    std::max (0.0,
                                              p.hit_endpoint_clearance)
                                    / std::max (
                                        1e-9,
                                        static_cast<double> (
                                            grid.info.resolution))));
                            const std::size_t excluded
                                = std::min (cells.size (),
                                            clearance_cells + 1);
                            free_count = cells.size () - excluded;
                        }
                    bool behind_reference_obstacle = false;
                    for (std::size_t n = 0; n < free_count; ++n)
                        {
                            ensure (cells[n]);
                            if (behind_reference_obstacle)
                                {
                                    geometrically_occluded.insert (cells[n]);
                                    continue;
                                }
                            auto &e = ensure (cells[n]);
                            e.f += p.free_weight;
                            e.u += p.visibility_weight;
                            if (IsOccupied (reference, cells[n]))
                                behind_reference_obstacle = true;
                        }
                    if (hit)
                        {
                            ensure (endpoint);
                            if (behind_reference_obstacle)
                                geometrically_occluded.insert (endpoint);
                            else
                                {
                                    auto &e = ensure (endpoint);
                                    e.h += p.hit_weight;
                                    e.u += p.visibility_weight;
                                }
                        }
                }
        }
    for (auto &pair : result)
        {
            auto &e = pair.second;
            e.rho = (p.hit_weight * e.h)
                    / (p.hit_weight * e.h + p.free_weight * e.f + 1e-9);
            const bool direct
                = e.u >= p.u_min
                  && (e.h > p.h_min_direct || e.f > p.f_min_direct);
            if (direct && e.h > p.h_conflict && e.f > p.f_conflict
                && std::abs (e.rho - 0.5) < p.rho_conflict)
                e.status = EvidenceStatus::UNCERTAIN;
            else if (direct && e.rho > p.rho_occ)
                e.status = EvidenceStatus::OBSERVED_OCCUPIED;
            else if (direct && e.rho < p.rho_free)
                e.status = EvidenceStatus::OBSERVED_FREE;
            else if (direct)
                e.status = EvidenceStatus::UNCERTAIN;
            else if (geometrically_occluded.count (e.cell_id))
                e.status = EvidenceStatus::OCCLUDED;
            else
                e.status = EvidenceStatus::UNVISITED;
            e.pose_quality = Clamp01 (
                registration.quality
                * (boundary_cells.count (e.cell_id)
                       ? p.boundary_evidence_weight
                       : 1.0));
            const double conflict
                = 2.0 * std::min (e.h, e.f) / std::max (1e-9, e.h + e.f);
            e.consistency = Clamp01 (1.0 - conflict);
        }
    return result;
}

TemporalMemory
InitializeTemporalMemory (const nav_msgs::OccupancyGrid &map, double time,
                          const AlgorithmParameters &p)
{
    TemporalMemory memory;
    for (CellId id = 0; id < map.data.size (); ++id)
        {
            if (map.data[id] < 0)
                continue;
            TemporalCellState cell;
            cell.cell_id = id;
            cell.initial_state = cell.reference_state
                = ReferenceFromValue (map.data[id]);
            cell.publish_state = StableFromReference (cell.reference_state);
            cell.last_change_time = time;
            const double probability
                = cell.reference_state == ReferenceState::OCCUPIED
                      ? p.p_init_occ
                      : p.p_init_free;
            for (double tau : p.scale_taus)
                {
                    TemporalScaleState scale;
                    scale.tau = tau;
                    scale.alpha = p.kappa0 * probability;
                    scale.beta = p.kappa0 * (1.0 - probability);
                    scale.p_mean
                        = (p.alpha0 + scale.alpha)
                          / (p.alpha0 + p.beta0 + scale.alpha + scale.beta);
                    scale.confidence_at_last_observation
                        = scale.alpha + scale.beta;
                    scale.last_evidence_time = scale.last_valid_discrete_time
                        = time;
                    scale.last_valid_discrete_state
                        = cell.reference_state == ReferenceState::OCCUPIED
                              ? DiscreteState::OCCUPIED
                              : DiscreteState::FREE;
                    scale.last_session_valid_for_dwell = true;
                    cell.scales.push_back (scale);
                }
            memory.emplace (id, cell);
        }
    return memory;
}

double
EffectiveConfidence (const TemporalScaleState &scale, double time)
{
    const double dt = std::max (0.0, time - scale.last_evidence_time);
    return scale.confidence_at_last_observation
           * std::exp (-dt / std::max (1e-9, scale.tau));
}

DiscreteState
DiscretizeProbability (double value, const AlgorithmParameters &p)
{
    if (value > p.theta_occ)
        return DiscreteState::OCCUPIED;
    if (value < p.theta_free)
        return DiscreteState::FREE;
    return DiscreteState::UNCERTAIN;
}

void
ResetCurrentEpisode (TemporalCellState *state)
{
    if (!state)
        return;
    state->current_episode_polarity = EpisodePolarity::NONE;
    state->episode_occ_sessions = state->episode_free_sessions = 0;
    state->episode_support_sessions = state->episode_contradiction_sessions
        = 0;
    state->consecutive_contradiction_sessions = 0;
    state->support_visit_count = state->contradiction_visit_count = 0;
    state->episode_start_time = state->last_episode_support_time = kNoTime;
    state->last_support_visit_time
        = state->last_contradiction_visit_time = kNoTime;
    state->accumulated_visible_time = 0.0;
    state->max_observation_gap = 0.0;
    state->has_pending_region_target = false;
    state->consecutive_region_decisions = 0;
    for (auto &scale : state->scales)
        ResetScaleEpisode (&scale);
}

void
ResetBaselineRecoveryEvidence (TemporalCellState *state)
{
    if (!state)
        return;
    state->baseline_support_sessions
        = state->consecutive_baseline_support_sessions = 0;
}

std::unordered_set<CellId>
UpdateTemporalMemory (const EvidenceMap &evidence, double time,
                      SessionQuality quality, const AlgorithmParameters &p,
                      TemporalMemory *memory)
{
    std::unordered_set<CellId> changed;
    if (!memory || quality != SessionQuality::ACCEPT)
        return changed;
    for (auto &pair : *memory)
        {
            auto found = evidence.find (pair.first);
            if (found == evidence.end ()
                || found->second.status == EvidenceStatus::UNVISITED
                || found->second.status == EvidenceStatus::OCCLUDED
                || found->second.status == EvidenceStatus::UNCERTAIN)
                {
                    for (auto &scale : pair.second.scales)
                        scale.last_session_valid_for_dwell = false;
                    continue;
                }
            auto &state = pair.second;
            const auto &e = found->second;
            UpdateEpisode (&state, e, time, p);
            const double weight = Clamp01 (e.pose_quality * e.consistency
                                           * std::min (1.0, e.u / p.u0));
            for (auto &scale : state.scales)
                {
                    const double dt
                        = std::max (0.0, time - scale.last_evidence_time);
                    const double decay
                        = std::exp (-dt / std::max (1e-9, scale.tau));
                    const double alpha = decay * scale.alpha + weight * e.rho;
                    const double beta
                        = decay * scale.beta + weight * (1.0 - e.rho);
                    const double probability
                        = (p.alpha0 + alpha)
                          / (p.alpha0 + p.beta0 + alpha + beta);
                    const DiscreteState binary
                        = DiscretizeProbability (probability, p);
                    if (binary == DiscreteState::UNCERTAIN)
                        {
                            scale.alpha = alpha;
                            scale.beta = beta;
                            scale.p_mean = probability;
                            scale.confidence_at_last_observation
                                = alpha + beta;
                            scale.last_evidence_time = time;
                            scale.last_session_valid_for_dwell = false;
                            continue;
                        }
                    if (state.current_episode_polarity
                        != EpisodePolarity::NONE)
                        {
                            const double gap = std::max (
                                0.0, time - scale.last_valid_discrete_time);
                            if (!scale.episode_has_valid_discrete)
                                {
                                    if (SupportsEpisode (
                                            binary,
                                            state.current_episode_polarity))
                                        {
                                            scale.current_dwell_time = 0.0;
                                            scale.episode_has_valid_discrete
                                                = true;
                                        }
                                    else
                                        scale.last_session_valid_for_dwell
                                            = false;
                                }
                            else if (binary != scale.last_valid_discrete_state)
                                {
                                    ++scale.adjacent_valid_count;
                                    ++scale.episode_switch_count;
                                    scale.current_dwell_time = 0.0;
                                }
                            else
                                {
                                    ++scale.adjacent_valid_count;
                                    scale.current_dwell_time
                                        = scale.last_session_valid_for_dwell
                                                  && gap <= p.dwell_gap_max
                                              ? scale.current_dwell_time + gap
                                              : 0.0;
                                }
                            scale.switch_rate
                                = static_cast<double> (
                                      scale.episode_switch_count)
                                  / std::max<std::uint32_t> (
                                      1, scale.adjacent_valid_count);
                        }
                    scale.alpha = alpha;
                    scale.beta = beta;
                    scale.p_mean = probability;
                    scale.confidence_at_last_observation = alpha + beta;
                    scale.last_evidence_time = time;
                    scale.last_valid_discrete_time = time;
                    scale.last_valid_discrete_state = binary;
                    scale.last_session_valid_for_dwell
                        = state.current_episode_polarity
                              == EpisodePolarity::NONE
                          || scale.episode_has_valid_discrete;
                }
            changed.insert (pair.first);
        }
    return changed;
}

CandidateCells
SelectCandidateCells (const TemporalMemory &memory, double time,
                      const AlgorithmParameters &p)
{
    CandidateCells result;
    for (const auto &pair : memory)
        {
            const auto &cell = pair.second;
            if (cell.scales.empty ())
                continue;
            const std::size_t mid
                = std::min<std::size_t> (1, cell.scales.size () - 1);
            const auto &scale = cell.scales[mid];
            const double confidence = EffectiveConfidence (scale, time);
            if (cell.reference_state == ReferenceState::FREE
                && ((scale.p_mean > p.p_add && confidence > p.c_min)
                    || cell.publish_state == PublishState::ADD_CANDIDATE
                    || cell.publish_state == PublishState::SEMI_STATIC_OCCUPIED
                    || cell.publish_state == PublishState::UNCERTAIN))
                result.additions.insert (pair.first);
            if (cell.reference_state == ReferenceState::OCCUPIED
                && ((scale.p_mean < p.p_remove && confidence > p.c_min)
                    || cell.publish_state == PublishState::REMOVE_CANDIDATE
                    || cell.publish_state == PublishState::SEMI_STATIC_FREE
                    || cell.publish_state == PublishState::UNCERTAIN))
                result.removals.insert (pair.first);
        }
    return result;
}

std::vector<RegionCandidate>
BuildAndAssociateRegions (const CandidateCells &candidates,
                          const nav_msgs::OccupancyGrid &grid,
                          const TemporalMemory &memory,
                          const std::vector<RegionCandidate> &previous,
                          double time, const AlgorithmParameters &p)
{
    std::vector<RegionCandidate> result;
    std::uint64_t next_id = 1;
    auto build = [&] (const std::unordered_set<CellId> &source,
                      EpisodePolarity polarity)
        {
            std::unordered_set<CellId> remaining = source;
            while (!remaining.empty ())
                {
                    RegionCandidate region;
                    region.region_id = next_id++;
                    region.polarity = polarity;
                    std::queue<CellId> queue;
                    queue.push (*remaining.begin ());
                    remaining.erase (*remaining.begin ());
                    while (!queue.empty ())
                        {
                            const CellId id = queue.front ();
                            queue.pop ();
                            region.cell_ids.insert (id);
                            int x, y;
                            if (!CellCoordinates (grid, id, &x, &y))
                                continue;
                            const int nx[4] = { x - 1, x + 1, x, x };
                            const int ny[4] = { y, y, y - 1, y + 1 };
                            for (int n = 0; n < 4; ++n)
                                if (nx[n] >= 0 && ny[n] >= 0
                                    && nx[n]
                                           < static_cast<int> (grid.info.width)
                                    && ny[n] < static_cast<int> (
                                           grid.info.height))
                                    {
                                        CellId neighbor
                                            = CellIndex (grid, nx[n], ny[n]);
                                        auto it = remaining.find (neighbor);
                                        if (it != remaining.end ())
                                            {
                                                queue.push (neighbor);
                                                remaining.erase (it);
                                            }
                                    }
                        }
                    region.area = region.cell_ids.size ()
                                  * grid.info.resolution
                                  * grid.info.resolution;
                    std::size_t boundary_edges = 0, agreeing = 0,
                                conflicting = 0, supported = 0;
                    int min_x = static_cast<int> (grid.info.width),
                        min_y = static_cast<int> (grid.info.height);
                    int max_x = 0, max_y = 0;
                    for (CellId id : region.cell_ids)
                        {
                            int x, y;
                            CellCoordinates (grid, id, &x, &y);
                            min_x = std::min (min_x, x);
                            min_y = std::min (min_y, y);
                            max_x = std::max (max_x, x);
                            max_y = std::max (max_y, y);
                            const int nx[4] = { x - 1, x + 1, x, x };
                            const int ny[4] = { y, y, y - 1, y + 1 };
                            for (int n = 0; n < 4; ++n)
                                {
                                    if (nx[n] < 0 || ny[n] < 0
                                        || nx[n] >= static_cast<int> (
                                               grid.info.width)
                                        || ny[n] >= static_cast<int> (
                                               grid.info.height)
                                        || !region.cell_ids.count (
                                            CellIndex (grid, nx[n], ny[n])))
                                        ++boundary_edges;
                                }
                            const auto it = memory.find (id);
                            if (it == memory.end ())
                                continue;
                            if (it->second.current_episode_polarity
                                == polarity)
                                ++agreeing;
                            if (EpisodeConflictRatio (it->second) > 0.5)
                                ++conflicting;
                            if (it->second.episode_support_sessions
                                >= p.tau_cell_episode_support)
                                {
                                    ++supported;
                                    if (EffectiveConfidence (
                                            it->second.scales.back (), time)
                                        > p.c_min)
                                        region.commit_mask.insert (id);
                                }
                        }
                    region.perimeter = boundary_edges * grid.info.resolution;
                    const double box_width = max_x - min_x + 1.0;
                    const double box_height = max_y - min_y + 1.0;
                    region.aspect_ratio
                        = std::max (box_width, box_height)
                          / std::max (1.0, std::min (box_width, box_height));
                    region.boundary_continuity
                        = 1.0 / (1.0 + region.perimeter);
                    region.cell_state_consistency
                        = static_cast<double> (agreeing)
                          / std::max<std::size_t> (1, region.cell_ids.size ());
                    region.session_support
                        = static_cast<double> (supported)
                          / std::max<std::size_t> (1, region.cell_ids.size ());
                    region.current_spatial_conflict_ratio
                        = static_cast<double> (conflicting)
                          / std::max<std::size_t> (1, region.cell_ids.size ());
                    region.spatial_score = Clamp01 (
                        0.5 * region.cell_state_consistency
                        + 0.5
                              * std::min (1.0,
                                          region.area
                                              / std::max (1e-9, p.area_min)));
                    double best = 0.0;
                    for (const auto &old : previous)
                        if (old.polarity == polarity)
                            {
                                const double overlap = IoU (region, old);
                                if (overlap > best)
                                    {
                                        best = overlap;
                                        region.associated_previous_region_id
                                            = old.region_id;
                                    }
                            }
                    region.has_associated_previous = best > p.tau_iou;
                    result.push_back (region);
                }
        };
    build (candidates.additions, EpisodePolarity::ADDITION);
    build (candidates.removals, EpisodePolarity::REMOVAL);
    return result;
}

HysteresisProposal
ProposeHysteresis (const TemporalCellState &cell, PublishState target,
                   EpisodePolarity polarity, const AlgorithmParameters &p)
{
    HysteresisProposal result;
    const PublishState baseline = StableFromReference (cell.reference_state);
    if (target == baseline || target == PublishState::UNCERTAIN)
        {
            result.new_publish_state = target;
            return result;
        }
    const auto path = Path (polarity);
    PublishState next = CandidateFor (polarity);
    auto old_it = std::find (path.begin (), path.end (), cell.publish_state);
    auto target_it = std::find (path.begin (), path.end (), target);
    if (cell.publish_state == PublishState::UNCERTAIN || old_it == path.end ())
        next = CandidateFor (polarity);
    else if (target_it == path.end () || old_it == target_it)
        next = cell.publish_state;
    else
        next = *(old_it + (old_it < target_it ? 1 : -1));
    if (next == cell.publish_state)
        {
            result.new_publish_state = cell.publish_state;
            return result;
        }
    result.has_new_pending_target = true;
    result.new_pending_target = next;
    result.new_decision_count
        = cell.has_pending_region_target && cell.pending_region_target == next
              ? cell.consecutive_region_decisions + 1
              : 1;
    if (result.new_decision_count
        >= RequiredDecisions (cell.publish_state, next, p))
        {
            result.new_publish_state = next;
            result.has_new_pending_target = false;
            result.new_decision_count = 0;
        }
    else
        result.new_publish_state = cell.publish_state;
    return result;
}

VersionedMapStore::VersionedMapStore (const nav_msgs::OccupancyGrid &map)
    : current_map_ (map)
{
    versions_.push_back (map);
}
std::uint64_t
VersionedMapStore::currentVersion () const
{
    std::lock_guard<std::mutex> l (mutex_);
    return current_version_;
}
const nav_msgs::OccupancyGrid &
VersionedMapStore::currentMap () const
{
    return current_map_;
}
const std::vector<SemanticDelta> &
VersionedMapStore::deltas () const
{
    return deltas_;
}
bool
VersionedMapStore::checkout (std::uint64_t version,
                             nav_msgs::OccupancyGrid *map) const
{
    std::lock_guard<std::mutex> l (mutex_);
    if (!map || version >= versions_.size ())
        return false;
    *map = versions_[version];
    return true;
}

bool
VersionedMapStore::activate (std::uint64_t version, std::string *error)
{
    std::lock_guard<std::mutex> lock (mutex_);
    if (version >= versions_.size ())
        {
            if (error)
                *error = "requested map version does not exist";
            return false;
        }
    current_map_ = versions_[version];
    current_version_ = version;
    return true;
}

bool
VersionedMapStore::restore (const nav_msgs::OccupancyGrid &map,
                            std::uint64_t version, std::string *error)
{
    std::lock_guard<std::mutex> lock (mutex_);
    if (version >= versions_.size ())
        {
            if (error)
                *error = "checkpoint map version does not exist in this store";
            return false;
        }
    if (map.data.size () != current_map_.data.size ())
        {
            if (error)
                *error = "checkpoint grid geometry is incompatible";
            return false;
        }
    current_map_ = map;
    current_version_ = version;
    versions_[version] = map;
    return true;
}

bool
VersionedMapStore::applyPendingUpdatesAtomically (
    const std::vector<PendingUpdate> &updates, std::uint64_t session_id,
    double timestamp, const std::string &algorithm_version,
    TemporalMemory *memory, SemanticDelta *output, std::string *error)
{
    if (!memory)
        {
            if (error)
                *error = "null temporal memory";
            return false;
        }
    std::lock_guard<std::mutex> lock (mutex_);
    TemporalMemory memory_copy = *memory;
    nav_msgs::OccupancyGrid map_copy = current_map_;
    SemanticDelta delta;
    delta.transaction_id = next_transaction_id_;
    delta.source_session_id = session_id;
    delta.timestamp = timestamp;
    delta.parent_map_version = current_version_;
    delta.new_map_version = current_version_;
    delta.algorithm_version = algorithm_version;
    bool reference_changed = false;
    try
        {
            for (const auto &update : updates)
                {
                    auto it = memory_copy.find (update.cell_id);
                    if (it == memory_copy.end ()
                        || it->second.publish_state
                               != update.expected_old_publish_state)
                        throw std::runtime_error (
                            "stale or missing pending update");
                    auto &cell = it->second;
                    cell.has_pending_region_target
                        = update.has_new_pending_target;
                    cell.pending_region_target = update.new_pending_target;
                    cell.consecutive_region_decisions
                        = update.new_decision_count;
                    if (cell.publish_state == update.new_publish_state)
                        continue;
                    DeltaEntry entry;
                    entry.cell_id = update.cell_id;
                    entry.old_publish_state = cell.publish_state;
                    entry.new_publish_state = update.new_publish_state;
                    entry.old_reference_state = cell.reference_state;
                    entry.polarity = update.polarity;
                    entry.region_id = update.region_id;
                    cell.publish_state = update.new_publish_state;
                    ReferenceState next_ref = cell.reference_state;
                    if (cell.publish_state == PublishState::STABLE_OCCUPIED)
                        next_ref = ReferenceState::OCCUPIED;
                    else if (cell.publish_state == PublishState::STABLE_FREE)
                        next_ref = ReferenceState::FREE;
                    const bool returned
                        = next_ref == cell.reference_state
                          && cell.publish_state
                                 == StableFromReference (cell.reference_state);
                    if (next_ref != cell.reference_state)
                        {
                            if (update.cell_id >= map_copy.data.size ())
                                throw std::runtime_error ("cell outside map");
                            map_copy.data[update.cell_id]
                                = next_ref == ReferenceState::OCCUPIED ? 100
                                                                       : 0;
                            cell.reference_state = next_ref;
                            reference_changed = true;
                            ResetCurrentEpisode (&cell);
                            ResetBaselineRecoveryEvidence (&cell);
                        }
                    else if (returned)
                        {
                            ResetCurrentEpisode (&cell);
                            ResetBaselineRecoveryEvidence (&cell);
                        }
                    entry.new_reference_state = next_ref;
                    delta.entries.push_back (entry);
                }
        }
    catch (const std::exception &exception)
        {
            if (error)
                *error = exception.what ();
            return false;
        }
    *memory = std::move (memory_copy);
    current_map_ = std::move (map_copy);
    if (!delta.entries.empty ())
        {
            ++next_transaction_id_;
            if (reference_changed)
                {
                    ++current_version_;
                    versions_.push_back (current_map_);
                }
            delta.new_map_version = current_version_;
            deltas_.push_back (delta);
            if (output)
                *output = delta;
        }
    else if (output)
        *output = SemanticDelta{};
    return true;
}

bool
UpdateFSM (const std::vector<RegionCandidate> &regions,
           std::uint64_t session_id, double time, const std::string &version,
           const AlgorithmParameters &p, TemporalMemory *memory,
           VersionedMapStore *store, SemanticDelta *delta, std::string *error)
{
    if (!memory || !store)
        return false;
    std::vector<PendingUpdate> updates;
    std::unordered_set<CellId> expired_candidates;
    if (p.candidate_stale_timeout > 0.0)
        {
            for (const auto &pair : *memory)
                {
                    const auto &cell = pair.second;
                    const bool candidate
                        = cell.publish_state == PublishState::ADD_CANDIDATE
                          || cell.publish_state
                                 == PublishState::REMOVE_CANDIDATE;
                    if (!candidate
                        || !IsValidTime (cell.last_episode_support_time)
                        || time - cell.last_episode_support_time
                               <= p.candidate_stale_timeout)
                        continue;
                    PendingUpdate update;
                    update.cell_id = pair.first;
                    update.expected_old_publish_state = cell.publish_state;
                    update.new_publish_state
                        = StableFromReference (cell.reference_state);
                    update.polarity = cell.current_episode_polarity;
                    updates.push_back (update);
                    expired_candidates.insert (pair.first);
                }
        }
    for (const auto &region : regions)
        {
            const auto active = ActiveCells (region, *memory);
            const bool has_active = !active.empty ();
            if (region.area < p.area_min && !has_active)
                continue;
            const auto baseline_supported
                = BaselineSupportedCells (active, *memory, p);
            const bool strong_baseline
                = has_active
                  && static_cast<double> (baseline_supported.size ())
                             / active.size ()
                         >= p.tau_baseline_region_fraction;
            PublishState target;
            if (strong_baseline)
                target = StableFromReference (
                    memory->at (*active.begin ()).reference_state);
            else if (region.cell_state_consistency < p.consistency_min)
                {
                    if (!has_active)
                        continue;
                    target = PublishState::UNCERTAIN;
                }
            else if (region.current_spatial_conflict_ratio
                     > p.current_spatial_conflict_max)
                target = PublishState::UNCERTAIN;
            else
                target = EvaluateRegion (region, *memory, time, p);
            std::set<CellId> cells;
            if (strong_baseline)
                cells = baseline_supported;
            else if (target == PublishState::UNCERTAIN)
                cells = active;
            else
                cells = region.commit_mask;
            for (CellId id : cells)
                {
                    if (expired_candidates.count (id))
                        continue;
                    auto &cell = memory->at (id);
                    HysteresisProposal proposal;
                    const bool protect_mature_core
                        = (target == CandidateFor (region.polarity)
                           || target == PublishState::UNCERTAIN)
                          && IsMatureCoreForPolarity (cell.publish_state,
                                                     region.polarity);
                    if (protect_mature_core)
                        {
                            // A connected candidate may grow when a newly
                            // observed boundary joins it.  The weak boundary
                            // must not dilute the aggregate decision and
                            // demote an already mature core.  Cancel any
                            // partially accumulated candidate downgrade too.
                            proposal.new_publish_state = cell.publish_state;
                        }
                    else
                        proposal = ProposeHysteresis (
                            cell, target, region.polarity, p);
                    if (proposal.new_publish_state == cell.publish_state
                        && proposal.has_new_pending_target
                               == cell.has_pending_region_target
                        && (!proposal.has_new_pending_target
                            || proposal.new_pending_target
                                   == cell.pending_region_target)
                        && proposal.new_decision_count
                               == cell.consecutive_region_decisions)
                        continue;
                    PendingUpdate update;
                    update.cell_id = id;
                    update.expected_old_publish_state = cell.publish_state;
                    update.new_publish_state = proposal.new_publish_state;
                    update.has_new_pending_target
                        = proposal.has_new_pending_target;
                    update.new_pending_target = proposal.new_pending_target;
                    update.new_decision_count = proposal.new_decision_count;
                    update.region_id = region.region_id;
                    update.polarity = region.polarity;
                    updates.push_back (update);
                }
        }
    if (updates.empty ())
        {
            if (delta)
                *delta = SemanticDelta{};
            return true;
        }
    return store->applyPendingUpdatesAtomically (
        updates, session_id, time, version, memory, delta, error);
}

PublishedMaps
BuildPublishedMaps (const TemporalMemory &memory,
                    const nav_msgs::OccupancyGrid &reference,
                    const std::unordered_set<CellId> &obstacles,
                    const std::unordered_set<CellId> &confirmed_free,
                    double now, const AlgorithmParameters &p)
{
    PublishedMaps maps;
    maps.localization = reference;
    maps.planning = reference;
    maps.stability_mask.assign (reference.data.size (), 1.0F);
    for (const auto &pair : memory)
        {
            const auto &cell = pair.second;
            if (pair.first >= reference.data.size ())
                continue;
            if (IsActive (cell.publish_state))
                maps.stability_mask[pair.first]
                    = p.localization_candidate_weight;
            const double confidence
                = cell.scales.empty ()
                      ? 0.0
                      : EffectiveConfidence (cell.scales.back (), now);
            if (cell.publish_state == PublishState::SEMI_STATIC_OCCUPIED
                && confidence > p.theta_plan_occ)
                maps.planning.data[pair.first] = 100;
            else if (cell.publish_state == PublishState::SEMI_STATIC_FREE
                     && confidence > p.theta_plan_free
                     && confirmed_free.count (pair.first))
                maps.planning.data[pair.first] = 0;
        }
    for (CellId id : obstacles)
        if (id < maps.planning.data.size ())
            maps.planning.data[id] = 100;
    return maps;
}

LifelongMapEngine::LifelongMapEngine (const nav_msgs::OccupancyGrid &map,
                                      double time, AlgorithmParameters params,
                                      std::string version)
    : params_ (std::move (params)), algorithm_version_ (std::move (version)),
      memory_ (InitializeTemporalMemory (map, time, params_)), map_store_ (map)
{
}

bool
LifelongMapEngine::processSession (const std::vector<SessionScan> &scans,
                                   std::uint64_t session_id,
                                   const RegistrationResult &registration,
                                   SemanticDelta *delta, std::string *error)
{
    last_statistics_ = SessionStatistics{};
    last_confirmed_free_.clear ();
    if (updater_paused_)
        {
            if (error)
                *error = "temporal updater is paused after map activation";
            return false;
        }
    SessionQuality quality;
    EvidenceMap evidence = BuildSessionEvidence (
        scans, session_id, map_store_.currentMap (), map_store_.currentMap (),
        registration, params_, &quality);
    last_quality_ = quality;
    for (const auto &pair : evidence)
        {
            switch (pair.second.status)
                {
                case EvidenceStatus::OBSERVED_OCCUPIED:
                    ++last_statistics_.observed_cells;
                    ++last_statistics_.occupied_evidence_cells;
                    break;
                case EvidenceStatus::OBSERVED_FREE:
                    ++last_statistics_.observed_cells;
                    ++last_statistics_.free_evidence_cells;
                    break;
                case EvidenceStatus::UNCERTAIN:
                    ++last_statistics_.observed_cells;
                    ++last_statistics_.uncertain_evidence_cells;
                    break;
                case EvidenceStatus::OCCLUDED:
                    ++last_statistics_.occluded_cells;
                    break;
                case EvidenceStatus::UNVISITED:
                    break;
                }
        }
    if (quality == SessionQuality::QUARANTINE)
        quarantine_.push_back (std::move (evidence));
    if (quality != SessionQuality::ACCEPT)
        {
            if (delta)
                *delta = SemanticDelta{};
            return true;
        }
    for (const auto &pair : evidence)
        if (pair.second.status == EvidenceStatus::OBSERVED_FREE)
            last_confirmed_free_.insert (pair.first);
    const double time = scans.empty () ? 0.0 : scans.back ().timestamp;
    UpdateTemporalMemory (evidence, time, quality, params_, &memory_);
    const CandidateCells candidates
        = SelectCandidateCells (memory_, time, params_);
    last_statistics_.addition_candidate_cells
        = candidates.additions.size ();
    last_statistics_.removal_candidate_cells = candidates.removals.size ();
    auto regions
        = BuildAndAssociateRegions (candidates, map_store_.currentMap (),
                                    memory_, previous_regions_, time, params_);
    for (const auto &region : regions)
        {
            if (region.polarity == EpisodePolarity::ADDITION)
                ++last_statistics_.addition_regions;
            else if (region.polarity == EpisodePolarity::REMOVAL)
                ++last_statistics_.removal_regions;
        }
    const bool ok = UpdateFSM (regions, session_id, time, algorithm_version_,
                               params_, &memory_, &map_store_, delta, error);
    if (ok)
        previous_regions_ = std::move (regions);
    return ok;
}

PublishedMaps
LifelongMapEngine::publishedMaps (
    const std::unordered_set<CellId> &obstacles,
    const std::unordered_set<CellId> &confirmed_free, double now) const
{
    return BuildPublishedMaps (memory_, map_store_.currentMap (), obstacles,
                               confirmed_free, now, params_);
}

bool
LifelongMapEngine::checkout (std::uint64_t version,
                             nav_msgs::OccupancyGrid *map) const
{
    return map_store_.checkout (version, map);
}

bool
LifelongMapEngine::activateMapVersion (std::uint64_t version,
                                       std::string *error)
{
    if (!map_store_.activate (version, error))
        return false;
    last_confirmed_free_.clear ();
    updater_paused_ = true;
    return true;
}

bool
LifelongMapEngine::rebaseMemory (double timestamp, std::string *error)
{
    const auto &map = map_store_.currentMap ();
    if (map.data.size () == 0)
        {
            if (error)
                *error = "cannot rebase against an empty map";
            return false;
        }
    for (auto &pair : memory_)
        {
            if (pair.first >= map.data.size () || map.data[pair.first] < 0)
                continue;
            auto &cell = pair.second;
            cell.reference_state = ReferenceFromValue (map.data[pair.first]);
            cell.publish_state = StableFromReference (cell.reference_state);
            cell.last_change_time = timestamp;
            ResetCurrentEpisode (&cell);
            ResetBaselineRecoveryEvidence (&cell);
        }
    previous_regions_.clear ();
    last_confirmed_free_.clear ();
    updater_paused_ = false;
    return true;
}

LifelongMapEngine::Checkpoint
LifelongMapEngine::checkpoint () const
{
    Checkpoint result;
    result.map_version = map_store_.currentVersion ();
    result.reference_map = map_store_.currentMap ();
    result.memory = memory_;
    result.previous_regions = previous_regions_;
    result.quarantine = quarantine_;
    return result;
}

bool
LifelongMapEngine::restoreSystem (const Checkpoint &saved, std::string *error)
{
    if (!map_store_.restore (saved.reference_map, saved.map_version, error))
        return false;
    memory_ = saved.memory;
    previous_regions_ = saved.previous_regions;
    quarantine_ = saved.quarantine;
    last_confirmed_free_.clear ();
    updater_paused_ = false;
    return true;
}

} // namespace lifelong_map_maintain
