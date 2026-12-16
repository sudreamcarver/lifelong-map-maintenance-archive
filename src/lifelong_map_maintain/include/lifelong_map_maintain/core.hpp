#pragma once

#include <functional>
#include <mutex>
#include <unordered_set>

#include "lifelong_map_maintain/types.hpp"

namespace lifelong_map_maintain
{

double Clamp01 (double value);
bool IsValidTime (double value);
CellId CellIndex (const nav_msgs::OccupancyGrid &grid, int x, int y);
bool CellCoordinates (const nav_msgs::OccupancyGrid &grid, CellId id, int *x,
                      int *y);
bool WorldToCell (const nav_msgs::OccupancyGrid &grid, double wx, double wy,
                  CellId *id);
void CellCenter (const nav_msgs::OccupancyGrid &grid, CellId id, double *wx,
                 double *wy);
std::vector<CellId> RaycastCells (const nav_msgs::OccupancyGrid &grid,
                                  double x0, double y0, double x1, double y1);

SessionQuality EvaluateSessionQuality (const RegistrationResult &registration,
                                       const AlgorithmParameters &params);
EvidenceMap BuildSessionEvidence (const std::vector<SessionScan> &scans,
                                  std::uint64_t session_id,
                                  const nav_msgs::OccupancyGrid &tracking_grid,
                                  const nav_msgs::OccupancyGrid &reference_map,
                                  const RegistrationResult &registration,
                                  const AlgorithmParameters &params,
                                  SessionQuality *quality);

TemporalMemory
InitializeTemporalMemory (const nav_msgs::OccupancyGrid &initial_map,
                          double initial_time,
                          const AlgorithmParameters &params);
double EffectiveConfidence (const TemporalScaleState &scale,
                            double query_time);
DiscreteState DiscretizeProbability (double probability,
                                     const AlgorithmParameters &params);
void ResetCurrentEpisode (TemporalCellState *state);
void ResetBaselineRecoveryEvidence (TemporalCellState *state);
std::unordered_set<CellId> UpdateTemporalMemory (
    const EvidenceMap &evidence, double session_time, SessionQuality quality,
    const AlgorithmParameters &params, TemporalMemory *memory);

struct CandidateCells
{
    std::unordered_set<CellId> additions;
    std::unordered_set<CellId> removals;
};

CandidateCells SelectCandidateCells (const TemporalMemory &memory,
                                     double current_time,
                                     const AlgorithmParameters &params);
std::vector<RegionCandidate> BuildAndAssociateRegions (
    const CandidateCells &candidates, const nav_msgs::OccupancyGrid &grid,
    const TemporalMemory &memory, const std::vector<RegionCandidate> &previous,
    double current_time, const AlgorithmParameters &params);

struct HysteresisProposal
{
    PublishState new_publish_state{ PublishState::UNCERTAIN };
    bool has_new_pending_target{ false };
    PublishState new_pending_target{ PublishState::UNCERTAIN };
    std::uint32_t new_decision_count{ 0 };
};

HysteresisProposal ProposeHysteresis (const TemporalCellState &cell,
                                      PublishState target,
                                      EpisodePolarity polarity,
                                      const AlgorithmParameters &params);

struct PendingUpdate
{
    CellId cell_id{ 0 };
    PublishState expected_old_publish_state{ PublishState::UNCERTAIN };
    PublishState new_publish_state{ PublishState::UNCERTAIN };
    bool has_new_pending_target{ false };
    PublishState new_pending_target{ PublishState::UNCERTAIN };
    std::uint32_t new_decision_count{ 0 };
    std::uint64_t region_id{ 0 };
    EpisodePolarity polarity{ EpisodePolarity::NONE };
};

class VersionedMapStore
{
  public:
    explicit VersionedMapStore (const nav_msgs::OccupancyGrid &initial_map);
    std::uint64_t currentVersion () const;
    const nav_msgs::OccupancyGrid &currentMap () const;
    const std::vector<SemanticDelta> &deltas () const;
    bool checkout (std::uint64_t version, nav_msgs::OccupancyGrid *map) const;
    bool activate (std::uint64_t version, std::string *error);
    bool restore (const nav_msgs::OccupancyGrid &map, std::uint64_t version,
                  std::string *error);
    bool applyPendingUpdatesAtomically (
        const std::vector<PendingUpdate> &updates,
        std::uint64_t source_session_id, double timestamp,
        const std::string &algorithm_version, TemporalMemory *memory,
        SemanticDelta *delta, std::string *error);

  private:
    mutable std::mutex mutex_;
    nav_msgs::OccupancyGrid current_map_;
    std::uint64_t current_version_{ 0 };
    std::uint64_t next_transaction_id_{ 1 };
    std::vector<nav_msgs::OccupancyGrid> versions_;
    std::vector<SemanticDelta> deltas_;
};

bool UpdateFSM (const std::vector<RegionCandidate> &regions,
                std::uint64_t source_session_id, double current_time,
                const std::string &algorithm_version,
                const AlgorithmParameters &params, TemporalMemory *memory,
                VersionedMapStore *map_store, SemanticDelta *delta,
                std::string *error);

PublishedMaps
BuildPublishedMaps (const TemporalMemory &memory,
                    const nav_msgs::OccupancyGrid &reference_map,
                    const std::unordered_set<CellId> &local_obstacles,
                    const std::unordered_set<CellId> &currently_confirmed_free,
                    double current_time, const AlgorithmParameters &params);

class LifelongMapEngine
{
  public:
    struct SessionStatistics
    {
        std::size_t observed_cells{ 0 };
        std::size_t occupied_evidence_cells{ 0 };
        std::size_t free_evidence_cells{ 0 };
        std::size_t uncertain_evidence_cells{ 0 };
        std::size_t occluded_cells{ 0 };
        std::size_t addition_candidate_cells{ 0 };
        std::size_t removal_candidate_cells{ 0 };
        std::size_t addition_regions{ 0 };
        std::size_t removal_regions{ 0 };
    };

    struct Checkpoint
    {
        std::uint64_t map_version{ 0 };
        nav_msgs::OccupancyGrid reference_map;
        TemporalMemory memory;
        std::vector<RegionCandidate> previous_regions;
        std::vector<EvidenceMap> quarantine;
    };

    LifelongMapEngine (const nav_msgs::OccupancyGrid &initial_map,
                       double initial_time, AlgorithmParameters params,
                       std::string algorithm_version);
    bool processSession (const std::vector<SessionScan> &scans,
                         std::uint64_t session_id,
                         const RegistrationResult &registration,
                         SemanticDelta *delta, std::string *error);
    PublishedMaps
    publishedMaps (const std::unordered_set<CellId> &local_obstacles,
                   const std::unordered_set<CellId> &confirmed_free,
                   double now) const;
    bool checkout (std::uint64_t version, nav_msgs::OccupancyGrid *map) const;
    bool activateMapVersion (std::uint64_t version, std::string *error);
    bool rebaseMemory (double timestamp, std::string *error);
    Checkpoint checkpoint () const;
    bool restoreSystem (const Checkpoint &checkpoint, std::string *error);
    const TemporalMemory &
    memory () const
    {
        return memory_;
    }
    const VersionedMapStore &
    mapStore () const
    {
        return map_store_;
    }
    SessionQuality
    lastSessionQuality () const
    {
        return last_quality_;
    }
    const SessionStatistics &
    lastSessionStatistics () const
    {
        return last_statistics_;
    }
    const std::unordered_set<CellId> &
    lastConfirmedFreeCells () const
    {
        return last_confirmed_free_;
    }
    bool
    updaterPaused () const
    {
        return updater_paused_;
    }
    const std::vector<EvidenceMap> &
    quarantinedSessions () const
    {
        return quarantine_;
    }

  private:
    AlgorithmParameters params_;
    std::string algorithm_version_;
    TemporalMemory memory_;
    VersionedMapStore map_store_;
    std::vector<RegionCandidate> previous_regions_;
    std::vector<EvidenceMap> quarantine_;
    SessionQuality last_quality_{ SessionQuality::REJECT };
    SessionStatistics last_statistics_;
    // OBSERVED_FREE cells from the latest accepted session only.  This is
    // deliberately transient: it gates planning-map removals without turning
    // a past free observation into permanent visibility.
    std::unordered_set<CellId> last_confirmed_free_;
    bool updater_paused_{ false };
};

} // namespace lifelong_map_maintain
