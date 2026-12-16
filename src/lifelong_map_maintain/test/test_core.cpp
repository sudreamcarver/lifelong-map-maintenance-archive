#include <gtest/gtest.h>

#include "lifelong_map_maintain/core.hpp"

namespace lmm = lifelong_map_maintain;

namespace
{
nav_msgs::OccupancyGrid
Grid (std::uint32_t width = 5, std::uint32_t height = 5)
{
    nav_msgs::OccupancyGrid grid;
    grid.info.width = width;
    grid.info.height = height;
    grid.info.resolution = 1.0;
    grid.info.origin.orientation.w = 1.0;
    grid.data.assign (width * height, 0);
    return grid;
}

lmm::CellEvidence
Evidence (lmm::CellId id, lmm::EvidenceStatus status, double rho)
{
    lmm::CellEvidence evidence;
    evidence.cell_id = id;
    evidence.status = status;
    evidence.rho = rho;
    evidence.u = 10.0;
    evidence.pose_quality = 1.0;
    evidence.consistency = 1.0;
    return evidence;
}
} // namespace

TEST (Grid, WorldAndCellRoundTrip)
{
    auto grid = Grid ();
    lmm::CellId id = 0;
    ASSERT_TRUE (lmm::WorldToCell (grid, 2.5, 3.5, &id));
    EXPECT_EQ (17u, id);
    double x = 0.0, y = 0.0;
    lmm::CellCenter (grid, id, &x, &y);
    EXPECT_DOUBLE_EQ (2.5, x);
    EXPECT_DOUBLE_EQ (3.5, y);
}

TEST (Evidence, HitEndpointIsNotFree)
{
    auto grid = Grid ();
    lmm::SessionScan scan;
    scan.timestamp = 1.0;
    scan.pose.x = 0.5;
    scan.pose.y = 0.5;
    scan.pose_quality = 1.0;
    scan.ranges = { 2.0F };
    scan.angles = { 0.0F };
    scan.range_min = 0.1F;
    scan.range_max = 5.0F;
    lmm::RegistrationResult registration;
    lmm::AlgorithmParameters params;
    lmm::SessionQuality quality;
    auto map = lmm::BuildSessionEvidence ({ scan }, 1, grid, grid,
                                          registration, params, &quality);
    ASSERT_EQ (lmm::SessionQuality::ACCEPT, quality);
    lmm::CellId endpoint;
    ASSERT_TRUE (lmm::WorldToCell (grid, 2.5, 0.5, &endpoint));
    ASSERT_TRUE (map.count (endpoint));
    EXPECT_GT (map.at (endpoint).h, 0.0);
    EXPECT_EQ (0.0, map.at (endpoint).f);
}

TEST (Evidence, HitClearanceDoesNotErodeThickReferenceWall)
{
    auto grid = Grid (12, 1);
    grid.info.resolution = 0.05;
    grid.data[5] = grid.data[6] = 100;
    lmm::SessionScan scan;
    scan.timestamp = 1.0;
    scan.pose.x = 0.025;
    scan.pose.y = 0.025;
    scan.pose_quality = 1.0;
    scan.ranges = { 0.35F };
    scan.angles = { 0.0F };
    scan.range_min = 0.01F;
    scan.range_max = 1.0F;
    lmm::RegistrationResult registration;
    lmm::AlgorithmParameters params;
    params.hit_endpoint_clearance = 0.15;
    lmm::SessionQuality quality;
    const auto evidence = lmm::BuildSessionEvidence (
        { scan }, 1, grid, grid, registration, params, &quality);
    ASSERT_EQ (lmm::SessionQuality::ACCEPT, quality);
    EXPECT_TRUE (evidence.count (5) == 0 || evidence.at (5).f == 0.0);
    EXPECT_TRUE (evidence.count (6) == 0 || evidence.at (6).f == 0.0);
}

TEST (Evidence, RemovalBeyondHitClearanceRemainsObservable)
{
    auto grid = Grid (20, 1);
    grid.info.resolution = 0.05;
    grid.data[5] = grid.data[6] = 100;
    lmm::SessionScan scan;
    scan.timestamp = 1.0;
    scan.pose.x = 0.025;
    scan.pose.y = 0.025;
    scan.pose_quality = 1.0;
    scan.ranges = { 0.75F };
    scan.angles = { 0.0F };
    scan.range_min = 0.01F;
    scan.range_max = 1.0F;
    lmm::RegistrationResult registration;
    lmm::AlgorithmParameters params;
    params.hit_endpoint_clearance = 0.15;
    lmm::SessionQuality quality;
    const auto evidence = lmm::BuildSessionEvidence (
        { scan }, 1, grid, grid, registration, params, &quality);
    ASSERT_EQ (lmm::SessionQuality::ACCEPT, quality);
    ASSERT_TRUE (evidence.count (5));
    EXPECT_GT (evidence.at (5).f, 0.0);
}

TEST (PublishedMaps, SemiStaticRemovalRequiresCurrentFreeConfirmation)
{
    auto grid = Grid (1, 1);
    grid.data[0] = 100;
    lmm::AlgorithmParameters params;
    params.theta_plan_free = -1.0;
    auto memory = lmm::InitializeTemporalMemory (grid, 0.0, params);
    memory.at (0).publish_state = lmm::PublishState::SEMI_STATIC_FREE;

    const auto unconfirmed
        = lmm::BuildPublishedMaps (memory, grid, {}, {}, 1.0, params);
    const auto confirmed
        = lmm::BuildPublishedMaps (memory, grid, {}, { 0 }, 1.0, params);

    EXPECT_EQ (100, unconfirmed.planning.data[0]);
    EXPECT_EQ (0, confirmed.planning.data[0]);
    EXPECT_EQ (100, confirmed.localization.data[0]);
}

TEST (PublishedMaps, EngineFreeConfirmationDoesNotLeakAcrossSessions)
{
    auto grid = Grid (20, 1);
    grid.info.resolution = 0.05;
    grid.data[5] = grid.data[6] = 100;
    lmm::AlgorithmParameters params;
    params.hit_endpoint_clearance = 0.15;
    lmm::LifelongMapEngine engine (grid, 0.0, params, "test");
    lmm::RegistrationResult registration;
    lmm::SemanticDelta delta;
    std::string error;

    lmm::SessionScan free_scan;
    free_scan.timestamp = 1.0;
    free_scan.pose.x = 0.025;
    free_scan.pose.y = 0.025;
    free_scan.pose_quality = 1.0;
    free_scan.ranges = { 0.75F };
    free_scan.angles = { 0.0F };
    free_scan.range_min = 0.01F;
    free_scan.range_max = 1.0F;
    ASSERT_TRUE (engine.processSession ({ free_scan }, 1, registration,
                                        &delta, &error));
    EXPECT_TRUE (engine.lastConfirmedFreeCells ().count (5));

    lmm::SessionScan hit_scan = free_scan;
    hit_scan.timestamp = 2.0;
    hit_scan.ranges = { 0.25F };
    ASSERT_TRUE (engine.processSession ({ hit_scan }, 2, registration,
                                        &delta, &error));
    EXPECT_FALSE (engine.lastConfirmedFreeCells ().count (5));
}

TEST (Evidence, ReferenceBoundaryEvidenceIsDownweighted)
{
    auto grid = Grid (8, 1);
    grid.info.resolution = 0.05;
    grid.data[5] = 100;
    lmm::AlgorithmParameters params;
    params.boundary_uncertainty_radius = 0.10;
    params.boundary_evidence_weight = 0.10;
    lmm::RegistrationResult registration;
    lmm::SessionScan scan;
    scan.timestamp = 1.0;
    scan.pose = geometry_msgs::Pose2D{};
    scan.pose.x = 0.025;
    scan.pose.y = 0.025;
    scan.pose_quality = 1.0;
    scan.angles = { 0.0F };
    scan.range_min = 0.01F;
    scan.range_max = 1.0F;

    scan.ranges = { 0.20F }; // endpoint cell 4, adjacent to the wall
    lmm::SessionQuality quality;
    const auto boundary = lmm::BuildSessionEvidence (
        { scan }, 1, grid, grid, registration, params, &quality);
    const lmm::CellId boundary_id = 4;
    ASSERT_TRUE (boundary.count (boundary_id));
    EXPECT_NEAR (0.10, boundary.at (boundary_id).pose_quality, 1e-9);

    scan.ranges = { 0.10F }; // endpoint cell 2, outside the 0.10 m band
    const auto interior = lmm::BuildSessionEvidence (
        { scan }, 2, grid, grid, registration, params, &quality);
    const lmm::CellId interior_id = 2;
    ASSERT_TRUE (interior.count (interior_id));
    EXPECT_DOUBLE_EQ (1.0, interior.at (interior_id).pose_quality);
}

TEST (TemporalMemory, UnvisitedDoesNotChangePosterior)
{
    auto grid = Grid (1, 1);
    lmm::AlgorithmParameters params;
    auto memory = lmm::InitializeTemporalMemory (grid, 0.0, params);
    const double before = memory.at (0).scales.front ().p_mean;
    lmm::EvidenceMap map;
    map.emplace (0, Evidence (0, lmm::EvidenceStatus::UNVISITED, 0.5));
    lmm::UpdateTemporalMemory (map, 100.0, lmm::SessionQuality::ACCEPT, params,
                               &memory);
    EXPECT_DOUBLE_EQ (before, memory.at (0).scales.front ().p_mean);
}

TEST (TemporalMemory, SeparatedSupportAccumulatesIndependentVisits)
{
    auto grid = Grid (1, 1);
    lmm::AlgorithmParameters params;
    params.revisit_min_gap = 5.0;
    auto memory = lmm::InitializeTemporalMemory (grid, 0.0, params);
    auto observed
        = Evidence (0, lmm::EvidenceStatus::OBSERVED_OCCUPIED, 1.0);

    observed.t_start = 0.0;
    observed.t_end = 1.0;
    lmm::EvidenceMap evidence{ { 0, observed } };
    lmm::UpdateTemporalMemory (evidence, 1.0, lmm::SessionQuality::ACCEPT,
                               params, &memory);
    observed.t_start = 2.0;
    observed.t_end = 3.0;
    evidence[0] = observed;
    lmm::UpdateTemporalMemory (evidence, 3.0, lmm::SessionQuality::ACCEPT,
                               params, &memory);
    EXPECT_EQ (1u, memory.at (0).support_visit_count);
    EXPECT_DOUBLE_EQ (2.0, memory.at (0).accumulated_visible_time);

    lmm::EvidenceMap unvisited;
    unvisited.emplace (
        0, Evidence (0, lmm::EvidenceStatus::UNVISITED, 0.5));
    lmm::UpdateTemporalMemory (unvisited, 8.0, lmm::SessionQuality::ACCEPT,
                               params, &memory);
    observed.t_start = 9.0;
    observed.t_end = 10.0;
    evidence[0] = observed;
    lmm::UpdateTemporalMemory (evidence, 10.0, lmm::SessionQuality::ACCEPT,
                               params, &memory);

    EXPECT_EQ (2u, memory.at (0).support_visit_count);
    EXPECT_EQ (3u, memory.at (0).episode_support_sessions);
    EXPECT_DOUBLE_EQ (3.0, memory.at (0).accumulated_visible_time);
}

TEST (TemporalMemory, RapidContradictionsCountAsOneVisit)
{
    auto grid = Grid (1, 1);
    lmm::AlgorithmParameters params;
    params.contradictory_visit_min_gap = 5.0;
    params.tau_contradictory_visits = 2;
    auto memory = lmm::InitializeTemporalMemory (grid, 0.0, params);
    lmm::EvidenceMap occupied;
    occupied.emplace (
        0, Evidence (0, lmm::EvidenceStatus::OBSERVED_OCCUPIED, 1.0));
    lmm::UpdateTemporalMemory (occupied, 1.0, lmm::SessionQuality::ACCEPT,
                               params, &memory);

    lmm::EvidenceMap free;
    free.emplace (0, Evidence (0, lmm::EvidenceStatus::OBSERVED_FREE, 0.0));
    lmm::UpdateTemporalMemory (free, 2.0, lmm::SessionQuality::ACCEPT, params,
                               &memory);
    lmm::UpdateTemporalMemory (free, 3.0, lmm::SessionQuality::ACCEPT, params,
                               &memory);
    EXPECT_EQ (lmm::EpisodePolarity::ADDITION,
               memory.at (0).current_episode_polarity);
    EXPECT_EQ (1u, memory.at (0).contradiction_visit_count);

    lmm::UpdateTemporalMemory (free, 7.0, lmm::SessionQuality::ACCEPT, params,
                               &memory);
    EXPECT_EQ (lmm::EpisodePolarity::NONE,
               memory.at (0).current_episode_polarity);
}

TEST (Hysteresis, ProposalIsPure)
{
    lmm::TemporalCellState state;
    state.reference_state = lmm::ReferenceState::FREE;
    state.publish_state = lmm::PublishState::ADD_CANDIDATE;
    lmm::AlgorithmParameters params;
    params.ordinary_decisions = 2;
    const auto proposal = lmm::ProposeHysteresis (
        state, lmm::PublishState::SEMI_STATIC_OCCUPIED,
        lmm::EpisodePolarity::ADDITION, params);
    EXPECT_EQ (lmm::PublishState::ADD_CANDIDATE, state.publish_state);
    EXPECT_FALSE (state.has_pending_region_target);
    EXPECT_TRUE (proposal.has_new_pending_target);
}

TEST (Transaction, FailedUpdateRollsBack)
{
    auto grid = Grid (1, 1);
    lmm::AlgorithmParameters params;
    auto memory = lmm::InitializeTemporalMemory (grid, 0.0, params);
    lmm::VersionedMapStore store (grid);
    lmm::PendingUpdate update;
    update.cell_id = 0;
    update.expected_old_publish_state = lmm::PublishState::STABLE_OCCUPIED;
    update.new_publish_state = lmm::PublishState::ADD_CANDIDATE;
    lmm::SemanticDelta delta;
    std::string error;
    EXPECT_FALSE (store.applyPendingUpdatesAtomically (
        { update }, 1, 1.0, "test", &memory, &delta, &error));
    EXPECT_EQ (lmm::PublishState::STABLE_FREE, memory.at (0).publish_state);
    EXPECT_EQ (0u, store.currentVersion ());
    EXPECT_FALSE (error.empty ());
}

TEST (BaselineRecovery, AdditionCandidateReturnsToFree)
{
    auto grid = Grid (1, 1);
    lmm::AlgorithmParameters params;
    params.tau_consecutive_conflict = params.tau_baseline_consecutive
        = params.tau_baseline_total = 2;
    auto memory = lmm::InitializeTemporalMemory (grid, 0.0, params);
    auto &state = memory.at (0);
    state.publish_state = lmm::PublishState::ADD_CANDIDATE;
    state.current_episode_polarity = lmm::EpisodePolarity::ADDITION;
    lmm::EvidenceMap evidence;
    evidence.emplace (0,
                      Evidence (0, lmm::EvidenceStatus::OBSERVED_FREE, 0.0));
    lmm::UpdateTemporalMemory (evidence, 1.0, lmm::SessionQuality::ACCEPT,
                               params, &memory);
    lmm::UpdateTemporalMemory (evidence, 2.0, lmm::SessionQuality::ACCEPT,
                               params, &memory);
    EXPECT_EQ (lmm::EpisodePolarity::NONE, state.current_episode_polarity);
    EXPECT_GE (state.consecutive_baseline_support_sessions, 2u);
}

TEST (BaselineRecovery, RapidSessionsCountAsOneBaselineVisit)
{
    auto grid = Grid (1, 1);
    lmm::AlgorithmParameters params;
    params.contradictory_visit_min_gap = 5.0;
    params.tau_contradictory_visits = 2;
    params.tau_baseline_consecutive = params.tau_baseline_total = 2;
    auto memory = lmm::InitializeTemporalMemory (grid, 0.0, params);
    auto &state = memory.at (0);
    state.publish_state = lmm::PublishState::SEMI_STATIC_OCCUPIED;
    state.current_episode_polarity = lmm::EpisodePolarity::ADDITION;
    lmm::EvidenceMap free;
    free.emplace (0, Evidence (0, lmm::EvidenceStatus::OBSERVED_FREE, 0.0));

    lmm::UpdateTemporalMemory (free, 1.0, lmm::SessionQuality::ACCEPT, params,
                               &memory);
    lmm::UpdateTemporalMemory (free, 3.0, lmm::SessionQuality::ACCEPT, params,
                               &memory);
    EXPECT_EQ (1u, state.baseline_support_sessions);
    EXPECT_EQ (1u, state.consecutive_baseline_support_sessions);
    EXPECT_EQ (lmm::EpisodePolarity::ADDITION,
               state.current_episode_polarity);

    lmm::UpdateTemporalMemory (free, 6.0, lmm::SessionQuality::ACCEPT, params,
                               &memory);
    EXPECT_EQ (2u, state.baseline_support_sessions);
    EXPECT_EQ (2u, state.consecutive_baseline_support_sessions);
    EXPECT_EQ (lmm::EpisodePolarity::NONE,
               state.current_episode_polarity);
}

TEST (StateIsolation, AdditionCandidateBoundaryDoesNotDemoteMatureCore)
{
    auto grid = Grid (2, 1);
    lmm::AlgorithmParameters params;
    params.ordinary_decisions = 1;
    auto memory = lmm::InitializeTemporalMemory (grid, 0.0, params);
    memory.at (0).publish_state = lmm::PublishState::SEMI_STATIC_OCCUPIED;
    memory.at (0).current_episode_polarity
        = lmm::EpisodePolarity::ADDITION;
    memory.at (0).has_pending_region_target = true;
    memory.at (0).pending_region_target = lmm::PublishState::ADD_CANDIDATE;
    memory.at (0).consecutive_region_decisions = 1;
    memory.at (1).publish_state = lmm::PublishState::ADD_CANDIDATE;
    memory.at (1).current_episode_polarity
        = lmm::EpisodePolarity::ADDITION;

    lmm::RegionCandidate region;
    region.region_id = 1;
    region.cell_ids = region.commit_mask = { 0, 1 };
    region.polarity = lmm::EpisodePolarity::ADDITION;
    region.area = 2.0;
    region.cell_state_consistency = 1.0;
    lmm::VersionedMapStore store (grid);
    lmm::SemanticDelta delta;
    std::string error;

    ASSERT_TRUE (lmm::UpdateFSM ({ region }, 1, 1.0, "test", params,
                                 &memory, &store, &delta, &error));
    EXPECT_EQ (lmm::PublishState::SEMI_STATIC_OCCUPIED,
               memory.at (0).publish_state);
    EXPECT_FALSE (memory.at (0).has_pending_region_target);
    EXPECT_EQ (0u, memory.at (0).consecutive_region_decisions);
    EXPECT_EQ (lmm::PublishState::ADD_CANDIDATE,
               memory.at (1).publish_state);
}

TEST (StateIsolation, RemovalCandidateBoundaryDoesNotDemoteMatureCore)
{
    auto grid = Grid (2, 1);
    grid.data.assign (2, 100);
    lmm::AlgorithmParameters params;
    params.ordinary_decisions = 1;
    auto memory = lmm::InitializeTemporalMemory (grid, 0.0, params);
    memory.at (0).publish_state = lmm::PublishState::SEMI_STATIC_FREE;
    memory.at (0).current_episode_polarity = lmm::EpisodePolarity::REMOVAL;
    memory.at (1).publish_state = lmm::PublishState::REMOVE_CANDIDATE;
    memory.at (1).current_episode_polarity = lmm::EpisodePolarity::REMOVAL;

    lmm::RegionCandidate region;
    region.region_id = 2;
    region.cell_ids = region.commit_mask = { 0, 1 };
    region.polarity = lmm::EpisodePolarity::REMOVAL;
    region.area = 2.0;
    region.cell_state_consistency = 1.0;
    lmm::VersionedMapStore store (grid);
    lmm::SemanticDelta delta;
    std::string error;

    ASSERT_TRUE (lmm::UpdateFSM ({ region }, 1, 1.0, "test", params,
                                 &memory, &store, &delta, &error));
    EXPECT_EQ (lmm::PublishState::SEMI_STATIC_FREE,
               memory.at (0).publish_state);
    EXPECT_EQ (lmm::PublishState::REMOVE_CANDIDATE,
               memory.at (1).publish_state);
}

TEST (StateIsolation, StrongBaselineStillRecoversMatureCore)
{
    auto grid = Grid (1, 1);
    lmm::AlgorithmParameters params;
    auto memory = lmm::InitializeTemporalMemory (grid, 0.0, params);
    auto &cell = memory.at (0);
    cell.publish_state = lmm::PublishState::SEMI_STATIC_OCCUPIED;
    cell.current_episode_polarity = lmm::EpisodePolarity::ADDITION;
    cell.baseline_support_sessions = params.tau_baseline_total;
    cell.consecutive_baseline_support_sessions
        = params.tau_baseline_consecutive;

    lmm::RegionCandidate region;
    region.region_id = 3;
    region.cell_ids = region.commit_mask = { 0 };
    region.polarity = lmm::EpisodePolarity::ADDITION;
    region.area = 1.0;
    region.cell_state_consistency = 1.0;
    lmm::VersionedMapStore store (grid);
    lmm::SemanticDelta delta;
    std::string error;

    ASSERT_TRUE (lmm::UpdateFSM ({ region }, 1, 1.0, "test", params,
                                 &memory, &store, &delta, &error));
    EXPECT_EQ (lmm::PublishState::STABLE_FREE,
               memory.at (0).publish_state);
    ASSERT_EQ (1u, delta.entries.size ());
    EXPECT_EQ (lmm::PublishState::SEMI_STATIC_OCCUPIED,
               delta.entries.front ().old_publish_state);
    EXPECT_EQ (lmm::PublishState::STABLE_FREE,
               delta.entries.front ().new_publish_state);
}

TEST (StateIsolation, StrongBaselineOnlyRecoversSupportedCells)
{
    auto grid = Grid (2, 1);
    lmm::AlgorithmParameters params;
    params.tau_baseline_region_fraction = 0.5;
    auto memory = lmm::InitializeTemporalMemory (grid, 0.0, params);
    for (lmm::CellId id : { 0u, 1u })
        {
            memory.at (id).publish_state
                = lmm::PublishState::SEMI_STATIC_OCCUPIED;
            memory.at (id).current_episode_polarity
                = lmm::EpisodePolarity::ADDITION;
        }
    memory.at (0).baseline_support_sessions = params.tau_baseline_total;
    memory.at (0).consecutive_baseline_support_sessions
        = params.tau_baseline_consecutive;

    lmm::RegionCandidate region;
    region.region_id = 4;
    region.cell_ids = region.commit_mask = { 0, 1 };
    region.polarity = lmm::EpisodePolarity::ADDITION;
    region.area = 2.0;
    region.cell_state_consistency = 1.0;
    lmm::VersionedMapStore store (grid);
    lmm::SemanticDelta delta;
    std::string error;

    ASSERT_TRUE (lmm::UpdateFSM ({ region }, 1, 1.0, "test", params,
                                 &memory, &store, &delta, &error));
    EXPECT_EQ (lmm::PublishState::STABLE_FREE,
               memory.at (0).publish_state);
    EXPECT_EQ (lmm::PublishState::SEMI_STATIC_OCCUPIED,
               memory.at (1).publish_state);
    ASSERT_EQ (1u, delta.entries.size ());
    EXPECT_EQ (0u, delta.entries.front ().cell_id);
}

TEST (StateIsolation, RegionUncertaintyDoesNotDemoteMatureCore)
{
    auto grid = Grid (2, 1);
    lmm::AlgorithmParameters params;
    auto memory = lmm::InitializeTemporalMemory (grid, 0.0, params);
    memory.at (0).publish_state
        = lmm::PublishState::SEMI_STATIC_OCCUPIED;
    memory.at (0).current_episode_polarity
        = lmm::EpisodePolarity::ADDITION;
    memory.at (1).publish_state = lmm::PublishState::ADD_CANDIDATE;
    memory.at (1).current_episode_polarity
        = lmm::EpisodePolarity::ADDITION;

    lmm::RegionCandidate region;
    region.region_id = 5;
    region.cell_ids = region.commit_mask = { 0, 1 };
    region.polarity = lmm::EpisodePolarity::ADDITION;
    region.area = 2.0;
    region.cell_state_consistency = 0.0;
    lmm::VersionedMapStore store (grid);
    lmm::SemanticDelta delta;
    std::string error;

    ASSERT_TRUE (lmm::UpdateFSM ({ region }, 1, 1.0, "test", params,
                                 &memory, &store, &delta, &error));
    EXPECT_EQ (lmm::PublishState::SEMI_STATIC_OCCUPIED,
               memory.at (0).publish_state);
    EXPECT_EQ (lmm::PublishState::UNCERTAIN,
               memory.at (1).publish_state);
}

TEST (RevisitPromotion, RequiresIndependentVisits)
{
    auto grid = Grid (1, 1);
    lmm::AlgorithmParameters params;
    params.tau_cell_episode_support = 2;
    params.tau_distinct_visits = 2;
    params.tau_visible_time = 4.0;
    params.tau_revisit_consistency = 0.75;
    params.tau_sessions = 2;
    params.tau_semi_span = 5.0;
    params.tau_static_span = 1000.0;
    params.ordinary_decisions = 1;
    auto memory = lmm::InitializeTemporalMemory (grid, 0.0, params);
    auto &cell = memory.at (0);
    cell.publish_state = lmm::PublishState::ADD_CANDIDATE;
    cell.current_episode_polarity = lmm::EpisodePolarity::ADDITION;
    cell.episode_start_time = 0.0;
    cell.last_episode_support_time = 10.0;
    cell.episode_support_sessions = 3;
    cell.support_visit_count = 1;
    cell.accumulated_visible_time = 6.0;

    lmm::RegionCandidate region;
    region.region_id = 1;
    region.cell_ids = region.commit_mask = { 0 };
    region.polarity = lmm::EpisodePolarity::ADDITION;
    region.area = 1.0;
    region.cell_state_consistency = 1.0;
    region.spatial_score = 1.0;
    lmm::VersionedMapStore store (grid);
    lmm::SemanticDelta delta;
    std::string error;

    ASSERT_TRUE (lmm::UpdateFSM ({ region }, 1, 10.0, "test", params,
                                 &memory, &store, &delta, &error));
    EXPECT_EQ (lmm::PublishState::ADD_CANDIDATE,
               memory.at (0).publish_state);

    memory.at (0).support_visit_count = 2;
    ASSERT_TRUE (lmm::UpdateFSM ({ region }, 2, 10.0, "test", params,
                                 &memory, &store, &delta, &error));
    EXPECT_EQ (lmm::PublishState::SEMI_STATIC_OCCUPIED,
               memory.at (0).publish_state);
}

TEST (CandidateLifecycle, StaleCandidateExpiresButMatureCoreDoesNot)
{
    auto grid = Grid (2, 1);
    lmm::AlgorithmParameters params;
    params.candidate_stale_timeout = 10.0;
    auto memory = lmm::InitializeTemporalMemory (grid, 0.0, params);
    memory.at (0).publish_state = lmm::PublishState::ADD_CANDIDATE;
    memory.at (0).current_episode_polarity
        = lmm::EpisodePolarity::ADDITION;
    memory.at (0).last_episode_support_time = 1.0;
    memory.at (1).publish_state = lmm::PublishState::SEMI_STATIC_OCCUPIED;
    memory.at (1).current_episode_polarity
        = lmm::EpisodePolarity::ADDITION;
    memory.at (1).last_episode_support_time = 1.0;
    lmm::VersionedMapStore store (grid);
    lmm::SemanticDelta delta;
    std::string error;

    ASSERT_TRUE (lmm::UpdateFSM ({}, 1, 12.0, "test", params, &memory,
                                 &store, &delta, &error));
    EXPECT_EQ (lmm::PublishState::STABLE_FREE,
               memory.at (0).publish_state);
    EXPECT_EQ (lmm::PublishState::SEMI_STATIC_OCCUPIED,
               memory.at (1).publish_state);
    ASSERT_EQ (1u, delta.entries.size ());
    EXPECT_EQ (0u, delta.entries.front ().cell_id);
}

TEST (Replay, IdenticalInputProducesIdenticalState)
{
    auto grid = Grid (5, 5);
    lmm::AlgorithmParameters params;
    lmm::LifelongMapEngine first (grid, 0.0, params, "replay-test");
    lmm::LifelongMapEngine second (grid, 0.0, params, "replay-test");

    lmm::SessionScan scan;
    scan.timestamp = 10.0;
    scan.pose.x = 0.5;
    scan.pose.y = 0.5;
    scan.pose_quality = 1.0;
    scan.ranges = { 2.0F, 3.0F };
    scan.angles = { 0.0F, 0.5F };
    scan.range_min = 0.1F;
    scan.range_max = 4.0F;
    lmm::RegistrationResult registration;
    lmm::SemanticDelta first_delta, second_delta;
    std::string first_error, second_error;

    ASSERT_TRUE (first.processSession ({ scan }, 1, registration, &first_delta,
                                       &first_error));
    ASSERT_TRUE (second.processSession ({ scan }, 1, registration,
                                        &second_delta, &second_error));
    ASSERT_EQ (first.memory ().size (), second.memory ().size ());
    EXPECT_EQ (first.mapStore ().currentVersion (),
               second.mapStore ().currentVersion ());
    EXPECT_EQ (first.mapStore ().currentMap ().data,
               second.mapStore ().currentMap ().data);
    EXPECT_EQ (first_delta.entries.size (), second_delta.entries.size ());

    for (const auto &pair : first.memory ())
        {
            const auto &left = pair.second;
            const auto &right = second.memory ().at (pair.first);
            EXPECT_EQ (left.reference_state, right.reference_state);
            EXPECT_EQ (left.publish_state, right.publish_state);
            EXPECT_EQ (left.current_episode_polarity,
                       right.current_episode_polarity);
            EXPECT_EQ (left.episode_support_sessions,
                       right.episode_support_sessions);
            ASSERT_EQ (left.scales.size (), right.scales.size ());
            for (std::size_t index = 0; index < left.scales.size (); ++index)
                {
                    EXPECT_DOUBLE_EQ (left.scales[index].alpha,
                                      right.scales[index].alpha);
                    EXPECT_DOUBLE_EQ (left.scales[index].beta,
                                      right.scales[index].beta);
                    EXPECT_DOUBLE_EQ (left.scales[index].p_mean,
                                      right.scales[index].p_mean);
                }
        }
}

int
main (int argc, char **argv)
{
    testing::InitGoogleTest (&argc, argv);
    return RUN_ALL_TESTS ();
}
