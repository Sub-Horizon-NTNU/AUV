#pragma once

#include "sonar/simulator.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace viewer {

using ScanProfiles = std::array<std::vector<sonar::RangeBin>, 400>;
enum class FilterStrength { Relaxed, Balanced, Strict };
// Existing values are stored in saved setups and live-test CSV files.
enum class ObjectEvidence { Echo, Shadow, Combined, Contour, EchoContour, ShadowContour, All, None };
bool has_object_evidence(ObjectEvidence enabled, ObjectEvidence method);
ObjectEvidence toggle_object_evidence(ObjectEvidence enabled, ObjectEvidence method);
bool uses_contours(ObjectEvidence evidence);
using PointXY = std::array<double, 2>;
struct HeadingPose {
    PointXY origin{}; // Ping origin in the scan-end sonar frame.
    double yaw_deg{};
    double time_s{}; // Relative to the last ping.
};
using HeadingPoses = std::array<HeadingPose, 400>;
inline constexpr double object_exclusion_radius_m = 0.55;

// Previous wall normal and dead-reckoned pool centre in the new sonar frame.
struct WallPrediction {
    double angle_rad{};
    PointXY center{};
};

struct InferenceOptions {
    const HeadingPoses *heading_poses{};
    // Apparent-range extent c*transmit_duration/2, in metres. Peak clusters use
    // leading edges; this width is retained as conservative range uncertainty.
    double pulse_width_m{0.015};
    double minimum_range_m{0.75};
    double relative_peak_floor{1e-7};
    unsigned minimum_support_angles{18};
    unsigned minimum_consecutive_angles{7};
    unsigned maximum_gap_angles{2};
    double relative_support_fraction{0.85};
    double global_support_fraction{0.25};
    double retention_width_scale{1.25};
    ObjectEvidence object_evidence{ObjectEvidence::Echo};
    // Zero in both slots selects unconstrained fitting. Known dimensions contain no pose.
    std::array<double, 2> pool_size_m{};
    // Optional sonar-local masks for wall fitting only. Object detection still sees all peaks.
    std::vector<PointXY> tracked_objects;
    std::optional<WallPrediction> prediction;
    // Changes filtering/evidence settings only; acquisition widths/ranges are preserved.
    void set_strength(FilterStrength strength);
};

enum class PoolInferenceStatus { Insufficient, Partial, SupportedRectangle };

struct EstimatedWallSegment {
    std::array<double, 2> first_xy_m{};
    std::array<double, 2> last_xy_m{};
    unsigned support_angles{};
};

struct EstimatedWall {
    // Sonar-local XY plane: normal_x*x + normal_y*y = offset_m; offset>0.
    double normal_x{};
    double normal_y{};
    double offset_m{};
    std::array<double, 2> first_xy_m{};
    std::array<double, 2> last_xy_m{};
    // Supported disjoint runs; only small configurable heading gaps are bridged.
    // Legacy first/last fields identify the longest supported segment.
    std::vector<EstimatedWallSegment> segments;
    unsigned support_angles{};
    // Connected run length may include the preset's small bridged heading gaps.
    unsigned longest_run_angles{};
    // Residual of observed peak points, NOT calibrated geometric accuracy.
    double rms_residual_m{};
};

struct ObjectContour {
    std::vector<PointXY> edge;
    std::vector<std::array<PointXY, 2>> shadow_spans;
    std::optional<std::array<PointXY, 3>> corner;
};

struct EstimatedObject {
    std::array<double, 2> center_xy_m{};
    unsigned support_angles{};
    bool echo_supported{true};
    bool shadow_supported{};
    std::optional<ObjectContour> contour{};
};

struct TrackObservation {
    PointXY point;
    bool shadow_only{};
    TrackObservation(PointXY position, bool shadow = false) : point(position), shadow_only(shadow) {}
    TrackObservation(double x, double y) : point{x, y} {}
};

// Tracking runs once per new acquisition, in a shared pool-centred XY frame.
struct ObjectTrack {
    PointXY center_xy_m{};
    PointXY first_view_xy_m{};
    double confidence{}; // Relative evidence score; not a calibrated probability.
    unsigned consecutive_hits{};
    unsigned misses{};
    unsigned clear_misses{};
    bool corroborated_view{};
    double best_confidence{}; // Highest score earned over at least three consecutive hits.
    bool shadow_only{};
    bool shadow_view_diverse{};
    unsigned unobserved_updates{}; // A missing bearing is not a negative observation.
    bool visible(double threshold) const;
    bool confirmed(double threshold) const {
        return !unobserved_updates && misses == 0 && visible(threshold) && confidence >= threshold;
    }
};

struct TrackCoverage {
    const ScanProfiles &profiles;
    const HeadingPoses &poses;
    double yaw_deg{};
    unsigned max_unobserved_updates{};
    bool covers(PointXY offset, double range_m) const;
};

void update_object_tracks(std::vector<ObjectTrack> &tracks,
                          const std::vector<TrackObservation> &observations,
                          PointXY view_xy_m, bool registered = true, double range_m = 50,
                          const TrackCoverage *coverage = nullptr);

struct InferenceTiming {
    double shared_ms{}; // Validation, storage and common range peaks.
    double objects_ms{}; // Additional extraction after the wall fit.
};

struct PoolEstimate {
    bool incremental{};
    PoolInferenceStatus status{PoolInferenceStatus::Insufficient};
    bool held_walls{};
    std::vector<EstimatedWall> walls;
    std::vector<EstimatedObject> objects;
    // NaN marks an angle without a supported finite wall segment.
    std::array<double, 400> predicted_range_m{};
    // Masks only measured bins; an enabled bit does not synthesize or rescale energy.
    std::array<std::vector<std::uint8_t>, 400> retained_bins;
    double bin_width_m{};
    double range_uncertainty_m{};
    std::string message;

    bool retains(unsigned angle_grad, std::size_t bin) const;
};

void retain_previous_walls(PoolEstimate &current, const PoolEstimate &previous,
                           const ScanProfiles &profiles, const InferenceOptions &options);

/**
 * Deterministic first-pass rectangular-pool PRIOR, not SLAM or a general multipath
 * classifier. Consumes only 400 stationary signal profiles and acquisition widths.
 * Channel labels are opaque: every decision uses the combined measured profile.
 * Requires cross-angle line support and consecutive headings; chooses nearer
 * substantially supported orthogonal planes over farther mirrored candidates. Unsupported walls
 * are omitted and sparse/empty evidence can yield Insufficient or Partial results.
 * Optional known dimensions constrain opposing wall pairs. Vehicle pose, Echo,
 * path and simulation-truth labels are not inference inputs.
 * Assumes a level scan plane; yaw/in-plane rotation is supported, arbitrary tilt
 * is not observable from these inputs. Long pulses, vertical fan projection,
 * near walls inside minimum range and coherent rectangular ghosts remain ambiguous.
 * Malformed/non-finite/negative input or invalid options throw std::invalid_argument.
 */
PoolEstimate infer_pool(const ScanProfiles &profiles, const InferenceOptions &options = {},
                        InferenceTiming *timing = nullptr);
std::vector<EstimatedObject> infer_sector_objects(const ScanProfiles &profiles,
    const PoolEstimate &broad_estimate, const InferenceOptions &options,
    const ScanProfiles *contour_profiles = nullptr);

} // namespace viewer
