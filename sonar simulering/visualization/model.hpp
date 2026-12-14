#pragma once

#include "inference.hpp"
#include "mission.hpp"
#include "raw_scan.hpp"
#include "sonar/simulator.hpp"
#include "wavefront.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <future>
#include <optional>
#include <string>
#include <vector>

namespace viewer {

enum class Projection { Perspective, Top, Side };
enum class Channel { Combined, Direct, Multipath, Volume };
enum class NoiseFilter { Off, Light, Strong };
enum class Palette { Classic, Monochrome, Grayscale };
double display_noise_cutoff(const std::vector<sonar::RangeBin> &profile, NoiseFilter filter);
std::vector<double> near_background(const ScanProfiles &profiles, bool mute_hull);
enum class RoutePattern { Ellipse, FigureEight, WallPass, Zigzag, ObjectOrbit };
enum class SettingsTab { Pool, Scattering, Current, Receiver, ObjectFilter, Saved, Vehicle, Presets };
enum class TransportTab { Play, Settings, Coords, Mission, Route };
enum class RouteControl { Scripted, Estimated };
std::filesystem::path setup_directory();

// Owns the immutable launch geometry and physical age of one displayed emission.
struct EmittedFront {
    GeometricWavefront geometry;
    unsigned angle_grad{};
    unsigned revision{};
    double age_s{};
    mutable FrontTraceCache cache{};
};

struct WallTrackingPrior {
    PointXY predicted_center;
    std::vector<PointXY> objects_local;
    std::optional<WallPrediction> prediction;
};

struct SectorRescan {
    ScanProfiles profiles;
    unsigned headings{};
    double pulse_us{};
};

struct SweepCapture {
    HeadingPoses poses;
    unsigned headings{};
    double window_seconds{};
};

struct PastPing {
    std::vector<sonar::RangeBin> samples;
    HeadingPose pose;
    unsigned age{};
};

struct PreciseObjectFix {
    struct BoxError {
        unsigned box_id{};
        double center_error_m{};
    };

    PointXY point;
    double spread_m{};
    bool shadow_corroborated{};
    std::optional<BoxError> nearest_box;
};

double ping360_heading_interval(const sonar::Settings &settings);
sonar::Vec3 pose_direction(const sonar::Pose &pose, sonar::Vec3 value);

// A worker builds this value from copied inputs without accessing Model or graphics.
struct ScanSnapshot {
    sonar::Config config;
    unsigned angle_grad{};
    FilterStrength strength{FilterStrength::Balanced};
    unsigned stationary_step{1};
    sonar::Ping ping;
    ScanProfiles profiles;
    std::vector<sonar::Vec3> particles;
    double reference{};
    PoolEstimate estimate;
    SectorRescan sector;
    std::optional<SweepCapture> sweep;
    bool used_object_prior{};
    GeometricWavefront wavefront;
};

ScanSnapshot build_scan_snapshot(sonar::Config config, unsigned angle_grad,
                                 FilterStrength strength,
                                 const std::optional<WallTrackingPrior> &prior = std::nullopt,
                                 unsigned scan_workers = 0,
                                 ObjectEvidence evidence = ObjectEvidence::Echo,
                                 bool short_rescan = false, unsigned coverage_percent = 0,
                                 bool compensate_motion = true, unsigned stationary_step = 1);

// Owns a selected ping and all 400 stationary scan profiles. Display changes reuse the scan.
struct ObjectMatch {
    unsigned box_id{};
    PointXY tracked_local;
    PointXY truth_local;
    double error_m{};
};

struct ObjectAccuracy {
    std::vector<ObjectMatch> matches;
    unsigned unmatched{};
};

struct ObjectErrorTotals {
    unsigned matched{};
    unsigned unmatched{};
    double sum_m{};
    double worst_m{};
    void add(const ObjectAccuracy &frame);
};

class ErrorSamples {
public:
    void add(double error_m);
    std::size_t size() const { return values.size(); }
    std::optional<double> percentile(unsigned percent) const;

private:
    mutable std::vector<double> values;
    mutable bool sorted{true};
};

struct LiveTest {
    std::filesystem::path csv;
    std::string error;
    unsigned samples{};
    unsigned positions{};
    unsigned within_ten_cm{};
    unsigned over_one_m{};
    unsigned rejected{};
    unsigned object_opportunities{};
    unsigned objects_within_one_m{};
    ObjectErrorTotals object_errors;
    ErrorSamples position_samples;
    ErrorSamples object_samples;
    double error_sum_m{};
    double worst_error_m{};
};

struct NavigationSample {
    sonar::Vec3 actual;
    sonar::Vec3 estimated;
    sonar::Vec3 target;
    bool fresh_fix{};
    bool motion_bias{};
    bool approach{};
};

struct Model {
    sonar::Config config;
    sonar::Config draft;
    sonar::Ping ping;
    std::array<std::vector<sonar::RangeBin>, 400> scan;
    RawScan raw;
    std::uint64_t acquisition{};
    PoolRecording recording;
    PoolEstimate recording_estimate;
    RecordingFit recording_fit{RecordingFit::Direct};
    bool show_recorded_walls{true}, show_recorded_objects{true};
    bool compare_overlay{};
    bool recording_visible() const {
        return !hide_sonar && raw_view && (show_recording || comparing_recording()) && !recording.data.empty();
    }
    unsigned analyzed_revision{};
    void analyze_file(RecordingFit method);
    bool raw_view{}, filtered_view{}, show_recording{}, front_only{};
    unsigned suppression{1};
    bool comparing_recording() const { return compare_motion && raw_view && !recording.data.empty(); }
    void load_recording(const std::filesystem::path &file);
    // Display only. One original profile per missing heading, in the latest frame.
    std::vector<PastPing> history;
    bool show_history{true};
    std::vector<sonar::Vec3> particles;
    double scan_reference{}; // Strongest combined range bin over all 400 stationary angles.
    unsigned scan_revision{};
    PoolEstimate estimate;
    unsigned estimate_revision{};
    bool estimate_rejected{};
    bool used_object_prior{};
    double object_threshold{0.75};
    void set_object_threshold(double threshold);
    std::vector<ObjectTrack> object_tracks;
    std::optional<PointXY> track_on_image(const ObjectTrack &track) const;
    bool test_open{};
    bool test_percentiles{};
    LiveTest live_test;
    ObjectAccuracy object_accuracy;
    ObjectAccuracy candidate_accuracy;
    bool show_track_scores{};
    ObjectErrorTotals scene_object_errors;
    std::optional<double> scan_position_error_m;
    double scene_position_error_sum_m{};
    double scene_position_worst_m{};
    unsigned scene_position_count{};
    bool test_recording() const { return test_output.is_open(); }
    void start_live_test(const std::filesystem::path &directory);
    void stop_live_test();
    void load_latest_test(const std::filesystem::path &directory);
    FilterStrength filter_strength{FilterStrength::Balanced};
    ObjectEvidence object_evidence{ObjectEvidence::Echo};
    std::optional<ScanProfiles> object_stack;
    bool inverse_object_image{};
    bool short_rescan{};
    SectorRescan sector;
    unsigned sweep_coverage{}; // Zero selects a stationary snapshot.
    std::optional<SweepCapture> sweep;
    unsigned scan_heading_step{1};
    void set_sweep_coverage(unsigned percent);
    double head_rate_grad_s() const;
    std::optional<PreciseObjectFix> precise_fix;
    void localize_nearest_object();
    TransportTab transport_tab{TransportTab::Play};
    Mission mission;
    void start_mission();
    void stop_mission();
    static constexpr unsigned route_steps = 120;
    static constexpr double route_step_seconds = 0.2;
    bool route_playing{};
    bool route_calibrating{};
    double calibration_remaining_s{};
    unsigned calibration_step{1};
    unsigned active_calibration_step{1};
    unsigned simulation_speed{1};
    RoutePattern route_pattern{RoutePattern::Ellipse};
    RouteControl route_control{RouteControl::Scripted};
    bool route_motion_bias{};
    bool incremental_walls{true};
    void toggle_incremental_walls();
    std::deque<NavigationSample> navigation_trail;
    double route_worst_error_m{};
    unsigned orbit_object{1};
    struct OrbitStats {
        unsigned scans{}, fixes{}, found{};
        double sum_error_m{}, worst_error_m{};
        std::optional<double> last_error_m;
        std::optional<double> last_footprint_gap_m;
    } orbit_stats;
    void select_next_orbit_object();
    void set_route_pattern(RoutePattern pattern);
    void set_route_control(RouteControl control);
    bool estimated_pool{};
    bool compare_motion{};
    Channel channel{Channel::Combined};
    NoiseFilter noise_filter{NoiseFilter::Off};
    bool near_filter{}, mute_hull{};
    Palette palette{Palette::Classic};
    bool show_legend{true};
    bool inspect_pixels{true};
    bool vehicle_camera{};
    double gain_db{};
    double dynamic_range_db{80};
    SettingsTab settings_tab{SettingsTab::Pool};
    unsigned aberdeen_case{1};
    float active_slider{-1};
    char msis_station{};
    void load_pool(const std::filesystem::path &path, char station = 0,
                   const std::filesystem::path &recording_path = {});
    bool wavefront_mode{};
    bool show_diffuse{true};
    bool full_diffuse{};
    bool show_autonomy{};
    bool show_outlines{true};
    bool map_sonar{}, map_truth{};
    RawScan mapped_scan;
    PointXY mapped_origin{};
    double mapped_yaw{};
    bool hide_sonar{};
    bool autonomy_visible() const {
        return show_autonomy && sonar::is_robosub(config.varied_obstacles) &&
               projection == Projection::Top && !move_sonar_mode;
    }
    bool all_returns{true};
    bool move_sonar_mode{};
    bool position_dragging{};
    sonar::Vec3 position_preview;
    sonar::Vec3 drag_offset{};
    bool preview_move(sonar::Vec3 position);
    GeometricWavefront wavefront;
    std::filesystem::path config_path;
    mutable FrontTraceCache front_cache;
    std::size_t selected{};
    double progress{};
    bool playing{true};
    bool loop_playback{true};
    bool display_open{};
    bool transport_fade{true};
    double playback_seconds{5};
    double simulation_window_ms{}; // Zero selects the automatic physical display horizon.
    std::vector<EmittedFront> emitted_fronts;
    mutable WavefrontFrame front_scratch;
    double emission_phase_s{};
    bool emission_started{};
    Projection projection{Projection::Perspective};
    bool sonar_aligned{};
    float orbit_deg{35.0F};
    float camera_pitch_deg{32.0F};
    float camera_zoom{1.0F};
    bool show_particle_markers{true};
    bool help_open{};
    std::string help_topic{"Start here"};
    bool camera_dragging{};
    bool settings_open{};
    std::vector<std::filesystem::path> saved_setups;
    std::size_t selected_setup{};
    bool details_open{};
    bool profile_open{};
    bool scan_playing{};
    double scan_phase_grad{};
    double scan_speed_grad_s{40.0};
    std::string status{"Illustrative pool and acoustic coefficients. No measured sonar data."};
    bool error{};

    explicit Model(std::filesystem::path path);
    bool apply(const sonar::Config &candidate, unsigned angle);
    bool move_stationary(sonar::Vec3 position);
    void reload();
    void refresh_saved_setups(const std::filesystem::path &directory);
    bool save_setup(const std::filesystem::path &directory);
    bool load_setup(const std::filesystem::path &path);
    void change_angle(int delta);
    void set_angle(unsigned angle, bool manual = true);
    bool live_ping_preview{};
    sonar::Config ray_config() const;
    void advance_scan(double seconds);
    void set_scan_playing(bool enabled);
    void set_channel(Channel new_channel);
    void set_estimated_pool(bool enabled);
    void set_filter_strength(FilterStrength strength);
    void set_object_evidence(ObjectEvidence evidence);
    void toggle_object_stack();
    void set_short_rescan(bool enabled);
    void set_route_playing(bool enabled);
    bool route_scan_pending() const;
    sonar::Vec3 route_waypoint(unsigned index) const;
    double image_energy(unsigned heading, std::size_t bin) const;
    void select(std::size_t index);
    void cycle_echo(int delta);
    void select_range(double range_m);
    void tick(double seconds);
    void restart_playback();
    double display_horizon_s() const;
    double emission_rate_hz() const;
    const sonar::Echo *echo() const;
    bool accepts(const sonar::Echo &arrival) const;
    bool received_route(const sonar::Echo &arrival) const;
    double playback_time_s() const;
    double route_fraction(const sonar::Echo &arrival) const;
    std::size_t arrived_count() const;
    std::size_t received_count() const;
    double channel_energy(const sonar::RangeBin &bin) const;
    double display_level(double energy) const;
    // Local plan view: +x forward/up, +y left; normalized radius [0,1].
    bool select_image(double local_x, double local_y);
    void orbit_camera(float yaw_delta_deg, float pitch_delta_deg);
    void zoom_camera(float wheel_delta);
    void reset_camera();
    void align_with_sonar();
    sonar::Vec3 sonar_to_pool_direction(sonar::Vec3 local) const;
    sonar::Vec3 pool_to_sonar(sonar::Vec3 position) const;

  private:
    struct NavigationStep {
        sonar::Vec3 command_position;
        sonar::Vec3 target;
        bool motion_bias{};
        bool approach{};
    };
    struct RouteRequest {
        sonar::Config config;
        unsigned angle_grad{};
        FilterStrength strength{};
        ObjectEvidence evidence{};
        std::uint64_t generation{};
        std::optional<NavigationStep> navigation;
        bool short_rescan{};
        unsigned sweep_coverage{};
    };
    struct PositionAnchor {
        std::array<double, 2> center;
        sonar::Vec3 pose;
        double yaw_deg;
        sonar::Vec3 command_position;
    };
    std::optional<PositionAnchor> position_anchor;
    std::ofstream test_output;
    std::chrono::steady_clock::time_point test_started;
    void refresh_accuracy(bool count_sample);
    void update_tracks(std::optional<PointXY> center);
    void set_inference_options(FilterStrength strength, ObjectEvidence evidence, bool use_rescan);
    void record_test_sample();
    unsigned route_index{};
    unsigned calibration_start_heading{};
    void start_calibration(unsigned step);
    bool route_entering{};
    void begin_route();
    bool prepare_orbit();
    void score_orbit_sample();
    std::optional<std::array<sonar::Vec3, route_steps>> orbit_waypoints;
    double route_elapsed_s{};
    double route_obstacle_time_s{};
    std::uint64_t route_generation{};
    std::uint64_t route_job_generation{};
    std::optional<RouteRequest> pending_route;
    std::optional<NavigationStep> route_job_navigation;
    sonar::Vec3 route_command_position;
    // Never reset while running on a UI path. The future may join during Model destruction.
    std::future<ScanSnapshot> route_future;
    void invalidate_route_work();
    void advance_mission(double seconds);
    void replace_front(GeometricWavefront next);
    void age_fronts(double seconds);
    void emit_mission_front(unsigned heading);
    double next_mission_front_s{};
    void finish_mission_sweep();
    void map_mission_edges();
    void plan_mission_leg();
    void complete_task(const std::string &outcome, std::optional<PointXY> candidate);
    void clear_mission_scan();
    void sample_mission_pings(unsigned count);
    bool apply_scan(const sonar::Config &candidate, unsigned angle, bool keep_history);
    void install_snapshot(ScanSnapshot snapshot, bool preserve_playback,
                          bool keep_tracking = false,
                          const std::optional<NavigationStep> &navigation = std::nullopt,
                          bool keep_history = true);
    std::optional<PointXY> predicted_pool_center(const sonar::Config &next,
        std::optional<sonar::Vec3> command_position = std::nullopt) const;
    std::optional<WallTrackingPrior> wall_prior(const sonar::Config &next,
        std::optional<sonar::Vec3> command_position = std::nullopt) const;
    std::optional<sonar::Vec3> estimated_route_position() const;
    std::optional<sonar::Vec3> try_route_motion(sonar::Config &next, sonar::Vec3 command) const;
    void advance_route(double seconds);
};

double route_transport_energy(const sonar::Config &config, const sonar::Echo &echo,
                              double fraction);
double return_fraction(const sonar::Echo &echo);
sonar::Vec3 path_position(const sonar::Echo &echo, double fraction);
// Uses the existing pool-frame first segment, preserving the core pose transform.
sonar::Vec3 apparent_position(const sonar::Echo &echo);
std::string contacts(const sonar::Echo &echo, const sonar::Config &config);

} // namespace viewer
