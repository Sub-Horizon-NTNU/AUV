#include "model.hpp"
#include "pool_coordinates.hpp"

#include "sonar/io.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <exception>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>

namespace viewer {
namespace {

InferenceOptions inference_options(const sonar::Config &config, FilterStrength strength,
                                  ObjectEvidence evidence, unsigned heading_step = 1) {
    const auto &settings = config.settings;
    InferenceOptions options;
    options.pulse_width_m = settings.sound_speed_m_s * settings.transmit_duration_us * 1e-6 / 2;
    options.minimum_range_m = sonar::minimum_range_m;
    options.set_strength(strength);
    if (heading_step > 1) {
        // Keep thresholds in actual observations while allowing the unsampled
        // motor angles between consecutive pings to form one wall segment.
        options.minimum_support_angles = std::max({8U, options.minimum_consecutive_angles,
            (options.minimum_support_angles + heading_step - 1) / heading_step});
        options.maximum_gap_angles += heading_step - 1;
    }
    options.object_evidence = evidence;
    options.pool_size_m = {config.pool.length_m, config.pool.width_m};
    return options;
}

PoolEstimate fit_pool(const ScanProfiles &profiles, const sonar::Config &config,
                      FilterStrength strength, ObjectEvidence evidence,
                      const std::vector<PointXY> &tracked = {}, const HeadingPoses *poses = nullptr,
                      unsigned heading_step = 1, std::optional<WallPrediction> prediction = {}) {
    auto options = inference_options(config, strength, evidence, heading_step);
    options.prediction = prediction;
    options.tracked_objects = tracked;
    options.heading_poses = poses;
    return infer_pool(profiles, options);
}

bool receiver_changed_at_same_pose(const sonar::Config &old, const sonar::Config &next) {
    const auto &a = old.settings;
    const auto &b = next.settings;
    return (a.receiver_seed != b.receiver_seed || a.receiver_noise_mean != b.receiver_noise_mean ||
            a.speckle_strength != b.speckle_strength || a.receiver_pulse_shaping != b.receiver_pulse_shaping) &&
           old.pool.length_m == next.pool.length_m && old.pool.width_m == next.pool.width_m &&
           old.pool.depth_m == next.pool.depth_m &&
           sonar::length(old.pose.position_m - next.pose.position_m) == 0 &&
           old.pose.yaw_deg == next.pose.yaw_deg && old.pose.pitch_deg == next.pose.pitch_deg &&
           old.pose.roll_deg == next.pose.roll_deg && old.obstacle_count == next.obstacle_count &&
           old.moving_obstacle_count == next.moving_obstacle_count &&
           old.obstacle_seed == next.obstacle_seed && old.obstacle_time_s == next.obstacle_time_s &&
           old.varied_obstacles == next.varied_obstacles && old.course_seed == next.course_seed &&
           old.auv_body == next.auv_body && old.mount_height_m == next.mount_height_m &&
           a.layer_speed_delta_m_s == b.layer_speed_delta_m_s &&
           old.pool_fixture == next.pool_fixture && old.fixture_reflection == next.fixture_reflection &&
           !a.receiver_span_db && !b.receiver_span_db && a.edge_diffraction == b.edge_diffraction &&
           a.beam_taper == b.beam_taper &&
           a.max_range_m == b.max_range_m && a.range_samples == b.range_samples &&
           a.sound_speed_m_s == b.sound_speed_m_s && a.transmit_duration_us == b.transmit_duration_us &&
           a.water_time_s == b.water_time_s;
}

double point_distance(PointXY a, PointXY b) {
    return std::hypot(a[0] - b[0], a[1] - b[1]);
}

PointXY rotate_xy(PointXY point, double degrees) {
    constexpr double radians = 3.14159265358979323846 / 180;
    const double a = degrees * radians;
    const double c = std::cos(a), t = std::sin(a);
    return {c * point[0] - t * point[1], t * point[0] + c * point[1]};
}

void update_test_summary(LiveTest &test, bool rejected,
                         std::optional<double> position_error_m) {
    ++test.samples;
    test.rejected += rejected ? 1U : 0U;
    if (position_error_m) {
        ++test.positions;
        test.within_ten_cm += *position_error_m <= 0.10 ? 1U : 0U;
        test.over_one_m += *position_error_m > 1 ? 1U : 0U;
        test.error_sum_m += *position_error_m;
        test.worst_error_m = std::max(test.worst_error_m, *position_error_m);
        test.position_samples.add(*position_error_m);
    }
}

void record_object_error(LiveTest &test, double error_m) {
    test.object_samples.add(error_m);
    test.objects_within_one_m += error_m <= 1 ? 1U : 0U;
}

unsigned scan_worker_count(unsigned requested = 0) {
    const unsigned hardware = std::thread::hardware_concurrency();
    const unsigned automatic = std::clamp(hardware > 2 ? hardware - 2 : 1U, 1U, 8U);
    return requested == 0 ? automatic : std::clamp(requested, 1U, 8U);
}

sonar::Config config_at_heading(const sonar::Config &reference, const HeadingPose &pose) {
    auto config = reference;
    const auto offset = rotate_xy(pose.origin, reference.pose.yaw_deg);
    config.pose.position_m = reference.pose.position_m + sonar::Vec3{offset[0], offset[1], 0};
    config.pose.yaw_deg = std::remainder(reference.pose.yaw_deg + pose.yaw_deg, 360.0);
    return config;
}

sonar::Ping inspect_heading(const sonar::Config &reference, const std::optional<SweepCapture> &sweep,
                            const ScanProfiles &profiles, unsigned angle) {
    if (profiles[angle].empty()) {
        sonar::Ping ping;
        ping.angle_grad = angle;
        return ping;
    }
    return sonar::simulate_ping(sweep ? config_at_heading(reference, sweep->poses[angle]) : reference, angle);
}

constexpr char setup_version[] = "# sonar-viewer-setup 1 ";

struct SavedViewerSettings {
    unsigned filter{}, evidence{}, route{}, control{}, angle{}, channel{}, projection{}, coverage{}, speed{1}, calibration_step{1};
    double threshold{}, gain{}, span{}, scan_speed{}, cycle{}, window{};
    bool rescan{}, motion_bias{}, estimated{}, aligned{}, wavefront{}, all_returns{};
    bool particles{}, loop{}, fade{}, near_filter{}, mute_hull{};
};

SavedViewerSettings read_viewer_settings(const std::string &header) {
    if (header.rfind(setup_version, 0) != 0) {
        throw std::invalid_argument("Unsupported saved setup format.");
    }
    std::istringstream input(header.substr(sizeof(setup_version) - 1));
    SavedViewerSettings options;
    if (!(input >> options.filter >> options.evidence >> options.route >> options.control >> options.angle
                >> options.channel >> options.projection >> options.threshold >> options.gain >> options.span
                >> options.scan_speed >> options.cycle >> options.window >> options.rescan >> options.motion_bias
                >> options.estimated >> options.aligned >> options.wavefront >> options.all_returns
                >> options.particles >> options.loop >> options.fade)) {
        throw std::invalid_argument("Incomplete viewer settings.");
    }
    const auto within = [](double value, double lower, double upper) {
        return value >= lower && value <= upper;
    };
    input >> std::ws;
    if (!input.eof() && !(input >> options.coverage)) {
        throw std::invalid_argument("Invalid saved scan coverage.");
    }
    if (!input.eof()) {
        input >> std::ws;
        if (!input.eof() && !(input >> options.speed)) {
            throw std::invalid_argument("Invalid saved simulation speed.");
        }
    }
    if (!input.eof()) {
        input >> std::ws;
        if (!input.eof() && !(input >> options.calibration_step)) {
            throw std::invalid_argument("Invalid saved calibration step.");
        }
    }
    if (!input.eof()) {
        input >> std::ws;
        if (!input.eof() && !(input >> options.near_filter >> options.mute_hull)) {
            throw std::invalid_argument("Invalid saved display filters.");
        }
    }
    std::string extra;
    if (input >> extra || options.filter > 2 ||
        options.evidence > static_cast<unsigned>(ObjectEvidence::None) ||
        options.route > static_cast<unsigned>(RoutePattern::ObjectOrbit) ||
        options.control > 1 || options.angle > 399 || options.channel > 3 || options.projection > 2 ||
        options.coverage > 100 || options.speed == 0 || options.speed > 16 ||
        (options.speed & (options.speed - 1)) != 0 ||
        (options.calibration_step != 1 && options.calibration_step != 2 && options.calibration_step != 4) ||
        !within(options.threshold, 0.35, 0.95) || !within(options.gain, -40, 60) ||
        !within(options.span, 20, 120) || !within(options.scan_speed, 2, 80) ||
        !within(options.cycle, 1, 30) || !within(options.window, 0, 100)) {
        throw std::invalid_argument("Viewer settings out of range.");
    }
    return options;
}

template <class Trace>
void trace_headings(std::size_t count, unsigned workers, Trace trace) {
    workers = static_cast<unsigned>(std::min<std::size_t>(count, workers));
    if (workers == 0) {
        return;
    }
    const auto work = [&](unsigned worker) {
        for (std::size_t index = worker; index < count; index += workers) {
            trace(index);
        }
    };
    std::vector<std::future<void>> jobs;
    jobs.reserve(workers - 1);
    for (unsigned worker = 1; worker < workers; ++worker) {
        jobs.push_back(std::async(std::launch::async, work, worker));
    }
    work(0);
    for (auto &job : jobs) {
        job.get();
    }
}

void capture_sector(ScanProfiles &profiles, const sonar::Config &config,
                    const std::vector<unsigned> &headings, unsigned workers, double energy_ratio) {
    trace_headings(headings.size(), workers, [&](std::size_t index) {
        const auto heading = headings[index];
        profiles[heading] = sonar::simulate_ping(config, heading, energy_ratio).profile;
    });
}

SectorRescan scan_object_sectors(const sonar::Config &config, FilterStrength strength,
                                 ObjectEvidence evidence, PoolEstimate &estimate, unsigned workers) {
    SectorRescan sector;
    if (estimate.objects.empty() || config.settings.transmit_duration_us <= 1) {
        return sector;
    }
    auto seeds = estimate.objects;
    std::stable_sort(seeds.begin(), seeds.end(), [](const auto &a, const auto &b) {
        const bool a_both = a.echo_supported && a.shadow_supported;
        const bool b_both = b.echo_supported && b.shadow_supported;
        return a_both == b_both ? a.support_angles > b.support_angles : a_both;
    });
    seeds.resize(std::min<std::size_t>(seeds.size(), 8));
    std::array<bool, 400> selected{};
    constexpr double turn = 6.28318530717958647692;
    for (const auto &seed : seeds) {
        const double angle = std::atan2(seed.center_xy_m[1], seed.center_xy_m[0]);
        const int heading = static_cast<int>(std::lround(angle * 400 / turn));
        for (int offset = -7; offset <= 7; ++offset) {
            selected[static_cast<std::size_t>((heading + offset + 400) % 400)] = true;
        }
    }
    std::vector<unsigned> headings;
    for (unsigned heading = 0; heading < selected.size(); ++heading) {
        if (selected[heading]) {
            headings.push_back(heading);
        }
    }
    auto short_config = config;
    auto &duration = short_config.settings.transmit_duration_us;
    duration = std::max(1.0, duration / 2);
    sector.pulse_us = duration;
    sector.headings = static_cast<unsigned>(headings.size());
    const double emitted_energy_ratio = duration / config.settings.transmit_duration_us;
    capture_sector(sector.profiles, short_config, headings, workers, emitted_energy_ratio);
    auto refined = infer_sector_objects(sector.profiles, estimate,
                                       inference_options(short_config, strength, evidence));
    const double gate = std::max(0.75, 4 * estimate.range_uncertainty_m);
    refined.erase(std::remove_if(refined.begin(), refined.end(), [&](const auto &object) {
        return std::none_of(seeds.begin(), seeds.end(), [&](const auto &seed) {
            return point_distance(seed.center_xy_m, object.center_xy_m) <= gate;
        });
    }), refined.end());
    estimate.objects = std::move(refined);
    return sector;
}

} // namespace

std::filesystem::path setup_directory() {
    const char *local = std::getenv("LOCALAPPDATA");
    return (local && *local ? std::filesystem::path(local) : std::filesystem::path("output")) /
           "Sonar" / "saved-setups";
}

double ping360_heading_interval(const sonar::Settings &settings) {
    // Illustrative interpolation of the vendor's Ethernet full-sweep timings.
    const double fraction = (std::clamp(settings.max_range_m, 1.0, 50.0) - 1) / 49;
    const double nominal = (3.42 + fraction * (33.0 - 3.42)) / 400;
    return std::max(nominal, 2 * settings.max_range_m / settings.sound_speed_m_s);
}

ScanSnapshot build_scan_snapshot(sonar::Config config, unsigned angle, FilterStrength strength,
                                 const std::optional<WallTrackingPrior> &prior, unsigned scan_workers,
                                 ObjectEvidence evidence, bool short_rescan, unsigned coverage_percent,
                                 bool compensate_motion, unsigned stationary_step) {
    if (stationary_step != 1 && stationary_step != 2 && stationary_step != 4) {
        throw std::invalid_argument("stationary heading step must be 1, 2 or 4");
    }
    ScanSnapshot snapshot;
    snapshot.config = std::move(config);
    snapshot.angle_grad = angle;
    snapshot.strength = strength;
    snapshot.stationary_step = coverage_percent ? 1 : stationary_step;
    auto result = sonar::simulate_ping(snapshot.config, angle);
    ScanProfiles profiles;
    profiles[angle] = result.profile;
    const unsigned workers = scan_worker_count(scan_workers);
    if (coverage_percent) {
        const unsigned count = 4 * std::clamp(coverage_percent, 1U, 100U);
        const double interval = ping360_heading_interval(snapshot.config.settings);
        auto &sweep = snapshot.sweep.emplace();
        sweep.window_seconds = (count - 1) * interval;
        trace_headings(count - 1, workers, [&](std::size_t index) {
            const auto back = count - 1 - static_cast<unsigned>(index);
            const auto heading = (angle + 400 - back) % 400;
            const double time_s = -static_cast<double>(back) * interval;
            auto &pose = sweep.poses[heading];
            pose = {{0.20 * time_s, 0}, 0.5 * time_s, time_s};
            try {
                profiles[heading] = sonar::simulate_ping(config_at_heading(snapshot.config, pose), heading).profile;
            } catch (const std::invalid_argument &) {
                // An earlier pose may be outside the pool or inside an obstacle.
            }
        });
        sweep.headings = static_cast<unsigned>(std::count_if(profiles.begin(), profiles.end(),
            [](const auto &profile) { return !profile.empty(); }));
    } else {
        trace_headings(profiles.size() / stationary_step, workers, [&](std::size_t index) {
            const auto heading = (angle + static_cast<unsigned>(index) * stationary_step) % 400;
            if (heading != angle) {
                profiles[heading] = sonar::simulate_ping(snapshot.config, heading).profile;
            }
        });
    }
    double reference = 0;
    for (const auto &profile : profiles) {
        for (const auto &bin : profile) {
            reference = std::max(reference, bin.combined_intensity());
        }
    }
    const auto *poses = snapshot.sweep && compensate_motion ? &snapshot.sweep->poses : nullptr;
    auto fitted = fit_pool(profiles, snapshot.config, strength, evidence, {}, poses, snapshot.stationary_step,
                           prior ? prior->prediction : std::nullopt);
    if (prior && !prior->objects_local.empty()) {
        const auto baseline = pool_coordinates(fitted).center_xy_m;
        const double tolerance = position_tolerance(fitted);
        // Keep a good unmasked solution. Try excluding confirmed objects only to
        // recover a missing or inconsistent position, and verify the result again.
        if (!baseline || point_distance(*baseline, prior->predicted_center) > tolerance) {
            auto alternative = fit_pool(profiles, snapshot.config, strength, evidence,
                                        prior->objects_local, poses, snapshot.stationary_step);
            const auto center = pool_coordinates(alternative).center_xy_m;
            if (center && point_distance(*center, prior->predicted_center) <= tolerance) {
                fitted = std::move(alternative);
                snapshot.used_object_prior = true;
            }
        }
    }
    if (short_rescan) {
        snapshot.sector = scan_object_sectors(snapshot.config, strength, evidence, fitted, workers);
    }
    auto cloud = sonar::volume_points(snapshot.config);
    auto front = make_wavefront(snapshot.config, angle);

    snapshot.ping = std::move(result);
    snapshot.profiles = std::move(profiles);
    snapshot.reference = reference;
    snapshot.estimate = std::move(fitted);
    snapshot.particles = std::move(cloud);
    snapshot.wavefront = std::move(front);
    return snapshot;
}

void Model::orbit_camera(float yaw_delta_deg, float pitch_delta_deg) {
    orbit_deg = std::fmod(orbit_deg + yaw_delta_deg, 360.0F);
    camera_pitch_deg = std::clamp(camera_pitch_deg + pitch_delta_deg, -80.0F, 80.0F);
}

void Model::zoom_camera(float wheel_delta) {
    camera_zoom = std::clamp(camera_zoom * std::exp(-wheel_delta * 0.12F), 0.3F, 3.5F);
}

void Model::reset_camera() {
    orbit_deg = 35.0F;
    camera_pitch_deg = 32.0F;
    camera_zoom = 1.0F;
}

Model::Model(std::filesystem::path path) : config_path(std::move(path)) {
    if (!config_path.empty()) {
        config = sonar::read_config(config_path);
    }
    draft = config;
    apply(config, 0);
}

void Model::invalidate_route_work() {
    ++route_generation;
    pending_route.reset();
}

std::optional<PointXY> Model::predicted_pool_center(const sonar::Config &next,
                                                   std::optional<sonar::Vec3> command_position) const {
    if (!position_anchor || std::abs(next.pose.roll_deg) > 1e-6 ||
        std::abs(next.pose.pitch_deg) > 1e-6) {
        return std::nullopt;
    }
    const auto previous_center = rotate_xy(position_anchor->center, position_anchor->yaw_deg);
    const auto delta = command_position ? *command_position - position_anchor->command_position
                                        : next.pose.position_m - position_anchor->pose;
    return rotate_xy({previous_center[0] - delta.x, previous_center[1] - delta.y},
                     -next.pose.yaw_deg);
}

std::optional<WallTrackingPrior> Model::wall_prior(const sonar::Config &next,
                                                  std::optional<sonar::Vec3> command_position) const {
    const auto center = predicted_pool_center(next, command_position);
    if (!center) {
        return std::nullopt;
    }
    WallTrackingPrior prior{*center, {}, {}};
    if (incremental_walls && !estimate_rejected && !estimate.held_walls &&
        estimate.status == PoolInferenceStatus::SupportedRectangle && estimate.walls.size() == 4) {
        const auto &wall = estimate.walls.front();
        const double turn = (config.pose.yaw_deg - next.pose.yaw_deg) * (3.14159265358979323846 / 180);
        prior.prediction = WallPrediction{std::atan2(wall.normal_y, wall.normal_x) + turn, *center};
    }
    // Shadow and contour evidence never mask wall peaks.
    if (object_evidence != ObjectEvidence::Echo)
        return prior.prediction ? std::optional{prior} : std::nullopt;
    constexpr double wall_margin = object_exclusion_radius_m + 0.35;
    for (const auto &track : object_tracks) {
        const auto &p = track.center_xy_m;
        if (!track.confirmed(object_threshold) || !track.corroborated_view ||
            std::abs(p[0]) > next.pool.length_m / 2 - wall_margin ||
            std::abs(p[1]) > next.pool.width_m / 2 - wall_margin) {
            continue;
        }
        const auto local = rotate_xy(p, -next.pose.yaw_deg);
        prior.objects_local.push_back({(*center)[0] + local[0], (*center)[1] + local[1]});
    }
    return prior.objects_local.empty() && !prior.prediction ? std::nullopt : std::optional{std::move(prior)};
}

void Model::toggle_incremental_walls() {
    incremental_walls = !incremental_walls;
    invalidate_route_work();
}

void Model::set_object_threshold(double threshold) {
    object_threshold = std::clamp(threshold, 0.35, 0.95);
    invalidate_route_work();
    refresh_accuracy(false);
}

std::optional<PointXY> Model::track_on_image(const ObjectTrack &track) const {
    const auto command_position = route_control == RouteControl::Estimated
        ? std::optional{route_command_position} : std::nullopt;
    const auto center = predicted_pool_center(config, command_position);
    if (!track.visible(object_threshold) || !center) {
        return std::nullopt;
    }
    const auto point = rotate_xy(track.center_xy_m, -config.pose.yaw_deg);
    const PointXY local{point[0] + (*center)[0], point[1] + (*center)[1]};
    if (std::hypot(local[0], local[1]) > config.settings.max_range_m) {
        return std::nullopt;
    }
    return local;
}

void ObjectErrorTotals::add(const ObjectAccuracy &frame) {
    unmatched += frame.unmatched;
    matched += static_cast<unsigned>(frame.matches.size());
    for (const auto &match : frame.matches) {
        sum_m += match.error_m;
        worst_m = std::max(worst_m, match.error_m);
    }
}

void ErrorSamples::add(double error_m) {
    if (!std::isfinite(error_m) || error_m < 0) {
        throw std::runtime_error("Localisation error must be finite and nonnegative.");
    }
    values.push_back(error_m);
    sorted = false;
}

std::optional<double> ErrorSamples::percentile(unsigned percent) const {
    if (values.empty()) {
        return std::nullopt;
    }
    if (!sorted) {
        std::sort(values.begin(), values.end());
        sorted = true;
    }
    const auto rank = (values.size() * std::clamp(percent, 1U, 100U) + 99) / 100;
    return values[rank - 1];
}

void Model::update_tracks(std::optional<PointXY> center) {
    std::vector<TrackObservation> observations;
    PointXY view{};
    const bool registered = center && !estimate_rejected &&
                            std::abs(config.pose.roll_deg) <= 1e-6 &&
                            std::abs(config.pose.pitch_deg) <= 1e-6;
    if (registered) {
        const auto world_center = rotate_xy(*center, config.pose.yaw_deg);
        view = {-world_center[0], -world_center[1]};
        for (const auto &object : estimate.objects) {
            const auto &p = object.center_xy_m;
            const auto local = rotate_xy(p, config.pose.yaw_deg);
            observations.emplace_back(PointXY{local[0] + view[0], local[1] + view[1]},
                                      object.shadow_supported && !object.echo_supported);
        }
    }
    if (sweep) {
        // Keep the last pool position through a rear-facing sector. Bound
        // stale memory by two nominal rotations at the route update rate.
        const auto limit = static_cast<unsigned>(std::ceil(
            800 * ping360_heading_interval(config.settings) / route_step_seconds));
        const TrackCoverage coverage{scan, sweep->poses, config.pose.yaw_deg, limit};
        update_object_tracks(object_tracks, observations, view, registered,
                             config.settings.max_range_m, &coverage);
    } else {
        update_object_tracks(object_tracks, observations, view, registered, config.settings.max_range_m);
    }
}

void Model::refresh_accuracy(bool count_sample) {
    const auto centre = pool_coordinates(estimate).center_xy_m;
    const auto &pool = config.pool;
    const auto truth_centre = pool_to_sonar({pool.length_m / 2, pool.width_m / 2,
                                             config.pose.position_m.z});
    scan_position_error_m.reset();
    if (centre && !estimate_rejected) {
        scan_position_error_m = point_distance(*centre, {truth_centre.x, truth_centre.y});
        if (count_sample) {
            scene_position_error_sum_m += *scan_position_error_m;
            scene_position_worst_m = std::max(scene_position_worst_m, *scan_position_error_m);
            ++scene_position_count;
        }
    }

    struct MatchCandidate {
        std::size_t track, box;
        double surface_gap_m, center_error_m;
    };
    struct ScoredTrack {
        PointXY local;
        PointXY pool_xy;
    };
    const auto boxes = sonar::obstacle_boxes(config);
    const auto score = [&](const std::vector<ScoredTrack> &tracks) {
        ObjectAccuracy result;
        // Ground truth is used only here for scoring. Associate a return within 1 m
        // of a box footprint, then report its planar distance to the box centre.
        std::vector<MatchCandidate> possible;
        for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
            const auto &p = tracks[ti].pool_xy;
            for (std::size_t bi = 0; bi < boxes.size(); ++bi) {
                const auto &box = boxes[bi];
                const double gap = sonar::obstacle_footprint_gap_m(box, p[0], p[1]);
                if (gap <= 1) {
                    const PointXY center{(box.min_m.x + box.max_m.x) / 2,
                                         (box.min_m.y + box.max_m.y) / 2};
                    possible.push_back({ti, bi, gap, point_distance(p, center)});
                }
            }
        }
        std::stable_sort(possible.begin(), possible.end(), [](const auto &a, const auto &b) {
            if (a.surface_gap_m != b.surface_gap_m) {
                return a.surface_gap_m < b.surface_gap_m;
            }
            return a.center_error_m < b.center_error_m;
        });
        std::vector<bool> matched_track(tracks.size()), matched_box(boxes.size());
        for (const auto &match : possible) {
            if (matched_track[match.track] || matched_box[match.box]) {
                continue;
            }
            matched_track[match.track] = matched_box[match.box] = true;
            const auto &box = boxes[match.box];
            const auto ground_truth = pool_to_sonar((box.min_m + box.max_m) * 0.5);
            result.matches.push_back({static_cast<unsigned>(match.box + 1),
                                               tracks[match.track].local,
                                               {ground_truth.x, ground_truth.y},
                                               match.center_error_m});
        }
        result.unmatched = static_cast<unsigned>(tracks.size() - result.matches.size());
        return result;
    };
    std::vector<ScoredTrack> tracks;
    for (const auto &track : object_tracks) {
        if (const auto local = track_on_image(track)) {
            tracks.push_back({*local, {track.center_xy_m[0] + pool.length_m / 2,
                                      track.center_xy_m[1] + pool.width_m / 2}});
        }
    }
    object_accuracy = score(tracks);

    // Score one acquisition independently. Transform only for evaluation,
    // never to confirm observations or correct the inferred position.
    std::vector<ScoredTrack> candidates;
    for (const auto &object : estimate.objects) {
        const auto &p = object.center_xy_m;
        const auto world = config.pose.position_m + sonar_to_pool_direction({p[0], p[1], 0});
        candidates.push_back({p, {world.x, world.y}});
    }
    candidate_accuracy = score(candidates);
    if (count_sample) {
        scene_object_errors.add(object_accuracy);
    }
}

void Model::install_snapshot(ScanSnapshot snapshot, bool preserve_playback, bool keep_tracking,
                             const std::optional<NavigationStep> &navigation, bool keep_history) {
    const double saved_progress = progress;
    const bool saved_playing = playing;
    const auto *previous = echo();
    const double previous_range = previous ? previous->apparent_range_m : 0;
    auto next_draft = preserve_playback ? draft : snapshot.config;
    next_draft.pose.position_m = snapshot.config.pose.position_m;
    next_draft.obstacle_time_s = snapshot.config.obstacle_time_s;
    // A rotating head does not invalidate a stationary 400-angle scan. Refresh only
    // this small per-heading result if the head moved while the worker was busy.
    live_ping_preview = preserve_playback && scan_playing && snapshot.sweep &&
                        snapshot.angle_grad != ping.angle_grad;
    if (preserve_playback && snapshot.angle_grad != ping.angle_grad) {
        snapshot.ping = live_ping_preview ? sonar::simulate_ping(snapshot.config, ping.angle_grad)
            : inspect_heading(snapshot.config, snapshot.sweep, snapshot.profiles, ping.angle_grad);
        const auto pose = snapshot.sweep && !live_ping_preview
            ? config_at_heading(snapshot.config, snapshot.sweep->poses[ping.angle_grad]) : snapshot.config;
        snapshot.wavefront = make_wavefront(snapshot.ping.profile.empty() ? snapshot.config : pose, ping.angle_grad);
    }
    const auto displacement = snapshot.config.pose.position_m - config.pose.position_m;
    // Retain measurements only across continuous captures, never across a new setup.
    // Transform the ping origins instead of resampling an already projected bitmap.
    if (snapshot.sweep && sweep_coverage < 100 && keep_history && scan_revision) {
        history.resize(scan.size());
        const double turn = config.pose.yaw_deg - snapshot.config.pose.yaw_deg;
        const auto shift = rotate_xy({displacement.x, displacement.y}, -snapshot.config.pose.yaw_deg);
        for (unsigned h = 0; h < scan.size(); ++h) {
            auto &past = history[h];
            if (!snapshot.profiles[h].empty()) {
                past = {};
                continue;
            }
            if (!scan[h].empty()) {
                past = {std::move(scan[h]), sweep ? sweep->poses[h] : HeadingPose{}, 0};
            }
            if (past.samples.empty()) continue;
            if (++past.age > 8) {
                past = {};
                continue;
            }
            const auto origin = rotate_xy(past.pose.origin, turn);
            past.pose.origin = {origin[0] - shift[0], origin[1] - shift[1]};
            past.pose.yaw_deg += turn;
        }
    } else {
        history.clear();
    }
    precise_fix.reset();
    const bool new_observation = scan_revision == 0 || (!keep_tracking && !preserve_playback) ||
        sonar::length(displacement) >= 0.01 ||
        snapshot.config.obstacle_time_s != config.obstacle_time_s ||
        snapshot.config.settings.water_time_s != config.settings.water_time_s;
    if (!preserve_playback && !mission.zones.empty()) {
        mapped_scan.clear(0,0);
        const auto speed = mission.speed_limit;
        mission = {};
        mission.speed_limit = speed;
    }
    const bool new_scale = config.settings.receiver_sampling != snapshot.config.settings.receiver_sampling ||
                           config.settings.receiver_floor != snapshot.config.settings.receiver_floor ||
                           config.settings.receiver_span_db != snapshot.config.settings.receiver_span_db;
    config = snapshot.config;
    if (!preserve_playback) {
        orbit_waypoints.reset();
        orbit_stats = {};
        orbit_object = std::clamp(orbit_object, 1U, std::max(1U, config.obstacle_count));
        if (sonar::is_robosub(snapshot.config.varied_obstacles) && scan_revision == 0) {
            projection = Projection::Top;
        }
    }
    draft = next_draft;
    ping = std::move(snapshot.ping);
    scan = std::move(snapshot.profiles);
    if (!scan_revision || new_scale || (!preserve_playback && !keep_tracking) ||
        raw.bins != config.settings.range_samples || raw.range_m != config.settings.max_range_m) {
        raw.clear(config.settings.range_samples,config.settings.max_range_m);
        for (unsigned h = 0; h < scan.size(); ++h) raw.receive(h,scan[h],config.settings);
        raw.snapshot = true;
    }
    object_stack.reset();
    scan_heading_step = snapshot.stationary_step;
    sweep = std::move(snapshot.sweep);
    scan_reference = snapshot.reference;
    particles = std::move(snapshot.particles);
    replace_front(std::move(snapshot.wavefront));
    estimate = std::move(snapshot.estimate);
    sector = std::move(snapshot.sector);
    estimate_rejected = false;
    used_object_prior = snapshot.used_object_prior;
    if (!preserve_playback && !keep_tracking) {
        position_anchor.reset();
        route_command_position = {};
        navigation_trail.clear();
        route_worst_error_m = 0;
        object_tracks.clear();
        scene_object_errors = {};
        scene_position_error_sum_m = 0;
        scene_position_worst_m = 0;
        scene_position_count = 0;
    }
    if (navigation) {
        route_command_position = navigation->command_position;
    }
    const auto center = pool_coordinates(estimate).center_xy_m;
    const bool unchanged_estimated_pose = keep_tracking && route_control == RouteControl::Estimated &&
                                         sonar::length(displacement) == 0;
    const auto command_position = navigation || unchanged_estimated_pose
        ? std::optional{route_command_position} : std::nullopt;
    const auto prediction = predicted_pool_center(config, command_position);
    if (center && prediction) {
        estimate_rejected = !consistent_position(estimate, *center, *prediction);
    }
    if (estimate_rejected) {
        estimate.walls.clear();
        estimate.objects.clear();
        estimate.status = PoolInferenceStatus::Insufficient;
        estimate.message = "Position jump rejected; waiting for consistent wall evidence.";
    } else if (center) {
        position_anchor = PositionAnchor{*center, config.pose.position_m, config.pose.yaw_deg,
                                         route_command_position};
    } else if (navigation && sweep && prediction) {
        for (const auto &axis : pool_coordinates(estimate).axes) {
            if (axis) {
                const auto &u = axis->axis;
                const double correction = -axis->sonar_from_center_m -
                                          ((*prediction)[0] * u[0] + (*prediction)[1] * u[1]);
                if (std::abs(correction) <= position_tolerance(estimate)) {
                    const PointXY corrected{(*prediction)[0] + correction * u[0],
                                            (*prediction)[1] + correction * u[1]};
                    position_anchor = PositionAnchor{corrected, config.pose.position_m,
                                                     config.pose.yaw_deg, route_command_position};
                }
                break;
            }
        }
    }
    if (navigation) {
        if (const auto estimated = estimated_route_position()) {
            constexpr std::size_t trail_limit = 600;
            if (navigation_trail.size() == trail_limit) {
                navigation_trail.pop_front();
            }
            navigation_trail.push_back({config.pose.position_m, *estimated, navigation->target,
                                        center.has_value() && !estimate_rejected,
                                        navigation->motion_bias, navigation->approach});
            if (navigation->approach) {
                if (sonar::length(*estimated - navigation->target) <= 0.10) {
                    route_entering = false;
                    route_index = (route_index + 1) % route_steps;
                }
            } else {
                route_worst_error_m = std::max(route_worst_error_m,
                    sonar::length(config.pose.position_m - navigation->target));
            }
        }
    }
    if (new_observation) update_tracks(center);
    refresh_accuracy(new_observation);
    ++scan_revision;
    ++estimate_revision;
    selected = ping.echoes.size();
    if (preserve_playback) {
        select_range(previous_range);
        progress = saved_progress;
        playing = saved_playing;
    } else {
        const unsigned center_ray =
            (config.settings.horizontal_rays / 2) * config.settings.vertical_rays +
            config.settings.vertical_rays / 2;
        for (std::size_t index = 0; index < ping.echoes.size(); ++index) {
            if (received_route(ping.echoes[index])) {
                if (selected == ping.echoes.size()) {
                    selected = index;
                }
                if (ping.echoes[index].ray_id == center_ray && ping.echoes[index].is_multipath()) {
                    selected = index;
                    break;
                }
            }
        }
        restart_playback();
    }
    error = false;
    status = navigation ? "Estimated route: steering from sonar fixes and commanded displacement."
             : sweep ? "Timed sweep cached. Compare motion shows the effect of pose correction."
             : preserve_playback ? "Route demo: stationary scans update asynchronously; intermediate "
                                 "waypoints may be skipped."
                               : "400-angle stationary scan cached. Surface and particle models "
                                 "are uncalibrated approximations.";
    if (estimate_rejected || estimate.held_walls) {
        status = estimate.message;
    } else if (used_object_prior) {
        status = "Position recovered using confirmed object tracks.";
    }
    record_test_sample();
}

void Model::start_live_test(const std::filesystem::path &directory) {
    if (test_recording()) {
        return;
    }
    live_test = {};
    try {
        std::filesystem::create_directories(directory);
        const auto stamp = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        auto session = std::filesystem::absolute(directory) / ("test-" + std::to_string(stamp));
        for (unsigned suffix = 1; !std::filesystem::create_directory(session); ++suffix) {
            session = std::filesystem::absolute(directory) / ("test-" + std::to_string(stamp) + "-" + std::to_string(suffix));
        }
        live_test.csv = session / "scan-results.csv";
        test_output.open(live_test.csv);
        if (!test_output) {
            throw std::runtime_error("Could not open the local results file.");
        }
        test_started = std::chrono::steady_clock::now();
        test_output << std::setprecision(12)
                    << "sample,elapsed_s,scan_revision,route,filter,box_count,moving_boxes,box_seed,"
                       "box_time_s,x_m,y_m,z_m,yaw_deg,pool_length_m,pool_width_m,wall_count,"
                       "object_candidate_count,jump_rejected,estimated_centre_x_m,"
                       "estimated_centre_y_m,position_error_m,objects_local_xy_m,"
                       "speckle_strength,receiver_noise_mean,receiver_seed,object_threshold,"
                                "used_object_prior,confirmed_objects_pool_xy_confidence,remembered_objects_pool_xy_confidence,"
                       "matched_objects,unmatched_tracks,object_error_sum_m,object_worst_error_m,"
                       "box_id_error_m,held_walls,object_evidence,receiver_pulse_shaping,"
                       "route_control,route_motion_bias,target_x_m,target_y_m,navigation_x_m,"
                       "navigation_y_m,route_error_m,navigation_fresh_fix,route_approach,"
                       "short_rescan,sector_headings,sector_pulse_us,broad_pulse_us,"
                       "sweep_coverage_percent,captured_headings,sweep_window_s,obstacle_layout,"
                       "pool_fixture,beam_taper,surface_roughness_m,receiver_floor,receiver_span_db,edge_diffraction,"
                       "auv_body,mount_height_m,layer_speed_delta_m_s,incremental_enabled,incremental_used,course_seed\n";
        record_test_sample();
    } catch (const std::exception &failure) {
        live_test.error = failure.what();
        stop_live_test();
    }
}

void Model::stop_live_test() {
    if (test_recording()) {
        test_output.close();
        if (test_output.fail() && live_test.error.empty()) {
            live_test.error = "Could not finish saving the local results.";
        }
    }
    test_output.clear();
}

void Model::load_latest_test(const std::filesystem::path &directory) {
    if (test_recording()) {
        return;
    }
    try {
        LiveTest loaded;
        for (const auto &entry : std::filesystem::directory_iterator(directory)) {
            if (!entry.is_directory() || entry.path().filename().string().rfind("test-", 0) != 0) {
                continue;
            }
            const auto csv = entry.path() / "scan-results.csv";
            if (std::filesystem::is_regular_file(csv) &&
                (loaded.csv.empty() || std::filesystem::last_write_time(csv) >
                                           std::filesystem::last_write_time(loaded.csv))) {
                loaded.csv = csv;
            }
        }
        if (loaded.csv.empty()) {
            throw std::runtime_error("No saved local test results found.");
        }
        std::ifstream input(loaded.csv);
        std::string line;
        if (!std::getline(input, line) || line.rfind("sample,elapsed_s,scan_revision,", 0) != 0) {
            throw std::runtime_error("Unrecognized local test results.");
        }
        const auto fields = [](const std::string &csv_line) {
            std::vector<std::string> columns;
            std::istringstream stream(csv_line + ',');
            for (std::string value; std::getline(stream, value, ',');) {
                columns.push_back(std::move(value));
            }
            return columns;
        };
        const auto header = fields(line);
        const auto column = [&](const char *name) {
            return static_cast<std::size_t>(std::find(header.begin(), header.end(), name) - header.begin());
        };
        const auto matches = column("matched_objects");
        const auto box_errors = column("box_id_error_m");
        while (std::getline(input, line)) {
            const auto columns = fields(line);
            if (columns.size() < 21) {
                throw std::runtime_error("Incomplete local test row.");
            }
            const bool rejected = columns[17] == "1";
            const auto position_error = columns[20].empty()
                ? std::optional<double>{} : std::optional<double>{std::stod(columns[20])};
            update_test_summary(loaded, rejected, position_error);
            if (matches < header.size()) {
                if (matches + 3 >= columns.size()) {
                    throw std::runtime_error("Incomplete object metrics.");
                }
                loaded.object_opportunities += static_cast<unsigned>(std::stoul(columns[5]));
                loaded.object_errors.matched += static_cast<unsigned>(std::stoul(columns[matches]));
                loaded.object_errors.unmatched += static_cast<unsigned>(std::stoul(columns[matches + 1]));
                loaded.object_errors.sum_m += std::stod(columns[matches + 2]);
                loaded.object_errors.worst_m =
                    std::max(loaded.object_errors.worst_m, std::stod(columns[matches + 3]));
            }
            if (box_errors < columns.size() && box_errors < header.size()) {
                std::istringstream errors(columns[box_errors]);
                for (std::string entry; std::getline(errors, entry, '|');) {
                    const auto delimiter = entry.find(':');
                    if (delimiter == std::string::npos) {
                        throw std::runtime_error("Invalid box error in local results.");
                    }
                    record_object_error(loaded, std::stod(entry.substr(delimiter + 1)));
                }
            }
        }
        if (input.bad()) {
            throw std::runtime_error("Could not read the local results.");
        }
        live_test = std::move(loaded);
    } catch (const std::exception &failure) {
        live_test.error = failure.what();
    }
}

void Model::record_test_sample() {
    if (!test_recording() || scan_revision == 0 || (mission.active() && mission.headings < 400)) {
        return;
    }
    const auto centre = pool_coordinates(estimate).center_xy_m;
    const auto &pose = config.pose.position_m;
    const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - test_started).count();
    const auto position_error = estimate.held_walls ? std::optional<double>{} : scan_position_error_m;
    test_output << live_test.samples + 1 << ',' << elapsed << ',' << scan_revision << ','
                << (route_playing ? static_cast<int>(route_pattern) : -1) << ','
                << static_cast<unsigned>(filter_strength) << ',' << config.obstacle_count << ','
                << config.moving_obstacle_count << ',' << config.obstacle_seed << ','
                << config.obstacle_time_s << ',' << pose.x << ',' << pose.y << ',' << pose.z << ','
                << config.pose.yaw_deg << ',' << config.pool.length_m << ',' << config.pool.width_m
                << ',' << estimate.walls.size() << ',' << estimate.objects.size() << ','
                << estimate_rejected << ',';
    if (position_error) {
        test_output << (*centre)[0] << ',' << (*centre)[1] << ',' << *position_error;
    } else {
        test_output << ",,";
    }
    test_output << ',';
    for (const auto &object : estimate.objects) {
        test_output << object.center_xy_m[0] << ':' << object.center_xy_m[1] << '|';
    }
    const auto &receiver = config.settings;
    test_output << ',' << receiver.speckle_strength << ',' << receiver.receiver_noise_mean << ','
                << receiver.receiver_seed << ',' << object_threshold << ',' << used_object_prior << ',';
    for (const bool fresh : {true, false}) {
        if (!fresh) {
            test_output << ',';
        }
        for (const auto &track : object_tracks) {
            if (track_on_image(track) && track.confirmed(object_threshold) == fresh) {
                test_output << track.center_xy_m[0] << ':' << track.center_xy_m[1] << ':'
                            << track.confidence << '|';
            }
        }
    }
    ObjectErrorTotals frame_totals;
    frame_totals.add(object_accuracy);
    test_output << ',' << frame_totals.matched << ',' << frame_totals.unmatched << ','
                << frame_totals.sum_m << ',' << frame_totals.worst_m << ',';
    for (const auto &match : object_accuracy.matches) {
        test_output << match.box_id << ':' << match.error_m << '|';
    }
    test_output << ',' << estimate.held_walls << ',' << static_cast<unsigned>(object_evidence)
                << ',' << receiver.receiver_pulse_shaping << ',' << static_cast<unsigned>(route_control);
    if (route_playing && route_control == RouteControl::Estimated && !navigation_trail.empty()) {
        const auto &sample = navigation_trail.back();
        test_output << ',' << sample.motion_bias << ',' << sample.target.x << ',' << sample.target.y
                    << ',' << sample.estimated.x << ',' << sample.estimated.y << ',';
        if (!sample.approach) {
            test_output << sonar::length(sample.actual - sample.target);
        }
        test_output << ',' << sample.fresh_fix << ',' << sample.approach;
    } else {
        test_output << ",,,,,,,,";
    }
    test_output << ',' << short_rescan << ',' << sector.headings << ',' << sector.pulse_us
                << ',' << receiver.transmit_duration_us << ',' << (sweep ? sweep_coverage : 0) << ','
                << (sweep ? sweep->headings : 400 / scan_heading_step) << ','
                << (sweep ? sweep->window_seconds : 0) << ',' << config.varied_obstacles << ','
                << config.pool_fixture << ',' << receiver.beam_taper << ','
                << receiver.surface_roughness_m << ',' << receiver.receiver_floor << ','
                << receiver.receiver_span_db << ',' << receiver.edge_diffraction << ','
                << config.auv_body << ',' << config.mount_height_m << ',' << receiver.layer_speed_delta_m_s
                << ',' << incremental_walls << ',' << estimate.incremental << ',' << config.course_seed << '\n';
    test_output.flush();
    if (!test_output) {
        live_test.error = "Local test write failed; recording stopped.";
        stop_live_test();
        return;
    }
    update_test_summary(live_test, estimate_rejected, position_error);
    live_test.object_opportunities += config.obstacle_count;
    live_test.object_errors.add(object_accuracy);
    for (const auto &match : object_accuracy.matches) {
        record_object_error(live_test, match.error_m);
    }
}

bool Model::apply(const sonar::Config &candidate, unsigned angle) {
    return apply_scan(candidate, angle, false);
}

bool Model::apply_scan(const sonar::Config &candidate, unsigned angle, bool keep_history) {
    const bool resume_route = route_playing || route_calibrating;
    const bool resume_pulse = playing;
    const bool same_navigation_frame = route_control == RouteControl::Estimated &&
        config.pool.length_m == candidate.pool.length_m && config.pool.width_m == candidate.pool.width_m &&
        config.pool.depth_m == candidate.pool.depth_m && config.pose.yaw_deg == candidate.pose.yaw_deg &&
        config.pose.pitch_deg == candidate.pose.pitch_deg && config.pose.roll_deg == candidate.pose.roll_deg &&
        sonar::length(config.pose.position_m - candidate.pose.position_m) == 0;
    const auto previous_navigation = same_navigation_frame
        ? predicted_pool_center(config, route_command_position) : std::nullopt;
    try {
        const bool receiver_changed = scan_revision && receiver_changed_at_same_pose(config, candidate);
        auto snapshot = build_scan_snapshot(candidate, angle, filter_strength, {}, 0,
                                            object_evidence, short_rescan, sweep_coverage);
        if (receiver_changed && !estimate.walls.empty()) {
            const auto center = pool_coordinates(snapshot.estimate).center_xy_m;
            const auto previous = pool_coordinates(estimate).center_xy_m;
            if (snapshot.estimate.walls.size() < estimate.walls.size() ||
                (center && previous && point_distance(*center, *previous) > position_tolerance(estimate))) {
                auto options = inference_options(candidate, filter_strength, object_evidence);
                options.heading_poses = snapshot.sweep ? &snapshot.sweep->poses : nullptr;
                retain_previous_walls(snapshot.estimate, estimate, snapshot.profiles, options);
            }
        }
        set_route_playing(false);
        // A coverage change reuses the current pose and scene. Do not reset
        // tracking or promote an old measurement into another observation.
        install_snapshot(std::move(snapshot), false, receiver_changed || keep_history, std::nullopt, keep_history);
        if (keep_history) {
            for (auto &track : object_tracks)
                track.unobserved_updates = std::max(track.unobserved_updates, 1U);
        }
        playing = resume_pulse;
        if (previous_navigation && !pool_coordinates(estimate).center_xy_m) {
            position_anchor = PositionAnchor{*previous_navigation, config.pose.position_m,
                                             config.pose.yaw_deg, route_command_position};
        }
        if (resume_route) {
            set_route_playing(true);
        }
        return true;
    } catch (const std::exception &failure) {
        error = true;
        status = std::string("Not applied: ") + failure.what();
        return false;
    }
}

bool Model::preview_move(sonar::Vec3 position) {
    const auto origin = config.pose.position_m;
    const double margin = config.settings.receiver_radius_m + 0.001;
    double left = margin, right = margin, bottom = margin, top = margin;
    if (config.auv_body) {
        const auto scene = sonar::scene_boxes(config);
        for (unsigned i = 0; i < scene.size(); ++i) {
            if (!sonar::is_hull(config, i + 1)) continue;
            const auto &part = scene[i];
            const auto half = (part.max_m - part.min_m) * 0.5;
            const auto offset = (part.max_m + part.min_m) * 0.5 - origin;
            for (double sx : {-1., 1.}) for (double sy : {-1., 1.}) {
                const auto d = offset + sonar::rotate_obstacle_offset(part, {sx * half.x, sy * half.y, 0});
                left = std::max(left, 0.001 - d.x);
                right = std::max(right, 0.001 + d.x);
                bottom = std::max(bottom, 0.001 - d.y);
                top = std::max(top, 0.001 + d.y);
            }
        }
    }
    if (left + right >= config.pool.length_m || bottom + top >= config.pool.width_m) return false;
    position_preview = {std::clamp(position.x, left, config.pool.length_m - right),
                        std::clamp(position.y, bottom, config.pool.width_m - top), origin.z};
    auto candidate = config;
    candidate.pose.position_m = position_preview;
    try {
        sonar::validate(candidate);
        return true;
    } catch (const std::invalid_argument &) {
        return false;
    }
}

bool Model::move_stationary(sonar::Vec3 position) {
    set_route_playing(false);
    position.z = config.pose.position_m.z;
    const double clearance = config.settings.receiver_radius_m;
    if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z) ||
        position.x <= clearance || position.x >= config.pool.length_m - clearance ||
        position.y <= clearance || position.y >= config.pool.width_m - clearance ||
        position.z <= clearance || position.z >= config.pool.depth_m - clearance) {
        error = true;
        status = "Position not applied: keep the receiver aperture clear of all pool surfaces.";
        return false;
    }
    auto candidate = config;
    candidate.pose.position_m = position;
    try {
        auto snapshot = build_scan_snapshot(candidate, ping.angle_grad, filter_strength,
                                            wall_prior(candidate), 0, object_evidence, short_rescan, sweep_coverage);
        install_snapshot(std::move(snapshot), false, true);
        set_scan_playing(false);
        status = raw_view ? "Sonar moved. Raw bearings held. Select Scan to refresh them." :
                 estimate_rejected ? estimate.message : sweep ? "Sonar moved. Sector updated."
                                                              : "Stationary sonar moved. Full scan updated.";
        return true;
    } catch (const std::exception &failure) {
        error = true;
        status = std::string("Move not applied: ") + failure.what();
        return false;
    }
}

void Model::load_pool(const std::filesystem::path &path, char station,
                      const std::filesystem::path &recording_path) {
    try {
        auto candidate = sonar::read_config(path);
        if (station) {
            // X from the left, Y from the bottom of the published 5 m tank.
            // F and G have no dimension arrows and are visual estimates.
            constexpr std::array<PointXY,7> positions{{
                {4.50,1.80},{2.30,2.90},{0.50,0.50},{1.80,0.50},
                {4.15,0.60},{0.85,0.80},{0.50,2.30}}};
            const auto &pos = positions.at(static_cast<std::size_t>(station-'A'));
            candidate.pose.position_m.x = pos[0];
            candidate.pose.position_m.y = pos[1];
        }
        if (mission.active()) stop_mission();
        set_route_playing(false);
        set_scan_playing(false);
        if (!apply(candidate,0)) return;
        msis_station = station;
        config_path = path;
        compare_motion = show_recording = show_autonomy = false;
        filtered_view = front_only = hide_sonar = false;
        set_estimated_pool(false);
        raw_view = true;
        transport_tab = TransportTab::Play;
        settings_open = false;
        settings_tab = SettingsTab::Pool;
        status = "Loaded " + path.filename().string();
        if (!recording_path.empty()) {
            if (std::filesystem::exists(recording_path)) load_recording(recording_path);
            else status += " | Drop " + recording_path.filename().string() + " to compare.";
        }
    } catch (const std::exception &failure) {
        error = true;
        status = std::string("Could not load pool or recording: ") + failure.what();
    }
}

void Model::reload() {
    if (msis_station) return load_pool(config_path,msis_station);
    try {
        const auto candidate =
            config_path.empty() ? sonar::Config{} : sonar::read_config(config_path);
        apply(candidate, ping.angle_grad);
    } catch (const std::exception &failure) {
        error = true;
        status = std::string("Reload failed: ") + failure.what();
    }
}

void Model::refresh_saved_setups(const std::filesystem::path &directory) {
    saved_setups.clear();
    selected_setup = 0;
    try {
        if (std::filesystem::exists(directory)) {
            for (const auto &entry : std::filesystem::directory_iterator(directory)) {
                if (entry.is_regular_file() && entry.path().extension() == ".cfg") {
                    saved_setups.push_back(entry.path());
                }
            }
        }
        std::sort(saved_setups.rbegin(), saved_setups.rend());
    } catch (const std::exception &failure) {
        error = true;
        status = std::string("Could not list saved setups: ") + failure.what();
    }
}

bool Model::save_setup(const std::filesystem::path &directory) {
    std::filesystem::path partial;
    try {
        std::filesystem::create_directories(directory);
        const auto now = std::chrono::system_clock::now();
        const auto time = std::chrono::system_clock::to_time_t(now);
        const auto *local = std::localtime(&time);
        if (!local) {
            throw std::runtime_error("Could not format the current time.");
        }
        std::ostringstream name;
        const auto fraction = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch());
        name << std::put_time(local, "%Y-%m-%d %H-%M-%S") << '.' << std::setfill('0')
             << std::setw(3) << fraction.count() % 1000 << " (" << config.obstacle_count << " boxes)";
        const auto stem = name.str();
        auto path = directory / (stem + ".cfg");
        for (unsigned suffix = 2; std::filesystem::exists(path) || std::filesystem::exists(path.string() + ".tmp");
             ++suffix) {
            path = directory / (stem + "~" + std::to_string(suffix) + ".cfg");
        }
        partial = path;
        partial += ".tmp";
        std::ofstream output(partial);
        output.exceptions(std::ios::badbit | std::ios::failbit);
        output << std::setprecision(std::numeric_limits<double>::max_digits10) << setup_version
               << static_cast<unsigned>(filter_strength) << ' ' << static_cast<unsigned>(object_evidence) << ' '
               << static_cast<unsigned>(route_pattern) << ' ' << static_cast<unsigned>(route_control) << ' '
               << ping.angle_grad << ' ' << static_cast<unsigned>(channel) << ' '
               << static_cast<unsigned>(projection) << ' ' << object_threshold << ' ' << gain_db << ' '
               << dynamic_range_db << ' ' << scan_speed_grad_s << ' ' << playback_seconds << ' '
               << simulation_window_ms << ' ' << short_rescan << ' ' << route_motion_bias << ' '
               << estimated_pool << ' ' << sonar_aligned << ' ' << wavefront_mode << ' ' << all_returns << ' '
               << show_particle_markers << ' ' << loop_playback << ' ' << transport_fade << ' '
               << sweep_coverage << ' ' << simulation_speed << ' ' << calibration_step << ' '
               << near_filter << ' ' << mute_hull << '\n';
        sonar::write_config(output, config);
        output.close();
        std::filesystem::rename(partial, path);
        refresh_saved_setups(directory);
        const auto saved = std::find(saved_setups.begin(), saved_setups.end(), path);
        if (saved != saved_setups.end()) {
            selected_setup = static_cast<std::size_t>(saved - saved_setups.begin());
        }
        error = false;
        status = "Saved setup: " + path.stem().string();
        return true;
    } catch (const std::exception &failure) {
        if (!partial.empty()) {
            std::error_code ignored;
            std::filesystem::remove(partial, ignored);
        }
        error = true;
        status = std::string("Setup not saved: ") + failure.what();
        return false;
    }
}

bool Model::load_setup(const std::filesystem::path &path) {
    try {
        std::ifstream input(path);
        std::string header;
        if (!std::getline(input, header)) {
            throw std::runtime_error("Cannot read the saved setup.");
        }
        const auto options = read_viewer_settings(header);
        const auto candidate = sonar::read_config(input);
        const auto strength = static_cast<FilterStrength>(options.filter);
        const auto evidence = static_cast<ObjectEvidence>(options.evidence);
        auto snapshot = build_scan_snapshot(candidate, options.angle, strength, {}, 0,
                                            evidence, options.rescan, options.coverage);
        set_route_playing(false);
        set_scan_playing(false);
        filter_strength = strength;
        object_evidence = evidence;
        route_pattern = static_cast<RoutePattern>(options.route);
        route_control = static_cast<RouteControl>(options.control);
        projection = static_cast<Projection>(options.projection);
        channel = static_cast<Channel>(options.channel);
        object_threshold = options.threshold;
        gain_db = options.gain;
        dynamic_range_db = options.span;
        scan_speed_grad_s = options.scan_speed;
        playback_seconds = options.cycle;
        simulation_window_ms = options.window;
        short_rescan = options.rescan;
        sweep_coverage = options.coverage;
        simulation_speed = options.speed;
        calibration_step = options.calibration_step;
        near_filter = options.near_filter;
        mute_hull = options.mute_hull;
        route_motion_bias = options.motion_bias;
        estimated_pool = options.estimated;
        sonar_aligned = options.aligned;
        wavefront_mode = options.wavefront;
        all_returns = options.all_returns;
        show_particle_markers = options.particles;
        loop_playback = options.loop;
        transport_fade = options.fade;
        move_sonar_mode = position_dragging = false;
        install_snapshot(std::move(snapshot), false, false, std::nullopt, false);
        status = "Loaded setup: " + path.stem().string();
        return true;
    } catch (const std::exception &failure) {
        error = true;
        status = std::string("Setup not loaded: ") + failure.what();
        return false;
    }
}

void Model::change_angle(int delta) {
    const auto angle =
        static_cast<unsigned>((static_cast<int>(ping.angle_grad) + delta + 400) % 400);
    set_angle(angle);
}

sonar::Config Model::ray_config() const {
    if (!sweep || live_ping_preview || ping.profile.empty() || move_sonar_mode) return config;
    return config_at_heading(config, sweep->poses[ping.angle_grad]);
}

void Model::set_angle(unsigned angle, bool manual) {
    if (mission.active() || (manual && route_calibrating)) {
        return;
    }
    // The spinning head can already be outside the last completed sector.
    // Preview a single live ping without inserting it into the captured scan.
    live_ping_preview = sweep && !manual && scan_playing;
    auto result = live_ping_preview ? sonar::simulate_ping(config, angle) :
                                      inspect_heading(config, sweep, scan, angle);
    const auto pose = sweep && !live_ping_preview && !result.profile.empty()
        ? config_at_heading(config, sweep->poses[angle]) : config;
    auto front = make_wavefront(pose, angle);
    replace_front(std::move(front));
    progress = 0;
    ping = std::move(result);
    selected = ping.echoes.size();
    for (std::size_t index = 0; index < ping.echoes.size(); ++index) {
        if (received_route(ping.echoes[index])) {
            select(index);
            break;
        }
    }
    if (manual) {
        restart_playback();
        scan_playing = false;
        scan_phase_grad = angle;
    }
}

void Model::analyze_file(RecordingFit method) {
    recording_estimate = analyze_recording(recording.frame,method,recording.msis);
    recording_fit = method;
    analyzed_revision = recording.frame.revision;
}

void Model::load_recording(const std::filesystem::path &file) {
    std::ifstream input(file);
    if (!input) throw std::runtime_error("Cannot open sonar recording");
    recording.load(input,file.filename().string());
    if (mission.active()) stop_mission();
    set_route_playing(false);
    analyze_file(RecordingFit::Direct);
    raw_view = show_recording = true;
    filtered_view = false;
    profile_open = details_open = test_open = false;
    front_only = !recording.msis;
    hide_sonar = false;
    compare_motion = config.settings.max_range_m == recording.range_m &&
                     config.settings.range_samples == recording.samples;
    set_estimated_pool(false);
    status = "Recording analysis uses measured samples only. No simulated pose or pool dimensions.";
}

void Model::set_scan_playing(bool enabled) {
    if (mission.active()) return;
    if (!enabled && route_calibrating) {
        return;
    }
    if (enabled && !scan_playing) {
        if (raw.snapshot) raw.clear(config.settings.range_samples,config.settings.max_range_m);
        if (!raw.present.test(ping.angle_grad))
            raw.receive(ping.angle_grad,sonar::simulate_ping(config,ping.angle_grad,1,++acquisition).profile,config.settings);
        scan_phase_grad = ping.angle_grad;
        if (wavefront_mode && !emission_started) {
            emitted_fronts.push_back({make_wavefront(config, ping.angle_grad, 8, 64),
                                      ping.angle_grad, scan_revision,
                                      progress * display_horizon_s()});
            emission_started = true;
            emission_phase_s = 0;
        }
    }
    scan_playing = enabled;
}

void Model::advance_scan(double seconds) {
    if (!std::isfinite(seconds) || seconds < 0) {
        throw std::invalid_argument("scan time step must be finite and nonnegative");
    }
    if (!scan_playing) {
        return;
    }
    scan_speed_grad_s = std::clamp(scan_speed_grad_s, 2.0, 80.0);
    const double rate = head_rate_grad_s();
    const auto start = static_cast<unsigned>(scan_phase_grad);
    const auto steps = static_cast<unsigned>(std::min(400.,std::floor(scan_phase_grad-start+seconds*rate)));
    scan_phase_grad = std::fmod(scan_phase_grad + std::fmod(seconds, 400.0 / rate) * rate, 400.0);
    auto angle = static_cast<unsigned>(scan_phase_grad);
    if (route_calibrating) {
        const auto offset = (angle + 400 - calibration_start_heading) % 400;
        angle = (calibration_start_heading + (offset / active_calibration_step) * active_calibration_step) % 400;
    }
    if (angle != ping.angle_grad) {
        const double saved_progress = progress;
        const bool saved_playing = playing;
        set_angle(angle, false);
        progress = saved_progress;
        playing = saved_playing;
    }
    // A graphical frame can span several pings. A background route snapshot
    // alone never writes a row. Reuse static profiles only at the same pose.
    for (unsigned i = 1; i <= steps; ++i) {
        const auto h = (start+i)%400;
        if (route_calibrating && (h+400-calibration_start_heading)%active_calibration_step) continue;
        if (config.settings.receiver_sampling) {
            auto fresh = sonar::simulate_ping(config,h,1,++acquisition);
            raw.receive(h,fresh.profile,config.settings);
            if (h == ping.angle_grad) ping = std::move(fresh);
        } else if (h == ping.angle_grad && !ping.profile.empty()) raw.receive(h,ping.profile,config.settings);
        else if (!sweep && !scan[h].empty()) raw.receive(h,scan[h],config.settings);
        else raw.receive(h,sonar::simulate_ping(config,h).profile,config.settings);
    }
}

double Model::head_rate_grad_s() const {
    if (route_calibrating) {
        return active_calibration_step / ping360_heading_interval(config.settings);
    }
    return sweep_coverage ? 1 / ping360_heading_interval(config.settings) : scan_speed_grad_s;
}

void Model::set_sweep_coverage(unsigned percent) {
    const auto previous = sweep_coverage;
    if (percent == previous) {
        return;
    }
    sweep_coverage = std::min(percent, 100U);
    if (!apply_scan(config, ping.angle_grad, true)) {
        sweep_coverage = previous;
    }
}

void Model::localize_nearest_object() {
    set_route_playing(false);
    set_scan_playing(false);
    playing = false;
    precise_fix.reset();
    try {
        std::optional<PointXY> aim;
        for (const auto &track : object_tracks) {
            if (const auto p = track_on_image(track); p && track.confirmed(object_threshold) &&
                (!aim || std::hypot((*p)[0], (*p)[1]) < std::hypot((*aim)[0], (*aim)[1]))) {
                aim = p;
            }
        }
        auto broad = build_scan_snapshot(config, ping.angle_grad, filter_strength, {}, 0,
                                        ObjectEvidence::Combined);
        if (broad.estimate.status != PoolInferenceStatus::SupportedRectangle) {
            status = "Precision scan needs a complete stationary wall fit.";
            return;
        }
        if (!aim) {
            for (const auto &object : broad.estimate.objects) {
                const auto &p = object.center_xy_m;
                if (object.echo_supported && object.shadow_supported &&
                    (!aim || std::hypot(p[0], p[1]) < std::hypot((*aim)[0], (*aim)[1]))) {
                    aim = p;
                }
            }
        }
        if (!aim) {
            status = "Precision scan needs a confirmed track or a matching echo and shadow.";
            return;
        }
        const double distance = std::hypot((*aim)[0], (*aim)[1]);
        auto focused = config;
        auto &settings = focused.settings;
        settings.max_range_m = std::min(settings.max_range_m, distance + std::max(1.5, distance * 0.25));
        settings.range_samples = 1200;
        settings.transmit_duration_us = std::min(settings.transmit_duration_us, 40.0);
        const double energy_ratio = settings.transmit_duration_us / config.settings.transmit_duration_us;
        constexpr double steps_per_radian = 200 / 3.14159265358979323846;
        const auto bearing = static_cast<int>(std::lround(std::atan2((*aim)[1], (*aim)[0]) * steps_per_radian));
        std::vector<unsigned> headings;
        for (int offset = -10; offset <= 10; ++offset) {
            headings.push_back(static_cast<unsigned>((bearing + offset + 400) % 400));
        }
        const auto options = inference_options(focused, FilterStrength::Strict, ObjectEvidence::Combined);
        std::array<std::vector<EstimatedObject>, 3> observations;
        const auto workers = scan_worker_count();
        for (auto &sample : observations) {
            ScanProfiles profiles;
            capture_sector(profiles, focused, headings, workers, energy_ratio);
            sample = infer_sector_objects(profiles, broad.estimate, options);
            sample.erase(std::remove_if(sample.begin(), sample.end(), [&](const auto &object) {
                return !object.echo_supported || object.support_angles < 5 ||
                       point_distance(object.center_xy_m, *aim) > 1;
            }), sample.end());
            if (sample.empty()) {
                status = "Precision scan found no consistent echo in the selected sector.";
                return;
            }
            ++settings.receiver_seed;
        }
        double best_score = std::numeric_limits<double>::infinity();
        std::optional<PreciseObjectFix> fix;
        for (const auto &a : observations[0]) {
            for (const auto &b : observations[1]) {
                const double first_gap = point_distance(a.center_xy_m, b.center_xy_m);
                if (first_gap > 0.25) {
                    continue;
                }
                for (const auto &c : observations[2]) {
                    const double spread = std::max({first_gap, point_distance(a.center_xy_m, c.center_xy_m),
                                                   point_distance(b.center_xy_m, c.center_xy_m)});
                    if (spread > 0.25) {
                        continue;
                    }
                    const PointXY point{(a.center_xy_m[0] + b.center_xy_m[0] + c.center_xy_m[0]) / 3,
                                        (a.center_xy_m[1] + b.center_xy_m[1] + c.center_xy_m[1]) / 3};
                    const bool shadow = static_cast<int>(a.shadow_supported) + b.shadow_supported + c.shadow_supported >= 2;
                    const double score = point_distance(point, *aim) + spread + (shadow ? 0 : 0.25);
                    if (score < best_score) {
                        fix = PreciseObjectFix{point, spread, shadow, std::nullopt};
                        best_score = score;
                    }
                }
            }
        }
        if (!fix) {
            status = "Precision scan did not confirm a repeatable echo position.";
            return;
        }
        estimated_pool = true;
        install_snapshot(std::move(broad), false, true);
        playing = false;
        // Score against simulation truth only after selecting the echo.
        const auto position = config.pose.position_m;
        const auto echo_position = position + sonar_to_pool_direction({fix->point[0], fix->point[1], 0});
        const auto boxes = sonar::obstacle_boxes(config);
        double nearest_range = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < boxes.size(); ++i) {
            const auto &box = boxes[i];
            const double range = sonar::obstacle_footprint_gap_m(box, position.x, position.y);
            if (range < nearest_range) {
                nearest_range = range;
                const auto center = (box.min_m + box.max_m) * 0.5;
                fix->nearest_box = PreciseObjectFix::BoxError{
                    static_cast<unsigned>(i + 1), std::hypot(echo_position.x - center.x, echo_position.y - center.y)};
            }
        }
        precise_fix = fix;
        std::ostringstream message;
        message << std::fixed << std::setprecision(2) << "Precision scan: apparent echo at "
                << std::hypot(fix->point[0], fix->point[1]) << " m, repeat spread " << 100 * fix->spread_m << " cm";
        status = message.str();
    } catch (const std::exception &failure) {
        error = true;
        status = std::string("Precision scan failed: ") + failure.what();
    }
}

void Model::set_channel(Channel new_channel) {
    estimated_pool = false;
    const auto *previous = echo();
    const double range_m = previous ? previous->apparent_range_m : 0.0;
    channel = new_channel;
    select_range(range_m);
    if (echo() && !error) {
        status = "Selected the nearest eligible arrival in this channel.";
    }
}

void Model::set_estimated_pool(bool enabled) {
    if (enabled) {
        set_channel(Channel::Combined);
    }
    estimated_pool = enabled;
    if (enabled) {
        status = "Estimated pool: level-scan rectangular prior; support/residual are heuristics, "
                 "not probabilities.";
    }
}

void Model::set_filter_strength(FilterStrength strength) {
    set_inference_options(strength, object_evidence, short_rescan);
}

void Model::set_object_evidence(ObjectEvidence evidence) {
    set_inference_options(filter_strength, evidence, short_rescan);
}

void Model::toggle_object_stack() {
    if (route_playing || sweep || config.moving_obstacle_count) {
        status = "Stacking needs a stationary snapshot with static obstacles.";
        return;
    }
    if (object_stack) {
        object_stack.reset();
    } else {
        auto second = config, third = config;
        ++second.settings.receiver_seed;
        third.settings.receiver_seed += 2;
        second.settings.water_time_s = std::min(3600.0, config.settings.water_time_s + 1);
        third.settings.water_time_s = std::min(3600.0, config.settings.water_time_s + 2);
        ScanProfiles stack;
        trace_headings(scan.size(), scan_worker_count(), [&](std::size_t heading) {
            const auto &first = scan[heading];
            if (first.empty()) {
                return;
            }
            const auto next = sonar::simulate_ping(second, static_cast<unsigned>(heading)).profile;
            const auto last = sonar::simulate_ping(third, static_cast<unsigned>(heading)).profile;
            auto &output = stack[heading];
            output.resize(first.size());
            for (std::size_t bin = 0; bin < first.size(); ++bin) {
                const double b = next[bin].combined_intensity(), c = last[bin].combined_intensity();
                output[bin].center_range_m = first[bin].center_range_m;
                // The stack is a combined image. The original labelled channels stay in scan.
                output[bin].direct_intensity = std::clamp(first[bin].combined_intensity(),
                                                           std::min(b, c), std::max(b, c));
                // Muting before the median can change which ping supplies the middle value.
                if (config.auv_body) {
                    const double x = b - next[bin].hull_intensity, y = c - last[bin].hull_intensity;
                    output[bin].hull_intensity = output[bin].direct_intensity -
                        std::clamp(first[bin].combined_intensity() - first[bin].hull_intensity,
                                   std::min(x, y), std::max(x, y));
                }
            }
        });
        object_stack = std::move(stack);
    }
    if (uses_contours(object_evidence)) {
        const auto options = inference_options(config, filter_strength, object_evidence);
        estimate.objects = infer_sector_objects(scan, estimate, options, object_stack ? &*object_stack : nullptr);
        sector = short_rescan ? scan_object_sectors(config, filter_strength, object_evidence, estimate,
                                                    scan_worker_count()) : SectorRescan{};
        refresh_accuracy(false);
    }
    ++estimate_revision;
    status = object_stack ? "Median of 3 stationary scans (simulated t, t+1 s, t+2 s)."
                          : "Using the original scan for contours.";
}

void Model::set_short_rescan(bool enabled) {
    set_inference_options(filter_strength, object_evidence, enabled);
}

void Model::set_inference_options(FilterStrength strength, ObjectEvidence evidence, bool use_rescan) {
    if (strength != filter_strength || evidence != object_evidence || use_rescan != short_rescan) {
        stop_mission();
        if (route_pattern == RoutePattern::ObjectOrbit) {
            set_route_playing(false);
            orbit_waypoints.reset();
            orbit_stats = {};
        }
        invalidate_route_work();
        const bool refit_walls = strength != filter_strength;
        if (refit_walls) {
            estimate = fit_pool(scan, config, strength, evidence, {}, sweep ? &sweep->poses : nullptr,
                                scan_heading_step);
            estimate_rejected = false;
            used_object_prior = false;
            position_anchor.reset();
            if (const auto center = pool_coordinates(estimate).center_xy_m) {
                position_anchor = PositionAnchor{*center, config.pose.position_m, config.pose.yaw_deg,
                                                 route_command_position};
            }
            scene_position_error_sum_m = 0;
            scene_position_worst_m = 0;
            scene_position_count = 0;
        }
        if (!refit_walls || object_stack) {
            auto options = inference_options(config, strength, evidence);
            options.heading_poses = sweep ? &sweep->poses : nullptr;
            estimate.objects = estimate.held_walls ? std::vector<EstimatedObject>{}
                : infer_sector_objects(scan, estimate, options, object_stack ? &*object_stack : nullptr);
        }
        sector = use_rescan ? scan_object_sectors(config, strength, evidence, estimate, scan_worker_count())
                            : SectorRescan{};
        object_tracks.clear();
        filter_strength = strength;
        object_evidence = evidence;
        short_rescan = use_rescan;
        scene_object_errors = {};
        refresh_accuracy(refit_walls);
        ++estimate_revision;
    }
}

sonar::Vec3 Model::route_waypoint(unsigned index) const {
    constexpr double full_turn = 6.28318530717958647692;
    const double phase = (index % route_steps) * full_turn / route_steps;
    const double margin = config.settings.return_model == sonar::ReturnModel::ReceiverPaths
                              ? config.settings.receiver_radius_m
                              : 0;
    const double half_x = config.pool.length_m / 2;
    const double half_y = config.pool.width_m / 2;
    const double fraction = static_cast<double>(index % route_steps) / route_steps;
    const double out_and_back = 1 - 4 * std::abs(fraction - 0.5);
    double x = std::cos(phase), y = std::sin(phase);
    switch (route_pattern) {
    case RoutePattern::Ellipse:
        break;
    case RoutePattern::FigureEight:
        x = std::sin(phase);
        y = std::sin(2 * phase);
        break;
    case RoutePattern::WallPass:
        x = out_and_back;
        y = -1;
        break;
    case RoutePattern::Zigzag:
        x = out_and_back;
        y = 1 - 4 * std::abs(std::fmod(3 * fraction, 1.0) - 0.5);
        break;
    case RoutePattern::ObjectOrbit:
        return orbit_waypoints ? (*orbit_waypoints)[index % route_steps] : config.pose.position_m;
    }
    return {half_x + 0.65 * (half_x - margin) * x,
            half_y + 0.65 * (half_y - margin) * y, config.pose.position_m.z};
}

std::optional<sonar::Vec3> Model::estimated_route_position() const {
    const auto local_center = predicted_pool_center(config, route_command_position);
    if (!local_center) {
        return std::nullopt;
    }
    const auto center = rotate_xy(*local_center, config.pose.yaw_deg);
    return sonar::Vec3{config.pool.length_m / 2 - center[0], config.pool.width_m / 2 - center[1],
                       config.pose.position_m.z};
}

std::optional<sonar::Vec3> Model::try_route_motion(sonar::Config &next, sonar::Vec3 command) const {
    const auto boxes = sonar::scene_boxes(next);
    const auto start = config.pose.position_m;
    const double bias_angle = route_motion_bias ? 2.0 : 0.0;
    const double bias_scale = route_motion_bias ? 1.03 : 1.0;
    // Use the simulator's collision check as an interlock. Retry bounded motions
    // to either side, always accumulating the command actually issued.
    for (const double scale : {1.0, 0.5}) {
        for (const double turn : {0.0, 35.0, -35.0, 70.0, -70.0, 105.0, -105.0}) {
            const auto steer = rotate_xy({scale * command.x, scale * command.y}, turn);
            const auto motion = rotate_xy(steer, bias_angle);
            next.pose.position_m = start + sonar::Vec3{bias_scale * motion[0], bias_scale * motion[1], 0};
            if (sonar::obstacle_blocks_segment(boxes, start, next.pose.position_m)) {
                continue;
            }
            try {
                sonar::validate(next);
                return sonar::Vec3{steer[0], steer[1], 0};
            } catch (const std::invalid_argument &) {
                // Try another steering direction or a shorter motion.
            }
        }
    }
    return std::nullopt;
}

void Model::set_route_control(RouteControl control) {
    if (control != route_control) {
        const bool resume = route_playing || route_calibrating;
        set_route_playing(false);
        route_control = control;
        route_command_position = {};
        navigation_trail.clear();
        route_worst_error_m = 0;
        position_anchor.reset();
        if (const auto center = pool_coordinates(estimate).center_xy_m; center && !estimate_rejected) {
            position_anchor = PositionAnchor{*center, config.pose.position_m, config.pose.yaw_deg, {}};
        }
        set_route_playing(resume);
    }
}

void Model::set_route_pattern(RoutePattern pattern) {
    if (pattern != route_pattern) {
        const bool resume = route_playing || route_calibrating;
        set_route_playing(false);
        route_pattern = pattern;
        orbit_waypoints.reset();
        orbit_stats = {};
        navigation_trail.clear();
        route_worst_error_m = 0;
        set_route_playing(resume && pattern != RoutePattern::ObjectOrbit);
    }
}

void Model::set_route_playing(bool enabled) {
    stop_mission();
    if (!enabled) {
        invalidate_route_work();
        route_playing = false;
        route_calibrating = false;
        calibration_remaining_s = 0;
        return;
    }
    if (route_playing || route_calibrating) {
        return;
    }
    invalidate_route_work();
    if (route_pattern == RoutePattern::ObjectOrbit) {
        if (prepare_orbit()) {
            route_elapsed_s = 0;
            position_dragging = false;
            move_sonar_mode = false;
            position_anchor.reset();
            route_playing = true;
            status = "Object orbit: one scan per waypoint with the object positions held.";
        }
        return;
    }
    if (sweep_coverage) {
        start_calibration(calibration_step);
        return;
    }
    begin_route();
}

void Model::select_next_orbit_object() {
    if (config.obstacle_count > 1) {
        set_route_playing(false);
        orbit_object = orbit_object % config.obstacle_count + 1;
        orbit_waypoints.reset();
        orbit_stats = {};
    }
}

bool Model::prepare_orbit() {
    if (orbit_waypoints && orbit_stats.scans < route_steps) {
        // A paused job may have been dropped before its scan was installed.
        route_index = orbit_stats.scans;
        return true;
    }
    if (config.obstacle_count == 0) {
        status = "Object orbit needs at least one object. Add objects in Pool and apply the draft.";
        return false;
    }
    const auto boxes = sonar::scene_boxes(config);
    const auto &target = boxes[orbit_object - 1];
    const auto center = (target.min_m + target.max_m) * 0.5;
    const auto half = (target.max_m - target.min_m) * 0.5;
    const double extent = target.shape == sonar::ObstacleShape::Sphere ||
                          target.shape == sonar::ObstacleShape::Cylinder
        ? half.x : std::hypot(half.x, half.y);
    const double minimum_radius = extent + sonar::minimum_range_m + 0.1 + config.settings.receiver_radius_m;
    auto probe = config;
    std::array<sonar::Vec3, route_steps> plan;
    for (const double extra : {0.85, 0.45, 0.0, 1.25}) {
        bool blocked = false;
        for (std::size_t index = 0; index < plan.size(); ++index) {
            const double angle = static_cast<double>(index) * 6.283185307179586 / route_steps;
            const double radius = minimum_radius + extra;
            probe.pose.position_m = center + sonar::Vec3{radius * std::cos(angle), radius * std::sin(angle), 0};
            try {
                sonar::validate(probe);
            } catch (const std::invalid_argument &) {
                blocked = true;
                break;
            }
            plan[index] = probe.pose.position_m;
        }
        if (blocked) {
            continue;
        }
        for (std::size_t index = 0; index < plan.size(); ++index) {
            blocked |= sonar::obstacle_blocks_segment(boxes, plan[index], plan[(index + 1) % plan.size()]);
        }
        if (!blocked) {
            orbit_waypoints = plan;
            orbit_stats = {};
            route_index = 0;
            return true;
        }
    }
    status = "No clear orbit around this object. Try another target or fewer objects.";
    return false;
}

void Model::score_orbit_sample() {
    ++orbit_stats.scans;
    orbit_stats.last_error_m.reset();
    orbit_stats.last_footprint_gap_m.reset();
    const auto origin = pool_coordinates(estimate).center_xy_m;
    if (!origin || estimate_rejected || estimate.held_walls) {
        return;
    }
    ++orbit_stats.fixes;
    const auto pool_center = rotate_xy(*origin, config.pose.yaw_deg);
    const auto boxes = sonar::obstacle_boxes(config);
    const auto &target = boxes[orbit_object - 1];
    const auto center = (target.min_m + target.max_m) * 0.5;
    constexpr double gate_m = 0.5;
    double best_center_error = std::numeric_limits<double>::infinity();
    for (const auto &object : estimate.objects) {
        const auto p = rotate_xy(object.center_xy_m, config.pose.yaw_deg);
        const double x = p[0] + config.pool.length_m / 2 - pool_center[0];
        const double y = p[1] + config.pool.width_m / 2 - pool_center[1];
        const double gap = sonar::obstacle_footprint_gap_m(target, x, y);
        const double center_error = std::hypot(x - center.x, y - center.y);
        if (gap > gate_m || center_error >= best_center_error) {
            continue;
        }
        const auto closer_to_other = std::any_of(boxes.begin(), boxes.end(), [&](const auto &other) {
            return &other != &target && sonar::obstacle_footprint_gap_m(other, x, y) < gap;
        });
        if (!closer_to_other) {
            best_center_error = center_error;
            orbit_stats.last_error_m = center_error;
            orbit_stats.last_footprint_gap_m = gap;
        }
    }
    if (orbit_stats.last_error_m) {
        ++orbit_stats.found;
        orbit_stats.sum_error_m += *orbit_stats.last_error_m;
        orbit_stats.worst_error_m = std::max(orbit_stats.worst_error_m, *orbit_stats.last_error_m);
    }
}

void Model::start_calibration(unsigned step) {
    active_calibration_step = step;
    calibration_remaining_s = (400 / step) * ping360_heading_interval(config.settings);
    calibration_start_heading = ping.angle_grad;
    scan_phase_grad = calibration_start_heading;
    route_calibrating = true;
    set_scan_playing(true);
    status = "Calibrating: holding position for a full Ping360 sweep.";
}

void Model::begin_route() {
    const auto start = route_control == RouteControl::Estimated
        ? estimated_route_position() : std::optional{config.pose.position_m};
    if (!start) {
        status = "Estimated route needs an initial two-axis sonar fix.";
        return;
    }
    if (route_control == RouteControl::Scripted && estimate_rejected) {
        position_anchor.reset(); // Restart intentionally allows reacquisition.
    }
    double nearest = std::numeric_limits<double>::infinity();
    for (unsigned index = 0; index < route_steps; ++index) {
        const auto delta = route_waypoint(index) - *start;
        const double distance = sonar::dot(delta, delta);
        if (distance < nearest) {
            route_index = index;
            nearest = distance;
        }
    }
    route_entering = route_control == RouteControl::Estimated && nearest > 0.10 * 0.10;
    route_elapsed_s = 0;
    route_obstacle_time_s = config.obstacle_time_s;
    position_dragging = false;
    move_sonar_mode = false;
    route_playing = true;
}

bool Model::route_scan_pending() const {
    return route_future.valid() || pending_route.has_value();
}

void Model::advance_route(double seconds) {
    if (route_calibrating) {
        calibration_remaining_s = std::max(0.0, calibration_remaining_s - seconds);
        if (calibration_remaining_s > 0) {
            return;
        }
        route_calibrating = false;
        try {
            auto calibration = build_scan_snapshot(config, calibration_start_heading, filter_strength,
                                                   {}, 0, object_evidence, short_rescan, 0, true,
                                                   active_calibration_step);
            const auto center = pool_coordinates(calibration.estimate).center_xy_m;
            const auto prior = predicted_pool_center(config, route_control == RouteControl::Estimated
                ? std::optional{route_command_position} : std::nullopt);
            if (active_calibration_step > 1 && (!center || (prior &&
                point_distance(*center, *prior) > position_tolerance(calibration.estimate)))) {
                start_calibration(1);
                status = "Coarse calibration was uncertain. Retrying with 400 pings.";
                return;
            }
            position_anchor.reset();
            route_command_position = {};
            install_snapshot(std::move(calibration), true);
            if (center || route_control == RouteControl::Scripted) {
                begin_route();
            } else {
                status = "Calibration finished without a two-axis fix. Route remains paused.";
            }
        } catch (const std::exception &failure) {
            error = true;
            status = std::string("Calibration failed: ") + failure.what();
        }
        return;
    }
    if (route_playing) {
        const bool orbit = route_pattern == RoutePattern::ObjectOrbit;
        const bool estimated = !orbit && route_control == RouteControl::Estimated;
        const bool every_waypoint = estimated || orbit;
        const double elapsed =
            route_elapsed_s + std::min(seconds, route_steps * route_step_seconds);
        const auto steps = every_waypoint
            ? static_cast<unsigned>(elapsed >= route_step_seconds && !route_scan_pending())
            : static_cast<unsigned>(elapsed / route_step_seconds);
        route_elapsed_s = every_waypoint ? std::clamp(elapsed - steps * route_step_seconds, 0.0,
                                                 route_step_seconds)
                                     : std::fmod(elapsed, route_step_seconds);
        if (steps > 0) {
            auto next = config;
            if (!orbit && next.moving_obstacle_count > 0) {
                route_obstacle_time_s = std::min(86400.0, route_obstacle_time_s + steps * route_step_seconds);
                next.obstacle_time_s = route_obstacle_time_s;
            }
            const auto target = route_waypoint(route_index + steps - 1);
            next.pose.position_m = target;
            std::optional<NavigationStep> navigation;
            if (estimated) {
                const auto position = estimated_route_position();
                if (!position) {
                    set_route_playing(false);
                    status = "Estimated route paused: no fix available for steering.";
                    return;
                }
                auto command = target - *position;
                const double max_step = std::max(0.20, 1.5 * std::max(
                    sonar::length(route_waypoint(route_index + 1) - target),
                    sonar::length(target - route_waypoint(route_index + route_steps - 1))));
                const double distance = sonar::length(command);
                if (distance > max_step) {
                    command = command * (max_step / distance);
                }
                const auto issued = try_route_motion(next, command);
                if (!issued) {
                    set_route_playing(false);
                    status = "Estimated route paused: no clear local move.";
                    return;
                }
                if (route_entering && sonar::length(*issued - command) > 1e-9) {
                    // The first waypoint can lie behind or inside a box. Keep
                    // moving along the plan once a local avoidance move is needed.
                    route_entering = false;
                }
                navigation = NavigationStep{route_command_position + *issued, target, route_motion_bias,
                                            route_entering};
            }
            if (!navigation || !navigation->approach) {
                route_index = (route_index + steps) % route_steps;
            }
            // Skip blocked waypoints and replace queued work with the latest valid pose.
            try {
                if (!navigation) {
                    sonar::validate(next);
                }
                pending_route = RouteRequest{next, ping.angle_grad, filter_strength, object_evidence,
                                             route_generation, navigation, short_rescan,
                                             orbit ? 0U : sweep_coverage};
            } catch (const std::invalid_argument &) {
                pending_route.reset();
            }
        }
    }
    if (route_future.valid() &&
        route_future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        try {
            auto completed = route_future.get();
            if (route_playing && route_job_generation == route_generation) {
                install_snapshot(std::move(completed), true, false, route_job_navigation);
                if (route_pattern == RoutePattern::ObjectOrbit) {
                    score_orbit_sample();
                    if (orbit_stats.scans == route_steps) {
                        set_route_playing(false);
                        status = "Object orbit complete.";
                    }
                }
            }
        } catch (const std::exception &failure) {
            if (route_playing && route_job_generation == route_generation) {
                set_route_playing(false);
                error = true;
                status = std::string("Route scan failed: ") + failure.what();
            }
        }
    }
    if (route_playing && !route_future.valid() && pending_route) {
        const auto request = std::move(*pending_route);
        pending_route.reset();
        route_job_generation = request.generation;
        route_job_navigation = request.navigation;
        try {
            // Copied inputs only: no Model pointer, references or graphics in the worker.
            auto prior = wall_prior(request.config, request.navigation
                ? std::optional{request.navigation->command_position} : std::nullopt);
            route_future = std::async(std::launch::async, [request, prior = std::move(prior)] {
                return build_scan_snapshot(request.config, request.angle_grad, request.strength, prior,
                                           0, request.evidence, request.short_rescan, request.sweep_coverage);
            });
        } catch (const std::exception &failure) {
            set_route_playing(false);
            error = true;
            status = std::string("Could not start route scan: ") + failure.what();
        }
    }
}

double Model::image_energy(unsigned heading, std::size_t bin) const {
    if (bin >= scan[heading].size()) {
        return 0;
    }
    const auto &sample = scan[heading][bin];
    if (!estimated_pool || estimate.status == PoolInferenceStatus::Insufficient) {
        return channel_energy(sample);
    }
    return estimate.retains(heading, bin)
               ? sample.combined_intensity()
               : 0;
}

void Model::select(std::size_t index) {
    if (index < ping.echoes.size()) {
        selected = index;
        if (!all_returns && !wavefront_mode) {
            progress = 0.0;
            playing = true;
        }
    }
}

void Model::cycle_echo(int delta) {
    if (!ping.echoes.empty()) {
        const auto count = static_cast<int>(ping.echoes.size());
        int index = selected < ping.echoes.size() ? static_cast<int>(selected) : 0;
        for (int step = 0; step < count; ++step) {
            index = (index + delta + count) % count;
            if (accepts(ping.echoes[static_cast<std::size_t>(index)])) {
                select(static_cast<std::size_t>(index));
                return;
            }
        }
    }
}

void Model::select_range(double range_m) {
    double nearest = std::numeric_limits<double>::infinity();
    std::size_t index = ping.echoes.size();
    for (std::size_t candidate = 0; candidate < ping.echoes.size(); ++candidate) {
        const auto &arrival = ping.echoes[candidate];
        if (!arrival.in_receive_window || arrival.relative_intensity <= 0.0 || !accepts(arrival)) {
            continue;
        }
        const double distance = std::abs(arrival.apparent_range_m - range_m);
        if (distance < nearest) {
            nearest = distance;
            index = candidate;
        }
    }
    if (index < ping.echoes.size()) {
        select(index);
    } else {
        selected = ping.echoes.size();
        status = "No nonzero arrival in this channel at the selected angle.";
    }
}

bool Model::accepts(const sonar::Echo &arrival) const {
    return channel == Channel::Combined ||
           (channel == Channel::Volume && arrival.kind == sonar::EchoKind::Volume) ||
           (channel == Channel::Multipath && arrival.is_multipath()) ||
           (channel == Channel::Direct && arrival.kind == sonar::EchoKind::Surface &&
            !arrival.is_multipath());
}

bool Model::received_route(const sonar::Echo &arrival) const {
    return accepts(arrival) && arrival.in_receive_window && arrival.relative_intensity > 0 &&
           arrival.path.size() >= 2;
}

double Model::display_horizon_s() const {
    if (simulation_window_ms > 0) {
        return simulation_window_ms / 1000;
    }
    if (wavefront_mode) {
        return wavefront.duration_s();
    }
    if (all_returns) {
        return 2 * config.settings.max_range_m / config.settings.sound_speed_m_s;
    }
    const auto *selected_echo = echo();
    return selected_echo ? selected_echo->travel_time_s
                         : 2 * config.settings.max_range_m / config.settings.sound_speed_m_s;
}

double Model::playback_time_s() const {
    return progress * display_horizon_s();
}

double Model::emission_rate_hz() const {
    return std::min(4.0, 31.0 / playback_seconds);
}

void Model::restart_playback() {
    progress = 0;
    playing = true;
    emitted_fronts.clear();
    emission_phase_s = 0;
    emission_started = false;
}

double Model::route_fraction(const sonar::Echo &arrival) const {
    return arrival.travel_time_s > 0
               ? std::clamp(playback_time_s() / arrival.travel_time_s, 0.0, 1.0)
               : 1;
}

std::size_t Model::arrived_count() const {
    return static_cast<std::size_t>(
        std::count_if(ping.echoes.begin(), ping.echoes.end(), [&](const sonar::Echo &arrival) {
            return received_route(arrival) && playback_time_s() >= arrival.travel_time_s;
        }));
}

std::size_t Model::received_count() const {
    return static_cast<std::size_t>(
        std::count_if(ping.echoes.begin(), ping.echoes.end(),
                      [&](const sonar::Echo &arrival) { return received_route(arrival); }));
}

double route_transport_energy(const sonar::Config &config, const sonar::Echo &echo,
                              double fraction) {
    const double distance = echo.total_path_m * std::clamp(fraction, 0.0, 1.0);
    double energy = std::exp(-config.settings.absorption_per_m * distance) /
                    std::pow(std::max(1.0, distance), 2);
    double traveled = 0;
    for (std::size_t index = 1; index + 1 < echo.path.size(); ++index) {
        traveled += sonar::length(echo.path[index].position_m - echo.path[index - 1].position_m);
        if (traveled > distance) {
            break;
        }
        const auto &contact = echo.path[index];
        if (contact.volume_scatter) {
            energy *= config.settings.volume_strength;
            continue;
        }
        const auto mask = contact.surface_mask;
        if (contact.obstacle_id) {
            energy *= contact.obstacle_reflection >= 0 ? contact.obstacle_reflection
                : contact.obstacle_id > config.obstacle_count ? config.fixture_reflection
                                                              : sonar::obstacle_reflection;
            continue;
        }
        for (unsigned face = 0; face < 6; ++face) {
            if (!(mask & (1U << face))) {
                continue;
            }
            energy *= face == 4         ? config.pool.floor_reflection
                      : face == 5         ? config.pool.surface_reflection
                                          : config.pool.wall_reflection;
        }
    }
    return energy; // R-only contact proxy; does not replace calibrated scattering or receiver
                   // energy.
}

double return_fraction(const sonar::Echo &echo) {
    return echo.total_path_m > 0 ? std::clamp(echo.outbound_path_m / echo.total_path_m, 0.0, 1.0)
                                 : 0.5;
}

double Model::channel_energy(const sonar::RangeBin &bin) const {
    switch (channel) {
    case Channel::Direct:
        return bin.direct_intensity;
    case Channel::Multipath:
        return bin.multipath_intensity;
    case Channel::Volume:
        return bin.volume_intensity;
    case Channel::Combined:
        return bin.combined_intensity();
    }
    return 0;
}

double display_noise_cutoff(const std::vector<sonar::RangeBin> &profile, NoiseFilter filter) {
    if (filter == NoiseFilter::Off) return 0;
    // Clipped samples are zero. Estimate background from the lower quartile of
    // surviving measurements, skipping pings too sparse to resolve a floor.
    std::vector<double> values;
    values.reserve(profile.size());
    for (const auto &bin : profile) {
        const double energy = bin.combined_intensity();
        if (bin.center_range_m >= sonar::minimum_range_m && energy > 0) values.push_back(energy);
    }
    if (values.size() < 16 || values.size() * 20 < profile.size()) return 0;
    auto quartile = values.begin() + values.size() / 4;
    std::nth_element(values.begin(), quartile, values.end());
    return *quartile * (filter == NoiseFilter::Light ? 1.5 : 3.0);
}

std::vector<double> near_background(const ScanProfiles &profiles, bool mute_hull) {
    // Work in linear intensity at the original range, before motion compensation.
    // Missing headings are not zero measurements. Keep actual zero measurements.
    std::vector<const std::vector<sonar::RangeBin> *> active;
    for (const auto &row : profiles) {
        if (!row.empty()) active.push_back(&row);
    }
    if (active.size() < 16) return {};
    std::vector<double> result;
    std::vector<double> values(active.size());
    for (std::size_t i = 0; i < active.front()->size(); ++i) {
        const double range = (*active.front())[i].center_range_m;
        if (range >= 6) break;
        for (std::size_t j = 0; j < active.size(); ++j) {
            if (i >= active[j]->size()) return result;
            const auto &bin = (*active[j])[i];
            values[j] = bin.combined_intensity() - (mute_hull ? bin.hull_intensity : 0);
        }
        auto median = values.begin() + (values.size() - 1) / 2;
        std::nth_element(values.begin(), median, values.end());
        // Fade subtraction from 5 to 6 m to avoid a hard ring at the cutoff.
        result.push_back(std::max(0.0, *median) * std::min(1.0, 6.0 - range));
    }
    return result;
}

double Model::display_level(double energy) const {
    if (energy <= 0 || scan_reference <= 0) {
        return 0;
    }
    return std::clamp((10 * std::log10(energy / scan_reference) + gain_db + dynamic_range_db) /
                          dynamic_range_db,
                      0.0, 1.0);
}

bool Model::select_image(double local_x, double local_y) {
    const double radius = std::hypot(local_x, local_y);
    if (!std::isfinite(radius) || radius > 1) {
        return false;
    }
    if (sweep && estimated_pool && estimate.status != PoolInferenceStatus::Insufficient) {
        const double range_max = config.settings.max_range_m;
        const double x = local_x * range_max, y = local_y * range_max;
        std::optional<unsigned> selected_heading;
        double best_deviation = 0.9;
        for (unsigned heading = 0; heading < scan.size(); ++heading) {
            const auto &pose = sweep->poses[heading];
            const double dx = x - pose.origin[0], dy = y - pose.origin[1];
            const double r = std::hypot(dx, dy);
            const double bearing = std::atan2(dy, dx) * (180 / 3.14159265358979323846);
            const double deviation = std::abs(std::remainder(bearing - heading * 0.9 - pose.yaw_deg, 360.0));
            const auto bin = static_cast<std::size_t>(r / range_max * config.settings.range_samples);
            if (deviation < best_deviation && estimate.retains(heading, bin)) {
                best_deviation = deviation;
                selected_heading = heading;
            }
        }
        if (!selected_heading) {
            status = "No retained return at this point in the corrected sweep.";
            return false;
        }
        set_angle(*selected_heading);
        return true;
    }
    const double degrees = std::atan2(local_y, local_x) * 180 / 3.14159265358979323846;
    const auto angle =
        static_cast<unsigned>(std::lround((degrees < 0 ? degrees + 360 : degrees) / 0.9)) % 400;
    if (scan[angle].empty()) {
        status = "This heading is outside the captured scan window.";
        return false;
    }
    if (estimated_pool) {
        const auto bin =
            std::min(scan[angle].size() - 1,
                     static_cast<std::size_t>(radius * static_cast<double>(scan[angle].size())));
        if (estimate.status != PoolInferenceStatus::Insufficient && !estimate.retains(angle, bin)) {
            status = "No retained observed return here; the estimate assumes stationary "
                     "rectangular walls.";
            return false;
        }
        set_angle(angle);
        return true;
    }
    set_angle(angle);
    select_range(radius * config.settings.max_range_m);
    return true;
}

sonar::Vec3 Model::sonar_to_pool_direction(sonar::Vec3 value) const {
    return pose_direction(config.pose, value);
}

sonar::Vec3 pose_direction(const sonar::Pose &pose, sonar::Vec3 value) {
    constexpr double radians = 3.14159265358979323846 / 180.0;
    const double roll = pose.roll_deg * radians;
    const double pitch = pose.pitch_deg * radians;
    const double yaw = pose.yaw_deg * radians;
    const sonar::Vec3 rolled{value.x, std::cos(roll) * value.y - std::sin(roll) * value.z,
                             std::sin(roll) * value.y + std::cos(roll) * value.z};
    const sonar::Vec3 pitched{std::cos(pitch) * rolled.x + std::sin(pitch) * rolled.z, rolled.y,
                              -std::sin(pitch) * rolled.x + std::cos(pitch) * rolled.z};
    return {std::cos(yaw) * pitched.x - std::sin(yaw) * pitched.y,
            std::sin(yaw) * pitched.x + std::cos(yaw) * pitched.y, pitched.z};
}

sonar::Vec3 Model::pool_to_sonar(sonar::Vec3 position) const {
    const auto delta = position - config.pose.position_m;
    return {sonar::dot(delta, sonar_to_pool_direction({1, 0, 0})),
            sonar::dot(delta, sonar_to_pool_direction({0, 1, 0})),
            sonar::dot(delta, sonar_to_pool_direction({0, 0, 1}))};
}

void Model::align_with_sonar() {
    sonar_aligned = true;
    reset_camera();
    camera_dragging = false;
}

void Model::map_mission_edges() {
    // Freeze a complete sweep at the accepted fix. Live transit samples
    // belong to different poses and cannot be pasted into this map.
    const auto revision = mapped_scan.revision;
    mapped_scan = raw;
    mapped_scan.revision = revision+1;
    mapped_origin = mission.position;
    mapped_yaw = config.pose.yaw_deg;
    // A display-only pass supplies both cues even when the operator chose
    // echo-only navigation. Never feed these extra detections into planning.
    std::vector<EstimatedObject> overlay;
    const auto *objects = &estimate.objects;
    if (!uses_contours(object_evidence) ||
        !has_object_evidence(object_evidence, ObjectEvidence::Shadow)) {
        overlay = infer_sector_objects(scan, estimate,
            inference_options(config, filter_strength, ObjectEvidence::ShadowContour));
        objects = &overlay;
    }
    auto &layers = mission.outlines;
    if (layers.size() == 3) layers.erase(layers.begin());
    auto &current = layers.emplace_back();
    const auto world = [&](PointXY xy) {
        const auto offset = rotate_xy(xy,config.pose.yaw_deg);
        return PointXY{mission.position[0]+offset[0],mission.position[1]+offset[1]};
    };
    for (const auto &object : *objects) {
        if (!object.contour || object.contour->edge.size() < 2) continue;
        auto &outline = current.emplace_back();
        PointXY sum{};
        for (auto point : object.contour->edge) {
            const auto p = world(point);
            outline.edge.push_back(p);
            sum[0] += p[0];
            sum[1] += p[1];
        }
        const double n = static_cast<double>(outline.edge.size());
        outline.centre = {sum[0]/n, sum[1]/n};
        for (const auto &span : object.contour->shadow_spans)
            outline.shadows.push_back({world(span[0]), world(span[1])});
    }
}

void Model::sample_mission_pings(unsigned count) {
    // All headings in this batch share a stationary pose. Never infer from
    // the partial sweep or from the preview ping during transit.
    const unsigned start = ping.angle_grad;
    sonar::Ping last;
    const auto first_acquisition = acquisition + 1;
    acquisition += count;
    trace_headings(count, scan_worker_count(), [&](std::size_t i) {
        const auto h = static_cast<unsigned>((start + i + 1) % scan.size());
        auto measured = sonar::simulate_ping(config, h, 1, first_acquisition+i);
        scan[h] = measured.profile;
        if (i + 1 == count) last = std::move(measured);
    });
    for (unsigned i = 1; i <= count; ++i) {
        const auto h = (start+i)%400;
        raw.receive(h,scan[h],config.settings);
        for (const auto &bin : scan[h])
            scan_reference = std::max(scan_reference, bin.combined_intensity());
    }
    ping = std::move(last);
    selected = ping.echoes.size();
    select_range(0);
    replace_front(make_wavefront(config, ping.angle_grad, 8, 64));
    mission.headings += count;
    ++scan_revision;
    if (mission.headings == scan.size()) {
        estimate = fit_pool(scan, config, filter_strength, object_evidence);
        ++estimate_revision;
        finish_mission_sweep();
    }
}

void Model::replace_front(GeometricWavefront next) {
    wavefront = std::move(next);
    front_cache = {};
}

void Model::age_fronts(double seconds) {
    const double horizon = display_horizon_s();
    for (auto &front : emitted_fronts) front.age_s += seconds * horizon / playback_seconds;
    emitted_fronts.erase(std::remove_if(emitted_fronts.begin(), emitted_fronts.end(),
                                       [&](const EmittedFront &front) {
                                           return front.age_s > horizon + 1e-12;
                                       }),
                         emitted_fronts.end());
}

void Model::tick(double seconds) {
    if (!std::isfinite(seconds) || seconds < 0) {
        throw std::invalid_argument("playback step must be finite and nonnegative");
    }
    if (recording_visible()) {
        recording.advance(seconds);
        if (!recording.playing && analyzed_revision != recording.frame.revision)
            analyze_file(recording_fit);
    }
    if (mission.active()) {
        if (!mission.paused) advance_mission(seconds);
        return;
    }
    const double starting_angle = scan_playing ? scan_phase_grad : ping.angle_grad;
    const double horizon = display_horizon_s();
    if (playing && wavefront_mode && (scan_playing || emission_started)) {
        // Immutable emission snapshots retain their launch pose and angle as the head moves.
        age_fronts(seconds);
        const auto emit = [&](double at) {
            const double age = (seconds - at) * horizon / playback_seconds;
            if (age > horizon + 1e-12 || emitted_fronts.size() >= 32) {
                return;
            }
            const double angle =
                std::fmod(starting_angle + (scan_playing ? head_rate_grad_s() * at : 0), 400.0);
            const auto heading = static_cast<unsigned>(std::floor(angle + 1e-9)) % 400;
            emitted_fronts.push_back(
                {make_wavefront(config, heading, 8, 64), heading, scan_revision, age});
        };
        if (!emission_started) {
            emit(0);
            emission_started = true;
        }
        const double interval = 1.0 / emission_rate_hz();
        const double first = interval - emission_phase_s;
        if (seconds + 1e-12 >= first) {
            const double count = std::floor((seconds - first + 1e-12) / interval) + 1;
            const unsigned retained = static_cast<unsigned>(std::min(32.0, count));
            for (unsigned sample = 0; sample < retained; ++sample) {
                emit(first + (count - retained + sample) * interval);
            }
        }
        emission_phase_s = std::fmod(emission_phase_s + seconds, interval);
        if (interval - emission_phase_s < 1e-10) {
            emission_phase_s = 0;
        }
    }
    advance_scan(seconds);
    if (playing) {
        const double advanced = progress + seconds / playback_seconds;
        if (loop_playback) {
            progress = std::fmod(advanced, 1.0);
        } else {
            progress = std::min(1.0, advanced);
            if (progress == 1.0) {
                playing = false;
            }
        }
    }
    advance_route(seconds);
}

const sonar::Echo *Model::echo() const {
    return selected < ping.echoes.size() ? &ping.echoes[selected] : nullptr;
}

sonar::Vec3 path_position(const sonar::Echo &echo, double fraction) {
    const bool bent = echo.return_kind == sonar::ReturnKind::Refracted;
    double remaining = (bent ? 2 * echo.apparent_range_m : echo.total_path_m) *
                       std::clamp(fraction, 0.0, 1.0);
    for (std::size_t index = 1; index < echo.path.size(); ++index) {
        const auto start = echo.path[index - 1].position_m;
        const auto delta = echo.path[index].position_m - start;
        const double segment = sonar::length(delta) /
            (bent && (index == 2 || index == 3) ? echo.layer_speed_ratio : 1.0);
        if (remaining <= segment && segment > 0.0) {
            return start + delta * (remaining / segment);
        }
        remaining -= segment;
    }
    return echo.path.back().position_m;
}

sonar::Vec3 apparent_position(const sonar::Echo &echo) {
    const auto start = echo.path.front().position_m;
    const auto delta = echo.path[1].position_m - start;
    return start + delta * (echo.apparent_range_m / sonar::length(delta));
}

std::string contacts(const sonar::Echo &echo, const sonar::Config &config) {
    if (echo.kind == sonar::EchoKind::Volume) {
        return "particle " + std::to_string(echo.scatterer_id) + " (single scattering)";
    }
    std::string result;
    for (std::size_t vertex = 1; vertex + 1 < echo.path.size(); ++vertex) {
        if (!result.empty()) {
            result += " > ";
        }
        bool first = true;
        if (echo.path[vertex].layer_boundary) {
            result += "water layer";
            continue;
        }
        if (echo.path[vertex].obstacle_id) {
            const auto id = echo.path[vertex].obstacle_id;
            result += sonar::is_hull(config, id) ? "AUV: " : id > config.obstacle_count ? "Fixture: "
                                                 : "Object " + std::to_string(id) + ": ";
            if (echo.path[vertex].surface_mask == 0) {
                result += "reflector";
            }
        }
        for (unsigned face = 0; face < 6; ++face) {
            if ((echo.path[vertex].surface_mask & (1U << face)) != 0) {
                if (!first) {
                    result += '+';
                }
                result += sonar::surface_name(static_cast<sonar::Surface>(face));
                first = false;
            }
        }
    }
    return result;
}

} // namespace viewer
