#include "model.hpp"
#include "pool_coordinates.hpp"

#include "sonar/io.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>

namespace viewer {
namespace {

InferenceOptions inference_options(const sonar::Config &config, FilterStrength strength) {
    const auto &settings = config.settings;
    InferenceOptions options;
    options.pulse_width_m = settings.sound_speed_m_s * settings.transmit_duration_us * 1e-6 / 2;
    options.minimum_range_m = sonar::minimum_range_m;
    options.set_strength(strength);
    options.pool_size_m = {config.pool.length_m, config.pool.width_m};
    return options;
}

PoolEstimate fit_pool(const ScanProfiles &profiles, const sonar::Config &config,
                      FilterStrength strength, const std::vector<PointXY> &tracked = {}) {
    auto options = inference_options(config, strength);
    options.tracked_objects = tracked;
    return infer_pool(profiles, options);
}

bool receiver_changed_at_same_pose(const sonar::Config &old, const sonar::Config &next) {
    const auto &a = old.settings;
    const auto &b = next.settings;
    return (a.receiver_seed != b.receiver_seed || a.receiver_noise_mean != b.receiver_noise_mean ||
            a.speckle_strength != b.speckle_strength) &&
           old.pool.length_m == next.pool.length_m && old.pool.width_m == next.pool.width_m &&
           old.pool.depth_m == next.pool.depth_m &&
           sonar::length(old.pose.position_m - next.pose.position_m) == 0 &&
           old.pose.yaw_deg == next.pose.yaw_deg && old.pose.pitch_deg == next.pose.pitch_deg &&
           old.pose.roll_deg == next.pose.roll_deg && old.obstacle_count == next.obstacle_count &&
           old.moving_obstacle_count == next.moving_obstacle_count &&
           old.obstacle_seed == next.obstacle_seed && old.obstacle_time_s == next.obstacle_time_s &&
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

double position_tolerance(const PoolEstimate &estimate) {
    return std::max(0.35, 6 * estimate.range_uncertainty_m);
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

} // namespace

ScanSnapshot build_scan_snapshot(sonar::Config config, unsigned angle, FilterStrength strength,
                                 const std::optional<WallTrackingPrior> &prior, unsigned scan_workers) {
    ScanSnapshot snapshot;
    snapshot.config = std::move(config);
    snapshot.angle_grad = angle;
    snapshot.strength = strength;
    auto result = sonar::simulate_ping(snapshot.config, angle);
    ScanProfiles profiles;
    profiles[angle] = result.profile;
    // Leave capacity for rendering, inference and other work. Each worker
    // writes distinct headings; the selected heading is already available.
    const unsigned hardware = std::thread::hardware_concurrency();
    const unsigned automatic = std::clamp(hardware > 2 ? hardware - 2 : 1U, 1U, 8U);
    const unsigned workers = scan_workers == 0 ? automatic : std::clamp(scan_workers, 1U, 8U);
    const auto trace_headings = [&](unsigned worker) {
        for (unsigned heading = worker; heading < profiles.size(); heading += workers) {
            if (heading != angle) {
                profiles[heading] = sonar::simulate_ping(snapshot.config, heading).profile;
            }
        }
    };
    std::vector<std::future<void>> jobs;
    jobs.reserve(workers - 1);
    for (unsigned worker = 1; worker < workers; ++worker) {
        jobs.push_back(std::async(std::launch::async, trace_headings, worker));
    }
    trace_headings(0);
    for (auto &job : jobs) {
        job.get();
    }
    double reference = 0;
    for (const auto &profile : profiles) {
        for (const auto &bin : profile) {
            reference = std::max(reference, bin.combined_intensity());
        }
    }
    auto fitted = fit_pool(profiles, snapshot.config, strength);
    if (prior && !prior->objects_local.empty()) {
        const auto baseline = pool_coordinates(fitted).center_xy_m;
        const double tolerance = position_tolerance(fitted);
        // Keep a good unmasked solution. Try excluding confirmed objects only to
        // recover a missing or inconsistent position, and verify the result again.
        if (!baseline || point_distance(*baseline, prior->predicted_center) > tolerance) {
            auto alternative = fit_pool(profiles, snapshot.config, strength, prior->objects_local);
            const auto center = pool_coordinates(alternative).center_xy_m;
            if (center && point_distance(*center, prior->predicted_center) <= tolerance) {
                fitted = std::move(alternative);
                snapshot.used_object_prior = true;
            }
        }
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

std::optional<PointXY> Model::predicted_pool_center(const sonar::Config &next) const {
    if (!position_anchor || std::abs(next.pose.roll_deg) > 1e-6 ||
        std::abs(next.pose.pitch_deg) > 1e-6) {
        return std::nullopt;
    }
    const auto previous_center = rotate_xy(position_anchor->center, position_anchor->yaw_deg);
    const auto delta = next.pose.position_m - position_anchor->pose;
    return rotate_xy({previous_center[0] - delta.x, previous_center[1] - delta.y},
                     -next.pose.yaw_deg);
}

std::optional<WallTrackingPrior> Model::wall_prior(const sonar::Config &next) const {
    const auto center = predicted_pool_center(next);
    if (!center) {
        return std::nullopt;
    }
    WallTrackingPrior prior{*center, {}};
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
    return prior.objects_local.empty() ? std::nullopt : std::optional{std::move(prior)};
}

void Model::set_object_threshold(double threshold) {
    object_threshold = std::clamp(threshold, 0.35, 0.95);
    invalidate_route_work();
    refresh_accuracy(false);
}

std::optional<PointXY> Model::track_on_image(const ObjectTrack &track) const {
    const auto center = predicted_pool_center(config);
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
    object_accuracy = {};
    std::vector<ScoredTrack> tracks;
    for (const auto &track : object_tracks) {
        if (const auto local = track_on_image(track)) {
            tracks.push_back({*local, {track.center_xy_m[0] + pool.length_m / 2,
                                      track.center_xy_m[1] + pool.width_m / 2}});
        }
    }

    // Ground truth is used only here for scoring. Associate a return within 1 m
    // of a box footprint, then report its planar distance to the box centre.
    std::vector<MatchCandidate> possible;
    for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
        const auto &p = tracks[ti].pool_xy;
        for (std::size_t bi = 0; bi < boxes.size(); ++bi) {
            const auto &box = boxes[bi];
            const PointXY nearest{std::clamp(p[0], box.min_m.x, box.max_m.x),
                                  std::clamp(p[1], box.min_m.y, box.max_m.y)};
            const double gap = point_distance(p, nearest);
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
        object_accuracy.matches.push_back({static_cast<unsigned>(match.box + 1),
                                           tracks[match.track].local,
                                           {ground_truth.x, ground_truth.y},
                                           match.center_error_m});
    }
    object_accuracy.unmatched = static_cast<unsigned>(tracks.size() - object_accuracy.matches.size());
    if (count_sample) {
        scene_object_errors.add(object_accuracy);
    }
}

void Model::install_snapshot(ScanSnapshot snapshot, bool preserve_playback, bool keep_tracking) {
    const double saved_progress = progress;
    const bool saved_playing = playing;
    const auto *previous = echo();
    const double previous_range = previous ? previous->apparent_range_m : 0;
    auto next_draft = preserve_playback ? draft : snapshot.config;
    next_draft.pose.position_m = snapshot.config.pose.position_m;
    next_draft.obstacle_time_s = snapshot.config.obstacle_time_s;
    // A rotating head does not invalidate a stationary 400-angle scan. Refresh only
    // this small per-heading result if the head moved while the worker was busy.
    if (preserve_playback && snapshot.angle_grad != ping.angle_grad) {
        snapshot.ping = sonar::simulate_ping(snapshot.config, ping.angle_grad);
        snapshot.wavefront = make_wavefront(snapshot.config, ping.angle_grad);
    }
    const auto displacement = snapshot.config.pose.position_m - config.pose.position_m;
    const bool new_observation = scan_revision == 0 || (!keep_tracking && !preserve_playback) ||
        sonar::length(displacement) >= 0.01 ||
        snapshot.config.obstacle_time_s != config.obstacle_time_s ||
        snapshot.config.settings.water_time_s != config.settings.water_time_s;
    config = snapshot.config;
    draft = next_draft;
    ping = std::move(snapshot.ping);
    scan = std::move(snapshot.profiles);
    scan_reference = snapshot.reference;
    particles = std::move(snapshot.particles);
    wavefront = std::move(snapshot.wavefront);
    estimate = std::move(snapshot.estimate);
    estimate_rejected = false;
    used_object_prior = snapshot.used_object_prior;
    if (!preserve_playback && !keep_tracking) {
        position_anchor.reset();
        object_tracks.clear();
        scene_object_errors = {};
        scene_position_error_sum_m = 0;
        scene_position_worst_m = 0;
        scene_position_count = 0;
    }
    const auto center = pool_coordinates(estimate).center_xy_m;
    if (const auto prediction = predicted_pool_center(config); center && prediction) {
        estimate_rejected = point_distance(*center, *prediction) > position_tolerance(estimate);
    }
    if (estimate_rejected) {
        estimate.walls.clear();
        estimate.objects.clear();
        estimate.status = PoolInferenceStatus::Insufficient;
        estimate.message = "Position jump rejected; waiting for consistent wall evidence.";
    } else if (center) {
        position_anchor = PositionAnchor{*center, config.pose.position_m, config.pose.yaw_deg};
    }
    if (new_observation) {
        std::vector<PointXY> observations;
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
                observations.push_back({local[0] + view[0], local[1] + view[1]});
            }
        }
        update_object_tracks(object_tracks, observations, view, registered, config.settings.max_range_m);
    }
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
            if (accepts(ping.echoes[index])) {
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
    status = preserve_playback ? "Route demo: stationary scans update asynchronously; intermediate "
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
                       "box_id_error_m,held_walls\n";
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
    if (!test_recording() || scan_revision == 0) {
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
    test_output << ',' << estimate.held_walls << '\n';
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
    set_route_playing(false);
    try {
        const bool receiver_changed = scan_revision && receiver_changed_at_same_pose(config, candidate);
        auto snapshot = build_scan_snapshot(candidate, angle, filter_strength);
        if (receiver_changed && !estimate.walls.empty()) {
            const auto center = pool_coordinates(snapshot.estimate).center_xy_m;
            const auto previous = pool_coordinates(estimate).center_xy_m;
            if (snapshot.estimate.walls.size() < estimate.walls.size() ||
                (center && previous && point_distance(*center, *previous) > position_tolerance(estimate))) {
                retain_previous_walls(snapshot.estimate, estimate, snapshot.profiles,
                                      inference_options(candidate, filter_strength));
            }
        }
        install_snapshot(std::move(snapshot), false, receiver_changed);
        return true;
    } catch (const std::exception &failure) {
        error = true;
        status = std::string("Not applied: ") + failure.what();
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
                                            wall_prior(candidate));
        install_snapshot(std::move(snapshot), false, true);
        set_scan_playing(false);
        status =
            estimate_rejected ? estimate.message
                              : "Stationary sonar moved; all 400 angles recalculated.";
        return true;
    } catch (const std::exception &failure) {
        error = true;
        status = std::string("Move not applied: ") + failure.what();
        return false;
    }
}

void Model::reload() {
    try {
        const auto candidate =
            config_path.empty() ? sonar::Config{} : sonar::read_config(config_path);
        apply(candidate, ping.angle_grad);
    } catch (const std::exception &failure) {
        error = true;
        status = std::string("Reload failed: ") + failure.what();
    }
}

void Model::change_angle(int delta) {
    const auto angle =
        static_cast<unsigned>((static_cast<int>(ping.angle_grad) + delta + 400) % 400);
    set_angle(angle);
}

void Model::set_angle(unsigned angle, bool manual) {
    auto result = sonar::simulate_ping(config, angle);
    auto front = make_wavefront(config, angle);
    wavefront = std::move(front);
    progress = 0;
    ping = std::move(result);
    selected = ping.echoes.size();
    for (std::size_t index = 0; index < ping.echoes.size(); ++index) {
        if (accepts(ping.echoes[index])) {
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

void Model::set_scan_playing(bool enabled) {
    if (enabled && !scan_playing) {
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
    scan_phase_grad = std::fmod(
        scan_phase_grad + std::fmod(seconds, 400.0 / scan_speed_grad_s) * scan_speed_grad_s, 400.0);
    const auto angle = static_cast<unsigned>(scan_phase_grad);
    if (angle != ping.angle_grad) {
        const double saved_progress = progress;
        const bool saved_playing = playing;
        set_angle(angle, false);
        progress = saved_progress;
        playing = saved_playing;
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
    if (strength != filter_strength) {
        invalidate_route_work();
        estimate = fit_pool(scan, config, strength);
        estimate_rejected = false;
        used_object_prior = false;
        object_tracks.clear();
        position_anchor.reset();
        if (const auto center = pool_coordinates(estimate).center_xy_m) {
            position_anchor = PositionAnchor{*center, config.pose.position_m, config.pose.yaw_deg};
        }
        filter_strength = strength;
        scene_object_errors = {};
        scene_position_error_sum_m = 0;
        scene_position_worst_m = 0;
        scene_position_count = 0;
        refresh_accuracy(true);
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
    }
    return {half_x + 0.65 * (half_x - margin) * x,
            half_y + 0.65 * (half_y - margin) * y, config.pose.position_m.z};
}

void Model::set_route_pattern(RoutePattern pattern) {
    if (pattern != route_pattern) {
        const bool resume = route_playing;
        set_route_playing(false);
        route_pattern = pattern;
        set_route_playing(resume);
    }
}

void Model::set_route_playing(bool enabled) {
    if (!enabled || !route_playing) {
        invalidate_route_work();
    }
    if (enabled && !route_playing) {
        if (estimate_rejected) {
            position_anchor.reset(); // Restart intentionally allows reacquisition.
        }
        double nearest = std::numeric_limits<double>::infinity();
        for (unsigned index = 0; index < route_steps; ++index) {
            const auto delta = route_waypoint(index) - config.pose.position_m;
            const double distance = sonar::dot(delta, delta);
            if (distance < nearest) {
                route_index = index;
                nearest = distance;
            }
        }
        route_elapsed_s = 0;
        route_obstacle_time_s = config.obstacle_time_s;
        position_dragging = false;
        move_sonar_mode = false;
    }
    route_playing = enabled;
}

bool Model::route_scan_pending() const {
    return route_future.valid() || pending_route.has_value();
}

void Model::advance_route(double seconds) {
    if (route_playing) {
        const double elapsed =
            route_elapsed_s + std::min(seconds, route_steps * route_step_seconds);
        const auto steps = static_cast<unsigned>(elapsed / route_step_seconds);
        route_elapsed_s = std::fmod(elapsed, route_step_seconds);
        if (steps > 0) {
            auto next = config;
            if (next.moving_obstacle_count > 0) {
                route_obstacle_time_s = std::min(86400.0, route_obstacle_time_s + steps * route_step_seconds);
                next.obstacle_time_s = route_obstacle_time_s;
            }
            next.pose.position_m = route_waypoint(route_index + steps - 1);
            route_index = (route_index + steps) % route_steps;
            // Skip blocked waypoints and replace queued work with the latest valid pose.
            try {
                sonar::validate(next);
                pending_route = RouteRequest{next, ping.angle_grad, filter_strength, route_generation};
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
                install_snapshot(std::move(completed), true);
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
        try {
            // Copied inputs only: no Model pointer, references or graphics in the worker.
            auto prior = wall_prior(request.config);
            route_future = std::async(std::launch::async, [request, prior = std::move(prior)] {
                return build_scan_snapshot(request.config, request.angle_grad, request.strength, prior);
            });
        } catch (const std::exception &failure) {
            set_route_playing(false);
            error = true;
            status = std::string("Could not start route scan: ") + failure.what();
        }
    }
}

double Model::image_energy(unsigned heading, std::size_t bin) const {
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
        for (unsigned face = 0; face < 6; ++face) {
            if (!(mask & (1U << face))) {
                continue;
            }
            energy *= contact.obstacle_id ? sonar::obstacle_reflection
                      : face == 4         ? config.pool.floor_reflection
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
    const double degrees = std::atan2(local_y, local_x) * 180 / 3.14159265358979323846;
    const auto angle =
        static_cast<unsigned>(std::lround((degrees < 0 ? degrees + 360 : degrees) / 0.9)) % 400;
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
    constexpr double radians = 3.14159265358979323846 / 180.0;
    const double roll = config.pose.roll_deg * radians;
    const double pitch = config.pose.pitch_deg * radians;
    const double yaw = config.pose.yaw_deg * radians;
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
    projection = Projection::Top;
    camera_dragging = false;
}

void Model::tick(double seconds) {
    if (!std::isfinite(seconds) || seconds < 0) {
        throw std::invalid_argument("playback step must be finite and nonnegative");
    }
    const double starting_angle = scan_playing ? scan_phase_grad : ping.angle_grad;
    const double horizon = display_horizon_s();
    if (playing && wavefront_mode && (scan_playing || emission_started)) {
        // Immutable emission snapshots retain their launch pose and angle as the head moves.
        for (auto &front : emitted_fronts) {
            front.age_s += seconds * horizon / playback_seconds;
        }
        emitted_fronts.erase(std::remove_if(emitted_fronts.begin(), emitted_fronts.end(),
                                            [&](const EmittedFront &front) {
                                                return front.age_s > horizon + 1e-12;
                                            }),
                             emitted_fronts.end());
        const auto emit = [&](double at) {
            const double age = (seconds - at) * horizon / playback_seconds;
            if (age > horizon + 1e-12 || emitted_fronts.size() >= 32) {
                return;
            }
            const double angle =
                std::fmod(starting_angle + (scan_playing ? scan_speed_grad_s * at : 0), 400.0);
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
    double remaining = echo.total_path_m * std::clamp(fraction, 0.0, 1.0);
    for (std::size_t index = 1; index < echo.path.size(); ++index) {
        const auto start = echo.path[index - 1].position_m;
        const auto delta = echo.path[index].position_m - start;
        const double segment = sonar::length(delta);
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

std::string contacts(const sonar::Echo &echo) {
    if (echo.kind == sonar::EchoKind::Volume) {
        return "particle " + std::to_string(echo.scatterer_id) + " (single scattering)";
    }
    std::string result;
    for (std::size_t vertex = 1; vertex + 1 < echo.path.size(); ++vertex) {
        if (!result.empty()) {
            result += " > ";
        }
        bool first = true;
        if (echo.path[vertex].obstacle_id) {
            result += "Box " + std::to_string(echo.path[vertex].obstacle_id) + ": ";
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
