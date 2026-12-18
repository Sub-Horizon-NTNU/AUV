#include "inference.hpp"
#include "pool_coordinates.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>

namespace {

constexpr double pi = 3.14159265358979323846;
constexpr double bin_width = 0.025;
constexpr unsigned bins = 1200;

void check(bool condition, const char *message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

viewer::ScanProfiles empty_scan() {
    viewer::ScanProfiles result;
    for (auto &profile : result) {
        profile.resize(bins);
        for (unsigned bin = 0; bin < bins; ++bin) {
            profile[bin].center_range_m = (bin + 0.5) * bin_width;
        }
    }
    return result;
}

void pulse(std::vector<sonar::RangeBin> &profile, double arrival, double width, double energy,
           unsigned channel) {
    for (unsigned index = 0; index < profile.size(); ++index) {
        const double begin = index * bin_width, end = begin + bin_width;
        const double overlap =
            std::max(0.0, std::min(end, arrival + width) - std::max(begin, arrival));
        const double value = overlap * energy / width;
        if (channel == 0) {
            profile[index].direct_intensity += value;
        } else if (channel == 1) {
            profile[index].multipath_intensity += value;
        } else {
            profile[index].volume_intensity += value;
        }
    }
}

struct RectangleFixture {
    double rotation_deg{17};
    std::array<double, 4> distances{5, 3, 4, 2};
    std::array<double, 2> normal(unsigned side) const {
        const double angle = rotation_deg * pi / 180 + (side / 2) * pi / 2 + (side % 2) * pi;
        return {std::cos(angle), std::sin(angle)};
    }
    std::pair<double, unsigned> arrival(unsigned angle) const {
        const double bearing = angle * 0.9 * pi / 180;
        double nearest = 1000;
        unsigned wall = 0;
        for (unsigned side = 0; side < 4; ++side) {
            const auto n = normal(side);
            const double cosine = n[0] * std::cos(bearing) + n[1] * std::sin(bearing);
            if (cosine > 0 && distances[side] / cosine < nearest) {
                nearest = distances[side] / cosine;
                wall = side;
            }
        }
        return {nearest, wall};
    }
};

viewer::ScanProfiles synthetic(const RectangleFixture &fixture, double width = 0.03,
                               bool ghosts = true, bool particles = true, int missing_wall = -1) {
    auto result = empty_scan();
    std::mt19937 random(123);
    for (unsigned angle = 0; angle < 400; ++angle) {
        const auto arrival = fixture.arrival(angle);
        if (static_cast<int>(arrival.second) != missing_wall) {
            pulse(result[angle], arrival.first, width, 1, 0);
            if (ghosts) {
                pulse(result[angle], 2 * arrival.first, width, 1000, 1);
                pulse(result[angle], 3 * arrival.first, width, 100, 1);
            }
        }
        if (particles) {
            for (unsigned point = 0; point < 2; ++point) {
                const double range = 0.9 + (random() % 20000) * 0.001;
                pulse(result[angle], range, 0.03, 10, 2);
            }
        }
    }
    return result;
}

void check_fixture(const viewer::PoolEstimate &estimate, const RectangleFixture &fixture,
                   double tolerance) {
    check(estimate.status == viewer::PoolInferenceStatus::SupportedRectangle &&
              estimate.walls.size() == 4,
          "four cross-angle supported walls should be inferred from the rectangular fixture");
    for (unsigned side = 0; side < 4; ++side) {
        const auto truth = fixture.normal(side);
        const auto wall = std::max_element(
            estimate.walls.begin(), estimate.walls.end(), [&](const auto &a, const auto &b) {
                return a.normal_x * truth[0] + a.normal_y * truth[1] <
                       b.normal_x * truth[0] + b.normal_y * truth[1];
            });
        check(wall != estimate.walls.end() &&
                  wall->normal_x * truth[0] + wall->normal_y * truth[1] > std::cos(2 * pi / 180),
              "inferred normals should agree with the synthetic in-plane rotation");
        check(std::abs(wall->offset_m - fixture.distances[side]) < tolerance,
              "near supported walls should survive stronger later rectangular ghosts");
        check(wall->support_angles >= 18 && wall->longest_run_angles >= 8 &&
                  std::isfinite(wall->rms_residual_m),
              "wall evidence must expose support and residual instead of a fabricated probability");
    }
}

void rectangle_and_opaque_channels() {
    RectangleFixture fixture;
    const auto scan = synthetic(fixture);
    const auto estimate = viewer::infer_pool(scan);
    check_fixture(estimate, fixture, 0.15);
    unsigned retained_direct = 0, retained_ghost = 0;
    for (unsigned angle = 0; angle < 400; ++angle) {
        const auto arrival = fixture.arrival(angle);
        for (unsigned bin = 0; bin < bins; ++bin) {
            if (!estimate.retains(angle, bin)) {
                continue;
            }
            const double range = scan[angle][bin].center_range_m;
            if (std::abs(range - arrival.first) < 0.15) {
                ++retained_direct;
            }
            if (std::abs(range - 2 * arrival.first) < 0.15) {
                ++retained_ghost;
            }
        }
    }
    check(retained_direct > 300 && retained_ghost == 0,
          "the retained measured-bin mask should preserve wall evidence and reject the outer ghost "
          "band");
    auto short_inner_line = synthetic(fixture, 0.03, true, false);
    const auto inner_normal = fixture.normal(0);
    for (unsigned angle = 7; angle < 31; ++angle) {
        const double bearing = angle * 0.9 * pi / 180;
        const double cosine =
            inner_normal[0] * std::cos(bearing) + inner_normal[1] * std::sin(bearing);
        pulse(short_inner_line[angle], 2 / cosine, 0.03, 100, 2);
    }
    check_fixture(viewer::infer_pool(short_inner_line), fixture, 0.15);
    auto relabeled = scan;
    for (auto &profile : relabeled) {
        for (auto &bin : profile) {
            std::swap(bin.direct_intensity, bin.multipath_intensity);
        }
    }
    const auto same_signal = viewer::infer_pool(relabeled);
    check(same_signal.retained_bins == estimate.retained_bins &&
              same_signal.walls.size() == estimate.walls.size(),
          "relabeling channels without changing sums must not change inference");
    for (std::size_t wall = 0; wall < estimate.walls.size(); ++wall) {
        check(same_signal.walls[wall].offset_m == estimate.walls[wall].offset_m,
              "channel labels cannot act as simulator ground truth");
    }
    fixture.rotation_deg = 63.5;
    fixture.distances = {2.5, 6, 3.5, 4.5};
    check_fixture(viewer::infer_pool(synthetic(fixture)), fixture, 0.15);
}

void abstention_and_long_pulse() {
    const RectangleFixture fixture;
    const auto partial = viewer::infer_pool(synthetic(fixture, 0.03, false, false, 0));
    check(partial.status == viewer::PoolInferenceStatus::Partial && partial.walls.size() < 4,
          "a missing wall must not be filled in as a perfect rectangle");
    check(viewer::infer_pool(empty_scan()).status == viewer::PoolInferenceStatus::Insufficient,
          "empty signal must abstain");
    viewer::ScanProfiles no_metadata;
    check(viewer::infer_pool(no_metadata).walls.empty(),
          "fully empty profiles must abstain safely");
    auto noise = empty_scan();
    std::mt19937 random(99);
    for (auto &profile : noise) {
        for (unsigned point = 0; point < 4; ++point) {
            pulse(profile, 0.9 + (random() % 20000) * 0.001, 0.03, 1, 2);
        }
    }
    check(viewer::infer_pool(noise).status == viewer::PoolInferenceStatus::Insufficient,
          "isolated random returns without consecutive line support must abstain");
    auto sparse = synthetic(fixture, 0.03, false, false);
    for (unsigned angle = 10; angle < 400; ++angle) {
        sparse[angle].clear();
    }
    check(viewer::infer_pool(sparse).status == viewer::PoolInferenceStatus::Insufficient,
          "a sparse scan cannot establish supported walls");
    viewer::InferenceOptions long_pulse;
    long_pulse.pulse_width_m = 0.74;
    const auto broad = viewer::infer_pool(synthetic(fixture, 0.74, true, false), long_pulse);
    check_fixture(broad, fixture, 0.15);
    check(
        broad.range_uncertainty_m >= 0.74,
        "long pulses must expose conservative range uncertainty despite a small line-fit residual");
    auto malformed = empty_scan();
    malformed[0][0].direct_intensity = -1;
    bool rejected = false;
    try {
        viewer::infer_pool(malformed);
    } catch (const std::invalid_argument &) {
        rejected = true;
    }
    check(rejected, "negative input energy must be rejected");
}

void configurable_strength_and_disjoint_runs() {
    RectangleFixture fixture;
    auto scan = synthetic(fixture, 0.03, true, false);
    for (unsigned angle = 0; angle < 400; ++angle) {
        pulse(scan[angle], fixture.arrival(angle).first + 0.15, 0.03, 0.1, 2);
    }
    std::array<std::size_t, 3> retained{};
    unsigned index = 0;
    for (const auto strength : {viewer::FilterStrength::Relaxed, viewer::FilterStrength::Balanced,
                                viewer::FilterStrength::Strict}) {
        viewer::InferenceOptions options;
        options.pulse_width_m = 0.03;
        options.minimum_range_m = 0.6;
        options.set_strength(strength);
        check(options.pulse_width_m == 0.03 && options.minimum_range_m == 0.6,
              "strength presets must preserve acquisition widths and minimum range");
        const auto estimate = viewer::infer_pool(scan, options);
        check_fixture(estimate, fixture, 0.15);
        for (const auto &mask : estimate.retained_bins) {
            retained[index] += static_cast<std::size_t>(std::count(mask.begin(), mask.end(), 1));
        }
        ++index;
    }
    check(retained[0] > retained[2] && retained[0] >= retained[1] && retained[1] >= retained[2],
          "Relaxed should retain more nearby measured signal than Strict in a fixed-wall fixture");
    fixture.rotation_deg = 0;
    auto interrupted = synthetic(fixture, 0.03, false, false);
    for (unsigned angle = 8; angle <= 20; ++angle) {
        for (auto &bin : interrupted[angle]) {
            bin.direct_intensity = 0;
        }
    }
    for (auto &bin : interrupted[30]) {
        bin.direct_intensity = 0;
    }
    const auto estimate = viewer::infer_pool(interrupted);
    const auto wall = std::find_if(estimate.walls.begin(), estimate.walls.end(),
                                   [](const auto &candidate) { return candidate.normal_x > 0.99; });
    check(wall != estimate.walls.end() && wall->segments.size() >= 2,
          "independently supported disjoint runs should be retained as separate segments");
    check(std::isnan(estimate.predicted_range_m[14]),
          "a large unsupported heading gap must not be extrapolated into a wall mask");
    check(std::isfinite(estimate.predicted_range_m[30]),
          "a small supported gap can be bridged by the Balanced preset");
    bool rejected = false;
    try {
        viewer::InferenceOptions options;
        options.set_strength(static_cast<viewer::FilterStrength>(99));
    } catch (const std::invalid_argument &) {
        rejected = true;
    }
    check(rejected, "invalid strength values must be rejected");
}

void olympic_pool_with_particle_clutter() {
    sonar::Config config;
    config.pool.length_m = 50;
    config.pool.width_m = 25;
    config.pose.position_m = {10, 7.5, 1.5};
    auto &settings = config.settings;
    settings.max_range_m = 50;
    settings.return_model = sonar::ReturnModel::ReceiverPaths;
    settings.surface_model = sonar::SurfaceModel::Roughness;
    settings.surface_roughness_m = 0.00015;
    settings.volume_scatterers = 1024;
    settings.volume_strength = 0.005;
    settings.water_backscatter_per_m = 1e-8;

    viewer::InferenceOptions options;
    options.set_strength(viewer::FilterStrength::Balanced);
    options.pulse_width_m = settings.sound_speed_m_s * settings.transmit_duration_us * 0.5e-6;
    for (double yaw : {0.0, 17.0}) {
        config.pose.yaw_deg = yaw;
        viewer::ScanProfiles scan;
        for (unsigned angle = 0; angle < scan.size(); ++angle) {
            scan[angle] = sonar::simulate_ping(config, angle).profile;
        }
        const auto estimate = viewer::infer_pool(scan, options);
        const auto center = viewer::pool_coordinates(estimate).center_xy_m;
        check(center.has_value(), "an Olympic-size pool with particle clutter needs both axes");
        const double yaw_rad = yaw * pi / 180;
        const double expected_x = 15 * std::cos(yaw_rad) + 5 * std::sin(yaw_rad);
        const double expected_y = -15 * std::sin(yaw_rad) + 5 * std::cos(yaw_rad);
        check(std::hypot((*center)[0] - expected_x, (*center)[1] - expected_y) < 0.25,
              "a circular clutter return must not replace the far end wall");
    }
}

void known_pool_and_objects() {
    const RectangleFixture fixture;
    auto scan = synthetic(fixture, 0.03, false, false);
    for (unsigned angle : {397U, 398U, 399U, 0U, 1U, 2U, 3U}) {
        pulse(scan[angle], 2.0, 0.03, 5, 1);
        pulse(scan[angle], 13.0, 0.03, 12, 0);
    }
    viewer::InferenceOptions options;
    options.pool_size_m = {8, 6};
    const auto estimate = viewer::infer_pool(scan, options);
    check(estimate.walls.size() == 4, "known dimensions preserve the actual rectangular walls");
    const auto center = viewer::pool_coordinates(estimate).center_xy_m;
    check(center.has_value(), "reference scan has both axes");
    options.prediction = viewer::WallPrediction{fixture.rotation_deg * pi / 180, *center};
    const auto local = viewer::infer_pool(scan, options);
    check(local.incremental && local.objects.size() == estimate.objects.size(),
          "consistent prior narrows orientation search and preserves object detection");
    check_fixture(local, fixture, 0.15);
    options.prediction->center[0] += 3;
    const auto retry = viewer::infer_pool(scan, options);
    check(!retry.incremental && viewer::pool_coordinates(retry).center_xy_m == center,
          "a wrong prediction triggers full reacquisition without moving measured walls");
    check(viewer::infer_pool(empty_scan(), options).walls.empty(), "prediction alone never creates walls");
    options.prediction.reset();
    check(estimate.objects.size() == 1 && estimate.objects[0].support_angles == 7 &&
              std::abs(estimate.objects[0].center_xy_m[0] - 2) < 0.1,
          "an interior candidate can span heading zero; outside ghosts are excluded");
    options.pool_size_m = {40, 20};
    check(viewer::infer_pool(scan, options).walls.empty(),
          "an incompatible pool size must not produce a position from the same echoes");
}

void shadows_from_mixed_profiles() {
    const RectangleFixture fixture;
    auto scan = synthetic(fixture, 0.03, false, false);
    for (unsigned angle = 0; angle < scan.size(); ++angle) {
        const auto wall_range = fixture.arrival(angle).first;
        for (auto &bin : scan[angle]) {
            if (bin.center_range_m < wall_range) {
                // Deliberately use the noise channel to verify that inference only sees the sum.
                const double r = std::max(1.0, bin.center_range_m);
                bin.receiver_noise = 1e-3 / (r * r);
            }
        }
    }
    viewer::InferenceOptions options;
    options.pool_size_m = {8, 6};
    options.object_evidence = viewer::ObjectEvidence::Shadow;
    const auto control = viewer::infer_pool(scan, options);
    check(control.walls.size() == 4 && control.objects.empty(),
          "a known wall cutting off uniform background is not an interior shadow");
    for (unsigned angle : {397U, 398U, 399U, 0U, 1U, 2U, 3U}) {
        for (auto &bin : scan[angle]) {
            if (bin.center_range_m >= 2.0) {
                bin.receiver_noise *= 0.1;
            }
        }
    }
    const auto shadow = viewer::infer_pool(scan, options);
    check(shadow.objects.size() == 1 && shadow.objects.front().shadow_supported &&
              !shadow.objects.front().echo_supported &&
              std::abs(shadow.objects.front().center_xy_m[0] - 2.0) < 0.10,
          "a shadow can yield a candidate across heading zero without an object echo");
    for (unsigned angle : {397U, 398U, 399U, 0U, 1U, 2U, 3U}) {
        pulse(scan[angle], 2.0, 0.03, 0.5, 0);
    }
    options.object_evidence = viewer::ObjectEvidence::Combined;
    const auto combined = viewer::infer_pool(scan, options);
    check(combined.objects.size() == 1 && combined.objects.front().shadow_supported &&
              combined.objects.front().echo_supported,
          "an echo and colocated shadow yield one corroborated candidate");

    std::vector<viewer::ObjectTrack> tracks;
    const std::vector<viewer::TrackObservation> observations{{viewer::PointXY{2, 0}, true}};
    for (unsigned i = 0; i < 5; ++i) {
        viewer::update_object_tracks(tracks, observations, {0.15 * i, 0});
    }
    check(tracks.size() == 1 && !tracks.front().visible(0.75),
          "repeat shadow evidence along the same bearing cannot confirm a track");
    viewer::update_object_tracks(tracks, observations, {0.6, 0.6});
    check(tracks.front().confirmed(0.75),
          "a consistent shadow front from a different bearing confirms the existing track");
}

void contours_and_shadow_without_wall_fit() {
    auto scan = empty_scan();
    for (unsigned angle = 0; angle < scan.size(); ++angle) {
        const double bearing = angle * 0.9 * pi / 180;
        const bool hits_object = angle >= 22 && angle <= 49;
        const double range = hits_object ? std::max(2 / std::cos(bearing), 1 / std::sin(bearing)) : 0;
        for (auto &sample : scan[angle]) {
            sample.volume_intensity = hits_object && sample.center_range_m >= range + 0.08
                                        ? 0.0003 : 0.01;
        }
        if (hits_object) {
            pulse(scan[angle], range, 0.03, 1, 0);
        }
    }
    pulse(scan[180], 3, 0.03, 3, 0);
    viewer::InferenceOptions options;
    options.pool_size_m = {20, 10};
    using viewer::ObjectEvidence;
    options.object_evidence = ObjectEvidence::ShadowContour;
    const auto fit = viewer::infer_pool(scan, options);
    check(fit.walls.empty() && fit.objects.size() == 1,
          "contour mode sees a connected face without walls and rejects isolated bright returns");
    const auto &object = fit.objects.front();
    check(object.contour && object.contour->corner && object.shadow_supported,
          "a bright L with a measured dark region yields shape and shadow evidence");
    const auto corner = (*object.contour->corner)[1];
    check(std::hypot(corner[0] - 2, corner[1] - 1) < 0.15,
          "the estimated corner stays near the visible intersection");
    options.object_evidence = viewer::toggle_object_evidence(options.object_evidence, ObjectEvidence::Shadow);
    const auto contour_only = viewer::infer_pool(scan, options);
    check(contour_only.objects.size() == 1 && contour_only.objects.front().contour &&
              !contour_only.objects.front().shadow_supported,
          "turning shadow off keeps contour detection active");
    options.object_evidence = viewer::toggle_object_evidence(options.object_evidence, ObjectEvidence::Contour);
    check(viewer::infer_pool(scan, options).objects.empty(), "all methods can be turned off");
    options.object_evidence = viewer::toggle_object_evidence(options.object_evidence, ObjectEvidence::Contour);
    options.object_evidence = viewer::toggle_object_evidence(options.object_evidence, ObjectEvidence::Echo);
    options.object_evidence = viewer::toggle_object_evidence(options.object_evidence, ObjectEvidence::Shadow);
    check(options.object_evidence == ObjectEvidence::All, "all three methods can be enabled independently");
    for (unsigned angle = 0; angle < scan.size(); ++angle) {
        if (angle < 22 || angle > 49) {
            scan[angle].clear();
        }
    }
    const auto partial = viewer::infer_pool(scan, options);
    check(partial.objects.size() == 1 && !partial.objects.front().shadow_supported,
          "unmeasured adjacent angles do not count as shadow evidence");
}

void joins_only_aligned_contour_fragments() {
    auto scan = empty_scan();
    for (unsigned angle = 0; angle < scan.size(); ++angle) {
        const double bearing = angle * 0.9 * pi / 180;
        if ((angle >= 389 && angle <= 399) || (angle >= 2 && angle <= 11)) {
            pulse(scan[angle], 2 / std::cos(bearing), 0.03, 1, 0);
        }
        if (angle >= 2 && angle <= 11) {
            pulse(scan[angle], 2.6 / std::cos(bearing), 0.03, 1, 0);
        }
    }
    viewer::InferenceOptions options;
    options.object_evidence = viewer::ObjectEvidence::Contour;
    options.pool_size_m = {20, 10};
    const auto found = viewer::infer_pool(scan, options);
    check(found.objects.size() == 2 && found.objects.front().support_angles == 21,
          "one interrupted face is rejoined while a neighboring face stays separate");
}

void object_persistence_and_wall_masks() {
    std::vector<viewer::ObjectTrack> tracks;
    for (unsigned frame = 0; frame < 4; ++frame) {
        viewer::update_object_tracks(tracks, {{2.0 + 0.01 * frame, 0}, {2.15, 0}},
                                     {0.15 * frame, 0});
        check(tracks.size() == 1, "nearby split echoes reinforce one track");
        check(tracks.front().confirmed(0.75) == (frame == 3),
              "a track must persist across four observations at the default threshold");
    }
    check(tracks.front().corroborated_view && !tracks.front().confirmed(0.90),
          "a new viewpoint supports feedback and higher thresholds require more evidence");
    {
        auto partial = tracks;
        viewer::ScanProfiles profiles;
        viewer::HeadingPoses poses{};
        profiles[200].resize(1);
        const viewer::TrackCoverage coverage{profiles, poses, 0, 200};
        for (int i = 0; i < 160; ++i)
            viewer::update_object_tracks(partial, {}, {0, 0}, true, 50, &coverage);
        check(partial.size() == 1 && partial.front().visible(0.75) && !partial.front().confirmed(0.75)
              && partial.front().confidence == tracks.front().confidence && !partial.front().misses,
              "looking aft holds the forward object as memory without counting misses");
        auto expired = partial;
        for (int i = 0; i < 40; ++i)
            viewer::update_object_tracks(expired, {}, {0, 0}, false, 50, &coverage);
        check(expired.empty(), "unobserved tracks still expire");
        profiles[399].resize(1);
        check(coverage.covers({2,0}, 50), "the beam wraps around the forward bearing");
        poses[399].origin = {0, 1};
        check(!coverage.covers({2,0}, 50), "coverage uses the acquisition origin");
        poses[399] = {};
        viewer::update_object_tracks(partial, {}, {0,0}, true, 50, &coverage);
        check(partial.front().clear_misses == 1, "a clear forward pass can contradict the track");
        viewer::update_object_tracks(partial, {{2.2,0}}, {0,0}, true, 50, &coverage);
        check(partial.size() == 1 && partial.front().confirmed(0.75), "forward ping refreshes memory");
    }
    viewer::update_object_tracks(tracks, {}, {0.6, 0});
    check(!tracks.front().confirmed(0.75) && tracks.front().visible(0.75),
          "an established object stays visible for a short dropout but cannot mask walls");
    const double after_miss = tracks.front().confidence;
    viewer::update_object_tracks(tracks, {}, {0.0, 0}, false);
    check(tracks.front().visible(0.75) &&
              tracks.front().confidence / after_miss > 0.92,
          "loss of localization ages the track more slowly than a real miss");
    for (unsigned update = 0; update < 30; ++update) {
        viewer::update_object_tracks(tracks, {{0.8, 0}}, {0, 0});
    }
    check(tracks.size() == 2 && tracks.front().visible(0.75) && tracks.front().misses > 12,
          "a foreground object keeps the original target in long-term memory");
    viewer::update_object_tracks(tracks, {{2.45, 0}, {0.8, 0}}, {0, 0});
    check(tracks.size() == 2 && tracks.front().confirmed(0.75) &&
              tracks.front().center_xy_m[0] > 2.25,
          "a shifted return updates the remembered target instead of creating another");
    for (unsigned miss = 0; miss < 12; ++miss) {
        viewer::update_object_tracks(tracks, {}, {0, 0});
    }
    check(tracks.empty(), "repeated misses in a clear view remove absent objects");

    const RectangleFixture fixture;
    auto scan = synthetic(fixture, 0.03, false, false);
    for (unsigned angle : {397U, 398U, 399U, 0U, 1U, 2U, 3U}) {
        pulse(scan[angle], 2.0, 0.03, 5, 1);
    }
    viewer::InferenceOptions options;
    options.pool_size_m = {8, 6};
    options.tracked_objects = {{2, 0}};
    const auto estimate = viewer::infer_pool(scan, options);
    check(estimate.walls.size() == 4 && estimate.objects.size() == 1,
          "a wall exclusion preserves the interior object observation");
}

} // namespace

int main() {
    try {
        rectangle_and_opaque_channels();
        {
            RectangleFixture fixture;
            fixture.distances = {10, 11, 12, 13};
            auto scan = synthetic(fixture, 0.03, false, false);
            for (auto &profile : scan) {
                for (unsigned i = 0; i < 30; ++i) profile[40 + 4 * i].receiver_noise = 1e-3;
            }
            check_fixture(viewer::infer_pool(scan), fixture, 0.15);
        }
        abstention_and_long_pulse();
        configurable_strength_and_disjoint_runs();
        olympic_pool_with_particle_clutter();
        known_pool_and_objects();
        shadows_from_mixed_profiles();
        contours_and_shadow_without_wall_fit();
        joins_only_aligned_contour_fragments();
        object_persistence_and_wall_masks();
        std::cout << "PASS: signal-only rectangular prior, stronger ghosts, scatter, channel-sum "
                     "invariance, partial/empty abstention, long pulses and large-pool clutter\n";
        return 0;
    } catch (const std::exception &failure) {
        std::cerr << "FAIL: " << failure.what() << '\n';
        return 1;
    }
}
