#include "sonar/io.hpp"
#include "sonar/robosub.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <functional>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

void check(bool condition, const std::string &message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void near(double actual, double expected, const std::string &message, double tolerance = 1e-10) {
    if (!std::isfinite(actual) || !std::isfinite(expected) ||
        std::abs(actual - expected) > tolerance * std::max(1.0, std::abs(expected))) {
        throw std::runtime_error(message + ": got " + std::to_string(actual) + ", expected " +
                                 std::to_string(expected));
    }
}

template <class Action> void rejects(Action action, const std::string &message) {
    try {
        action();
    } catch (const std::invalid_argument &) {
        return;
    }
    throw std::runtime_error(message + ": invalid input was accepted");
}

sonar::Config single_ray() {
    sonar::Config config;
    config.settings.horizontal_rays = 1;
    config.settings.vertical_rays = 1;
    return config;
}

double profile_energy(const sonar::Ping &ping, bool multipath) {
    double sum = 0.0;
    for (const auto &bin : ping.profile) {
        sum += multipath ? bin.multipath_intensity : bin.direct_intensity;
    }
    return sum;
}

void normal_wall_and_multipath() {
    const auto config = single_ray();
    const auto ping = sonar::simulate_ping(config, 0);
    check(ping.echoes.size() == 2, "20 m range should contain normal returns at 5 m and 15 m");
    const auto &direct = ping.echoes[0];
    near(direct.apparent_range_m, 5.0, "wall distance");
    near(direct.total_path_m, 10.0, "direct roundtrip length");
    near(direct.travel_time_s, 10.0 / 1480.0, "direct roundtrip time");
    check(!direct.is_multipath() && direct.interaction_count == 1, "direct classification");
    const auto &multi = ping.echoes[1];
    near(multi.apparent_range_m, 15.0, "second apparent range");
    near(multi.total_path_m, 30.0, "multipath roundtrip length");
    check(multi.is_multipath() && multi.interaction_count == 3, "multipath classification");
    check(multi.path.size() == 5, "multipath includes outward and return contacts");
    near(multi.path[1].position_m.x, 10.0, "outward xmax contact");
    near(multi.path[2].position_m.x, 0.0, "backscatter xmin contact");
    near(multi.path[3].position_m.x, 10.0, "return xmax contact");
    near(profile_energy(ping, false), direct.relative_intensity, "direct pulse energy");
    near(profile_energy(ping, true), multi.relative_intensity, "multipath pulse energy");

    const double expected_direct = 0.8 * 0.1 * std::pow(1.0 / 5.0, 4) * std::exp(-0.01 * 10.0);
    near(direct.relative_intensity, expected_direct, "boundary and transmission energy");
    const double expected_multi =
        std::pow(0.8 * 0.9, 2) * 0.8 * 0.1 * std::pow(1.0 / 15.0, 4) * std::exp(-0.01 * 30.0);
    near(multi.relative_intensity, expected_multi, "two-way specular survival energy");
}

void oblique_reflection() {
    const double component = std::sqrt(0.5);
    const auto reflected = sonar::reflect({component, component, 0.0}, {1.0, 0.0, 0.0});
    near(reflected.x, -component, "reflection reverses normal component");
    near(reflected.y, component, "reflection preserves tangential component");
    near(sonar::length(reflected), 1.0, "reflection preserves unit length");

    auto config = single_ray();
    config.pool.width_m = 20.0;
    config.pose.position_m.y = 10.0;
    config.settings.max_range_m = 50.0;
    const auto ping = sonar::simulate_ping(config, 50);
    check(ping.echoes.size() >= 2, "oblique case must include multipath");
    near(ping.echoes[0].apparent_range_m, 5.0 * std::sqrt(2.0), "oblique xmax distance");
    near(ping.echoes[1].path[2].position_m.x, 5.0, "second hit reflected x");
    near(ping.echoes[1].path[2].position_m.y, 20.0, "second hit ymax");
}

void range_and_blind_zone() {
    auto config = single_ray();
    config.settings.max_range_m = 6.0;
    const auto limited = sonar::simulate_ping(config, 0);
    check(limited.echoes.size() == 1, "range cutoff uses accumulated outward length");
    config.settings.max_range_m = 20.0;
    config.pose.position_m.x = 9.5;
    const auto near_wall = sonar::simulate_ping(config, 0);
    check(!near_wall.echoes[0].in_receive_window, "sub-0.75 m return is metadata only");
    near(profile_energy(near_wall, false), 0.0, "blind-zone direct profile suppression");
    check(profile_energy(near_wall, true) > 0.0, "later in-window multipath remains visible");

    config = single_ray();
    config.settings.max_range_m = 5.001;
    const auto clipped = sonar::simulate_ping(config, 0);
    const double pulse_range_m = 1480.0 * 20e-6 / 2.0;
    const double expected = clipped.echoes[0].relative_intensity * 0.001 / pulse_range_m;
    near(profile_energy(clipped, false), expected, "partial final-bin pulse is retained", 1e-9);
    config.settings.max_range_m = 5.0;
    const auto at_end = sonar::simulate_ping(config, 0);
    check(!at_end.echoes[0].in_receive_window, "receive interval excludes right endpoint");
    near(profile_energy(at_end, false), 0.0, "pulse starting at range limit has no in-window tail");
}

void vertical_fan_and_orientation() {
    auto config = single_ray();
    config.pool.length_m = 100.0;
    config.pool.width_m = 100.0;
    config.pose.position_m = {50.0, 50.0, 1.5};
    config.settings.vertical_rays = 3;
    config.settings.max_outward_hits = 1;
    config.settings.max_range_m = 49.0;
    const auto fan = sonar::simulate_ping(config, 0);
    check(fan.echoes.size() == 2, "vertical fan reaches floor and surface before distant walls");
    check(fan.echoes[0].path[1].surface_mask == (1U << 4), "lower fan hits floor");
    check(fan.echoes[1].path[1].surface_mask == (1U << 5), "upper fan hits water surface");

    config = single_ray();
    config.pose.pitch_deg = 90.0;
    const auto downward = sonar::simulate_ping(config, 0);
    near(downward.echoes[0].apparent_range_m, 1.5, "positive right-handed pitch points down");
    check(downward.echoes[0].path[1].surface_mask == (1U << 4), "pitch rotation reaches floor");
    config.pose.pitch_deg = 0.0;
    config.pose.yaw_deg = 90.0;
    near(sonar::simulate_ping(config, 0).echoes[0].apparent_range_m, 2.5, "yaw reaches ymax");
}

void corner_and_closed_paths() {
    auto config = single_ray();
    config.pool.width_m = 10.0;
    config.pool.depth_m = 10.0;
    config.pose.position_m = {5.0, 5.0, 5.0};
    config.settings.max_range_m = 50.0;
    const auto corner = sonar::simulate_ping(config, 50);
    check(corner.echoes.size() == 4, "corner ray does not stall at zero-length contacts");
    check(corner.echoes[0].path[1].surface_mask == ((1U << 1) | (1U << 3)),
          "corner records both xmax and ymax");
    near(corner.echoes[1].path[2].position_m.x, 0.0, "corner continuation reflects x");
    near(corner.echoes[1].path[2].position_m.y, 0.0, "corner continuation reflects y");

    config = sonar::Config{};
    for (unsigned angle = 0; angle < 400; ++angle) {
        const auto ping = sonar::simulate_ping(config, angle);
        for (const auto &echo : ping.echoes) {
            double polyline_length = 0.0;
            for (std::size_t index = 1; index < echo.path.size(); ++index) {
                polyline_length +=
                    sonar::length(echo.path[index].position_m - echo.path[index - 1].position_m);
            }
            near(polyline_length, echo.total_path_m, "CSV-ready path is the complete roundtrip");
            near(sonar::length(echo.path.front().position_m - echo.path.back().position_m), 0.0,
                 "return reaches sonar");
            check(std::isfinite(echo.relative_intensity) && echo.relative_intensity >= 0.0,
                  "relative energy remains finite and nonnegative");
            check(echo.apparent_range_m <= config.settings.max_range_m,
                  "all reported arrivals fit the maximum total time");
        }
    }
    const auto first = sonar::simulate_ping(config, 37);
    const auto repeat = sonar::simulate_ping(config, 37);
    check(first.echoes.size() == repeat.echoes.size(), "repeat produces same echo count");
    for (std::size_t index = 0; index < first.profile.size(); ++index) {
        check(first.profile[index].direct_intensity == repeat.profile[index].direct_intensity &&
                  first.profile[index].multipath_intensity ==
                      repeat.profile[index].multipath_intensity,
              "repeat profile is deterministic");
    }
}

void coefficient_boundaries() {
    auto config = single_ray();
    config.settings.backscatter_fraction = 1.0;
    const auto all_backscatter = sonar::simulate_ping(config, 0);
    check(all_backscatter.echoes.size() == 1,
          "all-backscatter boundary has no specular continuation");
    config.settings.backscatter_fraction = 0.0;
    const auto no_backscatter = sonar::simulate_ping(config, 0);
    near(profile_energy(no_backscatter, false) + profile_energy(no_backscatter, true), 0.0,
         "zero backscatter has no modeled received energy");
    config = single_ray();
    config.pool.wall_reflection = 0.0;
    const auto absorbing = sonar::simulate_ping(config, 0);
    check(absorbing.echoes.size() == 1, "absorbing wall stops continuation");
    near(absorbing.echoes[0].relative_intensity, 0.0, "absorbing wall has no reflection");
}

void invalid_config_and_parser() {
    auto invalid = sonar::Config{};
    invalid.pool.length_m = std::numeric_limits<double>::quiet_NaN();
    rejects([&] { sonar::simulate_ping(invalid, 0); }, "NaN pool dimension");
    invalid = sonar::Config{};
    invalid.settings.sound_speed_m_s = std::numeric_limits<double>::infinity();
    rejects([&] { sonar::validate(invalid); }, "infinite speed");
    invalid = sonar::Config{};
    invalid.pose.position_m.x = 0.0;
    rejects([&] { sonar::validate(invalid); }, "sonar on boundary");
    invalid = sonar::Config{};
    invalid.settings.range_samples = 1201;
    rejects([&] { sonar::validate(invalid); }, "sample count cap");
    invalid = sonar::Config{};
    invalid.settings.horizontal_rays = 101;
    invalid.settings.vertical_rays = 101;
    rejects([&] { sonar::validate(invalid); }, "ray product cap");
    invalid = sonar::Config{};
    invalid.settings.absorption_per_m = -0.01;
    rejects([&] { sonar::validate(invalid); }, "negative absorption");
    rejects([] { sonar::simulate_ping(sonar::Config{}, 400); }, "out-of-range head angle");

    std::istringstream valid("# toy\n pool_length_m = 12 # m\nsonar_x_m=6\nvertical_rays=5\n");
    const auto loaded = sonar::read_config(valid);
    near(loaded.pool.length_m, 12.0, "config dimension");
    check(loaded.settings.vertical_rays == 5, "config count");
    for (const auto &text :
         {"unknown=1", "pool_length_m=10\npool_length_m=12", "horizontal_rays=2.5", "sonar_x_m=nan",
          "max_range_m=20m", "sonar_y_m=", "no_equals", "horizontal_rays=-1"}) {
        rejects(
            [&] {
                std::istringstream input(text);
                sonar::read_config(input);
            },
            std::string("config rejection: ") + text);
    }
}

void hull_and_layer() {
    auto config = single_ray();
    auto &s = config.settings;
    s.return_model = sonar::ReturnModel::ReceiverPaths;
    s.vertical_rays = 11;
    s.max_outward_hits = 1;
    const double clear = profile_energy(sonar::simulate_ping(config, 0), false);
    for (unsigned shape : {1U,2U,3U}) {
        config.auv_body = shape;
        const auto scene = sonar::scene_boxes(config);
        check(sonar::obstacle_boxes(config).empty(), "hull is not a scored target");
        const auto down = sonar::next_contact(config.pose.position_m, {0,0,-1}, config.pool, scene);
        near(down.distance_m, config.mount_height_m, "deck is below TX");
        check(sonar::is_hull(config,down.obstacle_id), "deck blocks a downward ray");
    }
    check(profile_energy(sonar::simulate_ping(config, 0), false) < clear,
          "low mount shadows part of the downward fan");
    {
        auto test = config;
        test.settings.max_outward_hits = 4;
        test.settings.receiver_pulse_shaping = 1;
        test.settings.speckle_strength = 0.5;
        test.settings.receiver_span_db = 60;
        bool tagged = false;
        for (unsigned angle = 0; angle < 400 && !tagged; angle += 5) {
            for (const auto &bin : sonar::simulate_ping(test, angle, 0.5).profile) {
                check(bin.hull_intensity >= 0 && bin.hull_intensity <=
                      (bin.direct_intensity + bin.multipath_intensity) * (1 + 1e-10),
                      "hull label stays within received surface energy");
                tagged |= bin.hull_intensity > 0;
            }
        }
        check(tagged, "multi-contact paths through the hull are tagged");
        test.auv_body = 0;
        for (const auto &bin : sonar::simulate_ping(test, 0).profile)
            check(bin.hull_intensity == 0, "no hull contribution without a vehicle");
    }
    config.mount_height_m = 0.45;
    near(profile_energy(sonar::simulate_ping(config,0),false), clear, "higher mount clears the fan");
    config.auv_body = 0;
    config.obstacle_count = 1;
    s.layer_speed_delta_m_s = -30;
    for (unsigned h = 0; h < 400; ++h) {
        const auto ping = sonar::simulate_ping(config, h);
        for (const auto &echo : ping.echoes) {
            if (echo.return_kind != sonar::ReturnKind::Refracted) continue;
            check(echo.path.size() == 5 && echo.return_start_vertex == 2 && !echo.is_multipath(),
                  "water interface does not count as another reflection");
            const auto outer = echo.path[1].position_m - echo.path[0].position_m;
            const auto inner = echo.path[2].position_m - echo.path[1].position_m;
            const double a = sonar::length(outer), b = sonar::length(inner);
            const double c = s.sound_speed_m_s, slow = c + s.layer_speed_delta_m_s;
            near(echo.travel_time_s, 2 * (a / c + b / slow), "piecewise travel time");
            near(echo.apparent_range_m, c * echo.travel_time_s / 2, "range uses receiver speed");
            const auto mask = echo.path[2].surface_mask;
            const auto sine = [mask](sonar::Vec3 v) {
                const double normal = mask & 3 ? v.x : mask & 12 ? v.y : v.z;
                return std::sqrt(std::max(0.0,1 - normal*normal / sonar::dot(v,v)));
            };
            if (sine(outer) < 0.01) continue;
            near(sine(inner) / sine(outer), slow / c, "Snell law", 1e-7);
            return;
        }
    }
    check(false, "expected an oblique object return");
}

void receiver_limits_and_edges() {
    auto config = single_ray();
    auto &s = config.settings;
    s.receiver_floor = 1e-12;
    s.receiver_span_db = 20;
    const auto clipped = sonar::simulate_ping(config, 0);
    bool saturated = false;
    for (const auto &bin : clipped.profile) {
        const double value = bin.combined_intensity();
        check(value <= 1.000001e-10, "receiver limits maximum energy");
        saturated |= value > 0.999999e-10;
    }
    check(saturated, "strong returns reach top code");
    check(profile_energy(sonar::simulate_ping(config, 0, 1e-14), false) == 0,
          "weak pulse falls below floor before digitization");
    s.receiver_span_db = 0;
    config.pool = {50, 25, 3};
    config.pose.position_m = {25, 12.5, 1.5};
    config.obstacle_count = 20;
    config.varied_obstacles = 3;
    config.obstacle_seed = 45;
    const auto boxes = sonar::scene_boxes(config);
    check(std::any_of(boxes.begin(), boxes.end(), [](const auto &box) {
        return box.shape == sonar::ObstacleShape::Prism && box.rim.size() >= 4;
    }), "irregular scene includes convex footprints");
    s.max_range_m = 50;
    s.horizontal_rays = 3;
    s.vertical_rays = 11;
    s.range_samples = 1200;
    s.return_model = sonar::ReturnModel::ReceiverPaths;
    s.surface_model = sonar::SurfaceModel::Roughness;
    s.surface_roughness_m = 0.00015;
    s.edge_diffraction = 1;
    bool found = false;
    for (unsigned angle = 0; angle < 400 && !found; ++angle) {
        for (const auto &echo : sonar::simulate_ping(config, angle).echoes) {
            if (echo.return_kind != sonar::ReturnKind::Diffracted) continue;
            found = true;
            check(echo.is_multipath() && echo.relative_intensity > 0, "edge echo is multipath");
            double length = 0;
            for (std::size_t i = 1; i < echo.path.size(); ++i) {
                length += sonar::length(echo.path[i].position_m - echo.path[i - 1].position_m);
            }
            near(length, echo.total_path_m, "edge detour is timed along its actual path");
        }
    }
    check(found, "blocked return can reach receiver via an edge");
}

void receiver_effects() {
    auto config = single_ray();
    const auto clean = sonar::simulate_ping(config, 0);
    config.settings.speckle_strength = 0.65;
    const auto speckled = sonar::simulate_ping(config, 0);
    check(speckled.echoes.size() == clean.echoes.size(),
          "receiver effects do not add geometric echoes");
    near(speckled.echoes.front().travel_time_s, clean.echoes.front().travel_time_s,
         "receiver effects preserve echo arrival times");
    config.settings.receiver_noise_mean = 1e-8;
    const auto noisy = sonar::simulate_ping(config, 0);
    const auto repeated = sonar::simulate_ping(config, 0);
    ++config.settings.receiver_seed;
    const auto reseeded = sonar::simulate_ping(config, 0);

    bool changed_echo = false;
    unsigned noise_only_bins = 0;
    bool changed_noise = false;
    for (std::size_t i = 0; i < clean.profile.size(); ++i) {
        const auto &a = clean.profile[i];
        const auto &b = speckled.profile[i];
        const auto &c = noisy.profile[i];
        check(b.receiver_noise == 0 && c.direct_intensity == b.direct_intensity &&
                  c.multipath_intensity == b.multipath_intensity &&
                  c.volume_intensity == b.volume_intensity,
              "additive noise is separate from the scattering channels");
        check(c.receiver_noise == repeated.profile[i].receiver_noise &&
                  c.combined_intensity() == repeated.profile[i].combined_intensity(),
              "same seed and scene reproduce the complete received signal");
        if (a.combined_intensity() == 0) {
            check(b.combined_intensity() == 0, "speckle by itself leaves empty bins empty");
            noise_only_bins += c.receiver_noise > 0 ? 1U : 0U;
        } else {
            changed_echo = changed_echo || a.combined_intensity() != b.combined_intensity();
        }
        if (a.center_range_m < sonar::minimum_range_m) {
            check(c.receiver_noise == 0, "receiver noise respects the disabled receive window");
        }
        changed_noise = changed_noise || c.receiver_noise != reseeded.profile[i].receiver_noise;
    }
    check(changed_echo && noise_only_bins > 0 && changed_noise,
          "speckle modulates echoes, noise fills empty bins and a new seed changes the signal");

    auto shaped_config = single_ray();
    shaped_config.settings.receiver_pulse_shaping = 1;
    const auto shaped = sonar::simulate_ping(shaped_config, 0);
    bool extends_pulse = false;
    for (std::size_t i = 0; i < clean.profile.size(); ++i) {
        if (clean.profile[i].direct_intensity == 0 && shaped.profile[i].direct_intensity > 0) {
            extends_pulse = true;
            check(clean.profile[i].center_range_m > clean.echoes.front().apparent_range_m,
                  "causal shaping only extends the tail of the received pulse");
        }
    }
    check(extends_pulse && shaped.echoes.size() == clean.echoes.size(),
          "shaping changes the measured profile while preserving geometric paths");
    near(profile_energy(shaped, false), profile_energy(clean, false), "unit-area receiver response");

    std::istringstream input("speckle_strength=0.65\nreceiver_noise_mean=1e-14\nreceiver_seed=83\n"
                             "receiver_pulse_shaping=1\n");
    const auto parsed = sonar::read_config(input);
    check(parsed.settings.speckle_strength == 0.65 && parsed.settings.receiver_noise_mean == 1e-14 &&
              parsed.settings.receiver_seed == 83 && parsed.settings.receiver_pulse_shaping == 1,
          "receiver effect settings round trip through the config parser");
}

void roughness_surface_model() {
    auto config = single_ray();
    config.settings.surface_model = sonar::SurfaceModel::Roughness;
    config.settings.surface_roughness_m = 0;
    const auto normal = sonar::surface_response(config.settings, 1);
    const auto oblique = sonar::surface_response(config.settings, std::sqrt(0.5));
    near(normal.specular_return, 1, "smooth normal surface returns coherently");
    check(oblique.specular_return < 1e-100 && oblique.diffuse_return == 0,
          "smooth oblique reflection misses the reverse incident direction");
    const auto ping = sonar::simulate_ping(config, 0);
    check(ping.echoes.size() == 1 && ping.echoes[0].relative_intensity > 0,
          "normal specular return is consumed instead of double-counted as continuation");
    double previous_diffuse = 0;
    for (double sigma : {0.0, 0.00005, 0.0001, 0.0005}) {
        config.settings.surface_roughness_m = sigma;
        const auto response = sonar::surface_response(config.settings, 0.7);
        check(response.diffuse_return >= previous_diffuse,
              "diffuse share increases as roughness grows at fixed frequency and angle");
        previous_diffuse = response.diffuse_return;
        for (double mu : {0.0, 0.01, 0.5, 0.99, 1.0}) {
            const auto shares = sonar::surface_response(config.settings, mu);
            check(shares.specular_return + shares.diffuse_return + shares.continuation <= 1 + 1e-12,
                  "received plus continuing energy must not exceed reflected budget");
        }
    }
    config.settings.surface_model = sonar::SurfaceModel::Legacy;
    const auto legacy = sonar::simulate_ping(config, 0);
    const auto baseline = sonar::simulate_ping(single_ray(), 0);
    near(legacy.echoes[0].relative_intensity, baseline.echoes[0].relative_intensity,
         "disabled roughness preserves the legacy baseline");
    std::istringstream valid("surface_model=roughness\nfrequency_hz=750000\nsurface_roughness_m=0."
                             "0002\nvolume_scatterers=4\nvolume_seed=7\nvolume_strength=0.01\n");
    const auto loaded = sonar::read_config(valid);
    check(loaded.settings.surface_model == sonar::SurfaceModel::Roughness &&
              loaded.settings.volume_seed == 7,
          "scattering configuration is parsed");
    for (const auto *invalid : {"surface_model=mirror", "surface_roughness_m=-1", "frequency_hz=0",
                                "volume_scatterers=4097", "volume_strength=nan"}) {
        rejects(
            [&] {
                std::istringstream input(invalid);
                sonar::read_config(input);
            },
            invalid);
    }
}

void uniform_water_backscatter() {
    std::istringstream input("water_backscatter_per_m=0.00000001\n");
    auto config = sonar::read_config(input);
    config.settings.max_range_m = 10;
    config.settings.horizontal_rays = 1;
    config.settings.vertical_rays = 1;
    const auto weak = sonar::simulate_ping(config, 0);
    config.settings.water_backscatter_per_m *= 2;
    const auto strong = sonar::simulate_ping(config, 0);
    for (std::size_t bin = 0; bin < weak.profile.size(); ++bin) {
        const auto &sample = weak.profile[bin];
        if (sample.center_range_m > 1 && sample.center_range_m < 4.9) {
            check(sample.volume_intensity > 0 &&
                      strong.profile[bin].volume_intensity == 2 * sample.volume_intensity,
                  "uniform water return scales with backscatter strength");
        } else if (sample.center_range_m < 0.73 || sample.center_range_m > 5.02) {
            check(sample.volume_intensity == 0,
                  "water return is clipped to the receiver window and front wall");
        }
    }
    check(std::none_of(strong.echoes.begin(), strong.echoes.end(),
                       [](const auto &echo) { return echo.kind == sonar::EchoKind::Volume; }),
          "continuous water return does not fabricate point echoes");
    config.settings.receiver_sampling = 1;
    config.settings.speckle_strength = 0.5;
    config.settings.receiver_noise_mean = 1e-15;
    const auto sample = [&](unsigned sequence) {
        const auto ping = sonar::simulate_ping(config, 0, 1., sequence);
        return ping.profile[ping.profile.size()/4];
    };
    const auto first = sample(1), repeat = sample(1), second = sample(2);
    check(first.volume_intensity == repeat.volume_intensity && first.receiver_noise == repeat.receiver_noise &&
          first.volume_intensity != second.volume_intensity && first.receiver_noise != second.receiver_noise,
          "water and receiver realizations repeat by acquisition and change on the next ping");
}

void obstacle_echo_and_shadow() {
    std::istringstream input("obstacle_count=3\nreturn_model=receiver_paths\nsonar_x_m=1\n");
    auto config = sonar::read_config(input);
    config.settings.horizontal_rays = 1;
    config.settings.vertical_rays = 1;
    config.settings.max_outward_hits = 1;
    const auto blocked = sonar::simulate_ping(config, 0);
    const auto obstacle_echo =
        std::find_if(blocked.echoes.begin(), blocked.echoes.end(), [](const auto &echo) {
            return echo.return_kind == sonar::ReturnKind::SpecularReceiver;
        });
    check(obstacle_echo != blocked.echoes.end() && obstacle_echo->path[1].obstacle_id == 1,
          "normal incidence reflects from the first box");
    near(obstacle_echo->apparent_range_m, 2, "range to box face");
    check(std::all_of(blocked.echoes.begin(), blocked.echoes.end(),
                      [](const auto &echo) { return echo.path[1].obstacle_id == 1; }),
          "the wall behind the box is shadowed");
    auto moving = config;
    moving.obstacle_count = 15;
    moving.moving_obstacle_count = 2;
    const auto start_boxes = sonar::obstacle_boxes(moving);
    check(start_boxes.size() == 15, "all fifteen boxes are available");
    moving.obstacle_time_s = 2;
    const auto later_boxes = sonar::obstacle_boxes(moving);
    const auto repeated = sonar::obstacle_boxes(moving);
    check(sonar::length(later_boxes[0].min_m - start_boxes[0].min_m) > 1e-6,
          "moving boxes change with snapshot time");
    near(sonar::length(later_boxes[0].min_m - repeated[0].min_m), 0,
         "seed and time reproduce a moving box");
    near(sonar::length(later_boxes[2].min_m - start_boxes[2].min_m), 0,
         "static boxes do not move");
    for (const auto &box : later_boxes) {
        check(box.min_m.x > 0 && box.min_m.y > 0 && box.max_m.x < moving.pool.length_m &&
                  box.max_m.y < moving.pool.width_m,
              "moving boxes stay within pool boundaries");
    }
    config.obstacle_count = 0;
    const auto clear = sonar::simulate_ping(config, 0);
    check(!clear.echoes.empty() && clear.echoes.front().path[1].obstacle_id == 0,
          "disabling boxes restores returns from the pool wall");
    near(clear.echoes.front().apparent_range_m, 9, "range to clear wall");
}

void water_current_advects_scattering() {
    std::istringstream input("water_current_x_m_s=0.1\nwater_current_y_m_s=-0.05\n"
                             "water_time_s=0\nwater_backscatter_per_m=1e-8\n");
    auto config = sonar::read_config(input);
    config.settings.volume_scatterers = 4;
    const auto before_points = sonar::volume_points(config);
    config.settings.water_time_s = 10;
    const auto after_points = sonar::volume_points(config);
    const auto wrap = [](double value, double period) { return std::fmod(value + period, period); };
    for (std::size_t i = 0; i < before_points.size(); ++i) {
        near(after_points[i].x, wrap(before_points[i].x + 1, config.pool.length_m),
             "current advects point scatterers along X");
        near(after_points[i].y, wrap(before_points[i].y - 0.5, config.pool.width_m),
             "current advects point scatterers along Y");
        near(after_points[i].z, before_points[i].z, "horizontal flow preserves particle depth");
    }

    config.settings.volume_scatterers = 0;
    const auto after = sonar::simulate_ping(config, 0);
    config.settings.water_time_s = 0;
    const auto before = sonar::simulate_ping(config, 0);
    bool water_changed = false;
    for (std::size_t i = 0; i < before.profile.size(); ++i) {
        check(before.profile[i].direct_intensity == after.profile[i].direct_intensity &&
                  before.profile[i].multipath_intensity == after.profile[i].multipath_intensity,
              "drift must leave surface echo bins unchanged");
        water_changed |= before.profile[i].volume_intensity != after.profile[i].volume_intensity;
    }
    check(water_changed, "drift changes the diffuse background without point scatterers");
}

void volume_scattering() {
    auto config = single_ray();
    config.settings.volume_scatterers = 32;
    config.settings.volume_strength = 0.01;
    const auto cloud = sonar::volume_points(config);
    const auto repeated = sonar::volume_points(config);
    check(cloud.size() == 32, "point count matches configuration");
    for (std::size_t index = 0; index < cloud.size(); ++index) {
        near(sonar::length(cloud[index] - repeated[index]), 0, "seed reproduces point positions");
        check(cloud[index].x > 0 && cloud[index].x < config.pool.length_m && cloud[index].y > 0 &&
                  cloud[index].y < config.pool.width_m && cloud[index].z > 0 &&
                  cloud[index].z < config.pool.depth_m,
              "particles remain strictly inside the pool");
    }
    auto changed = config;
    ++changed.settings.volume_seed;
    check(sonar::length(sonar::volume_points(changed)[0] - cloud[0]) > 0.01,
          "another seed changes the cloud");
    config.pose.position_m = cloud[0];
    const bool positive = cloud[0].x > 1.0;
    config.pose.position_m.x += positive ? -1.0 : 1.0;
    config.pose.yaw_deg = positive ? 0 : 180;
    const auto find_particle = [](const sonar::Ping &ping) -> const sonar::Echo & {
        for (const auto &echo : ping.echoes) {
            if (echo.kind == sonar::EchoKind::Volume && echo.scatterer_id == 0) {
                return echo;
            }
        }
        throw std::runtime_error("expected aligned particle was absent");
    };
    const auto ping = sonar::simulate_ping(config, 0);
    const auto &volume = find_particle(ping);
    check(!volume.is_multipath() && volume.path[1].volume_scatter,
          "volume has its own kind and vertex role");
    near(volume.apparent_range_m, 1, "single-scatter range");
    near(volume.total_path_m, 2, "single-scatter closed path");
    near(volume.travel_time_s, 2 / config.settings.sound_speed_m_s, "single-scatter timing");
    near(volume.relative_intensity, 0.01 * std::exp(-0.01 * 2),
         "isotropic relative particle energy");
    double received_volume = 0;
    for (const auto &bin : ping.profile) {
        received_volume += bin.volume_intensity;
    }
    check(received_volume > 0, "particle returns accumulate in their separate profile channel");
    config.settings.horizontal_rays = 9;
    config.settings.vertical_rays = 7;
    near(find_particle(sonar::simulate_ping(config, 0)).relative_intensity,
         volume.relative_intensity, "particle energy does not depend on quadrature ray count");
    const auto away = sonar::simulate_ping(config, 100);
    check(std::none_of(away.echoes.begin(), away.echoes.end(),
                       [](const auto &echo) {
                           return echo.kind == sonar::EchoKind::Volume && echo.scatterer_id == 0;
                       }),
          "point outside the continuous finite fan is rejected");
    config.settings.volume_strength = 0;
    const auto disabled = sonar::simulate_ping(config, 0);
    check(std::none_of(disabled.echoes.begin(), disabled.echoes.end(),
                       [](const auto &echo) { return echo.kind == sonar::EchoKind::Volume; }),
          "zero strength disables volume echoes");
    for (const auto &bin : disabled.profile) {
        near(bin.volume_intensity, 0, "zero volume channel");
    }
    config.settings.volume_strength = 0.01;
    config.pose.position_m = cloud[0];
    const bool upward = cloud[0].z > 1.0;
    config.pose.position_m.z += upward ? -1.0 : 1.0;
    config.pose.yaw_deg = 0;
    config.pose.pitch_deg = upward ? -90.0 : 90.0;
    const auto vertical = sonar::simulate_ping(config, 0);
    near(find_particle(vertical).apparent_range_m, 1,
         "inverse pose transform accepts a vertical beam");
    const auto vertical_energy = find_particle(vertical).relative_intensity;
    config.pool.wall_reflection = 0;
    config.pool.floor_reflection = 0;
    config.pool.surface_reflection = 0;
    const auto particles_only = sonar::simulate_ping(config, 0);
    near(find_particle(particles_only).relative_intensity, vertical_energy,
         "volume scattering is independent of wall reflection coefficients");
    near(profile_energy(particles_only, false) + profile_energy(particles_only, true), 0,
         "volume energy is not mislabeled as direct or multipath surface energy");
    config.settings.max_range_m = 0.75;
    const auto limited = sonar::simulate_ping(config, 0);
    check(std::none_of(limited.echoes.begin(), limited.echoes.end(),
                       [](const auto &echo) {
                           return echo.kind == sonar::EchoKind::Volume && echo.scatterer_id == 0;
                       }),
          "volume obeys maximum range");
    config.settings.max_range_m = 20;
    config.settings.volume_scatterers = 0;
    const auto no_particles = sonar::simulate_ping(config, 0);
    for (const auto &bin : no_particles.profile) {
        near(bin.volume_intensity, 0, "zero count disables volume channel");
    }
}

sonar::Config receiver_fixture() {
    auto config = single_ray();
    config.settings.return_model = sonar::ReturnModel::ReceiverPaths;
    config.settings.surface_model = sonar::SurfaceModel::Roughness;
    config.settings.surface_roughness_m = 0;
    config.settings.max_outward_hits = 1;
    return config;
}

void receiver_specular_geometry() {
    auto config = receiver_fixture();
    const auto ping = sonar::simulate_ping(config, 0);
    check(ping.echoes.size() == 1, "smooth normal wall produces one coherent receiver capture");
    const auto &echo = ping.echoes[0];
    check(echo.return_kind == sonar::ReturnKind::SpecularReceiver && echo.path.size() == 3 &&
              echo.interaction_count == 1 && !echo.is_multipath(),
          "capture stores its actual reflected route");
    near(echo.total_path_m, 10, "normal specular path has a center-to-center round trip");
    near(echo.outbound_path_m, 5, "outbound distance to reflecting wall");
    near(echo.return_path_m, 5, "return distance ends at the receiver center");
    near(sonar::length(echo.path.back().position_m - config.pose.position_m), 0,
         "direct capture terminates at the receiver center");
    near(echo.travel_time_s, 10 / config.settings.sound_speed_m_s, "captured route timing");
    near(echo.arrival_azimuth_deg, 0, "arrival bearing faces the emitting head");
    config.pose.yaw_deg = 30;
    check(sonar::simulate_ping(config, 0).echoes.empty(),
          "smooth oblique reflection that misses aperture produces no fake echo");
    config.pose.yaw_deg = 0;
    config.pool.wall_reflection = 0;
    check(sonar::simulate_ping(config, 0).echoes.empty(),
          "absorbing wall produces no received energy");
    config.pool.wall_reflection = 0.8;
    config.settings.max_range_m = 4.99;
    check(sonar::simulate_ping(config, 0).echoes.empty(),
          "total roundtrip beyond 2Rmax is rejected");
    config.settings.max_range_m = 5.01;
    const auto within = sonar::simulate_ping(config, 0);
    check(within.echoes.size() == 1 && within.echoes[0].in_receive_window,
          "an arrival just inside the range window contributes to the profile");
}

void specular_sampling_and_timing() {
    auto config = receiver_fixture();
    config.settings.horizontal_rays = 3;
    config.settings.vertical_rays = 11;
    const auto odd = sonar::simulate_ping(config, 0);
    config.settings.vertical_rays = 12;
    const auto even = sonar::simulate_ping(config, 0);
    check(odd.echoes.size() == 1 && even.echoes.size() == 1,
          "direct specular capture must survive an even grid that misses the wall normal");
    check(odd.echoes[0].relative_intensity == even.echoes[0].relative_intensity,
          "direct specular energy is independent of the angular grid");

    config = receiver_fixture();
    config.settings.max_outward_hits = 3;
    for (const double radius : {0.025, 0.1}) {
        config.settings.receiver_radius_m = radius;
        const auto ping = sonar::simulate_ping(config, 0);
        const auto multi = std::find_if(ping.echoes.begin(), ping.echoes.end(),
                                        [](const auto &echo) { return echo.is_multipath(); });
        check(multi != ping.echoes.end() && multi->interaction_count == 3,
              "normal ray can return again after three wall contacts");
        near(multi->total_path_m, 30,
             "higher-order arrival uses closest approach, not sphere entry");
        near(multi->apparent_range_m, 15, "capture radius does not shorten the apparent range");
    }
}

void receiver_diffuse_routes() {
    auto config = receiver_fixture();
    config.pose.position_m.z = 0.4;
    config.settings.surface_roughness_m = 0.00015;
    config.settings.max_outward_hits = 2;
    const auto ping = sonar::simulate_ping(config, 0);
    const sonar::Echo *direct = nullptr;
    const sonar::Echo *via_floor = nullptr;
    for (const auto &echo : ping.echoes) {
        if (echo.return_kind == sonar::ReturnKind::DiffuseReceiver && echo.outward_hits == 1) {
            if (echo.path.size() == 3) {
                direct = &echo;
            }
            if (echo.path.size() == 4 && echo.path[2].surface_mask == (1U << 4)) {
                via_floor = &echo;
            }
        }
    }
    check(direct && via_floor,
          "one launched ping and scatter hit produce direct and reflected receiver connections");
    near(direct->total_path_m, 10, "direct diffuse receiver route");
    near(via_floor->total_path_m, 5 + std::sqrt(25 + 0.64),
         "image-source floor return has its own longer length");
    check(via_floor->return_start_vertex == 1 && via_floor->interaction_count == 2 &&
              via_floor->is_multipath(),
          "one outbound hit plus a return reflection is multipath");
    near(via_floor->path[2].position_m.x, 7.5, "floor return image-source contact x");
    near(via_floor->path[2].position_m.z, 0, "floor return contacts actual boundary");
    const auto in = via_floor->path[2].position_m - via_floor->path[1].position_m;
    const auto out = via_floor->path[3].position_m - via_floor->path[2].position_m;
    near(sonar::length(sonar::reflect(in * (1 / sonar::length(in)), {0, 0, 1}) -
                       out * (1 / sonar::length(out))),
         0, "image return obeys the specular reflection law");
    check(via_floor->outbound_path_m != via_floor->return_path_m,
          "return is not forced to retrace or have the outbound length");
    const double direct_energy = direct->relative_intensity;
    config.settings.surface_roughness_m = 0.0003;
    const auto rougher = sonar::simulate_ping(config, 0);
    check(std::any_of(rougher.echoes.begin(), rougher.echoes.end(),
                      [&](const auto &echo) {
                          return echo.return_kind == sonar::ReturnKind::DiffuseReceiver &&
                                 echo.path.size() == 3 && echo.relative_intensity > direct_energy;
                      }),
          "rougher terminal wall increases direct diffuse energy in the fixture");
    config.settings.max_outward_hits = 1;
    const auto limited = sonar::simulate_ping(config, 0);
    check(std::none_of(limited.echoes.begin(), limited.echoes.end(),
                       [](const auto &echo) { return echo.interaction_count > 1; }),
          "wall budget covers both outbound and return interactions");
    config.settings.max_outward_hits = 2;
    config.pose.position_m.z = 1.5;
    const auto narrow_rx = sonar::simulate_ping(config, 0);
    check(std::none_of(narrow_rx.echoes.begin(), narrow_rx.echoes.end(),
                       [](const auto &echo) {
                           return echo.return_kind == sonar::ReturnKind::DiffuseReceiver &&
                                  echo.outward_hits == 1 && echo.path.size() == 4 &&
                                  echo.path[2].surface_mask == (1U << 4);
                       }),
          "geometric floor connection outside the 25 degree receive fan is rejected");
    config.settings.return_reflections = 0;
    config.pose.position_m.z = 0.4;
    const auto no_return_wall = sonar::simulate_ping(config, 0);
    check(std::none_of(no_return_wall.echoes.begin(), no_return_wall.echoes.end(),
                       [](const auto &echo) {
                           return echo.return_kind == sonar::ReturnKind::DiffuseReceiver &&
                                  echo.path.size() > 3;
                       }),
          "return_reflections=0 disables image-source branches");
}

void receiver_path_invariants() {
    auto config = receiver_fixture();
    config.settings.horizontal_rays = 3;
    config.settings.vertical_rays = 11;
    config.settings.surface_roughness_m = 0.00015;
    config.settings.max_outward_hits = 4;
    for (unsigned angle = 0; angle < 400; ++angle) {
        const auto ping = sonar::simulate_ping(config, angle);
        for (const auto &echo : ping.echoes) {
            double measured = 0;
            for (std::size_t vertex = 1; vertex < echo.path.size(); ++vertex) {
                measured +=
                    sonar::length(echo.path[vertex].position_m - echo.path[vertex - 1].position_m);
                const auto point = echo.path[vertex].position_m;
                check(point.x >= -1e-9 && point.x <= config.pool.length_m + 1e-9 &&
                          point.y >= -1e-9 && point.y <= config.pool.width_m + 1e-9 &&
                          point.z >= -1e-9 && point.z <= config.pool.depth_m + 1e-9,
                      "received route vertices remain inside the pool");
            }
            near(measured, echo.total_path_m, "stored path length is the propagated route");
            near(echo.outbound_path_m + echo.return_path_m, echo.total_path_m,
                 "outbound and return lengths sum correctly");
            near(echo.travel_time_s * config.settings.sound_speed_m_s, echo.total_path_m,
                 "all received route times use actual length");
            check(echo.relative_intensity > 0 && std::isfinite(echo.relative_intensity) &&
                      echo.total_path_m <= 2 * config.settings.max_range_m &&
                      echo.interaction_count <= config.settings.max_outward_hits,
                  "new receiver mode stores only positive finite, bounded received routes");
            const double arrival_delta =
                std::remainder(echo.arrival_azimuth_deg - angle * 0.9, 360.0);
            check(std::abs(arrival_delta) <= 1 + 1e-9 &&
                      std::abs(echo.arrival_elevation_deg) <= 12.5 + 1e-9,
                  "received surface routes pass both receiver angular gates");
        }
    }
    std::istringstream input(
        "return_model=receiver_paths\nreceiver_radius_m=0.02\nreturn_reflections=1\n");
    const auto loaded = sonar::read_config(input);
    check(loaded.settings.return_model == sonar::ReturnModel::ReceiverPaths,
          "receiver model config is parsed");
    for (const char *text : {"return_model=unknown", "return_reflections=2", "receiver_radius_m=0",
                             "return_model=receiver_paths\nsonar_z_m=0.04"}) {
        rejects(
            [&] {
                std::istringstream invalid(text);
                sonar::read_config(invalid);
            },
            text);
    }
}

void mixed_solids() {
    const sonar::Pool pool;
    const sonar::ObstacleBox sphere{{4, 2, 1}, {6, 4, 3}, 0.65, sonar::ObstacleShape::Sphere};
    const sonar::ObstacleBox cylinder{{4, 2, 0.5}, {6, 4, 2.5}, 0.65, sonar::ObstacleShape::Cylinder};
    const auto sphere_hit = sonar::next_contact({1, 3.6, 2}, {1, 0, 0}, pool, {sphere});
    near(sphere_hit.distance_m, 3.2, "sphere intersection uses the rounded face");
    near(sphere_hit.curved_normal.x, -0.8, "sphere normal x at oblique incidence");
    near(sphere_hit.curved_normal.y, 0.6, "sphere normal y at oblique incidence");
    const auto cylinder_hit = sonar::next_contact({1, 3.6, 1.5}, {1, 0, 0}, pool, {cylinder});
    near(cylinder_hit.distance_m, 3.2, "cylinder intersection uses the rounded side");
    const auto cap = sonar::next_contact({5, 3, 2.8}, {0, 0, -1}, pool, {cylinder});
    near(cap.distance_m, 0.3, "cylinder cap distance");
    near(cap.curved_normal.z, 1.0, "cylinder cap outward normal");
    check(!sonar::obstacle_blocks_segment({sphere}, {1, 3.9, 2.9}, {8, 3.9, 2.9}),
          "a ray through a corner of the sphere bounds does not make a shadow");
    auto config = single_ray();
    config.obstacle_count = 4;
    config.varied_obstacles = 1;
    std::stringstream saved;
    sonar::write_config(saved, config);
    const auto restored = sonar::read_config(saved);
    const auto solids = sonar::obstacle_boxes(restored);
    check(solids.size() == 4 && solids[0].shape == sonar::ObstacleShape::Sphere &&
          solids[1].shape == sonar::ObstacleShape::Cylinder && solids[2].shape == sonar::ObstacleShape::Plate &&
          solids[3].shape == sonar::ObstacleShape::Box,
          "mixed layouts preserve the four shape types across configuration round trips");
    ++config.obstacle_seed;
    check(sonar::length(sonar::obstacle_boxes(config)[0].min_m - solids[0].min_m) > 1e-6,
          "changing the seed changes object dimensions");
    const double diagonal = std::sqrt(0.5);
    const sonar::ObstacleBox plate{{4.95, 1.5, 0.8}, {5.05, 3.5, 2.2}, 0.7,
                                  sonar::ObstacleShape::Plate, diagonal, diagonal, 0.0004};
    const auto angled = sonar::next_contact({1, 2.5, 1.5}, {1, 0, 0}, pool, {plate});
    near(angled.distance_m, 4 - 0.05 / diagonal, "rotated plate uses its actual face");
    const auto reflected = sonar::reflect({1, 0, 0}, angled.curved_normal);
    near(reflected.y, -1, "rotated plate steers the reflected ray off the incident axis");
    check(sonar::obstacle_blocks_segment({plate}, {4.5, 2.8, 1.5}, {4.5, 3.2, 1.5}),
          "rotated plate can block a short segment outside the unrotated bounds");
    auto smooth = angled;
    smooth.obstacle_roughness_m = 0;
    const auto rough = sonar::contact_surface_response(config.settings, angled, 0.8);
    const auto polished = sonar::contact_surface_response(config.settings, smooth, 0.8);
    check(rough.coherent_share < polished.coherent_share && rough.diffuse_return > polished.diffuse_return,
          "a rougher material transfers more of the reflected energy into diffuse return");
    config.obstacle_count = 30;
    config.varied_obstacles = 2;
    const auto material_mix = sonar::obstacle_boxes(config);
    check(material_mix.size() == 30 && std::all_of(material_mix.begin(), material_mix.end(),
              [](const auto &object) { return object.roughness_m > 0; }),
          "all thirty mixed-material objects have a surface model");
}

void pool_fixture_and_taper() {
    auto config = single_ray();
    config.settings.return_model = sonar::ReturnModel::ReceiverPaths;
    config.settings.max_outward_hits = 1;
    config.pose.position_m.z = 0.4;
    config.pool_fixture = 1;
    config.fixture_reflection = 0.25;

    std::stringstream serialized;
    sonar::write_config(serialized, config);
    const auto restored = sonar::read_config(serialized);
    check(restored.pool_fixture == 1 && restored.fixture_reflection == 0.25,
          "fixture settings survive a config round trip");

    const auto specular = [](const sonar::Ping &ping) {
        const auto echo = std::find_if(ping.echoes.begin(), ping.echoes.end(), [](const auto &entry) {
            return entry.return_kind == sonar::ReturnKind::SpecularReceiver;
        });
        check(echo != ping.echoes.end(), "expected a normal-incidence return");
        return *echo;
    };
    const auto steps = specular(sonar::simulate_ping(config, 200));
    near(steps.apparent_range_m, 4.30, "second stair riser shadows the end wall");
    check(steps.path[1].obstacle_id == 2 && sonar::obstacle_boxes(config).empty(),
          "stair riser appears in acoustic paths outside the scored test obstacles");
    config.fixture_reflection = 0.50;
    near(specular(sonar::simulate_ping(config, 200)).relative_intensity / steps.relative_intensity,
         2.0, "fixture reflection scales the received echo");

    config.pool_fixture = 0;
    const double uniform_center = specular(sonar::simulate_ping(config, 200)).relative_intensity;
    const double uniform_offset = specular(sonar::simulate_ping(config, 201)).relative_intensity;
    near(uniform_offset / uniform_center, 1.0, "uniform beam has constant gain inside the fan");

    config.settings.beam_taper = 1;
    const double center = specular(sonar::simulate_ping(config, 200)).relative_intensity;
    const double offset = specular(sonar::simulate_ping(config, 201)).relative_intensity;
    const double gain = sonar::beam_gain(config.settings, 0.9, 0);
    near(sonar::beam_gain(config.settings, 1, 0), 0.5, "nominal edge is half power");
    near(sonar::beam_gain(config.settings, 2, 0), 0.0, "beam vanishes at the outer edge");
    near(offset / center, gain * gain, "specular return applies both TX and RX taper");
}

void robosub_layouts() {
    using Part = sonar::CoursePart;
    for (unsigned layout : {sonar::robosub_2026_layout, sonar::robosub_2026_finals}) {
        sonar::Config config;
        sonar::select_robosub_course(config, layout);
        sonar::validate(config);
        const auto &course = sonar::robosub_course(layout);
        const auto boxes = sonar::scene_boxes(config);
        const bool practice = layout == sonar::robosub_2026_layout;
        auto variant = config;
        variant.course_seed = 1;
        const auto &shifted = sonar::robosub_course(layout, variant.course_seed);
        const auto shift = shifted.stations.front().position - course.stations.front().position;
        const auto moved = sonar::scene_boxes(variant).front().min_m - boxes.front().min_m;
        check(std::hypot(shift.x,shift.y) > 0 && std::hypot(shift.x,shift.y) <= 0.20 &&
              std::hypot(moved.x-shift.x,moved.y-shift.y)<1e-9,
              "course variation moves the gate geometry with its scoring centre");
        const int gates = practice ? 5 : 3;
        check(boxes.size() == course.parts.size() && boxes.size() == config.obstacle_count,
              "all RoboSub solids enter the acoustic scene with a map category");
        const auto count = [&](Part part) { return std::count(course.parts.begin(), course.parts.end(), part); };
        check(count(Part::Path) == 2 * gates * 5 && count(Part::SlalomRed) == 3 * gates &&
              count(Part::SlalomWhite) == 6 * gates && count(Part::Pinger) == 6,
              "each course has the handbook marker, slalom and pinger counts");
        for (const auto &box : boxes) {
            const auto center = (box.max_m + box.min_m) * 0.5;
            const auto half = box.max_m - center;
            for (double sx : {-1.0, 1.0}) {
                for (double sy : {-1.0, 1.0}) {
                    const auto corner = center + sonar::rotate_obstacle_offset(box, {sx * half.x, sy * half.y, 0});
                    check(corner.x > 0 && corner.x < config.pool.length_m && corner.y > 0 &&
                          corner.y < config.pool.width_m && box.min_m.z >= -1e-10 &&
                          box.max_m.z <= config.pool.depth_m, "RoboSub geometry fits in the pool");
                }
            }
        }
        const auto blocked = [&](double x, double y, double z) {
            return sonar::obstacle_blocks_segment(boxes, {x, y + 0.1, z}, {x, y - 0.1, z});
        };
        check(blocked(19.8, 18.85, 1.7) == practice && !blocked(19.8, 18.85, 1.0),
              "B1 divider is above an open passage and removed in finals");
        check(!blocked(9.8, 6, 0.91) && blocked(10, 6, 0.91),
              "rays pass through apertures and hit the surrounding panel");
        std::stringstream data;
        sonar::write_config(data, config);
        const auto restored = sonar::read_config(data);
        check(restored.varied_obstacles == layout && restored.obstacle_count == config.obstacle_count,
              "both competition scenes survive a saved configuration round trip");
    }
}

} // namespace

int main() {
    const std::vector<std::pair<const char *, std::function<void()>>> tests{
        {"normal wall and multipath", normal_wall_and_multipath},
        {"oblique reflection", oblique_reflection},
        {"range and blind zone", range_and_blind_zone},
        {"vertical fan and orientation", vertical_fan_and_orientation},
        {"corner and closed paths", corner_and_closed_paths},
        {"coefficient boundaries", coefficient_boundaries},
        {"invalid config and parser", invalid_config_and_parser},
        {"receiver effects", receiver_effects},
        {"receiver limits and edges", receiver_limits_and_edges},
        {"vehicle and water layer", hull_and_layer},
        {"roughness surface model", roughness_surface_model},
        {"volume scattering", volume_scattering},
        {"uniform water backscatter", uniform_water_backscatter},
        {"obstacle echo and shadow", obstacle_echo_and_shadow},
        {"pool fixture and beam taper", pool_fixture_and_taper},
        {"mixed solid intersections", mixed_solids},
        {"RoboSub competition layouts", robosub_layouts},
        {"water current advects scattering", water_current_advects_scattering},
        {"receiver specular geometry", receiver_specular_geometry},
        {"specular sampling and timing", specular_sampling_and_timing},
        {"receiver diffuse routes", receiver_diffuse_routes},
        {"receiver path invariants", receiver_path_invariants},
    };
    unsigned failures = 0;
    for (const auto &[name, test] : tests) {
        try {
            test();
            std::cout << "PASS: " << name << '\n';
        } catch (const std::exception &error) {
            ++failures;
            std::cerr << "FAIL: " << name << ": " << error.what() << '\n';
        }
    }
    return failures == 0 ? 0 : 1;
}
