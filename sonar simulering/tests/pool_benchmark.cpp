#include "pool_coordinates.hpp"
#include "sonar/io.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <iomanip>
#include <iostream>
#include <string_view>
#include <vector>

namespace {

constexpr double radians = 3.14159265358979323846 / 180;

viewer::ScanProfiles acquire_scan(const sonar::Config &config) {
    viewer::ScanProfiles scan;
    for (unsigned angle = 0; angle < scan.size(); ++angle) {
        scan[angle] = sonar::simulate_ping(config, angle).profile;
    }
    return scan;
}

void compare_object_detectors(const char *name, const sonar::Config &config) {
    const auto scan = acquire_scan(config);
    const auto obstacles = sonar::obstacle_boxes(config);
    viewer::InferenceOptions options;
    options.pool_size_m = {config.pool.length_m, config.pool.width_m};
    options.pulse_width_m = config.settings.sound_speed_m_s * config.settings.transmit_duration_us * 0.5e-6;
    const double yaw = config.pose.yaw_deg * radians;
    constexpr double match_margin_m = 0.30;
    for (const auto mode : {viewer::ObjectEvidence::Combined, viewer::ObjectEvidence::All}) {
        options.object_evidence = mode;
        const auto estimate = viewer::infer_pool(scan, options);
        std::vector<bool> hit(obstacles.size());
        unsigned detected = 0, duplicate = 0, unmatched = 0;
        for (const auto &object : estimate.objects) {
            const auto [x, y] = object.center_xy_m;
            const double px = config.pose.position_m.x + x * std::cos(yaw) - y * std::sin(yaw);
            const double py = config.pose.position_m.y + x * std::sin(yaw) + y * std::cos(yaw);
            double best_gap = match_margin_m;
            std::size_t best = obstacles.size();
            for (std::size_t i = 0; i < obstacles.size(); ++i) {
                const double gap = sonar::obstacle_footprint_gap_m(obstacles[i], px, py);
                if (gap < best_gap) {
                    best_gap = gap;
                    best = i;
                }
            }
            if (best == obstacles.size()) {
                ++unmatched;
            } else if (hit[best]) {
                ++duplicate;
            } else {
                hit[best] = true;
                ++detected;
            }
        }
        const auto mode_label = mode == viewer::ObjectEvidence::Combined ? "Echo+Shadow" : "All";
        std::cout << name << ',' << config.obstacle_seed << ',' << mode_label << ','
                  << obstacles.size() << ',' << detected << ',' << duplicate << ',' << unmatched << ','
                  << estimate.walls.size() << '\n';
    }
}

void run_detection_cases(sonar::Config config) {
    std::cout << "case,seed,methods,objects,detected,duplicates,unmatched,walls\n";
    config.moving_obstacle_count = 0;
    config.pool_fixture = 0;
    config.obstacle_count = 0;
    compare_object_detectors("empty", config);
    config.obstacle_count = 3;
    config.varied_obstacles = 0;
    compare_object_detectors("fixed_three", config);
    config.obstacle_count = 4;
    config.varied_obstacles = 1;
    compare_object_detectors("mixed_four", config);
    ++config.obstacle_seed;
    compare_object_detectors("mixed_four", config);
}

void run_case(const char *name, const sonar::Config &config, bool balanced_only = false,
              bool known_size = false) {
    const auto &s = config.settings;
    const auto &p = config.pose;
    const auto scan = acquire_scan(config);
    const double yaw = p.yaw_deg * radians;
    const double dx = config.pool.length_m / 2 - p.position_m.x;
    const double dy = config.pool.width_m / 2 - p.position_m.y;
    // All benchmark poses are level. Rotate the true centre into sonar-local coordinates.
    const double true_x = dx * std::cos(yaw) + dy * std::sin(yaw);
    const double true_y = -dx * std::sin(yaw) + dy * std::cos(yaw);
    constexpr viewer::FilterStrength strengths[]{viewer::FilterStrength::Relaxed,
                                                 viewer::FilterStrength::Balanced,
                                                 viewer::FilterStrength::Strict};
    constexpr const char *labels[]{"Relaxed", "Balanced", "Strict"};
    for (std::size_t i = balanced_only ? 1 : 0; i < (balanced_only ? 2U : 3U); ++i) {
        viewer::InferenceOptions options;
        options.set_strength(strengths[i]);
        options.pulse_width_m = s.sound_speed_m_s * s.transmit_duration_us * 0.5e-6;
        if (known_size) {
            options.pool_size_m = {config.pool.length_m, config.pool.width_m};
        }
        const auto estimate = viewer::infer_pool(scan, options);
        const auto coordinates = viewer::pool_coordinates(estimate);
        std::cout << name << ',' << labels[i] << ',' << config.pool.length_m << ','
                  << config.pool.width_m << ',' << config.pool.depth_m << ',' << p.position_m.x
                  << ',' << p.position_m.y << ',' << p.position_m.z << ',' << p.yaw_deg << ','
                  << s.water_current_x_m_s << ',' << s.water_current_y_m_s << ',' << s.water_time_s
                  << ',' << s.water_backscatter_per_m << ',' << s.volume_scatterers << ','
                  << s.volume_strength << ',' << s.volume_seed << ',' << s.surface_roughness_m
                  << ',' << s.max_range_m << ',' << s.range_samples << ',' << s.transmit_duration_us
                  << ',' << s.max_outward_hits << ',' << s.return_reflections << ','
                  << estimate.walls.size() << ','
                  << (coordinates.axes[0] ? 1 : 0) + (coordinates.axes[1] ? 1 : 0) << ',' << true_x
                  << ',' << true_y << ',';
        if (coordinates.center_xy_m) {
            const auto [x, y] = *coordinates.center_xy_m;
            std::cout << x << ',' << y << ',' << std::hypot(x - true_x, y - true_y);
        } else {
            std::cout << ",,";
        }
        std::cout << '\n';
    }
}

void measure_objects(const char *name, const sonar::Config &config) {
    viewer::InferenceOptions options;
    options.set_strength(viewer::FilterStrength::Balanced);
    options.pool_size_m = {config.pool.length_m, config.pool.width_m};
    options.object_evidence = viewer::ObjectEvidence::All;
    options.pulse_width_m = config.settings.sound_speed_m_s * config.settings.transmit_duration_us * 0.5e-6;
    const auto estimate = viewer::infer_pool(acquire_scan(config), options);
    const auto coordinates = viewer::pool_coordinates(estimate);
    const auto truth = sonar::obstacle_boxes(config);
    const auto p = config.pose.position_m;
    const double yaw = config.pose.yaw_deg * radians;
    const double c = std::cos(yaw), s = std::sin(yaw);
    // Each footprint can earn one hit. Score the closest centre among duplicate candidates.
    std::vector<double> errors(truth.size(), -1);
    unsigned duplicates = 0, unrelated = 0;
    for (const auto &object : estimate.objects) {
        const auto [x, y] = object.center_xy_m;
        const double px = p.x + x * c - y * s, py = p.y + x * s + y * c;
        double best_gap = 0.50;
        auto best = truth.size();
        for (std::size_t i = 0; i < truth.size(); ++i) {
            const double gap = sonar::obstacle_footprint_gap_m(truth[i], px, py);
            if (gap < best_gap) {
                best = i;
                best_gap = gap;
            }
        }
        if (best == truth.size()) {
            ++unrelated;
            continue;
        }
        const auto centre = (truth[best].min_m + truth[best].max_m) * 0.5;
        const double error = std::hypot(px - centre.x, py - centre.y);
        if (errors[best] >= 0) {
            ++duplicates;
            errors[best] = std::min(error, errors[best]);
        } else {
            errors[best] = error;
        }
    }
    unsigned hits = 0, close = 0;
    double sum = 0;
    for (double error : errors) {
        if (error >= 0) {
            ++hits;
            close += error <= 0.5;
            sum += error;
        }
    }
    constexpr const char *models[]{"fixed", "classic", "materials"};
    std::cout << name << ',' << models[config.varied_obstacles] << ',' << config.obstacle_seed
              << ',' << p.x << ',' << p.y << ',' << p.z << ',' << config.pose.yaw_deg << ','
              << truth.size() << ',' << hits << ',' << close << ',' << duplicates << ',' << unrelated << ',';
    if (hits) {
        std::cout << sum / hits;
    }
    std::cout << ',' << estimate.walls.size() << ',';
    if (coordinates.center_xy_m) {
        const auto [x, y] = *coordinates.center_xy_m;
        std::cout << std::hypot(p.x + x * c - y * s - config.pool.length_m / 2,
                                p.y + x * s + y * c - config.pool.width_m / 2);
    }
    std::cout << '\n';
}

template <typename Evaluate>
void run_normal_cases(const sonar::Config &base, Evaluate evaluate) {
    const auto run = [&](const char *name, sonar::Vec3 position, double yaw, auto change) {
        auto config = base;
        config.pose.position_m = position;
        config.pose.yaw_deg = yaw;
        change(config.settings);
        evaluate(name, config);
    };
    const auto standard = [](auto &) {};
    const auto gentle = [](auto &s) {
        s.water_current_x_m_s = .03;
        s.water_current_y_m_s = .01;
        s.water_time_s = 60;
    };
    const auto weak_particles = [](auto &s) {
        s.volume_scatterers = 128;
        s.volume_strength = .0005;
    };
    run("centre", {25, 12.5, 1.5}, 0, standard);
    run("off_centre", {10, 7.5, 1.5}, 17, standard);
    run("near_corner", {2, 2, 1.5}, 37, standard);
    run("along_wall", {28, 1.5, 1.4}, 82, standard);
    run("mid_pool_shallower", {32, 16, 2.2}, 125, standard);
    run("lower_in_water", {13, 17, 0.8}, 24, standard);
    run("gentle_flow_60s", {10, 7.5, 1.5}, 17, gentle);
    run("gentle_flow_180s", {10, 7.5, 1.5}, 17, [&](auto &s) {
        gentle(s);
        s.water_time_s = 180;
    });
    run("low_particle_clutter", {10, 7.5, 1.5}, 17, weak_particles);
    run("smoother_wall", {10, 7.5, 1.5}, 17, [](auto &s) { s.surface_roughness_m = .000075; });
    run("rougher_wall", {10, 7.5, 1.5}, 17, [](auto &s) { s.surface_roughness_m = .00035; });
    run("gentle_flow_and_weak_clutter", {35, 6, 1.3}, 55, [&](auto &s) {
        gentle(s);
        weak_particles(s);
        s.volume_seed = 7;
        s.water_backscatter_per_m *= 3;
        s.surface_roughness_m = .00025;
        s.transmit_duration_us = 80;
    });
}

void run_obstacle_cases(sonar::Config config, unsigned count, bool known_size) {
    config.pose.position_m = {25, 12.5, 1.5};
    config.pose.yaw_deg = 0;
    config.obstacle_count = 0;
    run_case("centre_clear", config, true, known_size);
    config.obstacle_count = count;
    run_case(count == 3 ? "centre_three_boxes" : "centre_six_boxes", config, true, known_size);
    config.pose.position_m = {10, 12.5, 1.5};
    config.pose.yaw_deg = 17;
    config.obstacle_count = 0;
    run_case("behind_box_clear", config, true, known_size);
    config.obstacle_count = count;
    run_case(count == 3 ? "behind_box_three_boxes" : "behind_box_six_boxes", config, true, known_size);
    config.pose.position_m = {2, 2, 1.5};
    config.pose.yaw_deg = 37;
    config.obstacle_count = 0;
    run_case("corner_clear", config, true, known_size);
    config.obstacle_count = count;
    run_case(count == 3 ? "corner_three_boxes" : "corner_six_boxes", config, true, known_size);
}

} // namespace

int main(int argc, char **argv) {
    try {
        const bool known_size = argc > 2 && std::string_view(argv[argc - 1]) == "--known-size";
        if (known_size) {
            --argc;
        }
        const bool normal = argc == 3 && std::string_view(argv[2]) == "--balanced-normal";
        const bool obstacles = argc == 3 && std::string_view(argv[2]) == "--balanced-obstacles";
        const bool six_boxes = argc == 3 && std::string_view(argv[2]) == "--balanced-six-obstacles";
        const bool detection = argc == 3 && std::string_view(argv[2]) == "--compare-object-detection";
        const bool mixed = argc == 3 && std::string_view(argv[2]) == "--mixed";
        if (argc != 2 && !normal && !obstacles && !six_boxes && !detection && !mixed) {
            std::cerr << "Usage: sonar_pool_benchmark examples/pool.cfg "
                         "[--balanced-normal|--balanced-obstacles|--balanced-six-obstacles|"
                         "--compare-object-detection|--mixed] [--known-size]\n";
            return 1;
        }
        auto base = sonar::read_config(argv[1]);
        if (base.pose.pitch_deg != 0 || base.pose.roll_deg != 0) {
            std::cerr << "Benchmark requires a level base pose\n";
            return 1;
        }
        if (mixed) {
            std::cout << std::setprecision(9)
                      << "case,model,seed,x_m,y_m,z_m,yaw_deg,objects,hits,within_50cm,duplicates,"
                         "unrelated,mean_object_error_m,walls,pose_error_m\n";
            base.moving_obstacle_count = 0;
            base.pool_fixture = 0;
            for (unsigned model : {0U, 1U, 2U}) {
                base.varied_obstacles = model;
                for (unsigned count : {6U, 15U, 30U}) {
                    if (model != 2 && count != 6) continue;
                    base.obstacle_count = count;
                    for (unsigned seed : {45U, 7U, 42U}) {
                        base.obstacle_seed = seed;
                        run_normal_cases(base, [](const char *name, sonar::Config config) {
                            // The normal shallow pose intersects fixed box two.
                            if (std::string_view(name) == "mid_pool_shallower") {
                                config.pose.position_m.x = 34;
                            }
                            measure_objects(name, config);
                        });
                        if (!model) break; // Static fixed boxes ignore the seed.
                    }
                }
            }
            return 0;
        }
        if (detection) {
            run_detection_cases(base);
            return 0;
        }
        std::cout
            << std::setprecision(9)
            << "case,filter,length_m,width_m,depth_m,x_m,y_m,z_m,yaw_deg,current_x_m_s,"
               "current_y_m_s,time_s,water_backscatter_per_m,particles,particle_strength,seed,"
               "roughness_m,range_m,bins,pulse_us,max_contacts,return_reflections,walls,"
               "observed_axes,true_center_x_m,true_center_y_m,estimated_center_x_m,"
               "estimated_center_y_m,error_m\n";
        if (normal) {
            run_normal_cases(base, [&](const char *name, const sonar::Config &config) {
                run_case(name, config, true, known_size);
            });
            return 0;
        }
        if (obstacles || six_boxes) {
            run_obstacle_cases(base, six_boxes ? 6U : 3U, known_size);
            return 0;
        }
        run_case("center", base, false, known_size);
        base.pose.position_m = {10, 7.5, 1.5};
        run_case("off_center", base, false, known_size);
        const auto vary = [&](const char *name, auto change) {
            auto config = base;
            change(config);
            run_case(name, config, false, known_size);
        };
        vary("off_center_rotated", [](auto &c) { c.pose.yaw_deg = 17; });
        vary("near_corner", [](auto &c) {
            c.pose.position_m = {2, 2, 1.5};
            c.pose.yaw_deg = 37;
        });
        vary("near_floor", [](auto &c) { c.pose.position_m.z = 0.4; });
        vary("small_pool", [](auto &c) {
            c.pool.length_m = 10;
            c.pool.width_m = 5;
            c.pose.position_m = {2, 1.5, 1.5};
            c.settings.max_range_m = 20;
        });
        const auto gentle = [](auto &s) {
            s.water_current_x_m_s = .03;
            s.water_current_y_m_s = .01;
        };
        vary("gentle_flow_t0", [&](auto &c) { gentle(c.settings); });
        vary("gentle_flow_t60", [&](auto &c) {
            gentle(c.settings);
            c.settings.water_time_s = 60;
        });
        vary("gentle_flow_t180", [&](auto &c) {
            gentle(c.settings);
            c.settings.water_time_s = 180;
        });
        vary("reverse_flow_t60", [](auto &c) {
            c.settings.water_current_x_m_s = -.10;
            c.settings.water_current_y_m_s = .04;
            c.settings.water_time_s = 60;
        });
        vary("water_background_x100", [](auto &c) { c.settings.water_backscatter_per_m *= 100; });
        const auto particles = [](auto &s) {
            s.volume_scatterers = 1024;
            s.volume_strength = .005;
        };
        vary("sparse_weak_particles", [](auto &c) {
            c.settings.volume_scatterers = 128;
            c.settings.volume_strength = .0005;
        });
        vary("particle_stress_seed42", [&](auto &c) { particles(c.settings); });
        vary("particle_stress_seed7", [&](auto &c) {
            particles(c.settings);
            c.settings.volume_seed = 7;
        });
        vary("particle_drift_t60", [&](auto &c) {
            particles(c.settings);
            gentle(c.settings);
            c.settings.water_time_s = 60;
        });
        vary("smooth_walls", [](auto &c) { c.settings.surface_roughness_m = 0; });
        vary("rough_walls_0p5mm", [](auto &c) { c.settings.surface_roughness_m = .0005; });
        vary("rough_walls_2mm", [](auto &c) { c.settings.surface_roughness_m = .002; });
        vary("single_contact", [](auto &c) { c.settings.max_outward_hits = 1; });
        vary("long_pulse", [](auto &c) { c.settings.transmit_duration_us = 500; });
        vary("coarse_range_bins", [](auto &c) { c.settings.range_samples = 300; });
        vary("far_wall_out_of_range", [](auto &c) { c.settings.max_range_m = 30; });
        vary("combined_stress", [&](auto &c) {
            particles(c.settings);
            gentle(c.settings);
            c.settings.water_time_s = 120;
            c.settings.surface_roughness_m = .0005;
            c.settings.range_samples = 600;
            c.settings.transmit_duration_us = 200;
            c.pose.yaw_deg = 17;
        });
        return 0;
    } catch (const std::exception &failure) {
        std::cerr << failure.what() << '\n';
        return 1;
    }
}
