#include "pool_coordinates.hpp"
#include "sonar/io.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <future>
#include <iomanip>
#include <iostream>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;
using Ms = std::chrono::duration<double, std::milli>;

struct Case {
    unsigned span_grad, step, workers;
    std::vector<viewer::ObjectTrack> tracks;
};

viewer::InferenceOptions options(const sonar::Config &config, unsigned step) {
    viewer::InferenceOptions opts;
    opts.set_strength(viewer::FilterStrength::Balanced);
    opts.object_evidence = viewer::ObjectEvidence::All;
    opts.pool_size_m = {config.pool.length_m, config.pool.width_m};
    opts.minimum_range_m = sonar::minimum_range_m;
    opts.pulse_width_m = config.settings.sound_speed_m_s * config.settings.transmit_duration_us * 0.5e-6;
    // Match the viewer's sparse calibration thresholds.
    if (step > 1) {
        opts.minimum_support_angles = std::max({8U, opts.minimum_consecutive_angles,
            (opts.minimum_support_angles + step - 1) / step});
        opts.maximum_gap_angles += step - 1;
    }
    return opts;
}

void measure(const sonar::Config &config, Case &trial, unsigned repeat) {
    const auto count = trial.span_grad / trial.step;
    const auto opts = options(config, trial.step);
    const auto start = Clock::now();
    viewer::ScanProfiles scan;
    const auto trace = [&](unsigned worker) {
        for (unsigned i = worker; i < count; i += trial.workers) {
            const auto heading = (400 - i * trial.step) % 400;
            scan[heading] = sonar::simulate_ping(config, heading).profile;
        }
    };
    std::vector<std::future<void>> jobs;
    for (unsigned w = 1; w < trial.workers; ++w)
        jobs.push_back(std::async(std::launch::async, trace, w));
    trace(0);
    for (auto &job : jobs) job.get();
    const auto received = Clock::now();

    viewer::InferenceTiming timing;
    const auto fit = viewer::infer_pool(scan, opts, &timing);
    const auto coordinates = viewer::pool_coordinates(fit);
    const auto located = Clock::now();
    // Fixed orientation. Skip registration when the current scan lacks a two-axis fix.
    const auto centre = coordinates.center_xy_m.value_or(viewer::PointXY{});
    std::vector<viewer::TrackObservation> observations;
    if (coordinates.center_xy_m) {
        for (const auto &object : fit.objects) {
            observations.emplace_back(viewer::PointXY{object.center_xy_m[0] - centre[0],
                                                       object.center_xy_m[1] - centre[1]},
                                      object.shadow_supported && !object.echo_supported);
        }
    }
    viewer::update_object_tracks(trial.tracks, observations, {-centre[0], -centre[1]},
                                 coordinates.center_xy_m.has_value(), config.settings.max_range_m);
    const auto done = Clock::now();
    if (!repeat) return;
    const double analysis = Ms(done - received).count();
    const double wall = Ms(located - received).count() - timing.shared_ms - timing.objects_ms;
    std::cout << repeat << ',' << trial.span_grad * 0.9 << ',' << trial.step * 0.9 << ','
              << count << ',' << trial.workers << ',' << Ms(received - start).count() << ','
              << timing.shared_ms << ',' << wall << ',' << timing.objects_ms << ','
              << Ms(done - located).count() << ',' << analysis << ',' << Ms(done - start).count()
              << ',' << fit.walls.size() << ',' << coordinates.center_xy_m.has_value()
              << ',' << fit.objects.size() << '\n';
}

// Sliding window over a continuously rotating head. Both fits see exactly the
// same received data and biased relative motion, never the scoring coordinates.
void rolling_updates(const sonar::Config &config, unsigned span, unsigned step) {
    viewer::ScanProfiles scan;
    viewer::HeadingPoses poses{};
    std::array<double,400> measured_x{};
    auto opts = options(config, step);
    opts.heading_poses = &poses;
    std::optional<viewer::WallPrediction> prior;
    std::optional<viewer::PointXY> predicted;
    const unsigned count = span / step;
    constexpr unsigned batch = 20;
    double previous = 0;
    for (unsigned i = 0; i < count + 25 * batch; ++i) {
        auto at = config;
        const unsigned heading = i * step % 400;
        const double dx = 0.48 * std::sin(0.013 * i);
        at.pose.position_m.x += dx;
        const double odometry = dx * 1.03;
        if (i >= count) scan[(i - count) * step % 400].clear();
        scan[heading] = sonar::simulate_ping(at, heading).profile;
        measured_x[heading] = odometry;
        if (i + 1 < count || (i + 1 - count) % batch) continue;
        for (unsigned h = 0; h < scan.size(); ++h)
            poses[h].origin[0] = measured_x[h] - odometry;
        if (prior) prior->center[0] -= odometry - previous;
        if (predicted) (*predicted)[0] -= odometry - previous;
        previous = odometry;
        const unsigned pass = (i + 1 - count) / batch;
        const auto full = [&] {
            opts.prediction.reset();
            const auto start = Clock::now();
            const auto fit = viewer::infer_pool(scan, opts);
            const auto pos = viewer::pool_coordinates(fit).center_xy_m;
            const double ms = Ms(Clock::now() - start).count();
            return std::make_pair(pos, ms);
        };
        const auto incremental = [&] {
            opts.prediction = prior;
            const auto start = Clock::now();
            const auto fit = viewer::infer_pool(scan, opts);
            const auto pos = viewer::pool_coordinates(fit).center_xy_m;
            const double ms = Ms(Clock::now() - start).count();
            const bool accepted = pos && (!predicted || viewer::consistent_position(fit, *pos, *predicted));
            prior.reset();
            if (accepted) {
                predicted = pos;
                const auto &wall = fit.walls.front();
                prior = viewer::WallPrediction{std::atan2(wall.normal_y,wall.normal_x), *pos};
            }
            return std::make_tuple(pos, ms, fit.incremental, accepted);
        };
        const auto before = pass % 2 ? full() : decltype(full()){};
        const auto [updated, local_ms, used, accepted] = incremental();
        const auto [reference, full_ms] = pass % 2 ? before : full();
        if (!pass) continue;
        const auto error = [&](const auto &p) {
            if (p) std::cout << 100 * std::hypot((*p)[0] + at.pose.position_m.x - config.pool.length_m/2,
                                                (*p)[1] + at.pose.position_m.y - config.pool.width_m/2);
        };
        std::cout << span*0.9 << ',' << count << ',' << pass << ',' << heading << ','
                  << full_ms << ',' << local_ms << ',' << used << ',';
        error(reference);
        std::cout << ',';
        error(updated);
        std::cout << ',' << accepted << '\n';
    }
}

// Straight 36 m mission, four stationary fixes and twelve moving windows.
// The two ping budgets finish at the same poses and use the same ping period.
struct MissionState {
    std::optional<viewer::WallPrediction> prior;
    std::optional<viewer::PointXY> center;
    std::optional<viewer::PointXY> stop_center;
};

double lane(sonar::Config config, bool upper) {
    for (unsigned offset = 0; offset < 100; ++offset) {
        const double y = (upper ? 19.0 : 5.6) + (offset % 2 ? 1 : -1) * 0.05 * offset;
        config.pose.position_m.y = y;
        bool free = true;
        for (unsigned i = 0; i <= 360; ++i) {
            config.pose.position_m.x = 7 + 0.1 * i;
            try { sonar::validate(config); }
            catch (const std::invalid_argument &) { free = false; break; }
        }
        if (free) return y;
    }
    throw std::runtime_error("No clear mission lane");
}

viewer::PointXY odometry(double dx) {
    constexpr double angle = 0.25 * 3.141592653589793 / 180;
    return {dx * 1.005 * std::cos(angle), dx * 1.005 * std::sin(angle)};
}

void mission_scan(const sonar::Config &cfg, unsigned step, bool stop, double dx, double distance,
                  unsigned sequence, std::array<MissionState, 2> &states) {
    viewer::ScanProfiles scan;
    viewer::HeadingPoses poses{};
    const unsigned n = 400 / step;
    std::vector<std::future<void>> jobs;
    for (unsigned worker = 0; worker < 8; ++worker) {
        jobs.push_back(std::async(std::launch::async, [&,worker] {
            for (unsigned back = worker; back < n; back += 8) {
                const auto h = (400 - back * step) % 400;
                auto ping = cfg;
                const double offset = -dx * back / 400;
                ping.pose.position_m.x += offset;
                poses[h].origin = odometry(offset);
                scan[h] = sonar::simulate_ping(ping, h).profile;
            }
        }));
    }
    for (auto &job : jobs) job.get();
    const auto motion = odometry(dx);
    const auto targets = sonar::obstacle_boxes(cfg);
    for (unsigned mode = 0; mode < 2; ++mode) {
        auto &state = states[mode];
        auto opts = options(cfg, step);
        opts.heading_poses = &poses;
        for (auto *p : {&state.center, &state.stop_center}) {
            if (*p) for (unsigned k = 0; k < 2; ++k) (**p)[k] -= motion[k];
        }
        if (mode == 0 && state.prior && state.center) {
            opts.prediction = state.prior;
            opts.prediction->center = *state.center;
        }
        const auto fit = viewer::infer_pool(scan, opts);
        const auto center = viewer::pool_coordinates(fit).center_xy_m;
        const bool ok = center && (!state.center || viewer::consistent_position(fit,*center,*state.center));
        const bool stop_ok = stop && center && (!state.stop_center ||
            viewer::consistent_position(fit,*center,*state.stop_center));
        if (stop_ok) state.stop_center = center;
        state.prior.reset();
        if (ok) {
            state.center = center;
            const auto &wall = fit.walls.front();
            state.prior = viewer::WallPrediction{std::atan2(wall.normal_y,wall.normal_x), *center};
        }
        const auto tx = cfg.pose.position_m;
        std::cout << cfg.obstacle_seed << ',' << targets.size() << ',' << sequence << ',' << distance
                  << ',' << tx.x << ',' << tx.y << ',' << stop << ',' << n << ',' << (mode == 0)
                  << ',' << fit.incremental << ',' << ok << ',' << stop_ok << ',';
        const auto error = [&](const std::optional<viewer::PointXY> &p) {
            if (p) std::cout << 100 * std::hypot((*p)[0] + tx.x - cfg.pool.length_m/2,
                                                (*p)[1] + tx.y - cfg.pool.width_m/2);
            std::cout << ',';
        };
        error(center);
        error(state.center);
        error(state.stop_center);
        // Independent single-scan score, with true pose used only for evaluation.
        std::vector<std::tuple<double,double,unsigned,unsigned>> pairs;
        for (unsigned i = 0; i < fit.objects.size(); ++i) {
            const auto p = fit.objects[i].center_xy_m;
            for (unsigned j = 0; j < targets.size(); ++j) {
                const auto &box = targets[j];
                const double gap = sonar::obstacle_footprint_gap_m(box,tx.x+p[0],tx.y+p[1]);
                if (gap > 1) continue;
                const auto c = (box.min_m + box.max_m)*0.5;
                pairs.emplace_back(gap, std::hypot(tx.x+p[0]-c.x,tx.y+p[1]-c.y),i,j);
            }
        }
        std::sort(pairs.begin(),pairs.end());
        std::vector<bool> used(fit.objects.size()), matched(targets.size());
        unsigned hits = 0, tight = 0, mask = 0;
        double sum = 0;
        for (const auto &[gap,err,i,j] : pairs) {
            if (used[i] || matched[j]) continue;
            used[i] = matched[j] = true;
            ++hits;
            if (gap <= 0.30) { ++tight; mask |= 1U << j; }
            sum += err;
        }
        std::cout << fit.objects.size() << ',' << hits << ',' << tight << ',' << sum*100 << ',' << mask << '\n';
    }
}

void missions(sonar::Config cfg) {
    if (cfg.pose.yaw_deg || cfg.pose.pitch_deg || cfg.pose.roll_deg ||
        cfg.pool.length_m != 50 || cfg.pool.width_m != 25)
        throw std::invalid_argument("Use the level 50 x 25 m timing fixture");
    std::cout << "seed,targets,sequence,metres,x,y,stationary,pings,incremental,used_local,"
                 "accepted,stop_accepted,raw_cm,nav_cm,stop_nav_cm,candidates,hits,tight_hits,sum_cm,tight_mask\n";
    for (unsigned objects : {6U,20U}) for (unsigned seed : {42U,45U,73U,98U}) {
        cfg.obstacle_count = objects;
        cfg.obstacle_seed = seed;
        cfg.pose.position_m.y = lane(cfg, seed % 2 != 0);
        const double sign = seed >= 70 ? -1 : 1;
        std::array<std::array<MissionState,2>,2> states{};
        for (auto &budget : states) for (auto &state : budget)
            state.center = state.stop_center = viewer::PointXY{18*sign,12.5-cfg.pose.position_m.y};
        unsigned sequence = 0;
        for (unsigned leg = 0; leg <= 12; ++leg) {
            cfg.pose.position_m.x = 25 + sign * (3.0 * leg - 18);
            for (bool stop : {false,true}) {
                if (stop ? leg % 4 != 0 : leg == 0) continue;
                cfg.settings.receiver_seed = seed * 100 + sequence;
                for (unsigned j = 0; j < 2; ++j)
                    mission_scan(cfg, j ? 1 : 2, stop, stop ? 0 : 3 * sign, leg*3, sequence, states[j]);
                ++sequence;
                std::cout.flush();
            }
        }
    }
}
} // namespace

int main(int argc, char **argv) {
    try {
        if (argc == 3 && std::string(argv[2]) == "--mission") {
            missions(sonar::read_config(argv[1]));
            return 0;
        }
        if (argc == 3 && std::string(argv[2]) == "--updates") {
            const auto config = sonar::read_config(argv[1]);
            if (config.pose.yaw_deg || config.pose.pitch_deg || config.pose.roll_deg)
                throw std::invalid_argument("Rolling benchmark requires zero yaw, pitch and roll");
            std::cout << "degrees,pings,update,end_grad,full_ms,update_ms,used_local,full_cm,update_cm,accepted\n";
            for (unsigned span : {300U,400U})
                for (unsigned step : {1U,2U,4U}) rolling_updates(config, span, step);
            return 0;
        }
        if (argc != 2) {
            std::cerr << "Usage: sonar_timing CONFIG [--updates|--mission] > timings.csv\n";
            return 2;
        }
        const auto config = sonar::read_config(argv[1]);
        std::vector<Case> cases;
        for (unsigned span : {100U, 200U, 300U, 400U})
            for (unsigned step : {1U, 2U, 4U}) cases.push_back({span, step, 8, {}});
        for (unsigned workers : {1U, 2U, 4U}) cases.push_back({400, 1, workers, {}});
        std::mt19937 random(42);
        std::cout << std::fixed << std::setprecision(6)
                  << "repeat,sector_deg,step_deg,pings,workers,ray_ms,shared_ms,wall_ms,"
                     "objects_ms,tracking_ms,analysis_ms,total_ms,walls,xy_fix,candidates\n";
        for (unsigned pass = 0; pass <= 25; ++pass) {
            std::shuffle(cases.begin(), cases.end(), random);
            for (auto &trial : cases) measure(config, trial, pass);
            std::cout.flush();
        }
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
