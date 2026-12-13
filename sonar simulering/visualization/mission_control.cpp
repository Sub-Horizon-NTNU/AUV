#include "model.hpp"
#include "pool_coordinates.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>

namespace viewer {
namespace {
double distance(PointXY a, PointXY b) {
    return std::hypot(a[0]-b[0], a[1]-b[1]);
}

// The only access to station centres. Scoring never selects an observation,
// changes the search state or supplies the controller with a correction.
double station_error(unsigned layout, sonar::CoursePart kind, PointXY selected) {
    for (const auto &station : sonar::robosub_course(layout).stations) {
        if (station.kind == kind)
            return distance(selected, {station.position.x, station.position.y});
    }
    throw std::logic_error("Missing station on RoboSub A");
}

double clearance(const sonar::Config &config) {
    // Circumscribed radii for the three simulated hulls plus a grid/pose margin.
    constexpr double radii[]{0, 0.72, 0.90, 0.99};
    return std::max(config.settings.receiver_radius_m, radii[config.auv_body]) + 0.32;
}
}

void Model::clear_mission_scan() {
    for (auto &profile : scan) profile.clear();
    scan_reference = 0;
    scan_heading_step = 1;
    estimate = {};
    estimate_rejected = used_object_prior = false;
    sector = {};
    sweep.reset();
    history.clear();
    precise_fix.reset();
    object_stack.reset();
    object_tracks.clear();
    scan_position_error_m.reset();
    candidate_accuracy = object_accuracy = {};
    mission.headings = 0;
    ++scan_revision;
    ++estimate_revision;
}

void Model::start_mission() {
    if (!sonar::is_robosub(config.varied_obstacles) ||
        std::abs(config.pose.roll_deg) > 1e-6 || std::abs(config.pose.pitch_deg) > 1e-6) {
        status = "Mission needs a RoboSub layout and level sonar.";
        return;
    }
    set_route_playing(false);
    set_scan_playing(false);
    set_route_control(RouteControl::Estimated);
    projection = Projection::Top;
    move_sonar_mode = position_dragging = sonar_aligned = compare_motion = false;
    live_ping_preview = wavefront_mode = false;
    channel = Channel::Combined;
    estimated_pool = false;
    emitted_fronts.clear();
    navigation_trail.clear();
    position_anchor.reset();
    route_command_position = {};
    scene_position_worst_m = scene_position_error_sum_m = 0;
    scene_position_count = 0;
    scene_object_errors = {};
    mission.reset(config.varied_obstacles);
    clear_mission_scan();
    error = false;
    status = "Stationary calibration. The mission needs a two-axis sonar fix.";
}

void Model::stop_mission() {
    if (!mission.active()) return;
    mission.paused = false;
    mission.phase = MissionPhase::Stopped;
    mission.speed = 0;
    mission.path.clear();
    live_ping_preview = false;
    scan_phase_grad = ping.angle_grad;
    status = "Mission stopped.";
}

void Model::complete_task(const std::string &outcome, std::optional<PointXY> candidate) {
    auto &m = mission;
    const auto &zone = m.zones.at(m.task);
    TaskResult result;
    result.outcome = outcome;
    result.candidate = candidate;
    result.time_s = m.seconds;
    result.attempts = outcome == "No route" ? m.retries : m.retries + 1;
    result.hypotheses = static_cast<unsigned>(m.hypotheses.size());
    result.fix_error_m = scan_position_error_m;
    if (candidate) result.error_m = station_error(m.layout, zone.kind, *candidate);
    if (test_recording()) {
        const auto file = live_test.csv.parent_path() / "mission-results.csv";
        std::error_code ec;
        const bool header = !std::filesystem::exists(file, ec) || std::filesystem::file_size(file,ec) == 0;
        std::ofstream out(file, std::ios::app);
        if (header)
            out << "layout,task,sim_s,outcome,sweeps,hypotheses,estimate_x_m,estimate_y_m,station_error_m,fix_error_m,speed_limit_m_s,motion_bias\n";
        out << m.layout << ',' << zone.name << ',' << m.seconds << ',' << outcome << ','
            << result.attempts << ',' << result.hypotheses << ',';
        if (candidate) out << (*candidate)[0] << ',' << (*candidate)[1] << ',' << *result.error_m;
        else out << ",,";
        out << ',';
        if (result.fix_error_m) out << *result.fix_error_m;
        out << ',' << m.speed_limit << ',' << route_motion_bias << '\n';
        out.close();
        if (!out) live_test.error = "Could not save mission results.";
    }
    m.results.push_back(result);
    ++m.task;
    m.retries = m.replans = 0;
    m.previous_stop.reset();
    m.hypotheses.clear();
    if (m.task == m.zones.size()) {
        m.phase = MissionPhase::Complete;
        m.path.clear();
        m.speed = 0;
        scan_phase_grad = ping.angle_grad;
        status = "Mission finished. Station errors use the simulated centres. Missing targets remain unscored.";
    }
}

void Model::plan_mission_leg() {
    auto &m = mission;
    while (m.active()) {
        if (m.plan(clearance(config))) {
            status = std::string("Approaching ") + m.zones[m.task].name +
                " using the last sonar fix and commanded displacement.";
            return;
        }
        complete_task("No route", {});
    }
}

void Model::finish_mission_sweep() {
    auto &m = mission;
    const bool calibration = m.phase == MissionPhase::Calibrate;
    const auto centre = pool_coordinates(estimate).center_xy_m;
    if (centre) {
        const auto direction = sonar_to_pool_direction({(*centre)[0], (*centre)[1], 0});
        const PointXY fix{config.pool.length_m / 2 - direction.x, config.pool.width_m / 2 - direction.y};
        if (!calibration && distance(fix,m.position) > 1.5) {
            estimate_rejected = true;
        } else {
            m.position = fix;
            m.trail.push_back(fix);
            position_anchor = PositionAnchor{*centre, config.pose.position_m, config.pose.yaw_deg, route_command_position};
        }
    }
    refresh_accuracy(true);
    record_test_sample();
    if (!centre || estimate_rejected) {
        if (calibration) {
            stop_mission();
            status = "Calibration failed. Check range and wall support. No motion issued.";
            return;
        }
        if (++m.relocalizations >= 3) {
            stop_mission();
            status = "Stopped after three sweeps without a consistent two-axis fix.";
            return;
        }
        m.hypotheses.clear();
        complete_task("No fix", {});
    } else {
        m.relocalizations = 0;
        m.observe(estimate.objects, config.pose.yaw_deg, scan);
        if (!calibration) {
            const auto &h = m.hypotheses;
            const bool conflict = std::any_of(h.begin(), h.end(), [&](const auto &other) {
                return other.score >= h.front().score * 0.85 && distance(h.front().point,other.point) > 0.85;
            });
            if (m.task == 0 && conflict) m.gate_posts.reset();
            if (!h.empty() && h[0].score >= 0.45 && !conflict) {
                complete_task("Candidate", h.front().point);
            } else if (!m.retries) {
                ++m.retries;
                m.previous_stop = m.position;
            } else {
                complete_task(conflict ? "Ambiguous" : "Missing", {});
            }
        }
    }
    m.hold_s = 1.5;
    plan_mission_leg();
}

void Model::advance_mission(double seconds) {
    auto &m = mission;
    const double interval = ping360_heading_interval(config.settings);
    try {
        if (m.hold_s > 0) {
            const double hold = std::min(m.hold_s, seconds);
            m.hold_s -= hold;
            seconds -= hold;
            m.seconds += hold;
        }
        m.pending_s += seconds;
        // Limit rendering latency without skipping samples on accelerated playback.
        const unsigned due = static_cast<unsigned>(std::min(8., std::floor(m.pending_s / interval)));
        if (!due) return;
        if (m.phase != MissionPhase::Transit) {
            const unsigned count = std::min(400 - m.headings, due);
            m.pending_s -= interval * count;
            m.seconds += interval * count;
            sample_mission_pings(count);
            return;
        }
        if (!live_ping_preview) {
            clear_mission_scan();
            live_ping_preview = true;
        }
        unsigned moved = 0;
        for (; moved < due && m.next < m.path.size(); ++moved) {
            const auto delta = m.command(interval);
            auto physical = config;
            const double angle = route_motion_bias ? 2 * 3.141592653589793 / 180 : 0;
            const double scale = route_motion_bias ? 1.03 : 1;
            const sonar::Vec3 motion{scale*(std::cos(angle)*delta[0] - std::sin(angle)*delta[1]),
                                     scale*(std::sin(angle)*delta[0] + std::cos(angle)*delta[1]), 0};
            physical.pose.position_m = config.pose.position_m + motion;
            try {
                // Physics veto only. No access to object poses from the planner.
                sonar::validate(physical);
            } catch (const std::invalid_argument &) {
                if (++m.replans > 3) {
                    stop_mission();
                    status = "Motion blocked after three replans.";
                    return;
                }
                const double r = std::max(1e-9, std::hypot(delta[0],delta[1]));
                m.obstacles.push_back({m.position[0]+delta[0]*clearance(config)/r,
                                       m.position[1]+delta[1]*clearance(config)/r});
                plan_mission_leg();
                return;
            }
            config.pose = draft.pose = physical.pose;
            route_command_position = route_command_position + sonar::Vec3{delta[0],delta[1],0};
            m.position[0] += delta[0];
            m.position[1] += delta[1];
            m.leg_m += std::hypot(delta[0],delta[1]);
            if (m.trail.empty() || distance(m.trail.back(),m.position) > 0.15) m.trail.push_back(m.position);
            m.pending_s -= interval;
            m.seconds += interval;
        }
        if (moved) {
            ping = sonar::simulate_ping(config, (ping.angle_grad + moved) % 400);
            select_range(0);
            wavefront = make_wavefront(config, ping.angle_grad, 8, 64);
            auto &row = scan[ping.angle_grad];
            row = ping.profile;
            for (const auto &bin : row) scan_reference = std::max(scan_reference, bin.combined_intensity());
            ++scan_revision;
        }
        if (m.next == m.path.size()) {
            m.phase = MissionPhase::Sweep;
            m.speed = 0;
            live_ping_preview = false;
            clear_mission_scan();
            status = std::string("Holding position for a 400-ping sweep at ") + m.zones[m.task].name;
        }
    } catch (const std::exception &failure) {
        stop_mission();
        error = true;
        status = failure.what();
    }
}
} // namespace viewer
