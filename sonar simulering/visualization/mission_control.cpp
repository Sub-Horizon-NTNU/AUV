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
double station_error(unsigned layout, unsigned seed, sonar::CoursePart kind, PointXY selected) {
    for (const auto &station : sonar::robosub_course(layout,seed).stations) {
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
    move_sonar_mode = position_dragging = compare_motion = show_recording = false;
    mapped_scan.clear(0,0);
    live_ping_preview = false;
    channel = Channel::Combined;
    estimated_pool = false;
    restart_playback();
    navigation_trail.clear();
    position_anchor.reset();
    route_command_position = {};
    scene_position_worst_m = scene_position_error_sum_m = 0;
    scene_position_count = 0;
    scene_object_errors = {};
    mission.reset(config.varied_obstacles);
    raw.clear(config.settings.range_samples,config.settings.max_range_m);
    mission.launch_yaw_deg = config.pose.yaw_deg;
    object_tracks.clear();
    scan_position_error_m.reset();
    candidate_accuracy = object_accuracy = {};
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
    if (candidate) result.error_m = station_error(m.layout, config.course_seed, zone.kind, *candidate);
    if (test_recording()) {
        const auto file = live_test.csv.parent_path() / "mission-results.csv";
        std::error_code ec;
        const bool header = !std::filesystem::exists(file, ec) || std::filesystem::file_size(file,ec) == 0;
        std::ofstream out(file, std::ios::app);
        if (header)
            out << "layout,task,sim_s,outcome,sweeps,hypotheses,estimate_x_m,estimate_y_m,station_error_m,fix_error_m,speed_limit_m_s,motion_bias,course_seed,scouts\n";
        out << m.layout << ',' << zone.name << ',' << m.seconds << ',' << outcome << ','
            << result.attempts << ',' << result.hypotheses << ',';
        if (candidate) out << (*candidate)[0] << ',' << (*candidate)[1] << ',' << *result.error_m;
        else out << ",,";
        out << ',';
        if (result.fix_error_m) out << *result.fix_error_m;
        out << ',' << m.speed_limit << ',' << route_motion_bias << ',' << config.course_seed
            << ',' << m.scout_origins.size() << '\n';
        out.close();
        if (!out) live_test.error = "Could not save mission results.";
    }
    m.results.push_back(result);
    ++m.task;
    m.scout_origins.clear();
    m.scouting = false;
    m.retries = m.replans = 0;
    m.previous_stop.reset();
    if (m.inspection_focus) m.turn_to_deg = m.launch_yaw_deg;
    m.inspection_focus.reset();
    m.first_view.clear();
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
    if (m.active()) {
        if (m.plan(clearance(config))) {
            status = m.inspection_focus ? "Inspecting Recon from a second angle before choosing a centre." :
                std::string("Approaching ") + m.zones[m.task].name +
                " using the last sonar fix and commanded displacement.";
            return;
        }
        if (m.scout_origins.size() < Mission::max_scouts && m.plan(clearance(config), true)) {
            m.scout_origins.push_back(m.position);
            ++m.scouts_used;
            const auto left = sonar_to_pool_direction({0,1,0});
            const auto p = m.path.back();
            m.scout_side = (p[0]-m.position[0])*left.x + (p[1]-m.position[1])*left.y >= 0
                ? "Scout left" : "Scout right";
            status = std::string(m.scout_side) + " for a fresh sweep. Route to " +
                     m.zones[m.task].name + " is blocked.";
            return;
        }
        stop_mission();
        status = std::string("No clear route or new viewpoint for ") + m.zones[m.task].name +
                 ". Stopped without skipping stations.";
    }
}

void Model::finish_mission_sweep() {
    auto &m = mission;
    const bool calibration = m.phase == MissionPhase::Calibrate;
    const bool scouting = m.scouting;
    const auto centre = pool_coordinates(estimate).center_xy_m;
    if (centre) {
        const auto direction = sonar_to_pool_direction({(*centre)[0], (*centre)[1], 0});
        const PointXY fix{config.pool.length_m / 2 - direction.x, config.pool.width_m / 2 - direction.y};
        if (!calibration && distance(fix,m.position) > 1.5) {
            estimate_rejected = true;
        } else {
            if (m.checking_contact && !m.contact_vetoes.empty()) {
                auto &last = m.contact_vetoes.back();
                last[0] += fix[0]-m.position[0];
                last[1] += fix[1]-m.position[1];
            }
            m.position = fix;
            m.trail.push_back(fix);
            position_anchor = PositionAnchor{*centre, config.pose.position_m, config.pose.yaw_deg, route_command_position};
        }
    }
    m.checking_contact = false;
    if (centre && !estimate_rejected) {
        update_tracks(*centre);
        map_mission_edges();
    } else {
        ++m.rejected_fixes;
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
        if (!scouting) complete_task("No fix", {});
    } else {
        m.relocalizations = 0;
        m.observe(estimate.objects, config.pose.yaw_deg, scan);
        m.obstacles.insert(m.obstacles.end(), m.contact_vetoes.begin(), m.contact_vetoes.end());
        if (!calibration && !scouting) {
            const bool recon = m.zones[m.task].kind == sonar::CoursePart::Recon;
            const bool compare = recon && m.retries && !m.first_view.empty();
            const bool had_candidates = !m.hypotheses.empty();
            if (compare) m.compare_views();
            const auto &h = m.hypotheses;
            const bool conflict = std::any_of(h.begin(), h.end(), [&](const auto &other) {
                return other.score >= h.front().score * 0.85 && distance(h.front().point,other.point) > 0.85;
            });
            if (m.task == 0 && conflict) m.gate_posts.reset();
            if (recon && !m.retries) {
                // Even a high-scoring pair may be two crates on the same side.
                m.previous_stop = m.position;
                ++m.retries;
                m.inspection_focus = m.zones[m.task].prior;
                if (!h.empty() && h.front().score >= 0.45) {
                    m.first_view = h;
                    m.inspection_focus = h.front().point;
                }
            } else if (!h.empty() && h[0].score >= 0.45 && !conflict) {
                complete_task(recon && !compare ? "Single view" : "Candidate", h.front().point);
            } else if (!m.retries) {
                ++m.retries;
                m.previous_stop = m.position;
            } else {
                complete_task(conflict || (compare && had_candidates) ? "Ambiguous" : "Missing", {});
            }
        }
    }
    m.hold_s = 1.5;
    plan_mission_leg();
}

// Show a subset of actual ping launches at the diagnostic display speed.
// The pose can change several times in one frame during accelerated transit.
void Model::emit_mission_front(unsigned heading) {
    if (!wavefront_mode || !playing || (emission_started && mission.seconds < next_mission_front_s))
        return;
    if (emitted_fronts.size() >= 32) return;
    const double age = std::max(0.0, mission.pending_s) / playback_seconds;
    if (age > 1) return;
    emitted_fronts.push_back({make_wavefront(config, heading, 8, 64), heading,
                              scan_revision, age * display_horizon_s()});
    next_mission_front_s = mission.seconds + 1 / emission_rate_hz();
    emission_started = true;
}

void Model::advance_mission(double seconds) {
    auto &m = mission;
    const double interval = ping360_heading_interval(config.settings);
    try {
        if (wavefront_mode && playing) age_fronts(seconds);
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
        if (m.turn_to_deg) {
            // Keep a sweep at one pose. Turn at up to 25 degrees/s and
            // check the hull at each step, including on the return turn.
            for (unsigned i = 0; i < due; ++i) {
                auto physical = config;
                const double remaining = std::remainder(*m.turn_to_deg-config.pose.yaw_deg,360.);
                const double step = std::clamp(remaining,-25*interval,25*interval);
                physical.pose.yaw_deg = std::remainder(config.pose.yaw_deg+step,360.);
                try {
                    sonar::validate(physical);
                } catch (const std::invalid_argument &) {
                    m.turn_to_deg.reset();
                    status = "Turn blocked. Keeping the last clear heading.";
                    break;
                }
                config.pose = draft.pose = physical.pose;
                m.pending_s -= interval;
                m.seconds += interval;
                if (std::abs(remaining-step) < 1e-6) {
                    m.turn_to_deg.reset();
                    break;
                }
            }
            return;
        }
        if (m.phase != MissionPhase::Transit) {
            const unsigned count = std::min(400 - m.headings, due);
            for (unsigned i = 1; i <= count; ++i) {
                m.pending_s -= interval;
                m.seconds += interval;
                emit_mission_front((ping.angle_grad + i) % 400);
            }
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
                m.contact_vetoes.push_back(m.obstacles.back());
                // Nearby the last fix, prefer an immediate detour. After a
                // long leg accumulated motion error can invalidate the map.
                if (m.leg_m < 4.) {
                    plan_mission_leg();
                    return;
                }
                m.scouting = true;
                m.checking_contact = true;
                m.phase = MissionPhase::Sweep;
                m.speed = 0;
                m.path.clear();
                m.next = 0;
                live_ping_preview = false;
                clear_mission_scan();
                status = "Motion blocked. Checking position and obstacles before replanning.";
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
            const auto heading = (ping.angle_grad + 1) % 400;
            emit_mission_front(heading);
            ping = sonar::simulate_ping(config,heading,1,++acquisition);
            raw.receive(heading,ping.profile,config.settings);
        }
        if (moved) {
            select_range(0);
            replace_front(make_wavefront(config, ping.angle_grad, 8, 64));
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
            if (m.inspection_focus && !m.scouting) {
                const auto f = *m.inspection_focus;
                m.turn_to_deg = std::atan2(f[1]-m.position[1],f[0]-m.position[0]) * 180 / 3.141592653589793;
            }
            status = m.scouting ? "Checking for a way around the obstruction from a new viewpoint." :
                std::string("Holding position for a 400-ping sweep at ") + m.zones[m.task].name;
        }
    } catch (const std::exception &failure) {
        stop_mission();
        error = true;
        status = failure.what();
    }
}
} // namespace viewer
