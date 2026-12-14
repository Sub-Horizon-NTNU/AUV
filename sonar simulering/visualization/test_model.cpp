#include "layout.hpp"
#include "model.hpp"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <exception>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace {

void check(bool condition, const char *message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void near(sonar::Vec3 actual, sonar::Vec3 expected, const char *message) {
    check(sonar::length(actual - expected) < 1e-8, message);
}

void finish_route_job(viewer::Model &model) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (model.route_scan_pending() && std::chrono::steady_clock::now() < deadline) {
        model.tick(0);
        std::this_thread::yield();
    }
    check(!model.route_scan_pending(), "asynchronous route scan must finish within the bounded test poll");
}

void stationary_contour_stack_uses_independent_frames() {
    viewer::Model model({});
    auto config = model.config;
    config.settings.range_samples = 200;
    config.settings.receiver_noise_mean = 1e-12;
    check(model.apply(config, 0), "stationary stack fixture applies");
    model.set_object_evidence(viewer::ObjectEvidence::Contour);
    const auto original = model.scan[0];
    const auto revision = model.scan_revision;
    model.toggle_object_stack();
    check(model.object_stack.has_value() && model.scan_revision == revision,
          "stacking retains the raw acquisition and does not count as a new tracking view");
    auto second = config, third = config;
    ++second.settings.receiver_seed;
    third.settings.receiver_seed += 2;
    second.settings.water_time_s += 1;
    third.settings.water_time_s += 2;
    const auto b = sonar::simulate_ping(second, 0).profile;
    const auto c = sonar::simulate_ping(third, 0).profile;
    bool filtered_a_sample = false;
    for (std::size_t i = 0; i < original.size(); ++i) {
        const double first = original[i].combined_intensity();
        std::array levels{first, b[i].combined_intensity(), c[i].combined_intensity()};
        std::sort(levels.begin(), levels.end());
        check((*model.object_stack)[0][i].combined_intensity() == levels[1] &&
                  model.scan[0][i].combined_intensity() == first,
              "each stacked bin uses the median of three measured values");
        filtered_a_sample |= levels[1] != first;
    }
    check(filtered_a_sample, "independent receiver noise changes some stacked bins");
    check(model.apply(config, 0) && !model.object_stack, "new scans invalidate the stack");
}

void object_orbit_selects_target_and_counts_scans() {
    viewer::Model model({});
    auto config = model.config;
    config.obstacle_count = 2;
    config.varied_obstacles = 1;
    config.moving_obstacle_count = 2;
    config.obstacle_time_s = 2;
    check(model.apply(config, 0), "apply two objects for orbit");
    model.set_route_pattern(viewer::RoutePattern::ObjectOrbit);
    model.select_next_orbit_object();
    check(model.orbit_object == 2, "select the second object");
    model.set_route_playing(true);
    check(model.route_playing, "the selected object has a clear orbit");
    const auto waypoint = model.route_waypoint(0);
    const auto obstacle = sonar::obstacle_boxes(config)[1];
    const auto center = (obstacle.min_m + obstacle.max_m) * 0.5;
    near((model.route_waypoint(0) + model.route_waypoint(viewer::Model::route_steps / 2)) * 0.5,
         center, "opposite orbit waypoints are centred on the selected object");
    model.tick(viewer::Model::route_step_seconds);
    finish_route_job(model);
    near(model.config.pose.position_m, waypoint, "the first orbit scan is acquired on the planned waypoint");
    check(model.orbit_stats.scans == 1 && model.orbit_stats.found <= model.orbit_stats.fixes,
          "one completed scan contributes one orbit observation");
    model.set_route_playing(false);
    model.set_route_playing(true);
    model.tick(viewer::Model::route_step_seconds);
    finish_route_job(model);
    check(model.orbit_stats.scans == 2, "resuming continues the same lap");
    check(model.config.obstacle_time_s == config.obstacle_time_s,
          "orbit compares each viewpoint against the same moving-object snapshot");
    model.select_next_orbit_object();
    check(!model.route_playing && model.orbit_object == 1 && model.orbit_stats.scans == 0,
          "selecting a new object clears scores from the previous target");
}

void estimated_route_steers_from_the_fix() {
    viewer::Model model({});
    check(model.estimate.walls.size() == 4, "estimated route fixture has a complete pool fit");
    for (auto &wall : model.estimate.walls) {
        wall.offset_m -= 0.12 * wall.normal_x;
    }
    const auto actual_start = model.config.pose.position_m;
    model.set_route_pattern(viewer::RoutePattern::FigureEight);
    model.set_route_control(viewer::RouteControl::Estimated);
    model.set_route_playing(true);
    model.tick(viewer::Model::route_step_seconds);
    finish_route_job(model);
    check(model.navigation_trail.size() == 1, "estimated route installs a logged navigation step");
    const auto &first = model.navigation_trail.back();
    near(first.target, actual_start, "the closest figure-eight waypoint is at the centre");
    check(first.actual.x < actual_start.x - 0.07 && first.fresh_fix && first.approach &&
              model.route_worst_error_m == 0,
          "a biased fix changes the commanded path and the initial approach is excluded from route error");

    auto changed = model.config;
    changed.obstacle_count = 1;
    changed.settings.water_backscatter_per_m = 1e-8;
    changed.settings.water_current_x_m_s = 0.03;
    changed.settings.receiver_noise_mean = 1e-14;
    check(model.apply(changed, 0) && model.route_playing,
          "applying boxes, current and receiver effects resumes an estimated route");
    const auto revision = model.scan_revision;
    model.tick(viewer::Model::route_step_seconds);
    finish_route_job(model);
    check(model.route_playing && model.scan_revision > revision,
          "the resumed estimated route completes a scan with the changed scene");

    model.set_object_evidence(viewer::ObjectEvidence::Combined);
    model.estimate.walls.clear();
    model.estimate.status = viewer::PoolInferenceStatus::Insufficient;
    const auto before_switch = model.scan_revision;
    model.set_object_evidence(viewer::ObjectEvidence::Shadow);
    check(model.estimate.walls.empty() && model.route_playing,
          "switching object evidence retains wall state even when the latest fix is missing");
    model.tick(viewer::Model::route_step_seconds);
    finish_route_job(model);
    check(model.route_playing && model.scan_revision > before_switch,
          "switching from combined evidence to shadow continues steering from the last fix");

    viewer::Model missing({});
    missing.estimate.walls.clear();
    missing.set_route_control(viewer::RouteControl::Estimated);
    missing.set_route_playing(true);
    check(!missing.route_playing, "estimated route waits for an initial two-axis fix");
}

void raw_ping_rows() {
    viewer::Model model({});
    model.set_angle(399);
    model.set_scan_playing(true);
    model.advance_scan(0.05);
    check(model.raw.present.count()==3 && model.raw.present[399] &&
          model.raw.present[0] && model.raw.present[1], "live acquisition keeps intermediate pings across zero");
    const auto before = model.raw.bytes;
    const auto revision = model.raw.revision;
    const auto pose = model.config.pose.position_m;
    check(model.move_stationary({pose.x+0.1,pose.y,pose.z}) && model.raw.revision==revision &&
          model.raw.bytes==before, "moving and recomputing a snapshot cannot change raw history");
    model.set_scan_playing(true);
    model.advance_scan(0.026);
    check(model.raw.present.count()==4 && model.raw.present[2] &&
          std::equal(before.begin(),before.begin()+2*model.raw.bins,model.raw.bytes.begin()),
          "only the next acquired bearing updates");

    std::ostringstream csv;
    for (unsigned h=100; h<=300; ++h) {
        csv << "   " << h;
        for (unsigned i=0; i<1200; ++i) csv << ';' << ((h+i)%256);
        csv << "\r\n\r\n";
    }
    viewer::PoolRecording rec;
    std::istringstream input(csv.str());
    rec.load(input,"test");
    check(rec.frame.present.count()==201 && rec.frame.bytes[0]==200 &&
          rec.frame.bytes[100*1200+155]==255 && rec.frame.bytes[300*1200+1199]==(300+1199)%256,
          "CSV bytes map to the forward half without rescaling");
    rec.replay();
    rec.advance(0.025);
    check(rec.frame.present.count()==1 && rec.frame.present[100],"replay reveals exactly one CSV row");
    std::istringstream broken("100;256");
    bool rejected = false;
    try { rec.load(broken,"bad"); } catch (const std::invalid_argument &) { rejected = true; }
    check(rejected && rec.frame.present.count()==1 && rec.name=="test","failed import preserves active file");
    const auto examples = std::filesystem::path(__FILE__).parent_path().parent_path()/"examples";
    model.load_pool(examples/"confined-msis.cfg",'C');
    check(model.raw.range_m==10 && model.raw.bins==237 &&
          model.config.pose.position_m.x==0.5 && model.config.pose.position_m.y==0.5,
          "selecting a tank station replaces the pool, pose and raw range");
    model.load_pool(examples/"aberdeen-rx.cfg");
    check(model.raw.range_m==7 && model.raw.bins==1200 && model.config.settings.receiver_sampling &&
          model.config.pool.length_m==6 && model.config.pool.width_m==3,
          "switching pool reloads the receiver and matches the recording scale");

    std::ostringstream packet;
    packet << "PingData1\nAngle interval: 3.60\nAngle: 216.90\nMin Range(dm): 0\n"
              "Max Range(dm): 100\nData Count: 237\nBeam Data: ";
    for (int i=0; i<237; ++i) packet << (i==50 ? 255 : 0) << ' ';
    std::istringstream msis(packet.str());
    rec.load(msis,"result.txt");
    check(rec.msis && rec.frame.present.count()==1 && rec.frame.present[241] &&
          rec.frame.bytes[241*237+50]==255, "sparse bearings stay sparse");
    for (unsigned level : {1U,2U}) {
        auto filtered = rec.frame.bytes;
        viewer::suppress_spikes(filtered,237,level);
        check(filtered[241*237+50]==0 &&
              std::equal(filtered.begin(),filtered.end(),rec.frame.bytes.begin(),
                  [](auto a, auto b) { return a<=b; }), "filter never adds signal to the received rows");
    }
}

void sonar_mission_planning() {
    viewer::Mission m;
    m.reset(sonar::robosub_2026_layout);
    check(m.phase == viewer::MissionPhase::Calibrate && m.zones.size() == 6 &&
          m.zones.back().kind == sonar::CoursePart::Gate, "station sequence returns to the gate");
    m.position = {5,21.6};
    viewer::ScanProfiles empty;
    m.observe({}, 0, empty);
    check(m.hypotheses.empty(), "a zone prior alone never counts as a detection");
    std::vector<viewer::EstimatedObject> posts(2);
    posts[0].center_xy_m = {2.5,-1.48};
    posts[1].center_xy_m = {2.5,1.48};
    for (auto &post : posts) post.support_angles = 4;
    m.observe(posts, -90, empty);
    check(m.hypotheses.size() == 1 && std::abs(m.hypotheses[0].point[1]-19.1)<1e-6,
          "compatible posts give a sonar-derived gate position");
    posts[1].center_xy_m = {2.5,0};
    m.observe(posts, -90, empty);
    check(m.hypotheses.empty(), "incompatible returns do not create a gate");
    m.task = 2;
    m.position = {6,15};
    m.obstacles = {{7,14}};
    check(m.plan(0.65) && !m.path.empty(), "a safe observation area is reachable");
    for (const auto cell : {viewer::Mission::Cell::Goal, viewer::Mission::Cell::Blocked,
                            viewer::Mission::Cell::Expanded})
        check(std::find(m.grid.begin(), m.grid.end(), cell) != m.grid.end(),
              "the planner view records goals, exclusions and expanded cells");
    for (const auto &point : m.path)
        check(std::hypot(point[0]-7,point[1]-14)>=0.65, "field avoids obstacle margin");
    for (int i=0; i<1000 && m.next<m.path.size(); ++i) {
        const auto d = m.command(0.08);
        check(std::hypot(d[0],d[1]) <= 0.08*m.speed_limit+1e-9, "speed bounded per simulation second");
        m.position[0] += d[0];
        m.position[1] += d[1];
    }
    check(m.next == m.path.size() && std::abs(std::hypot(m.position[0]-10,m.position[1]-11)-2.7)<0.21,
          "route stops in the observation ring");
    m.obstacles = {{10,11}};
    check(!m.plan(4.), "a fully blocked goal cannot receive a path");
    m.position = {10,13.7};
    m.previous_stop = m.position;
    m.inspection_focus = viewer::PointXY{10,11};
    check(m.plan(0.65) && !m.path.empty() && std::abs(m.path.back()[0]-10)>1.3 &&
          std::hypot(m.path.back()[0]-10,m.path.back()[1]-11)<2.5,
          "inspection approaches from the side when the near ring is clear");
    m.first_view = {{{10,11},1.,3}};
    m.hypotheses = {{{11,11},1.2,3},{{10.2,11},1.,4}};
    m.compare_views();
    check(m.hypotheses.size()==1 && std::abs(m.hypotheses[0].point[0]-10.1)<1e-6,
          "only mutually supported centres contribute to Recon");
    m.reset(sonar::robosub_2026_layout);
    m.task = 2;
    m.position = {10,18};
    for (int x=0; x<=50; ++x) m.obstacles.push_back({double(x),15});
    check(!m.plan(0.65) && m.plan(0.65,true) && m.scouting && !m.path.empty() &&
          std::abs(m.path.back()[0]-10)>=0.9 && m.path.back()[1]>15,
          "a blocked approach gets a lateral viewpoint on the reachable side");
    viewer::Model model({});
    sonar::select_robosub_course(model.config,sonar::robosub_2026_finals);
    model.wavefront_mode = true;
    const auto first = (model.ping.angle_grad + 1) % 400;
    model.start_mission();
    const auto start = model.config.pose.position_m;
    model.tick(2*viewer::ping360_heading_interval(model.config.settings));
    check(model.mission.headings==2 && model.mission.phase==viewer::MissionPhase::Calibrate,
          "calibration uses actual ping timing");
    check(model.wavefront_mode && model.emitted_fronts.size() == 1 &&
          model.emitted_fronts.front().angle_grad == first &&
          model.emitted_fronts.front().age_s > 0, "mission animates the first actual transmission");
    const auto age = model.emitted_fronts.front().age_s;
    model.mission.paused = true;
    model.tick(20);
    near(model.config.pose.position_m,start,"calibration never moves the vehicle");
    check(model.mission.headings==2,"paused mission does not collect samples");
    check(model.emitted_fronts.front().age_s == age, "paused mission freezes the wavefront");
    model.mission.paused = false;
    model.tick(0.5);
    check(model.emitted_fronts.size() > 1 && model.emitted_fronts.front().age_s > age &&
          model.emitted_fronts.front().angle_grad == first, "resuming keeps prior launch bearings");
    model.stop_mission();
    check(!model.mission.active(),"manual stop cancels acquisition");
}

void timed_route_calibrates_before_moving() {
    viewer::Model model({});
    model.set_route_control(viewer::RouteControl::Estimated);
    viewer::ObjectTrack forward;
    forward.center_xy_m = {2, 0};
    forward.best_confidence = forward.confidence = 0.9;
    model.object_tracks = {forward};
    model.set_sweep_coverage(25);
    check(model.object_tracks.size() == 1 && model.track_on_image(model.object_tracks.front()) &&
          !model.object_tracks.front().confirmed(model.object_threshold),
          "changing coverage preserves the last known position without a fresh confirmation");
    model.object_tracks.clear();
    check(model.history.size() == 400 && !model.history[1].samples.empty() &&
          model.history[399].samples.empty() && model.history[1].age == 1,
          "only missing bearings retain the preceding full scan");
    check(model.sweep && model.sweep->headings == 100 && model.scan[399].size() > 0 &&
              model.scan[1].empty() && model.sweep->poses[399].time_s < 0,
          "a partial sweep uses 100 consecutive timestamps and wraps through heading zero");
    const double interval = viewer::ping360_heading_interval(model.config.settings);
    model.set_angle(399);
    check(!model.ping.echoes.empty(), "historical angle has a ray to display");
    near(model.ray_config().pose.position_m, model.ping.echoes.front().path.front().position_m,
         "the displayed vehicle follows the selected ping origin");
    model.set_scan_playing(true);
    model.advance_scan(interval * 2.1);
    check(model.live_ping_preview && model.scan[1].empty() && !model.ping.echoes.empty(),
          "the live head previews rays beyond the cached sector without filling it");
    near(model.ping.echoes.front().path.front().position_m, model.config.pose.position_m,
         "live rays start at the current mount");
    model.set_scan_playing(false);
    model.set_angle(0);
    check(std::abs(model.sweep->poses[399].time_s + interval) < 1e-12 &&
              std::abs(model.head_rate_grad_s() * interval - 1) < 1e-12,
          "the head animation and acquisition use the same ping interval");
    const auto origin = model.config.pose.position_m;
    model.calibration_step = 2;
    model.set_route_playing(true);
    check(model.route_calibrating && !model.route_playing &&
              std::abs(model.calibration_remaining_s - 200 * interval) < 1e-12,
          "timed mode schedules 200 pings over a complete revolution before motion");
    model.tick(200 * interval - 0.1);
    near(model.config.pose.position_m, origin, "vehicle stays stationary during calibration");
    check(model.route_calibrating && !model.route_scan_pending(), "partial calibration cannot move the route");
    model.tick(0.2);
    check(model.route_playing && !model.route_calibrating && !model.sweep && model.scan_heading_step == 2 &&
              model.estimate.walls.size() == 4,
          "a sparse stationary revolution seeds navigation even when 25 percent coverage is selected");
    near(model.config.pose.position_m, origin, "finishing calibration does not jump the vehicle");
    model.tick(viewer::Model::route_step_seconds);
    finish_route_job(model);
    check(model.sweep && model.sweep->headings > 0 && model.sweep->headings <= 100,
          "the route returns to the selected partial coverage after calibration");
    unsigned retained = 0;
    for (unsigned h = 0; h < model.history.size(); ++h) {
        const auto &past = model.history[h];
        if (past.samples.empty()) continue;
        ++retained;
        check(h % 2 == 0 && model.scan[h].empty() &&
              std::abs(past.pose.origin[0] + model.config.pose.position_m.x - origin.x) < 1e-8 &&
              std::abs(past.pose.origin[1] + model.config.pose.position_m.y - origin.y) < 1e-8,
              "history reprojects calibration bearings outside the fresh sector");
    }
    check(retained >= 150, "a quarter turn replaces at most 50 of the 200 calibration pings");

    viewer::Model scripted({});
    auto absorbing = scripted.config;
    absorbing.pool.wall_reflection = 0;
    absorbing.pool.floor_reflection = 0;
    absorbing.pool.surface_reflection = 0;
    check(scripted.apply(absorbing, 0), "absorbing pool fixture applies");
    scripted.set_sweep_coverage(25);
    scripted.set_route_playing(true);
    check(scripted.route_calibrating, "the scripted route starts its calibration sweep");
    scripted.tick(scripted.calibration_remaining_s + 0.01);
    check(scripted.route_playing && !scripted.route_calibrating && scripted.estimate.walls.empty(),
          "the scripted route can move when the sweep has no localization fix");
}

void saved_setups_restore_scene_and_viewer_options() {
    viewer::Model model({});
    auto config = model.config;
    config.obstacle_count = 1;
    config.settings.water_current_y_m_s = 0.05;
    config.settings.receiver_pulse_shaping = 1;
    config.settings.transmit_duration_us = 120;
    check(model.apply(config, 17), "saved setup fixture applies successfully");
    model.set_estimated_pool(true);
    model.set_object_threshold(0.90);
    model.set_object_evidence(viewer::ObjectEvidence::Combined);
    model.set_short_rescan(true);
    model.set_route_pattern(viewer::RoutePattern::FigureEight);
    model.set_route_control(viewer::RouteControl::Estimated);
    model.route_motion_bias = true;
    model.simulation_speed = 16;
    model.calibration_step = 4;
    model.near_filter = model.mute_hull = true;
    model.gain_db = 10;
    const auto directory = std::filesystem::temp_directory_path() /
        ("sonar-saved-setups-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    check(model.save_setup(directory) && model.save_setup(directory) && model.saved_setups.size() == 2,
          "saving two setups preserves independent local files");
    viewer::Model restored({});
    restored.refresh_saved_setups(directory);
    check(restored.saved_setups.size() == 2 && restored.load_setup(restored.saved_setups.front()),
          "a new model can list and load the saved setup");
    check(restored.config.obstacle_count == 1 && restored.config.settings.water_current_y_m_s == 0.05 &&
              restored.config.settings.receiver_pulse_shaping == 1 &&
              restored.config.settings.transmit_duration_us == 120 && restored.ping.angle_grad == 17 &&
              restored.estimated_pool && restored.object_threshold == 0.90 && restored.short_rescan &&
              restored.object_evidence == viewer::ObjectEvidence::Combined &&
              restored.route_control == viewer::RouteControl::Estimated &&
              restored.route_pattern == viewer::RoutePattern::FigureEight && restored.route_motion_bias &&
              restored.gain_db == 10 && restored.simulation_speed == 16 && restored.calibration_step == 4 &&
              restored.near_filter && restored.mute_hull && !restored.route_playing,
          "saved setup restores physics and viewer settings without starting route motion");
    for (const auto &path : restored.saved_setups) {
        std::filesystem::remove(path);
    }
    std::filesystem::remove(directory);
}

void object_accuracy_and_parallel_scan() {
    viewer::Model model({});
    auto config = model.config;
    config.obstacle_count = 1;
    check(model.apply(config, 0), "one-box accuracy fixture applies");
    const auto boxes = sonar::obstacle_boxes(config);
    const auto center = (boxes[0].min_m + boxes[0].max_m) * 0.5;
    const auto local = model.pool_to_sonar(center);
    model.estimate.objects = {{{local.x, local.y}}};
    model.object_tracks.clear();
    model.set_object_threshold(0.8);
    check(model.candidate_accuracy.matches.size() == 1 && model.object_accuracy.matches.empty() &&
              model.candidate_accuracy.matches.front().error_m < 1e-8,
          "stationary scan candidates score without promoting a track");
    viewer::ObjectTrack track;
    track.center_xy_m = {center.x - config.pool.length_m / 2 + 0.3,
                         center.y - config.pool.width_m / 2 + 0.4};
    track.best_confidence = track.confidence = 0.9;
    model.object_tracks = {track, track};
    model.set_object_threshold(0.75); // Refresh scoring without adding an observation.
    check(model.object_accuracy.matches.size() == 1 && model.object_accuracy.unmatched == 1 &&
              model.object_accuracy.matches[0].box_id == 1 &&
              std::abs(model.object_accuracy.matches[0].error_m - 0.5) < 1e-10,
          "one simulated box scores once and XY error measures distance to its centre");
    const auto test_root = std::filesystem::temp_directory_path() /
        ("sonar-object-accuracy-" + std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count()));
    model.start_live_test(test_root);
    model.stop_live_test();
    model.load_latest_test(test_root);
    const auto &saved_errors = model.live_test.object_errors;
    check(model.live_test.error.empty() && saved_errors.matched == 1 &&
              saved_errors.unmatched == 1 && std::abs(saved_errors.sum_m - 0.5) < 1e-10,
          "reloading a local test retains measured object errors and match counts");
    const auto &result = model.live_test;
    const auto median = result.object_samples.percentile(50);
    check(result.object_opportunities == 1 && result.objects_within_one_m == 1 && median &&
              std::abs(*median - 0.5) < 1e-10,
          "reloading uses actual boxes as opportunities and retains per-match errors for percentiles");
    std::filesystem::remove(model.live_test.csv);
    std::filesystem::remove(model.live_test.csv.parent_path());
    std::filesystem::remove(test_root);

    config.settings.speckle_strength = 0.4;
    config.settings.receiver_noise_mean = 1e-14;
    const auto serial = viewer::build_scan_snapshot(config, 17, viewer::FilterStrength::Balanced,
                                                   std::nullopt, 1);
    const auto parallel = viewer::build_scan_snapshot(config, 17, viewer::FilterStrength::Balanced,
                                                     std::nullopt, 4);
    check(serial.reference == parallel.reference &&
              serial.estimate.retained_bins == parallel.estimate.retained_bins,
          "the scan reference and estimator masks are independent of worker count");
    for (std::size_t angle = 0; angle < serial.profiles.size(); ++angle) {
        for (std::size_t bin = 0; bin < serial.profiles[angle].size(); ++bin) {
            check(serial.profiles[angle][bin].combined_intensity() ==
                      parallel.profiles[angle][bin].combined_intensity(),
                  "serial and parallel profiles must agree exactly for all headings");
        }
    }
}

void receiver_seed_preserves_supported_walls() {
    viewer::Model model({});
    auto config = model.config;
    config.pool.length_m = 50;
    config.pool.width_m = 25;
    config.pose.position_m = {25, 12.5, 1.5};
    config.obstacle_count = 15;
    auto &settings = config.settings;
    settings.max_range_m = 50;
    settings.range_samples = 1200;
    settings.surface_model = sonar::SurfaceModel::Roughness;
    settings.surface_roughness_m = 0.00015;
    settings.return_model = sonar::ReturnModel::ReceiverPaths;
    settings.water_backscatter_per_m = 1e-8;
    settings.speckle_strength = 0.65;
    settings.receiver_noise_mean = 1e-14;
    settings.receiver_seed = 45;
    check(model.apply(config, 0) && model.estimate.walls.size() == 4,
          "receiver-seed regression starts with a complete supported rectangle");
    model.set_estimated_pool(true);
    const auto old_noise = model.scan[0][50].receiver_noise;
    const auto old_sample_count = model.scene_position_count;
    ++settings.receiver_seed;
    check(model.apply(config, 0) && model.estimate.held_walls &&
              model.estimate.walls.size() == 4 && !model.estimate_rejected,
          "a stochastic evidence drop at the same pose holds the previous wall fit");
    check(model.scan[0][50].receiver_noise != old_noise && model.image_energy(0, 50) == 0 &&
              model.scene_position_count == old_sample_count,
          "the held fit masks new returns without counting an independent position sample");

    ++settings.receiver_seed;
    config.pose.position_m.x = 36;
    check(model.apply(config, 0) && !model.estimate.held_walls,
          "a changed pose never uses stationary walls from an earlier receiver seed");

    config.pose.position_m.x = 25;
    config.obstacle_count = 1;
    settings.transmit_duration_us = 120;
    settings.receiver_pulse_shaping = 1;
    check(model.apply(config, 0), "short rescan fixture has a valid broad scan");
    model.set_object_evidence(viewer::ObjectEvidence::Combined);
    const auto broad_mask = model.estimate.retained_bins;
    const auto revision = model.scan_revision;
    model.set_short_rescan(true);
    check(model.sector.headings > 2 && model.sector.headings <= 120 && model.sector.pulse_us == 60 &&
              model.estimate.retained_bins == broad_mask && model.scan_revision == revision,
          "an object rescan uses only selected headings and preserves the broad wall scan");
    const auto heading = static_cast<unsigned>(std::find_if(model.sector.profiles.begin(),
        model.sector.profiles.end(), [](const auto &p) { return !p.empty(); }) - model.sector.profiles.begin());
    config.settings.transmit_duration_us = 60;
    const auto raw = sonar::simulate_ping(config, heading).profile;
    for (std::size_t bin = 0; bin < raw.size(); ++bin) {
        const auto &scaled = model.sector.profiles[heading][bin];
        check(scaled.combined_intensity() == raw[bin].direct_intensity * 0.5 +
                                             raw[bin].multipath_intensity * 0.5 +
                                             raw[bin].volume_intensity * 0.5 + raw[bin].receiver_noise,
              "shorter pulse scales received signal energy while preserving receiver noise");
    }
    model.set_short_rescan(false);
    check(model.sector.headings == 0 && model.estimate.retained_bins == broad_mask,
          "disabling rescan restores broad object evidence and removes sector data");

    config.pose.position_m.x = 22;
    settings.transmit_duration_us = 20;
    settings.receiver_seed = 42;
    check(model.apply(config, 0), "precision-scan fixture applies");
    model.set_route_playing(true);
    model.localize_nearest_object();
    check(!model.route_playing && model.precise_fix && model.precise_fix->spread_m < 0.25,
          "a precise scan holds the vehicle and confirms a repeatable echo");
    const auto box = sonar::obstacle_boxes(config).front();
    const auto p = model.precise_fix->point;
    const double x = p[0] + config.pose.position_m.x, y = p[1] + config.pose.position_m.y;
    check(std::hypot(x - std::clamp(x, box.min_m.x, box.max_m.x),
                     y - std::clamp(y, box.min_m.y, box.max_m.y)) < 0.3,
          "the repeatable precision return is close to the simulated box footprint");
    const auto &accuracy = model.precise_fix->nearest_box;
    const auto center = (box.min_m + box.max_m) * 0.5;
    check(accuracy && accuracy->box_id == 1 &&
              std::abs(accuracy->center_error_m - std::hypot(x - center.x, y - center.y)) < 1e-9,
          "Coords can report planar precision error against the simulated box centre");
}

} // namespace

int main() {
    try {
        {
            using viewer::NoiseFilter;
            std::vector<sonar::RangeBin> row(200);
            for (auto &bin : row) bin.center_range_m = 1;
            row[99].direct_intensity = 100;
            check(viewer::display_noise_cutoff(row, NoiseFilter::Strong) == 0,
                  "a lone wall echo is not a background estimate");
            for (auto &bin : row) bin.volume_intensity = 2;
            check(viewer::display_noise_cutoff(row, NoiseFilter::Off) == 0 &&
                  viewer::display_noise_cutoff(row, NoiseFilter::Light) == 3 &&
                  viewer::display_noise_cutoff(row, NoiseFilter::Strong) == 6 &&
                  row[99].combined_intensity() == 102,
                  "display filtering uses combined samples and leaves the scan intact");
        }
        {
            viewer::ScanProfiles scan;
            for (unsigned i = 0; i < 16; ++i) {
                scan[i].resize(3);
                for (unsigned j = 0; j < 3; ++j) {
                    auto &bin = scan[i][j];
                    bin.center_range_m = j == 0 ? 1 : 4.5 + j;
                    bin.volume_intensity = 2;
                    bin.multipath_intensity = bin.hull_intensity = 3;
                }
            }
            scan[1][0].direct_intensity = 0.25;
            const auto background = viewer::near_background(scan, false);
            check(background == std::vector<double>{5, 2.5} &&
                  scan[1][0].combined_intensity() - background[0] == 0.25 &&
                  viewer::near_background(scan, true) == std::vector<double>{2, 1},
                  "remove common energy, preserve local excess and taper before distant bins");
            scan[15].clear();
            check(viewer::near_background(scan, false).empty(), "pass sparse sweeps unchanged");
        }
        viewer::ErrorSamples errors;
        {
            viewer::Model vehicle({});
            auto cfg = vehicle.config;
            cfg.auv_body = 3;
            cfg.pose.yaw_deg = 43;
            cfg.obstacle_count = 1;
            check(vehicle.apply(cfg, 0), "set up a rotated hull");
            check(vehicle.preview_move({-1, -1, 0}) && vehicle.move_stationary(vehicle.position_preview),
                  "edge drag keeps all rotated hull corners inside the pool");
            const auto box = sonar::obstacle_boxes(cfg).front();
            check(!vehicle.preview_move((box.min_m + box.max_m) * 0.5),
                  "drag preview catches blocked drops before recalculating");
        }
        check(!errors.percentile(90), "percentiles require samples");
        for (const double value : {1.5, 0.5, 2.5, 1.0, 0.25, 1.25, 0.75, 2.0, 0.1, 3.0}) {
            errors.add(value);
        }
        check(errors.percentile(50) == 1.0 && errors.percentile(90) == 2.5 &&
                  errors.percentile(95) == 3.0,
              "percentiles use nearest rank over measured errors");
        object_accuracy_and_parallel_scan();
        stationary_contour_stack_uses_independent_frames();
        object_orbit_selects_target_and_counts_scans();
        estimated_route_steers_from_the_fix();
        raw_ping_rows();
        sonar_mission_planning();
        timed_route_calibrates_before_moving();
        saved_setups_restore_scene_and_viewer_options();
        receiver_seed_preserves_supported_walls();
        viewer::Model model({});
        const auto original_pose = model.config.pose;
        const auto original_revision = model.scan_revision;
        viewer::ObjectTrack remembered;
        remembered.confidence = 0.65;
        remembered.best_confidence = 0.8;
        remembered.misses = 1;
        const auto last_known = model.track_on_image(remembered);
        check(last_known.has_value(), "a remembered object can be projected from the pool anchor");
        model.estimate_rejected = true;
        const auto saved_status = model.estimate.status;
        model.estimate.status = viewer::PoolInferenceStatus::Insufficient;
        model.config.pose.position_m.x += 1;
        const auto after_motion = model.track_on_image(remembered);
        check(after_motion && std::abs((*after_motion)[0] - (*last_known)[0] + 1) < 1e-8,
              "rejected wall fit keeps object memory aligned with simulated displacement");
        model.config.pose = original_pose;
        model.estimate.status = saved_status;
        model.estimate_rejected = false;
        for (const sonar::Pose pose : {original_pose, sonar::Pose{{2, 3, 1}, 20, -35, 90}}) {
            model.config.pose = pose;
            const sonar::Vec3 local{1.2, -0.7, 0.4};
            near(model.pool_to_sonar(pose.position_m + model.sonar_to_pool_direction(local)), local,
                 "aligned frame must invert the complete sonar pose");
            near(model.pool_to_sonar(pose.position_m + model.sonar_to_pool_direction({1, 0, 0})),
                 {1, 0, 0}, "sonar forward must map to local +X (screen up)");
            near(model.pool_to_sonar(pose.position_m + model.sonar_to_pool_direction({0, 1, 0})),
                 {0, 1, 0}, "sonar left must map to local +Y (screen left)");
        }
        model.config.pose = original_pose;
        const auto original_projection = model.projection;
        model.align_with_sonar();
        check(model.projection == original_projection && model.sonar_aligned &&
                  model.scan_revision == original_revision,
              "alignment changes only the view and preserves the scan cache");
        auto config = model.config;
        config.settings.horizontal_rays = 1;
        config.settings.vertical_rays = 1;
        config.pose.yaw_deg = 90;
        check(model.apply(config, 0), "rotated configuration should apply");
        model.select_range(7.5);
        const auto *echo = model.echo();
        check(echo && echo->is_multipath(), "profile selection should find a later echo");
        near(viewer::apparent_position(*echo), {5.0, 10.0, 1.5},
             "apparent position must follow the rotated pool-frame launch direction");
        near(viewer::path_position(*echo, 0.5), {5.0, 0.0, 1.5},
             "halfway marker should reach the backscatter surface");
        near(viewer::path_position(*echo, 1.0), config.pose.position_m,
             "complete marker should return to the sonar");
        const auto *cached_data = model.ping.echoes.data();
        model.tick(0.25);
        model.projection = viewer::Projection::Side;
        check(model.ping.echoes.data() == cached_data, "playback should reuse the cached ping");
        auto invalid = model.config;
        invalid.pose.position_m.z = -1;
        check(!model.apply(invalid, 0), "invalid draft should be rejected");
        check(model.ping.echoes.data() == cached_data && model.config.pose.position_m.z == 1.5,
              "rejected draft must preserve the previous valid ping and configuration");
        model.cycle_echo(-1);
        check(model.echo() != nullptr, "previous echo should remain selectable");
        model.change_angle(-1);
        check(model.ping.angle_grad == 399, "angle should wrap from 0 to 399");
        const auto scan_revision = model.scan_revision;
        const auto *cached_scan = model.scan[0].data();
        const double reference = model.scan_reference;
        double observed_peak = 0;
        for (const auto &profile : model.scan) {
            check(profile.size() == config.settings.range_samples,
                  "all 400 angle profiles are cached");
            for (const auto &bin : profile) {
                observed_peak =
                    std::max(observed_peak,
                             bin.direct_intensity + bin.multipath_intensity + bin.volume_intensity);
            }
        }
        check(reference == observed_peak && reference > 0,
              "global reference uses strongest combined scan bin");
        model.set_angle(100);
        model.gain_db = 5;
        model.tick(0.5);
        check(model.scan_revision == scan_revision && model.scan[0].data() == cached_scan &&
                  model.scan_reference == reference,
              "angle, gain and playback do not rebuild or renormalize the scan");
        model.gain_db = 0;
        check(std::abs(model.display_level(reference * 1e-4) - 0.5) < 1e-10,
              "display uses energy decibels and the shared 80 dB span");
        check(model.select_image(0.375, 0) && model.ping.angle_grad == 0 && model.echo() &&
                  model.echo()->is_multipath(),
              "image click selects matching angle and nearest arrival");
        check(model.select_image(0, 0.2) && model.ping.angle_grad == 100,
              "sonar-local positive y maps to 100 grad regardless of world yaw");
        check(!model.select_image(2, 0), "image clicks outside the circle are ignored");
        model.set_channel(viewer::Channel::Volume);
        model.select_range(5);
        check(model.echo() == nullptr, "a channel with no arrivals must not select a surface echo");
        model.set_channel(viewer::Channel::Combined);
        check(model.echo() && model.accepts(*model.echo()),
              "switching from empty Particles to All must restore an eligible selection");
        model.set_channel(viewer::Channel::Volume);
        check(model.echo() == nullptr, "Particles remains empty when configured count is zero");
        model.set_channel(viewer::Channel::Direct);
        check(model.echo() && model.accepts(*model.echo()) &&
                  model.echo()->kind == sonar::EchoKind::Surface && !model.echo()->is_multipath(),
              "switching from empty Particles to Direct must restore a direct surface selection");
        check(model.scan_revision == scan_revision && model.scan[0].data() == cached_scan,
              "channel recovery must reuse the existing scan cache");
        model.set_channel(viewer::Channel::Combined);
        model.orbit_camera(90, 200);
        check(model.camera_pitch_deg == 80 && model.orbit_deg != 35,
              "camera orbit changes yaw and clamps pitch before its pole");
        model.zoom_camera(1000);
        check(model.camera_zoom == 0.3F, "zoom in is bounded");
        model.zoom_camera(-1000);
        check(model.camera_zoom == 3.5F, "zoom out is bounded");
        model.reset_camera();
        model.show_particle_markers = false;
        check(model.camera_pitch_deg == 32 && model.orbit_deg == 35 && model.camera_zoom == 1 &&
                  model.scan_revision == scan_revision && model.scan[0].data() == cached_scan &&
                  model.config.settings.volume_scatterers == 0,
              "camera and marker visibility preserve physics and the scan cache");
        model.set_angle(399);
        model.progress = 0.37;
        model.playing = false;
        model.set_scan_playing(true);
        model.advance_scan(0.05);
        check(model.ping.angle_grad == 1 && model.scan_playing && model.progress == 0.37 &&
                  !model.playing,
              "360 scan wraps through zero and preserves the independent propagation clock");
        model.advance_scan(1000000);
        check(model.ping.angle_grad == 1 && model.scan_revision == scan_revision &&
                  model.scan[0].data() == cached_scan,
              "large scan time steps are bounded and never rebuild the full scan");
        model.change_angle(1);
        check(!model.scan_playing && model.ping.angle_grad == 2,
              "manual angle changes pause the 360 scan");
        model.set_scan_playing(true);
        model.progress = 0.2;
        model.playing = true;
        model.tick(6);
        check(model.playing && std::abs(model.progress - 0.4) < 1e-10 &&
                  model.scan_revision == scan_revision && model.scan[0].data() == cached_scan,
              "active 360 scanning repeats pulse playback beyond five seconds without rebuilding "
              "the scan");
        model.playing = false;
        const double paused_progress = model.progress;
        const unsigned previous_heading = model.ping.angle_grad;
        model.tick(0.1);
        check(!model.playing && model.progress == paused_progress &&
                  model.ping.angle_grad == (previous_heading + 4) % 400,
              "pausing the pulse preserves its progress while the scan heading continues");
        model.set_scan_playing(false);
        model.progress = 0.2;
        model.playing = true;
        model.loop_playback = false;
        model.tick(6);
        check(!model.playing && model.progress == 1,
              "single-angle pulse playback still stops after one traversal");
        model.set_scan_playing(true);
        model.select_image(0.2, 0);
        check(!model.scan_playing, "clicking the image pauses scanning to inspect an echo");
        bool rejected_time = false;
        try {
            model.advance_scan(-1);
        } catch (const std::invalid_argument &) {
            rejected_time = true;
        }
        check(rejected_time, "negative scan time must be rejected");
        for (const auto &dimensions :
             {std::pair<int, int>{1000, 700}, {1280, 800}, {1600, 900}, {1920, 1080}}) {
            const auto layout = viewer::calculate_layout(dimensions.first, dimensions.second);
            const auto wide = viewer::calculate_layout(dimensions.first, dimensions.second, false, true);
            check(wide.image_panel.width == 0 && wide.ray_panel.width == wide.transport.width &&
                  wide.world.width > 2 * layout.world.width, "hidden sonar gives world the full width");
            const auto expanded =
                viewer::calculate_layout(dimensions.first, dimensions.second, true);
            for (const auto area :
                 {layout.ray_panel, layout.world, layout.image_panel, layout.image,
                  layout.transport, layout.inspector, layout.configuration}) {
                check(area.width > 0 && area.height > 0 && area.x >= 0 && area.y >= 0 &&
                          area.x + area.width <= static_cast<float>(dimensions.first) &&
                          area.y + area.height <= static_cast<float>(dimensions.second),
                      "native layout must keep every active panel inside the window");
            }
            check(layout.image.width == layout.image.height &&
                      layout.ray_panel.x + layout.ray_panel.width < layout.image_panel.x &&
                      layout.ray_panel.y + layout.ray_panel.height < layout.transport.y &&
                      expanded.image_panel.y + expanded.image_panel.height < expanded.transport.y &&
                      layout.world.height > expanded.world.height && layout.profile.height == 0,
                  "comparison panels do not overlap; image aspect is fixed; closing profile gives "
                  "space to geometry");
        }
        model.all_returns = true;
        model.wavefront_mode = false;
        model.progress = 0.25;
        sonar::Echo short_route;
        short_route.total_path_m = 4;
        short_route.travel_time_s = 4 / model.config.settings.sound_speed_m_s;
        short_route.outbound_path_m = 1;
        short_route.return_path_m = 3;
        short_route.path = {{{0, 0, 0}, 0}, {{1, 0, 0}, 2}, {{0, 0, 0}, 0}};
        short_route.in_receive_window = true;
        short_route.relative_intensity = 1;
        check(viewer::return_fraction(short_route) == 0.25,
              "return phase follows outbound distance rather than half the full route");
        check(model.playback_time_s() == model.progress * 2 * model.config.settings.max_range_m /
                                             model.config.settings.sound_speed_m_s,
              "simultaneous returns share the full receiver window clock");
        check(model.route_fraction(short_route) == 1,
              "a short route is already received while longer routes may still travel");
        model.select(0);
        check(model.progress == 0.25, "inspecting a return does not rewind the shared ping clock");
        const auto saved_ping = model.ping;
        const auto saved_channel = model.channel;
        model.channel = viewer::Channel::Combined;
        model.ping.echoes = {short_route};
        check(model.arrived_count() == 1 && model.received_count() == 1,
              "common time counts only accepted arrivals");
        model.ping.echoes[0].in_receive_window = false;
        check(model.arrived_count() == 0 && model.received_count() == 0,
              "out-of-window geometry is not a received return");
        model.ping = saved_ping;
        model.channel = saved_channel;
        viewer::Model history({});
        history.wavefront_mode = true;
        history.set_scan_playing(true);
        history.tick(1);
        check(history.emitted_fronts.size() == 5,
              "illustrative scan emits distinct fronts on its cadence");
        const auto first_angle = history.emitted_fronts.front().angle_grad;
        const auto first_direction = history.emitted_fronts.front().geometry.rays.front().direction;
        const auto first_origin = history.emitted_fronts.front().geometry.origin_m;
        const double first_age = history.emitted_fronts.front().age_s;
        history.tick(.1);
        check(history.emitted_fronts.front().angle_grad == first_angle &&
                  history.emitted_fronts.front().age_s > first_age,
              "previous fronts age independently without rotating to the current head");
        near(history.emitted_fronts.front().geometry.rays.front().direction, first_direction,
             "emission direction is immutable");
        near(history.emitted_fronts.front().geometry.origin_m, first_origin,
             "emission origin is immutable");
        history.set_scan_playing(false);
        const double before_head_pause_age = history.emitted_fronts.front().age_s;
        const unsigned paused_head = history.ping.angle_grad;
        history.tick(.1);
        check(history.ping.angle_grad == paused_head &&
                  history.emitted_fronts.front().angle_grad == first_angle &&
                  history.emitted_fronts.front().age_s > before_head_pause_age,
              "stopping the head preserves emitted geometry and advancing pulse ages");
        history.playing = false;
        const auto paused_age = history.emitted_fronts.front().age_s;
        const auto paused_count = history.emitted_fronts.size();
        history.tick(2);
        check(history.emitted_fronts.size() == paused_count &&
                  history.emitted_fronts.front().age_s == paused_age,
              "pulse pause freezes ages and suppresses emissions while the head may turn");
        history.playing = true;
        history.tick(10);
        check(history.emitted_fronts.size() <= 32 &&
                  std::all_of(history.emitted_fronts.begin(), history.emitted_fronts.end(),
                              [&](const viewer::EmittedFront &front) {
                                  return front.age_s <= history.display_horizon_s() + 1e-12;
                              }),
              "expired fronts are removed and retained history is bounded");
        history.set_angle(30);
        check(history.emitted_fronts.empty(), "manual heading clears prior front history");
        history.loop_playback = true;
        history.playback_seconds = 5;
        history.progress = .2;
        history.tick(12);
        check(std::abs(history.progress - .6) < 1e-10 && history.playing,
              "auto replay preserves remainder across multiple cycles");
        viewer::Model paused_launch({});
        paused_launch.wavefront_mode = true;
        paused_launch.playing = false;
        paused_launch.progress = .4;
        paused_launch.set_scan_playing(true);
        const auto launch_heading = paused_launch.emitted_fronts.front().angle_grad;
        const auto launch_age = paused_launch.emitted_fronts.front().age_s;
        paused_launch.tick(1);
        check(paused_launch.emitted_fronts.size() == 1 &&
                  paused_launch.emitted_fronts.front().angle_grad == launch_heading &&
                  paused_launch.emitted_fronts.front().age_s == launch_age,
              "starting the rotating head while pulse-paused snapshots the existing front rather "
              "than rotating it");
        viewer::Model partitioned({});
        viewer::Model whole({});
        for (auto *state : {&partitioned, &whole}) {
            state->wavefront_mode = true;
            state->set_scan_playing(true);
        }
        whole.tick(1);
        for (int step = 0; step < 10; ++step)
            partitioned.tick(.1);
        check(whole.emitted_fronts.size() == partitioned.emitted_fronts.size(),
              "front emission count is independent of dt partition");
        for (std::size_t index = 0; index < whole.emitted_fronts.size(); ++index) {
            check(whole.emitted_fronts[index].angle_grad ==
                          partitioned.emitted_fronts[index].angle_grad &&
                      std::abs(whole.emitted_fronts[index].age_s -
                               partitioned.emitted_fronts[index].age_s) < 1e-10,
                  "front launch angles and ages are independent of frame rate");
        }
        const auto unchanged_range = history.config.settings.max_range_m;
        history.simulation_window_ms = 80;
        check(history.display_horizon_s() == .08 &&
                  history.config.settings.max_range_m == unchanged_range,
              "explicit display horizon never changes core receiver range");
        sonar::Echo proxy;
        proxy.total_path_m = 10;
        proxy.path = {{{0, 0, 0}, 0}, {{5, 0, 0}, 2}, {{0, 0, 0}, 0}};
        auto fading = history.config;
        fading.pool.wall_reflection = 0;
        check(viewer::route_transport_energy(fading, proxy, .4) > 0 &&
                  viewer::route_transport_energy(fading, proxy, .6) == 0,
              "transport marker proxy loses all energy at an absorbing contact");
        const auto inference_revision = model.estimate_revision;
        const auto inference_mask = model.estimate.retained_bins[0];
        const auto raw_reference = model.scan_reference;
        model.gain_db = 7;
        model.dynamic_range_db = 90;
        model.set_channel(viewer::Channel::Multipath);
        model.set_estimated_pool(true);
        check(model.estimated_pool && model.channel == viewer::Channel::Combined &&
                  model.gain_db == 7 && model.dynamic_range_db == 90,
              "Estimated pool selects combined input without changing raw gain/span");
        model.change_angle(1);
        check(model.estimate_revision == inference_revision &&
                  model.estimate.retained_bins[0] == inference_mask &&
                  model.scan_reference == raw_reference,
              "heading and display changes reuse the once-per-scan estimate");
        for (unsigned heading = 0; heading < 400; heading += 13) {
            for (std::size_t bin = 0; bin < model.scan[heading].size(); ++bin) {
                const auto &sample = model.scan[heading][bin];
                const double measured =
                    sample.direct_intensity + sample.multipath_intensity + sample.volume_intensity;
                const double shown = model.image_energy(heading, bin);
                check(shown == 0 || shown == measured, "inference display retains observed energy "
                                                       "without synthesizing or rescaling it");
            }
        }
        const auto scan_before_filter = model.scan_revision;
        const auto *bins_before_filter = model.scan[0].data();
        model.set_filter_strength(viewer::FilterStrength::Relaxed);
        check(model.filter_strength == viewer::FilterStrength::Relaxed &&
                  model.estimate_revision == inference_revision + 1 &&
                  model.scan_revision == scan_before_filter &&
                  model.scan[0].data() == bins_before_filter &&
                  model.scan_reference == raw_reference && model.gain_db == 7 &&
                  model.dynamic_range_db == 90,
              "changing filter strength refits the cached profiles without changing raw display");
        model.set_channel(viewer::Channel::Direct);
        check(!model.estimated_pool && model.gain_db == 7 && model.dynamic_range_db == 90,
              "selecting a truth-debug channel exits Estimated mode and preserves gain/span");
        const auto before_move_pose = model.config.pose;
        const auto before_move_angle = model.ping.angle_grad;
        const auto before_move_channel = model.channel;
        const auto before_move_revision = model.scan_revision;
        const auto before_move_estimate = model.estimate_revision;
        check(model.move_stationary({3, 2, 999}), "valid top-view move must apply");
        near(model.config.pose.position_m, {3, 2, before_move_pose.position_m.z},
             "top-view move preserves depth");
        near(model.draft.pose.position_m, model.config.pose.position_m,
             "move synchronizes configuration draft");
        check(model.scan_revision == before_move_revision + 1 &&
                  model.estimate_revision == before_move_estimate + 1 &&
                  model.filter_strength == viewer::FilterStrength::Relaxed &&
                  model.ping.angle_grad == before_move_angle &&
                  model.channel == before_move_channel &&
                  model.config.pose.roll_deg == before_move_pose.roll_deg &&
                  model.config.pose.pitch_deg == before_move_pose.pitch_deg &&
                  model.config.pose.yaw_deg == before_move_pose.yaw_deg,
              "move rebuilds one stationary scan and preserves angle/channel/orientation");
        const auto moved_revision = model.scan_revision;
        const auto *moved_scan = model.scan[0].data();
        const auto moved_pose = model.config.pose.position_m;
        check(!model.move_stationary({0, 2, 0}) && !model.move_stationary({std::nan(""), 2, 0}),
              "invalid top-view positions must be rejected");
        near(model.config.pose.position_m, moved_pose,
             "invalid move preserves the committed position");
        check(model.scan_revision == moved_revision && model.scan[0].data() == moved_scan,
              "invalid move preserves the previous scan cache");
        check(viewer::Model::route_steps == 120 && viewer::Model::route_step_seconds == 0.2,
              "route uses shorter steps while preserving its 24 second loop");
        const auto test_root = std::filesystem::temp_directory_path() /
            ("sonar-recording-" + std::to_string(
                std::chrono::steady_clock::now().time_since_epoch().count()));
        model.set_route_pattern(viewer::RoutePattern::FigureEight);
        const auto crossing = model.route_waypoint(0);
        near(crossing, model.route_waypoint(viewer::Model::route_steps / 2),
             "figure eight revisits its crossing on the opposite traversal");
        model.set_route_pattern(viewer::RoutePattern::WallPass);
        check(model.route_waypoint(0).y == model.route_waypoint(20).y,
             "wall pass holds its lateral distance");
        model.set_route_pattern(viewer::RoutePattern::Ellipse);
        model.start_live_test(test_root);
        check(model.test_recording() && model.live_test.samples == 1,
              "recording writes the initial scan");
        model.set_route_playing(true);
        model.tick(0.19);
        check(model.scan_revision == moved_revision && !model.route_scan_pending(),
              "route waits for the next short snapshot interval");
        model.tick(0.02);
        check(model.scan_revision == moved_revision && model.route_scan_pending(),
              "dispatching a route scan does not synchronously replace the displayed snapshot");
        model.set_angle(53);
        model.progress = 0.37;
        model.playing = false;
        model.draft.settings.transmit_duration_us = 33;
        const auto route_channel = model.channel;
        finish_route_job(model);
        check(model.scan_revision == moved_revision + 1 && model.ping.angle_grad == 53 &&
                  model.progress == 0.37 && !model.playing && model.channel == route_channel &&
                  model.config.pose.position_m.z == moved_pose.z &&
                  model.draft.settings.transmit_duration_us == 33 &&
                  model.filter_strength == viewer::FilterStrength::Relaxed,
              "async commit preserves current heading, playback, draft and channel without starving the scan");
        near(model.draft.pose.position_m, model.config.pose.position_m, "async commit synchronizes draft pose");
        for (std::size_t bin = 0; bin < model.ping.profile.size(); ++bin) {
            check(model.ping.profile[bin].direct_intensity == model.scan[53][bin].direct_intensity &&
                      model.ping.profile[bin].multipath_intensity == model.scan[53][bin].multipath_intensity,
                  "current ping is refreshed at commit if heading changed during background work");
        }
        check(model.live_test.samples == 2, "each installed route scan is recorded once");
        model.stop_live_test();
        const auto saved = model.live_test;
        model.load_latest_test(test_root);
        check(model.live_test.error.empty() && model.live_test.csv == saved.csv &&
                  model.live_test.samples == saved.samples &&
                  model.live_test.positions == saved.positions &&
                  std::abs(model.live_test.error_sum_m - saved.error_sum_m) < 1e-8,
              "loading the last local CSV reconstructs the live summary");
        std::filesystem::remove(saved.csv);
        std::filesystem::remove(saved.csv.parent_path());
        std::filesystem::remove(test_root);
        const auto before_pause = model.scan_revision;
        model.tick(0.2);
        check(model.route_scan_pending(), "next waypoint schedules one background scan");
        model.set_route_playing(false);
        finish_route_job(model);
        check(model.scan_revision == before_pause, "paused route discards a completed stale snapshot");
        model.set_route_playing(true);
        model.tick(0.2);
        const auto before_filter = model.scan_revision;
        model.set_filter_strength(viewer::FilterStrength::Strict);
        finish_route_job(model);
        check(model.scan_revision == before_filter && model.filter_strength == viewer::FilterStrength::Strict,
              "a filter change invalidates in-flight route inference without replacing raw profiles");
        model.tick(0.2);
        finish_route_job(model);
        check(model.scan_revision == before_filter + 1 && model.filter_strength == viewer::FilterStrength::Strict,
              "subsequent route work uses the current filter");
        model.tick(0.2);
        config = model.config;
        check(model.apply(config, model.ping.angle_grad), "explicit apply succeeds while route worker is busy");
        const auto applied_revision = model.scan_revision;
        finish_route_job(model);
        check(model.route_playing && model.scan_revision == applied_revision,
              "explicit apply resumes the scripted route and prevents a stale commit");
        model.set_route_playing(true);
        model.tick(0.2);
        check(model.move_stationary({3.2, 2.1, 0}), "manual movement supersedes in-flight route work");
        const auto manual_revision = model.scan_revision;
        finish_route_job(model);
        near(model.config.pose.position_m, {3.2, 2.1, moved_pose.z}, "stale worker cannot undo manual movement");
        check(model.scan_revision == manual_revision, "manual movement has only its one synchronous cache commit");
        model.set_route_playing(true);
        const auto before_stall = model.scan_revision;
        model.tick(0.2);
        model.tick(1.8);
        finish_route_job(model);
        check(model.scan_revision > before_stall && model.scan_revision <= before_stall + 2,
              "slow computation coalesces intermediate waypoints instead of queueing ten full scans");
        model.set_route_playing(false);
        finish_route_job(model);
        config = model.config;
        config.settings.max_range_m = 0.75;
        check(model.apply(config, 0) && model.echo() == nullptr,
              "empty results should be supported");
        model.cycle_echo(1);
        model.select_range(0.5);
        check(model.scan_reference == 0 && model.display_level(1) == 0,
              "empty scan normalization stays finite and dark");
        std::cout << "PASS: viewer cached state, pose-correct ghost, animation, selection, invalid "
                     "draft, empty results\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
