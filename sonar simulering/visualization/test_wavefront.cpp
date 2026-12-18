#include "wavefront.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {

void check(bool condition, const char *message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void near(double actual, double expected, const char *message) {
    check(std::abs(actual - expected) < 1e-9, message);
}

template <class Action> void rejects(Action action, const char *message) {
    try {
        action();
    } catch (const std::invalid_argument &) {
        return;
    }
    throw std::runtime_error(message);
}

void inside(const viewer::WavefrontFrame &frame, const sonar::Config &config) {
    for (const auto &sample : frame.points) {
        const auto p = sample.position_m;
        check(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) && p.x >= 0 &&
                  p.x <= config.pool.length_m && p.y >= 0 && p.y <= config.pool.width_m &&
                  p.z >= 0 && p.z <= config.pool.depth_m,
              "all ray and wall-seam points must remain finite and inside the pool");
    }
    for (const auto &link : frame.links) {
        check(link.first < frame.points.size() && link.second < frame.points.size(),
              "every topology index must identify an existing vertex");
    }
}

void normal_travel_and_clock() {
    sonar::Config config;
    const auto wave = viewer::make_wavefront(config, 0, 1, 1);
    check(wave.rays.size() == 1, "one ray should be cached independently of echo contacts");
    near(wave.duration_s(), 20.0 / 1480.0, "time window is one-way Rmax/c");
    const auto initial = wave.sample_at_time(0);
    near(initial.points.front().position_m.x, 5, "front starts at transmitter");
    const auto incident = wave.sample_at_time(2.0 / 1480.0);
    check(incident.points.size() == 1 && incident.points[0].segment_index == 0,
          "incident front uses the first forward leg");
    near(incident.points[0].position_m.x, 7, "incident traveled distance equals c*t");
    near(incident.points[0].direction.x, 1, "incident direction points toward xmax");
    near(sonar::length(incident.points[0].direction), 1, "direction is a unit vector");
    const auto reflected = wave.sample_at_time(7.0 / 1480.0);
    check(reflected.points.size() == 1 && reflected.points[0].segment_index == 1,
          "front continues along the reflected forward leg");
    near(reflected.points[0].position_m.x, 8, "reflected front travels 2 m back from xmax");
    near(reflected.points[0].direction.x, -1, "reflected vector reverses its normal component");
    const auto contact = wave.sample_at_time(5.0 / 1480.0);
    near(contact.points[0].direction.x, -1, "exact xmax contact uses outgoing direction");
    const auto late = wave.sample_at_time(16.0 / 1480.0);
    check(late.points.size() == 1, "front must persist past the final retained echo contact");
    near(late.points[0].position_m.x, 1, "front continues after its second physical reflection");
    const auto end = wave.sample_at_time(wave.duration_s());
    check(end.points.size() == 1, "range endpoint must retain every geometric ray");
    near(end.points[0].position_m.x, 5, "20 m propagation returns to the center");
    check(wave.sample_at_time(wave.duration_s() + 0.01).points.empty(),
          "front disappears only beyond the one-way range window");
    const auto before = wave.sample_at_time((5.0 - 1e-6) / 1480.0);
    const auto after = wave.sample_at_time((5.0 + 1e-6) / 1480.0);
    check(sonar::length(before.points[0].position_m - after.points[0].position_m) < 2e-6,
          "crossing a reflection time must not jump the front");
    const auto negative = viewer::make_wavefront(config, 200, 1, 1);
    const auto negative_contact = negative.sample_at_time(5.0 / 1480.0);
    near(negative_contact.points[0].direction.x, 1, "exact xmin contact uses outgoing direction");
    check(negative_contact.points[0].segment_index == 1,
          "exact contact with a minimum plane must count as reflected, like a maximum plane");
    rejects([&] { wave.sample_at_time(-0.01); }, "negative time must be rejected");
    rejects([&] { wave.sample_at_time(std::numeric_limits<double>::quiet_NaN()); },
            "non-finite time must be rejected");
    rejects([&] { viewer::make_wavefront(config, 400, 1, 1); }, "invalid angle must be rejected");
    rejects([&] { viewer::make_wavefront(config, 0, 0, 1); }, "zero resolution must be rejected");
    rejects([&] { viewer::make_wavefront(config, 0, 513, 513); },
            "oversized supplementary grid must be rejected");
    check(viewer::make_wavefront(config, 0, 101, 101).rays.size() == 10201,
          "geometric front resolution is independent of the core's 1024-ray quadrature cap");
}

void topology_and_wall_seams() {
    sonar::Config config;
    const auto grid = viewer::make_wavefront(config, 0, 3, 3);
    const auto before_wall = grid.sample_at_time(1.0 / 1480.0);
    check(before_wall.points.size() == 9 && before_wall.links.size() == 12,
          "regular fan has horizontal and vertical neighbor topology");
    for (const auto &sample : before_wall.points) {
        near(sonar::length(sample.position_m - config.pose.position_m), 1,
             "geometric fan expands at equal traveled distance");
    }
    config.pool.width_m = 10;
    config.pose.position_m.y = 5;
    config.settings.max_range_m = 30;
    const auto corner = viewer::make_wavefront(config, 50, 3, 1);
    const auto split = corner.sample_at_time(7.1 / 1480.0);
    const auto next = corner.sample_at_time(7.10001 / 1480.0);
    for (std::size_t ray = 0; ray < corner.rays.size(); ++ray) {
        near(sonar::length(split.points[ray].direction), 1,
             "oblique reflected propagation vectors remain unit length");
        const auto observed = (next.points[ray].position_m - split.points[ray].position_m) * 1e5;
        near(sonar::length(observed - split.points[ray].direction), 0,
             "direction arrows must agree with observed front motion after a corner");
    }
    inside(split, config);
    check(split.points.size() > corner.rays.size(),
          "neighbors spanning reflections must acquire wall-seam vertices");
    for (std::size_t i = corner.rays.size(); i < split.points.size(); ++i) {
        const auto &point = split.points[i];
        check(point.ray_id == std::numeric_limits<unsigned>::max(),
              "interpolated seam vertices are distinct from physical ray samples");
        const auto p = point.position_m;
        check(std::min({p.x, config.pool.length_m - p.x, p.y, config.pool.width_m - p.y, p.z,
                        config.pool.depth_m - p.z}) < 1e-9,
              "each additional seam vertex must touch a physical pool plane");
    }
    std::vector<bool> connected(split.points.size(), false);
    connected[0] = true;
    for (std::size_t pass = 0; pass < split.points.size(); ++pass) {
        for (const auto &link : split.links) {
            if (connected[link.first] || connected[link.second]) {
                connected[link.first] = connected[link.second] = true;
            }
        }
    }
    check(std::all_of(connected.begin(), connected.end(), [](bool value) { return value; }),
          "reflected grid patches must remain connected through wall seams");
    const auto triple = viewer::make_wavefront(config, 50, 1, 1);
    const double contact = std::sqrt(50.0) / 1480.0;
    const auto exact = triple.sample_at_time(contact);
    near(exact.points[0].position_m.x, 10, "simultaneous corner contact x");
    near(exact.points[0].position_m.y, 10, "simultaneous corner contact y");
    const auto beyond = triple.sample_at_time(contact + 0.1 / 1480.0);
    check(beyond.points[0].position_m.x < 10 && beyond.points[0].position_m.y < 10,
          "both axes must reflect after a simultaneous corner contact");
}

void independent_geometry_and_pose() {
    sonar::Config config;
    auto reference = viewer::make_wavefront(config, 0, 3, 3);
    config.settings.max_outward_hits = 1;
    config.pool.wall_reflection = 0;
    config.pool.floor_reflection = 0;
    config.pool.surface_reflection = 0;
    config.settings.volume_scatterers = 4096;
    config.settings.surface_model = sonar::SurfaceModel::Roughness;
    auto independent = viewer::make_wavefront(config, 0, 3, 3);
    const auto a = reference.sample_at_time(18.0 / 1480.0);
    const auto b = independent.sample_at_time(18.0 / 1480.0);
    check(a.points.size() == b.points.size(), "materials and echo budget must not erase geometry");
    for (std::size_t i = 0; i < a.points.size(); ++i) {
        near(sonar::length(a.points[i].position_m - b.points[i].position_m), 0,
             "ideal-mirror front is independent of echo energy and particles");
    }
    config = sonar::Config{};
    config.pose = {{4, 2, 1}, 23, -17, 41};
    config.settings.horizontal_rays = 3;
    config.settings.vertical_rays = 3;
    auto posed = viewer::make_wavefront(config, 23, 3, 3);
    const auto ping = sonar::simulate_ping(config, 23);
    for (const auto &echo : ping.echoes) {
        if (echo.outward_hits == 1) {
            const auto delta = echo.path[1].position_m - config.pose.position_m;
            near(sonar::length(posed.rays[echo.ray_id].direction -
                               delta * (1.0 / sonar::length(delta))),
                 0, "geometric launch transform must agree with the numerical core");
        }
    }
    config = sonar::Config{};
    config.pool = {100, 100, 100, 0.8, 0.7, 0.95};
    config.pose.position_m = {50, 50, 50};
    const auto no_contact = viewer::make_wavefront(config, 0, 3, 3);
    check(sonar::simulate_ping(config, 0).echoes.empty(),
          "no-contact fixture should have no echoes");
    check(no_contact.sample_at_time(0).points.size() == 9 &&
              no_contact.sample_at_time(no_contact.duration_s()).points.size() == 9,
          "the complete front must exist even when no surface lies within range");
}

void dense_front_continuity() {
    sonar::Config config;
    config.pose = {{4, 2, 1}, 13, -9, 31};
    const auto dense = viewer::make_wavefront(config, 37);
    check(dense.rays.size() == 6144,
          "default grid must substantially increase vertical resolution");
    auto previous = dense.sample_at_time(0);
    const double step_m = dense.max_range_m / 100;
    for (unsigned step = 1; step <= 100; ++step) {
        const auto frame = dense.sample_at_time(dense.duration_s() * step / 100);
        check(frame.points.size() >= dense.rays.size(),
              "every ray must remain present throughout the complete playback window");
        inside(frame, config);
        for (std::size_t ray = 0; ray < dense.rays.size(); ++ray) {
            check(frame.points[ray].ray_id == ray,
                  "stable ray indices must precede any interpolated seam vertices");
            check(sonar::length(frame.points[ray].position_m - previous.points[ray].position_m) <=
                      step_m + 1e-9,
                  "ray trajectories cannot jump faster than sound speed at reflections");
            check(std::isfinite(frame.points[ray].relative_energy) &&
                      frame.points[ray].relative_energy >= 0 &&
                      frame.points[ray].relative_energy <=
                          previous.points[ray].relative_energy + 1e-14,
                  "physical-ray transport energy must remain finite and weaken monotonically");
        }
        previous = frame;
    }
    config.pool = {0.01, 0.01, 0.01, 0.8, 0.7, 0.95};
    config.pose = {{0.005, 0.005, 0.005}, 37, 22, 14};
    config.settings.max_range_m = 50;
    const auto many_bounces = viewer::make_wavefront(config, 0, 1, 2);
    const auto frame = many_bounces.sample_at_time(many_bounces.duration_s());
    check(frame.points.size() > 100, "small-pool fixture should exercise many folded chord seams");
    inside(frame, config);
}

void relative_transport_energy() {
    sonar::Config config;
    config.settings.absorption_per_m = 0.1;
    config.settings.backscatter_fraction = 0;
    config.pool = {100, 100, 100, 1, 1, 1};
    config.pose.position_m = {50, 50, 50};
    const auto free = viewer::make_wavefront(config, 0, 1, 1);
    near(free.sample_at_time(0).points[0].relative_energy, 1, "initial transport energy is one");
    near(free.sample_at_time(0.5 / 1480).points[0].relative_energy, std::exp(-0.05),
         "one-way intensity attenuation uses exp(-m*s), not a doubled pressure coefficient");
    near(free.sample_at_time(2.0 / 1480).points[0].relative_energy, std::exp(-0.2) / 4,
         "free propagation combines absorption and inverse-square spreading");
    config = sonar::Config{};
    config.settings.absorption_per_m = 0;
    config.settings.backscatter_fraction = 0;
    const auto reflected = viewer::make_wavefront(config, 0, 1, 1);
    near(reflected.sample_at_time(5.0 / 1480).points[0].relative_energy, 0.8 / 25,
         "exact high-wall contact includes its coherent energy loss");
    near(reflected.sample_at_time(15.0 / 1480).points[0].relative_energy, 0.8 * 0.8 / 225,
         "low and high wall losses both accumulate");
    const auto low = viewer::make_wavefront(config, 200, 1, 1);
    near(low.sample_at_time(5.0 / 1480).points[0].relative_energy, 0.8 / 25,
         "exact low-wall contact also includes its loss");
    config.pose.pitch_deg = 90;
    const auto vertical = viewer::make_wavefront(config, 0, 1, 1);
    near(vertical.sample_at_time(1.5 / 1480).points[0].relative_energy, 0.7 / (1.5 * 1.5),
         "downward ray first crosses the floor coefficient");
    near(vertical.sample_at_time(4.5 / 1480).points[0].relative_energy, 0.7 * 0.95 / (4.5 * 4.5),
         "next vertical contact crosses the different surface coefficient");
    near(vertical.sample_at_time(7.5 / 1480).points[0].relative_energy,
         0.7 * 0.95 * 0.7 / (7.5 * 7.5),
         "subsequent floor contact is counted separately from the surface");
    config = sonar::Config{};
    config.settings.absorption_per_m = 0;
    config.settings.surface_model = sonar::SurfaceModel::Roughness;
    config.settings.surface_roughness_m = 0.0002;
    const double wavelength = config.settings.sound_speed_m_s / config.settings.frequency_hz;
    const double sigma = 4 * 3.14159265358979323846 * 0.0002 / wavelength;
    near(viewer::make_wavefront(config, 0, 1, 1)
             .sample_at_time(5.0 / 1480)
             .points[0]
             .relative_energy,
         0.8 * std::exp(-sigma * sigma) / 25,
         "rough surfaces attenuate coherent continuation with the energy roughness factor");
    config.settings.surface_model = sonar::SurfaceModel::Legacy;
    config.settings.backscatter_fraction = 0;
    config.pool.width_m = 10;
    config.pose.position_m.y = 5;
    const auto corner = viewer::make_wavefront(config, 50, 1, 1);
    const double past_corner = std::sqrt(50.0) + 1e-8;
    near(corner.sample_at_time(past_corner / 1480).points[0].relative_energy,
         0.8 * 0.8 / (past_corner * past_corner),
         "a corner accumulates both reflecting face losses");
    config.pool.wall_reflection = 0;
    const auto absorbing = viewer::make_wavefront(config, 0, 3, 3);
    const auto dark = absorbing.sample_at_time(10.0 / 1480);
    for (std::size_t ray = 0; ray < absorbing.rays.size(); ++ray) {
        near(dark.points[ray].relative_energy, 0,
             "zero coherent survival darkens but does not remove rays");
    }
    inside(dark, config);
    for (const auto &sample : dark.points) {
        check(std::isfinite(sample.relative_energy) && sample.relative_energy >= 0,
              "physical and interpolated seam energy must remain finite and nonnegative");
    }
    config.pool.wall_reflection = 1;
    const auto unit = viewer::make_wavefront(config, 0, 1, 1);
    near(unit.sample_at_time(16.0 / 1480).points[0].relative_energy, 1.0 / 256,
         "unit material survival leaves only geometric spreading");
}

void extended_horizon_and_reuse() {
    sonar::Config config;
    const auto wave = viewer::make_wavefront(config, 0, 3, 3);
    check(wave.sample_at_time(0.05).points.empty(), "default lifetime remains Rmax/c");
    near(wave.duration_s(0.1), 0.1, "explicit physical horizon is independent of receiver range");
    const auto extended = wave.sample_at_time(0.05, 0.1);
    check(extended.points.size() >= wave.rays.size(),
          "longer diagnostic horizon retains the folded front");
    inside(extended, config);
    check(wave.max_range_m == 20 && config.settings.max_range_m == 20,
          "explicit horizon must not modify receiver range configuration");
    viewer::WavefrontFrame reused;
    wave.sample_into(0.05, reused, 0.1);
    check(reused.points.size() == extended.points.size() && reused.links == extended.links,
          "in-place sampling preserves mesh topology");
    for (std::size_t index = 0; index < extended.points.size(); ++index) {
        near(sonar::length(reused.points[index].position_m - extended.points[index].position_m), 0,
             "in-place and returned-frame geometry agree");
        near(reused.points[index].relative_energy, extended.points[index].relative_energy,
             "in-place and returned-frame transport energy agree");
    }
    const auto point_capacity = reused.points.capacity();
    const auto link_capacity = reused.links.capacity();
    wave.sample_into(0.101, reused, 0.1);
    check(reused.points.empty() && reused.links.empty() &&
              reused.points.capacity() == point_capacity &&
              reused.links.capacity() == link_capacity,
          "expired reusable frames clear contents while retaining capacity");
    rejects([&] { wave.sample_at_time(0, -0.1); }, "negative horizon must be rejected");
    rejects([&] { wave.sample_at_time(0, 0.1001); }, "horizon above 100 ms must be rejected");
    rejects([&] { wave.sample_at_time(0, 0.0001); },
            "explicit horizon below 1 ms must be rejected");
    config.pool = {0.01, 0.01, 0.01, 0.8, 0.7, 0.95};
    config.pose = {{0.005, 0.005, 0.005}, 37, 22, 14};
    config.settings.sound_speed_m_s = 10000;
    const auto small = viewer::make_wavefront(config, 0, 1, 2);
    const auto many_seams = small.sample_at_time(0.1, 0.1);
    check(many_seams.points.size() > 4096,
          "extended horizon exercises seam counts beyond the old guard");
    inside(many_seams, config);
}

void diffuse_transport() {
    sonar::Config config;
    config.settings.absorption_per_m = 0;
    config.settings.surface_model = sonar::SurfaceModel::Legacy;
    config.settings.backscatter_fraction = 0.25;
    config.pool.wall_reflection = 0.8;
    const double c = config.settings.sound_speed_m_s;
    auto front = viewer::make_wavefront(config, 0, 1, 1);
    viewer::WavefrontFrame frame;
    front.sample_into(4.9 / c, frame, 0, true);
    check(frame.diffuse.empty() && !frame.centre_split, "no scattering before the first contact");
    front.sample_into(5.5 / c, frame, 0, true);
    check(frame.diffuse.size() == viewer::diffuse_directions && frame.centre_split,
          "wall launches a complete diffuse hemisphere");
    near(frame.centre_split->specular, 0.6, "legacy specular share");
    near(frame.centre_split->diffuse, 0.2, "legacy diffuse share");
    double sum = 0;
    for (const auto &p : frame.diffuse) {
        check(p.position_m.x < 10, "wall scatters into water");
        near(sonar::length(p.position_m - sonar::Vec3{10, 2.5, 1.5}), 0.5,
             "secondary samples use remaining travel time");
        sum += p.relative_energy;
    }
    near(sum * 25, 0.2, "weights conserve the diffuse budget independently of sample count");
    near(frame.points.front().relative_energy * 5.5 * 5.5 + sum * 25, 0.8,
         "the incident ray does not pay the diffuse loss twice");
    front.sample_into(7 / c, frame, 0, true);
    check(!frame.diffuse.empty() && frame.diffuse.size() < viewer::diffuse_directions,
          "floor and surface clip outgoing diffuse samples");
    for (const auto &p : frame.diffuse) {
        check(p.position_m.z >= 0 && p.position_m.z <= 3, "diffuse samples remain inside the pool");
    }
    front.sample_into(5.5 / c, frame);
    check(frame.diffuse.empty() && !frame.centre_split, "disabling overlay clears old samples");

    config.settings.surface_model = sonar::SurfaceModel::Roughness;
    config.settings.surface_roughness_m = 0;
    front = viewer::make_wavefront(config, 0, 1, 1);
    front.sample_into(5.5 / c, frame, 0, true);
    check(frame.diffuse.empty(), "perfectly smooth wall has no diffuse branch");
    front.boxes = {{{7, 2, 1}, {8, 3, 2}, 0.75, sonar::ObstacleShape::Box, 1, 0, 0.0004}};
    front.sample_into(2.4 / c, frame, 0, true);
    viewer::FrontTraceCache cache;
    viewer::WavefrontFrame cached;
    front.sample_into(2.4 / c, cached, 0, true, &cache, true);
    check(!cached.diffuse.empty() && cached.diffuse.size() < frame.diffuse.size(),
          "sparse display uses a subset of the hemisphere");
    front.sample_into(1.0 / c, cached, 0, true, &cache);
    check(cached.diffuse.empty(), "rewinding before contact hides cached scattering");
    front.sample_into(2.4 / c, cached, 0, true, &cache);
    check(cached.diffuse.size() == frame.diffuse.size() && cached.links == frame.links,
          "full display restores clipped samples after sparse mode");
    for (std::size_t i = 0; i < frame.diffuse.size(); ++i) {
        near(sonar::length(cached.diffuse[i].position_m - frame.diffuse[i].position_m), 0,
             "cached scatter position");
        near(cached.diffuse[i].relative_energy, frame.diffuse[i].relative_energy,
             "cached scatter energy");
    }
    check(!frame.diffuse.empty() && frame.centre_split &&
          frame.centre_split->specular + frame.centre_split->diffuse <= 0.75,
          "local object roughness overrides the pool");
    for (const auto &p : frame.diffuse) {
        check(p.position_m.x < 7, "solid scatters outwards");
    }
    auto &box = front.boxes.front();
    box.roughness_m = 0;
    const auto energy = [&](sonar::ObstacleShape shape) {
        box.shape = shape;
        return front.sample_at_time(4 / c).points.front().relative_energy;
    };
    const double flat = energy(sonar::ObstacleShape::Box);
    near(energy(sonar::ObstacleShape::Cylinder), flat / 5, "cylinder spreads in one dimension");
    near(energy(sonar::ObstacleShape::Sphere), flat / 25, "sphere spreads in two dimensions");
}

void mixed_scene_continuity() {
    sonar::Config config;
    config.pose.position_m = {5, 2.5, 1.5};
    auto front = viewer::make_wavefront(config, 0, 3, 13);
    const double time = 9.0 / front.sound_speed_m_s;
    auto clear = front.sample_at_time(time);
    check(clear.points.size() > front.rays.size(), "fixture spans pool seams");
    front.boxes.push_back({{1, 1, 1}, {2, 2, 2}});
    const auto distant = front.sample_at_time(time);
    check(clear.links == distant.links && clear.points.size() == distant.points.size(),
          "distant solid cannot punch holes in folded wall seams");
    for (std::size_t i = 0; i < clear.points.size(); ++i) {
        near(sonar::length(clear.points[i].position_m - distant.points[i].position_m), 0,
             "unobstructed rays agree on both tracing paths");
    }

    auto convex = viewer::make_wavefront(config, 0, 3, 1);
    convex.boxes.push_back({{6.9, 2.4, 1.4}, {7.1, 2.6, 1.6}, 0.7, sonar::ObstacleShape::Sphere});
    const auto spread = convex.sample_at_time(4 / convex.sound_speed_m_s);
    check(spread.points.size() == 3 && spread.links.empty() &&
          std::all_of(spread.points.begin(), spread.points.end(),
                      [](const auto &p) { return p.segment_index == 1; }),
          "keep divergent sphere reflections without drawing stretched chords");
}

void box_reflection_and_shadow() {
    sonar::Config config;
    config.obstacle_count = 1;
    config.pose.position_m = {1, 2.5, 2.3};
    config.settings.absorption_per_m = 0;
    config.settings.backscatter_fraction = 0;
    const auto front = viewer::make_wavefront(config, 0, 1, 1);
    const double c = config.settings.sound_speed_m_s;
    const auto incident = front.sample_at_time(1.9 / c).points.front();
    const auto reflected = front.sample_at_time(2.4 / c).points.front();
    near(incident.position_m.x, 2.9, "front approaches near box face at x=3");
    near(reflected.position_m.x, 2.6, "front reflects 0.4 m back from the box");
    near(reflected.direction.x, -1, "instantaneous arrow reverses direction at the box");
    near(reflected.relative_energy, sonar::obstacle_reflection / (2.4 * 2.4),
         "front picks up box reflection loss");
    check(reflected.segment_index == 1, "box counts as a front reflection");

    const auto spread = viewer::make_wavefront(config, 0, 1, 11).sample_at_time(2.4 / c);
    check(std::any_of(spread.points.begin(), spread.points.end(), [](const auto &p) {
              return p.position_m.x > 3 && p.direction.x > 0;
          }), "rays passing above or below the box continue forward");
    for (const auto &edge : spread.links) {
        const auto &a = spread.points[edge.first];
        const auto &b = spread.points[edge.second];
        check(a.direction.x * b.direction.x > 0, "shadow boundary cannot bridge opposing branches");
    }
}

} // namespace

int main() {
    try {
        normal_travel_and_clock();
        topology_and_wall_seams();
        independent_geometry_and_pose();
        dense_front_continuity();
        relative_transport_energy();
        extended_horizon_and_reuse();
        box_reflection_and_shadow();
        mixed_scene_continuity();
        diffuse_transport();
        std::cout << "PASS: full-window geometric travel, continuous reflections, wall seams, "
                     "pose, coherent transport energy, extended horizon, reuse and bounds\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
