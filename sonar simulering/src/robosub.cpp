#include "sonar/robosub.hpp"

#include <cmath>
#include <array>
#include <random>
#include <stdexcept>

namespace sonar {
namespace {

constexpr double pi = 3.14159265358979323846;

// Metres, +X right and +Y up on the handbook maps. Station coordinates are
// approximate. Local +X runs along a gate and local -Y points into the course.
struct Station {
    RoboSubCourse &course;
    double x, y, yaw;

    Station(RoboSubCourse &scene, double x_m, double y_m, double angle)
        : course(scene), x(x_m), y(y_m), yaw(angle) {
        if (!scene.seed) return;
        // Translate the entire assembly, including its scoring centre. A
        // bounded disk keeps each centre inside its original course sector.
        std::mt19937 rng(scene.seed + 7919U * static_cast<unsigned>(scene.solids.size()));
        const double direction = 2 * pi * rng() / rng.max();
        const double radius = 0.20 * std::sqrt(double(rng()) / rng.max());
        x += radius * std::cos(direction);
        y += radius * std::sin(direction);
    }

    void part(CoursePart kind, Vec3 offset, Vec3 size, ObstacleShape shape = ObstacleShape::Box,
              double turn = 0) const {
        const double c = std::cos(yaw), s = std::sin(yaw);
        const Vec3 center{x + offset.x * c - offset.y * s, y + offset.x * s + offset.y * c, offset.z};
        const auto half = size * 0.5;
        course.solids.push_back({center - half, center + half, 0.52, shape,
                                 std::cos(yaw + turn), std::sin(yaw + turn), 0.00014});
        course.parts.push_back(kind);
    }

    void post(CoursePart kind, double dx, double dy, double bottom, double top, double diameter) const {
        part(kind, {dx, dy, (bottom + top) / 2}, {diameter, diameter, top - bottom},
             ObstacleShape::Cylinder);
    }

    void gate() const {
        course.stations.push_back({CoursePart::Gate, {x, y, 0}});
        constexpr auto kind = CoursePart::Gate;
        constexpr double top = course_depth - 0.10;
        part(kind, {0, 0, top}, {3.048, 0.027, 0.027});
        part(kind, {0, 0, top - 0.3048}, {0.0508, 0.006, 0.6096}, ObstacleShape::Plate);
        for (double side : {-1.0, 1.0}) {
            const double dx = side * (1.524 - 0.0381);
            post(kind, dx, 0, top - 1.524, top, 0.027);
            part(kind, {dx, 0, top - 0.762}, {0.0762, 0.0762, 1.2192});
            part(kind, {side * 0.76, 0, top - 0.1524}, {0.3048, 0.005, 0.3048}, ObstacleShape::Plate);
            post(kind, dx, 0, 0, top - 1.524, 0.005);
        }
    }

    void slalom() const {
        course.stations.push_back({CoursePart::SlalomRed, {x, y, 0}});
        // Figure on p. 47. The three dots on the overview represent the entire task.
        constexpr double offsets[]{0.45, -0.55, 0.05};
        constexpr double heights[]{0.68, 1.36, 0.94};
        for (int row = 0; row < 3; ++row) {
            for (int lane = -1; lane <= 1; ++lane) {
                const auto kind = lane == 0 ? CoursePart::SlalomRed : CoursePart::SlalomWhite;
                post(kind, offsets[row] + lane * 1.524, (1 - row) * 2.0029,
                     heights[row] - 0.45, heights[row] + 0.45, 0.0334);
            }
        }
    }

    void path() const {
        // The marker stands clear of the floor on two transverse feet (p. 54).
        part(CoursePart::Path, {0, 0, 0.23}, {1.20, 0.15, 0.006}, ObstacleShape::Plate);
        for (double dx : {-0.35, 0.35}) {
            post(CoursePart::Path, dx, 0, 0.02, 0.227, 0.022);
            part(CoursePart::Path, {dx, 0, 0.011}, {0.022, 0.32, 0.022});
        }
    }

    void open_bin(CoursePart kind, Vec3 base, double width, double height) const {
        constexpr double t = 0.009;
        part(kind, base + Vec3{0, 0, t / 2}, {width, width, t});
        for (double sign : {-1.0, 1.0}) {
            const double d = sign * (width - t) / 2;
            part(kind, base + Vec3{d, 0, height / 2}, {t, width, height});
            part(kind, base + Vec3{0, d, height / 2}, {width - 2 * t, t, height});
        }
    }

    void recon() const {
        course.stations.push_back({CoursePart::Recon, {x, y, 0}});
        constexpr auto kind = CoursePart::Recon;
        // Offset halves of a supported pipeline with staggered open crates.
        for (double end : {-1.0, 1.0}) {
            const double z = 0.40 + end * 0.15;
            part(kind, {end * 0.43, end * 0.15, z}, {0.86, 0.033, 0.033});
            post(kind, end * 0.86, end * 0.15, 0, z, 0.033);
            part(kind, {end * 0.86, end * 0.15, 0.017}, {0.033, 0.72, 0.033});
            for (double side : {-1.0, 1.0}) {
                const double dx = end * 0.43 - side * 0.16;
                const double dy = end * 0.15 + side * 0.27;
                part(kind, {dx, dy - side * 0.125, z}, {0.033, 0.31, 0.033});
                open_bin(kind, {dx, dy, z + 0.017}, 0.34, 0.26);
                post(kind, dx, dy - side * 0.22, z, z + 0.10, 0.065);
            }
        }
        post(kind, 0, -0.15, 0, 0.55, 0.033);
        part(kind, {0, 0, 0.55}, {0.033, 0.30, 0.033});
    }

    void deploy() const {
        course.stations.push_back({CoursePart::Deploy, {x, y, 0}});
        constexpr auto kind = CoursePart::Deploy;
        // Vertical panel with four open cutouts, approximated by rectangular gaps.
        const auto panel = [&](double left, double right, double bottom, double top) {
            part(kind, {(left + right) / 2, 0, (bottom + top) / 2},
                 {right - left, 0.008, top - bottom}, ObstacleShape::Plate);
        };
        panel(-0.30, 0.30, 0.55, 0.59);
        panel(-0.30, -0.05, 0.59, 0.71);
        panel(0.05, 0.13, 0.59, 0.71);
        panel(0.27, 0.30, 0.59, 0.71);
        panel(-0.30, 0.30, 0.71, 0.84);
        panel(-0.30, -0.27, 0.84, 0.98);
        panel(-0.13, 0.30, 0.84, 0.98);
        panel(-0.30, 0.30, 0.98, 1.01);
        panel(-0.30, -0.05, 1.01, 1.11);
        panel(0.05, 0.30, 1.01, 1.11);
        panel(-0.30, 0.30, 1.11, 1.15);
        for (double side : {-1.0, 1.0}) {
            post(kind, side * 0.315, 0, 0, 1.17, 0.03);
            part(kind, {side * 0.315, 0.14, 0.53}, {0.03, 0.28, 0.03});
        }
        post(CoursePart::Pinger, 0.58, 0.36, 0, 0.16, 0.06);
    }

    void restore() const {
        course.stations.push_back({CoursePart::Restore, {x, y, 0}});
        constexpr auto kind = CoursePart::Restore;
        const double radius = 1.35;
        const double apothem = radius * std::cos(pi / 8);
        for (int edge = 0; edge < 8; ++edge) {
            const double angle = edge * pi / 4;
            const double dx = apothem * std::cos(angle), dy = apothem * std::sin(angle);
            part(kind, {dx, dy, course_depth - 0.012},
                 {2 * radius * std::sin(pi / 8), 0.022, 0.022}, ObstacleShape::Box, angle + pi / 2);
            if (edge % 2 == 0) {
                part(kind, {dx, dy, course_depth - 0.17}, {0.305, 0.005, 0.305},
                     ObstacleShape::Plate, angle + pi / 2);
            }
        }
        part(kind, {0, 0, 0.64}, {0.60, 0.60, 0.02});
        for (double side : {-1.0, 1.0}) {
            open_bin(kind, {0, side * 0.43, 0.62}, 0.25, 0.11);
            part(kind, {side * 0.28, 0, 0.012}, {0.024, 1.20, 0.024});
            for (double end : {-1.0, 1.0}) {
                post(kind, side * 0.28, end * 0.28, 0.02, 0.63, 0.024);
            }
            post(kind, side * 0.13, -side * 0.13, 0.65, 0.70, 0.070);
            part(kind, {side * 0.13, side * 0.13, 0.6655}, {0.084, 0.084, 0.031});
        }
        post(CoursePart::Pinger, 0, 0, 0, 0.16, 0.06);
    }
};

RoboSubCourse build_course(bool finals, unsigned seed) {
    RoboSubCourse course;
    course.seed = seed;
    // Digitized station centres from the unscaled plan views on pp. 80 and 82.
    if (finals) {
        Station{course, 4.8, 18.5, 0.50}.gate();
        Station{course, 6.0, 16.7, -0.80}.path();
        Station{course, 11.0, 13.7, 0}.slalom();
        Station{course, 12.7, 10.8, -0.33}.path();
        Station{course, 20.0, 11.45, 1.02}.recon();
        Station{course, 20.1, 3.35, 0}.restore();
    } else {
        Station{course, 4.8, 19.25, 0}.gate();
        Station{course, 4.25, 17.5, 1.28}.path();
        Station{course, 3.0, 13.75, 0}.slalom();
        Station{course, 4.5, 11.1, -0.32}.path();
        Station{course, 10.5, 10.8, 1.10}.recon();
        Station{course, 4.0, 3.35, 0}.restore();
        // B1 and B2 face each other from opposite long sides.
        Station{course, 19.8, 18.85, 0}.gate();
        Station{course, 19.3, 17.5, 0.65}.path();
        Station{course, 15.8, 14.8, 0}.slalom();
        Station{course, 17.35, 12.4, 0.06}.path();
        Station{course, 23.1, 12.75, 1.05}.recon();
        Station{course, 21.65, 3.4, pi}.gate();
        Station{course, 21.1, 4.6, -0.62}.path();
        Station{course, 19.1, 7.15, pi}.slalom();
        Station{course, 17.65, 9.55, -0.62}.path();
        Station{course, 15.2, 9.35, 0.86}.recon();
    }
    Station{course, 10.0, 6.0, 0}.deploy();
    // C1, C2 and D stay in the water for both rounds. C2 has no gate.
    Station{course, 31.2, 19.0, 0}.gate();
    Station{course, 31.5, 17.4, -1.35}.path();
    Station{course, 34.6, 14.9, 0}.slalom();
    Station{course, 33.0, 12.45, -0.10}.path();
    Station{course, 27.8, 12.95, -1.10}.recon();
    Station{course, 28.0, 7.9, -0.22}.deploy();
    Station{course, 35.2, 3.25, 0}.restore();
    Station{course, 42.25, 18.9, 0}.gate();
    Station{course, 43.25, 17.3, -0.91}.path();
    Station{course, 44.65, 14.45, 0}.slalom();
    Station{course, 43.45, 12.0, 0.40}.path();
    Station{course, 40.4, 11.2, -0.52}.recon();
    Station{course, 42.5, 6.2, 0.20}.deploy();
    Station{course, 46.7, 3.25, 0}.restore();
    return course;
}

} // namespace

const RoboSubCourse &robosub_course(unsigned layout, unsigned seed) {
    if (!is_robosub(layout) || seed > course_variants)
        throw std::invalid_argument("Unknown RoboSub course or seed");
    static const auto courses = [] {
        std::array<std::array<RoboSubCourse, course_variants + 1>, 2> all;
        for (unsigned i = 0; i <= course_variants; ++i) {
            all[0][i] = build_course(false, i);
            all[1][i] = build_course(true, i);
        }
        return all;
    }();
    return courses[layout == robosub_2026_finals ? 1 : 0][seed];
}

void select_robosub_course(Config &config, unsigned layout) {
    const auto &course = robosub_course(layout);
    config.varied_obstacles = layout;
    config.obstacle_count = static_cast<unsigned>(course.solids.size());
    config.moving_obstacle_count = 0;
    config.pool.length_m = course_length;
    config.pool.width_m = course_width;
    config.pool.depth_m = course_depth;
    config.pool_fixture = 0;
    config.pose.position_m = {4.45, 21.60, 1.0};
    config.pose.yaw_deg = -90;
    config.pose.pitch_deg = 0;
    config.pose.roll_deg = 0;
}

} // namespace sonar
