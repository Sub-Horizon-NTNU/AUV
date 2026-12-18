#pragma once

#include "sonar/simulator.hpp"

namespace sonar {

enum class CoursePart { Gate, Path, SlalomWhite, SlalomRed, Recon, Deploy, Restore, Pinger };

struct RoboSubCourse {
    unsigned seed{};
    struct StationCentre { CoursePart kind; Vec3 position; };
    std::vector<StationCentre> stations; // Simulation scoring only, in construction order.
    std::vector<ObstacleBox> solids;
    std::vector<CoursePart> parts; // Same order as solids, also used for the map legend.
};

inline constexpr double course_length = 50;
inline constexpr double course_width = 22.86;
inline constexpr double course_depth = 2.1336;

inline constexpr unsigned course_variants = 16;
const RoboSubCourse &robosub_course(unsigned layout, unsigned seed = 0);
void select_robosub_course(Config &config, unsigned layout);

} // namespace sonar
