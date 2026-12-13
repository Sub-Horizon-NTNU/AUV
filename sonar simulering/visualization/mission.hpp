#pragma once

#include "inference.hpp"
#include "sonar/robosub.hpp"

namespace viewer {

enum class MissionPhase { Idle, Calibrate, Transit, Sweep, Complete, Stopped };
struct TaskZone {
    const char *name;
    sonar::CoursePart kind;
    PointXY prior;       // Approximate centre in pool metres, independent of scoring.
    double stand_off_m;
    double search_radius_m;
};
struct Hypothesis {
    PointXY point;
    double score;        // Ranking only, not a calibrated probability.
    unsigned support;
};
struct TaskResult {
    std::string outcome;
    std::optional<PointXY> candidate;
    std::optional<double> error_m, fix_error_m;
    unsigned attempts{}, hypotheses{};
    double time_s{};
};
struct Mission {
    MissionPhase phase{MissionPhase::Idle};
    bool paused{};
    unsigned layout{}, task{}, headings{}, retries{}, replans{}, relocalizations{};
    double speed_limit{0.35}, speed{}, seconds{}, pending_s{}, leg_m{}, hold_s{};
    PointXY position{}; // Sonar fix plus commanded motion, no truth corrections.
    std::vector<TaskZone> zones;
    std::vector<TaskResult> results;
    std::vector<PointXY> obstacles, path, trail;
    std::size_t next{};
    std::optional<PointXY> previous_stop;
    std::optional<std::array<PointXY, 2>> gate_posts;
    std::vector<Hypothesis> hypotheses;
    bool active() const {
        return phase == MissionPhase::Calibrate || phase == MissionPhase::Transit || phase == MissionPhase::Sweep;
    }
    const char *mode() const;
    void reset(unsigned course);
    bool plan(double clearance);
    PointXY command(double dt);
    void observe(const std::vector<EstimatedObject> &objects, double yaw_deg, const ScanProfiles &profiles);
};

} // namespace viewer
