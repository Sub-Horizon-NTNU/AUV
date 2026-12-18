#include "mission.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>

namespace viewer {
namespace {
double gap(PointXY a, PointXY b) {
    return std::hypot(a[0] - b[0], a[1] - b[1]);
}
using Part = sonar::CoursePart;
}

const char *Mission::mode() const {
    if (paused) return "Paused";
    if (active() && turn_to_deg) return "Turning";
    if (active() && scouting) return phase == MissionPhase::Transit ? scout_side : "Rescanning";
    if (active() && inspection_focus) return "Inspecting";
    switch (phase) {
    case MissionPhase::Idle: return "Ready";
    case MissionPhase::Calibrate: return "Calibrating";
    case MissionPhase::Transit: return retries ? "Repositioning" : "Transit";
    case MissionPhase::Sweep: return "Searching";
    case MissionPhase::Complete: return "Finished";
    case MissionPhase::Stopped: return "Stopped";
    }
    return "";
}

void Mission::reset(unsigned course) {
    const double limit = speed_limit;
    *this = {};
    speed_limit = limit;
    layout = course;
    // Coarse operator priors from the course plan. No component positions.
    const bool finals = layout == sonar::robosub_2026_finals;
    zones = {
        {"Gate", Part::Gate, {5,19}, 2.1, 1.9},
        {"Slalom", Part::SlalomRed, {finals ? 11. : 3.,14}, 3.8, 3.3},
        {"Recon", Part::Recon, {finals ? 20. : 10.,11}, 2.7, 1.9},
        {"Deploy", Part::Deploy, {10,6.5}, 2.2, 1.35},
        {"Restore", Part::Restore, {finals ? 20. : 4.,3}, 2.7, 1.9},
        {"Home", Part::Gate, {5,19}, 2.1, 1.9}
    };
    phase = MissionPhase::Calibrate;
}

bool Mission::plan(double clearance, bool scout) {
    // Multi-source Dijkstra from a ring of acceptable observation positions.
    // Unobserved space is traversable. Thin posts need a margin even for a point TX.
    constexpr double step = step_m;
    constexpr int width = grid_width, size = width * grid_height;
    const auto point = [](int i) -> PointXY {
        return {(i % width + 0.5) * step, (i / width + 0.5) * step};
    };
    const auto index = [](PointXY p) {
        return std::clamp(int(p[0] / step), 0, width-1) +
               width * std::clamp(int(p[1] / step), 0, grid_height-1);
    };
    const auto &zone = zones.at(task);
    // Prefer a lateral baseline relative to the blocked approach. At the
    // gate the measured post pair supplies a more precise tangent.
    PointXY tangent{position[1]-zone.prior[1], zone.prior[0]-position[0]};
    if (task == 1 && gate_posts) {
        const auto a = (*gate_posts)[0], b = (*gate_posts)[1];
        tangent = {a[0]-b[0], a[1]-b[1]};
    }
    const auto norm = std::hypot(tangent[0],tangent[1]);
    if (norm > 1e-6) tangent = {tangent[0]/norm,tangent[1]/norm};
    else tangent = {1,0};
    const int start = index(position);
    std::vector<bool> blocked(size);
    grid.assign(size, Cell::Unknown);
    std::vector<double> cost(size, std::numeric_limits<double>::infinity());
    std::vector<int> next_cell(size, -1);
    using Node = std::pair<double,int>;
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> queue;
    path.clear();
    next = 0;
    speed = 0;
    leg_m = 0;
    for (int i = 0; i < size; ++i) {
        const auto p = point(i);
        // Reserve the rough task footprints, also before their first detection.
        bool occupied = p[0] < clearance || p[0] > sonar::course_length - clearance ||
                        p[1] < clearance || p[1] > sonar::course_width - clearance;
        for (const auto &z : zones) {
            if (z.kind == Part::Gate && gate_posts) {
                // The central opening is usable only if both measured posts
                // leave enough room for the vehicle and pose margin.
                for (auto post : *gate_posts) occupied |= gap(p,post) < clearance;
            } else if (z.kind == Part::SlalomRed) {
                const double x = std::max(0.,std::abs(p[0]-z.prior[0])-2.05);
                const double y = std::max(0.,std::abs(p[1]-z.prior[1])-2.0);
                occupied |= std::hypot(x,y) < clearance;
            } else {
                occupied |= gap(p,z.prior) < z.stand_off_m - 0.85;
            }
        }
        for (auto obstacle : obstacles) {
            if (gap(p,obstacle) < clearance) { occupied = true; break; }
        }
        blocked[i] = occupied && i != start;
        if (blocked[i]) grid[i] = Cell::Blocked;
        if (occupied) continue;
        if (scout) {
            const double lateral = std::abs((p[0]-position[0])*tangent[0] + (p[1]-position[1])*tangent[1]);
            if (lateral < 0.9 || gap(p, position) > 3.5 ||
                std::any_of(scout_origins.begin(), scout_origins.end(),
                            [&](PointXY q) { return gap(p,q) < 0.85; })) continue;
        } else if (inspection_focus && previous_stop) {
            if (gap(p,*previous_stop) < 1.6 || gap(p,zone.prior) > zone.stand_off_m + 0.20) continue;
        } else if (std::abs(gap(p,zone.prior) - zone.stand_off_m) > 0.20 ||
                   (previous_stop && gap(p,*previous_stop) < 1.6)) continue;
        // On the return leg a side view can hide one upright behind the
        // other. Prefer a normal view of the previously measured opening.
        double view_cost = 0;
        if (scout) {
            // Penalize narrow strips by the pool boundary and favour a view
            // through the opening over a view from behind an upright.
            view_cost = std::max(0., 4. - std::min({p[0],p[1],sonar::course_length-p[0],
                                                   sonar::course_width-p[1]}));
            if (task == 1 && gate_posts) view_cost += gap(p,zones.front().prior);
        } else if (inspection_focus && previous_stop) {
            // Prefer a closer, oblique view. Clearance and reachability still
            // take precedence if only the outer observation ring is open.
            const auto f = *inspection_focus, a = *previous_stop;
            const double angle = std::atan2((a[0]-f[0])*(p[1]-f[1]) - (a[1]-f[1])*(p[0]-f[0]),
                                            (a[0]-f[0])*(p[0]-f[0]) + (a[1]-f[1])*(p[1]-f[1]));
            const double range = gap(p,f);
            if (range < std::max(1.8,clearance)) continue;
            view_cost = (2.5 * std::abs(range - 2.15) + 3 * std::abs(std::abs(angle)-0.96)) / step;
        } else if (zone.kind == Part::Gate && gate_posts) {
            const auto a = (*gate_posts)[0], b = (*gate_posts)[1];
            const PointXY mid{(a[0]+b[0])/2, (a[1]+b[1])/2};
            const double lateral = std::abs((p[0]-mid[0])*(a[0]-b[0]) +
                                            (p[1]-mid[1])*(a[1]-b[1])) / gap(a,b);
            view_cost = 3 * lateral / step;
        }
        cost[i] = view_cost;
        grid[i] = Cell::Goal;
        queue.emplace(view_cost,i);
    }
    while (!queue.empty()) {
        const auto [d,i] = queue.top();
        queue.pop();
        if (d > cost[i]) continue;
        if (grid[i] == Cell::Unknown) grid[i] = Cell::Expanded;
        if (i == start) break;
        for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
            const int j = i + dy * width + dx;
            if (j < 0 || j >= size || i % width + dx < 0 || i % width + dx >= width || blocked[j]) continue;
            if (dx && dy && (blocked[i + dx] || blocked[i + dy * width])) continue;
            const double value = d + (dx && dy ? 1.41421356237 : 1.);
            if (value >= cost[j]) continue;
            cost[j] = value;
            next_cell[j] = i;
            queue.emplace(value,j);
        }
    }
    if (!std::isfinite(cost[start])) return false;
    scouting = scout;
    for (int i = next_cell[start]; i >= 0; i = next_cell[i]) path.push_back(point(i));
    phase = MissionPhase::Transit;
    return true;
}

PointXY Mission::command(double dt) {
    if (next == path.size()) { speed = 0; return {}; }
    constexpr double acceleration = 0.18;
    const auto target = path[next];
    const double r = gap(position,target);
    const double remaining = r + 0.25 * static_cast<double>(path.size() - next - 1);
    const double limit = std::min(speed_limit, std::sqrt(2 * acceleration * remaining));
    speed = std::clamp(limit, speed - acceleration * dt, speed + acceleration * dt);
    const double step = std::min(r, dt * speed);
    if (step >= r) ++next;
    if (!r) return {};
    return {(target[0] - position[0]) * step / r, (target[1] - position[1]) * step / r};
}

void Mission::observe(const std::vector<EstimatedObject> &objects, double yaw_deg, const ScanProfiles &profiles) {
    hypotheses.clear();
    obstacles.clear();
    const double yaw = yaw_deg * 3.141592653589793 / 180;
    const auto &zone = zones.at(task);
    std::vector<Hypothesis> nearby;
    for (const auto &object : objects) {
        const auto &p = object.center_xy_m;
        PointXY q{position[0] + std::cos(yaw)*p[0] - std::sin(yaw)*p[1],
                  position[1] + std::sin(yaw)*p[0] + std::cos(yaw)*p[1]};
        if (object.support_angles < 2 || gap(q,position) < sonar::minimum_range_m) continue;
        if (gap(q,position) > 1.45 && object.echo_supported) obstacles.push_back(q);
        // Span broad, corroborated surfaces. Only measured edges constrain
        // travel. The shadow behind an edge is unobserved space.
        if (object.echo_supported && object.shadow_supported && object.contour) {
            const auto &edge = object.contour->edge;
            if (edge.size() >= 2 && gap(edge.front(),edge.back()) > 0.65) {
                for (auto v : edge) {
                    const PointXY e{position[0]+std::cos(yaw)*v[0]-std::sin(yaw)*v[1],
                                    position[1]+std::sin(yaw)*v[0]+std::cos(yaw)*v[1]};
                    if (gap(e,position)>1.45 && (obstacles.empty() || gap(e,obstacles.back())>0.2))
                        obstacles.push_back(e);
                }
            }
        }
        const double distance = gap(q, zone.prior);
        if (distance > zone.search_radius_m) continue;
        const double strength = std::min(1., object.support_angles / 8.) +
                                (object.echo_supported ? 0.35 : 0.) + (object.shadow_supported ? 0.15 : 0.);
        nearby.push_back({q, strength * std::exp(-0.5 * distance * distance), object.support_angles});
    }
    // Thin posts often cover only two bearings. Look for a strong local peak
    // on adjacent pings in the search zone, using only the mixed envelope.
    if (zone.kind == Part::Gate || zone.kind == Part::SlalomRed || zone.kind == Part::Recon) {
        std::array<std::optional<PointXY>,400> peaks{};
        for (unsigned h = 0; h < profiles.size(); ++h) {
            const auto &bins = profiles[h];
            const double angle = yaw + h * (3.141592653589793 / 200);
            double strongest = 0;
            for (std::size_t i = 4; i+4 < bins.size(); ++i) {
                const auto r = bins[i].center_range_m;
                if (r < sonar::minimum_range_m) continue;
                if (r > zone.stand_off_m + zone.search_radius_m + 1) break;
                const double v = bins[i].combined_intensity();
                if (v <= strongest || v <= bins[i-1].combined_intensity() ||
                    v < bins[i+1].combined_intensity() ||
                    v < 6 * (bins[i-4].combined_intensity()+bins[i+4].combined_intensity())) continue;
                const PointXY q{position[0]+r*std::cos(angle),position[1]+r*std::sin(angle)};
                if (gap(q,zone.prior) > zone.search_radius_m) continue;
                peaks[h] = q;
                strongest = v;
            }
        }
        for (unsigned h = 0; h < peaks.size(); ++h) {
            const auto &a = peaks[h], &b = peaks[(h+1)%peaks.size()];
            if (!a || !b || gap(*a,*b) > 0.16) continue;
            if (zone.kind == Part::Recon) {
                // A broad constant-range arc can supply dozens of unrelated
                // pairs. Do not count it as independent point features.
                unsigned same_range = 0;
                const double range = gap(*a,position);
                for (unsigned k = 0; k <= 24; ++k) {
                    const auto &p = peaks[(h+peaks.size()+k-12)%peaks.size()];
                    if (p && std::abs(gap(*p,position)-range)<0.08) ++same_range;
                }
                if (same_range >= 14) continue;
            }
            const PointXY q{((*a)[0]+(*b)[0])/2, ((*a)[1]+(*b)[1])/2};
            if (std::none_of(nearby.begin(),nearby.end(),[&](const auto &p){return gap(q,p.point)<0.19;}))
                nearby.push_back({q, 0.5, 2});
        }
    }
    // Only related features produce a shared centre. Unrelated peaks stay separate.
    if (zone.kind == Part::Gate) {
        double best = 0.45;
        std::optional<std::array<PointXY,2>> pair;
        for (std::size_t i = 0; i < nearby.size(); ++i) for (std::size_t j = 0; j < i; ++j) {
            const auto a = nearby[i].point, b = nearby[j].point;
            const double residual = std::abs(gap(a,b) - 2.97);
            if (residual > 0.35) continue;
            const PointXY centre{(a[0]+b[0])/2, (a[1]+b[1])/2};
            const double orientation = layout == sonar::robosub_2026_finals ? 0.5 : 0.;
            const double angle = std::abs(std::remainder(std::atan2(a[1]-b[1],a[0]-b[0])-orientation,
                                                         3.141592653589793));
            if (angle > 0.45) continue;
            const double score = 2. - residual - gap(centre,zone.prior) - angle;
            hypotheses.push_back({centre, score,
                                  nearby[i].support + nearby[j].support});
            if (score > best) {
                best = score;
                pair = std::array<PointXY,2>{a,b};
            }
        }
        if (pair && phase == MissionPhase::Sweep && task == 0) {
            gate_posts = pair;
            // Replace duplicate detections of the same uprights with the fit.
            obstacles.erase(std::remove_if(obstacles.begin(), obstacles.end(), [&](PointXY q) {
                return gap(q,(*pair)[0]) < 0.85 || gap(q,(*pair)[1]) < 0.85;
            }), obstacles.end());
        }
    } else if (zone.kind == Part::SlalomRed) {
        // Vote for the array centre from compatible measurements in different rows.
        for (const auto &post : nearby) for (int lane = -1; lane <= 1; ++lane) {
            const PointXY centre{post.point[0] - 1.524 * lane + 0.55, post.point[1]};
            if (gap(centre,zone.prior) > 1.2) continue;
            unsigned rows = 0, matches = 0;
            for (int side : {-1,0,1}) {
                const double x = centre[0] + (side == 1 ? 0.45 : side == 0 ? -0.55 : 0.05);
                const unsigned before = matches;
                for (int column : {-1,0,1}) {
                    const PointXY slot{x + 1.524*column, centre[1] + 2.0*side};
                    if (std::any_of(nearby.begin(), nearby.end(), [&](const auto &h) {
                        return gap(h.point,slot) < 0.28;
                    })) ++matches;
                }
                if (before != matches) ++rows;
            }
            if (rows >= 2 && matches >= 3)
                hypotheses.push_back({centre, matches - gap(centre,zone.prior), matches});
        }
    } else if (zone.kind == Part::Recon) {
        // Two ends of the raised structure, approximately one metre apart.
        for (std::size_t i = 0; i < nearby.size(); ++i) for (std::size_t j = 0; j < i; ++j) {
            const auto a = nearby[i].point, b = nearby[j].point;
            const double residual = std::abs(gap(a,b) - 1.);
            if (residual > 0.35) continue;
            const PointXY centre{(a[0]+b[0])/2, (a[1]+b[1])/2};
            // Reward a centre that explains the surrounding structure, not
            // just an isolated pair of bright returns on the near edge.
            double support = 0;
            for (const auto &p : nearby) {
                const double r = gap(p.point,centre);
                support += std::max(0.,1.-r*r);
            }
            const double score = nearby[i].score + nearby[j].score - residual + 0.35*support;
            hypotheses.push_back({centre, score,
                                  nearby[i].support + nearby[j].support});
        }
    } else {
        hypotheses = std::move(nearby);
    }
    std::sort(hypotheses.begin(), hypotheses.end(), [](const auto &a, const auto &b) {
        return a.score > b.score;
    });
}

void Mission::compare_views() {
    // Match centres in pool coordinates. The same station may produce
    // different echoes from the two sides. Never average distant alternatives.
    std::vector<Hypothesis> paired;
    for (const auto &b : hypotheses) {
        if (b.score < 0.45) continue;
        Hypothesis best{};
        for (const auto &a : first_view) {
            if (a.score < 0.45 || a.score < 0.5 * first_view.front().score) continue;
            const double separation = gap(a.point,b.point);
            if (separation > 0.5) continue;
            const double score = (a.score+b.score) / 2 - separation;
            if (score > best.score)
                best = {{(a.point[0]+b.point[0])/2, (a.point[1]+b.point[1])/2},
                        score, a.support+b.support};
        }
        if (best.score >= 0.45) paired.push_back(best);
    }
    std::sort(paired.begin(), paired.end(), [](const auto &a, const auto &b) { return a.score > b.score; });
    hypotheses = std::move(paired);
}

} // namespace viewer
