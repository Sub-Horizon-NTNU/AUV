#include "sonar/simulator.hpp"
#include "sonar/robosub.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>

namespace sonar {
namespace {

constexpr double pi = 3.14159265358979323846;
constexpr double degrees_to_radians = pi / 180.0;
constexpr double reference_range_m = 1.0;

double advected_coordinate(double position, double drift, double period) {
    if (drift == 0) {
        return position;
    }
    const double wrapped = std::fmod(position + drift, period);
    return wrapped < 0 ? wrapped + period : wrapped;
}

void require_range(double value, double lower, double upper, const char *name) {
    if (!std::isfinite(value) || value < lower || value > upper) {
        throw std::invalid_argument(std::string(name) + " must be finite and in [" +
                                    std::to_string(lower) + ", " + std::to_string(upper) + "]");
    }
}

void require_count(unsigned value, unsigned lower, unsigned upper, const char *name) {
    if (value < lower || value > upper) {
        throw std::invalid_argument(std::string(name) + " must be in [" + std::to_string(lower) +
                                    ", " + std::to_string(upper) + "]");
    }
}

double coordinate(Vec3 value, unsigned axis) {
    switch (axis) {
    case 0:
        return value.x;
    case 1:
        return value.y;
    default:
        return value.z;
    }
}

Vec3 rotate(Vec3 direction, const Pose &pose) {
    const double roll = pose.roll_deg * degrees_to_radians;
    const double pitch = pose.pitch_deg * degrees_to_radians;
    const double yaw = pose.yaw_deg * degrees_to_radians;
    const Vec3 rolled{direction.x, std::cos(roll) * direction.y - std::sin(roll) * direction.z,
                      std::sin(roll) * direction.y + std::cos(roll) * direction.z};
    const Vec3 pitched{std::cos(pitch) * rolled.x + std::sin(pitch) * rolled.z, rolled.y,
                       -std::sin(pitch) * rolled.x + std::cos(pitch) * rolled.z};
    return {std::cos(yaw) * pitched.x - std::sin(yaw) * pitched.y,
            std::sin(yaw) * pitched.x + std::cos(yaw) * pitched.y, pitched.z};
}

using Hit = RayContact;

Vec3 inverse_obstacle_offset(const ObstacleBox &box, Vec3 v) {
    return {box.yaw_cos * v.x + box.yaw_sin * v.y,
            -box.yaw_sin * v.x + box.yaw_cos * v.y, v.z};
}

Hit pool_hit(Vec3 origin, Vec3 direction, const Pool &pool) {
    const std::array<double, 3> dimensions{pool.length_m, pool.width_m, pool.depth_m};
    std::array<double, 3> distances{};
    std::array<unsigned, 3> faces{};
    distances.fill(std::numeric_limits<double>::infinity());
    for (unsigned axis = 0; axis < 3; ++axis) {
        const double component = coordinate(direction, axis);
        if (std::abs(component) < 1e-14) {
            continue;
        }
        const double boundary = component > 0.0 ? dimensions[axis] : 0.0;
        distances[axis] = (boundary - coordinate(origin, axis)) / component;
        faces[axis] = 2 * axis + (component > 0.0 ? 1U : 0U);
    }

    const double nearest = *std::min_element(distances.begin(), distances.end());
    const double tie_tolerance = 1e-10 * std::max(1.0, nearest);
    Hit result{origin + direction * nearest, nearest, 0, Surface::WaterSurface};
    for (unsigned axis = 0; axis < 3; ++axis) {
        if (std::abs(distances[axis] - nearest) <= tie_tolerance) {
            result.mask = static_cast<std::uint8_t>(result.mask | (1U << faces[axis]));
            if (faces[axis] < static_cast<unsigned>(result.primary)) {
                result.primary = static_cast<Surface>(faces[axis]);
            }
            // Snap simultaneous contacts to exact planes, avoiding tiny negative next steps.
            if (axis == 0) {
                result.position_m.x = direction.x > 0.0 ? pool.length_m : 0.0;
            } else if (axis == 1) {
                result.position_m.y = direction.y > 0.0 ? pool.width_m : 0.0;
            } else {
                result.position_m.z = direction.z > 0.0 ? pool.depth_m : 0.0;
            }
        }
    }
    return result;
}

Hit curved_obstacle_hit(Vec3 origin, Vec3 direction, const ObstacleBox &box, unsigned id) {
    constexpr double eps = 1e-10;
    Hit hit{{}, std::numeric_limits<double>::infinity()};
    const auto center = (box.min_m + box.max_m) * 0.5;
    const auto offset = origin - center;
    const double radius = (box.max_m.x - box.min_m.x) / 2;
    const double height = (box.max_m.z - box.min_m.z) / 2;
    const bool sphere = box.shape == ObstacleShape::Sphere;
    const auto accept = [&](double distance, Vec3 normal) {
        if (distance >= -eps && distance < hit.distance_m && dot(direction, normal) < -eps) {
            distance = std::max(0.0, distance);
            hit = {origin + direction * distance, distance, 0, {}, id, box.reflection, normal,
                   box.roughness_m};
        }
    };
    const Vec3 d = sphere ? direction : Vec3{direction.x, direction.y, 0};
    const Vec3 o = sphere ? offset : Vec3{offset.x, offset.y, 0};
    const double a = dot(d, d), b = dot(o, d), c = dot(o, o) - radius * radius;
    const double discriminant = b * b - a * c;
    if (a > 1e-14 && discriminant > 0) {
        const double distance = (-b - std::sqrt(discriminant)) / a;
        if (sphere || std::abs(offset.z + distance * direction.z) <= height) {
            accept(distance, (o + d * distance) * (1 / radius));
        }
    }
    if (!sphere && std::abs(direction.z) > 1e-14) {
        const double sign = direction.z > 0 ? -1.0 : 1.0;
        const double distance = (sign * height - offset.z) / direction.z;
        const auto radial = o + d * distance;
        if (dot(radial, radial) <= radius * radius) {
            accept(distance, {0, 0, sign});
        }
    }
    return hit;
}

Vec3 rim_normal(const std::vector<Vec3> &rim, std::size_t i) {
    const auto edge = rim[(i + 1) % rim.size()] - rim[i];
    return Vec3{edge.y, -edge.x, 0} * (1 / length(edge));
}

Hit prism_hit(Vec3 origin, Vec3 direction, const ObstacleBox &box, unsigned id) {
    // Clip the ray interval against each outward-facing half-space.
    Hit miss{{}, std::numeric_limits<double>::infinity()};
    double entry = -miss.distance_m, exit = miss.distance_m;
    Vec3 normal{};
    unsigned facet = 0;
    const auto n = static_cast<unsigned>(box.rim.size());
    for (unsigned i = 0; i < n + 2; ++i) {
        const auto axis = i < n ? rim_normal(box.rim, i) : Vec3{0, 0, i == n ? -1.0 : 1.0};
        const auto point = i < n ? box.rim[i] : i == n ? box.min_m : box.max_m;
        const double speed = dot(direction, axis), gap = dot(point - origin, axis);
        if (std::abs(speed) < 1e-14) {
            if (gap <= 1e-10) return miss;
            continue;
        }
        const double t = gap / speed;
        if (speed < 0 && t > entry) {
            entry = t;
            normal = axis;
            facet = i + 1;
        }
        if (speed > 0) exit = std::min(t, exit);
        if (entry >= exit) return miss;
    }
    if (entry < -1e-10 || exit <= std::max(0.0, entry) + 1e-10) return miss;
    entry = std::max(0.0, entry);
    return {origin + direction * entry, entry, 0, {}, id, box.reflection, normal, box.roughness_m, facet};
}

Hit obstacle_hit(Vec3 origin, Vec3 direction, const ObstacleBox &box, unsigned id) {
    if (box.shape == ObstacleShape::Prism) return prism_hit(origin, direction, box, id);
    if (box.shape == ObstacleShape::Sphere || box.shape == ObstacleShape::Cylinder) {
        return curved_obstacle_hit(origin, direction, box, id);
    }
    const bool rotated = box.yaw_sin != 0 || box.yaw_cos != 1;
    const auto center = (box.min_m + box.max_m) * 0.5;
    const auto local_origin = rotated ? center + inverse_obstacle_offset(box, origin - center) : origin;
    const auto local_direction = rotated ? inverse_obstacle_offset(box, direction) : direction;
    constexpr double eps = 1e-10;
    double entry = -std::numeric_limits<double>::infinity();
    double exit = std::numeric_limits<double>::infinity();
    unsigned face = 0;
    for (unsigned axis = 0; axis < 3; ++axis) {
        const double speed = coordinate(local_direction, axis);
        const double start = coordinate(local_origin, axis);
        const double lo = coordinate(box.min_m, axis);
        const double hi = coordinate(box.max_m, axis);
        if (std::abs(speed) < 1e-14) {
            if (start <= lo + eps || start >= hi - eps) {
                return {{}, std::numeric_limits<double>::infinity()};
            }
            continue;
        }
        const double near = ((speed > 0 ? lo : hi) - start) / speed;
        const double far = ((speed > 0 ? hi : lo) - start) / speed;
        if (near > entry) {
            entry = near;
            face = 2 * axis + (speed < 0 ? 1U : 0U);
        }
        exit = std::min(exit, far);
    }
    if (entry < -eps || exit <= std::max(0.0, entry) + eps) {
        return {{}, std::numeric_limits<double>::infinity()};
    }
    const double distance = std::max(0.0, entry);
    if (rotated) {
        const double sign = face % 2 ? 1.0 : -1.0;
        const auto normal = face / 2 == 0 ? Vec3{sign, 0, 0}
                          : face / 2 == 1 ? Vec3{0, sign, 0} : Vec3{0, 0, sign};
        return {origin + direction * distance, distance, 0, static_cast<Surface>(face), id,
                box.reflection, rotate_obstacle_offset(box, normal), box.roughness_m};
    }
    return {origin + direction * distance, distance, static_cast<std::uint8_t>(1U << face),
            static_cast<Surface>(face), id, box.reflection, {}, box.roughness_m};
}

// Reject disjoint segments before doing local-space, slab or quadratic work.
// Yaw can swap the long and short extents of a thin plate. The horizontal
// half-sum bounds both rotated projections for every yaw.
struct SegmentBounds {
    Vec3 lo, hi;

    SegmentBounds(Vec3 a, Vec3 b)
        : lo{std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)},
          hi{std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)} {}

    bool overlaps(const ObstacleBox &box) const {
        constexpr double pad = 1e-9;
        if (lo.z > box.max_m.z + pad || hi.z < box.min_m.z - pad) {
            return false;
        }
        if (box.yaw_cos == 1 && box.yaw_sin == 0) {
            return lo.x <= box.max_m.x + pad && hi.x >= box.min_m.x - pad &&
                   lo.y <= box.max_m.y + pad && hi.y >= box.min_m.y - pad;
        }
        const auto center = (box.min_m + box.max_m) * 0.5;
        const auto half = box.max_m - center;
        const double radius = half.x + half.y + pad;
        return lo.x <= center.x + radius && hi.x >= center.x - radius &&
               lo.y <= center.y + radius && hi.y >= center.y - radius;
    }
};

} // namespace

Vec3 rotate_obstacle_offset(const ObstacleBox &box, Vec3 v) {
    return {box.yaw_cos * v.x - box.yaw_sin * v.y,
            box.yaw_sin * v.x + box.yaw_cos * v.y, v.z};
}

constexpr unsigned group_size = 8;

ObstacleQuery::ObstacleQuery(const std::vector<ObstacleBox> &scene, bool index) : scene_(scene) {
    if (!index || scene.size() < 32) return;
    groups_.reserve((scene.size() + group_size - 1) / group_size);
    for (unsigned i = 0; i < scene.size(); ++i) {
        const auto &box = scene[i];
        auto lo = box.min_m, hi = box.max_m;
        if (box.yaw_sin != 0 || box.yaw_cos != 1) {
            const auto center = (lo + hi) * 0.5;
            const auto half = hi - center;
            const double r = half.x + half.y;
            lo = {center.x - r, center.y - r, lo.z};
            hi = {center.x + r, center.y + r, hi.z};
        }
        if (i % group_size == 0) groups_.push_back({lo, hi});
        auto &g = groups_.back();
        g.lo = {std::min(g.lo.x, lo.x), std::min(g.lo.y, lo.y), std::min(g.lo.z, lo.z)};
        g.hi = {std::max(g.hi.x, hi.x), std::max(g.hi.y, hi.y), std::max(g.hi.z, hi.z)};
    }
}

template<class Visitor>
bool ObstacleQuery::visit(Vec3 start, Vec3 end, Visitor visit_candidate) const {
    const SegmentBounds bounds(start, end);
    const auto visit_group = [&](unsigned first, std::size_t last) {
        for (unsigned i = first; i < last; ++i)
            if (bounds.overlaps(scene_[i]) && visit_candidate(i)) return true;
        return false;
    };
    if (groups_.empty()) return visit_group(0, size());
    unsigned first = 0;
    for (const auto &g : groups_) {
        constexpr double pad = 1e-9;
        if (bounds.lo.x <= g.hi.x + pad && bounds.hi.x >= g.lo.x - pad &&
            bounds.lo.y <= g.hi.y + pad && bounds.hi.y >= g.lo.y - pad &&
            bounds.lo.z <= g.hi.z + pad && bounds.hi.z >= g.lo.z - pad &&
            visit_group(first, std::min<std::size_t>(first + group_size, size()))) return true;
        first += group_size;
    }
    return false;
}

RayContact next_contact(Vec3 origin, Vec3 direction, const Pool &pool,
                        const std::vector<ObstacleBox> &boxes) {
    return next_contact(origin, direction, pool, ObstacleQuery(boxes, false));
}

RayContact next_contact(Vec3 origin, Vec3 direction, const Pool &pool, const ObstacleQuery &boxes) {
    auto nearest = pool_hit(origin, direction, pool);
    boxes.visit(origin, nearest.position_m, [&](unsigned index) {
        const auto hit = obstacle_hit(origin, direction, boxes[index], index + 1);
        if (hit.distance_m < nearest.distance_m) nearest = hit;
        return false;
    });
    return nearest;
}

std::vector<ObstacleBox> obstacles_in_bounds(const std::vector<ObstacleBox> &boxes, Vec3 lo, Vec3 hi) {
    const SegmentBounds bounds(lo, hi);
    std::vector<ObstacleBox> candidates;
    for (const auto &box : boxes)
        if (bounds.overlaps(box)) candidates.push_back(box);
    return candidates;
}

bool obstacle_blocks_segment(const std::vector<ObstacleBox> &boxes, Vec3 start, Vec3 end) {
    return obstacle_blocks_segment(ObstacleQuery(boxes, false), start, end);
}

bool obstacle_blocks_segment(const ObstacleQuery &boxes, Vec3 start, Vec3 end) {
    if (boxes.empty()) {
        return false;
    }
    const auto delta = end - start;
    const double distance = length(delta);
    if (distance <= 1e-10) {
        return false;
    }
    const auto direction = delta * (1 / distance);
    return boxes.visit(start, end, [&](unsigned index) {
        return obstacle_hit(start, direction, boxes[index], index + 1).distance_m < distance - 1e-9;
    });
}

double beam_extent_scale(const Settings &settings) {
    return settings.beam_taper ? 2.0 : 1.0;
}

double beam_gain(const Settings &settings, double azimuth_offset_deg, double elevation_deg) {
    const double azimuth = std::abs(azimuth_offset_deg) / horizontal_beam_width_deg;
    const double elevation = std::abs(elevation_deg) / vertical_beam_width_deg;
    if (!settings.beam_taper) {
        return azimuth <= 0.5 + 1e-11 && elevation <= 0.5 + 1e-11 ? 1.0 : 0.0;
    }
    if (azimuth >= 1 || elevation >= 1) {
        return 0.0;
    }
    const double gain = std::cos(azimuth * pi / 2) * std::cos(elevation * pi / 2);
    return gain * gain;
}

namespace {

double beam_solid_angle(const Settings &settings) {
    const double horizontal = horizontal_beam_width_deg * degrees_to_radians;
    const double vertical = vertical_beam_width_deg * degrees_to_radians;
    if (!settings.beam_taper) {
        return horizontal * 2 * std::sin(vertical / 2);
    }
    // Integral of the separable power pattern against cos(elevation) dAz dEl.
    const double k = pi / vertical;
    return horizontal * std::sin(vertical) * k * k / (k * k - 1);
}

double reflection_coefficient(Surface surface, const Pool &pool) {
    if (surface == Surface::Floor) {
        return pool.floor_reflection;
    }
    if (surface == Surface::WaterSurface) {
        return pool.surface_reflection;
    }
    return pool.wall_reflection;
}

double contact_reflection(const Config &config, const Hit &hit, Surface face) {
    return hit.obstacle_id ? hit.obstacle_reflection : reflection_coefficient(face, config.pool);
}

double fan_offset(unsigned index, unsigned count, double width_deg) {
    return ((static_cast<double>(index) + 0.5) / static_cast<double>(count) - 0.5) * width_deg;
}

void accumulate_profile(const Config &config, const Echo &echo, std::vector<RangeBin> &profile) {
    if (!echo.in_receive_window) {
        return;
    }
    const double bin_width = config.settings.max_range_m / static_cast<double>(profile.size());
    // A causal rectangular transmitted pulse spreads the return after its geometric arrival.
    const double pulse_width_m =
        config.settings.sound_speed_m_s * config.settings.transmit_duration_us * 1e-6 / 2.0;
    const double start = echo.apparent_range_m;
    const double end = start + pulse_width_m;
    const auto first_bin = static_cast<std::size_t>(start / bin_width);
    const bool touches_hull = config.auv_body && std::any_of(echo.path.begin(), echo.path.end(),
        [&](const PathVertex &vertex) { return is_hull(config, vertex.obstacle_id); });
    for (std::size_t index = first_bin; index < profile.size(); ++index) {
        const double lower = static_cast<double>(index) * bin_width;
        if (lower >= end) {
            break;
        }
        const double upper = lower + bin_width;
        const double overlap =
            std::max(0.0, std::min(end, upper) - std::max({start, lower, minimum_range_m}));
        const double contribution = echo.relative_intensity * overlap / pulse_width_m;
        if (touches_hull) profile[index].hull_intensity += contribution;
        if (echo.kind == EchoKind::Volume) {
            profile[index].volume_intensity += contribution;
        } else if (echo.is_multipath()) {
            profile[index].multipath_intensity += contribution;
        } else {
            profile[index].direct_intensity += contribution;
        }
    }
}

void trace_ray(const Config &config, const ObstacleQuery &boxes,
               Vec3 direction, unsigned ray_id, double azimuth_deg,
               double elevation_deg, double ray_weight, Ping &ping) {
    std::vector<PathVertex> outward_path{{config.pose.position_m, 0}};
    Vec3 current = config.pose.position_m;
    double outward_distance = 0.0;
    double specular_energy = 1.0;

    for (unsigned hit_index = 1; hit_index <= config.settings.max_outward_hits; ++hit_index) {
        const Hit hit = next_contact(current, direction, config.pool, boxes);
        outward_distance += hit.distance_m;
        if (outward_distance > config.settings.max_range_m) {
            break;
        }
        outward_path.push_back({hit.position_m, hit.mask, false, hit.obstacle_id, hit.obstacle_reflection});
        const unsigned primary_axis = static_cast<unsigned>(hit.primary) / 2;
        const double incidence_cosine = std::abs(hit.mask ? coordinate(direction, primary_axis)
                                                         : dot(direction, hit.curved_normal));
        const auto response = contact_surface_response(config.settings, hit, incidence_cosine);
        const double terminal_energy = contact_reflection(config, hit, hit.primary) *
                                       (response.specular_return + response.diffuse_return);
        const double spreading_range = std::max(reference_range_m, outward_distance);
        // Two-way energy spreading (r_ref/r)^4, clipped inside the arbitrary 1 m reference.
        const double relative_intensity =
            ray_weight * specular_energy * specular_energy * terminal_energy *
            std::pow(reference_range_m / spreading_range, 4.0) *
            std::exp(-config.settings.absorption_per_m * 2.0 * outward_distance);
        // Squared continuation is retained from the restricted reciprocal model. With
        // receiver-aligned coherent energy consumed at earlier vertices, this is an
        // effective path-weight heuristic, not an exact transport integral.

        Echo echo{ray_id,
                  hit_index,
                  2 * hit_index - 1,
                  azimuth_deg,
                  elevation_deg,
                  2.0 * outward_distance,
                  2.0 * outward_distance / config.settings.sound_speed_m_s,
                  outward_distance,
                  relative_intensity,
                  outward_distance >= minimum_range_m &&
                      outward_distance < config.settings.max_range_m,
                  outward_path};
        for (std::size_t index = outward_path.size() - 1; index > 0; --index) {
            echo.path.push_back(outward_path[index - 1]);
        }
        accumulate_profile(config, echo, ping.profile);
        ping.echoes.push_back(std::move(echo));

        // Edge/corner ties use the lowest-numbered face for backscatter. Continuation
        // reflects across every tied plane; no edge diffraction is represented.
        if (hit.mask == 0) {
            specular_energy *= hit.obstacle_reflection *
                response.continuation;
            direction = reflect(direction, hit.curved_normal);
        }
        for (unsigned face = 0; face < 6; ++face) {
            if ((hit.mask & (1U << face)) == 0) {
                continue;
            }
            const auto continuing =
                contact_surface_response(config.settings, hit, std::abs(coordinate(direction, face / 2)));
            specular_energy *= contact_reflection(config, hit, static_cast<Surface>(face)) *
                               continuing.continuation;
            Vec3 normal{};
            if (face / 2 == 0) {
                normal.x = 1.0;
            } else if (face / 2 == 1) {
                normal.y = 1.0;
            } else {
                normal.z = 1.0;
            }
            direction = reflect(direction, normal);
        }
        current = hit.position_m;
        if (specular_energy == 0.0) {
            break;
        }
    }
}

std::pair<double, double> local_angles(Vec3 direction, const Pose &pose) {
    const Vec3 local{dot(direction, rotate({1, 0, 0}, pose)),
                     dot(direction, rotate({0, 1, 0}, pose)),
                     dot(direction, rotate({0, 0, 1}, pose))};
    return {std::atan2(local.y, local.x) / degrees_to_radians,
            std::atan2(local.z, std::hypot(local.x, local.y)) / degrees_to_radians};
}

double receiver_gain(Vec3 receiver_to_source, const Config &config, unsigned angle_grad) {
    const auto angles = local_angles(receiver_to_source, config.pose);
    return beam_gain(config.settings, std::remainder(angles.first - angle_grad * 0.9, 360.0),
                     angles.second);
}

double coherent_share(const Settings &settings, double mu, const Hit &hit = {}) {
    return settings.surface_model == SurfaceModel::Legacy && hit.obstacle_roughness_m < 0
               ? 1.0 - settings.backscatter_fraction
               : contact_surface_response(settings, hit, mu).coherent_share;
}

Vec3 face_normal(unsigned face) {
    const double sign = face % 2 ? 1.0 : -1.0;
    return face / 2 == 0 ? Vec3{sign, 0, 0} : face / 2 == 1 ? Vec3{0, sign, 0} : Vec3{0, 0, sign};
}

double specular_energy(const Config &config, double fraction, double survival, double total_m) {
    return fraction * survival *
           std::pow(reference_range_m / std::max(reference_range_m, total_m / 2), 4) *
           std::exp(-config.settings.absorption_per_m * total_m);
}

void receive_path(const Config &config, Ping &ping, std::vector<PathVertex> path, unsigned ray_id,
                  double azimuth_deg, double elevation_deg, unsigned outward_hits,
                  unsigned total_hits, double outbound_m, double return_m, double energy,
                  ReturnKind kind, double layer_ratio = 1.0) {
    const double total = outbound_m + return_m;
    double apparent = total / 2;
    if (kind == ReturnKind::Refracted) {
        const double inside = length(path[2].position_m - path[1].position_m);
        apparent += inside * (1 / layer_ratio - 1);
    }
    if (energy <= 0 || apparent > config.settings.max_range_m ||
        total_hits > config.settings.max_outward_hits) {
        return;
    }
    const auto arrival =
        local_angles(path[path.size() - 2].position_m - path.back().position_m, config.pose);
    Echo echo{ray_id,
              outward_hits,
              total_hits,
              azimuth_deg,
              elevation_deg,
              total,
              2 * apparent / config.settings.sound_speed_m_s,
              apparent,
              energy,
              apparent >= minimum_range_m && apparent < config.settings.max_range_m,
              std::move(path)};
    echo.return_kind = kind;
    echo.layer_speed_ratio = layer_ratio;
    echo.return_start_vertex = kind == ReturnKind::Refracted ? 2 : outward_hits;
    echo.outbound_path_m = outbound_m;
    echo.return_path_m = return_m;
    echo.arrival_azimuth_deg = arrival.first;
    echo.arrival_elevation_deg = arrival.second;
    accumulate_profile(config, echo, ping.profile);
    ping.echoes.push_back(std::move(echo));
}

// A flat wall's monostatic specular path is normal to the wall. Evaluate it
// independently of the angular grid used for diffuse and higher-order returns.
void receive_single_wall_specular(const Config &config, const ObstacleQuery &boxes, Ping &ping) {
    const auto receiver = config.pose.position_m;
    const double fan_solid_angle = beam_solid_angle(config.settings);
    const auto first_ray_id = config.settings.horizontal_rays * config.settings.vertical_rays;
    // The rectangular beam fits inside this cone. Reject off-axis normals
    // before evaluating the exact local angles for hundreds of course parts.
    const double bearing = ping.angle_grad * 0.9 * degrees_to_radians;
    const auto axis = rotate({std::cos(bearing), std::sin(bearing), 0}, config.pose);
    const double cone = std::cos(horizontal_beam_width_deg * degrees_to_radians) *
                        std::cos(vertical_beam_width_deg * degrees_to_radians) - 1e-10;
    const auto receive = [&](Vec3 direction, unsigned ray_id, unsigned curved_id) {
        if (dot(axis, direction) < cone) return;
        const double gain = receiver_gain(direction, config, ping.angle_grad);
        if (gain == 0) {
            return;
        }
        const auto hit = next_contact(receiver, direction, config.pool, boxes);
        const double total_m = 2 * hit.distance_m;
        if (total_m > 2 * config.settings.max_range_m ||
            (curved_id ? hit.obstacle_id != curved_id || hit.mask ||
                         dot(direction, hit.curved_normal) > -1 + 1e-8 : !hit.mask)) {
            return;
        }
        // The mirrored aperture subtends a cone at the transmitter. Approximate
        // its overlap with the fan by evaluating the fan at the cone axis.
        const double ratio = config.settings.receiver_radius_m / total_m;
        const double cone_solid_angle = 2 * pi * ratio * ratio / (1 + std::sqrt(1 - ratio * ratio));
        double fraction = std::min(1.0, cone_solid_angle / fan_solid_angle);
        if (curved_id) {
            const auto &solid = boxes[curved_id - 1];
            const double radius = (solid.max_m.x - solid.min_m.x) / 2;
            // Paraxial curvature correction for a convex reflector. A cylinder cap is flat.
            const double spread = 1 + hit.distance_m / radius;
            if (solid.shape == ObstacleShape::Sphere) {
                fraction /= spread * spread;
            } else if (solid.shape == ObstacleShape::Cylinder && std::abs(hit.curved_normal.z) < 0.5) {
                fraction /= spread;
            }
        }
        const double survival =
            contact_reflection(config, hit, hit.primary) * coherent_share(config.settings, 1, hit);
        const auto angles = local_angles(direction, config.pose);
        receive_path(
            config, ping,
            {{receiver, 0}, {hit.position_m, hit.mask, false, hit.obstacle_id, hit.obstacle_reflection},
             {receiver, 0}},
            ray_id, angles.first, angles.second, 1, 1, hit.distance_m, hit.distance_m,
            specular_energy(config, fraction, survival, total_m) * gain * gain,
            ReturnKind::SpecularReceiver);
    };
    for (unsigned face = 0; face < 6; ++face) {
        receive(face_normal(face), first_ray_id + face, 0);
    }
    for (unsigned index = 0; index < boxes.size(); ++index) {
        const auto &solid = boxes[index];
        const unsigned ray = first_ray_id + 6 + (config.varied_obstacles == 3 || config.auv_body == 3 ? 12 : 6) * index;
        if (solid.shape == ObstacleShape::Prism) {
            for (unsigned i = 0; i < solid.rim.size(); ++i) {
                receive(rim_normal(solid.rim, i) * -1, ray + i, index + 1);
            }
            receive({0, 0, 1}, ray + 10, index + 1);
            receive({0, 0, -1}, ray + 11, index + 1);
            continue;
        }
        if (solid.shape != ObstacleShape::Sphere && solid.shape != ObstacleShape::Cylinder) {
            if (solid.yaw_sin != 0 || solid.yaw_cos != 1) {
                for (unsigned face = 0; face < 6; ++face) {
                    // A flat solid's outward normal points toward the receiver at normal incidence.
                    receive(rotate_obstacle_offset(solid, face_normal(face)) * -1, ray + face, index + 1);
                }
            }
            continue;
        }
        auto delta = (solid.min_m + solid.max_m) * 0.5 - receiver;
        if (solid.shape == ObstacleShape::Cylinder) {
            if (receiver.z >= solid.min_m.z && receiver.z <= solid.max_m.z) {
                delta.z = 0;
            } else {
                delta = {0, 0, delta.z};
            }
        }
        receive(delta * (1 / length(delta)), ray, index + 1);
    }
}

// First-order image-source return. The mirrored receiver defines the specular
// reflection exactly; no reversal of previously traversed vertices is involved.
bool image_connection(Vec3 scatter, unsigned face, const Config &config, Vec3 &contact) {
    const std::array<double, 3> dimensions{config.pool.length_m, config.pool.width_m,
                                           config.pool.depth_m};
    const unsigned axis = face / 2;
    const double plane = face % 2 ? dimensions[axis] : 0.0;
    const Vec3 receiver = config.pose.position_m;
    Vec3 image = receiver;
    if (axis == 0) {
        image.x = 2 * plane - receiver.x;
    } else if (axis == 1) {
        image.y = 2 * plane - receiver.y;
    } else {
        image.z = 2 * plane - receiver.z;
    }
    const auto delta = image - scatter;
    const double divisor = coordinate(delta, axis);
    if (std::abs(divisor) < 1e-12) {
        return false;
    }
    const double fraction = (plane - coordinate(scatter, axis)) / divisor;
    if (fraction <= 1e-10 || fraction >= 1.0 - 1e-10) {
        return false;
    }
    contact = scatter + delta * fraction;
    for (unsigned other = 0; other < 3; ++other) {
        if (other != axis && (coordinate(contact, other) <= 1e-10 ||
                              coordinate(contact, other) >= dimensions[other] - 1e-10)) {
            return false; // Edge/corner diffraction and multi-plane return contacts are omitted.
        }
    }
    return true;
}

// On a blocked diffuse return consider one visible sharp edge. The minimum
// broken path along an edge follows by unfolding the two normal distances.
struct EdgeReturn {
    Vec3 point;
    unsigned id{};
    double distance{std::numeric_limits<double>::infinity()};
    double transmission{};
};

EdgeReturn edge_return(const Config &config, const ObstacleQuery &boxes,
                       Vec3 source, Vec3 normal, unsigned heading) {
    EdgeReturn best;
    const auto rx = config.pose.position_m;
    const double direct = length(source - rx);
    const auto block = next_contact(rx, (source - rx) * (1 / direct), config.pool, boxes);
    if (!block.obstacle_id || block.distance_m >= direct - 1e-9) return best;
    const auto &box = boxes[block.obstacle_id - 1];
    if (box.shape == ObstacleShape::Sphere || box.shape == ObstacleShape::Cylinder) return best;
    const auto edge = [&](Vec3 start, Vec3 end) {
        const double span = length(end - start);
        const auto axis = (end - start) * (1 / span);
        const double a = dot(source - start, axis), b = dot(rx - start, axis);
        const double da = length(source - start - axis * a), db = length(rx - start - axis * b);
        if (da + db < 1e-10) return;
        const auto p = start + axis * std::clamp((a * db + b * da) / (da + db), 0.0, span);
        const double path = length(p - source) + length(p - rx);
        if (path >= best.distance || dot(p - source, normal) <= 1e-10 ||
            receiver_gain(p - rx, config, heading) <= 0 ||
            obstacle_blocks_segment(boxes, source, p) || obstacle_blocks_segment(boxes, rx, p)) return;
        // ITU-R P.526 single knife-edge fit used as a scalar shadow proxy.
        // v^2 ~= 4 * path excess / wavelength. No phase or wedge impedance.
        const double wavelength = config.settings.sound_speed_m_s / config.settings.frequency_hz;
        const double x = 2 * std::sqrt(std::max(0.0, path - direct) / wavelength) - 0.1;
        const double loss_db = 6.9 + 20 * std::log10(std::hypot(1.0, x) + x);
        best = {p, block.obstacle_id, path, std::pow(10.0, -loss_db / 10)};
    };
    const auto center = (box.min_m + box.max_m) * 0.5;
    const auto half = box.max_m - center;
    const auto vertex = [&](std::size_t i) {
        if (!box.rim.empty()) return box.rim[i];
        return center + rotate_obstacle_offset(box,
            {i == 1 || i == 2 ? half.x : -half.x, i >= 2 ? half.y : -half.y, -half.z});
    };
    const Vec3 up{0, 0, 2 * half.z};
    const auto count = box.rim.empty() ? 4U : box.rim.size();
    for (std::size_t i = 0; i < count; ++i) {
        const auto p = vertex(i), q = vertex((i + 1) % count);
        edge(p, q);
        edge(p + up, q + up);
        edge(p, p + up);
    }
    return best;
}

// Local planar water layer parallel to the tangent at a sampled object patch.
// Hold the reflecting patch and sonar fixed. Solve sin(theta_in)/c_in =
// sin(theta_out)/c_out for the crossing point by monotonic bisection.
void refracted_patch(const Config &config, const ObstacleQuery &boxes,
                     const Hit &hit, Vec3 normal, unsigned ray_id, double weight, Ping &ping) {
    const auto &s = config.settings;
    const auto rx = config.pose.position_m;
    const auto delta = rx - hit.position_m;
    const double depth = dot(delta, normal);
    if (depth <= 1e-8) return;
    const double layer = std::min(0.10, 0.5 * depth);
    const double ratio = 1 + s.layer_speed_delta_m_s / s.sound_speed_m_s;
    const auto tangent = delta - normal * depth;
    const double width = length(tangent);
    double low = 0, high = 1;
    for (int i = 0; i < 36; ++i) {
        const double f = (low + high) / 2;
        const double a = width * f, b = width - a;
        if (a / std::hypot(a, layer) < ratio * b / std::hypot(b, depth - layer)) low = f;
        else high = f;
    }
    const auto cross = hit.position_m + normal * layer + tangent * ((low + high) / 2);
    const double inside = length(cross - hit.position_m);
    const double distance = inside + length(rx - cross);
    const double gain = receiver_gain(cross - rx, config, ping.angle_grad);
    const double original_gain = receiver_gain(hit.position_m - rx, config, ping.angle_grad);
    if (gain <= 0 || original_gain <= 0 || obstacle_blocks_segment(boxes, rx, cross) ||
        obstacle_blocks_segment(boxes, cross, hit.position_m)) return;
    const double mu = std::min(1.0, layer / inside);
    const double capture = s.receiver_radius_m * s.receiver_radius_m / (4 * distance * distance);
    const double spread = reference_range_m / std::max(reference_range_m, distance);
    const double energy = weight * (gain / original_gain) * gain *
        diffuse_fraction(s, config.pool, hit, mu) * mu * capture * spread * spread *
        std::exp(-2 * s.absorption_per_m * distance);
    const auto angles = local_angles(cross - rx, config.pose);
    const PathVertex boundary{cross, 0, false, 0, -1, true};
    receive_path(config, ping, {{rx,0}, boundary,
        {hit.position_m,hit.mask,false,hit.obstacle_id,hit.obstacle_reflection}, boundary, {rx,0}},
        ray_id, angles.first, angles.second, 1, 1, distance, distance, energy,
        ReturnKind::Refracted, ratio);
}

void diffuse_connections(const Config &config, const ObstacleQuery &boxes,
                         unsigned angle_grad, const Hit &hit, Vec3 incoming,
                         const std::vector<PathVertex> &prefix, unsigned ray_id, double azimuth_deg,
                         double elevation_deg, double outbound_m, double survival,
                         double ray_weight, Ping &ping) {
    const unsigned outward_hits = static_cast<unsigned>(prefix.size() - 1);
    const auto normal = hit.mask ? face_normal(static_cast<unsigned>(hit.primary)) : hit.curved_normal;
    const double mu_in = std::abs(dot(incoming, normal));
    const double diffuse = diffuse_fraction(config.settings, config.pool, hit, mu_in);
    if (diffuse == 0 || survival == 0) {
        return;
    }
    const auto receiver = config.pose.position_m;
    const auto connect = [&](bool reflected, unsigned face) {
        if (!reflected && outward_hits == 1 && hit.obstacle_id &&
            hit.obstacle_id <= config.obstacle_count && config.settings.layer_speed_delta_m_s != 0) {
            refracted_patch(config, boxes, hit, normal, ray_id, ray_weight, ping);
            return;
        }
        Vec3 contact{};
        if (reflected && !image_connection(hit.position_m, face, config, contact)) {
            return;
        }
        EdgeReturn edge;
        if (!reflected && config.settings.edge_diffraction && outward_hits < config.settings.max_outward_hits &&
            obstacle_blocks_segment(boxes, hit.position_m, receiver)) {
            edge = edge_return(config, boxes, hit.position_m, normal * (hit.obstacle_id ? 1 : -1), angle_grad);
            if (!edge.id) return;
            contact = edge.point;
        }
        const Vec3 first_target = reflected || edge.id ? contact : receiver;
        const auto first_delta = first_target - hit.position_m;
        const double first_length = length(first_delta);
        if (first_length <= 1e-10) {
            return;
        }
        const Vec3 departure = first_delta * (1 / first_length);
        const double mu_out = (hit.obstacle_id ? 1 : -1) * dot(departure, normal);
        const auto arrival_source = reflected || edge.id ? contact : hit.position_m;
        const double gain = receiver_gain(arrival_source - receiver, config, angle_grad);
        if (mu_out <= 0 || gain == 0 ||
            obstacle_blocks_segment(boxes, hit.position_m, first_target) ||
            (reflected && obstacle_blocks_segment(boxes, contact, receiver))) {
            return;
        }
        const double return_m = edge.id ? edge.distance :
            first_length + (reflected ? length(receiver - contact) : 0);
        if (outbound_m + return_m > 2 * config.settings.max_range_m) {
            return;
        }
        double return_survival = edge.id ? edge.transmission : 1;
        if (reflected) {
            const double incidence = std::abs(dot(departure, face_normal(face)));
            return_survival = reflection_coefficient(static_cast<Surface>(face), config.pool) *
                              coherent_share(config.settings, incidence);
        }
        // Small-aperture solid-angle approximation, with uncalibrated Lambert-like
        // angular factors. This is next-event energy estimation, not a wave amplitude.
        const double capture = config.settings.receiver_radius_m *
                               config.settings.receiver_radius_m / (4 * return_m * return_m);
        const double energy =
            ray_weight * survival * diffuse * mu_out * return_survival * capture * gain *
            std::pow(reference_range_m / std::max(reference_range_m, outbound_m), 2) *
            std::exp(-config.settings.absorption_per_m * (outbound_m + return_m));
        auto path = prefix;
        if (edge.id) path.push_back({contact, 0, false, edge.id, edge.transmission});
        if (reflected) {
            path.push_back({contact, static_cast<std::uint8_t>(1U << face)});
        }
        path.push_back({receiver, 0});
        receive_path(config, ping, std::move(path), ray_id, azimuth_deg, elevation_deg,
                     outward_hits, outward_hits + (reflected || edge.id ? 1U : 0U), outbound_m, return_m,
                     energy, edge.id ? ReturnKind::Diffracted : ReturnKind::DiffuseReceiver);
    };
    connect(false, 0);
    if (config.settings.return_reflections && outward_hits < config.settings.max_outward_hits) {
        for (unsigned face = 0; face < 6; ++face) {
            if (hit.obstacle_id || !(hit.mask & (1U << face))) {
                connect(true, face);
            }
        }
    }
}

void trace_receiver_ray(const Config &config, const ObstacleQuery &boxes,
                        Vec3 direction, unsigned ray_id, double azimuth_deg,
                        double elevation_deg, double ray_weight, Ping &ping) {
    std::vector<PathVertex> path{{config.pose.position_m, 0}};
    Vec3 current = config.pose.position_m;
    double traveled = 0;
    double survival = 1;
    unsigned hits = 0;
    while (hits <= config.settings.max_outward_hits && traveled < 2 * config.settings.max_range_m) {
        const auto hit = next_contact(current, direction, config.pool, boxes);
        const double available =
            std::min(hit.distance_m, 2 * config.settings.max_range_m - traveled);
        if (hits > 1) {
            const auto offset = current - config.pose.position_m;
            const double closest_m = -dot(offset, direction);
            if (closest_m > 1e-10 && closest_m <= available) {
                const auto miss = offset + direction * closest_m;
                const double radius = config.settings.receiver_radius_m;
                const double gain = dot(miss, miss) <= radius * radius
                                        ? receiver_gain(direction * -1, config, ping.angle_grad)
                                        : 0.0;
                if (gain > 0) {
                    auto received = path;
                    received.push_back({current + direction * closest_m, 0});
                    const auto energy =
                        specular_energy(config, ray_weight, survival, traveled + closest_m) * gain;
                    receive_path(config, ping, std::move(received), ray_id, azimuth_deg,
                                 elevation_deg, hits, hits, traveled, closest_m, energy,
                                 ReturnKind::SpecularReceiver);
                    return; // Retain the first eligible higher-order capture.
                }
            }
        }
        if (hits == config.settings.max_outward_hits || hit.distance_m > available) {
            break;
        }
        traveled += hit.distance_m;
        ++hits;
        path.push_back({hit.position_m, hit.mask, false, hit.obstacle_id, hit.obstacle_reflection});
        diffuse_connections(config, boxes, ping.angle_grad, hit, direction, path, ray_id, azimuth_deg,
                            elevation_deg, traveled, survival, ray_weight, ping);
        if (hit.mask == 0) {
            survival *= hit.obstacle_reflection *
                        coherent_share(config.settings, std::abs(dot(direction, hit.curved_normal)), hit);
            direction = reflect(direction, hit.curved_normal);
        }
        for (unsigned face = 0; face < 6; ++face) {
            if (hit.mask & (1U << face)) {
                const auto normal = face_normal(face);
                survival *= contact_reflection(config, hit, static_cast<Surface>(face)) *
                            coherent_share(config.settings, std::abs(dot(direction, normal)), hit);
                direction = reflect(direction, normal);
            }
        }
        if (survival == 0) {
            break;
        }
        current = hit.position_m;
    }
}

void scatter_volume(const Config &config, const ObstacleQuery &boxes,
                    unsigned angle_grad, Ping &ping) {
    if (config.settings.volume_scatterers == 0 || config.settings.volume_strength == 0.0) {
        return;
    }
    const auto points = volume_points(config);
    // Dot with local basis vectors is the inverse of the core's orthogonal pose rotation.
    const Vec3 basis_x = rotate({1, 0, 0}, config.pose);
    const Vec3 basis_y = rotate({0, 1, 0}, config.pose);
    const Vec3 basis_z = rotate({0, 0, 1}, config.pose);
    for (std::size_t index = 0; index < points.size(); ++index) {
        const auto delta = points[index] - config.pose.position_m;
        const double range = length(delta);
        if (range < minimum_range_m || range >= config.settings.max_range_m) {
            continue;
        }
        const Vec3 local{dot(delta, basis_x), dot(delta, basis_y), dot(delta, basis_z)};
        const double azimuth = std::atan2(local.y, local.x) / degrees_to_radians;
        const double elevation =
            std::atan2(local.z, std::hypot(local.x, local.y)) / degrees_to_radians;
        const double difference = std::remainder(azimuth - angle_grad * 0.9, 360.0);
        const double gain = beam_gain(config.settings, difference, elevation);
        if (gain == 0 ||
            obstacle_blocks_segment(boxes, config.pose.position_m, points[index])) {
            continue;
        }
        // Strength is an uncalibrated per-particle coefficient, not a bulk water property.
        const double intensity =
            config.settings.volume_strength * gain * gain *
            std::pow(reference_range_m / std::max(reference_range_m, range), 4.0) *
            std::exp(-config.settings.absorption_per_m * 2 * range);
        Echo echo{std::numeric_limits<unsigned>::max(),
                  1,
                  1,
                  azimuth,
                  elevation,
                  2 * range,
                  2 * range / config.settings.sound_speed_m_s,
                  range,
                  intensity,
                  true,
                  {{config.pose.position_m, 0, false},
                   {points[index], 0, true},
                   {config.pose.position_m, 0, false}},
                  EchoKind::Volume,
                  static_cast<unsigned>(index)};
        accumulate_profile(config, echo, ping.profile);
        ping.echoes.push_back(std::move(echo));
    }
}

std::uint64_t mix_receiver_key(std::uint64_t value) {
    value ^= value >> 30;
    value *= 0xbf58476d1ce4e5b9ULL;
    value ^= value >> 27;
    value *= 0x94d049bb133111ebULL;
    return value ^ (value >> 31);
}

double unit_exponential(std::uint64_t key) {
    constexpr double inverse_52_bits = 1.0 / 4503599627370496.0;
    const double unit = (static_cast<double>(mix_receiver_key(key) >> 12) + 0.5) * inverse_52_bits;
    return -std::log(unit);
}

void apply_receiver_effects(const Config &config, Ping &ping, std::uint64_t acquisition) {
    const auto &settings = config.settings;
    if (settings.speckle_strength == 0 && settings.receiver_noise_mean == 0) {
        return;
    }
    // Hold the realization when the same scene is rerun or a cached heading is selected.
    // A new centimetre-scale pose or 0.01 s scene time changes the realization.
    std::uint64_t scene_key = mix_receiver_key(settings.receiver_seed + 0x9e3779b97f4a7c15ULL);
    for (const double value : {config.pose.position_m.x, config.pose.position_m.y,
                               config.pose.position_m.z, config.obstacle_time_s, settings.water_time_s}) {
        scene_key = mix_receiver_key(scene_key ^ static_cast<std::uint64_t>(std::llround(100 * value)));
    }
    const auto sample = [&](unsigned heading, std::size_t bin, std::uint64_t salt) {
        return unit_exponential(scene_key ^ salt ^
                                (0x9e3779b97f4a7c15ULL * (1 + heading * 2048ULL + bin)));
    };
    const unsigned heading = ping.angle_grad;
    const auto sequence = settings.receiver_sampling ? mix_receiver_key(acquisition) : 0;
    for (std::size_t i = 0; i < ping.profile.size(); ++i) {
        auto &bin = ping.profile[i];
        if (settings.speckle_strength > 0 && (bin.direct_intensity > 0 || bin.multipath_intensity > 0)) {
            // A unit-mean field with short correlation across the circular scan and
            // range bins. This modulates signal power without simulating wave phase.
            const double center = sample(heading, i, 0);
            const double field = 0.5 * center + 0.125 * (
                sample((heading + 399) % 400, i, 0) + sample((heading + 1) % 400, i, 0) +
                sample(heading, i == 0 ? i : i - 1, 0) +
                sample(heading, std::min(i + 1, ping.profile.size() - 1), 0));
            const double gain = 1 + settings.speckle_strength * (field - 1);
            bin.direct_intensity *= gain;
            bin.multipath_intensity *= gain;
            bin.hull_intensity *= gain;
        }
        if (settings.receiver_noise_mean > 0 && bin.center_range_m >= minimum_range_m) {
            bin.receiver_noise = settings.receiver_noise_mean *
                                 sample(heading, i, sequence ^ 0xd1b54a32d192ed03ULL);
        }
    }
}

// An illustrative fixed-gain detector. Code 0 means below threshold.
// Quantize the mixture once, then preserve channel fractions for diagnostics.
void digitize(const Settings &settings, std::vector<RangeBin> &profile) {
    if (!settings.receiver_span_db) return;
    const double db_per_code = settings.receiver_span_db / 254.0;
    std::array<double, 256> levels{};
    for (unsigned i = 1; i <= 255; ++i) {
        levels[i] = settings.receiver_floor * std::pow(10.0, (i - 1) * db_per_code / 10);
    }
    for (auto &bin : profile) {
        const double input = bin.combined_intensity();
        if (input <= 0) continue;
        const double db = 10 * std::log10(input / settings.receiver_floor);
        const auto code = db < 0 ? 0U : 1U + static_cast<unsigned>(std::round(
            std::min(254.0, db / db_per_code)));
        const double scale = levels[code] / input;
        bin.direct_intensity *= scale;
        bin.multipath_intensity *= scale;
        bin.hull_intensity *= scale;
        bin.volume_intensity *= scale;
        bin.receiver_noise *= scale;
    }
}

void shape_receiver_profile(const Settings &settings, std::vector<RangeBin> &profile) {
    if (!settings.receiver_pulse_shaping) {
        return;
    }
    // A normalized causal envelope with a 60 microsecond decay time. The same
    // response on each channel is equivalent to filtering the mixed intensity.
    constexpr double response_time_s = 60e-6;
    const double sample_time_s = 2 * settings.max_range_m /
                                 (settings.sound_speed_m_s * settings.range_samples);
    const double decay = std::exp(-sample_time_s / response_time_s);
    const double input_gain = -std::expm1(-sample_time_s / response_time_s);
    constexpr std::array channels{&RangeBin::direct_intensity, &RangeBin::multipath_intensity,
                                  &RangeBin::volume_intensity, &RangeBin::receiver_noise,
                                  &RangeBin::hull_intensity};
    RangeBin previous{};
    for (auto &bin : profile) {
        for (const auto channel : channels) {
            if (settings.receiver_sampling && channel == &RangeBin::receiver_noise) continue;
            bin.*channel = input_gain * (bin.*channel) + decay * (previous.*channel);
        }
        previous = bin;
    }
}

} // namespace

SurfaceResponse surface_response(const Settings &settings, double incidence_cosine) {
    const double mu = std::clamp(incidence_cosine, 0.0, 1.0);
    if (settings.surface_model == SurfaceModel::Legacy) {
        return {0.0, 0.0, settings.backscatter_fraction * mu * mu,
                1.0 - settings.backscatter_fraction};
    }
    const double wavelength = settings.sound_speed_m_s / settings.frequency_hz;
    const double rayleigh = 4 * pi * settings.surface_roughness_m * mu / wavelength;
    const double coherent = std::exp(-rayleigh * rayleigh);
    // Angle between specularly reflected direction and reverse incident direction.
    const double mismatch = std::acos(std::clamp(2 * mu * mu - 1.0, -1.0, 1.0));
    constexpr double receiver_lobe_width_rad = degrees_to_radians; // Illustrative 1 degree sigma.
    const double lobe = std::exp(-0.5 * std::pow(mismatch / receiver_lobe_width_rad, 2.0));
    return {coherent, coherent * lobe, (1.0 - coherent) * settings.backscatter_fraction * mu * mu,
            coherent * (1.0 - lobe)};
}

SurfaceResponse contact_surface_response(const Settings &settings, const RayContact &hit,
                                         double incidence_cosine) {
    if (hit.obstacle_roughness_m < 0) {
        return surface_response(settings, incidence_cosine);
    }
    auto material = settings;
    material.surface_model = SurfaceModel::Roughness;
    material.surface_roughness_m = hit.obstacle_roughness_m;
    return surface_response(material, incidence_cosine);
}

double diffuse_fraction(const Settings &settings, const Pool &pool, const RayContact &hit,
                        double incidence_cosine) {
    const double mu = std::clamp(incidence_cosine, 0.0, 1.0);
    const double share = settings.surface_model == SurfaceModel::Legacy && hit.obstacle_roughness_m < 0
                             ? settings.backscatter_fraction
                             : (1 - coherent_share(settings, mu, hit)) * settings.backscatter_fraction;
    const double reflection = hit.obstacle_id ? hit.obstacle_reflection
                                              : reflection_coefficient(hit.primary, pool);
    return reflection * share * mu;
}

std::vector<Vec3> volume_points(const Config &config) {
    validate(config);
    std::mt19937 generator(config.settings.volume_seed);
    const auto unit = [&generator] {
        return (static_cast<double>(generator()) + 0.5) / 4294967296.0;
    };
    std::vector<Vec3> points;
    points.reserve(config.settings.volume_scatterers);
    const double drift_x = config.settings.water_current_x_m_s * config.settings.water_time_s;
    const double drift_y = config.settings.water_current_y_m_s * config.settings.water_time_s;
    for (unsigned index = 0; index < config.settings.volume_scatterers; ++index) {
        points.push_back(
            {advected_coordinate(unit() * config.pool.length_m, drift_x, config.pool.length_m),
             advected_coordinate(unit() * config.pool.width_m, drift_y, config.pool.width_m),
             unit() * config.pool.depth_m});
    }
    return points;
}

Vec3 operator+(Vec3 a, Vec3 b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

Vec3 operator-(Vec3 a, Vec3 b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

Vec3 operator*(Vec3 a, double scale) {
    return {a.x * scale, a.y * scale, a.z * scale};
}

double dot(Vec3 a, Vec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

double length(Vec3 a) {
    return std::sqrt(dot(a, a));
}

Vec3 reflect(Vec3 direction, Vec3 unit_normal) {
    return direction - unit_normal * (2.0 * dot(direction, unit_normal));
}

const char *surface_name(Surface surface) {
    switch (surface) {
    case Surface::XMin:
        return "x_min";
    case Surface::XMax:
        return "x_max";
    case Surface::YMin:
        return "y_min";
    case Surface::YMax:
        return "y_max";
    case Surface::Floor:
        return "floor";
    case Surface::WaterSurface:
        return "water_surface";
    }
    return "unknown";
}

const char *return_kind_name(ReturnKind kind) {
    switch (kind) {
    case ReturnKind::Reciprocal:
        return "reciprocal";
    case ReturnKind::SpecularReceiver:
        return "specular_receiver";
    case ReturnKind::DiffuseReceiver:
        return "diffuse_receiver";
    case ReturnKind::Diffracted:
        return "edge_diffraction";
    case ReturnKind::Refracted:
        return "layer_refraction";
    case ReturnKind::Volume:
        return "volume";
    }
    return "unknown";
}

std::vector<ObstacleBox> obstacle_boxes(const Config &config) {
    if (is_robosub(config.varied_obstacles)) {
        return robosub_course(config.varied_obstacles, config.course_seed).solids;
    }
    // The original six layouts are fixed for reproducible benchmark controls.
    static const std::array<ObstacleBox, max_obstacles> layout{{
        {{.30, .44, .12}, {.37, .56, .82}}, {{.57, .62, .20}, {.65, .72, .72}},
        {{.66, .29, .10}, {.73, .39, .93}}, {{.40, .63, .16}, {.46, .73, .67}},
        {{.49, .24, .23}, {.56, .34, .88}}, {{.37, .26, .15}, {.44, .36, .75}},
        {{.13, .10, .12}, {.19, .19, .76}}, {{.32, .10, .24}, {.38, .19, .88}},
        {{.53, .10, .14}, {.59, .19, .80}}, {{.77, .10, .21}, {.83, .19, .91}},
        {{.12, .82, .16}, {.18, .91, .80}}, {{.28, .82, .10}, {.34, .91, .74}},
        {{.45, .82, .18}, {.51, .91, .93}}, {{.64, .82, .24}, {.70, .91, .66}},
        {{.82, .82, .13}, {.88, .91, .85}},
        {{.06, .28, .17}, {.09, .34, .73}}, {{.15, .36, .27}, {.19, .41, .65}},
        {{.22, .58, .13}, {.26, .63, .69}}, {{.31, .69, .24}, {.35, .74, .88}},
        {{.11, .66, .23}, {.15, .71, .83}}, {{.24, .22, .20}, {.28, .28, .76}},
        {{.45, .43, .22}, {.48, .49, .90}}, {{.56, .43, .16}, {.60, .48, .74}},
        {{.66, .47, .14}, {.70, .52, .70}}, {{.72, .60, .11}, {.76, .65, .77}},
        {{.82, .44, .22}, {.86, .49, .65}}, {{.89, .24, .13}, {.93, .29, .83}},
        {{.91, .62, .23}, {.95, .67, .72}}, {{.42, .06, .16}, {.45, .10, .80}},
        {{.60, .74, .24}, {.63, .79, .69}},
    }};
    const auto scale = [&](Vec3 point) {
        return Vec3{point.x * config.pool.length_m, point.y * config.pool.width_m,
                    point.z * config.pool.depth_m};
    };
    std::vector<ObstacleBox> boxes;
    const auto count = std::min(config.obstacle_count, max_obstacles);
    boxes.reserve(count);
    if (count == 0) {
        return boxes;
    }
    std::mt19937 rng(config.obstacle_seed);
    const auto unit = [&] { return static_cast<double>(rng()) / 4294967296.0; };
    std::mt19937 sizes(config.obstacle_seed ^ 0x5ea12b93U);
    const auto sample = [&] { return static_cast<double>(sizes()) / 4294967296.0; };
    for (unsigned index = 0; index < count; ++index) {
        Vec3 shift{};
        if (index < config.moving_obstacle_count) {
            const auto drift = [&] {
                const double phase = 2 * pi * unit();
                const double frequency = 0.2 + 0.6 * unit();
                return .024 * std::sin(phase + frequency * config.obstacle_time_s);
            };
            shift = {drift(), drift(), 0};
        }
        const auto lo = scale(layout[index].min_m + shift);
        const auto hi = scale(layout[index].max_m + shift);
        if (!config.varied_obstacles) {
            boxes.push_back({lo, hi});
            continue;
        }
        constexpr std::array shapes{ObstacleShape::Sphere, ObstacleShape::Cylinder,
                                    ObstacleShape::Plate, ObstacleShape::Box};
        const auto shape = shapes[index % shapes.size()];
        const auto center = (lo + hi) * 0.5;
        const bool material_mix = config.varied_obstacles >= 2;
        const double x = std::min((material_mix ? 0.07 : 0.12) + (material_mix ? 0.81 : 0.38) * sample(),
                                  config.pool.length_m * 0.035);
        const double y = std::min((material_mix ? 0.05 : 0.12) + (material_mix ? 0.57 : 0.38) * sample(),
                                  config.pool.width_m * 0.05);
        const double z = std::min((material_mix ? 0.06 : 0.10) + (material_mix ? 0.84 : 0.55) * sample(),
                                  config.pool.depth_m * 0.32);
        const double radius = std::min({x, y, z});
        Vec3 half{x, y, z};
        if (shape == ObstacleShape::Sphere) {
            half = {radius, radius, radius};
        } else if (shape == ObstacleShape::Cylinder) {
            half = {std::min(x, y), std::min(x, y), z};
        } else if (shape == ObstacleShape::Plate) {
            const Vec3 plate{std::min(0.015 + 0.02 * sample(), x),
                             std::min((material_mix ? 0.18 : 0.5) +
                                      (material_mix ? 1.40 : 0.85) * sample(),
                                      config.pool.width_m * 0.065), z};
            half = sample() < 0.5 ? plate : Vec3{std::min(plate.y, config.pool.length_m * 0.065),
                                               std::min(plate.x, y), z};
        }
        if (!material_mix) {
            boxes.push_back({center - half, center + half, obstacle_reflection, shape});
            continue;
        }
        const double room = 0.92 * std::min({center.x, config.pool.length_m - center.x,
                                             center.y, config.pool.width_m - center.y});
        const double scale_xy = std::min(1.0, room / std::hypot(half.x, half.y));
        half.x *= scale_xy;
        half.y *= scale_xy;
        if (shape == ObstacleShape::Sphere) {
            half.z = half.x;
        }
        half.z = std::min(half.z, 0.95 * std::min(center.z, config.pool.depth_m - center.z));
        const double turn = shape == ObstacleShape::Box || shape == ObstacleShape::Plate
            ? (2 * sample() - 1) * pi : 0;
        // Illustrative smooth hard, smooth polymer, rough hard and lossy rough surfaces.
        constexpr std::array reflection{0.85, 0.52, 0.72, 0.30};
        constexpr std::array roughness{0.00003, 0.00014, 0.00037, 0.00065};
        const auto material = static_cast<std::size_t>(sample() * reflection.size());
        boxes.push_back({center - half, center + half, reflection[material], shape,
                         std::cos(turn), std::sin(turn), roughness[material]});
        if (config.varied_obstacles == 3 && index % 7 < 4) {
            // Separate stream keeps the same centres, material draws and size
            // envelope as the materials layout. Ordered ellipse samples are convex.
            auto &solid = boxes.back();
            solid.shape = ObstacleShape::Prism;
            std::minstd_rand rng_shape(config.obstacle_seed + 31337U * (index + 1));
            const auto unit_shape = [&] { return static_cast<double>(rng_shape()) / rng_shape.max(); };
            const double yaw = 2 * pi * unit_shape();
            solid.yaw_cos = std::cos(yaw);
            solid.yaw_sin = std::sin(yaw);
            const unsigned sides = 4 + index % 5;
            for (unsigned i = 0; i < sides; ++i) {
                const double a = 2 * pi * (i + 0.65 * unit_shape()) / sides;
                solid.rim.push_back(center + rotate_obstacle_offset(solid,
                    {half.x * std::cos(a), half.y * std::sin(a), -half.z}));
            }
        }
    }
    return boxes;
}

std::vector<ObstacleBox> scene_boxes(const Config &config) {
    auto boxes = obstacle_boxes(config);
    const auto &pool = config.pool;
    if (config.pool_fixture == 1) {
        const double tread = std::min(0.35, pool.length_m / 18);
        const double rise = std::min(0.25, pool.depth_m / 5);
        const double half_width = std::min(0.75, pool.width_m / 4);
        for (unsigned step = 0; step < 3; ++step) {
            boxes.push_back({{step * tread, pool.width_m / 2 - half_width, 0},
                             {(step + 1) * tread, pool.width_m / 2 + half_width, (3 - step) * rise},
                             config.fixture_reflection});
        }
    } else if (config.pool_fixture == 2) {
        const double span = std::min(3.0, pool.length_m / 3);
        const double inset = std::min(0.6, pool.width_m / 8);
        const double height = std::min(0.65, pool.depth_m / 3);
        boxes.push_back({{(pool.length_m - span) / 2, 0, 0},
                         {(pool.length_m + span) / 2, inset, height}, config.fixture_reflection});
    }
    if (config.auv_body) {
        const double yaw = config.pose.yaw_deg * degrees_to_radians;
        const auto deck = config.pose.position_m - Vec3{0, 0, config.mount_height_m};
        const auto part = [&](Vec3 offset, Vec3 half) -> ObstacleBox & {
            ObstacleBox solid;
            solid.yaw_cos = std::cos(yaw);
            solid.yaw_sin = std::sin(yaw);
            const auto center = deck + rotate_obstacle_offset(solid, offset);
            solid.min_m = center - half;
            solid.max_m = center + half;
            solid.reflection = 0.72;
            solid.roughness_m = 0.0002;
            boxes.push_back(solid);
            return boxes.back();
        };
        if (config.auv_body == 1) {
            part({0, 0, -0.16}, {0.65, 0.30, 0.16});
        } else if (config.auv_body == 2) {
            for (double side : {-0.30, 0.30}) part({0, side, -0.15}, {0.80, 0.11, 0.15});
            part({0, 0, -0.055}, {0.16, 0.19, 0.055});
        } else {
            auto &pod = part({0, 0, -0.18}, {0.95, 0.26, 0.18});
            pod.shape = ObstacleShape::Prism;
            for (Vec3 p : {Vec3{-0.95,-0.12,0}, {-0.50,-0.26,0}, {0.55,-0.26,0},
                           {0.95,0,0}, {0.55,0.26,0}, {-0.50,0.26,0}, {-0.95,0.12,0}}) {
                pod.rim.push_back(deck + rotate_obstacle_offset(pod,p) - Vec3{0,0,0.36});
            }
        }
    }
    return boxes;
}

double obstacle_footprint_gap_m(const ObstacleBox &obstacle, double x, double y) {
    if (obstacle.shape == ObstacleShape::Prism) {
        const auto &rim = obstacle.rim;
        double nearest = std::numeric_limits<double>::infinity();
        bool inside = true;
        for (std::size_t i = 0; i < rim.size(); ++i) {
            const auto edge = rim[(i + 1) % rim.size()] - rim[i];
            const auto offset = Vec3{x, y, obstacle.min_m.z} - rim[i];
            inside &= dot(offset, rim_normal(rim, i)) <= 0;
            const double t = std::clamp(dot(offset, edge) / dot(edge, edge), 0.0, 1.0);
            nearest = std::min(nearest, length(offset - edge * t));
        }
        return inside ? 0 : nearest;
    }
    const auto center = (obstacle.min_m + obstacle.max_m) * 0.5;
    if (obstacle.shape == ObstacleShape::Sphere || obstacle.shape == ObstacleShape::Cylinder) {
        return std::max(0.0, std::hypot(x - center.x, y - center.y) - (obstacle.max_m.x - center.x));
    }
    const auto p = inverse_obstacle_offset(obstacle, {x - center.x, y - center.y, 0}) + center;
    return std::hypot(p.x - std::clamp(p.x, obstacle.min_m.x, obstacle.max_m.x),
                      p.y - std::clamp(p.y, obstacle.min_m.y, obstacle.max_m.y));
}

// Conservative yawed bounding boxes for hull clearance, including curved targets.
static bool overlaps_hull(const ObstacleBox &a, const ObstacleBox &b) {
    if (a.max_m.z <= b.min_m.z || a.min_m.z >= b.max_m.z) return false;
    const auto delta = (a.min_m + a.max_m - b.min_m - b.max_m) * 0.5;
    const auto extent = [](const ObstacleBox &box, Vec3 axis) {
        const auto half = (box.max_m - box.min_m) * 0.5;
        const auto local = inverse_obstacle_offset(box, axis);
        return half.x * std::abs(local.x) + half.y * std::abs(local.y);
    };
    for (const auto *box : {&a, &b}) {
        for (const auto axis : {Vec3{box->yaw_cos,box->yaw_sin,0}, Vec3{-box->yaw_sin,box->yaw_cos,0}}) {
            if (std::abs(dot(axis,delta)) >= extent(a,axis) + extent(b,axis)) return false;
        }
    }
    return true;
}

void validate(const Config &config) {
    require_range(config.pool.length_m, 0.01, 10000.0, "pool_length_m");
    require_range(config.pool.width_m, 0.01, 10000.0, "pool_width_m");
    require_range(config.pool.depth_m, 0.01, 10000.0, "pool_depth_m");
    const std::array<double, 3> dimensions{config.pool.length_m, config.pool.width_m,
                                           config.pool.depth_m};
    const std::array<const char *, 3> position_names{"sonar_x_m", "sonar_y_m", "sonar_z_m"};
    for (unsigned axis = 0; axis < 3; ++axis) {
        const double position = coordinate(config.pose.position_m, axis);
        if (!std::isfinite(position) || position <= 0.0 || position >= dimensions[axis]) {
            throw std::invalid_argument(std::string(position_names[axis]) +
                                        " must be strictly inside the pool");
        }
    }
    require_range(config.pose.roll_deg, -360.0, 360.0, "sonar_roll_deg");
    require_range(config.pose.pitch_deg, -360.0, 360.0, "sonar_pitch_deg");
    require_range(config.pose.yaw_deg, -360.0, 360.0, "sonar_yaw_deg");
    require_range(config.pool.wall_reflection, 0.0, 1.0, "wall_reflection");
    require_range(config.pool.floor_reflection, 0.0, 1.0, "floor_reflection");
    require_range(config.pool.surface_reflection, 0.0, 1.0, "surface_reflection");
    require_range(config.settings.sound_speed_m_s, 100.0, 10000.0, "sound_speed_m_s");
    require_range(config.settings.max_range_m, minimum_range_m, 50.0, "max_range_m");
    require_range(config.settings.transmit_duration_us, 1.0, 1000.0, "transmit_duration_us");
    require_range(config.settings.absorption_per_m, 0.0, 100.0, "absorption_per_m");
    require_range(config.settings.backscatter_fraction, 0.0, 1.0, "backscatter_fraction");
    require_count(config.settings.horizontal_rays, 1, 101, "horizontal_rays");
    require_count(config.settings.vertical_rays, 1, 101, "vertical_rays");
    if (config.settings.horizontal_rays * config.settings.vertical_rays > 1024) {
        throw std::invalid_argument("horizontal_rays * vertical_rays must not exceed 1024");
    }
    require_count(config.settings.max_outward_hits, 1, 16, "max_outward_hits");
    require_count(config.settings.range_samples, 200, 1200, "range_samples");
    if (config.settings.surface_model != SurfaceModel::Legacy &&
        config.settings.surface_model != SurfaceModel::Roughness) {
        throw std::invalid_argument("unsupported surface_model");
    }
    require_range(config.settings.frequency_hz, 500000, 1000000, "frequency_hz");
    require_range(config.settings.surface_roughness_m, 0, 0.01, "surface_roughness_m");
    require_count(config.settings.volume_scatterers, 0, 4096, "volume_scatterers");
    require_range(config.settings.volume_strength, 0, 1, "volume_strength");
    require_range(config.settings.water_backscatter_per_m, 0, 1, "water_backscatter_per_m");
    require_range(config.settings.speckle_strength, 0, 1, "speckle_strength");
    require_range(config.settings.receiver_noise_mean, 0, 1, "receiver_noise_mean");
    require_range(config.settings.receiver_floor, 1e-24, 1, "receiver_floor");
    require_count(config.settings.receiver_span_db, 0, 120, "receiver_span_db");
    require_count(config.settings.edge_diffraction, 0, 1, "edge_diffraction");
    require_count(config.settings.receiver_pulse_shaping, 0, 1, "receiver_pulse_shaping");
    require_count(config.settings.receiver_sampling, 0, 1, "receiver_sampling");
    require_range(config.settings.water_current_x_m_s, -1, 1, "water_current_x_m_s");
    require_range(config.settings.water_current_y_m_s, -1, 1, "water_current_y_m_s");
    require_range(config.settings.water_time_s, 0, 3600, "water_time_s");
    if (config.settings.return_model != ReturnModel::Reciprocal &&
        config.settings.return_model != ReturnModel::ReceiverPaths) {
        throw std::invalid_argument("unsupported return_model");
    }
    require_range(config.settings.receiver_radius_m, 0.0001, 0.5, "receiver_radius_m");
    require_count(config.varied_obstacles, 0, robosub_2026_finals, "varied_obstacles");
    if (is_robosub(config.varied_obstacles)) {
        if (config.pool.length_m != course_length || config.pool.width_m != course_width ||
            config.pool.depth_m != course_depth || config.moving_obstacle_count ||
            config.obstacle_count != robosub_course(config.varied_obstacles).solids.size()) {
            throw std::invalid_argument("RoboSub uses the fixed Woollett pool and static course props");
        }
    } else {
        require_count(config.obstacle_count, 0, max_obstacles, "obstacle_count");
        require_count(config.moving_obstacle_count, 0, config.obstacle_count, "moving_obstacle_count");
    }
    require_range(config.obstacle_time_s, 0, 86400, "obstacle_time_s");
    require_count(config.pool_fixture, 0, 2, "pool_fixture");
    require_range(config.fixture_reflection, 0, 1, "fixture_reflection");
    require_count(config.settings.beam_taper, 0, 1, "beam_taper");
    require_count(config.course_seed, 0, course_variants, "course_seed");
    require_count(config.auv_body, 0, 3, "auv_body");
    require_range(config.mount_height_m, 0.06, 0.5, "mount_height_m");
    require_range(config.settings.layer_speed_delta_m_s, -60, 60, "layer_speed_delta_m_s");
    if (config.obstacle_count > 0 || config.pool_fixture > 0 || config.auv_body) {
        const auto position = config.pose.position_m;
        const auto scene = scene_boxes(config);
        unsigned id = 0;
        for (const auto &box : scene) {
            if (is_hull(config, ++id)) {
                for (double sx : {-0.5,0.5}) for (double sy : {-0.5,0.5}) {
                    const auto d = box.max_m - box.min_m;
                    const auto corner = (box.max_m + box.min_m)*0.5 +
                        rotate_obstacle_offset(box, {sx*d.x, sy*d.y, -0.5*d.z});
                    if (corner.x <= 0 || corner.x >= config.pool.length_m ||
                        corner.y <= 0 || corner.y >= config.pool.width_m || corner.z <= 0)
                        throw std::invalid_argument("AUV hull intersects pool boundary");
                }
                for (unsigned j = 0; j < scene.size() && !is_hull(config,j+1); ++j)
                    if (overlaps_hull(box, scene[j]))
                        throw std::invalid_argument("AUV hull needs clearance from objects and fixtures");
            }
            const double nearest_z = std::clamp(position.z, box.min_m.z, box.max_m.z);
            const double aperture = config.settings.return_model == ReturnModel::ReceiverPaths
                                        ? config.settings.receiver_radius_m
                                        : 0;
            const auto offset = position - (box.min_m + box.max_m) * 0.5;
            const double radius = (box.max_m.x - box.min_m.x) / 2;
            double clearance = std::hypot(obstacle_footprint_gap_m(box, position.x, position.y),
                                          position.z - nearest_z);
            if (box.shape == ObstacleShape::Sphere) {
                clearance = length(offset) - radius;
            }
            if (clearance <= aperture) {
                throw std::invalid_argument(
                    "sonar and receiver aperture must clear obstacles and pool fixtures");
            }
        }
    }
    require_count(config.settings.return_reflections, 0, 1, "return_reflections");
    if (config.settings.return_model == ReturnModel::ReceiverPaths) {
        const auto position = config.pose.position_m;
        const double clearance =
            std::min({position.x, position.y, position.z, config.pool.length_m - position.x,
                      config.pool.width_m - position.y, config.pool.depth_m - position.z});
        if (config.settings.receiver_radius_m >= clearance) {
            throw std::invalid_argument(
                "receiver_radius_m must be smaller than clearance to every pool wall");
        }
    }
}

bool Echo::is_multipath() const {
    return kind == EchoKind::Surface && interaction_count > 1;
}

Ping simulate_ping(const Config &config, unsigned angle_grad, double signal_ratio, std::uint64_t acquisition) {
    validate(config);
    require_range(signal_ratio, 0, 1, "signal_ratio");
    require_count(angle_grad, 0, 399, "angle_grad");
    const auto scene = scene_boxes(config);
    const ObstacleQuery boxes(scene);
    Ping ping;
    ping.angle_grad = angle_grad;
    ping.profile.resize(config.settings.range_samples);
    const double bin_width = config.settings.max_range_m / config.settings.range_samples;
    std::vector<double> water_width;
    if (config.settings.water_backscatter_per_m > 0) {
        water_width.resize(ping.profile.size());
    }
    const auto &settings = config.settings;
    const bool current_on = settings.water_current_x_m_s != 0 || settings.water_current_y_m_s != 0;
    // Without current each ray contributes a constant weight across whole bins.
    // Accumulate endpoint weights once and integrate whole bins in a backward pass.
    const auto first_water_bin = static_cast<std::size_t>(minimum_range_m / bin_width);
    std::vector<double> full_water_end_weights;
    if (!current_on && !water_width.empty()) {
        full_water_end_weights.resize(water_width.size());
    }
    const double kx = 4 * pi / config.pool.length_m;
    const double ky = 4 * pi / config.pool.width_m;
    const double start_x =
        kx * (config.pose.position_m.x - settings.water_current_x_m_s * settings.water_time_s);
    const double start_y =
        ky * (config.pose.position_m.y - settings.water_current_y_m_s * settings.water_time_s);
    for (std::size_t index = 0; index < ping.profile.size(); ++index) {
        ping.profile[index].center_range_m = (static_cast<double>(index) + 0.5) * bin_width;
    }

    const double extent = beam_extent_scale(settings);
    const double horizontal_width = horizontal_beam_width_deg * extent;
    const double vertical_width = vertical_beam_width_deg * extent;
    double horizontal_weight = settings.horizontal_rays;
    if (settings.beam_taper) {
        horizontal_weight = 0.0;
        for (unsigned horizontal = 0; horizontal < settings.horizontal_rays; ++horizontal) {
            horizontal_weight +=
                beam_gain(settings, fan_offset(horizontal, settings.horizontal_rays, horizontal_width), 0);
        }
    }
    double total_weight = 0.0;
    for (unsigned vertical = 0; vertical < settings.vertical_rays; ++vertical) {
        const double elevation = fan_offset(vertical, settings.vertical_rays, vertical_width);
        total_weight += std::cos(elevation * degrees_to_radians) * horizontal_weight *
                        beam_gain(settings, 0, elevation);
    }
    for (unsigned horizontal = 0; horizontal < settings.horizontal_rays; ++horizontal) {
        const double offset = fan_offset(horizontal, settings.horizontal_rays, horizontal_width);
        const double azimuth_deg = static_cast<double>(angle_grad) * 0.9 + offset;
        const double azimuth = azimuth_deg * degrees_to_radians;
        const double cos_azimuth = std::cos(azimuth), sin_azimuth = std::sin(azimuth);
        for (unsigned vertical = 0; vertical < config.settings.vertical_rays; ++vertical) {
            const double elevation_deg = fan_offset(vertical, settings.vertical_rays, vertical_width);
            const double elevation = elevation_deg * degrees_to_radians;
            const double cos_elevation = std::cos(elevation);
            const Vec3 local{cos_elevation * cos_azimuth, cos_elevation * sin_azimuth,
                             std::sin(elevation)};
            const Vec3 direction = rotate(local, config.pose);
            const unsigned ray_id = horizontal * config.settings.vertical_rays + vertical;
            const double gain = beam_gain(settings, offset, elevation_deg);
            const double weight = cos_elevation * gain / total_weight;
            if (!water_width.empty()) {
                const double water_weight = weight * gain;
                const double wall_range =
                    next_contact(config.pose.position_m, direction, config.pool, boxes).distance_m;
                if (!current_on) {
                    const double end = std::min(wall_range, settings.max_range_m);
                    if (end > minimum_range_m) {
                        const std::size_t last = std::min(water_width.size() - 1,
                                                          static_cast<std::size_t>(end / bin_width));
                        const double first_edge = static_cast<double>(first_water_bin + 1) * bin_width;
                        water_width[first_water_bin] +=
                            water_weight * (std::min(end, first_edge) - minimum_range_m);
                        if (last > first_water_bin) {
                            const double last_edge = static_cast<double>(last) * bin_width;
                            water_width[last] += water_weight * std::max(0.0, end - last_edge);
                            full_water_end_weights[last] += water_weight;
                        }
                    }
                } else {
                    for (std::size_t bin = first_water_bin; bin < water_width.size(); ++bin) {
                        const double begin = static_cast<double>(bin) * bin_width;
                        if (begin >= wall_range) {
                            break;
                        }
                        const double low = std::max(begin, minimum_range_m);
                        const double high = std::min(begin + bin_width, wall_range);
                        if (high <= low) {
                            continue;
                        }
                        const double r = (low + high) / 2;
                        // Concentration varies with current; the propagation speed is unchanged.
                        const double density = 1 + 0.18 * (std::sin(start_x + kx * direction.x * r) +
                                                            std::cos(start_y + ky * direction.y * r));
                        water_width[bin] += water_weight * (high - low) * density;
                    }
                }
            }
            if (config.settings.return_model == ReturnModel::Reciprocal) {
                trace_ray(config, boxes, direction, ray_id, azimuth_deg, elevation_deg, weight * gain, ping);
            } else {
                trace_receiver_ray(config, boxes, direction, ray_id, azimuth_deg, elevation_deg, weight,
                                   ping);
            }
        }
    }
    if (!full_water_end_weights.empty()) {
        double active_weight = 0;
        for (std::size_t bin = water_width.size(); bin > first_water_bin + 1;) {
            --bin;
            water_width[bin] += active_weight * bin_width;
            active_weight += full_water_end_weights[bin];
        }
    }
    if (config.settings.return_model == ReturnModel::ReceiverPaths) {
        receive_single_wall_specular(config, boxes, ping);
    }
    // Shell volume is solid_angle * range² * dr. Apply the existing two-way spreading
    // and absorption to its diffuse return, using bin-centre quadrature.
    const double fan_solid_angle = horizontal_beam_width_deg * degrees_to_radians * 2 *
                                   std::sin(vertical_beam_width_deg * degrees_to_radians / 2);
    for (std::size_t bin = 0; bin < water_width.size(); ++bin) {
        const double range = ping.profile[bin].center_range_m;
        const double spreading_range = std::max(reference_range_m, range);
        const double spreading = reference_range_m / spreading_range;
        // Modulate only distributed scatter. A unit-mean field preserves the
        // expected shell energy and stays independent of discrete targets.
        double modulation = 1;
        if (config.settings.receiver_sampling && config.settings.speckle_strength > 0) {
            const auto key = mix_receiver_key(acquisition) ^ mix_receiver_key(config.settings.receiver_seed) ^
                             (0x243f6a8885a308d3ULL + angle_grad*2048ULL + bin);
            modulation += config.settings.speckle_strength * (unit_exponential(key)-1);
        }
        ping.profile[bin].volume_intensity += modulation *
            config.settings.water_backscatter_per_m * fan_solid_angle * range * range *
            water_width[bin] * spreading * spreading * spreading * spreading *
            std::exp(-2 * config.settings.absorption_per_m * range);
    }
    scatter_volume(config, boxes, angle_grad, ping);
    if (signal_ratio != 1) {
        for (auto &bin : ping.profile) {
            bin.direct_intensity *= signal_ratio;
            bin.multipath_intensity *= signal_ratio;
            bin.hull_intensity *= signal_ratio;
            bin.volume_intensity *= signal_ratio;
        }
        for (auto &echo : ping.echoes) echo.relative_intensity *= signal_ratio;
    }
    apply_receiver_effects(config, ping, acquisition);
    shape_receiver_profile(settings, ping.profile);
    digitize(settings, ping.profile);
    for (auto &echo : ping.echoes) {
        if (echo.return_kind == ReturnKind::Reciprocal) {
            echo.return_start_vertex = echo.outward_hits;
            echo.outbound_path_m = echo.apparent_range_m;
            echo.return_path_m = echo.apparent_range_m;
            const auto angles = local_angles(echo.path[echo.path.size() - 2].position_m -
                                                 echo.path.back().position_m,
                                             config.pose);
            echo.arrival_azimuth_deg = angles.first;
            echo.arrival_elevation_deg = angles.second;
            if (echo.kind == EchoKind::Volume) {
                echo.return_kind = ReturnKind::Volume;
            }
        }
    }
    return ping;
}

} // namespace sonar
