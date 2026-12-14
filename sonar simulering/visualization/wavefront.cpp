#include "wavefront.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace viewer {
namespace {

constexpr double radians = 3.14159265358979323846 / 180.0;
constexpr unsigned maximum_rays = 262144;
// With the explicit 100 ms horizon, c<=10000 m/s and sides>=0.01 m, an adjacent
// midpoint fan pair crosses fewer than 38000 mirror planes even at the coarsest
// vertical grid. Keep a fixed bound above that validated worst case.
constexpr std::size_t maximum_chord_splits = 65536;

double coordinate(sonar::Vec3 value, unsigned axis) {
    return axis == 0 ? value.x : axis == 1 ? value.y : value.z;
}

sonar::Vec3 rotate(sonar::Vec3 value, const sonar::Pose &pose) {
    // Same local-to-pool Rz(yaw) Ry(pitch) Rx(roll) convention as the numerical core.
    const double roll = pose.roll_deg * radians;
    const double pitch = pose.pitch_deg * radians;
    const double yaw = pose.yaw_deg * radians;
    const sonar::Vec3 rolled{value.x, std::cos(roll) * value.y - std::sin(roll) * value.z,
                             std::sin(roll) * value.y + std::cos(roll) * value.z};
    const sonar::Vec3 pitched{std::cos(pitch) * rolled.x + std::sin(pitch) * rolled.z, rolled.y,
                              -std::sin(pitch) * rolled.x + std::cos(pitch) * rolled.z};
    return {std::cos(yaw) * pitched.x - std::sin(yaw) * pitched.y,
            std::sin(yaw) * pitched.x + std::cos(yaw) * pitched.y, pitched.z};
}

double fold(double unfolded, double dimension) {
    double phase = std::fmod(unfolded, 2 * dimension);
    if (phase < 0) {
        phase += 2 * dimension;
    }
    return phase <= dimension ? phase : 2 * dimension - phase;
}

sonar::Vec3 fold(sonar::Vec3 unfolded, sonar::Vec3 dimensions) {
    return {fold(unfolded.x, dimensions.x), fold(unfolded.y, dimensions.y),
            fold(unfolded.z, dimensions.z)};
}

unsigned crossings(sonar::Vec3 unfolded, sonar::Vec3 dimensions) {
    unsigned result = 0;
    for (unsigned axis = 0; axis < 3; ++axis) {
        const double cell = coordinate(unfolded, axis) / coordinate(dimensions, axis);
        // Count exact contacts consistently for either launch direction.
        result += static_cast<unsigned>(cell <= 0 ? 1 + std::floor(-cell) : std::floor(cell));
    }
    return result;
}

double reflected_component(double unfolded, double dimension, double incoming) {
    double cell = std::floor(unfolded / dimension);
    // At a wall use the outgoing side, including negative-direction exact contacts.
    if (incoming < 0 && unfolded / dimension == cell) {
        cell -= 1;
    }
    return std::fmod(std::abs(cell), 2.0) == 0 ? incoming : -incoming;
}

double transport_energy(const WavefrontRay &ray, sonar::Vec3 unfolded, sonar::Vec3 dimensions,
                        double traveled_m, double absorption_per_m, std::array<int, 3> &cells) {
    double log_energy = -absorption_per_m * traveled_m;
    for (unsigned axis = 0; axis < 3; ++axis) {
        const double coordinate_m = coordinate(unfolded, axis);
        const double direction = coordinate(ray.direction, axis);
        const double dimension = coordinate(dimensions, axis);
        const double scaled = coordinate_m / dimension;
        const int cell = static_cast<int>(std::floor(scaled));
        cells[axis] = cell;
        unsigned contacts = 0;
        if (direction > 0 && cell > 0) {
            contacts = static_cast<unsigned>(cell);
        } else if (direction < 0 && coordinate_m <= 0) {
            contacts = static_cast<unsigned>(-cell) + (scaled == cell ? 1U : 0U);
        }
        // The first contacted face is selected by launch direction; low and high
        // walls alternate. Exact contacts include the outgoing reflection loss.
        const unsigned first = (contacts + 1) / 2;
        const unsigned second = contacts / 2;
        const unsigned low = direction < 0 ? first : second;
        const unsigned high = direction > 0 ? first : second;
        if (low) {
            log_energy += low * ray.log_face_survival[2 * axis];
        }
        if (high) {
            log_energy += high * ray.log_face_survival[2 * axis + 1];
        }
    }
    const double range = std::max(1.0, traveled_m);
    return ray.launch_gain * std::exp(log_energy) / (range * range);
}

void append_folded_chord(WavefrontFrame &frame, std::size_t first, std::size_t second,
                         sonar::Vec3 start, sonar::Vec3 end, sonar::Vec3 dimensions,
                         std::vector<double> &splits) {
    const auto delta = end - start;
    splits.clear();
    // A chord in unfolded space is piecewise linear after folding. Insert each
    // mirror-plane crossing instead of joining two reflected branches through the pool.
    for (unsigned axis = 0; axis < 3; ++axis) {
        const double a = coordinate(start, axis);
        const double b = coordinate(end, axis);
        if (a == b) {
            continue;
        }
        const double dimension = coordinate(dimensions, axis);
        const auto lower = static_cast<int>(std::floor(std::min(a, b) / dimension)) + 1;
        const auto upper = static_cast<int>(std::ceil(std::max(a, b) / dimension)) - 1;
        for (int plane = lower; plane <= upper; ++plane) {
            splits.push_back((static_cast<double>(plane) * dimension - a) / (b - a));
            if (splits.size() > maximum_chord_splits) {
                throw std::runtime_error("geometric wavefront chord exceeds its seam budget");
            }
        }
    }
    std::sort(splits.begin(), splits.end());
    double previous = -1;
    std::size_t last = first;
    for (double fraction : splits) {
        if (fraction <= 0 || fraction >= 1 || std::abs(fraction - previous) < 1e-12) {
            continue;
        }
        const auto unfolded = start + delta * fraction;
        const auto index = frame.points.size();
        constexpr unsigned seam = std::numeric_limits<unsigned>::max();
        const double energy = frame.points[first].relative_energy * (1 - fraction) +
                              frame.points[second].relative_energy * fraction;
        frame.points.push_back({seam,
                                seam,
                                seam,
                                crossings(unfolded, dimensions),
                                fold(unfolded, dimensions),
                                {},
                                energy});
        frame.links.emplace_back(last, index);
        last = index;
        previous = fraction;
    }
    frame.links.emplace_back(last, second);
}

// The first convex contact expands a ray bundle in one (cylinder) or
// two (sphere) transverse directions. Paraxial approximation about normal
// incidence. At equal outgoing and incoming distances this gives the same
// 1 + distance/radius correction as the single specular receiver path.
struct ConvexSpread {
    double inbound_m{};
    double radius_m{};
    bool sphere{};

    double factor(double distance_m) const {
        if (radius_m == 0 || distance_m <= inbound_m) return 1;
        const double ratio = 1 + 2 * inbound_m * (distance_m - inbound_m) / (radius_m * distance_m);
        return sphere ? 1 / (ratio * ratio) : 1 / ratio;
    }
};

sonar::Vec3 cross(sonar::Vec3 a, sonar::Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

// Equal solid angle cells with weights proportional to cosine. The midpoint
// cosines sum to N/2. Keep the directions fixed so replay and scrubbing agree.
const auto &hemisphere() {
    static const auto directions = [] {
        std::array<sonar::Vec3, diffuse_directions> result{};
        constexpr double golden_angle = 2.399963229728653;
        for (unsigned i = 0; i < diffuse_directions; ++i) {
            const double z = (i + 0.5) / diffuse_directions;
            const double r = std::sqrt(1 - z * z);
            result[i] = {r * std::cos(i * golden_angle), r * std::sin(i * golden_angle), z};
        }
        return result;
    }();
    return directions;
}

void scatter(const GeometricWavefront &front, const sonar::RayContact &hit, sonar::Vec3 incoming,
             double remaining, double incident, WavefrontFrame &frame, unsigned centre_contact,
             FrontTraceCache *cache, unsigned ray_id, unsigned segment,
             const sonar::ObstacleQuery &scene, bool sparse) {
    // At simultaneous edge contacts there is no single scattering normal.
    if (hit.mask & (hit.mask - 1)) return;
    auto normal = hit.curved_normal;
    if (hit.mask) {
        const unsigned axis = static_cast<unsigned>(hit.primary) / 2;
        const double sign = coordinate(incoming, axis) > 0 ? -1.0 : 1.0;
        normal = axis == 0 ? sonar::Vec3{sign, 0, 0}
               : axis == 1 ? sonar::Vec3{0, sign, 0} : sonar::Vec3{0, 0, sign};
    }
    if (incident <= 0) return;
    const double mu = -sonar::dot(incoming, normal);
    const double fraction = sonar::diffuse_fraction(front.settings, front.pool, hit, mu);
    if (centre_contact) {
        const auto &pool = front.pool;
        const double material = hit.obstacle_id ? hit.obstacle_reflection
            : hit.primary == sonar::Surface::Floor ? pool.floor_reflection
            : hit.primary == sonar::Surface::WaterSurface ? pool.surface_reflection : pool.wall_reflection;
        const double coherent = front.settings.surface_model == sonar::SurfaceModel::Legacy &&
                                hit.obstacle_roughness_m < 0
            ? 1 - front.settings.backscatter_fraction
            : sonar::contact_surface_response(front.settings, hit, mu).coherent_share;
        frame.centre_split = ContactSplit{centre_contact, material * coherent, fraction};
    }
    if (fraction <= 0) return;
    const auto basis = cross(normal, std::abs(normal.z) < 0.9 ? sonar::Vec3{0, 0, 1}
                                                             : sonar::Vec3{0, 1, 0});
    const auto u = basis * (1 / sonar::length(basis));
    const auto v = cross(normal, u);
    const double energy = incident * fraction * std::exp(-front.absorption_per_m * remaining) /
                          std::max(1.0, remaining * remaining);
    // All samples from this contact travel on fixed rays. Only their travel
    // distance and energy change between frames.
    FrontTraceCache::DiffuseStops *stops = nullptr;
    if (cache) {
        for (auto &entry : cache->stops)
            if (entry.ray_id == ray_id && entry.segment == segment) stops = &entry;
        if (!stops) {
            cache->stops.push_back({ray_id, segment, {}});
            stops = &cache->stops.back();
            stops->distances.fill(-1);
        }
    }
    // A fixed subset of the same directions avoids flicker and retains
    // the original per-dot brightness when several pulses overlap.
    for (unsigned i = sparse ? 4U : 0U; i < diffuse_directions; i += sparse ? 8U : 1U) {
        const auto &p = hemisphere()[i];
        const auto direction = u * p.x + v * p.y + normal * p.z;
        double distance = stops ? stops->distances[i] : -1;
        if (distance < 0) {
            distance = sonar::next_contact(hit.position_m, direction, front.pool, scene).distance_m;
            if (stops) stops->distances[i] = distance;
        }
        if (remaining <= distance) {
            frame.diffuse.push_back({hit.position_m + direction * remaining,
                                     energy * (2 * p.z / diffuse_directions)});
        }
    }
}

constexpr unsigned contact_limit = 512;
struct History {
    std::uint64_t path;
    bool hit_object;
};

// Five representative elevations on the central column, independent of
// image resolution. They are examples, not an integral over the transmit fan.
bool diffuse_probe(const GeometricWavefront &geometry, const WavefrontRay &ray) {
    const auto n = geometry.vertical_rays;
    const auto v = ray.ray_id % n;
    return ray.ray_id / n == geometry.horizontal_rays / 2 &&
           (v == n / 10 || v == 3 * n / 10 || v == n / 2 || v == 7 * n / 10 || v == 9 * n / 10);
}

History trace_front_ray(const GeometricWavefront &geometry, const WavefrontRay &ray,
                        double traveled_m, WavefrontFrame &frame, bool diffuse, FrontTraceCache *cache,
                        const sonar::ObstacleQuery &scene, bool sparse) {
    ConvexSpread spread;
    auto position = geometry.origin_m;
    auto direction = ray.direction;
    double remaining = traveled_m;
    double box_survival = 1;
    double log_survival = 0;
    bool curved_contact = false;
    bool hit_object = false;
    const auto coherence = [&](const sonar::RayContact &contact, double mu) {
        return geometry.settings.surface_model == sonar::SurfaceModel::Legacy &&
               contact.obstacle_roughness_m < 0
            ? 1 - geometry.settings.backscatter_fraction
            : sonar::contact_surface_response(geometry.settings, contact, mu).coherent_share;
    };
    std::uint64_t path = 14695981039346656037ULL;
    unsigned segment = 0;
    while (remaining > 0 && segment < contact_limit) {
        sonar::RayContact contact;
        if (cache && segment < cache->contacts.size()) {
            auto &layer = cache->contacts[segment];
            if (layer.empty()) {
                sonar::RayContact unknown;
                unknown.distance_m = -1;
                layer.resize(geometry.rays.size(), unknown);
            }
            auto &stored = layer[ray.ray_id];
            if (stored.distance_m < 0)
                stored = sonar::next_contact(position, direction, geometry.pool, scene);
            contact = stored;
        } else {
            contact = sonar::next_contact(position, direction, geometry.pool, scene);
        }
        if (contact.distance_m > remaining) {
            position = position + direction * remaining;
            remaining = 0;
            break;
        }
        position = contact.position_m;
        remaining -= contact.distance_m;
        ++segment;
        const double inbound = traveled_m - remaining;
        if (diffuse && segment <= 3) {
            const double incident = ray.launch_gain * box_survival * spread.factor(inbound) *
                std::exp(log_survival - geometry.absorption_per_m * inbound) /
                std::max(1.0, inbound * inbound);
            const bool centre = ray.ray_id % geometry.vertical_rays == geometry.vertical_rays / 2;
            scatter(geometry, contact, direction, remaining, incident, frame, centre ? segment : 0,
                    cache, ray.ray_id, segment, scene, sparse);
        }
        if (geometry.boxes.empty() && segment == 3) return {};
        hit_object |= contact.obstacle_id != 0;
        // A zero mask covers rotated faces, cylinder rims and spheres.
        // Keep separate reflecting surfaces separate even on the same solid.
        unsigned surface = contact.mask;
        if (!surface) {
            surface = 64 + static_cast<unsigned>(contact.primary);
            const auto &box = geometry.boxes[contact.obstacle_id - 1];
            if (contact.facet) surface = 80 + contact.facet;
            const bool sphere = box.shape == sonar::ObstacleShape::Sphere;
            const bool cylinder = box.shape == sonar::ObstacleShape::Cylinder;
            if (spread.radius_m == 0 && (sphere || (cylinder && contact.curved_normal.z == 0))) {
                spread = {inbound, (box.max_m.x - box.min_m.x) / 2, sphere};
            }
            if (cylinder) {
                surface = contact.curved_normal.z > 0 ? 70 : contact.curved_normal.z < 0 ? 71 : 72;
            }
        }
        path = (path ^ ((static_cast<std::uint64_t>(contact.obstacle_id) << 8) | surface)) *
               1099511628211ULL;
        if (contact.mask == 0) {
            const double mu = sonar::dot(direction, contact.curved_normal);
            box_survival *= contact.obstacle_reflection * coherence(contact, std::abs(mu));
            direction = sonar::reflect(direction, contact.curved_normal);
            curved_contact = true;
        }
        for (unsigned face = 0; face < 6; ++face) {
            if (!(contact.mask & (1U << face))) {
                continue;
            }
            // Incidence is unchanged by axis-aligned reflections. Reuse the
            // wall/roughness weights; box faces use the box material instead.
            if (curved_contact) {
                const double material = contact.obstacle_id ? contact.obstacle_reflection
                    : face == 4 ? geometry.pool.floor_reflection
                    : face == 5 ? geometry.pool.surface_reflection : geometry.pool.wall_reflection;
                box_survival *= material * coherence(contact, std::abs(coordinate(direction, face / 2)));
            } else if (contact.obstacle_id) {
                const double share = contact.obstacle_roughness_m < 0 ? ray.coherent[face / 2]
                    : coherence(contact, std::abs(coordinate(direction, face / 2)));
                box_survival *= contact.obstacle_reflection * share;
            } else {
                log_survival += ray.log_face_survival[face];
            }
            if (face < 2) {
                direction.x = -direction.x;
            } else if (face < 4) {
                direction.y = -direction.y;
            } else {
                direction.z = -direction.z;
            }
        }
    }
    if (geometry.boxes.empty()) return {};
    const double range = std::max(1.0, traveled_m);
    const double energy = remaining > 0 ? 0
        : ray.launch_gain * box_survival * spread.factor(traveled_m) *
            std::exp(log_survival - geometry.absorption_per_m * traveled_m) / (range * range);
    frame.points.push_back({ray.ray_id, ray.ray_id / geometry.vertical_rays,
                            ray.ray_id % geometry.vertical_rays, segment, position,
                            remaining > 0 ? sonar::Vec3{} : direction, energy});
    return {path, hit_object};
}

void sample_box_scene(const GeometricWavefront &geometry, double traveled_m, WavefrontFrame &frame,
                      bool diffuse, FrontTraceCache *cache, bool sparse) {
    const sonar::ObstacleQuery scene(geometry.boxes);
    std::vector<History> paths;
    paths.reserve(geometry.rays.size());
    for (const auto &ray : geometry.rays) {
        paths.push_back(trace_front_ray(geometry, ray, traveled_m, frame,
                                        diffuse && diffuse_probe(geometry, ray), cache, scene, sparse));
    }
    // Most mesh edges occupy a small part of the pool. Cull once per front
    // instead of rechecking the entire course twice for every adjacent pair.
    if (frame.points.empty()) return;
    auto lo = frame.points.front().position_m, hi = lo;
    for (const auto &point : frame.points) {
        const auto p = point.position_m;
        lo = {std::min(lo.x,p.x), std::min(lo.y,p.y), std::min(lo.z,p.z)};
        hi = {std::max(hi.x,p.x), std::max(hi.y,p.y), std::max(hi.z,p.z)};
    }
    const auto nearby = sonar::obstacles_in_bounds(geometry.boxes, lo, hi);
    const auto blocked = [&](std::size_t a, std::size_t b) {
        // A folded seam may extend beyond both original endpoints.
        const auto &boxes = a < paths.size() && b < paths.size() ? nearby : geometry.boxes;
        const auto x = frame.points[a].position_m, y = frame.points[b].position_m;
        return sonar::obstacle_blocks_segment(boxes, x, y) ||
               sonar::obstacle_blocks_segment(boxes, y, x);
    };
    std::vector<double> splits;
    const auto link = [&](std::size_t a, std::size_t b) {
        const auto &first = frame.points[a];
        const auto &second = frame.points[b];
        if (first.segment_index >= contact_limit || second.segment_index >= contact_limit) {
            return;
        }
        if (paths[a].path != paths[b].path || first.segment_index != second.segment_index) {
            if (paths[a].hit_object || paths[b].hit_object) {
                return;
            }
            // Pool-only rays can meet at a floor, ceiling or wall even if the
            // scene contains objects elsewhere. Check every folded piece.
            const auto old_links = frame.links.size(), old_points = frame.points.size();
            append_folded_chord(frame, a, b,
                                geometry.origin_m + geometry.rays[a].direction * traveled_m,
                                geometry.origin_m + geometry.rays[b].direction * traveled_m,
                                geometry.dimensions_m, splits);
            for (auto i = old_links; i < frame.links.size(); ++i) {
                if (blocked(frame.links[i].first, frame.links[i].second)) {
                    frame.links.resize(old_links);
                    frame.points.resize(old_points);
                    break;
                }
            }
            return;
        }
        if (paths[a].hit_object) {
            // Convex reflections can magnify one grid interval into a long
            // chord through empty space. Do not draw that unresolved span.
            const auto gap = first.position_m - second.position_m;
            const auto spacing = (geometry.rays[a].direction - geometry.rays[b].direction) * traveled_m;
            if (sonar::dot(gap, gap) > 36 * sonar::dot(spacing, spacing) + 1e-16) {
                return;
            }
        }
        if (!blocked(a, b)) {
            frame.links.emplace_back(a, b);
        }
    };
    for (std::size_t i = 0; i < geometry.rays.size(); ++i) {
        if (i + geometry.vertical_rays < geometry.rays.size()) {
            link(i, i + geometry.vertical_rays);
        }
        if ((i + 1) % geometry.vertical_rays != 0) {
            link(i, i + 1);
        }
    }
}

} // namespace

GeometricWavefront make_wavefront(const sonar::Config &config, unsigned angle_grad,
                                  unsigned horizontal_rays, unsigned vertical_rays) {
    sonar::validate(config);
    if (angle_grad > 399 || horizontal_rays == 0 || vertical_rays == 0 ||
        horizontal_rays > maximum_rays || vertical_rays > maximum_rays ||
        static_cast<std::size_t>(horizontal_rays) * vertical_rays > maximum_rays) {
        throw std::invalid_argument("wavefront requires angle 0..399 and 1..262144 total rays");
    }
    GeometricWavefront result{horizontal_rays,
                              vertical_rays,
                              config.settings.sound_speed_m_s,
                              config.settings.max_range_m,
                              config.pose.position_m,
                              {config.pool.length_m, config.pool.width_m, config.pool.depth_m},
                              {},
                              config.settings.absorption_per_m,
                              config.pool,
                              sonar::scene_boxes(config),
                              config.settings};
    result.rays.reserve(static_cast<std::size_t>(horizontal_rays) * vertical_rays);
    const double extent = sonar::beam_extent_scale(config.settings);
    for (unsigned horizontal = 0; horizontal < horizontal_rays; ++horizontal) {
        const double azimuth_offset = ((horizontal + 0.5) / horizontal_rays - 0.5) *
                                      sonar::horizontal_beam_width_deg * extent;
        const double azimuth = (angle_grad * 0.9 + azimuth_offset) * radians;
        for (unsigned vertical = 0; vertical < vertical_rays; ++vertical) {
            const double elevation_deg = ((vertical + 0.5) / vertical_rays - 0.5) *
                                         sonar::vertical_beam_width_deg * extent;
            const double elevation = elevation_deg * radians;
            const sonar::Vec3 local{std::cos(elevation) * std::cos(azimuth),
                                    std::cos(elevation) * std::sin(azimuth), std::sin(elevation)};
            WavefrontRay ray{horizontal * vertical_rays + vertical, rotate(local, config.pose)};
            ray.launch_gain = sonar::beam_gain(config.settings, azimuth_offset, elevation_deg);
            for (unsigned face = 0; face < 6; ++face) {
                const double mu = std::abs(coordinate(ray.direction, face / 2));
                const double material = face == 4   ? config.pool.floor_reflection
                                        : face == 5 ? config.pool.surface_reflection
                                                    : config.pool.wall_reflection;
                const double coherent =
                    config.settings.surface_model == sonar::SurfaceModel::Legacy
                        ? 1 - config.settings.backscatter_fraction
                        : sonar::surface_response(config.settings, mu).coherent_share;
                ray.coherent[face / 2] = coherent;
                const double survival = material * coherent;
                ray.log_face_survival[face] =
                    survival > 0 ? std::log(survival) : -std::numeric_limits<double>::infinity();
            }
            result.rays.push_back(ray);
        }
    }
    return result;
}

double GeometricWavefront::duration_s(double horizon_s) const {
    if (!std::isfinite(horizon_s) || (horizon_s != 0 && (horizon_s < 0.001 || horizon_s > 0.1))) {
        throw std::invalid_argument(
            "explicit geometric wavefront horizon must be 0.001..0.1 seconds");
    }
    return horizon_s == 0 ? max_range_m / sound_speed_m_s : horizon_s;
}

WavefrontFrame GeometricWavefront::sample_at_time(double time_s, double horizon_s) const {
    WavefrontFrame frame;
    sample_into(time_s, frame, horizon_s);
    return frame;
}

void GeometricWavefront::sample_into(double time_s, WavefrontFrame &frame, double horizon_s,
                                    bool include_diffuse, FrontTraceCache *cache, bool sparse_diffuse) const {
    if (!std::isfinite(time_s) || time_s < 0) {
        throw std::invalid_argument("geometric wavefront time must be finite and nonnegative");
    }
    const double duration = duration_s(horizon_s);
    frame.points.clear();
    frame.links.clear();
    frame.diffuse.clear();
    frame.centre_split.reset();
    if (time_s > duration) {
        return;
    }
    const double traveled_m = sound_speed_m_s * time_s;
    frame.points.reserve(rays.size());
    frame.links.reserve(2 * rays.size());
    if (!boxes.empty()) {
        sample_box_scene(*this, traveled_m, frame, include_diffuse, cache, sparse_diffuse);
        return;
    }
    std::vector<std::array<int, 3>> cells(rays.size());
    for (const auto &ray : rays) {
        if (include_diffuse && diffuse_probe(*this, ray)) {
            trace_front_ray(*this, ray, traveled_m, frame, true, cache,
                            sonar::ObstacleQuery(boxes), sparse_diffuse);
        }
        const auto position = origin_m + ray.direction * traveled_m;
        frame.points.push_back({ray.ray_id,
                                ray.ray_id / vertical_rays,
                                ray.ray_id % vertical_rays,
                                crossings(position, dimensions_m),
                                fold(position, dimensions_m),
                                {reflected_component(position.x, dimensions_m.x, ray.direction.x),
                                 reflected_component(position.y, dimensions_m.y, ray.direction.y),
                                 reflected_component(position.z, dimensions_m.z, ray.direction.z)},
                                transport_energy(ray, position, dimensions_m, traveled_m,
                                                 absorption_per_m, cells[ray.ray_id])});
    }
    // Reuse one seam scratch buffer for every neighbor edge in this frame.
    std::vector<double> splits;
    const auto connect = [&](std::size_t first, std::size_t second) {
        // A chord inside one unfolded box cell folds affinely: no seam work is
        // necessary. Most dense-grid neighbor pairs satisfy this condition.
        if (cells[first] == cells[second]) {
            frame.links.emplace_back(first, second);
        } else {
            append_folded_chord(frame, first, second, origin_m + rays[first].direction * traveled_m,
                                origin_m + rays[second].direction * traveled_m, dimensions_m,
                                splits);
        }
    };
    for (unsigned horizontal = 0; horizontal < horizontal_rays; ++horizontal) {
        for (unsigned vertical = 0; vertical < vertical_rays; ++vertical) {
            const std::size_t ray = static_cast<std::size_t>(horizontal) * vertical_rays + vertical;
            if (horizontal + 1 < horizontal_rays) {
                connect(ray, ray + vertical_rays);
            }
            if (vertical + 1 < vertical_rays) {
                connect(ray, ray + 1);
            }
        }
    }
}

} // namespace viewer
