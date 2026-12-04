#include "sonar/simulator.hpp"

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

Hit obstacle_hit(Vec3 origin, Vec3 direction, const ObstacleBox &box, unsigned id) {
    constexpr double eps = 1e-10;
    double entry = -std::numeric_limits<double>::infinity();
    double exit = std::numeric_limits<double>::infinity();
    unsigned face = 0;
    for (unsigned axis = 0; axis < 3; ++axis) {
        const double speed = coordinate(direction, axis);
        const double start = coordinate(origin, axis);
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
    return {origin + direction * distance, distance, static_cast<std::uint8_t>(1U << face),
            static_cast<Surface>(face), id};
}

} // namespace

RayContact next_contact(Vec3 origin, Vec3 direction, const Pool &pool,
                        const std::vector<ObstacleBox> &boxes) {
    auto nearest = pool_hit(origin, direction, pool);
    if (!boxes.empty()) {
        for (unsigned index = 0; index < boxes.size(); ++index) {
            const auto hit = obstacle_hit(origin, direction, boxes[index], index + 1);
            if (hit.distance_m < nearest.distance_m) {
                nearest = hit;
            }
        }
    }
    return nearest;
}

bool obstacle_blocks_segment(const std::vector<ObstacleBox> &boxes, Vec3 start, Vec3 end) {
    if (boxes.empty()) {
        return false;
    }
    const auto delta = end - start;
    const double distance = length(delta);
    if (distance <= 1e-10) {
        return false;
    }
    const auto direction = delta * (1 / distance);
    for (unsigned index = 0; index < boxes.size(); ++index) {
        if (obstacle_hit(start, direction, boxes[index], index + 1).distance_m < distance - 1e-9) {
            return true;
        }
    }
    return false;
}

namespace {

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
    return hit.obstacle_id ? obstacle_reflection : reflection_coefficient(face, config.pool);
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
    for (std::size_t index = first_bin; index < profile.size(); ++index) {
        const double lower = static_cast<double>(index) * bin_width;
        if (lower >= end) {
            break;
        }
        const double upper = lower + bin_width;
        const double overlap =
            std::max(0.0, std::min(end, upper) - std::max({start, lower, minimum_range_m}));
        const double contribution = echo.relative_intensity * overlap / pulse_width_m;
        if (echo.kind == EchoKind::Volume) {
            profile[index].volume_intensity += contribution;
        } else if (echo.is_multipath()) {
            profile[index].multipath_intensity += contribution;
        } else {
            profile[index].direct_intensity += contribution;
        }
    }
}

void trace_ray(const Config &config, const std::vector<ObstacleBox> &boxes,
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
        outward_path.push_back({hit.position_m, hit.mask, false, hit.obstacle_id});
        const unsigned primary_axis = static_cast<unsigned>(hit.primary) / 2;
        const double incidence_cosine = std::abs(coordinate(direction, primary_axis));
        const auto response = surface_response(config.settings, incidence_cosine);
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
        for (unsigned face = 0; face < 6; ++face) {
            if ((hit.mask & (1U << face)) == 0) {
                continue;
            }
            const auto continuing =
                surface_response(config.settings, std::abs(coordinate(direction, face / 2)));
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

bool receiver_beam(Vec3 receiver_to_source, const Config &config, unsigned angle_grad) {
    const auto angles = local_angles(receiver_to_source, config.pose);
    return std::abs(std::remainder(angles.first - angle_grad * 0.9, 360.0)) <=
               horizontal_beam_width_deg / 2 + 1e-10 &&
           std::abs(angles.second) <= vertical_beam_width_deg / 2 + 1e-10;
}

double coherent_share(const Settings &settings, double mu) {
    return settings.surface_model == SurfaceModel::Legacy
               ? 1.0 - settings.backscatter_fraction
               : surface_response(settings, mu).coherent_share;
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
                  ReturnKind kind) {
    const double total = outbound_m + return_m;
    if (energy <= 0 || total > 2 * config.settings.max_range_m ||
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
              total / config.settings.sound_speed_m_s,
              total / 2,
              energy,
              total / 2 >= minimum_range_m && total / 2 < config.settings.max_range_m,
              std::move(path)};
    echo.return_kind = kind;
    echo.return_start_vertex = outward_hits;
    echo.outbound_path_m = outbound_m;
    echo.return_path_m = return_m;
    echo.arrival_azimuth_deg = arrival.first;
    echo.arrival_elevation_deg = arrival.second;
    accumulate_profile(config, echo, ping.profile);
    ping.echoes.push_back(std::move(echo));
}

// A flat wall's monostatic specular path is normal to the wall. Evaluate it
// independently of the angular grid used for diffuse and higher-order returns.
void receive_single_wall_specular(const Config &config, const std::vector<ObstacleBox> &boxes, Ping &ping) {
    const auto receiver = config.pose.position_m;
    const double fan_solid_angle = horizontal_beam_width_deg * degrees_to_radians * 2 *
                                   std::sin(vertical_beam_width_deg * degrees_to_radians / 2);
    const auto first_ray_id = config.settings.horizontal_rays * config.settings.vertical_rays;
    for (unsigned face = 0; face < 6; ++face) {
        const auto direction = face_normal(face);
        if (!receiver_beam(direction, config, ping.angle_grad)) {
            continue;
        }
        const auto hit = next_contact(receiver, direction, config.pool, boxes);
        const double total_m = 2 * hit.distance_m;
        if (total_m > 2 * config.settings.max_range_m) {
            continue;
        }
        // The mirrored aperture subtends a cone at the transmitter. Approximate
        // its overlap with the fan by evaluating the fan at the cone axis.
        const double ratio = config.settings.receiver_radius_m / total_m;
        const double cone_solid_angle = 2 * pi * ratio * ratio / (1 + std::sqrt(1 - ratio * ratio));
        const double fraction = std::min(1.0, cone_solid_angle / fan_solid_angle);
        const double survival =
            contact_reflection(config, hit, hit.primary) * coherent_share(config.settings, 1);
        const auto angles = local_angles(direction, config.pose);
        receive_path(
            config, ping,
            {{receiver, 0}, {hit.position_m, hit.mask, false, hit.obstacle_id}, {receiver, 0}},
            first_ray_id + face, angles.first, angles.second, 1, 1, hit.distance_m, hit.distance_m,
            specular_energy(config, fraction, survival, total_m), ReturnKind::SpecularReceiver);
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

void diffuse_connections(const Config &config, const std::vector<ObstacleBox> &boxes,
                         unsigned angle_grad, const Hit &hit, Vec3 incoming,
                         const std::vector<PathVertex> &prefix, unsigned ray_id, double azimuth_deg,
                         double elevation_deg, double outbound_m, double survival,
                         double ray_weight, Ping &ping) {
    const unsigned outward_hits = static_cast<unsigned>(prefix.size() - 1);
    const auto normal = face_normal(static_cast<unsigned>(hit.primary));
    const double mu_in = std::abs(dot(incoming, normal));
    const double share =
        config.settings.surface_model == SurfaceModel::Legacy
            ? config.settings.backscatter_fraction
            : (1 - coherent_share(config.settings, mu_in)) * config.settings.backscatter_fraction;
    const double diffuse = contact_reflection(config, hit, hit.primary) * share * mu_in;
    if (diffuse == 0 || survival == 0) {
        return;
    }
    const auto receiver = config.pose.position_m;
    const auto connect = [&](bool reflected, unsigned face) {
        Vec3 contact{};
        if (reflected && !image_connection(hit.position_m, face, config, contact)) {
            return;
        }
        const Vec3 first_target = reflected ? contact : receiver;
        const auto first_delta = first_target - hit.position_m;
        const double first_length = length(first_delta);
        if (first_length <= 1e-10) {
            return;
        }
        const Vec3 departure = first_delta * (1 / first_length);
        const double mu_out = (hit.obstacle_id ? 1 : -1) * dot(departure, normal);
        const auto arrival_source = reflected ? contact : hit.position_m;
        if (mu_out <= 0 || !receiver_beam(arrival_source - receiver, config, angle_grad) ||
            obstacle_blocks_segment(boxes, hit.position_m, first_target) ||
            (reflected && obstacle_blocks_segment(boxes, contact, receiver))) {
            return;
        }
        const double return_m = first_length + (reflected ? length(receiver - contact) : 0);
        if (outbound_m + return_m > 2 * config.settings.max_range_m) {
            return;
        }
        double return_survival = 1;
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
            ray_weight * survival * diffuse * mu_out * return_survival * capture *
            std::pow(reference_range_m / std::max(reference_range_m, outbound_m), 2) *
            std::exp(-config.settings.absorption_per_m * (outbound_m + return_m));
        auto path = prefix;
        if (reflected) {
            path.push_back({contact, static_cast<std::uint8_t>(1U << face)});
        }
        path.push_back({receiver, 0});
        receive_path(config, ping, std::move(path), ray_id, azimuth_deg, elevation_deg,
                     outward_hits, outward_hits + (reflected ? 1U : 0U), outbound_m, return_m,
                     energy, ReturnKind::DiffuseReceiver);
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

void trace_receiver_ray(const Config &config, const std::vector<ObstacleBox> &boxes,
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
                if (dot(miss, miss) <= radius * radius &&
                    receiver_beam(direction * -1, config, ping.angle_grad)) {
                    auto received = path;
                    received.push_back({current + direction * closest_m, 0});
                    const auto energy =
                        specular_energy(config, ray_weight, survival, traveled + closest_m);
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
        path.push_back({hit.position_m, hit.mask, false, hit.obstacle_id});
        diffuse_connections(config, boxes, ping.angle_grad, hit, direction, path, ray_id, azimuth_deg,
                            elevation_deg, traveled, survival, ray_weight, ping);
        for (unsigned face = 0; face < 6; ++face) {
            if (hit.mask & (1U << face)) {
                const auto normal = face_normal(face);
                survival *= contact_reflection(config, hit, static_cast<Surface>(face)) *
                            coherent_share(config.settings, std::abs(dot(direction, normal)));
                direction = reflect(direction, normal);
            }
        }
        if (survival == 0) {
            break;
        }
        current = hit.position_m;
    }
}

void scatter_volume(const Config &config, const std::vector<ObstacleBox> &boxes,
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
        if (std::abs(difference) > horizontal_beam_width_deg / 2 ||
            std::abs(elevation) > vertical_beam_width_deg / 2 ||
            obstacle_blocks_segment(boxes, config.pose.position_m, points[index])) {
            continue;
        }
        // Unit top-hat TX/RX gain inside the finite beam, independent of ray quadrature.
        // Strength is an uncalibrated per-particle coefficient, not a bulk water property.
        const double intensity =
            config.settings.volume_strength *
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

void apply_receiver_effects(const Config &config, Ping &ping) {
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
        }
        if (settings.receiver_noise_mean > 0 && bin.center_range_m >= minimum_range_m) {
            bin.receiver_noise = settings.receiver_noise_mean *
                                 sample(heading, i, 0xd1b54a32d192ed03ULL);
        }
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
                                  &RangeBin::volume_intensity, &RangeBin::receiver_noise};
    RangeBin previous{};
    for (auto &bin : profile) {
        for (const auto channel : channels) {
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
    case ReturnKind::Volume:
        return "volume";
    }
    return "unknown";
}

std::vector<ObstacleBox> obstacle_boxes(const Config &config) {
    // The original six layouts are fixed for reproducible benchmark controls.
    constexpr std::array<ObstacleBox, max_obstacles> layout{{
        {{.30, .44, .12}, {.37, .56, .82}}, {{.57, .62, .20}, {.65, .72, .72}},
        {{.66, .29, .10}, {.73, .39, .93}}, {{.40, .63, .16}, {.46, .73, .67}},
        {{.49, .24, .23}, {.56, .34, .88}}, {{.37, .26, .15}, {.44, .36, .75}},
        {{.13, .10, .12}, {.19, .19, .76}}, {{.32, .10, .24}, {.38, .19, .88}},
        {{.53, .10, .14}, {.59, .19, .80}}, {{.77, .10, .21}, {.83, .19, .91}},
        {{.12, .82, .16}, {.18, .91, .80}}, {{.28, .82, .10}, {.34, .91, .74}},
        {{.45, .82, .18}, {.51, .91, .93}}, {{.64, .82, .24}, {.70, .91, .66}},
        {{.82, .82, .13}, {.88, .91, .85}},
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
        boxes.push_back({scale(layout[index].min_m + shift), scale(layout[index].max_m + shift)});
    }
    return boxes;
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
    require_count(config.settings.receiver_pulse_shaping, 0, 1, "receiver_pulse_shaping");
    require_range(config.settings.water_current_x_m_s, -1, 1, "water_current_x_m_s");
    require_range(config.settings.water_current_y_m_s, -1, 1, "water_current_y_m_s");
    require_range(config.settings.water_time_s, 0, 3600, "water_time_s");
    if (config.settings.return_model != ReturnModel::Reciprocal &&
        config.settings.return_model != ReturnModel::ReceiverPaths) {
        throw std::invalid_argument("unsupported return_model");
    }
    require_range(config.settings.receiver_radius_m, 0.0001, 0.5, "receiver_radius_m");
    require_count(config.obstacle_count, 0, max_obstacles, "obstacle_count");
    require_count(config.moving_obstacle_count, 0, config.obstacle_count, "moving_obstacle_count");
    require_range(config.obstacle_time_s, 0, 86400, "obstacle_time_s");
    if (config.obstacle_count > 0) {
        const auto position = config.pose.position_m;
        const auto boxes = obstacle_boxes(config);
        for (unsigned index = 0; index < config.obstacle_count; ++index) {
            const auto &box = boxes[index];
            const Vec3 nearest{std::clamp(position.x, box.min_m.x, box.max_m.x),
                               std::clamp(position.y, box.min_m.y, box.max_m.y),
                               std::clamp(position.z, box.min_m.z, box.max_m.z)};
            const double aperture = config.settings.return_model == ReturnModel::ReceiverPaths
                                        ? config.settings.receiver_radius_m
                                        : 0;
            if (length(position - nearest) <= aperture) {
                throw std::invalid_argument(
                    "sonar and receiver aperture must clear the obstacle boxes");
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

Ping simulate_ping(const Config &config, unsigned angle_grad) {
    validate(config);
    require_count(angle_grad, 0, 399, "angle_grad");
    const auto boxes = obstacle_boxes(config);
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

    double total_weight = 0.0;
    for (unsigned vertical = 0; vertical < config.settings.vertical_rays; ++vertical) {
        const double elevation =
            fan_offset(vertical, config.settings.vertical_rays, vertical_beam_width_deg);
        total_weight += std::cos(elevation * degrees_to_radians) * config.settings.horizontal_rays;
    }
    for (unsigned horizontal = 0; horizontal < config.settings.horizontal_rays; ++horizontal) {
        const double azimuth_deg =
            static_cast<double>(angle_grad) * 0.9 +
            fan_offset(horizontal, config.settings.horizontal_rays, horizontal_beam_width_deg);
        const double azimuth = azimuth_deg * degrees_to_radians;
        const double cos_azimuth = std::cos(azimuth), sin_azimuth = std::sin(azimuth);
        for (unsigned vertical = 0; vertical < config.settings.vertical_rays; ++vertical) {
            const double elevation_deg =
                fan_offset(vertical, config.settings.vertical_rays, vertical_beam_width_deg);
            const double elevation = elevation_deg * degrees_to_radians;
            const double cos_elevation = std::cos(elevation);
            const Vec3 local{cos_elevation * cos_azimuth, cos_elevation * sin_azimuth,
                             std::sin(elevation)};
            const Vec3 direction = rotate(local, config.pose);
            const unsigned ray_id = horizontal * config.settings.vertical_rays + vertical;
            const double weight = cos_elevation / total_weight;
            if (!water_width.empty()) {
                const double wall_range =
                    next_contact(config.pose.position_m, direction, config.pool, boxes).distance_m;
                if (!current_on) {
                    const double end = std::min(wall_range, settings.max_range_m);
                    if (end > minimum_range_m) {
                        const std::size_t last = std::min(water_width.size() - 1,
                                                          static_cast<std::size_t>(end / bin_width));
                        const double first_edge = static_cast<double>(first_water_bin + 1) * bin_width;
                        water_width[first_water_bin] +=
                            weight * (std::min(end, first_edge) - minimum_range_m);
                        if (last > first_water_bin) {
                            const double last_edge = static_cast<double>(last) * bin_width;
                            water_width[last] += weight * std::max(0.0, end - last_edge);
                            full_water_end_weights[last] += weight;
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
                        water_width[bin] += weight * (high - low) * density;
                    }
                }
            }
            if (config.settings.return_model == ReturnModel::Reciprocal) {
                trace_ray(config, boxes, direction, ray_id, azimuth_deg, elevation_deg, weight, ping);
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
        ping.profile[bin].volume_intensity +=
            config.settings.water_backscatter_per_m * fan_solid_angle * range * range *
            water_width[bin] * spreading * spreading * spreading * spreading *
            std::exp(-2 * config.settings.absorption_per_m * range);
    }
    scatter_volume(config, boxes, angle_grad, ping);
    apply_receiver_effects(config, ping);
    shape_receiver_profile(settings, ping.profile);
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
