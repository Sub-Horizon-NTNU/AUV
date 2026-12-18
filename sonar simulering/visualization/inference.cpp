#include "inference.hpp"
#include "pool_coordinates.hpp"

#include <algorithm>
#include <bitset>
#include <chrono>
#include <cmath>
#include <deque>
#include <functional>
#include <limits>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <utility>

namespace viewer {
namespace {

constexpr double pi = 3.14159265358979323846;
constexpr double radians = pi / 180;
constexpr unsigned maximum_peaks_per_angle = 24;
using Support = std::bitset<400>;

struct Point {
    unsigned angle{};
    double x{};
    double y{};
    std::size_t leading_bin{};
};

struct PlaneCandidate {
    double offset{};
    unsigned count{};
    unsigned run{};
    bool supported{};
};

struct Orientation {
    double angle_rad{};
    std::array<PlaneCandidate, 4> planes;
    double score{};
};

double total(const sonar::RangeBin &bin) {
    return bin.combined_intensity();
}

HeadingPose heading_pose(const InferenceOptions &options, unsigned angle) {
    return options.heading_poses ? (*options.heading_poses)[angle] : HeadingPose{};
}

unsigned longest_run(const Support &support) {
    unsigned current = 0, longest = 0;
    for (unsigned index = 0; index < 800; ++index) {
        current = support[index % 400] ? std::min(400U, current + 1) : 0;
        longest = std::max(longest, current);
    }
    return longest;
}

Support bridge_gaps(const Support &support, unsigned maximum_gap) {
    Support result = support;
    for (unsigned angle = 0; angle < 400; ++angle) {
        if (!support[angle]) {
            continue;
        }
        for (unsigned gap = 1; gap <= maximum_gap; ++gap) {
            if (support[(angle + gap) % 400]) {
                break;
            }
            if (support[(angle + gap + 1) % 400]) {
                for (unsigned step = 1; step <= gap; ++step) {
                    result.set((angle + step) % 400);
                }
                break;
            }
        }
    }
    return result;
}

double median(std::vector<double> values) {
    const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
    std::nth_element(values.begin(), middle, values.end());
    return *middle;
}

double size_tolerance(double bin_width, double pulse_width) {
    return std::max(0.25, 4 * bin_width + 2 * pulse_width);
}

void validate_options(const InferenceOptions &options) {
    const auto dimensions = options.pool_size_m;
    if (!std::isfinite(dimensions[0]) || !std::isfinite(dimensions[1]) ||
        ((dimensions[0] != 0 || dimensions[1] != 0) &&
         (dimensions[0] <= 0 || dimensions[1] <= 0))) {
        throw std::invalid_argument("invalid known pool dimensions");
    }
    if (!std::isfinite(options.pulse_width_m) || options.pulse_width_m < 0 ||
        options.pulse_width_m > 5 || !std::isfinite(options.minimum_range_m) ||
        options.minimum_range_m < 0 || !std::isfinite(options.relative_peak_floor) ||
        options.relative_peak_floor <= 0 || options.relative_peak_floor > 0.1 ||
        options.minimum_support_angles < 8 || options.minimum_support_angles > 400 ||
        options.minimum_consecutive_angles < 3 ||
        options.minimum_consecutive_angles > options.minimum_support_angles ||
        options.maximum_gap_angles > 8 || !std::isfinite(options.relative_support_fraction) ||
        options.relative_support_fraction < 0.1 || options.relative_support_fraction > 1 ||
        !std::isfinite(options.global_support_fraction) || options.global_support_fraction < 0 ||
        options.global_support_fraction > 1 || !std::isfinite(options.retention_width_scale) ||
        options.retention_width_scale < 0.25 || options.retention_width_scale > 4) {
        throw std::invalid_argument("invalid rectangular-pool inference options");
    }
}

template <class Prefer>
std::vector<double> window_extrema(const std::vector<double> &samples, std::size_t radius,
                                   Prefer prefer) {
    std::vector<double> result(samples.size());
    std::deque<std::size_t> candidates;
    std::size_t next = 0;
    for (std::size_t index = 0; index < samples.size(); ++index) {
        while (next < samples.size() && next <= index + radius) {
            while (!candidates.empty() && prefer(samples[next], samples[candidates.back()])) {
                candidates.pop_back();
            }
            candidates.push_back(next++);
        }
        while (candidates.front() + radius < index) {
            candidates.pop_front();
        }
        result[index] = samples[candidates.front()];
    }
    return result;
}

std::vector<Point> peak_points(const ScanProfiles &profiles, const InferenceOptions &options,
                               double &bin_width, double &range) {
    std::size_t sample_count = 0;
    for (const auto &profile : profiles) {
        if (!profile.empty()) {
            if (profile.size() < 2 || profile.size() > 1200) {
                throw std::invalid_argument(
                    "inference profiles require 2..1200 uniform range bins");
            }
            sample_count = profile.size();
            bin_width = profile[1].center_range_m - profile[0].center_range_m;
            range = profile.back().center_range_m + bin_width / 2;
            break;
        }
    }
    if (!sample_count) {
        return {};
    }
    if (!std::isfinite(bin_width) || bin_width <= 0 || !std::isfinite(range) || range > 1000) {
        throw std::invalid_argument(
            "inference range metadata must be finite, positive and uniform");
    }
    std::vector<Point> points;
    for (unsigned angle = 0; angle < 400; ++angle) {
        const auto &profile = profiles[angle];
        if (profile.empty()) {
            continue;
        }
        if (profile.size() != sample_count) {
            throw std::invalid_argument("inference scan bin counts must agree");
        }
        double peak = 0;
        std::vector<double> signal(profile.size());
        for (std::size_t index = 0; index < profile.size(); ++index) {
            const auto &bin = profile[index];
            if (!std::isfinite(bin.center_range_m) ||
                std::abs(bin.center_range_m - (static_cast<double>(index) + 0.5) * bin_width) >
                    1e-7 * std::max(1.0, range) ||
                !std::isfinite(bin.direct_intensity) || bin.direct_intensity < 0 ||
                !std::isfinite(bin.multipath_intensity) || bin.multipath_intensity < 0 ||
                !std::isfinite(bin.volume_intensity) || bin.volume_intensity < 0 ||
                !std::isfinite(bin.receiver_noise) || bin.receiver_noise < 0 ||
                !std::isfinite(total(bin))) {
                throw std::invalid_argument(
                    "inference requires finite nonnegative signals and consistent bin centers");
            }
            signal[index] = total(bin);
            peak = std::max(peak, signal[index]);
        }
        if (peak == 0) {
            continue;
        }
        // Remove a smooth local baseline using only the combined profile. The window
        // is wider than the transmitted pulse, so narrow echoes remain as peaks.
        const auto radius =
            static_cast<std::size_t>(std::min(static_cast<double>(profile.size() - 1),
                                              std::ceil(options.pulse_width_m / bin_width) + 2));
        const auto minima =
            window_extrema(signal, radius, [](double a, double b) { return a < b; });
        const auto baseline =
            window_extrema(minima, radius, [](double a, double b) { return a > b; });
        for (std::size_t index = 0; index < signal.size(); ++index) {
            signal[index] -= baseline[index];
        }
        // Estimate a noise floor from the measured profile, without access to the
        // simulator's noise channel. Reject sparse noise spikes before the peak cap.
        std::vector<double> residuals;
        residuals.reserve(signal.size());
        for (std::size_t index = 0; index < signal.size(); ++index) {
            if (profile[index].center_range_m >= options.minimum_range_m) {
                residuals.push_back(signal[index]);
            }
        }
        const double noise_floor = residuals.empty() ? 0 : median(std::move(residuals)) * 12;
        const double floor = std::max(peak * options.relative_peak_floor, noise_floor);
        // Thresholded profiles can have a zero median and many isolated noise
        // peaks. Apply the cap by strength, then restore increasing range order.
        std::vector<std::pair<std::size_t, double>> peaks;
        for (std::size_t index = 0; index < profile.size();) {
            if (profile[index].center_range_m < options.minimum_range_m || signal[index] <= floor) {
                ++index;
                continue;
            }
            const std::size_t first = index;
            while (index < profile.size() && signal[index] > floor) {
                ++index;
            }
            const double width = static_cast<double>(index - first) * bin_width;
            // Reject broad noise floors. Causal transmitted pulses become one leading-edge
            // observation, rather than shifting a long plateau's center onto a false wall.
            if (width >
                std::max({4 * bin_width, 2 * options.pulse_width_m + 2 * bin_width, range * 0.1})) {
                continue;
            }
            peaks.emplace_back(first, *std::max_element(signal.begin() + first, signal.begin() + index));
        }
        if (peaks.size() > maximum_peaks_per_angle) {
            std::stable_sort(peaks.begin(), peaks.end(),
                             [](const auto &a, const auto &b) { return a.second > b.second; });
            peaks.resize(maximum_peaks_per_angle);
            std::sort(peaks.begin(), peaks.end());
        }
        for (const auto &candidate : peaks) {
            const auto first = candidate.first;
            const double r =
                std::max(options.minimum_range_m, profile[first].center_range_m - bin_width / 2);
            const auto pose = heading_pose(options, angle);
            const double bearing = (angle * 0.9 + pose.yaw_deg) * radians;
            points.push_back({angle, pose.origin[0] + r * std::cos(bearing),
                              pose.origin[1] + r * std::sin(bearing), first});
        }
    }
    // A floor/surface return can repeat at a fixed range as the head turns. A
    // tangent to that ring can otherwise collect enough votes to look like a wall.
    std::vector<std::array<unsigned, 4>> bin_support(sample_count);
    for (const auto &point : points) {
        ++bin_support[point.leading_bin][point.angle / 100];
    }
    points.erase(std::remove_if(points.begin(), points.end(),
                                [&](const Point &point) {
                                    const auto &quadrants = bin_support[point.leading_bin];
                                    return std::all_of(quadrants.begin(), quadrants.end(),
                                                       [](unsigned count) { return count >= 40; });
                                }),
                 points.end());
    return points;
}

Orientation evaluate_orientation(const std::vector<Point> &points, double angle_rad, double range,
                                 double tolerance, double pair_tolerance, const InferenceOptions &options) {
    Orientation result;
    result.angle_rad = angle_rad;
    const double nx = std::cos(angle_rad), ny = std::sin(angle_rad);
    const auto bins = static_cast<std::size_t>(std::ceil(2 * range / tolerance)) + 1;
    std::array<std::vector<Support>, 2> histograms;
    for (auto &histogram : histograms) {
        histogram.resize(bins);
    }
    for (const auto &point : points) {
        const double projections[]{nx * point.x + ny * point.y, -ny * point.x + nx * point.y};
        for (unsigned axis = 0; axis < 2; ++axis) {
            const auto center =
                static_cast<int>(std::floor((projections[axis] + range) / tolerance));
            for (int index = std::max(0, center - 1);
                 index <= std::min(static_cast<int>(bins) - 1, center + 1); ++index) {
                const double rho = -range + (index + 0.5) * tolerance;
                if (std::abs(projections[axis] - rho) <= tolerance) {
                    histograms[axis][static_cast<std::size_t>(index)].set(point.angle);
                }
            }
        }
    }
    std::array<std::vector<PlaneCandidate>, 4> supported;
    for (unsigned axis = 0; axis < 2; ++axis) {
        for (std::size_t index = 0; index < bins; ++index) {
            const double rho = -range + (static_cast<double>(index) + 0.5) * tolerance;
            if (std::abs(rho) < tolerance * 2) {
                continue;
            }
            const auto count = static_cast<unsigned>(histograms[axis][index].count());
            if (count < options.minimum_support_angles) {
                continue;
            }
            const auto run =
                longest_run(bridge_gaps(histograms[axis][index], options.maximum_gap_angles));
            if (run < options.minimum_consecutive_angles) {
                continue;
            }
            const unsigned side = axis * 2 + (rho < 0 ? 1U : 0U);
            supported[side].push_back({std::abs(rho), count, run, true});
        }
    }
    if (options.pool_size_m[0] > 0) {
        // Evaluate both assignments of known dimensions to the fitted axes.
        // The score rewards supporting consecutive headings and close pair spacing.
        for (unsigned swap = 0; swap < 2; ++swap) {
            Orientation candidate;
            candidate.angle_rad = angle_rad;
            for (unsigned axis = 0; axis < 2; ++axis) {
                const unsigned side = axis * 2;
                const double width = options.pool_size_m[axis ^ swap];
                double best_pair = 0;
                for (const auto &positive : supported[side]) {
                    for (const auto &negative : supported[side + 1]) {
                        const double error = std::abs(positive.offset + negative.offset - width);
                        if (error > pair_tolerance) {
                            continue;
                        }
                        const double evidence = positive.count + positive.run +
                                                negative.count + negative.run;
                        const double score = evidence * (1 - 0.25 * error / pair_tolerance);
                        if (score > best_pair) {
                            best_pair = score;
                            candidate.planes[side] = positive;
                            candidate.planes[side + 1] = negative;
                        }
                    }
                }
                candidate.score += best_pair;
            }
            if (candidate.score > result.score) {
                result = candidate;
            }
        }
        return result;
    }
    double global_best = 0;
    double strongest_offset = 0;
    for (const auto &side : supported) {
        for (const auto &candidate : side) {
            const double evidence = candidate.count + 2.0 * candidate.run;
            if (evidence > global_best) {
                global_best = evidence;
                strongest_offset = candidate.offset;
            }
        }
    }
    for (unsigned side = 0; side < 4; ++side) {
        double strongest = 0;
        for (const auto &candidate : supported[side]) {
            strongest = std::max(strongest, candidate.count + 2.0 * candidate.run);
        }
        for (const auto &candidate : supported[side]) {
            // A short accidental inner line cannot displace a much more persistent
            // plane. Among substantial alternatives, proximity wins over brightness.
            const double evidence = candidate.count + 2.0 * candidate.run;
            // A farther wall can subtend fewer headings than the strongest geometric
            // support elsewhere in the scan. Scale only the cross-wall gate.
            const double coverage = std::min(1.0, strongest_offset / candidate.offset);
            if (evidence < strongest * options.relative_support_fraction ||
                evidence < global_best * options.global_support_fraction * coverage) {
                continue;
            }
            if (!result.planes[side].supported || candidate.offset < result.planes[side].offset) {
                result.planes[side] = candidate;
            }
        }
    }
    for (const auto &plane : result.planes) {
        if (plane.supported) {
            result.score += plane.count + plane.run;
        }
    }
    return result;
}

EstimatedWall refine_wall(const std::vector<Point> &points, double nx, double ny, double candidate,
                          double tolerance, const InferenceOptions &options) {
    EstimatedWall result;
    result.normal_x = nx;
    result.normal_y = ny;
    result.offset_m = candidate;
    std::array<const Point *, 400> selected{};
    for (unsigned iteration = 0; iteration < 2; ++iteration) {
        selected.fill(nullptr);
        for (const auto &point : points) {
            const double projection = nx * point.x + ny * point.y;
            const double residual = std::abs(projection - result.offset_m);
            if (residual > tolerance) {
                continue;
            }
            const auto *previous = selected[point.angle];
            if (!previous ||
                residual < std::abs(nx * previous->x + ny * previous->y - result.offset_m)) {
                selected[point.angle] = &point;
            }
        }
        std::vector<double> offsets;
        for (const auto *point : selected) {
            if (point) {
                offsets.push_back(nx * point->x + ny * point->y);
            }
        }
        if (offsets.empty()) {
            return result;
        }
        result.offset_m = median(std::move(offsets));
    }
    Support support;
    double squared = 0;
    for (const auto *point : selected) {
        if (!point) {
            continue;
        }
        support.set(point->angle);
        const double residual = nx * point->x + ny * point->y - result.offset_m;
        squared += residual * residual;
    }
    result.support_angles = static_cast<unsigned>(support.count());
    const auto connected = bridge_gaps(support, options.maximum_gap_angles);
    result.longest_run_angles = longest_run(connected);
    if (result.support_angles) {
        result.rms_residual_m = std::sqrt(squared / result.support_angles);
        for (unsigned start = 0; start < 400; ++start) {
            if (!connected[start] || (!connected.all() && connected[(start + 399) % 400])) {
                continue;
            }
            double minimum = std::numeric_limits<double>::infinity(), maximum = -minimum;
            unsigned count = 0;
            for (unsigned step = 0; step < 400 && connected[(start + step) % 400]; ++step) {
                const auto *point = selected[(start + step) % 400];
                if (point) {
                    const double tangent = -ny * point->x + nx * point->y;
                    minimum = std::min(minimum, tangent);
                    maximum = std::max(maximum, tangent);
                    ++count;
                }
            }
            if (count >= options.minimum_consecutive_angles) {
                result.segments.push_back(
                    {{nx * result.offset_m - ny * minimum, ny * result.offset_m + nx * minimum},
                     {nx * result.offset_m - ny * maximum, ny * result.offset_m + nx * maximum},
                     count});
            }
            if (connected.all()) {
                break;
            }
        }
        if (!result.segments.empty()) {
            const auto longest = std::max_element(
                result.segments.begin(), result.segments.end(),
                [](const auto &a, const auto &b) { return a.support_angles < b.support_angles; });
            result.first_xy_m = longest->first_xy_m;
            result.last_xy_m = longest->last_xy_m;
        }
    }
    return result;
}

std::vector<EstimatedObject> interior_objects(const std::vector<Point> &points,
                                              const PoolEstimate &estimate,
                                              const InferenceOptions &options) {
    // Require a complete, dimension-checked rectangle before applying pool bounds.
    if (options.pool_size_m[0] == 0 || estimate.status != PoolInferenceStatus::SupportedRectangle) {
        return {};
    }
    const double margin = std::max(0.20, 3 * estimate.range_uncertainty_m);
    const double span_limit =
        std::max(2.0, 0.18 * std::min(options.pool_size_m[0], options.pool_size_m[1]));
    std::array<std::vector<std::size_t>, 400> by_heading;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto &p = points[i];
        if (std::all_of(estimate.walls.begin(), estimate.walls.end(), [&](const auto &wall) {
                return wall.offset_m - wall.normal_x * p.x - wall.normal_y * p.y > margin;
            })) {
            by_heading[p.angle].push_back(i);
        }
    }
    std::vector<bool> visited(points.size());
    std::vector<EstimatedObject> objects;
    for (const auto &heading : by_heading) {
        for (const auto seed : heading) {
            if (visited[seed]) {
                continue;
            }
            std::vector<std::size_t> cluster{seed};
            visited[seed] = true;
            Support angles;
            double sum_x = 0, sum_y = 0;
            double min_x = points[seed].x, max_x = min_x;
            double min_y = points[seed].y, max_y = min_y;
            for (std::size_t i = 0; i < cluster.size(); ++i) {
                const auto &p = points[cluster[i]];
                angles.set(p.angle);
                sum_x += p.x;
                sum_y += p.y;
                min_x = std::min(min_x, p.x);
                max_x = std::max(max_x, p.x);
                min_y = std::min(min_y, p.y);
                max_y = std::max(max_y, p.y);
                const double r = std::hypot(p.x, p.y);
                const double link = std::max(2 * estimate.range_uncertainty_m + 0.1, 0.04 * r);
                for (unsigned step : {398U, 399U, 0U, 1U, 2U}) {
                    for (const auto other : by_heading[(p.angle + step) % 400]) {
                        const double dx = p.x - points[other].x, dy = p.y - points[other].y;
                        if (!visited[other] && dx * dx + dy * dy <= link * link) {
                            visited[other] = true;
                            cluster.push_back(other);
                        }
                    }
                }
            }
            if (angles.count() >= 3 && std::hypot(max_x - min_x, max_y - min_y) <= span_limit) {
                const double count = static_cast<double>(cluster.size());
                objects.push_back({{sum_x / count, sum_y / count},
                                   static_cast<unsigned>(angles.count())});
            }
        }
    }
    std::stable_sort(objects.begin(), objects.end(), [](const auto &a, const auto &b) {
        return a.support_angles > b.support_angles;
    });
    if (objects.size() > 20) {
        objects.resize(20);
    }
    return objects;
}

std::vector<Point> shadow_edges(const ScanProfiles &profiles, const PoolEstimate &estimate,
                                const InferenceOptions &options) {
    std::vector<Point> points;
    const double bin_width = estimate.bin_width_m;
    const auto window = static_cast<std::size_t>(std::clamp(std::ceil(0.35 / bin_width), 3.0, 1201.0));
    const auto peak_radius = static_cast<std::size_t>(
        std::clamp(std::ceil(options.pulse_width_m / bin_width), 1.0, static_cast<double>(window)));
    const double boundary_margin = std::max(0.30, 3 * estimate.range_uncertainty_m);
    for (unsigned angle = 0; angle < profiles.size(); ++angle) {
        const auto &profile = profiles[angle];
        if (profile.empty() || window > profile.size() / 4) {
            continue;
        }
        const auto pose = heading_pose(options, angle);
        const double bearing = (angle * 0.9 + pose.yaw_deg) * radians;
        const double x = std::cos(bearing), y = std::sin(bearing);
        double wall_range = profile.back().center_range_m;
        for (const auto &wall : estimate.walls) {
            const double incidence = wall.normal_x * x + wall.normal_y * y;
            if (incidence > 0) {
                const double offset = wall.offset_m - wall.normal_x * pose.origin[0] - wall.normal_y * pose.origin[1];
                wall_range = std::min(wall_range, offset / incidence);
            }
        }
        std::vector<double> signal;
        signal.reserve(profile.size());
        for (const auto &bin : profile) {
            const double range = std::max(1.0, bin.center_range_m);
            signal.push_back(total(bin) * range * range);
        }
        // Suppress narrow bright echoes before looking for a sustained background step.
        const auto minima = window_extrema(signal, peak_radius, std::less<double>{});
        const auto background = window_extrema(minima, peak_radius, std::greater<double>{});
        std::vector<double> prefix(background.size() + 1);
        std::partial_sum(background.begin(), background.end(), prefix.begin() + 1);
        double best_drop = 0;
        std::size_t best = 0;
        for (std::size_t edge = 2 * window; edge + 2 * window <= profile.size(); ++edge) {
            if (profile[edge - 2 * window].center_range_m < options.minimum_range_m) {
                continue;
            }
            if (profile[edge + 2 * window - 1].center_range_m > wall_range - boundary_margin) {
                break;
            }
            const double before = std::min(prefix[edge] - prefix[edge - window],
                                           prefix[edge - window] - prefix[edge - 2 * window]);
            const double near_after = prefix[edge + window] - prefix[edge];
            const double far_after = prefix[edge + 2 * window] - prefix[edge + window];
            const double after = std::max(near_after, far_after);
            const double drop = before - after;
            if (after < 0.55 * before && drop > best_drop) {
                best_drop = drop;
                best = edge;
            }
        }
        if (best_drop > 0) {
            const double r = profile[best].center_range_m - bin_width / 2;
            points.push_back({angle, pose.origin[0] + r * x, pose.origin[1] + r * y, best});
        }
    }
    if (!points.empty()) {
        const auto last_bin = std::max_element(points.begin(), points.end(), [](const auto &a, const auto &b) {
            return a.leading_bin < b.leading_bin;
        })->leading_bin;
        std::vector<std::array<unsigned, 4>> by_range(last_bin + 1);
        for (const auto &point : points) {
            ++by_range[point.leading_bin][point.angle / 100];
        }
        const auto radius = static_cast<std::size_t>(std::clamp(std::ceil(0.25 / bin_width), 1.0, 1200.0));
        points.erase(std::remove_if(points.begin(), points.end(), [&](const auto &point) {
            std::array<unsigned, 4> support{};
            const auto begin = point.leading_bin > radius ? point.leading_bin - radius : 0;
            const auto end = std::min(last_bin, point.leading_bin + radius);
            for (auto bin = begin; bin <= end; ++bin) {
                for (unsigned quadrant = 0; quadrant < support.size(); ++quadrant) {
                    support[quadrant] += by_range[bin][quadrant];
                }
            }
            // Floor and surface geometry can produce a nearly fixed-range drop in
            // several quadrants. A local object shadows a limited angular sector.
            return std::count_if(support.begin(), support.end(), [](unsigned n) { return n >= 12; }) >= 3 &&
                   std::accumulate(support.begin(), support.end(), 0U) >= 75;
        }), points.end());
    }
    return points;
}

std::vector<EstimatedObject> shadow_fronts(const std::vector<Point> &edges,
                                           const PoolEstimate &estimate,
                                           const InferenceOptions &options) {
    if (edges.size() < 3) {
        return {};
    }
    const auto gap = [](const Point &a, const Point &b) { return (b.angle + 400 - a.angle) % 400; };
    const auto range = [](const Point &p) { return std::hypot(p.x, p.y); };
    const auto connected = [&](const Point &a, const Point &b) {
        const auto bearings = gap(a, b);
        const double cross_range = std::min(range(a), range(b)) * bearings * 0.9 * radians;
        const double slack = std::max(0.12, 2 * estimate.range_uncertainty_m);
        return bearings <= 2 && std::abs(range(a) - range(b)) <= slack + 1.2 * cross_range;
    };
    // Unwrap at a discontinuity so a front can cross heading zero.
    std::size_t start = 0;
    while (start < edges.size() && connected(edges[(start + edges.size() - 1) % edges.size()], edges[start])) {
        ++start;
    }
    if (start == edges.size()) {
        return {}; // A ring around the sonar is not a localized shadow.
    }
    const auto edge = [&](std::size_t index) -> const Point & { return edges[(start + index) % edges.size()]; };
    const double span_limit = std::max(2.0, 0.18 * std::min(options.pool_size_m[0], options.pool_size_m[1]));
    std::vector<EstimatedObject> objects;
    for (std::size_t first = 0; first < edges.size();) {
        std::size_t end = first + 1;
        while (end < edges.size() && connected(edge(end - 1), edge(end))) {
            ++end;
        }
        const auto count = end - first;
        const auto &a = edge(first), &b = edge(end - 1);
        const auto angular_span = gap(a, b) + 1;
        if (count >= 3 && 4 * count >= 3 * angular_span && angular_span <= 100 &&
            std::hypot(a.x - b.x, a.y - b.y) <= span_limit) {
            const auto middle = first + count / 2;
            std::array ranges{range(edge(middle - 1)), range(edge(middle)), range(edge(middle + 1))};
            std::sort(ranges.begin(), ranges.end());
            const double bearing = std::atan2(edge(middle).y, edge(middle).x);
            objects.push_back({{ranges[1] * std::cos(bearing), ranges[1] * std::sin(bearing)},
                               static_cast<unsigned>(count), false, true});
        }
        first = end;
    }
    std::stable_sort(objects.begin(), objects.end(), [](const auto &a, const auto &b) {
        return a.support_angles > b.support_angles;
    });
    if (objects.size() > 20) {
        objects.resize(20);
    }
    return objects;
}

double edge_distance(PointXY a, PointXY b) {
    return std::hypot(a[0] - b[0], a[1] - b[1]);
}

PointXY scan_point(double range, unsigned heading, const InferenceOptions &options) {
    const auto pose = heading_pose(options, heading);
    const double angle = (heading * 0.9 + pose.yaw_deg) * radians;
    return {pose.origin[0] + range * std::cos(angle), pose.origin[1] + range * std::sin(angle)};
}

void join_contour_fragments(std::vector<EstimatedObject> &objects, double resolution_m) {
    // Reconnect short breaks in the same reflecting face. The gap must follow the
    // local direction on both sides, which keeps parallel fronts at other ranges apart.
    const double gap_limit = std::clamp(3 * resolution_m, 0.12, 0.45);
    const double perpendicular_limit = std::clamp(resolution_m, 0.035, 0.12);
    for (std::size_t i = 0; i < objects.size(); ++i) {
        auto &a = objects[i];
        for (std::size_t j = i + 1; j < objects.size();) {
            auto &b = objects[j];
            auto &first = *a.contour;
            auto &second = *b.contour;
            std::optional<std::pair<bool, bool>> join;
            double closest = gap_limit;
            if (!first.corner || !second.corner) {
                for (bool reverse_first : {false, true}) {
                    for (bool reverse_second : {false, true}) {
                        const auto &f = first.edge;
                        const auto &s = second.edge;
                        const auto p = reverse_first ? f.front() : f.back();
                        const auto q = reverse_second ? s.back() : s.front();
                        const auto before = reverse_first ? f[2] : f[f.size() - 3];
                        const auto after = reverse_second ? s[s.size() - 3] : s[2];
                        const double gap = edge_distance(p, q);
                        const double f_length = edge_distance(p, before), s_length = edge_distance(after, q);
                        if (gap >= closest || std::min(f_length, s_length) < 0.04) {
                            continue;
                        }
                        const PointXY u{(p[0] - before[0]) / f_length, (p[1] - before[1]) / f_length};
                        const PointXY v{(after[0] - q[0]) / s_length, (after[1] - q[1]) / s_length};
                        const PointXY d{q[0] - p[0], q[1] - p[1]};
                        if (u[0] * v[0] + u[1] * v[1] >= 0.87 &&
                            u[0] * d[0] + u[1] * d[1] >= 0 &&
                            std::abs(u[0] * d[1] - u[1] * d[0]) <= perpendicular_limit &&
                            std::abs(v[0] * d[1] - v[1] * d[0]) <= perpendicular_limit) {
                            join = {reverse_first, reverse_second};
                            closest = gap;
                        }
                    }
                }
            }
            if (!join) {
                ++j;
                continue;
            }
            if (join->first) {
                std::reverse(first.edge.begin(), first.edge.end());
            }
            if (join->second) {
                std::reverse(second.edge.begin(), second.edge.end());
            }
            first.edge.insert(first.edge.end(), second.edge.begin(), second.edge.end());
            first.shadow_spans.insert(first.shadow_spans.end(), second.shadow_spans.begin(),
                                     second.shadow_spans.end());
            if (!first.corner) {
                first.corner = second.corner;
            }
            const double count = a.support_angles + b.support_angles;
            for (std::size_t axis = 0; axis < a.center_xy_m.size(); ++axis) {
                a.center_xy_m[axis] = (a.center_xy_m[axis] * a.support_angles +
                                      b.center_xy_m[axis] * b.support_angles) / count;
            }
            a.support_angles += b.support_angles;
            a.shadow_supported |= b.shadow_supported || first.shadow_spans.size() >= 2;
            objects.erase(objects.begin() + static_cast<std::ptrdiff_t>(j));
            j = i + 1;
        }
    }
}

std::vector<EstimatedObject> contour_objects(const ScanProfiles &profiles, const PoolEstimate &wall_fit,
                                             const InferenceOptions &options) {
    const double bin_width = wall_fit.bin_width_m;
    if (bin_width <= 0) {
        return {};
    }
    double strongest = 0;
    for (const auto &row : profiles) {
        for (const auto &sample : row) {
            strongest = std::max(strongest, total(sample));
        }
    }
    const double floor = strongest * 1e-8;
    const auto guard = static_cast<std::size_t>(std::ceil(options.pulse_width_m / bin_width)) + 1;
    const double wall_margin = std::max(0.20, 3 * wall_fit.range_uncertainty_m);
    const bool detect_shadow = has_object_evidence(options.object_evidence, ObjectEvidence::Shadow);
    struct EdgeSample {
        unsigned heading;
        std::size_t bin;
        PointXY point;
        bool visited{};
    };
    std::array<std::vector<EdgeSample>, 400> edges;
    // Detect the leading edge of each bright strip on the original measured grid.
    for (unsigned heading = 0; heading < edges.size(); ++heading) {
        const auto &row = profiles[heading];
        bool previous = false;
        for (std::size_t bin = guard + 2; bin + guard + 2 < row.size(); ++bin) {
            double before = 0, after = 0;
            for (std::size_t k = 0; k < 3; ++k) {
                before += total(row[bin - guard - k]);
                after += total(row[bin + guard + k]);
            }
            const double range = row[bin].center_range_m - bin_width / 2;
            const double background = std::max(before, after) / 3;
            const bool bright = range >= options.minimum_range_m &&
                                total(row[bin]) > std::max(floor, 3 * background);
            if (bright && !previous) {
                const auto point = scan_point(range, heading, options);
                if (std::all_of(wall_fit.walls.begin(), wall_fit.walls.end(), [&](const auto &wall) {
                        return wall.offset_m - wall.normal_x * point[0] - wall.normal_y * point[1] >
                               wall_margin;
                    })) {
                    edges[heading].push_back({heading, bin, point});
                }
            }
            previous = bright;
        }
    }

    std::vector<EstimatedObject> objects;
    const auto side_row = [&](unsigned heading, int direction) -> const std::vector<sonar::RangeBin> * {
        for (int step = 2; step <= 8; ++step) {
            const auto &row = profiles[static_cast<unsigned>((static_cast<int>(heading) +
                                                              direction * step + 400) % 400)];
            if (!row.empty()) {
                return &row;
            }
        }
        return nullptr;
    };
    for (auto &row : edges) {
        for (auto &seed : row) {
            if (seed.visited) {
                continue;
            }
            seed.visited = true;
            std::vector<EdgeSample *> group{&seed};
            Support angles;
            for (std::size_t index = 0; index < group.size(); ++index) {
                const auto &p = *group[index];
                angles.set(p.heading);
                for (int direction : {-1, 1}) {
                    for (int step = 1; step <= 4; ++step) {
                        const auto heading = static_cast<unsigned>(
                            (static_cast<int>(p.heading) + direction * step + 400) % 400);
                        if (profiles[heading].empty()) {
                            continue;
                        }
                        const double arc = profiles[p.heading][p.bin].center_range_m * step * 0.9 * radians;
                        const double gap = std::max({0.14, 3 * bin_width, 1.8 * arc});
                        for (auto &next : edges[heading]) {
                            if (!next.visited && edge_distance(p.point, next.point) <= gap) {
                                next.visited = true;
                                group.push_back(&next);
                            }
                        }
                        break;
                    }
                }
            }
            if (angles.count() < 3 || angles.count() > 95 || group.size() > 2 * angles.count()) {
                continue;
            }
            // Start after the largest angular gap so a face crossing heading 0 stays whole.
            std::sort(group.begin(), group.end(), [](auto a, auto b) { return a->heading < b->heading; });
            std::size_t start = 0;
            unsigned largest_gap = 0;
            for (std::size_t i = 0; i < group.size(); ++i) {
                const auto next = (i + 1) % group.size();
                const unsigned gap = (group[next]->heading + 400 - group[i]->heading) % 400;
                if (gap > largest_gap) {
                    largest_gap = gap;
                    start = next;
                }
            }
            std::rotate(group.begin(), group.begin() + static_cast<std::ptrdiff_t>(start), group.end());
            if (400 - largest_gap > 95) {
                continue;
            }

            ObjectContour contour;
            PointXY center{};
            for (const auto *p : group) {
                contour.edge.push_back(p->point);
                center[0] += p->point[0];
                center[1] += p->point[1];
            }
            const auto first = contour.edge.front(), last = contour.edge.back();
            const double span = edge_distance(first, last);
            const double max_span = options.pool_size_m[1] > 0
                ? std::max(2.0, 0.22 * std::min(options.pool_size_m[0], options.pool_size_m[1])) : 5.0;
            if (span < std::max(0.08, bin_width) || span > max_span) {
                continue;
            }
            const auto line_error = [&](std::size_t begin, std::size_t end) {
                const auto a = contour.edge[begin], b = contour.edge[end];
                const double length = edge_distance(a, b);
                if (length == 0) {
                    return std::numeric_limits<double>::infinity();
                }
                double sum = 0;
                for (std::size_t i = begin + 1; i < end; ++i) {
                    const auto p = contour.edge[i];
                    const double error = ((p[0] - a[0]) * (b[1] - a[1]) -
                                          (p[1] - a[1]) * (b[0] - a[0])) / length;
                    sum += error * error;
                }
                return std::sqrt(sum / static_cast<double>(end - begin + 1));
            };
            const double tolerance = std::max(0.07, 2 * wall_fit.range_uncertainty_m);
            const auto last_index = group.size() - 1;
            const double straight_error = line_error(0, last_index);
            double best_corner_error = std::min(tolerance, 0.7 * straight_error);
            for (std::size_t i = 2; i + 2 <= last_index; ++i) {
                const auto corner = contour.edge[i];
                const double a = edge_distance(first, corner), b = edge_distance(corner, last);
                if (std::min(a, b) < 2 * tolerance) {
                    continue;
                }
                const double cosine = ((first[0] - corner[0]) * (last[0] - corner[0]) +
                                       (first[1] - corner[1]) * (last[1] - corner[1])) / (a * b);
                const double error = std::max(line_error(0, i), line_error(i, last_index));
                if (std::abs(cosine) < 0.48 && error < best_corner_error) {
                    best_corner_error = error;
                    contour.corner = std::array{first, corner, last};
                }
            }
            if (!contour.corner && straight_error > tolerance) {
                continue;
            }

            const auto *left = detect_shadow ? side_row(group.front()->heading, -1) : nullptr;
            const auto *right = detect_shadow ? side_row(group.back()->heading, 1) : nullptr;
            if (left && right) {
                for (const auto *p : group) {
                    const auto &source = profiles[p->heading];
                    const auto begin = p->bin + guard;
                    const auto end = std::min(source.size(), begin +
                        static_cast<std::size_t>(std::ceil(1.2 / bin_width)));
                    auto first_dark = begin;
                    std::size_t run = 0;
                    // The end sentinel closes any dark run that reaches the window boundary.
                    for (auto i = begin; i <= end; ++i) {
                        const double background = i < end
                            ? std::min(total((*left)[i]), total((*right)[i])) : 0;
                        if (background > floor && 2 * total(source[i]) < background) {
                            if (run++ == 0) {
                                first_dark = i;
                            }
                        } else {
                            if (run >= 3) {
                                contour.shadow_spans.push_back({
                                    scan_point(source[first_dark].center_range_m, p->heading, options),
                                    scan_point(source[i - 1].center_range_m, p->heading, options)});
                                break;
                            }
                            run = 0;
                        }
                    }
                }
            }
            const double count = static_cast<double>(group.size());
            const bool shadow = contour.shadow_spans.size() >= 2;
            objects.push_back({{center[0] / count, center[1] / count},
                               static_cast<unsigned>(angles.count()), true, shadow, std::move(contour)});
        }
    }
    join_contour_fragments(objects, wall_fit.range_uncertainty_m);
    std::stable_sort(objects.begin(), objects.end(), [](const auto &a, const auto &b) {
        return a.support_angles + 3 * a.shadow_supported + 2 * a.contour->corner.has_value() >
               b.support_angles + 3 * b.shadow_supported + 2 * b.contour->corner.has_value();
    });
    if (objects.size() > 20) {
        objects.resize(20);
    }
    return objects;
}

std::vector<EstimatedObject> legacy_objects(const ScanProfiles &profiles,
                                              const std::vector<Point> &echoes,
                                              const PoolEstimate &estimate,
                                              const InferenceOptions &options) {
    if (options.object_evidence == ObjectEvidence::Echo) {
        return interior_objects(echoes, estimate, options);
    }
    if (options.pool_size_m[0] == 0 || estimate.status != PoolInferenceStatus::SupportedRectangle) {
        return {};
    }
    const auto shadows = shadow_fronts(shadow_edges(profiles, estimate, options), estimate, options);
    auto objects = options.object_evidence == ObjectEvidence::Combined
                       ? interior_objects(echoes, estimate, options) : std::vector<EstimatedObject>{};
    const double match_distance = std::max(0.5, 3 * estimate.range_uncertainty_m);
    for (const auto &shadow : shadows) {
        auto best = objects.end();
        double best_distance = match_distance;
        for (auto it = objects.begin(); it != objects.end(); ++it) {
            const double distance = std::hypot(it->center_xy_m[0] - shadow.center_xy_m[0],
                                               it->center_xy_m[1] - shadow.center_xy_m[1]);
            if (it->echo_supported && !it->shadow_supported && distance < best_distance) {
                best = it;
                best_distance = distance;
            }
        }
        if (best != objects.end()) {
            best->shadow_supported = true;
        } else {
            objects.push_back(shadow);
        }
    }
    return objects;
}

std::vector<EstimatedObject> estimate_objects(const ScanProfiles &profiles,
    const std::vector<Point> &echoes, const PoolEstimate &estimate, const InferenceOptions &options,
    const ScanProfiles *contour_profiles = nullptr) {
    if (options.object_evidence == ObjectEvidence::None) {
        return {};
    }
    if (!uses_contours(options.object_evidence)) {
        return legacy_objects(profiles, echoes, estimate, options);
    }
    auto contours = contour_objects(contour_profiles ? *contour_profiles : profiles, estimate, options);
    if (options.object_evidence == ObjectEvidence::Contour) {
        return contours;
    }
    auto legacy = options;
    legacy.object_evidence = options.object_evidence == ObjectEvidence::EchoContour ? ObjectEvidence::Echo
        : options.object_evidence == ObjectEvidence::ShadowContour ? ObjectEvidence::Shadow
                                                                 : ObjectEvidence::Combined;
    auto objects = legacy_objects(profiles, echoes, estimate, legacy);
    const double gate = std::max(0.5, 3 * estimate.range_uncertainty_m);
    for (auto &candidate : contours) {
        auto match = objects.end();
        double distance = gate;
        for (auto it = objects.begin(); it != objects.end(); ++it) {
            const double gap = edge_distance(candidate.center_xy_m, it->center_xy_m);
            if (!it->contour && gap < distance) {
                match = it;
                distance = gap;
            }
        }
        if (match == objects.end()) {
            objects.push_back(std::move(candidate));
        } else {
            match->echo_supported = true;
            match->shadow_supported |= candidate.shadow_supported;
            match->support_angles = std::max(match->support_angles, candidate.support_angles);
            match->contour = std::move(candidate.contour);
        }
    }
    return objects;
}

void retain_wall_echoes(const ScanProfiles &profiles, const InferenceOptions &options,
                        double range, PoolEstimate &result) {
    const double tolerance = std::max(0.04, 2 * result.bin_width_m);
    result.predicted_range_m.fill(std::numeric_limits<double>::quiet_NaN());
    for (auto &mask : result.retained_bins) {
        std::fill(mask.begin(), mask.end(), 0);
    }
    for (unsigned angle = 0; angle < 400; ++angle) {
        if (profiles[angle].empty()) {
            continue;
        }
        const auto pose = heading_pose(options, angle);
        const double bearing = (angle * 0.9 + pose.yaw_deg) * radians;
        const double x = std::cos(bearing), y = std::sin(bearing);
        double nearest = std::numeric_limits<double>::infinity(), radial_tolerance = 0;
        for (const auto &wall : result.walls) {
            const double incidence = wall.normal_x * x + wall.normal_y * y;
            if (incidence <= 0.15) {
                continue;
            }
            const double offset = wall.offset_m - wall.normal_x * pose.origin[0] - wall.normal_y * pose.origin[1];
            const double distance = offset / incidence;
            if (distance < options.minimum_range_m || distance > range || distance >= nearest) {
                continue;
            }
            const double tangent = -wall.normal_y * (pose.origin[0] + x * distance) +
                                   wall.normal_x * (pose.origin[1] + y * distance);
            const auto coordinate = [&](const std::array<double, 2> &p) {
                return -wall.normal_y * p[0] + wall.normal_x * p[1];
            };
            const bool supported_segment =
                std::any_of(wall.segments.begin(), wall.segments.end(), [&](const auto &segment) {
                    return tangent >= coordinate(segment.first_xy_m) - tolerance &&
                           tangent <= coordinate(segment.last_xy_m) + tolerance;
                });
            if (!supported_segment) {
                continue;
            }
            nearest = distance;
            radial_tolerance = options.retention_width_scale *
                               ((tolerance + wall.rms_residual_m * 2) / std::max(0.25, incidence) +
                                result.bin_width_m);
        }
        if (!std::isfinite(nearest)) {
            continue;
        }
        result.predicted_range_m[angle] = nearest;
        for (std::size_t bin = 0; bin < profiles[angle].size(); ++bin) {
            const auto &sample = profiles[angle][bin];
            if (total(sample) > 0 && sample.center_range_m >= nearest - radial_tolerance &&
                sample.center_range_m <= nearest + options.pulse_width_m + radial_tolerance) {
                result.retained_bins[angle][bin] = 1;
            }
        }
    }
}

} // namespace

namespace {

unsigned evidence_mask(ObjectEvidence evidence) {
    return evidence == ObjectEvidence::None ? 0 : static_cast<unsigned>(evidence) + 1;
}

} // namespace

bool has_object_evidence(ObjectEvidence enabled, ObjectEvidence method) {
    const auto mask = evidence_mask(method);
    return mask != 0 && (evidence_mask(enabled) & mask) == mask;
}

ObjectEvidence toggle_object_evidence(ObjectEvidence enabled, ObjectEvidence method) {
    const auto mask = evidence_mask(enabled) ^ evidence_mask(method);
    return mask == 0 ? ObjectEvidence::None : static_cast<ObjectEvidence>(mask - 1);
}

bool uses_contours(ObjectEvidence evidence) {
    return has_object_evidence(evidence, ObjectEvidence::Contour);
}

void InferenceOptions::set_strength(FilterStrength strength) {
    switch (strength) {
    case FilterStrength::Relaxed:
        relative_peak_floor = 1e-8;
        minimum_support_angles = 14;
        minimum_consecutive_angles = 5;
        maximum_gap_angles = 4;
        relative_support_fraction = 0.6;
        global_support_fraction = 0.15;
        retention_width_scale = 1.8;
        break;
    case FilterStrength::Balanced:
        relative_peak_floor = 1e-7;
        minimum_support_angles = 18;
        minimum_consecutive_angles = 7;
        maximum_gap_angles = 2;
        relative_support_fraction = 0.85;
        global_support_fraction = 0.25;
        retention_width_scale = 1.25;
        break;
    case FilterStrength::Strict:
        relative_peak_floor = 1e-5;
        minimum_support_angles = 26;
        minimum_consecutive_angles = 10;
        maximum_gap_angles = 0;
        relative_support_fraction = 0.85;
        global_support_fraction = 0.4;
        retention_width_scale = 0.8;
        break;
    default:
        throw std::invalid_argument("unsupported filter strength");
    }
}

bool PoolEstimate::retains(unsigned angle_grad, std::size_t bin) const {
    return angle_grad < retained_bins.size() && bin < retained_bins[angle_grad].size() &&
           retained_bins[angle_grad][bin] != 0;
}

bool ObjectTrack::visible(double threshold) const {
    // Hysteresis: once promoted, a track can survive a modest drop in evidence.
    return (!shadow_only || shadow_view_diverse) && best_confidence >= threshold &&
           confidence >= std::max(0.20, threshold - 0.25);
}

bool TrackCoverage::covers(PointXY offset, double range_m) const {
    // Rotate the pool offset into the end frame, then test each captured beam
    // from its own origin. This also handles a sector crossing heading zero.
    const double c = std::cos(yaw_deg * radians), s = std::sin(yaw_deg * radians);
    const double x = c * offset[0] + s * offset[1], y = c * offset[1] - s * offset[0];
    for (unsigned h = 0; h < profiles.size(); ++h) {
        if (profiles[h].empty()) continue;
        const auto &pose = poses[h];
        const double dx = x - pose.origin[0], dy = y - pose.origin[1];
        const double r = std::hypot(dx, dy);
        if (r < sonar::minimum_range_m || r > range_m) continue;
        const double delta = std::atan2(dy, dx) / radians - pose.yaw_deg - h * 0.9;
        if (std::abs(std::remainder(delta, 360.0)) <= sonar::horizontal_beam_width_deg / 2)
            return true;
    }
    return false;
}

void update_object_tracks(std::vector<ObjectTrack> &tracks,
                          const std::vector<TrackObservation> &observations, PointXY view,
                          bool registered, double range_m, const TrackCoverage *coverage) {
    constexpr double duplicate_radius_m = 0.45;
    const auto distance = [](PointXY a, PointXY b) {
        return std::hypot(a[0] - b[0], a[1] - b[1]);
    };
    // Match the closest pairs first. A cluster cannot confirm two tracks, and a
    // split return close to a matched track cannot start a duplicate that frame.
    struct Match {
        double distance;
        std::size_t track;
        std::size_t observation;
    };
    std::vector<Match> pairs;
    for (std::size_t t = 0; registered && t < tracks.size(); ++t) {
        const auto &track = tracks[t];
        const double match_radius_m = track.best_confidence > 0
            ? 1.1 + 0.05 * std::min(track.misses, 10U) : 0.8;
        for (std::size_t o = 0; o < observations.size(); ++o) {
            const auto gap = distance(tracks[t].center_xy_m, observations[o].point);
            if (gap <= match_radius_m) {
                pairs.push_back({gap, t, o});
            }
        }
    }
    std::stable_sort(pairs.begin(), pairs.end(), [](const auto &a, const auto &b) {
        return a.distance < b.distance;
    });
    std::vector<bool> matched(tracks.size()), used(observations.size());
    for (const auto &pair : pairs) {
        if (matched[pair.track] || used[pair.observation]) {
            continue;
        }
        matched[pair.track] = used[pair.observation] = true;
        auto &track = tracks[pair.track];
        const auto &observation = observations[pair.observation];
        const auto &point = observation.point;
        track.shadow_only &= observation.shadow_only;
        const bool moved = distance(view, track.first_view_xy_m) >= 0.35;
        if (track.shadow_only && !track.shadow_view_diverse && moved) {
            const PointXY a{point[0] - track.first_view_xy_m[0], point[1] - track.first_view_xy_m[1]};
            const PointXY b{point[0] - view[0], point[1] - view[1]};
            const double lengths = std::hypot(a[0], a[1]) * std::hypot(b[0], b[1]);
            track.shadow_view_diverse = lengths > 0 && a[0] * b[0] + a[1] * b[1] <=
                                        std::cos(8 * radians) * lengths;
        }
        const double update_weight = track.misses || track.unobserved_updates ? 0.65 : 0.35;
        track.unobserved_updates = 0;
        for (unsigned axis = 0; axis < 2; ++axis) {
            track.center_xy_m[axis] += update_weight * (point[axis] - track.center_xy_m[axis]);
        }
        track.confidence += 0.30 * (1 - track.confidence);
        track.consecutive_hits = std::min(100U, track.consecutive_hits + 1);
        track.misses = 0;
        track.clear_misses = 0;
        if (track.consecutive_hits >= 3) {
            track.best_confidence = std::max(track.best_confidence, track.confidence);
        }
        track.corroborated_view |= moved;
    }
    for (std::size_t i = 0; i < tracks.size(); ++i) {
        if (!matched[i]) {
            auto &track = tracks[i];
            const double ox = track.center_xy_m[0] - view[0];
            const double oy = track.center_xy_m[1] - view[1];
            if (coverage && (!registered || !coverage->covers({ox, oy}, range_m))) {
                ++track.unobserved_updates;
                continue;
            }
            track.unobserved_updates = 0;
            const double distance_m = std::hypot(ox, oy);
            // A nearer return along the line of sight can hide a stationary target.
            // Use observed candidates, never the simulator's obstacle identities.
            const bool occluded = distance_m > 0 && std::any_of(
                observations.begin(), observations.end(), [&](const TrackObservation &observation) {
                    const auto &foreground = observation.point;
                    const double x = foreground[0] - view[0], y = foreground[1] - view[1];
                    const double along = (x * ox + y * oy) / distance_m;
                    const double lateral = std::abs(x * oy - y * ox) / distance_m;
                    return along > 0 && along < distance_m - 0.8 && lateral < 0.75;
                });
            const bool clear_view = registered && distance_m >= sonar::minimum_range_m &&
                                    distance_m <= range_m && !occluded;
            track.confidence *= clear_view ? 0.92 : 0.998;
            track.consecutive_hits = 0;
            ++track.misses;
            track.clear_misses += clear_view ? 1U : 0U;
        }
    }
    tracks.erase(std::remove_if(tracks.begin(), tracks.end(), [coverage](const auto &track) {
                     return (coverage && track.unobserved_updates >= coverage->max_unobserved_updates) ||
                            track.misses >= (track.best_confidence > 0 ? 160U : 3U) ||
                            track.clear_misses >= 12 || track.confidence < 0.2;
                 }), tracks.end());
    for (std::size_t i = 0; registered && i < observations.size() && tracks.size() < 40; ++i) {
        if (!used[i] && std::none_of(tracks.begin(), tracks.end(), [&](const auto &track) {
                return distance(track.center_xy_m, observations[i].point) < duplicate_radius_m;
            })) {
            ObjectTrack track;
            track.center_xy_m = observations[i].point;
            track.first_view_xy_m = view;
            track.confidence = 0.30;
            track.consecutive_hits = 1;
            track.shadow_only = observations[i].shadow_only;
            tracks.push_back(track);
        }
    }
}

void retain_previous_walls(PoolEstimate &current, const PoolEstimate &previous,
                           const ScanProfiles &profiles, const InferenceOptions &options) {
    current.status = previous.status;
    current.walls = previous.walls;
    current.held_walls = true;
    current.objects.clear();
    current.message = "Holding the previous wall fit at the same pose; filtering the new returns.";
    const auto profile = std::find_if(profiles.begin(), profiles.end(), [](const auto &p) { return !p.empty(); });
    const double range = profile == profiles.end() ? 0 : current.bin_width_m * static_cast<double>(profile->size());
    retain_wall_echoes(profiles, options, range, current);
}

std::vector<EstimatedObject> infer_sector_objects(const ScanProfiles &profiles,
    const PoolEstimate &broad_estimate, const InferenceOptions &options,
    const ScanProfiles *contour_profiles) {
    if (options.object_evidence == ObjectEvidence::None ||
        (!uses_contours(options.object_evidence) &&
         broad_estimate.status != PoolInferenceStatus::SupportedRectangle)) {
        return {};
    }
    double bin_width = 0, range = 0;
    const auto echoes = peak_points(profiles, options, bin_width, range);
    PoolEstimate sector_frame;
    sector_frame.status = broad_estimate.status;
    sector_frame.walls = broad_estimate.walls;
    sector_frame.bin_width_m = bin_width;
    sector_frame.range_uncertainty_m = bin_width + options.pulse_width_m;
    return bin_width > 0 ? estimate_objects(profiles, echoes, sector_frame, options, contour_profiles)
                         : std::vector<EstimatedObject>{};
}

PoolEstimate infer_pool(const ScanProfiles &profiles, const InferenceOptions &options,
                        InferenceTiming *timing) {
    using Clock = std::chrono::steady_clock;
    using Ms = std::chrono::duration<double, std::milli>;
    const auto start = timing ? Clock::now() : Clock::time_point{};
    validate_options(options);
    PoolEstimate result;
    result.predicted_range_m.fill(std::numeric_limits<double>::quiet_NaN());
    for (unsigned angle = 0; angle < 400; ++angle) {
        result.retained_bins[angle].resize(profiles[angle].size());
    }
    double range = 0;
    const auto observations = peak_points(profiles, options, result.bin_width_m, range);
    if (timing) timing->shared_ms = Ms(Clock::now() - start).count();
    const auto detect = [&](bool fit) {
        const auto begin = timing ? Clock::now() : Clock::time_point{};
        if (fit) {
            result.objects = estimate_objects(profiles, observations, result, options);
        } else if (uses_contours(options.object_evidence)) {
            result.objects = contour_objects(profiles, result, options);
        }
        if (timing) timing->objects_ms = Ms(Clock::now() - begin).count();
    };
    std::vector<Point> masked;
    if (!options.tracked_objects.empty()) {
        masked.reserve(observations.size());
        for (const auto &point : observations) {
            const bool excluded = std::any_of(options.tracked_objects.begin(),
                                              options.tracked_objects.end(), [&](PointXY object) {
                return std::hypot(point.x - object[0], point.y - object[1]) <=
                       object_exclusion_radius_m;
            });
            if (!excluded) {
                masked.push_back(point);
            }
        }
    }
    const auto &points = options.tracked_objects.empty() ? observations : masked;
    result.range_uncertainty_m = result.bin_width_m + options.pulse_width_m;
    result.message = "Insufficient cross-angle wall evidence; no pool inferred.";
    if (points.size() < options.minimum_support_angles) {
        detect(false);
        return result;
    }
    const double tolerance = std::max(0.04, 2 * result.bin_width_m);
    const double pair_tolerance = size_tolerance(result.bin_width_m, options.pulse_width_m);
    double fit_range = range;
    for (const auto &point : points) {
        fit_range = std::max(fit_range, std::hypot(point.x, point.y));
    }
    const auto search = [&](const WallPrediction *hint) {
        Orientation best;
        const auto consider = [&](double angle) {
            const auto candidate = evaluate_orientation(points, angle, fit_range, tolerance,
                                                          pair_tolerance, options);
            if (candidate.score > best.score) best = candidate;
        };
        if (hint) {
            // A local update still measures all offsets from fresh peaks.
            for (int q = -4; q <= 4; ++q) consider(hint->angle_rad + q * radians / 4);
            if (best.score <= 0 || std::abs(best.angle_rad - hint->angle_rad) >= 0.99 * radians)
                return false;
        } else {
            for (unsigned degree = 0; degree < 90; ++degree) consider(degree * radians);
            const double coarse = best.angle_rad;
            for (int q = -4; q <= 4; ++q) consider(coarse + q * radians / 4);
        }
        std::array<std::optional<EstimatedWall>, 4> refined;
        for (unsigned side = 0; side < 4; ++side) {
            if (!best.planes[side].supported) {
                continue;
            }
            const double direction = best.angle_rad + (side / 2) * pi / 2 + (side % 2) * pi;
            auto wall = refine_wall(points, std::cos(direction), std::sin(direction),
                                    best.planes[side].offset, tolerance, options);
            if (wall.support_angles >= options.minimum_support_angles &&
                wall.longest_run_angles >= options.minimum_consecutive_angles &&
                !wall.segments.empty()) {
                refined[side] = std::move(wall);
            }
        }
        if (options.pool_size_m[0] > 0) {
            // Keep a pair only if the refined offsets still match its selected dimension.
            for (unsigned side : {0U, 2U}) {
                const double fitted_span = best.planes[side].offset + best.planes[side + 1].offset;
                const auto &sizes = options.pool_size_m;
                const double expected = std::abs(fitted_span - sizes[0]) <= std::abs(fitted_span - sizes[1])
                                            ? sizes[0] : sizes[1];
                if (!refined[side] || !refined[side + 1] ||
                    std::abs(refined[side]->offset_m + refined[side + 1]->offset_m - expected) >
                        pair_tolerance) {
                    refined[side].reset();
                    refined[side + 1].reset();
                }
            }
        }
        for (auto &wall : refined) {
            if (wall) {
                result.walls.push_back(std::move(*wall));
            }
        }
        if (!hint) return true;
        const auto center = pool_coordinates(result).center_xy_m;
        return center && consistent_position(result, *center, hint->center);
    };
    if (options.prediction && options.pool_size_m[0] > 0 &&
        std::isfinite(options.prediction->angle_rad) && search(&*options.prediction)) {
        result.incremental = true;
    } else {
        result.walls.clear();
        search(nullptr);
    }
    if (result.walls.empty()) {
        detect(false);
        return result;
    }
    result.status = result.walls.size() == 4 ? PoolInferenceStatus::SupportedRectangle
                                             : PoolInferenceStatus::Partial;
    result.message = result.walls.size() == 4
                         ? "Four supported walls under a rectangular, level-scan prior. Heuristic "
                           "estimate, not truth."
                         : "Partial rectangular-pool evidence; unsupported walls omitted.";
    retain_wall_echoes(profiles, options, range, result);
    detect(true);
    return result;
}

} // namespace viewer
