#pragma once

// Independent of ROS/PCL. Only measured free rays erase occupied cells;
// absence of a return, an occlusion, or age alone never erase a confirmed cell.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace fastlio_static {
struct Point {
    double x = 0, y = 0, z = 0;
    float intensity = 0;
};
struct Key {
    std::int32_t x, y, z;
    bool operator==(const Key& b) const { return x == b.x && y == b.y && z == b.z; }
};
struct KeyHash {
    std::size_t operator()(const Key& k) const {
        std::uint64_t h = std::uint32_t(k.x) * UINT64_C(73856093);
        h ^= std::uint32_t(k.y) * UINT64_C(19349663);
        h ^= std::uint32_t(k.z) * UINT64_C(83492791);
        return std::size_t(h);
    }
};
struct Config {
    double resolution = 0.15;
    int confirm_scans = 5;
    double confirm_seconds = 0.4;
    double max_hit_gap = 0.5;
    int remove_misses = 5;
    double endpoint_margin = 0.30;
    double min_range = 1.0;
    double max_range = 30.0;
    double candidate_ttl = 2.0;
    std::size_t max_rays = 6000;
    std::size_t max_cells = 2000000;
    void validate() const {
        auto finite = [](double d) { return std::isfinite(d); };
        if (!finite(resolution) || resolution < 0.03 || resolution > 2.0 ||
            confirm_scans < 2 || !finite(confirm_seconds) || confirm_seconds < 0 ||
            !finite(max_hit_gap) || max_hit_gap <= 0 || remove_misses < 2 ||
            !finite(endpoint_margin) || endpoint_margin < resolution ||
            !finite(min_range) || min_range < 0 || !finite(max_range) ||
            max_range <= min_range + endpoint_margin || max_range > 100 ||
            !finite(candidate_ttl) || candidate_ttl < max_hit_gap ||
            max_rays == 0 || max_rays > 20000 || max_cells == 0)
            throw std::invalid_argument("Invalid static_map parameters");
    }
};
struct Stats {
    bool accepted = false;
    double update_ms = 0;
    std::size_t input_points = 0, hit_cells = 0, rays = 0;
    std::size_t confirmed = 0, cells = 0, added = 0, removed = 0;
    std::size_t capacity_drops = 0;
};
class Map {
    struct Cell {
        Point point;
        double first_hit = 0, last_hit = 0;
        int hits = 0, misses = 0;
        bool confirmed = false;
        std::uint64_t last_free_scan = 0;
    };
    Config cfg_;
    std::unordered_map<Key, Cell, KeyHash> cells_;
    std::uint64_t sequence_ = 0;
    std::size_t confirmed_ = 0;
    double last_stamp_ = -std::numeric_limits<double>::infinity();
    double last_prune_ = -std::numeric_limits<double>::infinity();
    bool keyOf(const Point& p, Key& k) const {
        const double values[3] = {p.x, p.y, p.z};
        std::int32_t out[3];
        for (int i = 0; i < 3; ++i) {
            double v = std::floor(values[i] / cfg_.resolution);
            // Leave a margin for voxel stepping and neighbor queries.
            if (!std::isfinite(v) || std::abs(v) > 1000000000.0) return false;
            out[i] = static_cast<std::int32_t>(v);
        }
        k = {out[0], out[1], out[2]};
        return true;
    }
    static double range(const Point& a, const Point& b) {
        return std::hypot(std::hypot(a.x - b.x, a.y - b.y), a.z - b.z);
    }
    using Hits = std::unordered_map<Key, Point, KeyHash>;
    static bool nearHit(const Key& k, const Hits& hits) {
        // Conservative guard for pose/range jitter, grazing rays, and cell edges.
        for (int x = -1; x <= 1; ++x)
            for (int y = -1; y <= 1; ++y)
                for (int z = -1; z <= 1; ++z)
                    if (hits.count({k.x + x, k.y + y, k.z + z})) return true;
        return false;
    }
    void miss(const Key& k, const Hits& hits, Stats& stats) {
        auto it = cells_.find(k);
        if (it == cells_.end() || it->second.last_free_scan == sequence_) return;
        auto& c = it->second;
        c.last_free_scan = sequence_; // At most one free vote per scan.
        if (nearHit(k, hits)) return; // Same-scan occupied evidence wins.
        if (++c.misses >= cfg_.remove_misses) {
            if (c.confirmed) { --confirmed_; ++stats.removed; }
            cells_.erase(it);
        }
    }
    void ray(const Point& origin, const Point& end, double distance,
             const Hits& hits, Stats& stats) {
        // Exact 3D DDA. Do not use voxel centroids as ray endpoints, and do
        // not clear past a measured surface or on a hypothetical missing ray.
        const double stop = std::min(cfg_.max_range, distance - cfg_.endpoint_margin);
        if (stop <= cfg_.min_range) return;
        const std::array<double, 3> o{{origin.x, origin.y, origin.z}};
        const std::array<double, 3> d{{(end.x-origin.x)/distance,
                                     (end.y-origin.y)/distance,
                                     (end.z-origin.z)/distance}};
        Point start{origin.x + d[0]*cfg_.min_range,
                    origin.y + d[1]*cfg_.min_range,
                    origin.z + d[2]*cfg_.min_range, 0};
        Key start_key;
        if (!keyOf(start, start_key)) return;
        std::array<std::int32_t, 3> k{{start_key.x, start_key.y, start_key.z}};
        std::array<int, 3> step;
        std::array<double, 3> next, delta;
        for (int a = 0; a < 3; ++a) {
            step[a] = (d[a] > 0) - (d[a] < 0);
            delta[a] = step[a] ? cfg_.resolution / std::abs(d[a]) :
                                std::numeric_limits<double>::infinity();
            double boundary = (double(k[a]) + (step[a] > 0 ? 1 : 0)) * cfg_.resolution;
            next[a] = step[a] ? (boundary - o[a]) / d[a] : delta[a];
        }
        ++stats.rays;
        double entered = cfg_.min_range;
        while (entered < stop) {
            double exited = std::min({next[0], next[1], next[2]});
            // Only wholly traversed voxels count as known free. Protect the
            // origin/blind region and the truncated end-range boundary.
            if (entered > cfg_.min_range + 1e-9 && exited < stop)
                miss({k[0], k[1], k[2]}, hits, stats);
            if (!std::isfinite(exited) || exited >= stop) break;
            // Simultaneous boundary crossings must not clear merely touched cells.
            for (int a = 0; a < 3; ++a) {
                if (next[a] <= exited + 1e-10) {
                    k[a] += step[a];
                    next[a] += delta[a];
                }
            }
            entered = exited;
        }
    }
public:
    explicit Map(Config cfg = {}) : cfg_(cfg) { cfg_.validate(); }
    Stats update(const Point& origin, const std::vector<Point>& points, double stamp) {
        Stats stats;
        stats.input_points = points.size();
        Key origin_key;
        if (!std::isfinite(stamp) || stamp <= last_stamp_ || !keyOf(origin, origin_key))
            return stats;
        stats.accepted = true;
        last_stamp_ = stamp;
        ++sequence_;
        Hits hits;
        hits.reserve(points.size());
        // Collect all hit evidence before processing any free rays.
        for (auto p : points) {
            Key key;
            if (!keyOf(p, key)) continue;
            double dist = range(origin, p);
            if (dist < cfg_.min_range || dist > cfg_.max_range) continue;
            if (!std::isfinite(p.intensity)) p.intensity = 0;
            auto it = hits.find(key);
            if (it == hits.end()) hits.emplace(key, p);
            else if (dist < range(origin, it->second)) it->second = p;
        }
        stats.hit_cells = hits.size();
        for (const auto& hit : hits) {
            auto it = cells_.find(hit.first);
            if (it == cells_.end()) {
                if (cells_.size() >= cfg_.max_cells) { ++stats.capacity_drops; continue; }
                it = cells_.emplace(hit.first, Cell{}).first;
            }
            auto& c = it->second;
            if (!c.confirmed && (c.hits == 0 || c.misses > 0 ||
                                 stamp - c.last_hit > cfg_.max_hit_gap)) {
                c.first_hit = stamp;
                c.hits = 0;
            }
            c.point = hit.second; // An actual return, not a fabricated voxel center.
            c.last_hit = stamp;
            c.misses = 0;
            c.hits = std::min(c.hits + 1, cfg_.confirm_scans);
            if (!c.confirmed && c.hits >= cfg_.confirm_scans &&
                stamp - c.first_hit + 1e-9 >= cfg_.confirm_seconds) {
                c.confirmed = true;
                ++confirmed_;
                ++stats.added;
            }
        }
        // Bound ray cost and distribute samples over the actual scan sequence.
        const std::size_t n = std::min(points.size(), cfg_.max_rays);
        for (std::size_t i = 0; i < n; ++i) {
            const auto& p = points[i * points.size() / n];
            Key key;
            if (!keyOf(p, key)) continue;
            double dist = range(origin, p);
            if (dist > cfg_.min_range) ray(origin, p, dist, hits, stats);
        }
        if (stamp - last_prune_ >= 1.0) {
            for (auto it = cells_.begin(); it != cells_.end();) {
                if (!it->second.confirmed && stamp - it->second.last_hit > cfg_.candidate_ttl)
                    it = cells_.erase(it);
                else ++it;
            }
            last_prune_ = stamp;
        }
        stats.confirmed = confirmed_;
        stats.cells = cells_.size();
        return stats;
    }
    std::size_t confirmedCount() const { return confirmed_; }
    std::vector<Point> snapshot(std::size_t limit = 0, const Point& center = {},
                                double radius = 0) const {
        std::vector<Point> out;
        out.reserve(limit ? std::min(limit, confirmed_) : confirmed_);
        const std::size_t stride = limit ? std::max<std::size_t>(1, (confirmed_+limit-1)/limit) : 1;
        std::size_t index = 0;
        for (const auto& item : cells_) {
            const auto& c = item.second;
            if (!c.confirmed || (radius > 0 && range(c.point, center) > radius)) continue;
            if (index++ % stride == 0) out.push_back(c.point);
        }
        return out;
    }
};
} // namespace fastlio_static
