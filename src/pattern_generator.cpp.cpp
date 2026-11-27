// ============================================================================
//
//   ███╗   ███╗ █████╗ ██╗  ██╗██████╗ ██╗   ██╗
//   ████╗ ████║██╔══██╗██║ ██╔╝██╔══██╗╚██╗ ██╔╝
//   ██╔████╔██║███████║█████╔╝ ██████╔╝ ╚████╔╝
//   ██║╚██╔╝██║██╔══██║██╔═██╗ ██╔══██╗  ╚██╔╝
//   ██║ ╚═╝ ██║██║  ██║██║  ██╗██████╔╝   ██║
//   ╚═╝     ╚═╝╚═╝  ╚═╝╚═╝  ╚═╝╚═════╝    ╚═╝
//
// ============================================================================
//  Project      : Multi-Pattern G-Code Generator for Overlapping Geometries
//  Version      : 1.0.0
//  Language     : C++17
// ----------------------------------------------------------------------------
//  Developer    : Eng. Mohammad Maher AL Shahrour
//  Supervised by: MAKBY Engineering Solutions
//                 © 2024 MAKBY. All Rights Reserved.
// ----------------------------------------------------------------------------
//  Description  :
//    Generates G-code toolpaths for a set of overlapping 2D geometric shapes.
//    Each shape and its intersection regions are assigned a distinct fill
//    pattern (Rectilinear, Honeycomb, Spiral) and combined into a single
//    G-code output file ready for CNC / 3D-printer use.
//
//    Boolean polygon operations (Intersection, Difference, Union) are
//    performed via ClipperLib2. A self-contained pure-C++ fallback is
//    included for environments without ClipperLib2.
// ----------------------------------------------------------------------------
//  Shapes       :
//    Rectangle 1  : [5,12] [53,12] [53,24] [5,24]
//    Rectangle 2  : [16,29] [40.213,-9] [54.483,-1] [29,37]
//    Triangle     : [8,4] [43,4] [27,21]
// ----------------------------------------------------------------------------
//  Pattern Map  :
//    R1 only            -> Rectilinear   0°
//    R2 only            -> Honeycomb
//    Triangle only      -> Spiral
//    R1 ∩ R2            -> Rectilinear  90°
//    R1 ∩ Triangle      -> Rectilinear 120°
//    R2 ∩ Triangle      -> (no pattern)
//    R1 ∩ R2 ∩ Triangle -> Rectilinear  45°
// ----------------------------------------------------------------------------
//  ClipperLib2  : https://www.angusj.com/clipper2/Docs/Overview.htm
//  Repository   : https://github.com/AngusJohnson/Clipper2
// ----------------------------------------------------------------------------
//  Build (no Clipper2 - standalone):
//    g++ -std=c++17 -O2 exercise1_patterns.cpp -o exercise1
//
//  Build (with Clipper2):
//    g++ -std=c++17 -O2 -DUSE_CLIPPER2
//        -I/path/to/Clipper2/CPP/Clipper2Lib/include
//        exercise1_patterns.cpp
//        /path/to/Clipper2/CPP/build/Clipper2Lib/libClipper2.a
//        -o exercise1
//
//  Run:
//    ./exercise1
//    -> Outputs: exercise1_patterns.gcode
// ============================================================================

#define _USE_MATH_DEFINES
#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

// ────────────────────────────────────────────────────────────────────────────
// Clipper2 integration
// ────────────────────────────────────────────────────────────────────────────
#ifdef USE_CLIPPER2
    #include "clipper2/clipper.h"
    using namespace Clipper2Lib;
    // Clipper2 uses 64-bit integers internally.
    // We scale float coords by CLIPPER_SCALE before passing to Clipper2,
    // and divide back on output.
    static const double CLIPPER_SCALE = 1000.0;   // 1 mm -> 1000 units = 1 µm resolution
#endif

// ============================================================================
// SECTION 1 - Core types
// ============================================================================

struct Point2d {
    double x, y;
    Point2d(double x=0, double y=0) : x(x), y(y) {}
};

using Polygon  = std::vector<Point2d>;   // closed ring of vertices
using Polygons = std::vector<Polygon>;   // list of closed polygons

// A line segment is just two or more points
using Segment  = std::vector<Point2d>;
using Segments = std::vector<Segment>;

// ============================================================================
// SECTION 2 - ClipperLib Boolean Operations
//
// Every function documents the exact Clipper2 call it uses when compiled
// with USE_CLIPPER2.  When compiled without it, the pure-C++ fallback
// (Section 3) is used instead.
// ============================================================================

// Forward declarations of fallback implementations
Polygons fallback_intersect(const Polygons& subj, const Polygons& clip);
Polygons fallback_difference(const Polygons& subj, const Polygons& clip);
Segments fallback_clip_line (const Point2d& p1, const Point2d& p2,
                              const Polygons& clip);

// ─── poly_intersect ──────────────────────────────────────────────────────────
// Clipper2 equivalent:
//   Paths64 result = Intersect(subj64, clip64, FillRule::NonZero);
Polygons poly_intersect(const Polygons& subj, const Polygons& clip) {
    if (subj.empty() || clip.empty()) return {};

#ifdef USE_CLIPPER2
    Paths64 s64, c64;
    for (const auto& p : subj) {
        Path64 path;
        for (const auto& v : p)
            path.emplace_back(static_cast<int64_t>(v.x * CLIPPER_SCALE),
                              static_cast<int64_t>(v.y * CLIPPER_SCALE));
        s64.push_back(path);
    }
    for (const auto& p : clip) {
        Path64 path;
        for (const auto& v : p)
            path.emplace_back(static_cast<int64_t>(v.x * CLIPPER_SCALE),
                              static_cast<int64_t>(v.y * CLIPPER_SCALE));
        c64.push_back(path);
    }
    Paths64 result = Intersect(s64, c64, FillRule::NonZero);
    Polygons out;
    for (const auto& path : result) {
        Polygon poly;
        for (const auto& pt : path)
            poly.emplace_back(pt.x / CLIPPER_SCALE, pt.y / CLIPPER_SCALE);
        if (poly.size() >= 3) out.push_back(poly);
    }
    return out;
#else
    return fallback_intersect(subj, clip);
#endif
}

// ─── poly_difference ─────────────────────────────────────────────────────────
// Clipper2 equivalent:
//   Paths64 result = Difference(subj64, clip64, FillRule::NonZero);
Polygons poly_difference(const Polygons& subj, const Polygons& clip) {
    if (subj.empty()) return {};
    if (clip.empty()) return subj;

#ifdef USE_CLIPPER2
    Paths64 s64, c64;
    for (const auto& p : subj) {
        Path64 path;
        for (const auto& v : p)
            path.emplace_back(static_cast<int64_t>(v.x * CLIPPER_SCALE),
                              static_cast<int64_t>(v.y * CLIPPER_SCALE));
        s64.push_back(path);
    }
    for (const auto& p : clip) {
        Path64 path;
        for (const auto& v : p)
            path.emplace_back(static_cast<int64_t>(v.x * CLIPPER_SCALE),
                              static_cast<int64_t>(v.y * CLIPPER_SCALE));
        c64.push_back(path);
    }
    Paths64 result = Difference(s64, c64, FillRule::NonZero);
    Polygons out;
    for (const auto& path : result) {
        Polygon poly;
        for (const auto& pt : path)
            poly.emplace_back(pt.x / CLIPPER_SCALE, pt.y / CLIPPER_SCALE);
        if (poly.size() >= 3) out.push_back(poly);
    }
    return out;
#else
    return fallback_difference(subj, clip);
#endif
}

// ─── poly_union ──────────────────────────────────────────────────────────────
// Clipper2 equivalent:
//   Paths64 result = Union(paths64, FillRule::NonZero);
Polygons poly_union(const Polygons& paths) {
    if (paths.empty()) return {};

#ifdef USE_CLIPPER2
    Paths64 p64;
    for (const auto& p : paths) {
        Path64 path;
        for (const auto& v : p)
            path.emplace_back(static_cast<int64_t>(v.x * CLIPPER_SCALE),
                              static_cast<int64_t>(v.y * CLIPPER_SCALE));
        p64.push_back(path);
    }
    Paths64 result = Union(p64, FillRule::NonZero);
    Polygons out;
    for (const auto& path : result) {
        Polygon poly;
        for (const auto& pt : path)
            poly.emplace_back(pt.x / CLIPPER_SCALE, pt.y / CLIPPER_SCALE);
        if (poly.size() >= 3) out.push_back(poly);
    }
    return out;
#else
    return paths;  // fallback: union used only as intermediate; identity is enough
#endif
}

// ─── clip_line_to_region ─────────────────────────────────────────────────────
// Clips an open line segment p1->p2 against a list of closed polygons.
// Returns a list of clipped sub-segments.
//
// Clipper2 equivalent:
//   Path64 line = { _i(p1), _i(p2) };
//   // Add subject as open path, clip polys as closed:
//   Clipper64 c;
//   c.AddOpenSubject({line});
//   for (const auto& poly : clip_polys) c.AddClip({_i(poly)});
//   Paths64 open_result, closed_result;
//   c.Execute(ClipType::Intersection, FillRule::NonZero,
//             closed_result, open_result);
//   // open_result contains the clipped line segments
Segments clip_line_to_region(const Point2d& p1, const Point2d& p2,
                              const Polygons& region) {
    if (region.empty()) return {};

#ifdef USE_CLIPPER2
    Paths64 clip64;
    for (const auto& poly : region) {
        Path64 path;
        for (const auto& v : poly)
            path.emplace_back(static_cast<int64_t>(v.x * CLIPPER_SCALE),
                              static_cast<int64_t>(v.y * CLIPPER_SCALE));
        clip64.push_back(path);
    }
    Path64 line = {
        {static_cast<int64_t>(p1.x * CLIPPER_SCALE),
         static_cast<int64_t>(p1.y * CLIPPER_SCALE)},
        {static_cast<int64_t>(p2.x * CLIPPER_SCALE),
         static_cast<int64_t>(p2.y * CLIPPER_SCALE)}
    };
    Clipper64 c;
    c.AddOpenSubject({line});
    for (const auto& cp : clip64) c.AddClip({cp});
    Paths64 open_out, closed_out;
    c.Execute(ClipType::Intersection, FillRule::NonZero, closed_out, open_out);
    Segments result;
    for (const auto& path : open_out) {
        if (path.size() < 2) continue;
        Segment seg;
        for (const auto& pt : path)
            seg.emplace_back(pt.x / CLIPPER_SCALE, pt.y / CLIPPER_SCALE);
        result.push_back(seg);
    }
    return result;
#else
    return fallback_clip_line(p1, p2, region);
#endif
}

// ============================================================================
// SECTION 3 - Pure-C++ geometry fallback (active when Clipper2 is absent)
// ============================================================================

static constexpr double EPS = 1e-9;

// ─── Point-in-polygon (winding number) ──────────────────────────────────────
static bool point_in_polygon(double px, double py, const Polygon& poly) {
    int winding = 0;
    size_t n = poly.size();
    for (size_t i = 0; i < n; ++i) {
        const auto& a = poly[i];
        const auto& b = poly[(i + 1) % n];
        double cross = (b.x - a.x) * (py - a.y) - (px - a.x) * (b.y - a.y);
        if (a.y <= py) {
            if (b.y > py  && cross > 0) ++winding;
        } else {
            if (b.y <= py && cross < 0) --winding;
        }
    }
    return winding != 0;
}

// ─── Sutherland-Hodgman polygon clipping ────────────────────────────────────
// clip_poly must be convex and counter-clockwise wound
static Polygon sh_clip(const Polygon& subject, const Polygon& clip_poly) {
    auto inside = [](const Point2d& p, const Point2d& a, const Point2d& b) {
        return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x) >= 0.0;
    };
    auto intersect_edge = [](const Point2d& s, const Point2d& e,
                              const Point2d& a, const Point2d& b) -> Point2d {
        double dx1 = e.x - s.x, dy1 = e.y - s.y;
        double dx2 = b.x - a.x, dy2 = b.y - a.y;
        double denom = dx1 * dy2 - dy1 * dx2;
        if (std::fabs(denom) < EPS) return s;
        double t = ((a.x - s.x) * dy2 - (a.y - s.y) * dx2) / denom;
        return {s.x + t * dx1, s.y + t * dy1};
    };

    Polygon output = subject;
    size_t n = clip_poly.size();
    for (size_t k = 0; k < n; ++k) {
        if (output.empty()) return {};
        const Point2d& a = clip_poly[k];
        const Point2d& b = clip_poly[(k + 1) % n];
        Polygon input = output;
        output.clear();
        for (size_t j = 0; j < input.size(); ++j) {
            const Point2d& cur  = input[j];
            const Point2d& prev = input[(j + input.size() - 1) % input.size()];
            if (inside(cur, a, b)) {
                if (!inside(prev, a, b)) output.push_back(intersect_edge(prev, cur, a, b));
                output.push_back(cur);
            } else if (inside(prev, a, b)) {
                output.push_back(intersect_edge(prev, cur, a, b));
            }
        }
    }
    return output;
}

// ─── Make polygon counter-clockwise ─────────────────────────────────────────
static Polygon make_ccw(const Polygon& poly) {
    double area2 = 0.0;
    size_t n = poly.size();
    for (size_t i = 0; i < n; ++i)
        area2 += poly[i].x * poly[(i+1)%n].y - poly[(i+1)%n].x * poly[i].y;
    if (area2 >= 0.0) return poly;
    Polygon rev = poly;
    std::reverse(rev.begin(), rev.end());
    return rev;
}

// ─── Segment-segment intersection parameter ──────────────────────────────────
// Returns t in [0,1] for intersection of p1p2 with p3p4, or -1 if none
static double seg_intersect_t(const Point2d& p1, const Point2d& p2,
                               const Point2d& p3, const Point2d& p4) {
    double dx1 = p2.x - p1.x, dy1 = p2.y - p1.y;
    double dx2 = p4.x - p3.x, dy2 = p4.y - p3.y;
    double denom = dx1 * dy2 - dy1 * dx2;
    if (std::fabs(denom) < EPS) return -1.0;
    double t = ((p3.x - p1.x) * dy2 - (p3.y - p1.y) * dx2) / denom;
    double u = ((p3.x - p1.x) * dy1 - (p3.y - p1.y) * dx1) / denom;
    if (t >= -EPS && t <= 1+EPS && u >= -EPS && u <= 1+EPS)
        return std::max(0.0, std::min(1.0, t));
    return -1.0;
}

// ─── Region membership: handles simple Polygons list ─────────────────────────
// For the fallback poly_difference we store an "outer minus holes" pair.
// We pass membership as a std::function<bool(double,double)>.
struct Region {
    Polygons outer;
    Polygons holes;   // points inside holes are excluded
    std::function<bool(double,double)> membership;
};

// Build a simple region from a Polygons list (point must be in any polygon)
static Region make_region(const Polygons& polys) {
    Region r;
    r.outer = polys;
    r.membership = [polys](double px, double py) {
        for (const auto& p : polys)
            if (point_in_polygon(px, py, p)) return true;
        return false;
    };
    return r;
}

// Build a difference region: outer minus holes
static Region make_diff_region(const Polygons& outer, const Polygons& holes) {
    Region r;
    r.outer = outer;
    r.holes = holes;
    r.membership = [outer, holes](double px, double py) {
        bool in_outer = false;
        for (const auto& p : outer)
            if (point_in_polygon(px, py, p)) { in_outer = true; break; }
        if (!in_outer) return false;
        for (const auto& h : holes)
            if (point_in_polygon(px, py, h)) return false;
        return true;
    };
    return r;
}

// ─── Fallback: polygon intersection (Sutherland-Hodgman) ────────────────────
Polygons fallback_intersect(const Polygons& subj, const Polygons& clip) {
    Polygons result;
    for (const auto& s : subj) {
        Polygon cur = s;
        for (const auto& c : clip) {
            cur = sh_clip(cur, make_ccw(c));
            if (cur.empty()) break;
        }
        if (cur.size() >= 3) result.push_back(cur);
    }
    return result;
}

// ─── Fallback: polygon difference ───────────────────────────────────────────
// Returns a wrapper polygon set; the region membership function handles exclusion.
// We encode the result as a single-element Polygons list containing the outer
// boundary only – the actual exclusion is applied at pattern-generation time
// via the region membership function passed to the clip functions.
Polygons fallback_difference(const Polygons& subj, const Polygons& clip) {
    // For the fallback, we return the outer polygons unchanged.
    // The caller must use the membership function (see region-based pattern gen)
    // to correctly exclude the clipped-out area.
    return subj;  // shape unchanged; holes are tracked separately
}

// ─── Fallback: clip open line segment to a region ────────────────────────────
Segments fallback_clip_line(const Point2d& p1, const Point2d& p2,
                             const Polygons& clip) {
    double dx = p2.x - p1.x, dy = p2.y - p1.y;
    double len = std::sqrt(dx*dx + dy*dy);
    if (len < EPS) return {};

    // Collect all t-values where the line crosses any polygon edge
    std::vector<double> ts = {0.0, 1.0};
    for (const auto& poly : clip) {
        size_t n = poly.size();
        for (size_t k = 0; k < n; ++k) {
            double t = seg_intersect_t(p1, p2, poly[k], poly[(k+1)%n]);
            if (t >= 0.0) ts.push_back(t);
        }
    }
    std::sort(ts.begin(), ts.end());
    ts.erase(std::unique(ts.begin(), ts.end(),
        [](double a, double b){ return std::fabs(a-b) < 1e-9; }), ts.end());

    auto make_membership = [&clip](double px, double py) {
        for (const auto& poly : clip)
            if (point_in_polygon(px, py, poly)) return true;
        return false;
    };

    Segments result;
    for (size_t i = 0; i + 1 < ts.size(); ++i) {
        double tm = (ts[i] + ts[i+1]) * 0.5;
        double mx = p1.x + tm * dx, my = p1.y + tm * dy;
        if (make_membership(mx, my)) {
            Point2d seg_s{p1.x + ts[i]*dx,   p1.y + ts[i]*dy};
            Point2d seg_e{p1.x + ts[i+1]*dx, p1.y + ts[i+1]*dy};
            // Extend the previous segment if it's contiguous
            if (!result.empty()) {
                const auto& last = result.back().back();
                if (std::fabs(last.x - seg_s.x) < EPS &&
                    std::fabs(last.y - seg_s.y) < EPS) {
                    result.back().push_back(seg_e);
                    continue;
                }
            }
            result.push_back({seg_s, seg_e});
        }
    }
    return result;
}

// ─── Region-aware line clipper (used by pattern generators) ─────────────────
// In the fallback path we need a membership function to test midpoints correctly
// (so difference regions exclude their holes). We wrap the clip call here.
Segments clip_line_with_membership(
        const Point2d& p1, const Point2d& p2,
        const Polygons& all_boundary_polys,
        const std::function<bool(double,double)>& membership)
{
    double dx = p2.x - p1.x, dy = p2.y - p1.y;
    double len = std::sqrt(dx*dx + dy*dy);
    if (len < EPS) return {};

#ifdef USE_CLIPPER2
    // With Clipper2 the membership predicate is not needed; the clip operation
    // is exact. We call clip_line_to_region directly.
    return clip_line_to_region(p1, p2, all_boundary_polys);
#else
    // Collect all t-values at polygon edge crossings
    std::vector<double> ts = {0.0, 1.0};
    for (const auto& poly : all_boundary_polys) {
        size_t n = poly.size();
        for (size_t k = 0; k < n; ++k) {
            double t = seg_intersect_t(p1, p2, poly[k], poly[(k+1)%n]);
            if (t >= 0.0) ts.push_back(t);
        }
    }
    std::sort(ts.begin(), ts.end());
    ts.erase(std::unique(ts.begin(), ts.end(),
        [](double a, double b){ return std::fabs(a-b) < 1e-9; }), ts.end());

    Segments result;
    for (size_t i = 0; i + 1 < ts.size(); ++i) {
        double tm = (ts[i] + ts[i+1]) * 0.5;
        double mx = p1.x + tm * dx, my = p1.y + tm * dy;
        if (membership(mx, my)) {
            Point2d s{p1.x + ts[i]*dx,   p1.y + ts[i]*dy};
            Point2d e{p1.x + ts[i+1]*dx, p1.y + ts[i+1]*dy};
            if (!result.empty()) {
                const auto& last = result.back().back();
                if (std::fabs(last.x - s.x) < EPS &&
                    std::fabs(last.y - s.y) < EPS) {
                    result.back().push_back(e);
                    continue;
                }
            }
            result.push_back({s, e});
        }
    }
    return result;
#endif
}

// ============================================================================
// SECTION 4 - Region data structure
//
// After the Boolean operations we wrap each result in a RegionData that
// stores both the raw polygon list (for Clipper2-based clipping) and a
// membership predicate (for the pure-C++ fallback).
// ============================================================================

struct RegionData {
    Polygons polys;                              // boundary polygons
    Polygons all_boundary;                       // same, flattened (for t-finding)
    std::function<bool(double,double)> inside;   // membership predicate
};

// Convenience: build a RegionData from a Polygons result of a Boolean op.
// For simple intersection results this is straightforward.
static RegionData make_region_data(const Polygons& polys) {
    RegionData rd;
    rd.polys = polys;
    rd.all_boundary = polys;
    rd.inside = [polys](double px, double py) {
        for (const auto& p : polys)
            if (point_in_polygon(px, py, p)) return true;
        return false;
    };
    return rd;
}

// Build a difference region: outer minus excluded
static RegionData make_diff_data(const Polygons& outer,
                                  const Polygons& excluded) {
    RegionData rd;
    rd.polys = outer;
    rd.all_boundary = outer;
    for (const auto& p : excluded) rd.all_boundary.push_back(p);
    rd.inside = [outer, excluded](double px, double py) {
        bool in_out = false;
        for (const auto& p : outer)
            if (point_in_polygon(px, py, p)) { in_out = true; break; }
        if (!in_out) return false;
        for (const auto& p : excluded)
            if (point_in_polygon(px, py, p)) return false;
        return true;
    };
    return rd;
}

// ─── Helpers ─────────────────────────────────────────────────────────────────
static void bbox(const Polygons& polys,
                 double& minx, double& miny, double& maxx, double& maxy) {
    minx = miny =  1e18;
    maxx = maxy = -1e18;
    for (const auto& poly : polys)
        for (const auto& v : poly) {
            minx = std::min(minx, v.x); miny = std::min(miny, v.y);
            maxx = std::max(maxx, v.x); maxy = std::max(maxy, v.y);
        }
}

static void region_bbox(const RegionData& rd,
                         double& x0, double& y0, double& x1, double& y1) {
    bbox(rd.all_boundary, x0, y0, x1, y1);
}

// ============================================================================
// SECTION 5 - Fill-pattern generators
// ============================================================================

// ─── Rectilinear ─────────────────────────────────────────────────────────────
Segments gen_rectilinear(const RegionData& region,
                          double angle_deg, double spacing = 1.5) {
    if (region.polys.empty()) return {};
    double x0, y0, x1, y1;
    region_bbox(region, x0, y0, x1, y1);
    double cx = (x0 + x1) * 0.5, cy = (y0 + y1) * 0.5;
    double diag = std::hypot(x1-x0, y1-y0) * 0.5 + spacing * 3.0;

    double rad = angle_deg * M_PI / 180.0;
    double ca = std::cos(rad), sa = std::sin(rad);
    // Perpendicular direction (normal to lines)
    double px = -sa, py = ca;

    int n = static_cast<int>(diag * 2.0 / spacing) + 4;
    Segments result;
    for (int i = -n; i <= n; ++i) {
        double d  = i * spacing;
        double ox = cx + d * px, oy = cy + d * py;
        Point2d p1{ox - diag * ca, oy - diag * sa};
        Point2d p2{ox + diag * ca, oy + diag * sa};
        auto segs = clip_line_with_membership(p1, p2, region.all_boundary, region.inside);
        for (auto& s : segs) result.push_back(std::move(s));
    }
    return result;
}

// ─── Honeycomb ───────────────────────────────────────────────────────────────
Segments gen_honeycomb(const RegionData& region, double spacing = 2.0) {
    if (region.polys.empty()) return {};
    double x0, y0, x1, y1;
    region_bbox(region, x0, y0, x1, y1);

    double s     = spacing;
    double hex_w = s * std::sqrt(3.0);  // horizontal distance between centres
    double row_h = s * 1.5;             // vertical distance between row centres

    int cols = static_cast<int>((x1 - x0) / hex_w) + 5;
    int rows = static_cast<int>((y1 - y0) / row_h) + 5;

    // De-duplicate edges by canonical key
    struct EdgeKey {
        long lx0, ly0, lx1, ly1;
        bool operator==(const EdgeKey& o) const {
            return lx0==o.lx0 && ly0==o.ly0 && lx1==o.lx1 && ly1==o.ly1;
        }
    };
    struct EKHash {
        size_t operator()(const EdgeKey& k) const {
            size_t h = 0;
            auto combine = [&](long v) { h ^= std::hash<long>{}(v) + 0x9e3779b9 + (h<<6) + (h>>2); };
            combine(k.lx0); combine(k.ly0); combine(k.lx1); combine(k.ly1);
            return h;
        }
    };
    std::unordered_set<EdgeKey, EKHash> drawn;

    Segments result;
    for (int row = -2; row < rows + 2; ++row) {
        for (int col = -2; col < cols + 2; ++col) {
            double cx = x0 + col * hex_w + (row % 2) * (hex_w / 2.0);
            double cy = y0 + row * row_h;
            // 6 vertices of pointy-top hexagon
            Point2d verts[6];
            for (int k = 0; k < 6; ++k) {
                double angle = (30.0 + 60.0 * k) * M_PI / 180.0;
                verts[k] = {cx + s * std::cos(angle), cy + s * std::sin(angle)};
            }
            for (int k = 0; k < 6; ++k) {
                const auto& a = verts[k];
                const auto& b = verts[(k + 1) % 6];
                long scale = 10000;
                EdgeKey ek{
                    static_cast<long>(std::round(std::min(a.x,b.x)*scale)),
                    static_cast<long>(std::round(std::min(a.y,b.y)*scale)),
                    static_cast<long>(std::round(std::max(a.x,b.x)*scale)),
                    static_cast<long>(std::round(std::max(a.y,b.y)*scale))
                };
                if (drawn.count(ek)) continue;
                drawn.insert(ek);
                auto segs = clip_line_with_membership(a, b, region.all_boundary, region.inside);
                for (auto& sg : segs) result.push_back(std::move(sg));
            }
        }
    }
    return result;
}

// ─── Spiral ──────────────────────────────────────────────────────────────────
Segments gen_spiral(const RegionData& region, double spacing = 1.5) {
    if (region.polys.empty()) return {};
    double x0, y0, x1, y1;
    region_bbox(region, x0, y0, x1, y1);
    double cx = (x0 + x1) * 0.5, cy = (y0 + y1) * 0.5;
    double max_r = std::hypot(x1-x0, y1-y0) * 0.5 + spacing * 2.0;

    double b = spacing / (2.0 * M_PI);   // radial growth per radian
    double theta = 0.0;
    std::vector<Point2d> pts;
    while (true) {
        double r = b * theta;
        if (r > max_r) break;
        pts.push_back({cx + r * std::cos(theta), cy + r * std::sin(theta)});
        double dt = std::min(0.1, spacing / std::max(r, 1e-3) * 0.4);
        theta += dt;
    }

    Segments result;
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
        auto segs = clip_line_with_membership(
            pts[i], pts[i+1], region.all_boundary, region.inside);
        for (auto& s : segs) result.push_back(std::move(s));
    }
    return result;
}

// ============================================================================
// SECTION 6 - G-code writer
// ============================================================================

static const double FEED   = 1200.0;   // mm/min - cutting
static const double TRAVEL = 3000.0;   // mm/min - rapid
static const double Z_CUT  = 0.0;      // Z when cutting
static const double Z_HOP  = 1.0;      // Z when hopping between segments

static std::string gf(double v) {
    std::ostringstream ss;
    ss.precision(4); ss << std::fixed << v;
    return ss.str();
}

static std::string travel(const Point2d& p) {
    return
        "G0 Z" + gf(Z_HOP) + " F" + std::to_string((int)TRAVEL) + "\n"
      + "G0 X" + gf(p.x) + " Y" + gf(p.y) + "\n"
      + "G0 Z" + gf(Z_CUT) + "\n";
}

static std::string move(const Point2d& p) {
    return "G1 X" + gf(p.x) + " Y" + gf(p.y) + " F" + std::to_string((int)FEED) + "\n";
}

static std::string segs_to_gcode(const Segments& segs) {
    std::string out;
    for (const auto& seg : segs) {
        if (seg.size() < 2) continue;
        out += travel(seg[0]);
        for (size_t i = 1; i < seg.size(); ++i)
            out += move(seg[i]);
    }
    return out;
}

using NamedSegs = std::vector<std::pair<std::string, Segments>>;

static std::string build_gcode(const NamedSegs& named) {
    std::string out;
    out += "; ============================================================\n";
    out += "; Exercise 1 - Multi-region fill patterns\n";
    out += "; ============================================================\n";
    out += "G21 ; millimetres\n";
    out += "G90 ; absolute positioning\n";
    out += "G28 ; home\n";
    out += "G0 Z5.000 F" + std::to_string((int)TRAVEL) + " ; safe height\n\n";

    for (const auto& [label, segs] : named) {
        out += "; ----- " + label + " -----\n";
        if (segs.empty())
            out += "; (no pattern assigned to this region)\n";
        else {
            out += segs_to_gcode(segs);
            out += "; (" + std::to_string(segs.size()) + " segments)\n";
        }
        out += "\n";
    }
    out += "G0 Z10.000 F" + std::to_string((int)TRAVEL) + " ; final lift\n";
    out += "M2 ; end of programme\n";
    return out;
}

// ============================================================================
// SECTION 7 - Region computation via ClipperLib Boolean operations
//
//  Venn decomposition of 3 shapes into 7 disjoint regions:
//
//   R1_only   = R1 \ R2 \ T
//   R2_only   = R2 \ R1 \ T
//   T_only    = T  \ R1 \ R2
//   R1_R2     = (R1 ∩ R2) \ T
//   R1_T      = (R1 ∩ T)  \ R2
//   R2_T      = (R2 ∩ T)  \ R1
//   R1_R2_T   = R1 ∩ R2 ∩ T
//
//  ClipperLib operations used:
//    poly_intersect  <-> Clipper2: Intersect(subj, clip, FillRule::NonZero)
//    poly_difference <-> Clipper2: Difference(subj, clip, FillRule::NonZero)
//    poly_union      <-> Clipper2: Union(paths, FillRule::NonZero)
// ============================================================================

struct AllRegions {
    RegionData r1_only, r2_only, t_only;
    RegionData r1_r2, r1_t, r2_t;
    RegionData r1_r2_t;
};

static AllRegions compute_regions(const Polygon& r1,
                                   const Polygon& r2,
                                   const Polygon& tri) {
    Polygons R1  = {r1};
    Polygons R2  = {r2};
    Polygons T   = {tri};

    // ── pairwise intersections ────────────────────────────────────────────
    Polygons r1_r2  = poly_intersect(R1, R2);   // R1 ∩ R2
    Polygons r1_t   = poly_intersect(R1, T);    // R1 ∩ T
    Polygons r2_t   = poly_intersect(R2, T);    // R2 ∩ T

    // ── triple intersection ───────────────────────────────────────────────
    Polygons all3   = poly_intersect(r1_r2, T); // R1 ∩ R2 ∩ T

    // ── pairwise-only (subtract the triple) ──────────────────────────────
    Polygons r1_r2_only = poly_difference(r1_r2, T);   // (R1∩R2) \ T
    Polygons r1_t_only  = poly_difference(r1_t,  R2);  // (R1∩T)  \ R2
    Polygons r2_t_only  = poly_difference(r2_t,  R1);  // (R2∩T)  \ R1

    // ── single-shape-only ─────────────────────────────────────────────────
    Polygons r1_only = poly_difference(poly_difference(R1, R2), T);
    Polygons r2_only = poly_difference(poly_difference(R2, R1), T);
    Polygons t_only  = poly_difference(poly_difference(T,  R1), R2);

    // ── Build RegionData objects ──────────────────────────────────────────
    // With Clipper2: the Boolean ops already removed the holes, so
    //   make_region_data() suffices.
    // With fallback:  poly_difference returns the outer unchanged, so we
    //   must pass the hole polygons to make_diff_data() for correct
    //   point-membership testing during pattern clipping.

    AllRegions out;

#ifdef USE_CLIPPER2
    out.r1_only  = make_region_data(r1_only);
    out.r2_only  = make_region_data(r2_only);
    out.t_only   = make_region_data(t_only);
    out.r1_r2    = make_region_data(r1_r2_only);
    out.r1_t     = make_region_data(r1_t_only);
    out.r2_t     = make_region_data(r2_t_only);
    out.r1_r2_t  = make_region_data(all3);
#else
    // Fallback: encode the exclusion predicate in each RegionData
    out.r1_only  = make_diff_data(R1,    Polygons{r2, tri});
    out.r2_only  = make_diff_data(R2,    Polygons{r1, tri});
    out.t_only   = make_diff_data(T,     Polygons{r1, r2});
    out.r1_r2    = make_diff_data(r1_r2, T);
    out.r1_t     = make_diff_data(r1_t,  R2);
    out.r2_t     = make_diff_data(r2_t,  R1);
    out.r1_r2_t  = make_region_data(all3.empty() ? r1_r2 : all3);
    // When all3 is empty (no exact clipper result), use intersection of
    // membership predicates as a robust fallback
    if (all3.empty()) {
        out.r1_r2_t.inside = [r1,r2,tri](double px, double py) {
            return point_in_polygon(px,py,r1) &&
                   point_in_polygon(px,py,r2) &&
                   point_in_polygon(px,py,tri);
        };
        out.r1_r2_t.all_boundary = r1_r2;
        for (const auto& p : T)   out.r1_r2_t.all_boundary.push_back(p);
        for (const auto& p : R2)  out.r1_r2_t.all_boundary.push_back(p);
    }
#endif
    return out;
}

// ============================================================================
// SECTION 8 - Main
// ============================================================================

int main() {
#ifdef USE_CLIPPER2
    std::cout << "[clipper] Compiled with Clipper2 - using native ClipperLib.\n";
#else
    std::cout << "[clipper] Compiled WITHOUT Clipper2 - using pure-C++ fallback.\n";
    std::cout << "          To use Clipper2: compile with -DUSE_CLIPPER2\n\n";
#endif

    // ── Input geometry ────────────────────────────────────────────────────
    Polygon rect1    = {{5,12},    {53,12},     {53,24},   {5,24}};
    Polygon rect2    = {{16,29},   {40.213,-9}, {54.483,-1},{29,37}};
    Polygon triangle = {{8,4},     {43,4},      {27,21}};

    const double SPACING = 1.5;  // mm - line / cell spacing

    // ── Compute disjoint regions ──────────────────────────────────────────
    std::cout << "- Computing Boolean regions ...\n";
    AllRegions reg = compute_regions(rect1, rect2, triangle);

    auto count_polys = [](const RegionData& rd) {
        return rd.polys.size();
    };
    std::cout << "  R1_only  : " << count_polys(reg.r1_only)  << " polygon(s)\n";
    std::cout << "  R2_only  : " << count_polys(reg.r2_only)  << " polygon(s)\n";
    std::cout << "  T_only   : " << count_polys(reg.t_only)   << " polygon(s)\n";
    std::cout << "  R1_R2    : " << count_polys(reg.r1_r2)    << " polygon(s)\n";
    std::cout << "  R1_T     : " << count_polys(reg.r1_t)     << " polygon(s)\n";
    std::cout << "  R2_T     : " << count_polys(reg.r2_t)     << " polygon(s)\n";
    std::cout << "  R1_R2_T  : " << count_polys(reg.r1_r2_t)  << " polygon(s)\n";

    // ── Generate fill patterns ────────────────────────────────────────────
    //
    //   Region            Pattern
    //   ──────────────────────────────────────────────────────
    //   R1 only           Rectilinear   0 deg  (horizontal)
    //   R2 only           Honeycomb
    //   T  only           Spiral
    //   R1 ∩ R2 (not T)   Rectilinear  90 deg  (vertical)
    //   R1 ∩ T  (not R2)  Rectilinear 120 deg
    //   R2 ∩ T  (not R1)  (no pattern)
    //   R1 ∩ R2 ∩ T       Rectilinear  45 deg
    //
    std::cout << "\n- Generating fill patterns ...\n";

    NamedSegs named = {
        {"R1_only__Rectilinear_0deg",
              gen_rectilinear(reg.r1_only,   0.0,  SPACING)},
        {"R2_only__Honeycomb",
              gen_honeycomb(  reg.r2_only,         SPACING)},
        {"T_only__Spiral",
              gen_spiral(     reg.t_only,          SPACING)},
        {"R1_R2__Rectilinear_90deg",
              gen_rectilinear(reg.r1_r2,    90.0,  SPACING)},
        {"R1_T__Rectilinear_120deg",
              gen_rectilinear(reg.r1_t,    120.0,  SPACING)},
        {"R2_T__No_pattern",
              {}},
        {"R1_R2_T__Rectilinear_45deg",
              gen_rectilinear(reg.r1_r2_t,  45.0,  SPACING)},
    };

    size_t total = 0;
    for (const auto& [label, segs] : named) {
        std::cout << "  " << std::left;
        // pad label
        std::string lbl = label;
        while (lbl.size() < 42) lbl += ' ';
        std::cout << lbl << ": " << segs.size() << " segments\n";
        total += segs.size();
    }

    // ── Write G-code ──────────────────────────────────────────────────────
    std::cout << "\n- Writing G-code ...\n";
    std::string gcode = build_gcode(named);

    const std::string out_path = "exercise1_patterns.gcode";
    std::ofstream ofs(out_path);
    if (!ofs) {
        std::cerr << "ERROR: cannot open " << out_path << " for writing\n";
        return 1;
    }
    ofs << gcode;
    ofs.close();

    std::cout << "  Written  -> " << out_path << "\n";
    std::cout << "  Total fill segments: " << total << "\n";
    std::cout << "\nDone.\n";
    return 0;
}
