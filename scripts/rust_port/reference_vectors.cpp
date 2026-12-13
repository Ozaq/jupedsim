// SPDX-License-Identifier: LGPL-3.0-or-later

/// Writes test vectors of the C++ core's primitives. The Rust test `reference_vectors` of the
/// `simulator` crate computes the same and compares every bit.
///
/// Built and run by reference_vectors.sh. One case per line, fields separated by a space: name,
/// inputs, results. Doubles are written as the 16 hex digits of their bits. Rings and lists are
/// preceded by their length. A text is always the last field.

#include "aabb.hpp"
#include "cfg_cgal.hpp"
#include "ellipse.hpp"
#include "geometric_functions.hpp"
#include "kernel.hpp"
#include "line_segment.hpp"
#include "mathematics.hpp"
#include "operational_models/agent_rng.hpp"
#include "polygon.hpp"

#include <boost/random/uniform_int_distribution.hpp>
#include <boost/random/uniform_real_distribution.hpp>
#include <fmt/format.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <complex>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <iterator>
#include <limits>
#include <random>
#include <string>
#include <variant>
#include <vector>

namespace
{
std::mt19937_64 random_bits{20240607};

std::size_t pick(std::size_t count)
{
    return random_bits() % count;
}

double uniform(double low, double high)
{
    return low + (high - low) * (static_cast<double>(random_bits() >> 11U) * 0x1p-53);
}

/// Coordinates and other numbers. Each case is drawn from one family, so that points coincide,
/// line up or differ by few bits often enough.
enum class Family { Grid, Metres, AlmostGrid, Large, Tiny, Extreme, Count };

Family any_family()
{
    return static_cast<Family>(pick(static_cast<std::size_t>(Family::Count)));
}

Family usual_family()
{
    return static_cast<Family>(pick(static_cast<std::size_t>(Family::Tiny)));
}

double number(Family family)
{
    const double grid = static_cast<double>(pick(9)) - 4.0;
    switch(family) {
        case Family::Grid:
            return grid;
        case Family::Metres:
            return uniform(-100, 100);
        case Family::AlmostGrid: {
            // Off by a few units in the last place, on a grid that is not exact in binary.
            double value = grid * 0.1;
            for(auto steps = pick(3); steps > 0; --steps) {
                value = std::nextafter(value, pick(2) == 0 ? -10.0 : 10.0);
            }
            return value;
        }
        case Family::Large:
            return uniform(-1e5, 1e5);
        case Family::Tiny:
            return uniform(-1, 1) * std::pow(10.0, -static_cast<double>(pick(20)));
        case Family::Extreme: {
            constexpr std::array special{
                0.0,
                -0.0,
                1.0,
                -1.0,
                1e-200,
                -1e-200,
                1e-160,
                1e-155,
                5e-324,
                1e160,
                -1e160,
                1e200,
                1e300,
                -1e300};
            return special[pick(special.size())];
        }
        case Family::Count:
            break;
    }
    return 0;
}

Point point(Family family)
{
    const double x = number(family);
    return {x, number(family)};
}

/// A new point or one that lies on the line through @p a and @p b, up to rounding.
Point related_point(Point a, Point b, Family family)
{
    switch(pick(8)) {
        case 0:
            return a;
        case 1:
            return b;
        case 2:
            return midpoint(a, b);
        case 3: {
            constexpr std::array factors{-1.0, 0.1, 0.25, 0.75, 2.0, 3.0};
            return a + (b - a) * factors[pick(factors.size())];
        }
        default:
            return point(family);
    }
}

Vector vector(Family family)
{
    const double x = number(family);
    return {x, number(family)};
}

/// One output line.
class Line
{
    std::string _text;

public:
    explicit Line(const char* name) : _text(name) {}
    Line(const Line& other) = delete;
    Line& operator=(const Line& other) = delete;
    ~Line() { fmt::print("{}\n", _text); }

    Line& operator<<(double value)
    {
        // The bits of a NaN say nothing.
        const double canonical =
            std::isnan(value) ? std::numeric_limits<double>::quiet_NaN() : value;
        _text += fmt::format(" {:016x}", std::bit_cast<std::uint64_t>(canonical));
        return *this;
    }
    template <std::integral Integer>
    Line& operator<<(Integer value)
    {
        // Booleans as 0 and 1.
        _text += fmt::format(" {}", +value);
        return *this;
    }
    Line& operator<<(const Vector& v) { return *this << v.x() << v.y(); }
    Line& operator<<(const Point& p) { return *this << p.x() << p.y(); }
    Line& operator<<(const LineSegment& l) { return *this << l.p1 << l.p2; }
    Line& operator<<(const epick::Point3D& p) { return *this << p.x() << p.y() << p.z(); }
    Line& operator<<(const std::string& text)
    {
        _text += " " + text;
        return *this;
    }
};

void kernel(Family family)
{
    const auto a = vector(family);
    const auto b = vector(family);
    const double f = number(family);
    const auto [norm, direction] = a.norm_and_normalized();
    Line{"vector"} << a << b << f << a + b << a - b << -a << a * f << a / f << a.guarded_division(f)
                   << norm << direction << a.normalized() << a.norm() << a.norm_square()
                   << a.scalar_product(b) << a.cross_product(b) << a.rotate(b.x(), b.y())
                   << a.rotate90_deg() << a.is_zero_length() << a.is_unit_length();

    const auto p = point(family);
    const auto q = point(family);
    const double angle = uniform(-4, 4);
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    Line{"point"} << p << q << a << c << s << p - q << p + a << p - a << midpoint(p, q)
                  << distance(p, q) << distance_squared(p, q) << (p < q)
                  << p.transform_to_ellipse_coordinates(q, c, s)
                  << a.transform_to_cartesian_coordinates(p, c, s);
}

void line_segment(Family family)
{
    LineSegment segment{point(family), point(family)};
    if(pick(4) == 0) {
        // Parallel to an axis.
        segment.p2 = pick(2) == 0 ? Point{segment.p1.x(), segment.p2.y()} :
                                    Point{segment.p2.x(), segment.p1.y()};
    }
    const auto p = related_point(segment.p1, segment.p2, family);
    const auto v = vector(family);
    Line{"segment"} << segment << p << v << segment.normal_vec() << segment.normal_comp(v)
                    << segment.shortest_point(p) << segment.dist_to(p) << segment.length_square();

    const LineSegment other{
        related_point(segment.p1, segment.p2, family),
        related_point(segment.p1, segment.p2, family)};
    Line{"intersects"} << segment << other << intersects(segment, other);

    const auto turn = CGAL::orientation(segment.p1.cgal(), segment.p2.cgal(), p.cgal());
    Line{"orientation"} << segment << p << static_cast<int>(turn);

    const AABB box(point(family), point(family));
    Line{"aabb"} << box.bottom_left() << box.top_right() << segment << p << box.inside(p)
                 << box.intersects(segment);
}

void points_in_space(Family family)
{
    std::array<epick::Point3D, 4> points{};
    for(auto& p : points) {
        const double x = number(family);
        const double y = number(family);
        // Often on one level, in one plane or on one line.
        const std::array levels{0.0, number(family), x + y, x};
        p = {x, pick(3) == 0 ? x : y, levels[pick(levels.size())]};
    }
    auto& [p, q, r, s] = points;
    if(pick(6) == 0) {
        r = CGAL::midpoint(p, q);
    }
    if(pick(6) == 0) {
        s = p + (q - p) + (r - p);
    }
    Line{"space"} << p << q << r << s << CGAL::coplanar(p, q, r, s) << CGAL::collinear(p, q, r);
}

void ellipse(Family family)
{
    Ellipse e1{};
    Ellipse e2{};
    if(pick(2) == 0) {
        e1 = {uniform(0, 2), uniform(0, 1), uniform(0, 1), uniform(0, 1)};
        e2 = {uniform(0, 2), uniform(0, 1), uniform(0, 1), uniform(0, 1)};
    }
    const auto c1 = point(family);
    const auto c2 = pick(8) == 0 ? c1 : point(family);
    const auto o1 = vector(family).normalized();
    const auto o2 = vector(family).normalized();
    const double scale1 = uniform(0, 1);
    const double scale2 = uniform(0, 1);
    const double speed1 = uniform(0, 3);
    const double speed2 = uniform(0, 3);
    Line{"ellipse"} << e1.av << e1.amin << e1.bmax << e1.bmin << e2.av << e2.amin << e2.bmax
                    << e2.bmin << c1 << c2 << o1 << o2 << scale1 << scale2 << speed1 << speed2
                    << e1.get_ea(speed1) << e1.get_eb(scale1)
                    << e1.point_on_ellipse(c2 - c1, scale1, c1, speed1, o1)
                    << e1.effective_distance_to_ellipse(
                           e2, c1, c2, scale1, scale2, speed1, speed2, o1, o2);
}

void mathematics(Family family)
{
    const double a = number(family);
    const double b = number(family);
    const double c = number(family);
    const auto root = c_cbrt({a, b});
    Line{"math"} << a << b << c << almost_equal(a, b, 1e-6) << sign(a) << sigmoid(a, b, c)
                 << root.real() << root.imag() << std::min(a, b) << std::max(a, b)
                 << std::clamp(c, std::min(a, b), std::max(a, b));

    const double x1 = number(usual_family());
    const double x2 = x1 + uniform(0.1, 3);
    const double t = std::clamp(uniform(x1, x2), x1, x2);
    const std::array v{number(family), number(family), number(family), number(family)};
    Line{"hermite"} << t << x1 << x2 << v[0] << v[1] << v[2] << v[3]
                    << hermite_interp(t, x1, x2, v[0], v[1], v[2], v[3]);

    const auto target = vector(family);
    const auto e0 = vector(family);
    const double dt = uniform(0, 0.1);
    const int delay = static_cast<int>(pick(100));
    Line{"mollify"} << target << dt << delay << e0 << mollify_e0(target, dt, delay, e0);
}

/// A ring around a centre with random radii: star-shaped, so simple unless the radii are large.
std::vector<Point> star(Family family)
{
    const auto centre = point(family);
    const std::size_t count = 3 + pick(7);
    const double radius = std::pow(10.0, static_cast<double>(pick(5)) - 2);
    const double sense = pick(2) == 0 ? 1 : -1;
    const double spread = pick(2) == 0 ? 0 : 0.8;
    std::vector<Point> ring{};
    for(std::size_t i = 0; i < count; ++i) {
        const double angle =
            sense * 2 * 3.14159 * static_cast<double>(i) / static_cast<double>(count);
        const double r = radius * (1 - uniform(0, spread));
        ring.push_back(centre + Vector{std::cos(angle), std::sin(angle)} * r);
    }
    return ring;
}

void polygon(Family family)
{
    auto ring = star(usual_family());
    if(pick(3) == 0) {
        ring.clear();
        for(auto count = pick(7); count > 0; --count) {
            ring.push_back(point(family));
        }
    }
    if(pick(4) == 0 && !ring.empty()) {
        ring.push_back(ring.front());
    }
    Line line{"polygon"};
    line << ring.size();
    for(const auto& p : ring) {
        line << p;
    }
    try {
        const Polygon polygon{ring};
        const epick::Poly corners = polygon;
        std::vector<Point> queries{polygon.centroid()};
        const auto& first = ring[0];
        queries.push_back(first);
        queries.push_back(midpoint(first, ring[1]));
        for(int i = 0; i < 4; ++i) {
            const auto& near = ring[pick(ring.size())];
            queries.push_back(
                near + (queries.front() - near) * uniform(-0.5, 1.5) +
                (ring[pick(ring.size())] - near) * uniform(-0.5, 0.5));
        }
        // On the height or above a corner.
        queries.emplace_back(queries.front().x(), first.y());
        queries.emplace_back(first.x(), queries.front().y());
        line << queries.size();
        for(const auto& q : queries) {
            line << q;
        }
        for(const auto& q : queries) {
            line << polygon.is_inside(q);
        }
        const auto [centre, radius] = polygon.containing_circle();
        line << polygon.is_convex() << polygon.centroid() << centre << radius
             << as_wkt(epick::PolyWithHoles{corners});
    } catch(const std::exception& e) {
        line << 0 << std::string{e.what()};
    }
}

void random_numbers()
{
    constexpr std::array<std::uint64_t, 6> seeds{
        0, 1, 42, 0xFFFFFFFF00000000ULL, 0xFFFFFFFFULL, 0xFFFFFFFFFFFFFFFFULL};
    const auto seed = pick(2) == 0 ? seeds[pick(seeds.size())] : random_bits();
    AgentRngSeeder seeder{seed};
    seeder.next();
    auto rng = seeder.next();
    Line line{"rng"};
    line << seed;
    for(int i = 0; i < 4; ++i) {
        line << rng();
    }
    const double low = uniform(-10, 10);
    const double high = low + uniform(0, 10);
    const int first = static_cast<int>(pick(100)) - 50;
    const std::array<int, 5> ranges{0, 1, 2, static_cast<int>(pick(1000)), 2'000'000'000};
    const int last = first + ranges[pick(ranges.size())];
    line << low << high << first << last;
    boost::random::uniform_real_distribution<double> real(low, high);
    boost::random::uniform_int_distribution<int> integer(first, last);
    for(int i = 0; i < 4; ++i) {
        line << real(rng) << integer(rng);
    }
}

void text()
{
    double value = std::bit_cast<double>(random_bits());
    switch(pick(6)) {
        case 0:
            value = number(any_family());
            break;
        case 1:
            value = std::round(uniform(-1, 1) * 1e6) / 1e3;
            break;
        case 2:
            value = std::pow(10.0, static_cast<double>(pick(60)) - 30);
            break;
        case 3:
            value = uniform(0, 10) * std::pow(10.0, static_cast<double>(pick(24)) - 6);
            break;
        case 4:
            value = std::round(uniform(0, 10) * std::pow(10.0, static_cast<double>(pick(18))));
            break;
        default:
            break;
    }
    if(!std::isnan(value)) {
        Line{"fmt"} << value << fmt::format("{}", value);
        Line{"fixed"} << value << fmt::format("{:f}", value);
    }
}

/// Triangles between the points of a bent grid, some left out and all in random order and
/// rotation, so that borders of all kinds occur. Some are given with the wrong winding.
void mesh()
{
    const std::size_t width = 2 + pick(4);
    const std::size_t height = 2 + pick(4);
    epick::Mesh mesh{};
    Line line{"mesh"};
    line << width * height;
    for(std::size_t i = 0; i < width * height; ++i) {
        const double x = static_cast<double>(i % width) + uniform(-0.3, 0.3);
        const double y = static_cast<double>(i / width) + uniform(-0.3, 0.3);
        const epick::Point3D p{x, y, uniform(-0.2, 0.2) + x};
        mesh.add_vertex(p);
        line << p;
    }

    std::vector<std::array<std::size_t, 3>> triangles{};
    for(std::size_t row = 0; row + 1 < height; ++row) {
        for(std::size_t column = 0; column + 1 < width; ++column) {
            const std::size_t a = row * width + column;
            const std::size_t c = a + width;
            triangles.push_back({a, a + 1, c + 1});
            triangles.push_back({a, c + 1, c});
        }
    }
    for(std::size_t i = triangles.size() - 1; i > 0; --i) {
        std::swap(triangles[i], triangles[pick(i + 1)]);
    }
    triangles.resize(triangles.size() - pick(triangles.size()));
    for(auto& triangle : triangles) {
        std::rotate(triangle.begin(), triangle.begin() + pick(3), triangle.end());
        if(pick(16) == 0) {
            std::swap(triangle[0], triangle[1]);
        }
    }
    line << triangles.size();
    for(const auto& [a, b, c] : triangles) {
        using Vertex = epick::Mesh::Vertex_index;
        const auto index = [](std::size_t v) { return Vertex(static_cast<std::uint32_t>(v)); };
        const auto face = mesh.add_face(index(a), index(b), index(c));
        line << a << b << c << (face != epick::Mesh::null_face());
    }

    constexpr auto none = [](auto index) {
        return index.idx() == std::numeric_limits<std::uint32_t>::max() ?
                   -1 :
                   static_cast<int>(index.idx());
    };
    line << mesh.number_of_faces();
    for(const auto f : mesh.faces()) {
        line << none(f);
        for(const auto v : CGAL::vertices_around_face(mesh.halfedge(f), mesh)) {
            line << none(v);
        }
        for(const auto h : CGAL::halfedges_around_face(mesh.halfedge(f), mesh)) {
            line << none(h);
        }
    }
    line << mesh.number_of_edges();
    for(const auto e : mesh.edges()) {
        line << none(e);
        for(const unsigned side : {0U, 1U}) {
            const auto h = mesh.halfedge(e, side);
            line << none(h) << none(mesh.source(h)) << none(mesh.target(h)) << none(mesh.face(h))
                 << none(mesh.next(h)) << none(mesh.prev(h)) << none(mesh.opposite(h));
        }
        line << mesh.is_border(e);
    }
    for(const auto v : mesh.vertices()) {
        const auto start = mesh.halfedge(v);
        line << none(v) << none(start);
        if(start == epick::Mesh::null_halfedge()) {
            continue;
        }
        const auto faces = CGAL::faces_around_target(start, mesh);
        line << std::distance(faces.begin(), faces.end());
        for(const auto f : faces) {
            line << none(f);
        }
    }

    const epick::AABBTree tree(mesh.faces().begin(), mesh.faces().end(), mesh);
    constexpr int queries = 6;
    line << queries;
    for(int query = 0; query < queries; ++query) {
        // Inside, on a vertex or beside the mesh.
        auto p = epick::Point3D{uniform(-1, 5), uniform(-1, 5), uniform(-2, 7)};
        if(query % 3 == 0) {
            const auto v = mesh.point(
                epick::Mesh::Vertex_index(static_cast<std::uint32_t>(pick(width * height))));
            p = {v.x(), v.y(), v.z() + (pick(2) == 0 ? 0 : 1e-9)};
        }
        line << p;
        const auto hit = tree.first_intersection(epick::Ray3D{p, epick::Direction3D(0, 0, -1)});
        line << hit.has_value();
        if(hit) {
            line << none(hit->second) << std::get<epick::Point3D>(hit->first);
        }
        const epick::Line3D vertical{epick::Point3D{p.x(), p.y(), 0}, epick::Direction3D(0, 0, 1)};
        std::vector<epick::AABBTree::Intersection_and_primitive_id<epick::Line3D>::Type> hits{};
        tree.all_intersections(vertical, std::back_inserter(hits));
        line << hits.size();
        for(const auto& [where, face] : hits) {
            line << none(face) << std::get<epick::Point3D>(where);
        }
    }
}
} // namespace

/// Usage: reference_vectors <number of rounds>
int main(int argc, char** argv)
{
    const int rounds = argc > 1 ? std::atoi(argv[1]) : 100;
    for(int round = 0; round < rounds; ++round) {
        for(int family = 0; family < static_cast<int>(Family::Count); ++family) {
            kernel(static_cast<Family>(family));
            line_segment(static_cast<Family>(family));
            points_in_space(static_cast<Family>(family));
            ellipse(static_cast<Family>(family));
            mathematics(static_cast<Family>(family));
            text();
        }
        polygon(any_family());
        random_numbers();
        if(round % 4 == 0) {
            mesh();
        }
    }
    return 0;
}
