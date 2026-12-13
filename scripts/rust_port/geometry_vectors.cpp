// SPDX-License-Identifier: LGPL-3.0-or-later

/// Writes test vectors of the C++ geometry. The Rust test `geometry_vectors` of the `simulator`
/// crate computes the same and compares every bit.
///
/// Built and run by geometry_vectors.sh. One command per line with its answer: "name inputs =>
/// answer". The commands of a case, which starts with "case", build on each other. Doubles are
/// written as the hex digits of their bits. Lists are preceded by their length. Long answers are
/// replaced by their hash, unless run with --full.

#include "cfg_cgal.hpp"
#include "geometry/boundary_index.hpp"
#include "geometry/geometry.hpp"
#include "geometry/geometry_builder.hpp"
#include "geometry/location.hpp"
#include "geometry/projected_boundary.hpp"
#include "geometry/segment_grid.hpp"
#include "geometry/validation.hpp"
#include "into.hpp"
#include "kernel.hpp"
#include "line_segment.hpp"
#include "polygon.hpp"
#include "simulation_error.hpp"
#include "surface_mesh_shortest_path_routing_engine.hpp"

#include <CGAL/Polygon_mesh_processing/compute_normal.h>
#include <fmt/format.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <iterator>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <random>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace
{
using Ring = GeometryBuilder::Ring;
using Mesh = epick::Mesh;

constexpr double inf = std::numeric_limits<double>::infinity();
constexpr double nan = std::numeric_limits<double>::quiet_NaN();

bool full_answers = false;

//==================================================================================================
// Random numbers
//==================================================================================================
std::mt19937_64 random_bits{};

std::size_t pick(std::size_t count)
{
    return random_bits() % count;
}

bool chance(double probability)
{
    return static_cast<double>(random_bits() >> 11U) * 0x1p-53 < probability;
}

double uniform(double low, double high)
{
    return low + (high - low) * (static_cast<double>(random_bits() >> 11U) * 0x1p-53);
}

template <typename T>
const T& any_of(const std::vector<T>& values)
{
    return values[pick(values.size())];
}

/// Some units in the last place away.
double nudged(double value)
{
    const auto steps = static_cast<int>(pick(7)) - 3;
    for(int i = 0; i < std::abs(steps); ++i) {
        value = std::nextafter(value, steps > 0 ? inf : -inf);
    }
    return value;
}

//==================================================================================================
// Output
//==================================================================================================
/// Words separated by spaces.
class Words
{
    std::string _text{};

public:
    Words& operator<<(std::string_view text)
    {
        if(!_text.empty()) {
            _text += ' ';
        }
        _text += text;
        return *this;
    }
    Words& operator<<(const char* text) { return *this << std::string_view(text); }
    Words& operator<<(double value)
    {
        const double canonical = std::isnan(value) ? nan : value;
        return *this << std::string_view(
                   fmt::format("{:x}", std::bit_cast<std::uint64_t>(canonical)));
    }
    template <std::integral Integer>
    Words& operator<<(Integer value)
    {
        return *this << std::string_view(fmt::format("{}", +value));
    }
    Words& operator<<(Point p) { return *this << p.x() << p.y(); }
    Words& operator<<(Vector v) { return *this << v.x() << v.y(); }
    Words& operator<<(const LineSegment& s) { return *this << s.p1 << s.p2; }
    Words& operator<<(const epick::Point2D& p) { return *this << p.x() << p.y(); }
    Words& operator<<(const epick::Point3D& p) { return *this << p.x() << p.y() << p.z(); }
    Words& operator<<(const epick::Poly& ring)
    {
        *this << ring.size();
        for(const auto& p : ring.vertices()) {
            *this << p;
        }
        return *this;
    }
    template <typename T>
    Words& operator<<(const std::vector<T>& values)
    {
        *this << values.size();
        for(const auto& value : values) {
            *this << value;
        }
        return *this;
    }
    const std::string& text() const { return _text; }
};

std::string describe(const std::exception& error)
{
    std::string_view kind = "External";
    if(dynamic_cast<const NotFoundError*>(&error) != nullptr) {
        kind = "NotFound";
    } else if(dynamic_cast<const InvalidValueError*>(&error) != nullptr) {
        kind = "InvalidValue";
    } else if(dynamic_cast<const InvalidTypeError*>(&error) != nullptr) {
        kind = "InvalidType";
    } else if(dynamic_cast<const SimulationError*>(&error) != nullptr) {
        kind = "Simulation";
    } else if(dynamic_cast<const JupedsimInternalError*>(&error) != nullptr) {
        kind = "Internal";
    }
    std::string text = fmt::format("{}: {}", kind, error.what());
    std::replace(text.begin(), text.end(), '\n', '|');
    return text;
}

/// Answers a command. The answer is what @p call writes into the given words, or its error.
/// @return whether there was none
template <typename Call>
bool answer(const Words& command, Call&& call)
{
    Words words{};
    std::string text{};
    bool succeeded = true;
    try {
        call(words);
        text = words.text();
        if(!full_answers && text.size() > 100) {
            std::uint64_t hash = 0xcbf29ce484222325;
            for(const char c : text) {
                hash = (hash ^ static_cast<unsigned char>(c)) * 0x100000001b3;
            }
            text = fmt::format("#{:x}", hash);
        }
    } catch(const std::exception& error) {
        text = describe(error);
        succeeded = false;
    }
    fmt::print("{} => {}\n", command.text(), text);
    std::fflush(stdout);
    return succeeded;
}

/// As answer(), in a process of its own: it may crash or not come back.
template <typename Call>
void answer_guarded(const Words& command, Call&& call)
{
    if(const auto child = fork(); child == 0) {
        alarm(1);
        answer(command, call);
        std::_Exit(0);
    } else {
        int status = 0;
        waitpid(child, &status, 0);
        if(WIFSIGNALED(status)) {
            const bool hangs = WTERMSIG(status) == SIGALRM;
            fmt::print("{} => {}\n", command.text(), hangs ? "!hang" : "!crash");
            std::fflush(stdout);
        }
    }
}

//==================================================================================================
// Places and shapes
//==================================================================================================
/// Where a case lies in the plane: shapes are made around the origin and moved by this.
struct Placement {
    double scale{1};
    double c{1};
    double s{0};
    Vector offset{0, 0};

    Point operator()(double x, double y) const
    {
        return Point{0, 0} + Vector{x * scale, y * scale}.rotate(c, s) + offset;
    }
    Ring operator()(std::vector<std::array<double, 2>> corners) const
    {
        Ring ring{};
        for(const auto& [x, y] : corners) {
            ring.push_back((*this)(x, y));
        }
        return ring;
    }
};

Placement any_placement()
{
    Placement placement{};
    if(chance(0.3)) {
        placement.scale = std::vector{0.1, 0.3, 4.0}[pick(3)];
    }
    if(chance(0.4)) {
        const double angle = uniform(-4, 4);
        placement.c = std::cos(angle);
        placement.s = std::sin(angle);
    }
    if(chance(0.3)) {
        placement.offset = {uniform(-100, 100), uniform(-100, 100)};
    } else if(chance(0.15)) {
        placement.offset = {uniform(-9e4, 9e4), uniform(-9e4, 9e4)};
    }
    return placement;
}

/// Counterclockwise.
Ring rectangle(Point a, Vector along, Vector deep)
{
    return {a, a + along, a + along + deep, a + deep};
}

Ring star(const Placement& place, double x, double y, double low, double high)
{
    std::vector<std::array<double, 2>> corners{};
    const std::size_t n = 3 + pick(8);
    const double start = uniform(0, 6);
    for(std::size_t i = 0; i < n; ++i) {
        const double angle =
            start + 2 * std::numbers::pi * (static_cast<double>(i) + uniform(0, 0.6)) / n;
        const double r = uniform(low, high);
        corners.push_back({x + r * std::cos(angle), y + r * std::sin(angle)});
    }
    return place(std::move(corners));
}

/// A floor with a straight side below and steps above, all on a grid: full of collinear corners.
Ring skyline(const Placement& place)
{
    std::vector<std::array<double, 2>> corners{{0, 0}};
    const int columns = 2 + static_cast<int>(pick(6));
    if(chance(0.5)) {
        corners.push_back({2.0, 0});
    }
    corners.push_back({2.0 * columns, 0});
    for(int i = columns; i > 0; --i) {
        const double top = 3.0 + static_cast<double>(pick(4));
        corners.push_back({2.0 * i, top});
        corners.push_back({2.0 * (i - 1), top});
    }
    Ring ring{};
    for(const Point p : place(std::move(corners))) {
        if(ring.empty() || !(ring.back() == p)) {
            ring.push_back(p);
        }
    }
    return ring;
}

/// What can be wrong with a ring.
void spoil(Ring& ring)
{
    const std::size_t i = pick(ring.size());
    const std::size_t next = (i + 1) % ring.size();
    switch(pick(9)) {
        case 0:
            std::swap(ring[i], ring[next]);
            break;
        case 1:
            ring.push_back(ring.front());
            break;
        case 2:
            ring.insert(ring.begin() + static_cast<std::ptrdiff_t>(i), ring[i]);
            break;
        case 3:
            ring.resize(pick(3));
            break;
        case 4:
            ring[i] = std::vector<Point>{{nan, 1}, {1, inf}, {1e6, 1}, {-1e155, 1}}[pick(4)];
            break;
        case 5:
            ring[i] = midpoint(ring[next], ring[(next + 1) % ring.size()]);
            break;
        case 6:
            ring[i] = ring[next] + (ring[i] - ring[next]) * uniform(0, 0.02);
            break;
        case 7:
            ring[i] = ring[(i + 2) % ring.size()];
            break;
        default:
            for(auto& p : ring) {
                p = Point{0, 0} + (p - Point{0, 0}) * 1e-3;
            }
    }
}

//==================================================================================================
// Geometries made by the builder
//==================================================================================================
struct Floor {
    std::size_t id;
    GeometryBuilder::Polygon polygon;
    double height;
};

struct Recorder {
    GeometryBuilder builder{};
    std::vector<Floor> floors{};

    /// Writes and adds a region.
    bool add(GeometryBuilder::Polygon polygon, double height, const std::string& name = "")
    {
        Words command{};
        command << "region" << height << polygon.boundary << polygon.holes;
        command << fmt::format("'{}'", name);
        return answer(command, [&](Words& words) {
            const auto id = builder.add_region(polygon, height, name);
            floors.push_back({id, std::move(polygon), height});
            words << id;
        });
    }

    bool connect(
        std::size_t a,
        const LineSegment& from,
        std::size_t b,
        const LineSegment& to,
        const std::string& name = "")
    {
        Words command{};
        command << "connect" << a << from << b << to << fmt::format("'{}'", name);
        return answer(
            command, [&](Words& words) { words << builder.connect_regions(a, from, b, to, name); });
    }

    std::unique_ptr<Geometry> build()
    {
        std::unique_ptr<Geometry> geometry{};
        answer(Words{} << "build", [&](Words& words) {
            geometry = builder.build();
            words << geometry->region_count();
        });
        return geometry;
    }
};

const Ring& any_ring(const GeometryBuilder::Polygon& polygon, bool& is_hole)
{
    is_hole = !polygon.holes.empty() && chance(0.4);
    return is_hole ? any_of(polygon.holes) : polygon.boundary;
}

double signed_area(const Ring& ring)
{
    double area = 0;
    for(std::size_t i = 0; i < ring.size(); ++i) {
        area += (ring[i] - ring[0]).cross_product(ring[(i + 1) % ring.size()] - ring[0]);
    }
    return area;
}

LineSegment any_direction(const LineSegment& edge)
{
    return chance(0.5) ? edge : LineSegment{edge.p2, edge.p1};
}

/// Floors joined by connectors, one after the other.
std::unique_ptr<Geometry> chain_of_floors()
{
    const Placement place = any_placement();
    const double defect = chance(0.3) ? 0.3 : 0.0;
    Recorder recorder{};

    GeometryBuilder::Polygon ground{};
    const std::size_t shape = pick(4);
    if(shape == 0) {
        ground.boundary = skyline(place);
        if(chance(0.5)) {
            ground.holes.push_back(place({{1, 1}, {1.5, 1}, {1.5, 2}, {1, 2}}));
        }
    } else if(shape == 1) {
        ground.boundary = star(place, 0, 0, 4, 12);
        if(chance(0.5)) {
            ground.holes.push_back(star(place, 0, 0, 0.5, 2));
        }
    } else {
        ground.boundary = place({{0, 0}, {20, 0}, {20, 12}, {0, 12}});
        for(std::size_t i = pick(5); i > 0; --i) {
            const double x = chance(0.5) ? uniform(2, 18) : 2.0 * static_cast<double>(1 + pick(8));
            const double y = chance(0.5) ? uniform(2, 10) : 2.0 * static_cast<double>(1 + pick(4));
            ground.holes.push_back(
                chance(0.5) ? star(place, x, y, 0.3, 1.9) :
                              place({{x, y}, {x + 1, y}, {x + 1, y + 1}, {x, y + 1}}));
        }
    }
    if(chance(defect)) {
        auto& ring = ground.holes.empty() ? ground.boundary : ground.holes.front();
        spoil(ring);
    }
    for(auto* ring : {&ground.boundary}) {
        if(chance(0.5)) {
            std::reverse(ring->begin(), ring->end());
        }
    }
    const double ground_height = chance(0.7) ? 0.0 : uniform(-5, 5);
    recorder.add(ground, ground_height, "ground");

    for(std::size_t i = pick(6); i > 0 && !recorder.floors.empty(); --i) {
        const Floor from = any_of(recorder.floors);
        bool is_hole = false;
        const Ring& ring = any_ring(from.polygon, is_hole);
        const std::size_t index = pick(ring.size());
        LineSegment edge{ring[index], ring[(index + 1) % ring.size()]};
        // With the floor to its left.
        if((signed_area(ring) > 0) == is_hole) {
            edge = {edge.p2, edge.p1};
        }
        const Vector along = edge.p2 - edge.p1;
        const Vector out = -along.normalized().rotate90_deg() * place.scale;
        const double depth = chance(0.5) ? static_cast<double>(1 + pick(5)) : uniform(0.1, 6);
        const std::vector<double> climbs{0, 0.2, 1, 3, -3, uniform(-4, 4)};
        const double height = from.height + any_of(climbs);

        // The new floor begins at the edge q, p.
        const Point p = edge.p1 + out * depth;
        const Point q = edge.p2 + out * depth;
        GeometryBuilder::Polygon next{};
        const double size = is_hole ? uniform(0.1, 1) : uniform(1, 10);
        switch(pick(4)) {
            case 0: // a trapezoid
                next.boundary = {p, p + out * size - along * 0.5, q + out * size + along * 0.5, q};
                break;
            case 1: // turning back over the floor it comes from
                next.boundary = {
                    p,
                    p - along * 1.5,
                    p - along * 1.5 - out * (depth + size),
                    p - along * 2.5 - out * (depth + size),
                    p - along * 2.5 + out * 2,
                    q + out * 2,
                    q};
                break;
            default:
                next.boundary = rectangle(p, out * size, along);
        }
        if(chance(0.3)) {
            const Point middle = midpoint(p, q) + out * (size / 2);
            next.holes.push_back(rectangle(middle, out * (size / 8), along * 0.2));
        }
        if(chance(defect)) {
            spoil(chance(0.5) || next.holes.empty() ? next.boundary : next.holes.front());
        }
        if(chance(0.5)) {
            std::reverse(next.boundary.begin(), next.boundary.end());
        }
        const std::string name =
            chance(0.2) ? std::vector<std::string>{"ground", "a", "b"}[pick(3)] : "";
        if(!recorder.add(next, height, name)) {
            continue;
        }
        std::size_t to = recorder.floors.back().id;
        LineSegment to_edge{q, p};
        if(chance(defect)) {
            switch(pick(4)) {
                case 0:
                    to = pick(8);
                    break;
                case 1:
                    to_edge.p1 = nudged(to_edge.p1.x()) == 0 ? Point{1, 1} : to_edge.p2;
                    break;
                case 2:
                    to_edge = {p, p + out * size};
                    break;
                default:
                    edge.p1 = Point{nudged(edge.p1.x()), nudged(edge.p1.y())};
            }
        }
        const bool is_swapped = chance(0.5);
        const auto [a, a_edge, b, b_edge] = is_swapped ? std::tuple{to, to_edge, from.id, edge} :
                                                         std::tuple{from.id, edge, to, to_edge};
        recorder.connect(
            a, any_direction(a_edge), b, any_direction(b_edge), chance(0.1) ? "a" : "");
    }
    return recorder.build();
}

/// Storeys over the same footprint, joined by ramps through their openings.
std::unique_ptr<Geometry> tower()
{
    const Placement place = any_placement();
    Recorder recorder{};
    const double storey = any_of(std::vector<double>{1.5, 3, 2.7, 1.2, 4});
    const bool is_mirrored = chance(0.5);
    GeometryBuilder::Polygon floor{
        chance(0.5) ? place({{0, 0}, {20, 0}, {20, 10}, {0, 10}}) :
                      place({{-1, 0}, {7, -2}, {20, 0}, {23, 5}, {20, 10}, {0, 11}}),
        {place({{6, 4}, {14, 4}, {14, 6}, {6, 6}})}};
    if(chance(0.5)) {
        floor.holes.push_back(place({{2, 2}, {3, 2}, {3, 9}, {2, 9}}));
    }
    const std::size_t storeys = 2 + pick(4);
    for(std::size_t i = 0; i < storeys; ++i) {
        recorder.add(floor, storey * static_cast<double>(i));
    }
    for(std::size_t i = 1; i < recorder.floors.size(); ++i) {
        LineSegment foot{place(6, 4), place(6, 6)};
        LineSegment top{place(14, 4), place(14, 6)};
        if(is_mirrored) {
            std::swap(foot, top);
        }
        recorder.connect(i - 1, any_direction(foot), i, any_direction(top));
    }
    return recorder.build();
}

/// A corridor with recesses, long walls without corners and cells hit exactly.
std::unique_ptr<Geometry> corridor()
{
    const Placement place = chance(0.5) ? Placement{} : any_placement();
    const std::size_t doors = 1 + pick(12);
    const double length = 8.0 * static_cast<double>(doors + pick(30));
    const double depth = any_of(std::vector<double>{0.3, 1, 4});
    std::vector<std::array<double, 2>> corners{{0, 0}, {length, 0}, {length, 4}};
    for(std::size_t i = doors; i > 0; --i) {
        const double x = 8.0 * static_cast<double>(i) - 4;
        corners.push_back({x + 1, 4});
        corners.push_back({x + 1, 4 + depth});
        corners.push_back({x, 4 + depth});
        corners.push_back({x, 4});
    }
    corners.push_back({0, 4});
    Recorder recorder{};
    recorder.add({place(std::move(corners)), {}}, 0.0);
    return recorder.build();
}

//==================================================================================================
// Geometries made from meshes
//==================================================================================================
struct Faces {
    std::vector<epick::Point3D> points{};
    std::vector<std::vector<std::size_t>> faces{};

    std::size_t add(Point p, double z)
    {
        points.emplace_back(p.x(), p.y(), z);
        return points.size() - 1;
    }
    void add_quad(std::size_t a, std::size_t b, std::size_t c, std::size_t d)
    {
        switch(pick(3)) {
            case 0:
                faces.push_back({a, b, c});
                faces.push_back({a, c, d});
                break;
            case 1:
                faces.push_back({a, b, d});
                faces.push_back({b, c, d});
                break;
            default:
                faces.push_back({a, b, c, d});
        }
    }
};

/// Uneven ground with holes.
Faces terrain(const Placement& place)
{
    const std::size_t columns = 1 + pick(9);
    const std::size_t rows = 1 + pick(9);
    const double jitter = chance(0.5) ? 0.0 : 0.3;
    const std::size_t relief = pick(4);
    const double missing = chance(0.5) ? 0.0 : 0.15;
    Faces faces{};
    for(std::size_t j = 0; j <= rows; ++j) {
        for(std::size_t i = 0; i <= columns; ++i) {
            const double x = static_cast<double>(i) + uniform(-jitter, jitter);
            const double y = static_cast<double>(j) + uniform(-jitter, jitter);
            double z = 0;
            if(relief == 1) {
                z = uniform(-1e-5, 1e-5);
            } else if(relief == 2) {
                z = 0.6 * std::sin(x) * std::cos(0.8 * y);
            } else if(relief == 3) {
                z = uniform(0, 1.2);
            }
            faces.add(place(x, y), z * place.scale);
        }
    }
    const std::size_t step = columns + 1;
    for(std::size_t j = 0; j < rows; ++j) {
        for(std::size_t i = 0; i < columns; ++i) {
            if(!chance(missing)) {
                const std::size_t a = j * step + i;
                faces.add_quad(a, a + 1, a + step + 1, a + step);
            }
        }
    }
    return faces;
}

/// A spiral ramp: it runs over itself again and again.
Faces spiral(const Placement& place)
{
    const std::size_t steps = 2 + pick(40);
    const std::size_t rings = 1 + pick(3);
    const double per_turn = 4 + static_cast<double>(pick(9));
    const double climb = any_of(std::vector<double>{3, 2, 0.4, 1e-4});
    Faces faces{};
    for(std::size_t i = 0; i <= steps; ++i) {
        const double turns = static_cast<double>(i) / per_turn;
        const double angle = 2 * std::numbers::pi * turns;
        for(std::size_t j = 0; j <= rings; ++j) {
            const double r = 2 + static_cast<double>(j);
            faces.add(place(r * std::cos(angle), r * std::sin(angle)), climb * turns);
        }
    }
    for(std::size_t i = 0; i < steps; ++i) {
        for(std::size_t j = 0; j < rings; ++j) {
            const std::size_t a = i * (rings + 1) + j;
            faces.add_quad(a, a + 1, a + rings + 2, a + rings + 1);
        }
    }
    return faces;
}

/// Floors and flights one behind the other, some turning back over those before.
Faces folded(const Placement& place)
{
    const std::size_t strips = 1 + pick(4);
    const std::size_t flights = 1 + pick(7);
    Faces faces{};
    double x = 0;
    double z = 0;
    double direction = 1;
    for(std::size_t i = 0; i <= flights; ++i) {
        for(std::size_t j = 0; j <= strips; ++j) {
            faces.add(place(x, static_cast<double>(j)), z);
        }
        if(chance(0.3)) {
            direction = -direction;
        }
        x += direction * static_cast<double>(1 + pick(6));
        z += any_of(std::vector<double>{0, 0.5, 1, 3, 1e-5});
    }
    for(std::size_t i = 0; i < flights; ++i) {
        for(std::size_t j = 0; j < strips; ++j) {
            const std::size_t a = i * (strips + 1) + j;
            faces.add_quad(a, a + strips + 1, a + strips + 2, a + 1);
        }
    }
    return faces;
}

/// Triangles around a point, from fat to needle-like.
Faces fan(const Placement& place)
{
    const std::size_t n = 3 + pick(20);
    const double spacing = any_of(std::vector<double>{1e-3, 1e-2, 0.1});
    Faces faces{};
    faces.add(place(0, 0), 0);
    for(std::size_t i = 0; i <= n; ++i) {
        faces.add(place(10, static_cast<double>(i) * spacing), 0);
    }
    for(std::size_t i = 0; i < n; ++i) {
        faces.faces.push_back({0, i + 1, i + 2});
    }
    return faces;
}

std::unique_ptr<Geometry> from_mesh()
{
    const Placement place = any_placement();
    Faces faces{};
    switch(pick(6)) {
        case 0:
        case 1:
            faces = terrain(place);
            break;
        case 2:
        case 3:
            faces = spiral(place);
            break;
        case 4:
            faces = folded(place);
            break;
        default:
            faces = fan(place);
    }
    if(chance(0.1)) {
        auto& p = faces.points[pick(faces.points.size())];
        p = epick::Point3D{p.x(), p.y(), p.z() + uniform(-5, 5)};
    }
    if(chance(0.05)) {
        faces.points[pick(faces.points.size())] = faces.points[pick(faces.points.size())];
    }
    if(chance(0.2)) {
        for(auto& face : faces.faces) {
            std::reverse(face.begin(), face.end());
        }
    }

    Mesh mesh{};
    for(const auto& p : faces.points) {
        mesh.add_vertex(p);
    }
    for(const auto& face : faces.faces) {
        std::vector<Mesh::Vertex_index> corners{};
        for(const std::size_t v : face) {
            corners.emplace_back(static_cast<Mesh::size_type>(v));
        }
        if(mesh.add_face(corners) == Mesh::null_face()) {
            return {}; // not a mesh at all
        }
    }
    std::unique_ptr<Geometry> geometry{};
    answer(Words{} << "mesh" << faces.points << faces.faces, [&](Words& words) {
        normalise_and_validate_mesh(mesh);
        geometry = std::make_unique<Geometry>(std::move(mesh));
        words << geometry->region_count();
    });
    return geometry;
}

//==================================================================================================
// Questions
//==================================================================================================
void dump(const Geometry& geometry)
{
    const Mesh& mesh = geometry.mesh();
    answer(Words{} << "vertices", [&](Words& words) {
        for(const auto& v : geometry.vertices()) {
            words << v[0] << v[1] << v[2];
        }
    });
    answer(Words{} << "triangles", [&](Words& words) {
        for(const auto& t : geometry.triangles()) {
            words << t[0] << t[1] << t[2];
        }
    });
    answer(Words{} << "halfedges", [&](Words& words) {
        for(const auto h : mesh.halfedges()) {
            words << mesh.target(h).idx() << mesh.next(h).idx() << mesh.is_border(h);
        }
        for(const auto v : mesh.vertices()) {
            // Vertices without faces have none.
            words << (mesh.is_isolated(v) ? -1 : static_cast<int>(mesh.halfedge(v).idx()));
        }
    });
    answer(Words{} << "regions", [&](Words& words) { words << geometry.region_id_per_face(); });
    answer(Words{} << "normals", [&](Words& words) {
        for(const auto f : mesh.faces()) {
            const auto n = CGAL::Polygon_mesh_processing::compute_face_normal(f, mesh);
            words << n.x() << n.y() << n.z();
        }
    });
    for(std::size_t i = 0; i < geometry.region_count() + 1; ++i) {
        answer(Words{} << "polygon" << i, [&](Words& words) {
            const auto polygon = geometry.polygon(i);
            words << polygon.outer_boundary() << polygon.number_of_holes();
            for(const auto& hole : polygon.holes()) {
                words << hole;
            }
        });
    }
    if(const auto* graph = geometry.region_graph_2d()) {
        answer(Words{} << "seams", [&](Words& words) {
            for(const auto v : boost::make_iterator_range(boost::vertices(*graph))) {
                words << "|" << geometry.region_name(v) << (*graph)[v].outer_boundary();
                for(const auto e : boost::make_iterator_range(boost::out_edges(v, *graph))) {
                    words << boost::target(e, *graph) << (*graph)[e].ring << (*graph)[e].index;
                }
            }
        });
    }
    answer(Words{} << "split", [&](Words& words) {
        const auto split = split_into_regions(mesh);
        words << split.count << split.region;
    });
    for(const std::size_t every : {1, 2, 3, 5}) {
        answer(Words{} << "boundary" << every, [&](Words& words) {
            const auto boundary = region_boundary(
                mesh, [&](Mesh::Face_index f) { return every == 1 || f.idx() % every != 0; });
            words << is_projection_strictly_simple(mesh, boundary);
            for(const auto h : boundary) {
                words << h.idx();
            }
        });
    }
}

struct Place {
    Point xy;
    double z;
    std::size_t region;
};

/// Somewhere on the surface or close to it, with a liking for vertices and edges.
Place any_place(const Geometry& geometry)
{
    const Mesh& mesh = geometry.mesh();
    const Mesh::Face_index face{static_cast<Mesh::size_type>(pick(mesh.number_of_faces()))};
    std::array<epick::Point3D, 3> corners{};
    std::size_t i = 0;
    for(const auto v : mesh.vertices_around_face(mesh.halfedge(face))) {
        corners[i++] = mesh.point(v);
    }
    const auto [a, b, c] = corners;
    Place place{{0, 0}, 0, geometry.region_of(face)};
    const auto mix = [&](double s, double t) {
        place.xy = {
            a.x() + s * (b.x() - a.x()) + t * (c.x() - a.x()),
            a.y() + s * (b.y() - a.y()) + t * (c.y() - a.y())};
        place.z = a.z() + s * (b.z() - a.z()) + t * (c.z() - a.z());
    };
    switch(pick(6)) {
        case 0:
            mix(0, 0);
            break;
        case 1:
            mix(0.5, 0);
            break;
        case 2:
            mix(uniform(0, 1), 0);
            break;
        case 3: // beside it, as likely off the surface as not
            mix(uniform(-1, 2), uniform(-1, 2));
            break;
        default: {
            const double s = uniform(0, 1);
            mix(s, uniform(0, 1 - s));
        }
    }
    if(chance(0.2)) {
        place.xy = {nudged(place.xy.x()), nudged(place.xy.y())};
    }
    return place;
}

Vector any_step(const Geometry& geometry, Point from)
{
    const Vector there = any_place(geometry).xy - from;
    switch(pick(8)) {
        case 0:
            return {there.x(), 0};
        case 1:
            return {0, there.y()};
        case 2:
            return there * uniform(0, 3);
        case 3:
            return there.normalized() * uniform(0, 0.5);
        case 4:
            return chance(0.5) ? Vector{0, 0} : there * 1e-12;
        default:
            return there;
    }
}

double any_radius(const Geometry& geometry, Point from)
{
    switch(pick(6)) {
        case 0:
            return static_cast<double>(1 + pick(5));
        case 1:
            return distance(from, any_place(geometry).xy);
        case 2:
            return uniform(0, 1);
        case 3:
            return 100;
        case 4:
            return any_of(std::vector<double>{0, -1, 1e-9, 1e5, 2, 2.5});
        default:
            return uniform(0, 12);
    }
}

void write_location(Words& words, const Location& location)
{
    words << location.xy() << location.z() << location.region();
}

void ask(const Geometry& geometry, std::size_t questions)
{
    const auto naive = make_naive_boundary_index(geometry.mesh(), geometry.region_split());
    std::unique_ptr<SurfaceMeshShortestPathRoutingEngine> engine{};
    double wall_clearance = chance(0.7) ? 0.2 : uniform(-0.1, 1);
    answer(Words{} << "engine" << wall_clearance, [&](Words&) {
        engine = std::make_unique<SurfaceMeshShortestPathRoutingEngine>(geometry, wall_clearance);
    });
    Place goal = any_place(geometry);

    for(std::size_t i = 0; i < questions; ++i) {
        const Place place = any_place(geometry);
        const double z = place.z + (chance(0.5) ? 0.0 : uniform(-2, 2));
        const double tolerance = any_of(std::vector<double>{0.1, 0.1, 0.5, 100, 0});
        answer(Words{} << "near_z" << place.xy << z << tolerance, [&](Words& words) {
            const auto found = geometry.locate_near_z(into<epick::Point2D>(place.xy), z, tolerance);
            if(found.face == Mesh::null_face()) {
                words << "none";
            } else {
                words << found.face.idx() << found.point;
            }
        });
        answer(Words{} << "below" << place.xy << z, [&](Words& words) {
            const auto found = geometry.face_below({place.xy.x(), place.xy.y(), z});
            if(found.face == Mesh::null_face()) {
                words << "none";
            } else {
                words << found.face.idx() << found.point;
            }
        });

        std::optional<Location> who{};
        const std::size_t region = chance(0.05) ? pick(geometry.region_count() + 1) : place.region;
        answer(Words{} << "who" << place.xy << region, [&](Words& words) {
            who = geometry.get_location(place.xy.x(), place.xy.y(), region);
            write_location(words, *who);
        });
        if(!who) {
            continue;
        }
        for(std::size_t step = 1 + pick(3); step > 0; --step) {
            answer(
                Words{} << "clearance", [&](Words& words) { words << geometry.clearance(*who); });
            for(int j = 0; j < 2; ++j) {
                const double radius = any_radius(geometry, who->xy());
                answer(Words{} << "walls" << radius, [&](Words& words) {
                    words << geometry.line_segments_in_range(*who, radius);
                });
                answer(Words{} << "naive" << radius, [&](Words& words) {
                    words << naive->query(*who, radius);
                });
            }
            const Vector look = any_step(geometry, who->xy());
            answer(Words{} << "along" << look, [&](Words& words) {
                words << geometry.no_geometry_between(*who, look);
            });

            const Place there = any_place(geometry);
            std::optional<Location> other{};
            answer(Words{} << "other" << there.xy << there.region, [&](Words& words) {
                other = geometry.get_location(there.xy.x(), there.xy.y(), there.region);
                write_location(words, *other);
            });
            if(other) {
                answer(Words{} << "between", [&](Words& words) {
                    words << geometry.no_geometry_between(*who, *other)
                          << geometry.no_geometry_between(*other, *who);
                });
            }
            if(engine && other && chance(0.3)) {
                if(chance(0.3)) {
                    goal = {other->xy(), other->z(), other->region()};
                }
                const Place& to = goal;
                answer(Words{} << "path" << who->position_3d() << to.xy << to.z, [&](Words& words) {
                    words << engine->get_shortest_path(
                        who->position_3d(), {to.xy.x(), to.xy.y(), to.z});
                });
                answer(Words{} << "orientation", [&](Words& words) {
                    words << engine->get_orientation(*who, *other);
                });
            }

            const Vector direction = any_step(geometry, who->xy());
            answer(Words{} << "walk" << direction, [&](Words& words) {
                const auto walk = who->walk_on_surface(direction);
                if(const auto* arrived = std::get_if<Location>(&walk)) {
                    who = *arrived;
                    write_location(words, *who);
                } else {
                    words << "wall" << std::get<LineSegment>(walk);
                }
            });
        }

        if(chance(0.3)) {
            const Placement here{uniform(0.1, 3), 1, 0, place.xy - Point{0, 0}};
            Ring area =
                chance(0.5) ? star(here, 0, 0, 0.3, 3) : here({{0, 0}, {2, 0}, {2, 2}, {0, 2}});
            if(chance(0.1)) {
                spoil(area);
            }
            answer(Words{} << "clip" << place.region << area, [&](Words& words) {
                for(const auto& piece : geometry.clip_to_region(Polygon{area}, place.region)) {
                    words << piece.region_id << epick::Poly{piece.polygon};
                }
            });
        }
    }
}

/// Values no geometry should ever see.
void ask_wild(const Geometry& geometry)
{
    // Mostly not finite. The finite ones are so large or small that products over- or underflow.
    const auto wild = [] {
        return any_of(
            std::vector<double>{inf, -inf, nan, inf, -inf, nan, 1e308, -1e155, 1e-300, 1});
    };
    const auto write_hit = [](Words& words, const Geometry::FaceLocation& found) {
        if(found.face == Mesh::null_face()) {
            words << "none";
        } else {
            words << found.face.idx() << found.point;
        }
    };
    const Place place = any_place(geometry);
    const auto mixed = [&](double usual) { return chance(0.7) ? wild() : usual; };
    const Point p{mixed(place.xy.x()), mixed(place.xy.y())};
    const double z = mixed(place.z);
    const double tolerance = mixed(0.1);
    answer_guarded(Words{} << "near_z" << p << z << tolerance, [&](Words& words) {
        write_hit(words, geometry.locate_near_z(into<epick::Point2D>(p), z, tolerance));
    });
    answer_guarded(Words{} << "below" << p << z, [&](Words& words) {
        write_hit(words, geometry.face_below({p.x(), p.y(), z}));
    });
    answer_guarded(Words{} << "who" << p << place.region, [&](Words& words) {
        write_location(words, geometry.get_location(p.x(), p.y(), place.region));
    });
    const double wall_clearance = mixed(0.2);
    std::unique_ptr<SurfaceMeshShortestPathRoutingEngine> engine{};
    answer(Words{} << "engine" << wall_clearance, [&](Words&) {
        engine = std::make_unique<SurfaceMeshShortestPathRoutingEngine>(geometry, wall_clearance);
    });
    const Place there = any_place(geometry);
    if(engine) {
        for(const auto& [from, from_z] : {std::pair{p, z}, std::pair{place.xy, place.z}}) {
            answer_guarded(
                Words{} << "path" << from << from_z << there.xy << there.z, [&](Words& words) {
                    words << engine->get_shortest_path(
                        {from.x(), from.y(), from_z}, {there.xy.x(), there.xy.y(), there.z});
                });
        }
    }

    std::optional<Location> who{};
    answer(Words{} << "who" << place.xy << place.region, [&](Words& words) {
        who = geometry.get_location(place.xy.x(), place.xy.y(), place.region);
        write_location(words, *who);
    });
    if(!who) {
        return;
    }
    for(int i = 0; i < 4; ++i) {
        const double radius = wild();
        answer_guarded(Words{} << "walls" << radius, [&](Words& words) {
            words << geometry.line_segments_in_range(*who, radius);
        });
        const Vector v{wild(), wild()};
        answer_guarded(Words{} << "along" << v, [&](Words& words) {
            words << geometry.no_geometry_between(*who, v);
        });
        answer_guarded(Words{} << "probe" << v, [&](Words& words) {
            const auto walk = who->walk_on_surface(v);
            if(const auto* arrived = std::get_if<Location>(&walk)) {
                write_location(words, *arrived);
            } else {
                words << "wall" << std::get<LineSegment>(walk);
            }
        });
    }
}

//==================================================================================================
// Parts that need no geometry
//==================================================================================================
double any_coordinate(std::size_t family)
{
    const double grid = static_cast<double>(pick(17)) - 8;
    switch(family) {
        case 0:
            return grid;
        case 1:
            return grid * 0.1;
        case 2:
            return nudged(grid * 4);
        case 3:
            return grid * 40;
        default:
            return uniform(-30, 30);
    }
}

LineSegment any_segment(std::size_t family)
{
    const double x1 = any_coordinate(family);
    const double y1 = any_coordinate(family);
    if(chance(0.1)) {
        return {{x1, y1}, {x1, any_coordinate(3)}};
    }
    if(chance(0.1)) {
        return {{x1, y1}, {any_coordinate(3), y1}};
    }
    const double x2 = any_coordinate(family);
    return {{x1, y1}, {x2, any_coordinate(family)}};
}

void parts()
{
    const std::size_t family = pick(5);
    std::vector<LineSegment> segments{};
    for(std::size_t i = pick(12); i > 0; --i) {
        segments.push_back(any_segment(family));
    }
    // On a grid line, std::sort gets a NaN. With that, it loses cells of long segments. How long
    // depends on when it stops sorting by insertion.
#ifdef _LIBCPP_VERSION
    constexpr double sorted_by_insertion = 400;
#else
    constexpr double sorted_by_insertion = 40;
#endif
    const auto loses_cells = [](const LineSegment& s) {
        const auto is_on_grid_line = [](double a, double b) {
            return a == b && std::fmod(a, cell_extend) == 0;
        };
        return (is_on_grid_line(s.p1.x(), s.p2.x()) || is_on_grid_line(s.p1.y(), s.p2.y())) &&
               distance(s.p1, s.p2) > sorted_by_insertion;
    };
    const bool has_gaps = std::any_of(segments.begin(), segments.end(), loses_cells);
    const SegmentGrid grid{segments};
    Words command{};
    command << "grid" << segments;
    answer(command, [&](Words& words) { words << grid.segments().size(); });
    for(int i = 0; i < 6; ++i) {
        const LineSegment s = any_segment(family);
        answer(Words{} << "cells" << s, [&](Words& words) {
            if(loses_cells(s)) {
                words << "!undefined";
                return;
            }
            for(const auto& cell : cells_from_line_segment(s)) {
                if(!std::isfinite(cell.x()) || !std::isfinite(cell.y())) {
                    continue; // of a division by zero, nothing is ever looked up there
                }
                words << static_cast<std::int64_t>(cell.x()) << static_cast<std::int64_t>(cell.y());
            }
        });
        answer(Words{} << "crosses" << s, [&](Words& words) {
            if(has_gaps || loses_cells(s)) {
                words << "!undefined";
                return;
            }
            words << grid.intersects_any(s);
        });
        const double radius = uniform(0, 10);
        answer(Words{} << "around" << s.p1 << radius, [&](Words& words) {
            for(const auto& near : grid.line_segments_in_distance_to(radius, s.p1)) {
                words << near;
            }
            words << "|";
            // Unordered in both versions.
            const auto candidates = grid.line_segments_in_approx_distance_to(s.p1);
            std::vector<LineSegment> sorted(std::begin(candidates), std::end(candidates));
            std::sort(sorted.begin(), sorted.end());
            words << sorted;
        });
    }

    std::vector<epick::Point3D> points{};
    for(std::size_t i = pick(12); i > 0; --i) {
        const double x = any_coordinate(family);
        const double y = any_coordinate(family);
        points.emplace_back(x, y, any_coordinate(family));
    }
    const double dist = any_of(std::vector<double>{0.5, 1, 3, 0, -1, 1e-18, 0.1});
    Words clearance{};
    clearance << "apart" << dist << points;
    answer(clearance, [&](Words& words) {
        if(const auto pair = find_clearance_violation(points, dist)) {
            words << pair->first << pair->second;
        } else {
            words << "none";
        }
    });
}
} // namespace

/// @param 1 first case
/// @param 2 number of cases
/// @param 3 questions per geometry
/// Then any of: --full, --wild
int main(int argc, char** argv)
{
    const auto first = std::strtoull(argv[1], nullptr, 10);
    const auto count = std::strtoull(argv[2], nullptr, 10);
    const auto questions = std::strtoull(argv[3], nullptr, 10);
    bool is_wild = false;
    for(int i = 4; i < argc; ++i) {
        full_answers |= std::string_view(argv[i]) == "--full";
        is_wild |= std::string_view(argv[i]) == "--wild";
    }

    for(auto i = first; i < first + count; ++i) {
        random_bits.seed(i);
        fmt::print("case {} =>\n", i);
        std::unique_ptr<Geometry> geometry{};
        switch(pick(10)) {
            case 0:
                parts();
                continue;
            case 1:
            case 2:
            case 3:
            case 4:
                geometry = chain_of_floors();
                break;
            case 5:
                geometry = tower();
                break;
            case 6:
                geometry = corridor();
                break;
            default:
                geometry = from_mesh();
        }
        if(!geometry) {
            continue;
        }
        if(is_wild) {
            ask_wild(*geometry);
        } else {
            dump(*geometry);
            ask(*geometry, questions);
        }
    }
}
