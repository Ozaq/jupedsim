// SPDX-License-Identifier: LGPL-3.0-or-later
#include "cgal-glue/src/visibility.hpp"

#include "cgal-glue/src/kernels.hpp"
#include "cgal-glue/src/visibility.rs.h"

#include <CGAL/Arr_naive_point_location.h>
#include <CGAL/Arr_segment_traits_2.h>
#include <CGAL/Arrangement_2.h>
#include <CGAL/Triangular_expansion_visibility_2.h>
#include <CGAL/intersections.h>
#include <rust/cxx.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

namespace jupedsim::cgal_glue
{
namespace
{
/// The elements of @p region in @p elements, which are grouped by region.
template <typename T>
rust::Slice<const T>
of_region(const rust::Vec<T>& elements, const rust::Vec<std::size_t>& ends, std::size_t region)
{
    const std::size_t first = region == 0 ? 0 : ends.at(region - 1);
    return {elements.data() + first, ends.at(region) - first};
}

epeck::Point2D first_point(const Segment& ls)
{
    return {ls.x1, ls.y1};
}

epeck::Point2D second_point(const Segment& ls)
{
    return {ls.x2, ls.y2};
}

/// Shorter than this a window is an artefact of the cut.
constexpr double min_part_length = 1e-9;

/// Exact arithmetic for the arrangement work. The visibility region of a point among segments
/// is made of constructed intersection points, and windows feed those points straight back in
/// as new segment endpoints one region later. With inexact constructions the second round
/// would not find the points of the first again; with EPECK everything stays consistent, and
/// the one rounding step is the conversion of the finished answer back to doubles.
using VisArrangement = CGAL::Arrangement_2<CGAL::Arr_segment_traits_2<epeck::Kernel>>;

/// Triangular_expansion_visibility_2, and the choice is made on its source rather than its
/// advertising: its query triangulates EVERY edge of the attached arrangement as a constraint
/// and expands triangles from the query point, stopping at constraints -- the face handle is
/// only checked, never consulted. Segments floating loose in the query face (pruning leaves
/// plenty) are therefore just more constraints, where the concept documentation would only
/// promise faces whose every edge separates two faces. Rotational_sweep_visibility_2 walks
/// the query face's boundary circulators instead, which leaves the same question to how the
/// arrangement happens to file those segments -- as inner boundaries of the face -- so the
/// engine whose correctness is visible in its own code wins. The regularized flavour drops
/// zero-width needles, which the query() contract allows to be omitted anyway. Both
/// engines want the query point in a BOUNDED face; the box below provides one.
using VisEngine = CGAL::Triangular_expansion_visibility_2<VisArrangement, CGAL::Tag_true>;

/// A recursion this deep means a sight line threading this many doorways inside one query
/// disc; no building does that, but a cycle in the window bookkeeping would.
constexpr int max_window_depth = 128;

/// One pending look into a region: through which piece of which seam, and how many windows
/// deep. The agent's own region is the one job without a window.
struct WindowJob {
    std::size_t region{};
    int depth{};
    /// The stretch of seam the look passes through, exact because it was constructed.
    std::optional<epeck::Segment2D> window{};
    /// The seam the window lies on, as the region it was seen from stores it.
    Segment seam_of_parent{};
    /// The region the window was seen from.
    std::size_t parent{};
};

/// An opaque segment of one job's arrangement, kept together with what it means, so pieces of
/// the visibility boundary can be traced back to the wall or seam they lie on.
struct JobSegment {
    epeck::Segment2D segment{}; ///< the whole wall or seam, for containment tests
    bool is_seam{};
    std::size_t wall_id{}; ///< into Scene::walls, when a wall
    const Seam* seam{}; ///< when a seam
};

/// The part of a boundary piece whose sight lines from the agent pass through the window:
/// the piece cut to the wedge the window spans as seen from the agent's point.
///
/// A piece cannot simply be kept or dropped whole. The edge of the wedge -- the shadow a
/// window endpoint casts -- shows up as a vertex of the visibility region only where some
/// curve of the arrangement still ends at that window endpoint, and the far-side cut of the
/// entering region may have removed every such curve; a piece can then straddle the shadow.
/// The clip is exact: the wedge's edges run through constructed window endpoints, and
/// deciding just-inside against just-outside in doubles would tear pieces at exactly the
/// places the recursion has to agree with itself about.
std::optional<epeck::Segment2D> clip_to_window_wedge(
    const epeck::Point2D& q,
    const epeck::Segment2D& window,
    epeck::Segment2D piece)
{
    for(int i = 0; i < 2; ++i) {
        const epeck::Point2D through = i == 0 ? window.source() : window.target();
        const epeck::Point2D other = i == 0 ? window.target() : window.source();
        const epeck::Line2D edge{q, through};
        // Never on the line: the window lies on a seam that does not run through the agent.
        const auto inside = edge.oriented_side(other);
        const auto side_a = edge.oriented_side(piece.source());
        const auto side_b = edge.oriented_side(piece.target());
        const bool out_a = side_a != inside && side_a != CGAL::ON_ORIENTED_BOUNDARY;
        const bool out_b = side_b != inside && side_b != CGAL::ON_ORIENTED_BOUNDARY;
        if(out_a && out_b) {
            return std::nullopt;
        }
        if(!out_a && !out_b) {
            continue;
        }
        const auto cut = CGAL::intersection(edge, piece);
        const auto* at = cut ? std::get_if<epeck::Point2D>(&*cut) : nullptr;
        if(at == nullptr) {
            return std::nullopt; // grazing contact only
        }
        piece = epeck::Segment2D{out_a ? *at : piece.source(), out_b ? *at : piece.target()};
    }
    if(piece.source() == piece.target()) {
        return std::nullopt;
    }
    return piece;
}

/// Runs the visibility query of one (region, window) job: visible wall pieces go into
/// @p parts as parameter intervals along their wall, visible seam pieces become new jobs in
/// @p pending.
void process_window_job(
    const Scene& scene,
    const epick::Point2D& p,
    const epeck::Point2D& q,
    double maximum_distance,
    const WindowJob& job,
    rust::Vec<WallPart>& parts,
    std::vector<WindowJob>& pending)
{
    // What this region's arrangement is made of, and what each segment stands for. A segment
    // whose supporting line runs through the agent is left out entirely: a straight sight
    // line meets a line through its own origin only at the origin, so such a segment can
    // neither block any ray nor be struck by one -- except the two rays running along the
    // line itself, a set of measure zero. Leaving it out changes nothing else, keeps the
    // query point off the arrangement's edges.
    std::vector<JobSegment> segments{};
    const auto keep = [&](const Segment& ls) -> std::optional<epeck::Segment2D> {
        const epeck::Point2D a = first_point(ls);
        const epeck::Point2D b = second_point(ls);
        if(CGAL::orientation(a, b, q) == CGAL::COLLINEAR) {
            return std::nullopt;
        }
        return epeck::Segment2D{a, b};
    };
    for(const auto& wall : of_region(scene.walls, scene.wall_ends, job.region)) {
        if(const auto segment = keep(wall)) {
            const auto id = static_cast<std::size_t>(&wall - scene.walls.data());
            segments.push_back(JobSegment{*segment, false, id, nullptr});
        }
    }
    for(const auto& seam : of_region(scene.seams, scene.seam_ends, job.region)) {
        if(const auto segment = keep(seam.segment)) {
            segments.push_back(JobSegment{*segment, true, 0, &seam});
        }
    }

    // The opaque input: this region's walls and seams -- except the seam the look enters
    // through, which goes in MINUS the window. The window is exactly the piece of this seam
    // the previous region's query proved visible, so a ray through it is unobstructed all the
    // way back to the agent by construction, and nothing of that path needs re-checking here.
    // The rest of the seam stays opaque: sight was shown to pass through the window and
    // nowhere else.
    //
    // Everything else is cut back to the FAR side of the seam's supporting line first. A
    // region only exists for a sight line once the line has entered it, and a straight line
    // crosses the seam's line exactly once -- at the window -- so everything of this region a
    // window ray can meet lies strictly beyond that line. What lies on the agent's side is
    // the region folding back over ground the ray already covered in other regions (the floor
    // below an upper storey, say), and left in it would throw phantom shadows.
    //
    // Pruning is safe here for the same reason the candidate pruning itself is exact: every
    // segment pruned from
    // the candidates lies wholly beyond the radius, so the false gap it leaves can only be
    // reached by sight lines already longer than the radius -- visibility within the disc is
    // unaffected, and everything is disc-clipped at the end anyway.
    std::optional<epeck::Line2D> window_line{};
    CGAL::Oriented_side agent_side{CGAL::ON_ORIENTED_BOUNDARY};
    if(job.window) {
        window_line =
            epeck::Line2D{first_point(job.seam_of_parent), second_point(job.seam_of_parent)};
        // Strictly off the line: a seam collinear with the agent never gets a window.
        agent_side = window_line->oriented_side(q);
    }
    const auto beyond_window =
        [&](const epeck::Segment2D& segment) -> std::optional<epeck::Segment2D> {
        if(!window_line) {
            return segment; // the agent's own region is walked whole
        }
        const auto side_a = window_line->oriented_side(segment.source());
        const auto side_b = window_line->oriented_side(segment.target());
        const bool near_a = side_a == agent_side;
        const bool near_b = side_b == agent_side;
        if(!near_a && !near_b) {
            return segment;
        }
        if(near_a && near_b) {
            return std::nullopt;
        }
        if((near_a ? side_b : side_a) == CGAL::ON_ORIENTED_BOUNDARY) {
            return std::nullopt; // reaches the line from the near side and no further
        }
        const auto cut = CGAL::intersection(*window_line, segment);
        const auto* at = cut ? std::get_if<epeck::Point2D>(&*cut) : nullptr;
        // Unreachable: endpoints strictly on opposite sides always meet the line in a point.
        // Failing SAFE still matters -- an un-cut segment here is precisely the phantom
        // shadow this clip exists to prevent.
        if(at == nullptr) {
            return std::nullopt;
        }
        return epeck::Segment2D{*at, near_a ? segment.target() : segment.source()};
    };
    std::vector<epeck::Segment2D> curves{};
    curves.reserve(segments.size() + 4);
    for(const auto& js : segments) {
        // Seams are stored once per direction, so the seam the window lies on appears here as
        // its own exact reverse, leading back to the region the look came from. The match is
        // bit-exact on purpose: both directions are built from the same mesh points. A window
        // whose seam is not found again would stay silently bricked up.
        const bool entering = job.window && js.is_seam && js.seam->neighbor == job.parent &&
                              js.seam->segment.x1 == job.seam_of_parent.x2 &&
                              js.seam->segment.y1 == job.seam_of_parent.y2 &&
                              js.seam->segment.x2 == job.seam_of_parent.x1 &&
                              js.seam->segment.y2 == job.seam_of_parent.y1;
        if(!entering) {
            if(const auto reachable = beyond_window(js.segment)) {
                curves.push_back(*reachable);
            }
            continue;
        }
        // Cut the window out: order its endpoints along the seam and keep what is left of the
        // seam on either side.
        const epeck::Point2D a = js.segment.source();
        const epeck::Point2D b = js.segment.target();
        const auto along = [&](const epeck::Point2D& x) { return (x - a) * (b - a); };
        epeck::Point2D first = job.window->source();
        epeck::Point2D last = job.window->target();
        if(along(first) > along(last)) {
            std::swap(first, last);
        }
        if(a != first) {
            curves.push_back(epeck::Segment2D{a, first});
        }
        if(last != b) {
            curves.push_back(epeck::Segment2D{last, b});
        }
    }
    // A box around the whole disc closes the arrangement: the engine wants the query point in
    // a bounded face, and with pruning (or a window at the agent's back) the region's own
    // boundary does not provide one. Every point of the box lies beyond the radius, so
    // whatever the box hides is nothing the disc clip would have kept.
    const double half = maximum_distance + 1.0;
    const epeck::Point2D corners[4] = {
        {p.x() - half, p.y() - half},
        {p.x() + half, p.y() - half},
        {p.x() + half, p.y() + half},
        {p.x() - half, p.y() + half}};
    for(int i = 0; i < 4; ++i) {
        curves.push_back(epeck::Segment2D{corners[i], corners[(i + 1) % 4]});
    }

    VisArrangement arrangement{};
    CGAL::insert(arrangement, std::begin(curves), std::end(curves));

    const CGAL::Arr_naive_point_location<VisArrangement> point_location{arrangement};
    const auto located = point_location.locate(q);
    const auto* face = std::get_if<VisArrangement::Face_const_handle>(&located);
    // The collinear drop above took every segment through the agent's point out of the
    // arrangement, so the point lies strictly inside a face.
    if(face == nullptr) {
        return;
    }

    const VisEngine engine{arrangement};
    VisArrangement visibility{};
    const auto seen = engine.compute_visibility(q, *face, visibility);

    // Walk the boundary of the visibility region. Each edge is a piece of an input segment,
    // a piece of the box, or a stretch of a sight ray connecting them across free space; only
    // the first kind is an answer, and it is found by asking which input segment contains it.
    auto circulator = seen->outer_ccb();
    auto edge = circulator;
    do {
        const epeck::Point2D& source = edge->source()->point();
        const epeck::Point2D& target = edge->target()->point();
        if(CGAL::orientation(q, source, target) == CGAL::COLLINEAR) {
            continue; // runs along a sight ray: free space, not something seen
        }
        // Which input segment the piece lies on. Where a fold leaves a wall and a seam of the
        // SAME region on the same (x, y) segment the piece is credited to the SEAM: a seam
        // says the surface continues there, and crediting the wall instead would silently
        // delete everything behind it.
        // Two coincident seams of one region leading to DIFFERENT neighbours would have no
        // defensible winner at all; a manifold mesh does not produce that.
        const JobSegment* on = nullptr;
        for(const auto& js : segments) {
            if(!js.segment.has_on(source) || !js.segment.has_on(target)) {
                continue;
            }
            if(js.is_seam) {
                if(on == nullptr || !on->is_seam) {
                    on = &js;
                }
            } else if(on == nullptr) {
                on = &js;
            }
        }
        if(on == nullptr) {
            continue; // a piece of the box
        }
        // Looking through a window means standing outside the region, and the face the agent
        // occupies then wraps around the region's OUTSIDE: rays that never pass the window
        // reach around the boundary -- past the ends of the seam, through where pruned
        // geometry would stand -- and strike walls and seams from behind. Those are no
        // sightings: the straight line from the agent never entered this region at all. What
        // separates a
        // sighting from such an accident is the window itself, so a piece counts exactly as
        // far as the straight lines from the agent to it pass through the window -- the wedge
        // clip. The agent's own region needs no such repair: there the agent is inside, and
        // its face reaches nothing its own sight lines do not reach.
        epeck::Segment2D piece{source, target};
        if(job.window) {
            const auto through = clip_to_window_wedge(q, *job.window, piece);
            if(!through) {
                continue;
            }
            piece = *through;
        }
        if(!on->is_seam) {
            const auto& wall = scene.walls[on->wall_id];
            const epeck::Point2D a = first_point(wall);
            const epeck::Point2D b = second_point(wall);
            const auto length2 = (b - a) * (b - a);
            const double from = CGAL::to_double(((piece.source() - a) * (b - a)) / length2);
            const double to = CGAL::to_double(((piece.target() - a) * (b - a)) / length2);
            parts.push_back({on->wall_id, std::min(from, to), std::max(from, to)});
            continue;
        }
        // A visible piece of a seam is a window: everything behind it is seen, if at all,
        // through exactly this stretch. Nothing beyond a window is nearer than the window --
        // every sight line onward passes through it first -- so a window already out of reach
        // opens on nothing the disc clip would keep, and this prune is what ends the
        // recursion.
        const epick::Point2D from{
            CGAL::to_double(piece.source().x()), CGAL::to_double(piece.source().y())};
        const epick::Point2D to{
            CGAL::to_double(piece.target().x()), CGAL::to_double(piece.target().y())};
        if(std::sqrt(CGAL::squared_distance(p, epick::Segment2D{from, to})) > maximum_distance) {
            continue;
        }
        if(std::sqrt((from - to).squared_length()) < min_part_length) {
            continue; // a zero-width slit; measure zero may be omitted
        }
        if(job.depth >= max_window_depth) {
            continue;
        }
        pending.push_back(
            WindowJob{on->seam->neighbor, job.depth + 1, piece, on->seam->segment, job.region});
    } while(++edge != circulator);
}
} // namespace

rust::Vec<WallPart> visible_wall_parts(
    const Scene& scene,
    double x,
    double y,
    std::size_t region,
    double maximum_distance)
{
    if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(maximum_distance)) {
        // CGAL's surface sweep would dereference null.
        throw std::invalid_argument("The point and the distance to look around must be finite");
    }
    const epick::Point2D p{x, y};
    const epeck::Point2D q{x, y};
    rust::Vec<WallPart> parts{};
    std::vector<WindowJob> pending{};
    pending.push_back(WindowJob{region, 0});
    while(!pending.empty()) {
        const WindowJob job = std::move(pending.back());
        pending.pop_back();
        process_window_job(scene, p, q, maximum_distance, job, parts, pending);
    }
    return parts;
}
} // namespace jupedsim::cgal_glue
