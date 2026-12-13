// SPDX-License-Identifier: LGPL-3.0-or-later
//
// Lets the C++ core run random simulations, and writes down what was asked of them and what came
// out, for the Rust test `simulation_vectors`. See simulation_vectors.sh.
//
// One operation per line, doubles as the hex digits of their bits, followed by one line with its
// result; iterate by one for every iteration. A result is
//   = <text>            or, if that is long and not asked for in full,
//   # <digits>          the 64 bit FNV-1a hash of the text.
// The text of an operation that failed is "E <kind of error> <message>". Ids are written as they
// are: both versions have to use up the same ones, also for what they reject.
//
// Operations, with (location) = x y region, (polygon) = <count> {x y}, "-" for no name or no id:
//   scenario <number>                                   everything starts anew
//   region <z> <rings> {(polygon)}                      the first ring is the boundary
//   connect <region> x1 y1 x2 y2 <region> x1 y1 x2 y2
//   M <model> <parameters>                              see random_models.hpp
//   simulation <dt> <cell size> <wall influence radius> <whether neighbor states are mapped>
//   stage <W|X> <name> <areas> {<region> (polygon)}
//   route <name> <transitions> {<source> F <id> | R <count> {<id> <weight>} | L <count> {<id>}}
//   agent (location) <route> <first stage> <name> <model> <state>
//   steer (location) (location) <name> <model> <state>
//   reroute <agent> <route> <first stage>
//   reroute_to_stage <agent> <stage>
//   reroute_to_location <agent> (location)
//   mark <agent>
//   state <agent> <model> <state>                       the state of the agent is replaced
//   fail <check|seed|compute> <count>                   the count-th call of the model fails
//   iterate <count>
//   dump                                                everything there is to see
//   describe <agent|stage|route> <id>                   its text
//   range (location) <distance>
//   polygon <region> (polygon)
//   named <name>
//   location (location)
//   travel_times <stage>
//   travel_time <stage> (location)
//   speeds                                              default speed fields
//   custom_speeds <stage>
//   grid <region>
//   set_speeds <stage, or - for the default> <region> <kind> <seed>    see speed_values()
//   clear_speeds <stage> <region>
//   close
#include "agent_view.hpp"
#include "floorfield_routing_engine.hpp"
#include "generic_agent.hpp"
#include "geometry/geometry.hpp"
#include "geometry/geometry_builder.hpp"
#include "operational_model.hpp"
#include "polygon.hpp"
#include "random_models.hpp"
#include "records.hpp"
#include "route.hpp"
#include "simulation.hpp"
#include "simulation_error.hpp"
#include "stage.hpp"
#include "stage_description.hpp"

#include <fmt/format.h>
#include <unistd.h>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

namespace
{
bool in_full = false;

/// Writes an operation. Its result has to follow.
void write_operation(const std::string& text)
{
    std::printf("%s\n", text.c_str());
    // So that the operation that crashes, or that the alarm ends, is the last one in the output.
    std::fflush(stdout);
    alarm(20);
}

void write_result(const std::string& text)
{
    if(in_full || text.size() <= 80) {
        std::printf("= %s\n", text.c_str());
        return;
    }
    std::uint64_t hash = 0xcbf29ce484222325;
    for(const char c : text) {
        hash = (hash ^ static_cast<unsigned char>(c)) * 0x100000001b3;
    }
    std::printf("# %016llx\n", static_cast<unsigned long long>(hash));
}

/// The text `run` returns, or the error it throws.
std::string result_of(const std::function<std::string()>& run)
{
    const auto error = [](const char* kind, const std::exception& e) {
        return fmt::format("E {} {}", kind, e.what());
    };
    try {
        return run();
    } catch(const NotFoundError& e) {
        return error("NotFound", e);
    } catch(const InvalidValueError& e) {
        return error("InvalidValue", e);
    } catch(const InvalidTypeError& e) {
        return error("InvalidType", e);
    } catch(const SimulationError& e) {
        return error("Simulation", e);
    } catch(const JupedsimInternalError& e) {
        return error("Internal", e);
    } catch(const std::bad_variant_access& e) {
        return error("WrongStateType", e);
    } catch(const std::exception& e) {
        return error("External", e);
    }
}

std::string bits(double value)
{
    if(std::isnan(value)) {
        value = std::numeric_limits<double>::quiet_NaN();
    }
    return fmt::format("{:016x}", std::bit_cast<std::uint64_t>(value));
}

std::string text_of(Point p)
{
    return bits(p.x()) + " " + bits(p.y());
}

std::string text_of(const std::vector<Point>& points)
{
    std::string text = fmt::format("{}", points.size());
    for(const Point& p : points) {
        text += " " + text_of(p);
    }
    return text;
}

std::string text_of(const Location& l)
{
    return fmt::format("{} {} {}", text_of(l.xy()), l.region(), bits(l.z()));
}

template <typename Id>
std::string text_of(const std::vector<Id>& ids)
{
    std::string text = "ids";
    for(const auto& id : ids) {
        text += fmt::format(" {}", id);
    }
    return text;
}

std::string name_or_dash(const std::string& name)
{
    return name.empty() ? "-" : name;
}

/// The bits of NaNs are not compared.
std::string text_of(OperationalModelState state)
{
    std::visit(
        [](auto& s) {
            for_each_field(s, []<typename Field>(Field& field) {
                constexpr double nan = std::numeric_limits<double>::quiet_NaN();
                if constexpr(std::is_same_v<Field, double>) {
                    field = std::isnan(field) ? nan : field;
                } else if constexpr(std::is_same_v<Field, Vector>) {
                    field = Vector{
                        std::isnan(field.x()) ? nan : field.x(),
                        std::isnan(field.y()) ? nan : field.y()};
                }
            });
        },
        state);
    std::string text{};
    write_state(state, Writer{&text});
    return text;
}

/// The model of a simulation, whose callbacks fail when told to.
struct PlannedFailures {
    int check = 0;
    int seed = 0;
    int compute = 0;

    static void count(int& calls_left, const char* callback)
    {
        if(calls_left > 0 && --calls_left == 0) {
            throw SimulationError("The {} callback failed.", callback);
        }
    }
};
PlannedFailures planned{};

class IdentityMapper : public NeighborStateMapper
{
public:
    const OperationalModelState&
    map_to_current_state(const OperationalModelState& state) const override
    {
        return state;
    }
};

class FailingModel : public OperationalModel
{
    std::unique_ptr<OperationalModel> _model;
    bool _mapped;

public:
    FailingModel(std::unique_ptr<OperationalModel> model, bool mapped)
        : _model(std::move(model)), _mapped(mapped)
    {
    }
    OperationalModelType type() const override { return _model->type(); }
    Vector compute_next_state(
        const OperationalModelState& current,
        OperationalModelState& next,
        const AgentStep& step) const override
    {
        PlannedFailures::count(planned.compute, "compute");
        if(_mapped) {
            const IdentityMapper mapper{};
            return _model->compute_next_state(
                current, next, step.with_neighbor_state_mapping(mapper));
        }
        return _model->compute_next_state(current, next, step);
    }
    void check_model_constraint(const GenericAgent& agent, const AgentView& view) const override
    {
        PlannedFailures::count(planned.check, "check");
        _model->check_model_constraint(agent, view);
    }
    void seed_agent_state(OperationalModelState& state) override
    {
        PlannedFailures::count(planned.seed, "seed");
        _model->seed_agent_state(state);
    }
};

struct Spot {
    Point xy;
    std::size_t region;

    std::string text() const { return fmt::format("{} {}", text_of(xy), region); }
};

struct Seam {
    std::size_t region;
    Point a;
    Point b;
};

struct Floor {
    double height;
    /// The first one is the boundary.
    std::vector<std::vector<Point>> rings;
};

struct Building {
    std::vector<Floor> floors;
    std::vector<std::pair<Seam, Seam>> connections;
};

std::vector<Point> box(double x1, double y1, double x2, double y2)
{
    return {{x1, y1}, {x2, y1}, {x2, y2}, {x1, y2}};
}

Building random_building()
{
    switch(choice(8)) {
        case 0:
            return {{{0, {box(0, 0, 12, 8)}}}, {}};
        case 1:
            // Obstacles, one of them leaving a narrow gap to the wall.
            return {
                {{0,
                  {box(0, 0, 14, 9),
                   box(3, 2, 4.5, 6.5),
                   {{7, 1}, {9.3, 2.2}, {8.1, 4.7}},
                   box(6.5, 6.1, 10, 8.85)}}},
                {}};
        case 2:
            // Two rooms behind each other.
            return {
                {{0, {box(0, 0, 10, 8)}}, {0, {box(11, 0, 20, 8)}}},
                {{{0, {10, 0}, {10, 8}}, {1, {11, 0}, {11, 8}}}}};
        case 3: {
            // A bottleneck between them.
            const std::vector<Point> left{{0, 0}, {8, 0}, {8, 3}, {8, 4.4}, {8, 8}, {0, 8}};
            const std::vector<Point> right{{9, 0}, {17, 0}, {17, 8}, {9, 8}, {9, 4.4}, {9, 3}};
            return {
                {{0, {left}}, {0, {right, box(12, 3, 13, 5)}}},
                {{{0, {8, 3}, {8, 4.4}}, {1, {9, 3}, {9, 4.4}}}}};
        }
        case 4:
            // Up some stairs.
            return {
                {{0, {box(0, 0, 8, 5)}}, {3, {box(13, 0, 20, 5), box(15, 2, 16, 3)}}},
                {{{0, {8, 0}, {8, 5}}, {1, {13, 0}, {13, 5}}}}};
        case 5: {
            // Two floors above each other.
            const auto footprint = box(0, 0, 20, 10);
            const auto opening = box(6, 4, 14, 6);
            return {
                {{0, {footprint, opening}}, {uniform(2.2, 4), {footprint, opening}}},
                {{{0, {6, 4}, {6, 6}}, {1, {14, 4}, {14, 6}}}}};
        }
        case 6: {
            // The same with a second way up, so that there is a choice.
            const auto footprint = box(0, 0, 20, 10);
            const auto south = box(6, 1.5, 14, 3);
            const auto north = box(6, 7, 14, 8.5);
            return {
                {{0, {footprint, south, north}}, {3, {footprint, south, north}}},
                {{{0, {6, 1.5}, {6, 3}}, {1, {14, 1.5}, {14, 3}}},
                 {{0, {14, 7}, {14, 8.5}}, {1, {6, 7}, {6, 8.5}}}}};
        }
        default: {
            // A U-stair by way of a landing.
            const std::vector<Point> well{{8, 6}, {14, 6}, {14, 12}, {8, 12}, {8, 9}};
            const std::vector<Point> landing{{13, 6}, {14, 6}, {14, 12}, {13, 12}, {13, 9}};
            const auto footprint = box(3, 2, 18, 16);
            return {
                {{0, {footprint, well}}, {3, {footprint, well}}, {1.5, {landing}}},
                {{{0, {8, 6}, {8, 9}}, {2, {13, 6}, {13, 9}}},
                 {{2, {13, 9}, {13, 12}}, {1, {8, 9}, {8, 12}}}}};
        }
    }
}

/// The values to set for a region with the speeds `values`. Invalid for most kinds.
std::vector<double> speed_values(std::vector<double> values, int kind, std::uint64_t seed)
{
    const auto draw = [&seed] {
        seed += 0x9e3779b97f4a7c15;
        std::uint64_t z = seed;
        z = (z ^ (z >> 30U)) * 0xbf58476d1ce4e5b9;
        z = (z ^ (z >> 27U)) * 0x94d049bb133111eb;
        return static_cast<double>((z ^ (z >> 31U)) >> 11U) * 0x1p-53;
    };
    const auto walkable =
        std::find_if(values.begin(), values.end(), [](double speed) { return speed > 0; });
    if(walkable == values.end()) {
        return values;
    }
    switch(kind) {
        case 0:
            for(double& value : values) {
                value *= 0.25 + 4 * draw();
            }
            break;
        case 1: {
            // Slow in some columns.
            const double factor = 0.05 + draw();
            for(std::size_t i = 0; i < values.size(); ++i) {
                values[i] *= i % 7 < 3 ? factor : 2.0;
            }
            break;
        }
        case 2:
            // Not walkable: ignored.
            for(double& value : values) {
                value = value > 0 ? 1.5 : -draw();
            }
            break;
        case 3:
            values.pop_back();
            break;
        case 4:
            values.clear();
            break;
        case 5:
            *walkable = 0;
            break;
        case 6:
            *walkable = std::numeric_limits<double>::quiet_NaN();
            break;
        case 7:
            *walkable = std::numeric_limits<double>::infinity();
            break;
        default:
            *walkable = 0.0099;
    }
    return values;
}

/// A simulation and what can be asked of it.
class Scenario
{
    Building _building = random_building();
    /// Storeys need headroom.
    double _scale = uniform(_building.floors.back().height == 0 ? 0.4 : 1, 1.2);
    std::shared_ptr<const Geometry> _geometry{};
    std::unique_ptr<Simulation> _sim{};
    /// Returns a new state, and the same one after it was disturbed.
    std::function<OperationalModelState()> _new_state{};
    std::function<void(OperationalModelState&)> _disturb{};
    std::vector<std::uint64_t> _stages{};
    std::vector<std::uint64_t> _exits{};
    std::vector<std::uint64_t> _routes{};
    /// All that were ever added.
    std::vector<std::uint64_t> _agents{};

    void run(const std::string& operation, const std::function<std::string()>& perform)
    {
        write_operation(operation);
        write_result(result_of(perform));
    }

    Point scaled(Point p) const { return {p.x() * _scale, p.y() * _scale}; }

    std::vector<Point> scaled(std::vector<Point> ring) const
    {
        for(Point& p : ring) {
            p = scaled(p);
        }
        return ring;
    }

    void build()
    {
        GeometryBuilder builder{};
        for(const auto& floor : _building.floors) {
            GeometryBuilder::Polygon polygon{};
            const double height = floor.height * _scale;
            std::string text = fmt::format("region {} {}", bits(height), floor.rings.size());
            for(const auto& ring : floor.rings) {
                text += " " + text_of(scaled(ring));
            }
            polygon.boundary = scaled(floor.rings.front());
            for(std::size_t i = 1; i < floor.rings.size(); ++i) {
                polygon.holes.push_back(scaled(floor.rings[i]));
            }
            run(text, [&] { return fmt::format("{}", builder.add_region(polygon, height)); });
        }
        for(const auto& [from, to] : _building.connections) {
            const auto text = [this](const Seam& seam) {
                return fmt::format(
                    "{} {} {}", seam.region, text_of(scaled(seam.a)), text_of(scaled(seam.b)));
            };
            run(fmt::format("connect {} {}", text(from), text(to)), [&] {
                return fmt::format(
                    "{}",
                    builder.connect_regions(
                        from.region,
                        {scaled(from.a), scaled(from.b)},
                        to.region,
                        {scaled(to.a), scaled(to.b)}));
            });
        }
        _geometry = builder.build();
    }

    template <typename Model>
    std::unique_ptr<OperationalModel> new_model()
    {
        using State = typename Model::State;
        _new_state = [] {
            State state{};
            vary(state);
            if(chance(0.04)) {
                spoil(state);
            }
            return OperationalModelState{state};
        };
        _disturb = [](OperationalModelState& state) {
            auto& s = std::get<State>(state);
            if(chance(0.7)) {
                disturb(s);
            }
            if(chance(0.3)) {
                spoil(s, true);
            }
        };
        return random_model<Model>();
    }

    std::unique_ptr<OperationalModel> new_model(int kind)
    {
        switch(kind) {
            case 0:
                return new_model<SocialForceModel>();
            case 1:
                return new_model<GeneralizedCentrifugalForceModel>();
            case 2:
                return new_model<CollisionFreeSpeedModel>();
            case 3:
                return new_model<CollisionFreeSpeedModelTordeux2016>();
            case 4:
                return new_model<MotivationCollisionFreeSpeedModel>();
            case 5:
                return new_model<AnticipationVelocityModel>();
            default:
                return new_model<WarpDriverModel>();
        }
    }

    bool start(int model_kind)
    {
        auto model = new_model(model_kind);
        const double dt = chance(0.01) ? 0 : std::vector{0.01, 0.02, 0.05, 0.1}[choice(4)];
        const double cell_size = chance(0.02) ?
                                     std::vector<double>{0, -1, 1e-7, NAN, 3}[choice(5)] :
                                     std::vector{0.2, 0.2, 0.2, 0.1, 0.13, 0.4}[choice(6)];
        const double influence =
            chance(0.02) ? std::vector<double>{0, -1, INFINITY}[choice(3)] : uniform(0.05, 0.6);
        const bool mapped = chance(0.2);
        planned = {};
        run(fmt::format(
                "simulation {} {} {} {}",
                bits(dt),
                bits(cell_size),
                bits(influence),
                mapped ? 1 : 0),
            [&] {
                _sim = std::make_unique<Simulation>(
                    std::make_unique<FailingModel>(std::move(model), mapped),
                    _geometry,
                    dt,
                    FloorfieldOptions{cell_size, influence});
                return "ok";
            });
        return _sim != nullptr;
    }

    std::size_t any_region() const
    {
        return chance(0.01) ? 99 : choice(static_cast<int>(_geometry->region_count()));
    }

    /// Mostly one on the surface.
    Spot any_spot(std::optional<std::size_t> region = {}) const
    {
        Spot spot{{0, 0}, 0};
        for(int attempt = 0; attempt < 100; ++attempt) {
            spot = {
                Point(uniform(0, 21) * _scale, uniform(0, 16) * _scale),
                region ? *region : any_region()};
            if(chance(0.01)) {
                return spot;
            }
            try {
                _geometry->get_location(spot.xy.x(), spot.xy.y(), spot.region);
                return spot;
            } catch(const std::exception&) {
            }
        }
        return spot;
    }

    Location at(const Spot& spot) const
    {
        return _sim->get_location(spot.xy.x(), spot.xy.y(), spot.region);
    }

    static std::uint64_t any_of(const std::vector<std::uint64_t>& ids)
    {
        if(ids.empty() || chance(0.02)) {
            return 1000000 + choice(3);
        }
        return ids[choice(static_cast<int>(ids.size()))];
    }

    std::uint64_t any_agent() const
    {
        if(_sim != nullptr && chance(0.9)) {
            try {
                const auto& agents = _sim->agents();
                if(!agents.empty()) {
                    return agents[choice(static_cast<int>(agents.size()))].id.get_id();
                }
            } catch(const std::exception&) {
            }
        }
        return any_of(_agents);
    }

    static std::string any_name(const char* kind)
    {
        return chance(0.8) ? "" : fmt::format("{}{}", kind, choice(12));
    }

    /// Around the spot, or somewhere that overlaps no region.
    std::vector<Point> any_polygon(const Spot& spot) const
    {
        const double x = spot.xy.x() + uniform(-0.5, 0.5);
        const double y = spot.xy.y() + uniform(-0.5, 0.5);
        const double a = uniform(0.3, 2.5);
        const double b = uniform(0.3, 2.5);
        std::vector<Point> ring{};
        switch(chance(0.04) ? 10 + choice(3) : choice(4)) {
            case 10:
                return {{x - a, y - b}, {x + a, y + b}, {x + a, y - b}, {x - a, y + b}};
            case 11:
                return {{x, y}, {x + a, y}};
            case 12:
                return {{x, y}, {x + a, y}, {x + a, y}, {x, y + b}};
            case 0:
                ring = {{x - a, y - b}, {x + a, y - 0.5 * b}, {x, y + b}};
                break;
            case 1:
                ring = {
                    {x - a, y - b}, {x + a, y - b}, {x + a, y}, {x, y}, {x, y + b}, {x - a, y + b}};
                break;
            default:
                ring = box(x - a, y - b, x + a, y + b);
        }
        if(chance(0.5)) {
            std::reverse(ring.begin(), ring.end());
        }
        return ring;
    }

    void add_stage(const Spot& around)
    {
        const bool exit = chance(0.5);
        const auto name = any_name("s");
        const int count = chance(0.01) ? 0 : 1 + (chance(0.3) ? 1 + choice(2) : 0);
        std::vector<std::pair<std::size_t, std::vector<Point>>> areas{};
        std::string text =
            fmt::format("stage {} {} {}", exit ? "X" : "W", name_or_dash(name), count);
        for(int i = 0; i < count; ++i) {
            const auto spot = i == 0 ? around : any_spot();
            areas.emplace_back(spot.region, any_polygon(spot));
            text += fmt::format(" {} {}", spot.region, text_of(areas.back().second));
        }
        run(text, [&] {
            std::vector<StageArea> stage_areas{};
            for(const auto& [region, polygon] : areas) {
                stage_areas.push_back({Polygon{polygon}, region});
            }
            const auto id = _sim->add_stage(
                exit ? StageDescription{ExitDescription{stage_areas}} :
                       StageDescription{WaypointDescription{stage_areas}},
                name);
            _stages.push_back(id.get_id());
            if(exit) {
                _exits.push_back(id.get_id());
            }
            return fmt::format("{}", id);
        });
    }

    struct AnyTransition {
        std::optional<std::uint64_t> source;
        char kind;
        std::vector<std::pair<std::uint64_t, std::uint64_t>> next;

        std::string text() const
        {
            std::string text =
                source ? fmt::format(" {} {}", *source, kind) : fmt::format(" - {}", kind);
            if(kind != 'F') {
                text += fmt::format(" {}", next.size());
            }
            for(const auto& [id, weight] : next) {
                text += fmt::format(" {}", id);
                if(kind == 'R') {
                    text += fmt::format(" {}", weight);
                }
            }
            return text;
        }

        RouteTransitionDescription description() const
        {
            std::optional<BaseStage::ID> from{};
            if(source) {
                from = BaseStage::ID{*source};
            }
            if(kind == 'F') {
                return {from, FixedTransitionDescription{BaseStage::ID{next.front().first}}};
            }
            if(kind == 'R') {
                std::vector<std::tuple<BaseStage::ID, std::uint64_t>> stages{};
                for(const auto& [id, weight] : next) {
                    stages.emplace_back(id, weight);
                }
                return {from, RoundRobinTransitionDescription{stages}};
            }
            std::vector<BaseStage::ID> stages{};
            for(const auto& [id, weight] : next) {
                stages.emplace_back(id);
            }
            return {from, LeastTargetedTransitionDescription{stages}};
        }
    };

    AnyTransition any_transition(std::optional<std::uint64_t> source) const
    {
        AnyTransition transition{source, "FRL" [choice(3)], {}};
        const int count = transition.kind == 'F' ? 1 : chance(0.01) ? 0 : 1 + choice(3);
        for(int i = 0; i < count; ++i) {
            auto id = chance(0.005) ? 0 : any_of(_stages);
            for(int attempt = 0; attempt < 10 && source == id && chance(0.95); ++attempt) {
                id = any_of(_stages);
            }
            const std::uint64_t weight = chance(0.01) ? 0 :
                                         chance(0.01) ? 1000000001 :
                                                        1 + choice(5);
            transition.next.emplace_back(id, weight);
        }
        return transition;
    }

    void add_route()
    {
        std::vector<AnyTransition> transitions{};
        if(!chance(0.02)) {
            transitions.push_back(any_transition({}));
        }
        if(chance(0.02)) {
            transitions.push_back(any_transition({}));
        }
        // Go on from where the route has got to, and now and then from somewhere else.
        std::vector<std::uint64_t> left{};
        for(std::size_t i = 0; i < transitions.size() && transitions.size() < 7; ++i) {
            for(const auto& [id, weight] : std::vector(transitions[i].next)) {
                const bool is_exit = std::find(_exits.begin(), _exits.end(), id) != _exits.end();
                const bool is_left = std::find(left.begin(), left.end(), id) != left.end();
                if((is_exit && !chance(0.01)) || (is_left && !chance(0.01)) || chance(0.2)) {
                    continue;
                }
                left.push_back(id);
                transitions.push_back(any_transition(id));
            }
        }
        if(chance(0.03)) {
            transitions.push_back(any_transition(any_of(_stages)));
        }
        if(chance(0.2)) {
            std::reverse(transitions.begin(), transitions.end());
        }
        const auto name = any_name("r");
        std::string text = fmt::format("route {} {}", name_or_dash(name), transitions.size());
        for(const auto& transition : transitions) {
            text += transition.text();
        }
        run(text, [&] {
            std::vector<RouteTransitionDescription> descriptions{};
            for(const auto& transition : transitions) {
                descriptions.push_back(transition.description());
            }
            const auto id = _sim->add_route(descriptions, name);
            _routes.push_back(id.get_id());
            return fmt::format("{}", id);
        });
    }

    std::pair<std::string, OperationalModelState> any_state() const
    {
        auto state = _new_state();
        if(chance(0.01)) {
            state = CollisionFreeSpeedModelState{};
        }
        return with_text(std::move(state));
    }

    static std::pair<std::string, OperationalModelState> with_text(OperationalModelState state)
    {
        std::string text = std::visit(
            []<typename State>(const State& s) -> std::string {
                if constexpr(std::is_same_v<State, CustomModelState>) {
                    return "";
                } else {
                    return name_of(s);
                }
            },
            state);
        write_state(state, Writer{&text});
        return {text, std::move(state)};
    }

    static std::string or_dash(const std::optional<std::uint64_t>& id)
    {
        return id ? fmt::format("{}", *id) : "-";
    }

    static std::optional<BaseStage::ID> as_stage(const std::optional<std::uint64_t>& id)
    {
        return id ? std::optional{BaseStage::ID{*id}} : std::nullopt;
    }

    std::optional<std::uint64_t> maybe_first_stage() const
    {
        return chance(0.8) ? std::nullopt : std::optional{any_of(_stages)};
    }

    std::string added(GenericAgent::ID id)
    {
        _agents.push_back(id.get_id());
        return fmt::format("{}", id);
    }

    void add_agent()
    {
        const auto spot = any_spot();
        const auto route = any_of(_routes);
        const auto first = maybe_first_stage();
        const auto name = any_name("a");
        const auto [state_text, state] = any_state();
        run(fmt::format(
                "agent {} {} {} {} {}",
                spot.text(),
                route,
                or_dash(first),
                name_or_dash(name),
                state_text),
            [&] {
                return added(
                    _sim->add_agent(at(spot), Route::ID{route}, as_stage(first), state, name));
            });
    }

    void add_steered_agent()
    {
        const auto spot = any_spot();
        const auto steer_to = any_spot();
        const auto name = any_name("a");
        const auto [state_text, state] = any_state();
        run(fmt::format(
                "steer {} {} {} {}", spot.text(), steer_to.text(), name_or_dash(name), state_text),
            [&] {
                const auto from = at(spot);
                return added(_sim->add_agent(from, at(steer_to), state, name));
            });
    }

    void reroute()
    {
        const auto agent = any_agent();
        switch(choice(3)) {
            case 0: {
                const auto route = any_of(_routes);
                const auto first = maybe_first_stage();
                run(fmt::format("reroute {} {} {}", agent, route, or_dash(first)), [&] {
                    _sim->reroute(GenericAgent::ID{agent}, Route::ID{route}, as_stage(first));
                    return "ok";
                });
                break;
            }
            case 1: {
                const auto stage = any_of(_stages);
                run(fmt::format("reroute_to_stage {} {}", agent, stage), [&] {
                    _sim->reroute(GenericAgent::ID{agent}, BaseStage::ID{stage});
                    return "ok";
                });
                break;
            }
            default: {
                const auto spot = any_spot();
                run(fmt::format("reroute_to_location {} {}", agent, spot.text()), [&] {
                    _sim->reroute(GenericAgent::ID{agent}, at(spot));
                    return "ok";
                });
            }
        }
    }

    void mark()
    {
        const auto agent = any_agent();
        run(fmt::format("mark {}", agent), [&] {
            _sim->mark_agent_for_removal(GenericAgent::ID{agent});
            return "ok";
        });
    }

    void change_state()
    {
        const auto id = any_agent();
        if(!_sim->has_agent(GenericAgent::ID{id})) {
            return;
        }
        auto state = _sim->agent(GenericAgent::ID{id}).state;
        _disturb(state);
        const auto [text, changed] = with_text(state);
        run(fmt::format("state {} {}", id, text), [&] {
            _sim->agent(GenericAgent::ID{id}).state = changed;
            return "ok";
        });
    }

    void plan_failure()
    {
        const int callback = choice(3);
        const int count = 1 + choice(callback == 2 ? 30 : 3);
        run(fmt::format("fail {} {}", std::vector{"check", "seed", "compute"}[callback], count),
            [&] {
                (callback == 0 ? planned.check :
                 callback == 1 ? planned.seed :
                                 planned.compute) = count;
                return "ok";
            });
    }

    std::string everything() const
    {
        const Simulation& sim = *_sim;
        std::string text =
            fmt::format("{} {} {}", sim.iteration(), bits(sim.elapsed_time()), sim.agent_count());
        for(const auto& agent : _sim->agents()) {
            text += fmt::format(
                " A {} {} {} {} {} {} {} {} {} {} {}",
                agent.id,
                name_or_dash(agent.name),
                agent.route_id,
                agent.stage_id,
                agent.target_reached ? 1 : 0,
                agent.leaving ? 1 : 0,
                text_of(agent.location),
                bits(agent.route_orientation.x()),
                bits(agent.route_orientation.y()),
                agent.current_target,
                text_of(agent.state));
        }
        for(const auto& r : sim.reached_targets()) {
            text += fmt::format(
                " R {} {} {} {}",
                r.agent_id,
                std::visit([](const auto& t) { return fmt::format("{}", t); }, r.target),
                bits(r.time),
                text_of(r.location));
        }
        for(const auto& r : sim.removed_agents()) {
            text += fmt::format(
                " X {} {} {}", r.agent_id, r.exit ? fmt::format("{}", *r.exit) : "-", bits(r.time));
        }
        for(const auto id : sim.stage_ids()) {
            text += fmt::format(" S {} {}", id, sim.stage(id)->count_targeting());
        }
        text += " " + text_of(sim.route_ids());
        return text;
    }

    void iterate(int count)
    {
        write_operation(fmt::format("iterate {}", count));
        for(int i = 0; i < count; ++i) {
            const auto outcome = result_of([this] {
                _sim->iterate();
                return "ok";
            });
            write_result(outcome + " | " + result_of([this] { return everything(); }));
        }
    }

    bool is_anyone_nowhere() const
    {
        const auto& agents = _sim->agents();
        return std::any_of(agents.begin(), agents.end(), [](const GenericAgent& agent) {
            return !std::isfinite(agent.location.xy().x()) ||
                   !std::isfinite(agent.location.xy().y());
        });
    }

    void describe()
    {
        switch(choice(3)) {
            case 0: {
                const auto id = any_agent();
                run(fmt::format("describe agent {}", id), [&] {
                    return fmt::format("{}", std::as_const(*_sim).agent(GenericAgent::ID{id}));
                });
                break;
            }
            case 1: {
                const auto id = any_of(_stages);
                run(fmt::format("describe stage {}", id),
                    [&] { return fmt::format("{}", *_sim->stage(BaseStage::ID{id})); });
                break;
            }
            default: {
                const auto id = any_of(_routes);
                run(fmt::format("describe route {}", id),
                    [&] { return fmt::format("{}", std::as_const(*_sim).route(Route::ID{id})); });
            }
        }
    }

    static std::string text_of_grid(const GridInfo& info)
    {
        return fmt::format(
            "{} {} {} {}", text_of(info.origin), info.width, info.height, bits(info.cell_size));
    }

    static std::string text_of_speeds(const SpeedGrid& grid)
    {
        std::string text = text_of_grid(grid.info);
        for(const double value : grid.values) {
            text += " " + bits(value);
        }
        return text;
    }

    void ask()
    {
        switch(choice(11)) {
            case 0:
            case 1: {
                const auto spot = any_spot();
                const double distance =
                    chance(0.1) ? std::vector{-1., 0., 60.}[choice(3)] : uniform(0.1, 6);
                run(fmt::format("range {} {}", spot.text(), bits(distance)),
                    [&] { return text_of(_sim->agents_in_range(at(spot), distance)); });
                break;
            }
            case 2:
            case 3: {
                const auto spot = any_spot();
                const auto polygon = any_polygon(spot);
                run(fmt::format("polygon {} {}", spot.region, text_of(polygon)), [&] {
                    return text_of(_sim->agents_in_polygon(Polygon{polygon}, spot.region));
                });
                break;
            }
            case 4: {
                const auto name = fmt::format("a{}", choice(12));
                run("named " + name, [&] {
                    const auto id = _sim->agent_named(name);
                    return id ? fmt::format("{}", *id) : "-";
                });
                break;
            }
            case 5: {
                const auto spot = any_spot();
                run("location " + spot.text(), [&] { return text_of(at(spot)); });
                break;
            }
            case 6: {
                const auto stage = any_of(_stages);
                run(fmt::format("travel_times {}", stage), [&] {
                    std::string text{};
                    for(const auto& [region, grid] : _sim->travel_times(BaseStage::ID{stage})) {
                        text += fmt::format("{} {} ", region, text_of_grid(grid.info));
                        for(const double value : grid.values) {
                            text += bits(value) + " ";
                        }
                        for(const Vector& value : grid.directions) {
                            text += bits(value.x()) + " " + bits(value.y()) + " ";
                        }
                    }
                    return text;
                });
                break;
            }
            case 7: {
                const auto stage = any_of(_stages);
                const auto spot = any_spot();
                run(fmt::format("travel_time {} {}", stage, spot.text()),
                    [&] { return bits(_sim->travel_time(BaseStage::ID{stage}, at(spot))); });
                break;
            }
            case 8:
                run("speeds", [&] {
                    std::string text{};
                    for(const auto& [region, grid] : _sim->default_speed_fields()) {
                        text += fmt::format("{} {} ", region, text_of_speeds(grid));
                    }
                    return text;
                });
                break;
            case 9: {
                const auto stage = any_of(_stages);
                run(fmt::format("custom_speeds {}", stage), [&] {
                    std::string text{};
                    for(const auto& [region, grid] :
                        _sim->custom_speed_fields(BaseStage::ID{stage})) {
                        text += fmt::format(
                            "{} {} {} ",
                            region,
                            _sim->has_custom_speed_field(BaseStage::ID{stage}, region) ? 1 : 0,
                            grid ? text_of_speeds(*grid) : "-");
                    }
                    return text;
                });
                break;
            }
            default: {
                const auto region = any_region();
                run(fmt::format("grid {}", region),
                    [&] { return text_of_grid(_sim->grid_info(region)); });
            }
        }
    }

    void change_speeds()
    {
        const auto region = any_region();
        const bool is_default = chance(0.4);
        const auto stage = any_of(_stages);
        if(!is_default && chance(0.3)) {
            run(fmt::format("clear_speeds {} {}", stage, region), [&] {
                _sim->clear_custom_speed_field(BaseStage::ID{stage}, region);
                return "ok";
            });
            return;
        }
        const int kind = chance(0.8) ? choice(3) : 3 + choice(6);
        const auto seed = static_cast<std::uint64_t>(choice(1000));
        run(fmt::format(
                "set_speeds {} {} {} {}",
                is_default ? "-" : fmt::format("{}", stage),
                region,
                kind,
                seed),
            [&] {
                const auto defaults = _sim->default_speed_fields();
                const auto found = defaults.find(region);
                const auto values = found == defaults.end() ?
                                        std::vector<double>{} :
                                        speed_values(found->second.values, kind, seed);
                if(is_default) {
                    _sim->set_default_speed_field(region, values);
                } else {
                    _sim->set_custom_speed_field(BaseStage::ID{stage}, region, values);
                }
                return "ok";
            });
    }

    void any_operation(int max_iterations)
    {
        switch(choice(22)) {
            case 0:
                add_stage(any_spot());
                break;
            case 1:
                add_route();
                break;
            case 2:
            case 3:
            case 4:
                add_agent();
                break;
            case 5:
                add_steered_agent();
                break;
            case 6:
            case 7:
                reroute();
                break;
            case 8:
                mark();
                break;
            case 9:
                change_state();
                break;
            case 10:
                if(chance(0.5)) {
                    plan_failure();
                }
                break;
            case 11:
                describe();
                break;
            case 12:
            case 13:
            case 14:
                ask();
                break;
            case 15:
                change_speeds();
                break;
            case 16:
                run("dump", [this] { return everything(); });
                break;
            default:
                iterate(1 + choice(max_iterations));
        }
    }

public:
    void perform(int number, int agents, int operations, int max_iterations)
    {
        write_operation(fmt::format("scenario {}", number));
        build();
        if(!start(number % 7)) {
            return;
        }
        for(int i = 3 + choice(4); i > 0; --i) {
            add_stage(any_spot());
        }
        for(int i = 1 + choice(3); i > 0 || (_routes.empty() && i > -9); --i) {
            add_route();
        }
        for(int i = 1 + choice(agents); i > 0; --i) {
            if(chance(0.8)) {
                add_agent();
            } else {
                add_steered_agent();
            }
        }
        for(int i = 0; i < operations; ++i) {
            any_operation(max_iterations);
            if(is_anyone_nowhere()) {
                // What comes next is up to how the geometry deals with NaN.
                return;
            }
        }
        if(chance(0.3)) {
            run("close", [this] {
                _sim->close();
                return "ok";
            });
            write_operation("iterate 1");
            write_result(result_of([this] {
                _sim->iterate();
                return "ok";
            }));
            run("close", [this] {
                _sim->close();
                return "ok";
            });
        }
    }
};
} // namespace

int main(int argc, char** argv)
{
    if(argc != 7) {
        std::fprintf(
            stderr,
            "usage: %s <first scenario> <count> <max agents> <operations> <max iterations at once> "
            "<full|hashed>\n",
            argv[0]);
        return EXIT_FAILURE;
    }
    in_full = std::string{argv[6]} == "full";
    const int first = std::atoi(argv[1]);
    for(int number = first; number < first + std::atoi(argv[2]); ++number) {
        generator.seed(static_cast<std::uint64_t>(number));
        Scenario{}.perform(number, std::atoi(argv[3]), std::atoi(argv[4]), std::atoi(argv[5]));
    }
    return EXIT_SUCCESS;
}
