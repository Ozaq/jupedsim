// SPDX-License-Identifier: LGPL-3.0-or-later
//
// Lets the operational models of the C++ core check new agents and step crowds, and writes down
// what comes out, for the Rust test `model_vectors`. See model_vectors.sh.
//
// One record per line, doubles as the hex digits of their bits:
//   D <rings> {<points> {x y}}              geometry: a flat region, first ring is the boundary
//   M <model> <parameters>                  a new model and no agents
//   P <id> <state> <location>               a new agent is checked, followed by
//     K                                       accepted: seeded and added, or
//     E <message>                             refused
//   F <model> <state> <location>            an agent is added as the first one, unchecked
//   U <index> <state>                       the state of an agent is replaced
//   T <dt> {x y}                            a step begins, with the route orientation of every
//   agent
//     N <state> <movement> L <location>       the next state of the next agent, where it got to, or
//     N <state> <movement> B                  that a wall was in its way. It then stays.
//     E <message>                             the step failed. Ends the model's part.
#include "agent_generations.hpp"
#include "agent_view.hpp"
#include "anticipation_velocity_model.hpp"
#include "collision_free_speed_model.hpp"
#include "collision_free_speed_model_tordeux2016.hpp"
#include "environment_query.hpp"
#include "generalized_centrifugal_force_model.hpp"
#include "generic_agent.hpp"
#include "geometry/geometry.hpp"
#include "geometry/geometry_builder.hpp"
#include "motivation_collision_free_speed_model.hpp"
#include "neighborhood_search.hpp"
#include "social_force_model.hpp"
#include "warp_driver_model.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <limits>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace
{
std::mt19937_64 generator{20261213};

double uniform(double low, double high)
{
    return low + (high - low) * (static_cast<double>(generator() >> 11U) * 0x1p-53);
}

int choice(int count)
{
    return static_cast<int>(generator() % static_cast<std::uint64_t>(count));
}

bool chance(double probability)
{
    return uniform(0, 1) < probability;
}

/// Mostly a unit vector, sometimes zero.
Vector direction()
{
    if(chance(0.05)) {
        return Vector(0, 0);
    }
    if(chance(0.1)) {
        return std::vector<Vector>{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}[choice(4)];
    }
    const double angle = uniform(-M_PI, M_PI);
    return Vector(std::cos(angle), std::sin(angle)).normalized();
}

/// Writes the fields of a state, in the order of its declaration.
struct Writer {
    void operator()(double value)
    {
        std::printf(
            " %016llx", static_cast<unsigned long long>(std::bit_cast<std::uint64_t>(value)));
    }
    void operator()(int value) { std::printf(" %d", value); }
    void operator()(Vector value)
    {
        (*this)(value.x());
        (*this)(value.y());
    }
    void operator()(const AgentRngSlot& value)
    {
        if(!value) {
            std::printf(" -");
            return;
        }
        std::ostringstream text{};
        text << *value;
        std::string words = text.str();
        words.erase(words.find_last_not_of(' ') + 1);
        std::replace(words.begin(), words.end(), ' ', ',');
        std::printf(" %s", words.c_str());
    }
    void operator()(const Location& value)
    {
        (*this)(value.xy().x());
        (*this)(value.xy().y());
        std::printf(" %zu", value.region());
        (*this)(value.z());
    }
};

template <typename F>
void for_each_field(SocialForceModelState& s, F&& f)
{
    f(s.velocity), f(s.mass), f(s.desired_speed), f(s.reaction_time), f(s.agent_scale);
    f(s.obstacle_scale), f(s.force_distance), f(s.radius);
}
template <typename F>
void for_each_field(GeneralizedCentrifugalForceModelState& s, F&& f)
{
    f(s.orientation), f(s.speed), f(s.e0), f(s.orientation_delay), f(s.mass), f(s.tau), f(s.v0);
    f(s.av), f(s.a_min), f(s.b_min), f(s.b_max);
}
template <typename F>
void for_each_field(CollisionFreeSpeedModelState& s, F&& f)
{
    f(s.orientation), f(s.strength_neighbor_repulsion), f(s.range_neighbor_repulsion);
    f(s.strength_geometry_repulsion), f(s.range_geometry_repulsion);
    f(s.neighbor_repulsion_anisotropy), f(s.time_gap), f(s.v0), f(s.radius);
}
template <typename F>
void for_each_field(CollisionFreeSpeedModelTordeux2016State& s, F&& f)
{
    f(s.orientation), f(s.time_gap), f(s.v0), f(s.radius);
}
template <typename F>
void for_each_field(MotivationCollisionFreeSpeedModelState& s, F&& f)
{
    f(s.orientation), f(s.strength_neighbor_repulsion), f(s.range_neighbor_repulsion);
    f(s.strength_geometry_repulsion), f(s.range_geometry_repulsion), f(s.range_x_scale);
    f(s.range_y_scale), f(s.theta_max_upper_bound), f(s.agent_buffer), f(s.time_gap), f(s.v0);
    f(s.radius), f(s.heading_angle);
}
template <typename F>
void for_each_field(AnticipationVelocityModelState& s, F&& f)
{
    f(s.orientation), f(s.strength_neighbor_repulsion), f(s.range_neighbor_repulsion);
    f(s.wall_buffer_distance), f(s.anticipation_time), f(s.reaction_time), f(s.velocity);
    f(s.time_gap), f(s.v0), f(s.radius), f(s.rng);
}
template <typename F>
void for_each_field(WarpDriverModelState& s, F&& f)
{
    f(s.orientation), f(s.radius), f(s.v0), f(s.stuck_time), f(s.displacement_x);
    f(s.displacement_y), f(s.detour_time), f(s.detour_side), f(s.rng);
}
template <typename F>
void for_each_field(CustomModelState&, F&&)
{
}

void write_state(OperationalModelState& state)
{
    std::visit([](auto& s) { for_each_field(s, Writer{}); }, state);
}

/// Varies the parameters of a new state, all within what the model accepts.
void vary(SocialForceModelState& s)
{
    s.mass = uniform(40, 100), s.desired_speed = uniform(0, 1.5), s.reaction_time = uniform(0.2, 1);
    s.agent_scale = uniform(500, 2500), s.obstacle_scale = uniform(500, 2500);
    s.force_distance = uniform(0.05, 0.2), s.radius = uniform(0.1, 0.3);
}
void vary(GeneralizedCentrifugalForceModelState& s)
{
    s.mass = chance(0.5) ? 1 : uniform(1, 80), s.tau = uniform(0.2, 1);
    s.v0 = chance(0.05) ? 0 : uniform(0.5, 1.8), s.av = uniform(0, 1), s.a_min = uniform(0.1, 0.2);
    s.b_min = uniform(0.1, 0.2), s.b_max = uniform(0.2, 0.4);
}
void vary(CollisionFreeSpeedModelState& s)
{
    s.strength_neighbor_repulsion = uniform(0, 9), s.range_neighbor_repulsion = uniform(0.02, 0.3);
    s.strength_geometry_repulsion = uniform(0, 9), s.range_geometry_repulsion = uniform(0.02, 0.3);
    s.neighbor_repulsion_anisotropy = uniform(0, 1), s.time_gap = uniform(0.1, 1.5);
    s.v0 = uniform(0, 1.8), s.radius = uniform(0.1, 0.25);
}
void vary(CollisionFreeSpeedModelTordeux2016State& s)
{
    s.time_gap = uniform(0.1, 1.5), s.v0 = uniform(0, 1.8), s.radius = uniform(0.1, 0.25);
}
void vary(MotivationCollisionFreeSpeedModelState& s)
{
    s.strength_neighbor_repulsion = uniform(0, 9), s.range_neighbor_repulsion = uniform(0.02, 0.3);
    s.strength_geometry_repulsion = uniform(0, 9), s.range_geometry_repulsion = uniform(0.02, 0.3);
    s.range_x_scale = uniform(1, 30), s.range_y_scale = uniform(1, 15);
    s.theta_max_upper_bound = uniform(0, 3), s.agent_buffer = chance(0.5) ? 0 : uniform(0, 1);
    s.time_gap = uniform(0.1, 1.5), s.v0 = uniform(0, 1.8), s.radius = uniform(0.1, 0.25);
}
void vary(AnticipationVelocityModelState& s)
{
    s.strength_neighbor_repulsion = uniform(0, 9), s.range_neighbor_repulsion = uniform(0.02, 0.5);
    s.wall_buffer_distance = uniform(0, 0.4), s.anticipation_time = uniform(0, 2);
    s.reaction_time = uniform(0.05, 1), s.time_gap = uniform(0.1, 1.5), s.v0 = uniform(0, 1.8);
    s.radius = uniform(0.1, 0.25);
}
void vary(WarpDriverModelState& s)
{
    s.radius = uniform(0.1, 0.3), s.v0 = chance(0.05) ? 0 : uniform(0.2, 1.8);
}

/// Sets what changes while an agent walks to something it might be after a while.
void disturb(SocialForceModelState& s)
{
    s.velocity = direction() * uniform(0, 1.5);
}
void disturb(GeneralizedCentrifugalForceModelState& s)
{
    s.orientation = direction(), s.speed = uniform(0, 1.8), s.e0 = direction() * uniform(0, 1);
    s.orientation_delay = choice(50);
}
void disturb(CollisionFreeSpeedModelState& s)
{
    s.orientation = direction();
}
void disturb(CollisionFreeSpeedModelTordeux2016State& s)
{
    s.orientation = direction();
}
void disturb(MotivationCollisionFreeSpeedModelState& s)
{
    s.orientation = direction(), s.heading_angle = uniform(-1, 1);
}
void disturb(AnticipationVelocityModelState& s)
{
    s.orientation = direction(), s.velocity = direction() * uniform(0, 1.5);
}
void disturb(WarpDriverModelState& s)
{
    s.orientation = direction(), s.stuck_time = uniform(4, 6);
    s.displacement_x = uniform(-0.25, 0.25), s.displacement_y = uniform(-0.25, 0.25);
    s.detour_time = chance(0.6) ? 0 : uniform(0, 0.5), s.detour_side = choice(2) * 2 - 1;
}

/// Replaces one of the parameters with a value at or beyond a limit.
template <typename State>
void spoil(State& state)
{
    int count = 0;
    for_each_field(state, [&](auto&) { ++count; });
    int chosen = choice(count);
    for_each_field(state, [&]<typename Field>(Field& field) {
        if(chosen-- != 0) {
            return;
        }
        if constexpr(std::is_same_v<Field, double>) {
            // Not infinite: some models accept any radius, and the geometry crashes on that.
            constexpr double nan = std::numeric_limits<double>::quiet_NaN();
            const std::vector<double> values{
                0., -0., -1., 0.1, 0.01, 1e-5, 0.3, 1., 2., 2.5, 5., 10., 12., 123.456, 1e20, nan};
            // NaN and huge radii are no input for the geometry.
            const bool accepts_any_radius = std::is_same_v<State, SocialForceModelState> ||
                                            std::is_same_v<State, WarpDriverModelState>;
            field = values[choice(static_cast<int>(values.size()) - (accepts_any_radius ? 2 : 0))];
        } else if constexpr(std::is_same_v<Field, Vector>) {
            field = direction() * uniform(0, 2);
        }
    });
}

const char* name_of(const SocialForceModelState&)
{
    return "SocialForce";
}
const char* name_of(const GeneralizedCentrifugalForceModelState&)
{
    return "GeneralizedCentrifugalForce";
}
const char* name_of(const CollisionFreeSpeedModelState&)
{
    return "CollisionFreeSpeed";
}
const char* name_of(const CollisionFreeSpeedModelTordeux2016State&)
{
    return "CollisionFreeSpeedTordeux2016";
}
const char* name_of(const MotivationCollisionFreeSpeedModelState&)
{
    return "MotivationCollisionFreeSpeed";
}
const char* name_of(const AnticipationVelocityModelState&)
{
    return "AnticipationVelocity";
}
const char* name_of(const WarpDriverModelState&)
{
    return "WarpDriver";
}

struct Room {
    std::vector<std::vector<Point>> rings;
    /// Where agents start.
    double size_x;
    double size_y;
};

std::vector<Point> rectangle(double x, double y, double size_x, double size_y)
{
    return {{x, y}, {x + size_x, y}, {x + size_x, y + size_y}, {x, y + size_y}};
}

Room random_room()
{
    switch(choice(6)) {
        case 0:
            return {{rectangle(-50, -50, 110, 110)}, 8, 8};
        case 1:
            return {
                {{{0, 0},
                  {6, 0},
                  {6, 2},
                  {7.5, 2},
                  {7.5, 3.1},
                  {6, 3.1},
                  {6, 3.15},
                  {5.5, 6},
                  {0, 6}},
                 rectangle(1.5, 1.5, 0.5, 0.5),
                 {{3, 3}, {3.7, 3.2}, {3.4, 4.1}}},
                6,
                6};
        case 2:
            return {{rectangle(0, 0, 12, 1.5)}, 12, 1.5};
        case 3:
            // Too narrow for a detour to either side.
            return {{rectangle(0, 0, 3, 0.04)}, 3, 0.04};
        default:
            return {{rectangle(0, 0, 4, 4)}, 4, 4};
    }
}

template <typename Model>
std::unique_ptr<Model> random_model();

template <typename... Parameters>
void write_model(const char* name, Parameters... parameters)
{
    std::printf("M %s", name);
    (Writer{}(parameters), ...);
    std::printf("\n");
}

template <>
std::unique_ptr<SocialForceModel> random_model()
{
    const double body_force = uniform(0, 150000);
    const double friction = uniform(0, 300000);
    write_model("SocialForce", body_force, friction);
    return std::make_unique<SocialForceModel>(body_force, friction);
}
template <>
std::unique_ptr<GeneralizedCentrifugalForceModel> random_model()
{
    const double nu_ped = uniform(0, 1);
    const double nu_wall = uniform(0, 1);
    const double reach_ped = uniform(1, 3);
    const double reach_wall = uniform(1, 3);
    const double interpolation_ped = uniform(0.05, 0.2);
    const double interpolation_wall = uniform(0.05, 0.2);
    const double force_ped = uniform(1, 10);
    const double force_wall = uniform(1, 10);
    write_model(
        "GeneralizedCentrifugalForce",
        nu_ped,
        nu_wall,
        reach_ped,
        reach_wall,
        interpolation_ped,
        interpolation_wall,
        force_ped,
        force_wall);
    return std::make_unique<GeneralizedCentrifugalForceModel>(
        nu_ped,
        nu_wall,
        reach_ped,
        reach_wall,
        interpolation_ped,
        interpolation_wall,
        force_ped,
        force_wall);
}
template <>
std::unique_ptr<CollisionFreeSpeedModel> random_model()
{
    write_model("CollisionFreeSpeed");
    return std::make_unique<CollisionFreeSpeedModel>();
}
template <>
std::unique_ptr<CollisionFreeSpeedModelTordeux2016> random_model()
{
    const double strength_ped = uniform(0, 9);
    const double range_ped = uniform(0.02, 0.3);
    const double strength_wall = uniform(0, 9);
    const double range_wall = uniform(0.02, 0.3);
    write_model(
        "CollisionFreeSpeedTordeux2016", strength_ped, range_ped, strength_wall, range_wall);
    return std::make_unique<CollisionFreeSpeedModelTordeux2016>(
        strength_ped, range_ped, strength_wall, range_wall);
}
template <>
std::unique_ptr<MotivationCollisionFreeSpeedModel> random_model()
{
    write_model("MotivationCollisionFreeSpeed");
    return std::make_unique<MotivationCollisionFreeSpeedModel>();
}
template <>
std::unique_ptr<AnticipationVelocityModel> random_model()
{
    const double pushout = uniform(0, 1);
    const int seed = choice(1000);
    write_model("AnticipationVelocity", pushout, seed);
    return std::make_unique<AnticipationVelocityModel>(pushout, seed);
}
template <>
std::unique_ptr<WarpDriverModel> random_model()
{
    const double sigma = uniform(0.05, 1);
    const double horizon = chance(0.03) ? 0 : uniform(0.5, 3);
    const double step_size = chance(0.03) ? 0 : uniform(0.1, 2);
    const double uncertainty_t = chance(0.03) ? -1 : uniform(0, 1);
    const double uncertainty_x = chance(0.03) ? -1 : uniform(0, 1);
    const double uncertainty_y = chance(0.03) ? -1 : uniform(0, 1);
    const int samples = chance(0.1) ? choice(3) : 3 + choice(25);
    const int seed = choice(1000);
    write_model(
        "WarpDriver",
        sigma,
        horizon,
        step_size,
        uncertainty_t,
        uncertainty_x,
        uncertainty_y,
        samples,
        seed);
    return std::make_unique<WarpDriverModel>(
        sigma, horizon, step_size, uncertainty_t, uncertainty_x, uncertainty_y, samples, seed);
}

template <typename Model>
void write_part(int max_agents, int steps)
{
    using State = typename Model::State;

    const Room room = random_room();
    GeometryBuilder builder{};
    builder.add_region({room.rings.front(), {room.rings.begin() + 1, room.rings.end()}}, 0.0);
    const auto geometry = builder.build();
    std::printf("D %zu", room.rings.size());
    for(const auto& ring : room.rings) {
        std::printf(" %zu", ring.size());
        for(const Point& point : ring) {
            Writer{}(point - Point{});
        }
    }
    std::printf("\n");

    const auto model = random_model<Model>();
    AgentGenerations agents{};
    NeighborhoodSearch<GenericAgent> neighborhood_search{2.2};
    const EnvironmentQuery world{*geometry, neighborhood_search};

    const auto random_location = [&] {
        while(true) {
            const Point xy(uniform(0, room.size_x), uniform(0, room.size_y));
            if(geometry->is_valid_location({xy.x(), xy.y(), 1.0})) {
                return geometry->get_location(xy.x(), xy.y(), 0);
            }
        }
    };
    const auto new_agent = [&](OperationalModelState state) {
        return GenericAgent{
            GenericAgent::ID{},
            jps::UniqueID<Route>::invalid,
            jps::UniqueID<BaseStage>::invalid,
            random_location(),
            std::move(state)};
    };

    const int wanted = 1 + choice(max_agents);
    for(int attempt = 0; attempt < 4 * wanted; ++attempt) {
        if(static_cast<int>(agents.current().size()) == wanted) {
            break;
        }
        State state{};
        vary(state);
        if(chance(0.1)) {
            spoil(state);
        }
        auto agent = new_agent(state);
        std::printf("P %s", fmt::format("{}", agent.id).c_str());
        write_state(agent.state);
        Writer{}(agent.location);
        std::printf("\n");
        try {
            model->check_model_constraint(agent, AgentView{world, agent});
            std::printf("K\n");
            model->seed_agent_state(agent.state);
            agents.current().push_back(std::move(agent));
            neighborhood_search.update(agents.current());
        } catch(const std::exception& error) {
            std::printf("E %s\n", error.what());
        }
    }
    const auto add_unchecked = [&](const char* name, GenericAgent agent) {
        std::printf("F %s", name);
        write_state(agent.state);
        Writer{}(agent.location);
        std::printf("\n");
        // First in the neighborhood.
        agents.current().push_front(std::move(agent));
        neighborhood_search.update(agents.current());
    };
    if(chance(0.1)) {
        if constexpr(std::is_same_v<Model, SocialForceModel>) {
            add_unchecked("WarpDriver", new_agent(WarpDriverModelState{}));
        } else {
            add_unchecked("SocialForce", new_agent(SocialForceModelState{}));
        }
    }
    // Agents may get this close to each other and to walls later on.
    for(int count = chance(0.3) ? 3 : 0; count > 0; --count) {
        State state{};
        vary(state);
        disturb(state);
        auto agent = new_agent(state);
        model->seed_agent_state(agent.state);
        if(!agents.current().empty() && chance(0.3)) {
            agent.location = agents.current().back().location;
        }
        add_unchecked(name_of(state), std::move(agent));
    }

    for(std::size_t index = 0; index < agents.current().size(); ++index) {
        auto& agent = agents.current()[index];
        if(auto* state = std::get_if<State>(&agent.state); state != nullptr && chance(0.7)) {
            disturb(*state);
            std::printf("U %zu", index);
            write_state(agent.state);
            std::printf("\n");
        }
    }

    const double dt = std::vector{0.01, 0.02, 0.05, 0.1}[choice(4)];
    for(int step = 0; step < steps; ++step) {
        std::printf("T");
        Writer{}(dt);
        for(auto& agent : agents.current()) {
            if(step % 5 == 0) {
                agent.route_orientation = direction();
            }
            Writer{}(agent.route_orientation);
        }
        std::printf("\n");
        try {
            agents.step([&](const GenericAgent& current, GenericAgent& next) {
                const Vector movement = model->compute_next_state(
                    current.state, next.state, AgentStep{world, current, dt});
                const auto reached = world.walk_on_surface(current.location, movement);
                std::printf("N");
                write_state(next.state);
                Writer{}(movement);
                if(const auto* there = std::get_if<Location>(&reached)) {
                    next.location = *there;
                    std::printf(" L");
                    Writer{}(next.location);
                } else {
                    std::printf(" B");
                }
                std::printf("\n");
            });
        } catch(const std::exception& error) {
            std::printf("E %s\n", error.what());
            return;
        }
        neighborhood_search.update(agents.current());
        // Some parameters make an agent walk to nowhere, where the next step fails in the geometry.
        if(std::any_of(agents.current().begin(), agents.current().end(), [](const auto& agent) {
               return std::isnan(agent.location.xy().x()) || std::isnan(agent.location.xy().y());
           })) {
            return;
        }
    }
}
} // namespace

int main(int argc, char** argv)
{
    if(argc != 4) {
        std::fprintf(stderr, "usage: %s <parts per model> <max agents> <steps>\n", argv[0]);
        return EXIT_FAILURE;
    }
    const int agents = std::atoi(argv[2]);
    const int steps = std::atoi(argv[3]);
    for(int part = 0; part < std::atoi(argv[1]); ++part) {
        write_part<SocialForceModel>(agents, steps);
        write_part<GeneralizedCentrifugalForceModel>(agents, steps);
        write_part<CollisionFreeSpeedModel>(agents, steps);
        write_part<CollisionFreeSpeedModelTordeux2016>(agents, steps);
        write_part<MotivationCollisionFreeSpeedModel>(agents, steps);
        write_part<AnticipationVelocityModel>(agents, steps);
        write_part<WarpDriverModel>(agents, steps);
    }
    return EXIT_SUCCESS;
}
