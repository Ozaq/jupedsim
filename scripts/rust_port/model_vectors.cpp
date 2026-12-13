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
#include "environment_query.hpp"
#include "generic_agent.hpp"
#include "geometry/geometry.hpp"
#include "geometry/geometry_builder.hpp"
#include "neighborhood_search.hpp"
#include "random_models.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace
{
/// The text of a std::bad_variant_access is up to the standard library. This is libc++'s.
const char* text_of(const std::exception& error)
{
    const bool is_wrong_variant = dynamic_cast<const std::bad_variant_access*>(&error) != nullptr;
    return is_wrong_variant ? "bad_variant_access" : error.what();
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
            std::printf("E %s\n", text_of(error));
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
            std::printf("E %s\n", text_of(error));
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
