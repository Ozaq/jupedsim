// SPDX-License-Identifier: LGPL-3.0-or-later
//
// Random models and agent states, and how they are written down. For the programs that write what
// the C++ core does, see model_vectors.sh and simulation_vectors.sh.
#pragma once

#include "anticipation_velocity_model.hpp"
#include "collision_free_speed_model.hpp"
#include "collision_free_speed_model_tordeux2016.hpp"
#include "generalized_centrifugal_force_model.hpp"
#include "geometry/location.hpp"
#include "motivation_collision_free_speed_model.hpp"
#include "social_force_model.hpp"
#include "warp_driver_model.hpp"

#include <fmt/format.h>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <type_traits>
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

/// Writes the fields of a state, in the order of its declaration, to the output or to `text`.
struct Writer {
    std::string* text = nullptr;

    void write(const std::string& field) const
    {
        if(text != nullptr) {
            *text += " " + field;
        } else {
            std::printf(" %s", field.c_str());
        }
    }
    void operator()(double value) const
    {
        write(fmt::format("{:016x}", std::bit_cast<std::uint64_t>(value)));
    }
    void operator()(int value) const { write(fmt::format("{}", value)); }
    void operator()(Vector value) const
    {
        (*this)(value.x());
        (*this)(value.y());
    }
    void operator()(const AgentRngSlot& value) const
    {
        if(!value) {
            write("-");
            return;
        }
        std::ostringstream words{};
        words << *value;
        std::string field = words.str();
        field.erase(field.find_last_not_of(' ') + 1);
        std::replace(field.begin(), field.end(), ' ', ',');
        write(field);
    }
    void operator()(const Location& value) const
    {
        (*this)(value.xy().x());
        (*this)(value.xy().y());
        write(fmt::format("{}", value.region()));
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

void write_state(OperationalModelState& state, const Writer& writer = {})
{
    std::visit([&writer](auto& s) { for_each_field(s, writer); }, state);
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
/// `only_moderate`: none that the geometry cannot cope with unless the model checks it before.
template <typename State>
void spoil(State& state, bool only_moderate = false)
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
            const int excluded = only_moderate || accepts_any_radius ? 2 : 0;
            field = values[choice(static_cast<int>(values.size()) - excluded)];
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
} // namespace
