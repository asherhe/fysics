#include <cmath>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "fysics/fysics.hpp"
#include "fysics/math.hpp"
#include "fysics/types.hpp"

#include "detail/body.hpp"
#include "detail/contact.hpp"
#include "detail/world_impl.hpp"

using Catch::Approx;
using fysics::BodyConfig;
using fysics::CircleShape;
using fysics::Shape;
using fysics::SimulationType;
using fysics::Vec2;
using fysics::World;
using fysics::WorldConfig;
using fysics::detail::BodyImpl;
using fysics::detail::Contact;
using fysics::detail::WorldImplAccess;

namespace {

// gravity-free world so tests isolate the solver from integration
WorldConfig no_gravity() {
  return WorldConfig{{0.0f, 0.0f}};
}

BodyConfig circle_body(
    Vec2 pos, Vec2 vel, float radius = 1.0f, SimulationType sim = SimulationType::Dynamic
) {
  BodyConfig config;
  config.pos = pos;
  config.vel = vel;
  config.shape = CircleShape{radius};
  config.sim_type = sim;
  config.restitution = 0.0f; // inelastic by default; overridden per test
  config.friction = 0.0f;    // frictionless by default; overridden per test
  config.mass = 1.0f;
  return config;
}

// run one detect + resolve pass against the world's own bodies
void resolve_once(World &world) {
  auto &impl = WorldImplAccess::get_impl(world);
  impl.resolve_collisions(impl.detect_collisions());
}

BodyImpl &impl_of(World &world, fysics::BodyId id) {
  return WorldImplAccess::get_impl(world).body_pool.at({id.id, id.generation});
}

} // namespace

TEST_CASE("inelastic head-on circles stop their approach", "[solve][circle]") {
  World world{no_gravity()};
  const auto a = world.create_body(circle_body({0.0f, 0.0f}, {1.0f, 0.0f}));
  const auto b = world.create_body(circle_body({1.5f, 0.0f}, {-1.0f, 0.0f}));

  resolve_once(world);

  const Vec2 va = impl_of(world, a.id()).get_vel();
  const Vec2 vb = impl_of(world, b.id()).get_vel();

  // equal masses, inelastic: both end at the common velocity (0 here, by symmetry)
  REQUIRE(va.x == Approx(0.0f).margin(1e-5f));
  REQUIRE(vb.x == Approx(0.0f).margin(1e-5f));
  // relative normal velocity is removed
  REQUIRE((vb - va).x == Approx(0.0f).margin(1e-5f));
}

TEST_CASE("elastic head-on circles reverse velocity", "[solve][circle]") {
  World world{no_gravity()};
  auto config_a = circle_body({0.0f, 0.0f}, {1.0f, 0.0f});
  auto config_b = circle_body({1.5f, 0.0f}, {-1.0f, 0.0f});
  config_a.restitution = 1.0f;
  config_b.restitution = 1.0f;
  const auto a = world.create_body(config_a);
  const auto b = world.create_body(config_b);

  resolve_once(world);

  const Vec2 va = impl_of(world, a.id()).get_vel();
  const Vec2 vb = impl_of(world, b.id()).get_vel();

  // equal masses, fully elastic head-on: the two swap velocities
  REQUIRE(va.x == Approx(-1.0f).margin(1e-5f));
  REQUIRE(vb.x == Approx(1.0f).margin(1e-5f));
}

TEST_CASE("separating circles receive no impulse", "[solve][circle][gate]") {
  World world{no_gravity()};
  // overlapping, but already moving apart
  const auto a = world.create_body(circle_body({0.0f, 0.0f}, {-1.0f, 0.0f}));
  const auto b = world.create_body(circle_body({1.5f, 0.0f}, {1.0f, 0.0f}));

  const Vec2 va0 = impl_of(world, a.id()).get_vel();
  const Vec2 vb0 = impl_of(world, b.id()).get_vel();

  auto &impl = WorldImplAccess::get_impl(world);
  // resolve only the velocity impulse; positional correction still runs but
  // must not change velocities
  impl.resolve_collisions(impl.detect_collisions());

  REQUIRE(impl_of(world, a.id()).get_vel().x == Approx(va0.x));
  REQUIRE(impl_of(world, b.id()).get_vel().x == Approx(vb0.x));
}

TEST_CASE("a dynamic body bounces off a static one", "[solve][circle][static]") {
  World world{no_gravity()};
  auto wall_config = circle_body({0.0f, 0.0f}, {0.0f, 0.0f}, 1.0f, SimulationType::Static);
  auto ball_config = circle_body({1.5f, 0.0f}, {-1.0f, 0.0f});
  ball_config.restitution = 1.0f;
  const auto wall = world.create_body(wall_config);
  const auto ball = world.create_body(ball_config);

  resolve_once(world);

  // static body never moves; dynamic body reflects off it
  REQUIRE(impl_of(world, wall.id()).get_vel().x == Approx(0.0f));
  REQUIRE(impl_of(world, ball.id()).get_vel().x == Approx(1.0f).margin(1e-5f));
}

TEST_CASE("positional correction pushes overlapping bodies apart", "[solve][correction]") {
  World world{no_gravity()};
  // deeply overlapping, at rest
  const auto a = world.create_body(circle_body({0.0f, 0.0f}, {0.0f, 0.0f}));
  const auto b = world.create_body(circle_body({1.0f, 0.0f}, {0.0f, 0.0f}));

  const float gap0 = impl_of(world, b.id()).get_pos().x - impl_of(world, a.id()).get_pos().x;

  // several passes of correction should widen the gap toward non-overlap
  for (int i = 0; i < 50; ++i) {
    resolve_once(world);
  }

  const float gap1 = impl_of(world, b.id()).get_pos().x - impl_of(world, a.id()).get_pos().x;

  REQUIRE(gap1 > gap0);
  // bodies separate symmetrically; centres should settle near two radii apart
  // (within the slop tolerance), never overshooting far past it
  REQUIRE(gap1 <= Approx(2.0f).margin(0.05f));
  REQUIRE(gap1 > 1.9f);
}

TEST_CASE("friction removes tangential motion on a static surface", "[solve][friction]") {
  World world{no_gravity()};
  auto surface = circle_body({0.0f, 0.0f}, {0.0f, 0.0f}, 1.0f, SimulationType::Static);
  // body pressing into the surface along -x (normal) while sliding along +y
  // (tangent). friction needs a non-zero normal impulse to clamp against, so
  // the inward component is what makes friction act at all.
  auto slider = circle_body({1.5f, 0.0f}, {-1.0f, 1.0f});
  surface.friction = 1.0f;
  slider.friction = 1.0f;
  world.create_body(surface);
  const auto body = world.create_body(slider);

  const float vy0 = impl_of(world, body.id()).get_vel().y;
  resolve_once(world);
  const float vy1 = impl_of(world, body.id()).get_vel().y;

  // with friction, tangential (y) speed drops
  REQUIRE(std::abs(vy1) < std::abs(vy0));
}

TEST_CASE("frictionless contact leaves tangential motion untouched", "[solve][friction]") {
  World world{no_gravity()};
  auto surface = circle_body({0.0f, 0.0f}, {0.0f, 0.0f}, 1.0f, SimulationType::Static);
  // same inward + tangential motion as the friction case, but mu = 0
  auto slider = circle_body({1.5f, 0.0f}, {-1.0f, 1.0f});
  surface.friction = 0.0f;
  slider.friction = 0.0f;
  world.create_body(surface);
  const auto body = world.create_body(slider);

  const float vy0 = impl_of(world, body.id()).get_vel().y;
  resolve_once(world);
  const float vy1 = impl_of(world, body.id()).get_vel().y;

  // no friction: tangential (y) speed is unchanged even though the normal
  // impulse removes the inward (x) motion
  REQUIRE(vy1 == Approx(vy0));
}
