#include <algorithm>

#include "world_impl.hpp"

namespace fysics {

void World::Impl::resolve_collisions(const std::vector<detail::Contact>& contacts) {
  for (const detail::Contact& contact : contacts) {
    detail::BodyImpl* body_a = contact.bodyA;
    detail::BodyImpl* body_b = contact.bodyB;
    const Vec2& normal = contact.normal;
    float inv_mass_a = body_a->get_inv_mass();
    float inv_mass_b = body_b->get_inv_mass();
    float inv_inert_a = body_a->get_inv_inertia();
    float inv_inert_b = body_b->get_inv_inertia();

    Vec2 ra = contact.pos - body_a->get_pos();
    Vec2 rb = contact.pos - body_b->get_pos();
    Vec2 va = body_a->get_vel() + Vec2::cross(body_a->get_ang_vel(), ra);
    Vec2 vb = body_b->get_vel() + Vec2::cross(body_b->get_ang_vel(), rb);
    float vrel = (vb - va).dot(normal);
    // guard against already separating bodies
    if (vrel > 0.0f) continue;

    float ra_cross_n = ra.cross(normal);
    float rb_cross_n = rb.cross(normal);
    float a_ang_term = ra_cross_n * ra_cross_n * inv_inert_a;
    float b_ang_term = rb_cross_n * rb_cross_n * inv_inert_b;
    float denom = inv_mass_a + inv_mass_b + a_ang_term + b_ang_term;
    if (denom == 0.0f) continue;

    // currently using max(e1, e2) for restitution mixing
    float j = -(1.0f + std::max(body_a->get_restitution(), body_b->get_restitution())) * vrel / denom;

    body_a->apply_impulse(-j * normal, ra);
    body_b->apply_impulse(j * normal, rb);

    // recompute relative velocity for friction impulse
    va = body_a->get_vel() + Vec2::cross(body_a->get_ang_vel(), ra);
    vb = body_b->get_vel() + Vec2::cross(body_b->get_ang_vel(), rb);
    Vec2 vrel_vec = vb - va;
    Vec2 tangent = vrel_vec - normal * vrel_vec.dot(normal);
    float tnorm = tangent.norm();
    if (tnorm > 1e-6f) {
      tangent /= tnorm;

      float ra_cross_t = ra.cross(tangent);
      float rb_cross_t = rb.cross(tangent);
      float a_ang_term_t = ra_cross_t * ra_cross_t * inv_inert_a;
      float b_ang_term_t = rb_cross_t * rb_cross_t * inv_inert_b;
      float denom_t = inv_mass_a + inv_mass_b + a_ang_term_t + b_ang_term_t;
      if (denom_t != 0.0f) {
        float jt = -vrel_vec.dot(tangent) / denom_t;
        
        // clamp using Coulomb friction
        float mu = std::sqrt(body_a->get_friction() * body_b->get_friction());
        float max_j = mu * std::abs(j);
        jt = std::clamp(jt, -max_j, max_j);

        body_a->apply_impulse(-jt * tangent, ra);
        body_b->apply_impulse(jt * tangent, rb);
      }
    }

    // TODO: settle on a bias factor and slop for positional correction
    const float beta = 0.2f;
    const float slop = 0.005f;
    float inv_mass_sum = inv_mass_a + inv_mass_b;
    if (inv_mass_sum > 0.0f) {
      float sloppy_depth = std::max(contact.depth - slop, 0.0f);
      Vec2 correction = normal * sloppy_depth * beta / inv_mass_sum;
      body_a->set_pos(body_a->get_pos() - correction * inv_mass_a);
      body_b->set_pos(body_b->get_pos() + correction * inv_mass_b);
    }
  }
}

} // namespace fysics
