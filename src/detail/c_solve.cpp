#include "world_impl.hpp"

namespace fysics {

void World::Impl::resolve_collisions(const std::vector<detail::Contact> contacts) {
  for (const detail::Contact& contact : contacts) {
    detail::BodyImpl* body_a = contact.bodyA;
    detail::BodyImpl* body_b = contact.bodyB;
    const Vec2& normal = contact.normal;
    float inv_mass_a = body_a->get_inv_mass();
    float inv_mass_b = body_b->get_inv_mass();

    Vec2 ra = contact.pos - body_a->get_pos();
    Vec2 rb = contact.pos - body_b->get_pos();
    Vec2 va = body_a->get_vel() + Vec2::cross(body_a->get_ang_vel(), ra);
    Vec2 vb = body_b->get_vel() + Vec2::cross(body_b->get_ang_vel(), rb);
    float vrel = (vb - va).dot(normal);
    // guard against already separating bodies
    if (vrel > 0.0f) continue;

    float ra_cross_n = ra.cross(normal);
    float rb_cross_n = rb.cross(normal);
    float a_ang_term = ra_cross_n * ra_cross_n * body_a->get_inv_inertia();
    float b_ang_term = rb_cross_n * rb_cross_n * body_b->get_inv_inertia();
    float denom = inv_mass_a + inv_mass_b + a_ang_term + b_ang_term;
    if (denom == 0.0f) continue;

    // currently using max(e1, e2) for restitution mixing
    float j = -(1.0f + std::max(body_a->get_restitution(), body_b->get_restitution())) * vrel / denom;
    Vec2 j_vec = j * normal;

    body_a->apply_impulse(-j_vec, ra);
    body_b->apply_impulse(j_vec, rb);

    // TODO: settle on a bias factor for positional correction
    float beta = 0.02;
    Vec2 correction = normal * contact.depth * beta / (inv_mass_a + inv_mass_b);
    body_a->set_pos(body_a->get_pos() - correction * inv_mass_a);
    body_b->set_pos(body_b->get_pos() + correction * inv_mass_b);
  }
}

} // namespace fysics
