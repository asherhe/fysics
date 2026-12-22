#include "world_impl.hpp"

namespace fysics {

void World::Impl::resolve_collisions(const std::vector<detail::Contact> contacts) {
  for (const detail::Contact& contact : contacts) {
    detail::BodyImpl* body_a = contact.bodyA;
    detail::BodyImpl* body_b = contact.bodyB;

    Vec2 ra = contact.pos - body_a->get_pos();
    Vec2 rb = contact.pos - body_b->get_pos();
    Vec2 va = body_a->get_vel() + Vec2::cross(body_a->get_ang_vel(), ra);
    Vec2 vb = body_b->get_vel() + Vec2::cross(body_b->get_ang_vel(), rb);
    float vrel = (vb - va).dot(contact.normal);
    // guard against already separating bodies
    if (vrel > 0.0f) continue;

    float ra_cross_n = ra.cross(contact.normal);
    float rb_cross_n = rb.cross(contact.normal);
    float a_ang_term = ra_cross_n * ra_cross_n * body_a->get_inv_inertia();
    float b_ang_term = rb_cross_n * rb_cross_n * body_b->get_inv_inertia();
    float denom = body_a->get_inv_mass() + body_b->get_inv_mass() + a_ang_term + b_ang_term;
    if (denom == 0.0f) continue;

    // TODO: add proper restitution
    float e = 0.8f;
    float j = -(1.0f + e) * vrel / denom;
    Vec2 j_vec = j * contact.normal;

    body_a->set_vel(body_a->get_vel() - j_vec * body_a->get_inv_mass());
    body_b->set_vel(body_b->get_vel() + j_vec * body_b->get_inv_mass());
    body_a->set_ang_vel(body_a->get_ang_vel() - ra.cross(j_vec) * body_a->get_inv_inertia());
    body_b->set_ang_vel(body_b->get_ang_vel() + rb.cross(j_vec) * body_b->get_inv_inertia());
  }
}

} // namespace fysics
