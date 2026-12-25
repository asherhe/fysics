#include "bvh.hpp"

namespace fysics::detail {

bool aabb_overlap(const AABB& a, const AABB& b) {
  if (a.max.x < b.min.x || b.max.x < a.min.x || 
      a.max.y < b.min.y || b.max.y < a.min.y) {
    return false;
  }
  return true;
}

AABB aabb_union(const AABB& a, const AABB& b) {
  Vec2 min = Vec2(std::min(a.min.x, b.min.x), std::min(a.min.y, b.min.y));
  Vec2 max = Vec2(std::max(a.max.x, b.max.x), std::max(a.max.y, b.max.y));
  return AABB{min, max};
}

void Bvh::build(std::vector<std::pair<Id, AABB>>& bodies) {
  std::size_t n = bodies.size();
  std::vector<Node> all_nodes = std::vector<Node>(2*n-1);
  for (std::size_t i = n; i < 2*n; ++i) {
    all_nodes[i] = Node{bodies[i].second, (TreeIndex)-1, (TreeIndex)-1, (TreeIndex)-1, 0};
  }
  for (std::size_t i = n-1; i > 0; --i) {
    AABB merged_aabb = aabb_union(all_nodes[2*i].box, all_nodes[2*i+1].box);
    std::uint32_t h = std::max(all_nodes[2*i].height, all_nodes[2*i+1].height) + 1;
    all_nodes[i] = Node{merged_aabb, 2*i, 2*i+1, (TreeIndex)-1, h};
    all_nodes[2*i].parent = all_nodes[2*i+1].parent = i;
  }
  
  nodes = std::vector<Node>(all_nodes.begin(), all_nodes.begin() + n);
  leaves = std::vector<Leaf>(n);
  for (std::size_t i = 0; i < n; ++i) {
    leaves[i] = {bodies[i].first, bodies[i].second};
  }
}

void Bvh::clear() {

}

void Bvh::query_pairs(std::vector<std::pair<Id, Id>>& ids) const {

}

} // namespace fysics::detail