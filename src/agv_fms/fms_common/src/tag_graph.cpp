#include "fms_common/tag_graph.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace fms_common
{
std::size_t TagGraph::wp(int tag) const
{
  auto it = tag_to_wp.find(tag);
  if (it == tag_to_wp.end()) {
    throw std::out_of_range("tag " + std::to_string(tag) + " is not in the tag graph");
  }
  return it->second;
}

int TagGraph::nearest_tag(double x, double y) const
{
  int best = -1;
  double d = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < xy.size(); ++i) {
    const double di = std::hypot(xy[i].x() - x, xy[i].y() - y);
    if (di < d) {d = di; best = wp_to_tag[i];}
  }
  return best;
}

double TagGraph::distance(int a, int b) const
{
  return (xy[wp(a)] - xy[wp(b)]).norm();
}

TagGraph load_tag_graph(const std::string & path, const std::string & map_name)
{
  const YAML::Node d = YAML::LoadFile(path);
  TagGraph g;
  g.map_name = map_name;
  for (const auto & n : d["nodes"]) {
    const int tag = n.first.as<int>();
    const Eigen::Vector2d p(n.second["x"].as<double>(), n.second["y"].as<double>());
    auto & w = g.graph.add_waypoint(map_name, p);
    g.tag_to_wp[tag] = w.index();
    g.wp_to_tag.push_back(tag);
    g.xy.push_back(p);
    g.graph.add_key("tag_" + std::to_string(tag), w.index());
  }
  for (const auto & e : d["edges"]) {
    const std::size_t a = g.wp(e["from"].as<int>()), b = g.wp(e["to"].as<int>());
    g.graph.add_lane(a, b);
    g.graph.add_lane(b, a);      // bidirectional: one lane each way
  }
  if (d["docks"] && d["docks"]["robots"]) {
    for (const auto & r : d["docks"]["robots"]) {
      const int tag = r.second["tag"].as<int>();
      g.robot_dock[r.first.as<std::string>()] = tag;
      g.graph.get_waypoint(g.wp(tag)).set_charger(true).set_parking_spot(true);
    }
  }
  return g;
}
}  // namespace fms_common
