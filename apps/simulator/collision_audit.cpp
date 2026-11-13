// Step 9 collision-shape audit (docs/COLLISION_AUDIT.md, tools/collision-audit.py).
//
// `vex-sim-headless PROFILE collision-audit [key=value,...]` compares what a viewer
// sees (render geoms: groups 0-2, visible) with what touches (collision proxies that
// can meet the other side: a robot proxy that can touch a field object, or a field
// proxy that can touch the robot) by casting the same ray twice, once against each
// set, and comparing the first hits:
//
//   match       both hit within `margin_m` of each other
//   gap         the visible surface comes first and the proxy lies behind it by more
//               than margin_m: something approaching from there would visibly sink in
//   missing     the visible surface has no proxy behind it within `missing_m` (or none
//               at all on that ray): a visible part that nothing can touch
//   protrusion  the proxy is reached first, more than margin_m before any visible
//               surface (or with none on the ray): invisible reach
//
// Rays come from 12 horizontal and 2 vertical orthographic views of each audited
// object (grid spacing `grid_m`, so each ray stands for grid_m^2 of projected area),
// plus spherical probes from inside openings the outside views cannot see: the claw
// mouth between the grip bodies, a Goal's socket and a Cup's bore. The robot is
// audited at rest and at both ends of every mechanism command, alone on an empty
// floor; field objects are audited once per distinct kind on the profile's field.
//
// Nothing here changes the physics. It reads poses that the profile's own commands
// reach and casts rays against copies of the compiled model whose geom groups are
// relabelled, so the same mjData serves both sets.
#include "vexsim/simulation.hpp"
#include "vexsim/field.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
constexpr double pi = 3.14159265358979323846;
using Vec = std::array<double, 3>;
struct Options {
  std::map<std::string, std::string> values;
  double number(const std::string& key, double fallback) const {
    const auto found = values.find(key);
    if (found == values.end()) return fallback;
    size_t used = 0; const double value = std::stod(found->second, &used);
    if (used != found->second.size() || !std::isfinite(value)) throw std::runtime_error("collision-audit option " + key + " must be a finite number");
    return value;
  }
  std::string text(const std::string& key, const std::string& fallback) const {
    const auto found = values.find(key); return found == values.end() ? fallback : found->second;
  }
};
std::vector<std::string> split(const std::string& text, char by) {
  std::vector<std::string> out; std::stringstream s(text);
  for (std::string item; std::getline(s, item, by);) if (!item.empty()) out.push_back(item);
  return out;
}
std::string q(const std::string& s) {
  std::string out = "\"";
  for (char c : s) { if (c == '"' || c == '\\') out += '\\'; out += c; }
  return out + "\"";
}
std::string num(double v) {
  if (!std::isfinite(v)) return "null";
  std::ostringstream o; o.imbue(std::locale::classic()); o << std::setprecision(6) << v; return o.str();
}
bool descends(const mjModel* m, int body, int ancestor) {
  for (; body > 0; body = m->body_parentid[body]) if (body == ancestor) return true;
  return ancestor == 0 && body == 0;
}
bool visible(const mjModel* m, int g) {
  if (m->geom_group[g] > 2) return false;
  const float alpha = m->geom_matid[g] >= 0 && m->geom_rgba[4 * g + 3] == 1 ? m->mat_rgba[4 * m->geom_matid[g] + 3] : m->geom_rgba[4 * g + 3];
  return alpha > .01f;
}
bool meets(const mjModel* m, int g, int contype, int conaffinity) {
  return (m->geom_contype[g] & conaffinity) || (contype & m->geom_conaffinity[g]);
}

// One audited object: a set of bodies, and which geoms of it count as seen and as touching.
struct Target {
  std::string name, kind;
  std::set<int> bodies;
  std::vector<int> visual, collision;
  std::vector<Vec> probes;   // interior points for spherical probes
  std::vector<std::string> probe_names;
};

struct Hit { double distance{-1}; int geom{-1}; };
struct Tally {
  long rays{}, match{}, gap{}, missing{}, protrusion{}, protrusion_unseen{};
  double gap_max{}, protrusion_max{};
  double area_match{}, area_gap{}, area_missing{}, area_protrusion{};
  struct Worst { double size{}; std::string category, view; Vec local{}; };
  std::vector<Worst> worst;
  // Per view: rays and the signed proxy-minus-visible distance where both were hit
  // (positive: the proxy lies behind the visible surface).
  struct View { long rays{}, gap{}, missing{}, protrusion{}; long significant[5]{}; std::vector<double> delta; };
  // Error regions wide enough for a game piece (see tally()), by category 2..4.
  struct Significant { double area{}, max{}; long unbounded{}; std::vector<double> sizes; };
  std::map<int, Significant> significant;
  std::map<std::string, View> views;
  void record(const std::string& view, const char* category, double vis, double col, double cosine) {
    auto& v = views[view]; ++v.rays;
    if (category[0] == 'g') ++v.gap; else if (category[0] == 'm' && category[1] == 'i') ++v.missing; else if (category[0] == 'p') ++v.protrusion;

    if (vis >= 0 && col >= 0) v.delta.push_back((col - vis) * cosine);
  }
  void note(const Worst& w, size_t keep) {
    worst.push_back(w);
    // Measured offsets first, largest first; "nothing on the ray" entries after them.
    auto rank = [](double size) { return size < 1e8 ? size : -1.; };
    std::sort(worst.begin(), worst.end(), [&](const auto& a, const auto& b) { return rank(a.size) > rank(b.size); });
    if (worst.size() > keep) worst.resize(keep);
  }
};

class Caster {
 public:
  // Two copies of the model: one where only the target's visible geoms are in group 0,
  // and one where only its touching geoms are. Everything else moves to group 5.
  Caster(const mjModel* source, const Target& target) : vis_(mj_copyModel(nullptr, source), mj_deleteModel), col_(mj_copyModel(nullptr, source), mj_deleteModel) {
    for (int g = 0; g < source->ngeom; ++g) { vis_->geom_group[g] = 5; col_->geom_group[g] = 5; }
    for (int g : target.visual) vis_->geom_group[g] = 0;
    for (int g : target.collision) {
      col_->geom_group[g] = 0;
      // mj_ray skips fully transparent geoms; an invisible proxy is still a proxy.
      col_->geom_matid[g] = -1; col_->geom_rgba[4 * g + 3] = 1;
    }
  }
  std::pair<Hit, Hit> cast(const mjData* d, const Vec& from, const Vec& dir) const {
    const mjtByte groups[mjNGROUP] = {1, 0, 0, 0, 0, 0};
    Hit v, c;
    v.distance = mj_ray(vis_.get(), d, from.data(), dir.data(), groups, 1, -1, &v.geom);
    c.distance = mj_ray(col_.get(), d, from.data(), dir.data(), groups, 1, -1, &c.geom);
    return {v, c};
  }
 private:
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> vis_, col_;
};

struct BodyTally { std::map<int, Tally> by_body; };

Vec world_box_low(const mjModel* m, const mjData* d, const std::vector<int>& geoms, Vec& high) {
  Vec low{1e9, 1e9, 1e9}; high = {-1e9, -1e9, -1e9};
  for (int g : geoms) {
    const double* c = m->geom_aabb + 6 * g; const double* h = c + 3;
    const double* R = d->geom_xmat + 9 * g; const double* p = d->geom_xpos + 3 * g;
    for (int a = 0; a < 3; ++a) {
      double centre = p[a], half = 0;
      for (int k = 0; k < 3; ++k) { centre += R[3 * a + k] * c[k]; half += std::abs(R[3 * a + k]) * h[k]; }
      low[a] = std::min(low[a], centre - half); high[a] = std::max(high[a], centre + half);
    }
  }
  return low;
}

std::string dump_view;   // diagnostic: print every ray of this view to stderr
// One ray's verdict. Category: 0 nothing hit, 1 match, 2 gap, 3 missing, 4 protrusion.
struct Ray { int category{}, body{-1}; double size{}; bool unseen{}; double vis{-1}, col{-1}, cosine{1}; Vec local{}; };
// `vis_cos` and `col_cos` are |cos| of the angle between the ray and the visible and
// proxy surface normals (1 when unknown): an offset of t along an oblique ray is a
// surface separation of t*cos, which is what a piece or wall meets. Without it a 12 mm
// shell gap reads 24 mm from a view 60 degrees off its normal.
Ray classify(const mjModel* m, const mjData* d, const std::pair<Hit, Hit>& hits, const std::string& view,
             const Vec& from, const Vec& dir, double margin, double missing_m, double vis_cos = 1, double col_cos = 1) {
  const auto& [v, c] = hits;
  if (!dump_view.empty() && view == dump_view)
    std::cerr << from[0] << ' ' << from[1] << ' ' << from[2] << " vis " << v.distance << ' ' << (v.geom >= 0 ? mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[v.geom]) : "-")
              << " col " << c.distance << ' ' << (c.geom >= 0 ? mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[c.geom]) : "-") << '\n';
  Ray r; r.vis = v.distance; r.col = c.distance; r.cosine = v.distance <= c.distance ? vis_cos : col_cos;
  if (v.distance < 0 && c.distance < 0) return r;
  auto local = [&](int geom, double t) {
    const int b = m->geom_bodyid[geom];
    Vec p{from[0] + dir[0] * t, from[1] + dir[1] * t, from[2] + dir[2] * t}, out{};
    const double* R = d->xmat + 9 * b; const double* o = d->xpos + 3 * b;
    for (int a = 0; a < 3; ++a) out[a] = R[a] * (p[0] - o[0]) + R[3 + a] * (p[1] - o[1]) + R[6 + a] * (p[2] - o[2]);
    return out;
  };
  const double behind = (c.distance - v.distance) * vis_cos, ahead = (v.distance - c.distance) * col_cos;
  if (v.distance >= 0 && (c.distance < 0 || behind > missing_m)) {
    r.category = 3; r.body = m->geom_bodyid[v.geom]; r.size = c.distance < 0 ? 1e9 : behind; r.local = local(v.geom, v.distance);
  } else if (v.distance >= 0 && behind > margin) {
    r.category = 2; r.body = m->geom_bodyid[v.geom]; r.size = behind; r.local = local(v.geom, v.distance);
  } else if (c.distance >= 0 && (v.distance < 0 || ahead > margin)) {
    // A proxy with no visible surface anywhere further along the ray: a hole in the
    // render (a channel's hole pattern, an open section) or a proxy in empty space.
    r.category = 4; r.body = m->geom_bodyid[c.geom]; r.unseen = v.distance < 0;
    r.size = r.unseen ? 1e9 : ahead; r.local = local(c.geom, c.distance);
  } else {
    r.category = 1; r.body = m->geom_bodyid[v.geom];
  }
  return r;
}
const char* category_name(int c) { return c == 1 ? "match" : c == 2 ? "gap" : c == 3 ? "missing" : c == 4 ? "protrusion" : "none"; }

// Adds one ray to its body's tally. `significant` marks a ray whose whole
// neighbourhood on the view grid shares its category: an error region at least three
// grid cells across, wide enough for a Pin tip (35.6 mm) at the default 1 cm grid. A
// single cell is a bolt head, a cable or a hole in a channel, which no game piece can
// enter or catch on.
void tally(BodyTally& out, const Ray& r, double area, const std::string& view, bool significant, size_t keep) {
  if (r.category == 0) return;
  auto& t = out.by_body[r.body];
  ++t.rays;
  t.record(view, category_name(r.category), r.vis, r.col, r.cosine);
  switch (r.category) {
    case 1: ++t.match; t.area_match += area; return;
    case 2: ++t.gap; t.area_gap += area; t.gap_max = std::max(t.gap_max, r.size); break;
    case 3: ++t.missing; t.area_missing += area; break;
    case 4: ++t.protrusion; t.area_protrusion += area; if (r.unseen) ++t.protrusion_unseen; else t.protrusion_max = std::max(t.protrusion_max, r.size); break;
  }
  if (significant) {
    ++t.views[view].significant[r.category];
    auto& sig = t.significant[r.category];
    sig.area += area;
    if (r.size < 1e8) { sig.max = std::max(sig.max, r.size); sig.sizes.push_back(r.size); } else ++sig.unbounded;
    t.note({r.size, category_name(r.category), view, r.local}, keep);
  }
}

BodyTally audit(const mjModel* m, const mjData* d, const Target& target, double grid, double margin, double missing_m, size_t keep, int probe_rays) {
  BodyTally out;
  if (target.visual.empty() && target.collision.empty()) return out;
  Caster caster(m, target);
  std::vector<int> all = target.visual; all.insert(all.end(), target.collision.begin(), target.collision.end());
  Vec high, low = world_box_low(m, d, all, high);
  const Vec centre{(low[0] + high[0]) / 2, (low[1] + high[1]) / 2, (low[2] + high[2]) / 2};
  const double radius = std::hypot(high[0] - low[0], high[1] - low[1]) / 2 + grid;
  const double area = grid * grid;
  // One orthographic view: a grid of rays, then each ray judged with its neighbours.
  auto view_grid = [&](const std::string& name, int nu, int nv, const std::function<Vec(int, int)>& origin, const Vec& dir) {
    const auto at = [nv](int i, int j) { return static_cast<size_t>(i * nv + j); };
    std::vector<std::pair<Hit, Hit>> hits(static_cast<size_t>(nu * nv));
    std::vector<Vec> origins(hits.size());
    for (int i = 0; i < nu; ++i) for (int j = 0; j < nv; ++j) { origins[at(i, j)] = origin(i, j); hits[at(i, j)] = caster.cast(d, origins[at(i, j)], dir); }
    // |cos| of the incidence on the visible (proxy) surface, from the hit points of the
    // neighbouring rays on the same surface; 1 when the neighbourhood cannot tell.
    const auto incidence = [&](int i, int j, bool proxy) {
      const auto point = [&](int a, int b, Vec& p) {
        if (a < 0 || b < 0 || a >= nu || b >= nv) return false;
        const Hit& h = proxy ? hits[at(a, b)].second : hits[at(a, b)].first;
        if (h.distance < 0) return false;
        for (int k = 0; k < 3; ++k) p[k] = origins[at(a, b)][k] + dir[k] * h.distance;
        return true;
      };
      Vec c;
      if (!point(i, j, c)) return 1.;
      const auto near = [&](const Vec& p) { return std::hypot(p[0] - c[0], p[1] - c[1], p[2] - c[2]) < 4 * grid; };
      const auto tangent = [&](int a1, int b1, int a2, int b2, Vec& t) {
        Vec p, q; const bool hp = point(a1, b1, p) && near(p), hq = point(a2, b2, q) && near(q);
        if (!hp && !hq) return false;
        const Vec& from = hq ? q : c; const Vec& to = hp ? p : c;
        for (int k = 0; k < 3; ++k) t[k] = to[k] - from[k];
        return true;
      };
      Vec tu, tv;
      if (!tangent(i + 1, j, i - 1, j, tu) || !tangent(i, j + 1, i, j - 1, tv)) return 1.;
      const Vec n{tu[1] * tv[2] - tu[2] * tv[1], tu[2] * tv[0] - tu[0] * tv[2], tu[0] * tv[1] - tu[1] * tv[0]};
      const double length = std::hypot(n[0], n[1], n[2]);
      if (length < 1e-12) return 1.;
      // Floor at 0.25 (75 degrees): beyond that the neighbours straddle an edge.
      return std::max(.25, std::abs(n[0] * dir[0] + n[1] * dir[1] + n[2] * dir[2]) / length);
    };
    std::vector<Ray> rays(hits.size());
    for (int i = 0; i < nu; ++i) for (int j = 0; j < nv; ++j)
      rays[at(i, j)] = classify(m, d, hits[at(i, j)], name, origins[at(i, j)], dir, margin, missing_m, incidence(i, j, false), incidence(i, j, true));
    for (int i = 0; i < nu; ++i) for (int j = 0; j < nv; ++j) {
      const Ray& r = rays[static_cast<size_t>(i * nv + j)];
      bool significant = r.category >= 2;
      // A ray with nothing at all on one side (no proxy behind a visible part, or no
      // visible part behind a proxy) usually runs down the inside of a hollow channel
      // or through an open channel end. Only an opening at least 5 cells across, wider
      // than a Pin tip, is a real phantom proxy or untouchable part.
      const bool unbounded = r.size >= 1e8;
      const int reach = unbounded ? 2 : 1;
      for (int di = -reach; di <= reach && significant; ++di) for (int dj = -reach; dj <= reach && significant; ++dj) {
        const int a = i + di, b = j + dj;
        if (a < 0 || b < 0 || a >= nu || b >= nv) { significant = false; break; }
        const Ray& n = rays[static_cast<size_t>(a * nv + b)];
        if (n.category != r.category || (unbounded && n.size < 1e8)) significant = false;
      }
      tally(out, r, area, name, significant, keep);
    }
  };
  // Horizontal orthographic views every 30 degrees.
  const int nu = static_cast<int>(std::floor(2 * radius / grid)) + 1;
  const int nz = static_cast<int>(std::floor((high[2] - low[2] + grid) / grid)) + 1;
  for (int k = 0; k < 12; ++k) {
    const double a = k * pi / 6;
    const Vec dir{std::cos(a), std::sin(a), 0}, side{-std::sin(a), std::cos(a), 0};
    std::ostringstream view; view << "from " << (k * 30 + 180) % 360 << " deg";
    view_grid(view.str(), nu, nz, [&](int i, int j) {
      const double u = -radius + i * grid, z = low[2] - grid / 2 + j * grid;
      return Vec{centre[0] - dir[0] * (radius + .05) + side[0] * u, centre[1] - dir[1] * (radius + .05) + side[1] * u, z};
    }, dir);
  }
  // Top and bottom views.
  const int nx = static_cast<int>(std::floor((high[0] - low[0] + grid) / grid)) + 1;
  const int ny = static_cast<int>(std::floor((high[1] - low[1] + grid) / grid)) + 1;
  for (int k = 0; k < 2; ++k) {
    const Vec dir{0, 0, k ? 1. : -1.};
    view_grid(k ? "from below" : "from above", nx, ny, [&](int i, int j) {
      return Vec{low[0] - grid / 2 + i * grid, low[1] - grid / 2 + j * grid, k ? low[2] - .05 : high[2] + .05};
    }, dir);
  }
  // Spherical probes from inside openings. Area per ray: a 5 cm sphere split evenly.
  // Probe rays have no grid neighbours; each counts, since an opening is where a
  // piece is meant to go.
  for (size_t p = 0; p < target.probes.size(); ++p) {
    const double golden = pi * (3 - std::sqrt(5.));
    const std::string name = "probe " + target.probe_names[p];
    for (int i = 0; i < probe_rays; ++i) {
      const double z = 1 - 2 * (i + .5) / probe_rays, r = std::sqrt(1 - z * z), a = golden * i;
      const Vec dir{r * std::cos(a), r * std::sin(a), z};
      const double per = 4 * pi * .05 * .05 / probe_rays;
      const auto hits = caster.cast(d, target.probes[p], dir);
      // No grid neighbours here: two rays 0.5 degrees to either side give the
      // tangents of each surface hit, as the grid neighbours do for the views.
      Vec u{-dir[1], dir[0], 0};
      if (std::hypot(u[0], u[1]) < 1e-6) u = {1, 0, 0};
      { const double n = std::hypot(u[0], u[1], u[2]); for (auto& x : u) x /= n; }
      const Vec v{dir[1] * u[2] - dir[2] * u[1], dir[2] * u[0] - dir[0] * u[2], dir[0] * u[1] - dir[1] * u[0]};
      const double tilt = .5 * pi / 180;
      Vec du, dv;
      for (int k = 0; k < 3; ++k) { du[k] = dir[k] + tilt * u[k]; dv[k] = dir[k] + tilt * v[k]; }
      const auto hu = caster.cast(d, target.probes[p], du), hv = caster.cast(d, target.probes[p], dv);
      const auto incidence = [&](double t0, double tu, double tv) {
        if (t0 < 0 || tu < 0 || tv < 0) return 1.;
        Vec a, b;
        for (int k = 0; k < 3; ++k) { a[k] = du[k] * tu - dir[k] * t0; b[k] = dv[k] * tv - dir[k] * t0; }
        // Neighbours on another surface (an edge) leave the estimate unknown.
        if (std::hypot(a[0], a[1], a[2]) > 4 * t0 * tilt / .25 || std::hypot(b[0], b[1], b[2]) > 4 * t0 * tilt / .25) return 1.;
        const Vec n{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
        const double length = std::hypot(n[0], n[1], n[2]);
        if (length < 1e-15) return 1.;
        return std::max(.25, std::abs(n[0] * dir[0] + n[1] * dir[1] + n[2] * dir[2]) / length);
      };
      const Ray ray = classify(m, d, hits, name, target.probes[p], dir, margin, missing_m,
                               incidence(hits.first.distance, hu.first.distance, hv.first.distance),
                               incidence(hits.second.distance, hu.second.distance, hv.second.distance));
      tally(out, ray, per, name, ray.category >= 2, keep);
    }
  }
  return out;
}

std::string cost_json(const mjModel* m, const Target& t) {
  std::map<std::string, int> types;
  int hull_vertices = 0;
  for (int g : t.collision) {
    static const char* names[] = {"plane", "hfield", "sphere", "capsule", "ellipsoid", "cylinder", "box", "mesh", "sdf"};
    const int type = m->geom_type[g];
    ++types[type >= 0 && type <= 8 ? names[type] : "other"];
    if (type == mjGEOM_MESH) {
      const int mesh = m->geom_dataid[g];
      // The convex hull MuJoCo collides with, when it was computed; else every vertex.
      const int graph = m->mesh_graphadr[mesh];
      hull_vertices += graph >= 0 ? m->mesh_graph[graph] : m->mesh_vertnum[mesh];
    }
  }
  std::ostringstream o;
  o << "{\"proxies\":" << t.collision.size() << ",\"render_geoms\":" << t.visual.size() << ",\"types\":{";
  bool first = true;
  for (const auto& [k, v] : types) { o << (first ? "" : ",") << q(k) << ":" << v; first = false; }
  o << "},\"mesh_hull_vertices\":" << hull_vertices << "}";
  return o.str();
}

std::string tally_json(const mjModel* m, const BodyTally& tally) {
  std::ostringstream o; o << "{";
  bool first = true;
  for (const auto& [body, t] : tally.by_body) {
    o << (first ? "" : ",") << q(mj_id2name(m, mjOBJ_BODY, body) ? mj_id2name(m, mjOBJ_BODY, body) : ("body" + std::to_string(body))) << ":{"
      << "\"rays\":" << t.rays << ",\"match\":" << t.match << ",\"gap\":" << t.gap << ",\"missing\":" << t.missing
      << ",\"protrusion\":" << t.protrusion << ",\"protrusion_unseen\":" << t.protrusion_unseen
      << ",\"gap_max_m\":" << num(t.gap_max) << ",\"protrusion_max_m\":" << num(t.protrusion_max)
      << ",\"area_m2\":{\"match\":" << num(t.area_match) << ",\"gap\":" << num(t.area_gap) << ",\"missing\":" << num(t.area_missing)
      << ",\"protrusion\":" << num(t.area_protrusion) << "},\"significant\":{";
    for (int c = 2; c <= 4; ++c) {
      auto found = t.significant.find(c);
      Tally::Significant sig = found == t.significant.end() ? Tally::Significant{} : found->second;
      double median = std::numeric_limits<double>::quiet_NaN();
      if (!sig.sizes.empty()) { std::nth_element(sig.sizes.begin(), sig.sizes.begin() + sig.sizes.size() / 2, sig.sizes.end()); median = sig.sizes[sig.sizes.size() / 2]; }
      o << (c > 2 ? "," : "") << q(category_name(c)) << ":{\"area_m2\":" << num(sig.area) << ",\"max_m\":" << num(sig.max)
        << ",\"median_m\":" << num(median) << ",\"unbounded_rays\":" << sig.unbounded << "}";
    }
    o << "},\"views\":{";
    bool first_view = true;
    for (auto [name, v] : t.views) {
      double median = std::numeric_limits<double>::quiet_NaN();
      if (!v.delta.empty()) { std::nth_element(v.delta.begin(), v.delta.begin() + v.delta.size() / 2, v.delta.end()); median = v.delta[v.delta.size() / 2]; }
      o << (first_view ? "" : ",") << q(name) << ":{\"rays\":" << v.rays << ",\"gap\":" << v.gap << ",\"missing\":" << v.missing
        << ",\"protrusion\":" << v.protrusion << ",\"significant\":{\"gap\":" << v.significant[2] << ",\"missing\":" << v.significant[3]
        << ",\"protrusion\":" << v.significant[4] << "},\"median_offset_m\":" << num(median) << "}";
      first_view = false;
    }
    o << "},\"worst\":[";
    for (size_t i = 0; i < t.worst.size(); ++i) {
      const auto& w = t.worst[i];
      o << (i ? "," : "") << "{\"category\":" << q(w.category) << ",\"size_m\":" << (w.size >= 1e8 ? "null" : num(w.size)) << ",\"view\":" << q(w.view)
        << ",\"body_local_m\":[" << num(w.local[0]) << "," << num(w.local[1]) << "," << num(w.local[2]) << "]}";
    }
    o << "]}";
    first = false;
  }
  return o.str() + "}";
}
}  // namespace

std::string run_collision_audit(vexsim::Config config, const std::string& option_list) {
  using vexsim::ActionCommand;
  using vexsim::Command;
  Options opt;
  {
    static const std::set<std::string> keys{"target", "grid_m", "margin_m", "missing_m", "poses", "settle_s", "probe", "probe_rays", "worst", "timing_steps", "objects", "dump", "field"};
    for (const auto& item : split(option_list, ',')) {
      const auto eq = item.find('=');
      if (eq == std::string::npos || !keys.count(item.substr(0, eq))) throw std::runtime_error("unknown collision-audit option: " + item);
      opt.values[item.substr(0, eq)] = item.substr(eq + 1);
    }
  }
  const std::string which = opt.text("target", "all");
  dump_view = opt.text("dump", "");
  // field=PATH audits that field file instead of (or in the absence of) the profile's.
  if (opt.values.count("field")) {
    config.field = vexsim::load_field(opt.text("field", ""));
    config.has_field = true;
    config.field_side_m = config.field.field_side_m;
  }
  if (which != "all" && which != "robot" && which != "field") throw std::runtime_error("target must be all, robot or field");
  const double grid = opt.number("grid_m", .01), margin = opt.number("margin_m", .005), missing_m = opt.number("missing_m", .025);
  const double settle = opt.number("settle_s", 2.5);
  const int probe_rays = static_cast<int>(opt.number("probe_rays", 2000));
  const size_t keep = static_cast<size_t>(opt.number("worst", 3));
  const int timing_steps = static_cast<int>(opt.number("timing_steps", 500));
  if (grid < .002 || grid > .1) throw std::runtime_error("grid_m must be in [0.002, 0.1]");
  if (margin <= 0 || missing_m <= margin) throw std::runtime_error("need 0 < margin_m < missing_m");

  std::ostringstream out; out.imbue(std::locale::classic());
  out << "{\"profile\":" << q(config.name) << ",\"grid_m\":" << num(grid) << ",\"margin_m\":" << num(margin)
      << ",\"missing_m\":" << num(missing_m) << ",\"render_meshes\":" << config.visual_meshes.size();
  const int field_contype = 16, field_conaffinity = 31;   // what every field structure and piece uses

  // ---------------- Robot, alone on the floor, at each pose its commands reach.
  if (which != "field") {
    auto bare = config; bare.has_field = false;
    vexsim::Simulation sim(bare);
    const auto* m = sim.model();
    const int chassis = mj_name2id(m, mjOBJ_BODY, "chassis");
    if (chassis < 0) throw std::runtime_error("model has no chassis body");
    Target robot; robot.name = "robot"; robot.kind = "robot";
    for (int b = 1; b < m->nbody; ++b) if (descends(m, b, chassis)) robot.bodies.insert(b);
    for (int g = 0; g < m->ngeom; ++g) {
      if (!robot.bodies.count(m->geom_bodyid[g])) continue;
      if (visible(m, g)) robot.visual.push_back(g);
      if (meets(m, g, field_contype, field_conaffinity)) robot.collision.push_back(g);
    }
    // Poses: rest, then each command at both ends, then the lift's ends with every
    // other command at both ends (the lift and claw end poses Steps 6-7 used).
    std::vector<std::string> commands;
    for (const auto& b : config.bodies) if (!b.command.empty() && std::find(commands.begin(), commands.end(), b.command) == commands.end()) commands.push_back(b.command);
    std::string lift_command;
    for (const auto& b : config.bodies) if (b.joint == "slide" && !b.command.empty()) { lift_command = b.command; break; }
    struct Pose { std::string name; std::vector<std::pair<std::string, double>> held; };
    std::vector<Pose> poses{{"rest", {}}};
    for (const auto& c : commands) for (double s : {1., -1.}) poses.push_back({c + (s > 0 ? "+" : "-"), {{c, s}}});
    if (!lift_command.empty())
      for (const auto& c : commands) if (c != lift_command) for (double s : {1., -1.})
        poses.push_back({lift_command + "+ " + c + (s > 0 ? "+" : "-"), {{lift_command, 1}, {c, s}}});
    const auto wanted = split(opt.text("poses", "all"), ';');
    const bool all_poses = wanted.size() == 1 && wanted[0] == "all";
    // Interior probes: between the grip bodies (one-way clutched flex wheels, else the
    // jaws), and any given as NAME=BODY@x:y:z.
    std::vector<std::pair<std::string, std::pair<int, Vec>>> probe_specs;
    {
      std::vector<int> grips;
      for (const auto& b : config.bodies) if (!b.ratchet_from.empty()) grips.push_back(mj_name2id(m, mjOBJ_BODY, b.name.c_str()));
      // Mirrored grip wheels follow the clutched one through a link; else take the
      // bodies with round grip proxies (flex wheels).
      for (const auto& b : config.bodies)
        for (int g : std::vector<int>(grips)) if (b.linked_to == mj_id2name(m, mjOBJ_BODY, g)) grips.push_back(mj_name2id(m, mjOBJ_BODY, b.name.c_str()));
      if (grips.size() < 2) {
        grips.clear();
        for (const auto& b : config.bodies) if (!b.collision_cylinders.empty()) grips.push_back(mj_name2id(m, mjOBJ_BODY, b.name.c_str()));
      }
      if (grips.size() >= 2) probe_specs.push_back({"claw mouth", {-2, {}}});
      for (const auto& spec : split(opt.text("probe", ""), ';')) {
        const auto eq = spec.find('='), at = spec.find('@');
        if (eq == std::string::npos || at == std::string::npos || at < eq) throw std::runtime_error("probe must be NAME=BODY@x:y:z");
        const auto xyz = split(spec.substr(at + 1), ':');
        const int b = mj_name2id(m, mjOBJ_BODY, spec.substr(eq + 1, at - eq - 1).c_str());
        if (xyz.size() != 3 || b < 0) throw std::runtime_error("probe must be NAME=BODY@x:y:z on a known body: " + spec);
        probe_specs.push_back({spec.substr(0, eq), {b, {std::stod(xyz[0]), std::stod(xyz[1]), std::stod(xyz[2])}}});
      }
      out << ",\"robot\":{\"cost\":" << cost_json(m, robot) << ",\"bodies\":{";
      bool first = true;
      for (int b : robot.bodies) {
        Target one; one.bodies = {b};
        for (int g : robot.visual) if (m->geom_bodyid[g] == b) one.visual.push_back(g);
        for (int g : robot.collision) if (m->geom_bodyid[g] == b) one.collision.push_back(g);
        out << (first ? "" : ",") << q(mj_id2name(m, mjOBJ_BODY, b)) << ":" << cost_json(m, one); first = false;
      }
      out << "},\"poses\":[";
      std::vector<int> grip_bodies = grips;
      bool first_pose = true;
      for (const auto& pose : poses) {
        if (!all_poses && std::find(wanted.begin(), wanted.end(), pose.name) == wanted.end()) continue;
        sim.reset();
        Command c{};
        for (const auto& [name, value] : pose.held) c.actions.push_back(ActionCommand{name, value, false, 0, false});
        const int steps = static_cast<int>(std::lround(settle / config.timestep_s));
        for (int i = 0; i < steps; ++i) sim.step(c);
        const auto* d = sim.data();
        robot.probes.clear(); robot.probe_names.clear();
        for (const auto& [name, where] : probe_specs) {
          Vec p{};
          if (where.first == -2) {
            for (int b : grip_bodies) for (int a = 0; a < 3; ++a) p[a] += d->xpos[3 * b + a] / grip_bodies.size();
          } else {
            const double* R = d->xmat + 9 * where.first; const double* o = d->xpos + 3 * where.first;
            for (int a = 0; a < 3; ++a) p[a] = o[a] + R[3 * a] * where.second[0] + R[3 * a + 1] * where.second[1] + R[3 * a + 2] * where.second[2];
          }
          robot.probes.push_back(p); robot.probe_names.push_back(name);
        }
        const auto tally = audit(m, d, robot, grid, margin, missing_m, keep, probe_rays);
        std::ostringstream joints;
        for (const auto& b : config.bodies) {
          const int body = mj_name2id(m, mjOBJ_BODY, b.name.c_str());
          if (body < 0 || m->body_jntnum[body] < 1) continue;
          const int j = m->body_jntadr[body];
          const double value = d->qpos[m->jnt_qposadr[j]] * (m->jnt_type[j] == mjJNT_HINGE ? 180 / pi : 1);
          joints << (joints.tellp() > 0 ? "," : "") << q(b.name) << ":" << num(value);
        }
        out << (first_pose ? "" : ",") << "{\"pose\":" << q(pose.name) << ",\"joints\":{" << joints.str() << "},\"probes\":[";
        for (size_t i = 0; i < robot.probes.size(); ++i)
          out << (i ? "," : "") << "{\"name\":" << q(robot.probe_names[i]) << ",\"world_m\":[" << num(robot.probes[i][0]) << "," << num(robot.probes[i][1]) << "," << num(robot.probes[i][2]) << "]}";
        out << "],\"bodies\":" << tally_json(m, tally) << "}";
        first_pose = false;
      }
      out << "]";
    }
    // Proxy cost: physics time per step at rest, alone and with its contacts.
    sim.reset();
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < timing_steps; ++i) sim.step(Command{});
    const double per = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() / std::max(1, timing_steps);
    out << ",\"step_ms_alone\":" << num(per * 1e3) << ",\"contacts_at_rest\":" << sim.data()->ncon << "}";
  }

  // ---------------- Field objects, once per distinct kind.
  if (which != "robot" && config.has_field) {
    vexsim::Simulation sim(config);
    for (int i = 0; i < static_cast<int>(std::lround(.5 / config.timestep_s)); ++i) sim.step(Command{});
    const auto* m = sim.model(); const auto* d = sim.data();
    std::vector<Target> targets;
    std::set<std::string> seen;
    auto add = [&](const std::string& name, const std::string& kind, const std::string& key) {
      if (seen.count(key)) return;
      const int root = mj_name2id(m, mjOBJ_BODY, (name + "_mount").c_str()) >= 0 ? mj_name2id(m, mjOBJ_BODY, (name + "_mount").c_str())
                                                                               : mj_name2id(m, mjOBJ_BODY, name.c_str());
      if (root < 0) return;
      seen.insert(key);
      Target t; t.name = name; t.kind = kind;
      for (int b = 1; b < m->nbody; ++b) if (descends(m, b, root)) t.bodies.insert(b);
      for (int g = 0; g < m->ngeom; ++g) {
        if (!t.bodies.count(m->geom_bodyid[g])) continue;
        if (visible(m, g)) t.visual.push_back(g);
        if (m->geom_contype[g] || m->geom_conaffinity[g]) t.collision.push_back(g);
      }
      targets.push_back(std::move(t));
    };
    const auto& f = config.field;
    for (const auto& s : f.structures) {
      std::ostringstream key; key << s.shape << " " << s.size_m[0] << "x" << s.size_m[1] << "x" << s.size_m[2];
      add(s.name, s.shape, key.str());
    }
    for (const auto& t : f.toggles) add(t.name, "toggle", "toggle");
    for (size_t i = 0; i < f.pieces.size(); ++i) {
      const auto* type = f.find_type(f.pieces[i].type);
      add("piece" + std::to_string(i), type ? type->shape : f.pieces[i].type, "piece " + f.pieces[i].type);
    }
    const auto only = split(opt.text("objects", "all"), ';');
    const bool all_objects = only.size() == 1 && only[0] == "all";
    out << ",\"field\":[";
    bool first = true;
    for (auto& t : targets) {
      if (!all_objects && std::find(only.begin(), only.end(), t.kind) == only.end() && std::find(only.begin(), only.end(), t.name) == only.end()) continue;
      // Interior probes: a Goal's socket axis 40 mm above its seat, a Cup's bore.
      const int root = *t.bodies.begin();
      if (t.kind == "override_goal") {
        Vec high; world_box_low(m, d, t.collision, high);
        t.probes.push_back({d->xpos[3 * root], d->xpos[3 * root + 1], high[2] - .04}); t.probe_names.push_back("socket");
      } else if (t.kind == "override_cup") {
        t.probes.push_back({d->xpos[3 * root], d->xpos[3 * root + 1], d->xpos[3 * root + 2]}); t.probe_names.push_back("bore");
      }
      const auto tally = audit(m, d, t, std::min(grid, .005), margin, missing_m, keep, probe_rays);
      out << (first ? "" : ",") << "{\"object\":" << q(t.name) << ",\"kind\":" << q(t.kind) << ",\"cost\":" << cost_json(m, t)
          << ",\"bodies\":" << tally_json(m, tally) << "}";
      first = false;
    }
    out << "]";
    vexsim::Simulation timed(config);
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < timing_steps; ++i) timed.step(Command{});
    const double per = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() / std::max(1, timing_steps);
    out << ",\"step_ms_with_field\":" << num(per * 1e3) << ",\"contacts_with_field\":" << timed.data()->ncon;
  }
  out << "}";
  return out.str();
}
