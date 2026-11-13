#include "vexsim/field.hpp"
#include "vexsim/override_geometry.hpp"
#include <json.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <locale>
#include <set>
#include <sstream>
#include <stdexcept>

namespace vexsim {
namespace {
constexpr double pi = 3.14159265358979323846;
void finite(const std::array<double,3>& values, const char* what) {
  for (double v : values)
    if (!std::isfinite(v) || std::abs(v) > 10) throw std::runtime_error(std::string(what) + " must be finite and within +/-10 m");
}
void positive(const std::array<double,3>& values, const char* what) {
  for (double v : values)
    if (!std::isfinite(v) || v <= 0 || v > 10) throw std::runtime_error(std::string(what) + " must be positive and at most 10 m");
}
void colour(const std::array<double,4>& rgba) {
  for (double v : rgba) if (!std::isfinite(v) || v < 0 || v > 1) throw std::runtime_error("rgba must be within [0,1]");
}
std::array<double,3> read3(const nlohmann::json& j, const char* key, std::array<double,3> fallback) {
  return j.contains(key) ? j.at(key).get<std::array<double,3>>() : fallback;
}
std::array<double,4> read4(const nlohmann::json& j, const char* key, std::array<double,4> fallback) {
  return j.contains(key) ? j.at(key).get<std::array<double,4>>() : fallback;
}
}
const PieceType* Field::find_type(const std::string& name) const {
  for (const auto& type : piece_types) if (type.name == name) return &type;
  return nullptr;
}
std::vector<std::string> Field::unconfirmed() const {
  std::vector<std::string> names;
  for (const auto& type : piece_types) if (!type.confirmed) names.push_back("piece " + type.name);
  for (const auto& s : structures) if (!s.confirmed) names.push_back("structure " + s.name);
  for (const auto& t : toggles) if (!t.confirmed) names.push_back("toggle " + t.name);
  for (const auto& z : zones) if (!z.confirmed) names.push_back("zone " + z.name);
  return names;
}
void Field::validate() const {
  if (!std::isfinite(field_side_m) || field_side_m <= 0 || field_side_m > 20)
    throw std::runtime_error("field_side_m must be positive and at most 20 m");
  if (!std::isfinite(skills_duration_s) || skills_duration_s <= 0 || skills_duration_s > 600)
    throw std::runtime_error("skills duration_s must be in (0, 600] seconds");
  if (skills_alliance != "red" && skills_alliance != "blue")
    throw std::runtime_error("skills alliance must be red or blue");
  if (piece_types.size() > 12) throw std::runtime_error("at most 12 game piece types are supported");
  if (pieces.size() > 120) throw std::runtime_error("at most 120 game pieces are supported");
  if (structures.size() > 64) throw std::runtime_error("at most 64 structures are supported");
  if (toggles.size() > 16) throw std::runtime_error("at most 16 toggles are supported");
  if (zones.size() > 24) throw std::runtime_error("at most 24 scoring zones are supported");
  std::set<std::string> names;
  for (const auto& type : piece_types) {
    if (type.name.empty() || type.name.size() > 32) throw std::runtime_error("piece type needs a name of 1..32 characters");
    if (!names.insert("type:" + type.name).second) throw std::runtime_error("duplicate piece type: " + type.name);
    if (type.shape != "cylinder" && type.shape != "box" && type.shape != "override_pin" && type.shape != "override_cup") throw std::runtime_error("piece shape must be cylinder, box, override_pin or override_cup");
    for (double v : {type.radius_m, type.height_m, type.mass_kg})
      if (!std::isfinite(v) || v <= 0) throw std::runtime_error("piece dimensions and mass must be positive: " + type.name);
    if (type.radius_m > .5 || type.height_m > 1) throw std::runtime_error("piece is implausibly large: " + type.name);
    if((type.shape=="override_pin" && (std::abs(type.height_m-.165)>1e-6 || std::abs(type.radius_m-.04015)>1e-6)) ||
       (type.shape=="override_cup" && (std::abs(type.height_m-.1645)>1e-6 || std::abs(type.radius_m-.0401)>1e-6)))
      throw std::runtime_error("Override shape dimensions must match the fixed official geometry: "+type.name);
    if (type.mass_kg > 5) throw std::runtime_error("piece is implausibly heavy: " + type.name);
    if (!std::isfinite(type.friction) || type.friction <= 0 || type.friction > 3)
      throw std::runtime_error("piece friction must be in (0, 3]: " + type.name);
    for (double value : {type.torsional_friction, type.rolling_friction, type.tip_rolling_friction})
      if (!std::isfinite(value) || value < 0 || value > 1)
        throw std::runtime_error("piece torsional and rolling friction must be in [0, 1] m: " + type.name);
    if (!std::isfinite(type.com_fraction) || type.com_fraction <= 0 || type.com_fraction >= 1)
      throw std::runtime_error("piece com_fraction must be in (0, 1): " + type.name);
    // A standing piece pivots on its ends: a Cup on its rims (the same geoms it
    // rolls on lying down), a Pin on its narrow tips. MuJoCo's rolling friction is a
    // static torque limit there, so it can hold the piece leaning within about
    // value / sqrt(r^2 + h^2) radians of its balance angle: 0.005 m allows 3.1 deg for
    // a Cup and 3.4 deg for a Pin. 0.03 m let a Cup rest anywhere from 5 to 43 deg
    // (docs/PIECE_TRIALS.md). A real foam contact patch is a few millimetres wide.
    if (type.shape == "override_cup" && type.rolling_friction > max_end_rolling_friction_m)
      throw std::runtime_error("override_cup rolling_friction above 0.005 m lets a standing Cup rest leaning on its rim: " + type.name);
    if (type.shape == "override_pin" && type.tip_rolling_friction > max_end_rolling_friction_m)
      throw std::runtime_error("override_pin tip_rolling_friction above 0.005 m lets a standing Pin rest leaning on its tip: " + type.name);
    colour(type.rgba);
  }
  for (const auto& piece : pieces) {
    if (!find_type(piece.type)) throw std::runtime_error("game piece uses an undefined type: " + piece.type);
    finite(piece.position_m, "piece position_m");
    if (!std::isfinite(piece.heading_deg)) throw std::runtime_error("piece heading must be finite");
    if (!std::isfinite(piece.roll_deg)) throw std::runtime_error("piece roll must be finite");
    for(const auto& c : {piece.top_color,piece.bottom_color})
      if(c!="red"&&c!="blue"&&c!="yellow")throw std::runtime_error("pin half color must be red, blue or yellow");
    if (piece.position_m[2] < 0) throw std::runtime_error("a game piece cannot start below the floor");
    if(piece.preload&&(piece.type!="pin"||!piece.match_load||piece.top_color!="yellow"||
        (piece.alliance!="red"&&piece.alliance!="blue")||piece.bottom_color!=piece.alliance))
      throw std::runtime_error("a Preload must be a reserved alliance Pin with yellow facing up");
  }
  for (const auto& s : structures) {
    if (s.name.empty() || s.name.size() > 40) throw std::runtime_error("structure needs a name of 1..40 characters");
    if (!names.insert("body:" + s.name).second) throw std::runtime_error("duplicate field element name: " + s.name);
    if (s.shape != "box" && s.shape != "cylinder" && s.shape != "override_goal" && s.shape != "override_loader") throw std::runtime_error("structure shape must be box or cylinder");
    finite(s.position_m, "structure position_m"); positive(s.size_m, "structure size_m"); colour(s.rgba);
    if(s.shape=="override_goal" && s.size_m[2]<.0825)throw std::runtime_error("Override Goal must be at least 82.5 mm tall");
    if (!std::isfinite(s.heading_deg)) throw std::runtime_error("structure heading must be finite");
  }
  for (const auto& t : toggles) {
    if (t.name.empty() || t.name.size() > 40) throw std::runtime_error("toggle needs a name of 1..40 characters");
    if (!names.insert("body:" + t.name).second) throw std::runtime_error("duplicate field element name: " + t.name);
    finite(t.position_m, "toggle position_m"); positive(t.size_m, "toggle size_m"); colour(t.rgba);
    const double length = std::sqrt(t.axis[0]*t.axis[0] + t.axis[1]*t.axis[1] + t.axis[2]*t.axis[2]);
    if (!std::isfinite(length) || length < 1e-6) throw std::runtime_error("toggle axis must be a non-zero direction: " + t.name);
    if(t.rotary && std::abs(t.axis[2])/length>1e-6)throw std::runtime_error("rotary Toggle axis must be horizontal");
    if (!std::isfinite(t.min_angle_deg) || !std::isfinite(t.max_angle_deg) || t.min_angle_deg >= t.max_angle_deg)
      throw std::runtime_error("toggle angle range must be increasing: " + t.name);
    if (t.start_angle_deg < t.min_angle_deg || t.start_angle_deg > t.max_angle_deg)
      throw std::runtime_error("toggle start angle must lie in its range: " + t.name);
    if (!std::isfinite(t.mass_kg) || t.mass_kg <= 0 || t.mass_kg > 20) throw std::runtime_error("toggle mass must be in (0, 20] kg");
    if (!std::isfinite(t.damping_nm_s) || t.damping_nm_s < 0) throw std::runtime_error("toggle damping must be finite and nonnegative");
  }
  for (const auto& z : zones) {
    if (z.name.empty() || z.name.size() > 40) throw std::runtime_error("scoring zone needs a name of 1..40 characters");
    if (!names.insert("zone:" + z.name).second) throw std::runtime_error("duplicate scoring zone: " + z.name);
    finite(z.position_m, "zone position_m"); positive(z.size_m, "zone size_m"); colour(z.rgba);
    for (const auto& [type, value] : z.points) {
      if (!find_type(type)) throw std::runtime_error("zone " + z.name + " scores an undefined piece type: " + type);
      if (!std::isfinite(value)) throw std::runtime_error("zone points must be finite: " + z.name);
    }
  }
}
Field load_field(const std::filesystem::path& path) {
  try {
    std::ifstream stream(path);
    if (!stream) throw std::runtime_error("could not open file");
    const auto j = nlohmann::json::parse(stream);
    if (!j.at("schema_version").is_number_integer() || j.at("schema_version").get<int>() != 1)
      throw std::runtime_error("unsupported schema_version; expected integer 1");
    Field field;
    field.game = j.value("game", std::string("unnamed"));
    field.notes = j.value("notes", std::string{});
    field.confirmed = j.value("confirmed", false);
    field.field_side_m = j.value("field_side_m", field.field_side_m);
    if (j.contains("skills")) {
      const auto& skills = j.at("skills");
      if (!skills.is_object()) throw std::runtime_error("skills must be an object");
      field.skills_duration_s = skills.value("duration_s", field.skills_duration_s);
      field.skills_alliance = skills.value("alliance", field.skills_alliance);
    }
    // Each section is bound to a named reference first: iterating a temporary
    // json object leaves the proxy referring to freed storage.
    static const nlohmann::json empty_object = nlohmann::json::object();
    static const nlohmann::json empty_array = nlohmann::json::array();
    const auto& types = j.contains("piece_types") ? j.at("piece_types") : empty_object;
    if (!types.is_object()) throw std::runtime_error("piece_types must be an object");
    for (const auto& [name, entry] : types.items()) {
      PieceType type;
      type.name = name;
      type.shape = entry.value("shape", type.shape);
      type.radius_m = entry.at("radius_m").get<double>();
      type.height_m = entry.at("height_m").get<double>();
      type.mass_kg = entry.at("mass_kg").get<double>();
      type.friction = entry.value("friction", type.friction);
      type.torsional_friction = entry.value("torsional_friction", type.torsional_friction);
      type.rolling_friction = entry.value("rolling_friction", type.rolling_friction);
      type.tip_rolling_friction = entry.value("tip_rolling_friction", type.tip_rolling_friction);
      type.com_fraction = entry.value("com_fraction", type.com_fraction);
      type.rgba = read4(entry, "rgba", type.rgba);
      type.confirmed = entry.value("confirmed", false);
      field.piece_types.push_back(std::move(type));
    }
    const auto& pieces = j.contains("pieces") ? j.at("pieces") : empty_array;
    if (!pieces.is_array()) throw std::runtime_error("pieces must be an array");
    for (const auto& entry : pieces) {
      PieceInstance piece;
      piece.type = entry.at("type").get<std::string>();
      piece.match_load = entry.value("match_load",false);
      piece.preload = entry.value("preload",false);
      piece.alliance = entry.value("alliance", std::string{});
      piece.position_m = read3(entry, "position_m", {});
      piece.heading_deg = entry.value("heading_deg", 0.);
      piece.roll_deg = entry.value("roll_deg", 0.);
      piece.top_color = entry.value("top_color", piece.alliance.empty()?std::string("yellow"):piece.alliance);
      piece.bottom_color = entry.value("bottom_color", std::string("yellow"));
      field.pieces.push_back(std::move(piece));
    }
    const auto& structures = j.contains("structures") ? j.at("structures") : empty_array;
    if (!structures.is_array()) throw std::runtime_error("structures must be an array");
    for (const auto& entry : structures) {
      Structure s;
      s.name = entry.at("name").get<std::string>();
      s.shape = entry.value("shape", s.shape);
      s.position_m = read3(entry, "position_m", {});
      s.size_m = read3(entry, "size_m", {.1, .1, .1});
      s.rgba = read4(entry, "rgba", s.rgba);
      s.heading_deg = entry.value("heading_deg", 0.);
      s.collides = entry.value("collides", true);
      s.confirmed = entry.value("confirmed", false);
      field.structures.push_back(std::move(s));
    }
    const auto& toggles = j.contains("toggles") ? j.at("toggles") : empty_array;
    if (!toggles.is_array()) throw std::runtime_error("toggles must be an array");
    for (const auto& entry : toggles) {
      Toggle t;
      t.rotary = entry.value("rotary",false);
      t.name = entry.at("name").get<std::string>();
      t.position_m = read3(entry, "position_m", {});
      t.size_m = read3(entry, "size_m", {.15, .02, .2});
      t.axis = read3(entry, "axis", t.axis);
      t.rgba = read4(entry, "rgba", t.rgba);
      t.min_angle_deg = entry.value("min_angle_deg", t.min_angle_deg);
      t.max_angle_deg = entry.value("max_angle_deg", t.max_angle_deg);
      t.start_angle_deg = entry.value("start_angle_deg", 0.);
      t.mass_kg = entry.value("mass_kg", t.mass_kg);
      t.damping_nm_s = entry.value("damping_nm_s", t.damping_nm_s);
      t.confirmed = entry.value("confirmed", false);
      field.toggles.push_back(std::move(t));
    }
    const auto& zones = j.contains("scoring_zones") ? j.at("scoring_zones") : empty_array;
    if (!zones.is_array()) throw std::runtime_error("scoring_zones must be an array");
    for (const auto& entry : zones) {
      ScoringZone z;
      z.name = entry.at("name").get<std::string>();
      z.alliance = entry.value("alliance", std::string{});
      z.position_m = read3(entry, "position_m", {});
      z.size_m = read3(entry, "size_m", {.3, .3, .3});
      z.rgba = read4(entry, "rgba", z.rgba);
      z.confirmed = entry.value("confirmed", false);
      const auto& points = entry.contains("points") ? entry.at("points") : empty_object;
      if (!points.is_object()) throw std::runtime_error("zone points must be an object");
      for (const auto& [type, value] : points.items()) z.points.emplace_back(type, value.get<double>());
      field.zones.push_back(std::move(z));
    }
    field.validate();
    return field;
  } catch (const std::exception& e) {
    throw std::runtime_error("Field definition '" + path.string() + "': " + e.what());
  }
}
Field override_skills_field(Field field) {
  if(field.game!="Override")throw std::runtime_error("Skills field conversion requires Override");
  std::vector<PieceInstance> pieces;pieces.reserve(field.pieces.size());
  int red_pins=0,blue_pins=0,cups=0;
  for(auto piece:field.pieces){
    if(piece.preload)continue; // Skills gets a fresh single Preload after conversion.
    if(piece.match_load){
      bool keep=false;
      if(piece.type=="cup")keep=cups++<7;
      else if(piece.type=="pin"&&piece.top_color=="red"&&piece.bottom_color=="yellow")keep=red_pins++<3;
      else if(piece.type=="pin"&&piece.top_color=="blue"&&piece.bottom_color=="yellow")keep=blue_pins++<4;
      if(keep){piece.alliance="red";pieces.push_back(std::move(piece));}
      continue;
    }
    bool placed_pin=false;
    if(piece.type=="pin")for(const auto& structure:field.structures)if(structure.shape=="override_goal"&&
      std::hypot(piece.position_m[0]-structure.position_m[0],piece.position_m[1]-structure.position_m[1])<.02){
        placed_pin=true;break;
      }
    if(!placed_pin)pieces.push_back(std::move(piece));
  }
  field.pieces=std::move(pieces);
  field.skills_rules=true;
  return field;
}
void add_override_preloads(Field& field) {
  if(field.game!="Override"||!field.find_type("pin"))return;
  for(const char* alliance:{"red","blue"}){
    if(std::any_of(field.pieces.begin(),field.pieces.end(),[&](const PieceInstance& piece){
        return piece.preload&&piece.alliance==alliance;}))continue;
    PieceInstance pin;
    pin.type="pin";pin.alliance=alliance;pin.match_load=true;pin.preload=true;
    pin.top_color="yellow";pin.bottom_color=alliance;
    field.pieces.push_back(std::move(pin));
  }
  field.validate();
}
std::string field_assets(const Field& field) {
  if(field.game=="Override")return override_assets();
  for(const auto& type:field.piece_types)if(type.shape.rfind("override_",0)==0)return override_assets();
  for(const auto& structure:field.structures)if(structure.shape.rfind("override_",0)==0)return override_assets();
  for(const auto& toggle:field.toggles)if(toggle.rotary)return override_assets();
  return {};
}
std::vector<std::array<int,2>> upright_cup_pin_pairs(const Field& field) {
  std::vector<std::array<int,2>> pairs;
  if (field.game != "Override") return pairs;
  for (size_t cup = 0; cup < field.pieces.size(); ++cup) {
    const auto& c = field.pieces[cup];
    if (c.match_load || c.type != "cup" || std::abs(std::sin(c.roll_deg*pi/180)) > .01) continue;
    for (size_t pin = 0; pin < field.pieces.size(); ++pin) {
      const auto& p = field.pieces[pin];
      if (p.match_load || p.type != "pin" || std::abs(std::sin(p.roll_deg*pi/180)) > .01) continue;
      if (std::hypot(c.position_m[0]-p.position_m[0], c.position_m[1]-p.position_m[1]) < .015 &&
          p.position_m[2]-c.position_m[2] > .06 && p.position_m[2]-c.position_m[2] < .11)
        pairs.push_back({static_cast<int>(cup), static_cast<int>(pin)});
    }
  }
  return pairs;
}
std::vector<std::array<int,2>> match_load_cup_pin_pairs(const Field& field) {
  std::vector<std::array<int,2>> pairs;
  if (field.game != "Override") return pairs;
  // One Cup to one Pin, in index order, within an alliance. A piece that is spoken
  // for by a pair can still be dispensed on its own; what the pairing fixes is
  // which two bodies a nested load is allowed to use, so the weld between them is
  // known at model build rather than created at runtime.
  std::vector<bool> taken(field.pieces.size(), false);
  for (size_t cup = 0; cup < field.pieces.size(); ++cup) {
    const auto& c = field.pieces[cup];
    if (!c.match_load || c.type != "cup") continue;
    for (size_t pin = 0; pin < field.pieces.size(); ++pin) {
      const auto& p = field.pieces[pin];
      if (!p.match_load || p.type != "pin" || taken[pin] || p.alliance != c.alliance) continue;
      taken[pin] = true;
      pairs.push_back({static_cast<int>(cup), static_cast<int>(pin)});
      break;
    }
  }
  return pairs;
}
std::string field_mjcf(const Field& field) {
  std::ostringstream x;
  x.imbue(std::locale::classic());
  x << std::setprecision(17);
  if(field.game=="Override")x<<override_tape(field.field_side_m);
  for (const auto& s : field.structures) {
    if(s.shape=="override_goal"||s.shape=="override_loader"){
      if(s.shape=="override_loader"){
        // The sliding chute touches game pieces only (bit 256 against their 16).
        // A claw parked under it to take a load otherwise stopped the chute part
        // way down; the fixed bracket around it still stops the robot.
        auto chute=override_structure(s);
        for(size_t at=0;(at=chute.find("contype='16' conaffinity='31'",at))!=std::string::npos;at+=30)
          chute.replace(at,29,"contype='256' conaffinity='16'");
        // The moving chute sits 6 mm inboard of its fixed perimeter bracket;
        // without this clearance it contacts the wall and cannot rise.
        x<<"<body name='"<<s.name<<"_mount' pos='"<<s.position_m[0]<<' '<<s.position_m[1]<<' '<<s.position_m[2]<<"' euler='0 0 "<<s.heading_deg*pi/180
         <<"'>"<<override_loader_mount()<<"<body name='"<<s.name<<"' pos='0 .006 0'><joint name='"<<s.name<<"_slide' type='slide' axis='0 0 1' range='0 .2185' damping='5'/>"
         <<"<inertial pos='0 0 .22' mass='.3' diaginertia='.003 .003 .0004'/>"<<chute<<"</body></body>";continue;
      }
      x<<"<body name='"<<s.name<<"' pos='"<<s.position_m[0]<<' '<<s.position_m[1]<<' '<<s.position_m[2]
       <<"' euler='0 0 "<<s.heading_deg*pi/180<<"'>"<<override_structure(s)<<"</body>";continue;
    }
    const double yaw = s.heading_deg * pi / 180;
    x << "<body name='" << s.name << "' pos='" << s.position_m[0] << ' ' << s.position_m[1] << ' ' << s.position_m[2]
      << "' quat='" << std::cos(yaw/2) << " 0 0 " << std::sin(yaw/2) << "'>"
      << "<geom name='" << s.name << "_geom' type='" << s.shape << "' size='"
      << (s.shape == "box" ? s.size_m[0]/2 : s.size_m[0]) << ' '
      << (s.shape == "box" ? s.size_m[1]/2 : s.size_m[2]/2) << ' ' << s.size_m[2]/2
      << "' rgba='" << s.rgba[0] << ' ' << s.rgba[1] << ' ' << s.rgba[2] << ' ' << s.rgba[3]
      << "' contype='" << (s.collides ? 16 : 0) << "' conaffinity='" << (s.collides ? 31 : 0)
      << "' mass='0' group='1'/></body>";
  }
  for (const auto& t : field.toggles) {
    if(t.rotary){
      // Official setup (Override manual v2.1 Appendix A side view and scoring-object
      // field view, docs/RULES_CHECK.md): every Toggle starts seated, its red face upright
      // against the wall-side mounts, yellow facing up into the field and blue down into
      // it. The bar mesh's colours run blue, yellow, red counter-clockwise about +x, so
      // the mount's local +y must point into the field (on two walls the axis alone left
      // it pointing out, mirroring the colour order), and the bar starts turned -90
      // degrees; start_angle_deg is a further offset from that seated pose.
      double yaw=std::atan2(t.axis[1],t.axis[0]);
      if(-std::sin(yaw)*t.position_m[0]+std::cos(yaw)*t.position_m[1]>0)yaw+=pi;
      x<<"<body name='"<<t.name<<"_mount' pos='"<<t.position_m[0]<<' '<<t.position_m[1]<<' '<<t.position_m[2]
       <<"' euler='0 0 "<<yaw<<"'>";
      const double seated=-pi/2+t.start_angle_deg*pi/180;
      // The bearing blocks carry bit 128, which no bar geom answers, so the bar's
      // blades turn through their own mounts instead of hammering them once per
      // revolution. They still stop the robot (bit 4) and game pieces (bit 16).
      for(int side:{-1,1})x<<"<geom type='box' pos='"<<side*.300<<" 0 -.022' size='.019 .015 .032' rgba='.08 .085 .09 1' mass='0' contype='128' conaffinity='31'/>";
      x<<"<body name='"<<t.name<<"' euler='"<<seated<<" 0 0' sleep='never'><joint name='"<<t.name<<"_hinge' type='hinge' axis='1 0 0' damping='"<<t.damping_nm_s<<"'/>"
       <<"<inertial pos='0 0 0' mass='"<<t.mass_kg<<"' diaginertia='.0003 .022 .022'/>"<<override_toggle(t)<<"</body></body>";continue;
    }
    const double start = t.start_angle_deg * pi / 180;
    x << "<body name='" << t.name << "' pos='" << t.position_m[0] << ' ' << t.position_m[1] << ' ' << t.position_m[2] << "'>"
      << "<joint name='" << t.name << "_hinge' type='hinge' axis='" << t.axis[0] << ' ' << t.axis[1] << ' ' << t.axis[2]
      << "' range='" << t.min_angle_deg*pi/180 << ' ' << t.max_angle_deg*pi/180 << "' limited='true' damping='"
      << t.damping_nm_s << "' ref='" << start << "'/>"
      << "<geom name='" << t.name << "_geom' type='box' pos='0 0 " << t.size_m[2]/2 << "' size='" << t.size_m[0]/2 << ' '
      << t.size_m[1]/2 << ' ' << t.size_m[2]/2 << "' rgba='" << t.rgba[0] << ' ' << t.rgba[1] << ' ' << t.rgba[2] << ' '
      << t.rgba[3] << "' mass='" << t.mass_kg << "' contype='16' conaffinity='31' group='1'/></body>";
  }
  for (size_t i = 0; i < field.pieces.size(); ++i) {
    const auto& piece = field.pieces[i];
    const auto& type = *field.find_type(piece.type);
    const double yaw = piece.heading_deg * pi / 180;
    if(type.shape=="override_pin"||type.shape=="override_cup"){
      const double roll=piece.roll_deg*pi/180;
      const double height=type.height_m/2*std::abs(std::cos(roll))+type.radius_m*std::abs(std::sin(roll));
      const double px=piece.match_load?5+.15*(i%8):piece.position_m[0];
      const double py=piece.match_load?5+.15*(i/8):piece.position_m[1];
      const double pz=piece.match_load?-5:piece.position_m[2]+height;
      const auto inertia=type.shape=="override_pin"?override_pin_inertia(type.mass_kg):override_cup_inertia(type.mass_kg);
      x<<"<body name='piece"<<i<<"' pos='"<<px<<' '<<py<<' '<<pz
       <<"' sleep='"<<(piece.match_load?"init":"allowed")<<"' quat='"<<std::cos(yaw/2)*std::cos(roll/2)<<' '<<std::cos(yaw/2)*std::sin(roll/2)<<' '
       <<std::sin(yaw/2)*std::sin(roll/2)<<' '<<std::sin(yaw/2)*std::cos(roll/2)<<"'><freejoint name='piece"<<i<<"_free'/>"
       <<"<inertial pos='0 0 "<<(type.com_fraction-.5)*type.height_m<<"' mass='"<<type.mass_kg<<"' diaginertia='"
       <<inertia[0]<<' '<<inertia[1]<<' '<<inertia[2]<<"'/>"
       <<override_piece(type,piece)<<"</body>";continue;
    }
    // Pieces are free bodies: they roll, slide and tip from contact alone.
    x << "<body name='piece" << i << "' pos='" << piece.position_m[0] << ' ' << piece.position_m[1] << ' '
      << piece.position_m[2] + type.height_m/2 << "' quat='" << std::cos(yaw/2) << " 0 0 " << std::sin(yaw/2)
      << "'><freejoint name='piece" << i << "_free'/>"
      << "<inertial pos='0 0 " << (type.com_fraction - .5)*type.height_m << "' mass='" << type.mass_kg
      << "' diaginertia='" << type.mass_kg*(3*type.radius_m*type.radius_m + type.height_m*type.height_m)/12 << ' '
      << type.mass_kg*(3*type.radius_m*type.radius_m + type.height_m*type.height_m)/12 << ' '
      << type.mass_kg*type.radius_m*type.radius_m/2 << "'/>"
      << "<geom name='piece" << i << "_geom' type='" << type.shape << "' size='" << type.radius_m << ' '
      << (type.shape == "box" ? type.radius_m : type.height_m/2) << ' ' << type.height_m/2
      << "' rgba='" << type.rgba[0] << ' ' << type.rgba[1] << ' ' << type.rgba[2] << ' ' << type.rgba[3]
      << "' friction='" << type.friction << " 0.01 0.001' contype='16' conaffinity='31' group='1'/></body>";
  }
  for (const auto& z : field.zones)
    x << "<geom name='zone_" << z.name << "' type='box' pos='" << z.position_m[0] << ' ' << z.position_m[1] << ' '
      << z.position_m[2] << "' size='" << z.size_m[0]/2 << ' ' << z.size_m[1]/2 << ' ' << z.size_m[2]/2
      << "' rgba='" << z.rgba[0] << ' ' << z.rgba[1] << ' ' << z.rgba[2] << ' ' << z.rgba[3]
      << "' contype='0' conaffinity='0' mass='0' group='2'/>";
  return x.str();
}
}
