#pragma once
#include <array>
#include <filesystem>
#include <string>
#include <vector>

namespace vexsim {
// A field definition describes the game objects and structures around the robot.
// Every element records whether its dimensions are confirmed against official
// sources; unconfirmed elements are loaded but reported, never presented as fact.
struct PieceType {
  std::string name, shape{"cylinder"};   // cylinder or box.
  double radius_m{}, height_m{}, mass_kg{}, friction{.7};
  // Torsional and rolling friction, in metres, as MuJoCo defines them. Rolling
  // friction is what stops a tapered piece rolling forever on a rigid plane;
  // real foam supplies it. Both need measurement, not guessing.
  double torsional_friction{.01}, rolling_friction{.002};
  // Narrow Pin end contacts have a smaller foam pressure patch than its flange.
  double tip_rolling_friction{.001};
  // Centre of mass above the base as a fraction of height; a top-heavy piece tips sooner.
  double com_fraction{.5};
  std::array<double,4> rgba{.8,.8,.8,1};
  bool confirmed{};
};
struct PieceInstance {
  std::string type, alliance;
  bool match_load{};
  std::array<double,3> position_m{};
  double heading_deg{}, roll_deg{};
  std::string top_color{"blue"}, bottom_color{"yellow"};
};
struct Structure {
  std::string name, shape{"box"};
  std::array<double,3> position_m{}, size_m{};
  std::array<double,4> rgba{.6,.6,.62,1};
  double heading_deg{};
  bool collides{true}, confirmed{};
};
// A hinged field element a robot can push over, such as a toggle.
struct Toggle {
  bool rotary{};
  std::string name;
  std::array<double,3> position_m{}, size_m{}, axis{1,0,0};
  std::array<double,4> rgba{.9,.75,.2,1};
  double min_angle_deg{-60}, max_angle_deg{60}, start_angle_deg{}, mass_kg{.5}, damping_nm_s{.05};
  bool confirmed{};
};
struct ScoringZone {
  std::string name, alliance;
  std::array<double,3> position_m{}, size_m{};
  std::array<double,4> rgba{.2,.7,.3,.25};
  // Points awarded per piece type name; a type absent here scores nothing.
  std::vector<std::pair<std::string,double>> points;
  bool confirmed{};
};
struct Field {
  std::string game, notes;
  // Driver skills is a solo run against the clock; the alliance selects which
  // zones count toward the reported total.
  double skills_duration_s{60};
  std::string skills_alliance{"red"};
  bool confirmed{};
  double field_side_m{3.6576};
  std::vector<PieceType> piece_types;
  std::vector<PieceInstance> pieces;
  std::vector<Structure> structures;
  std::vector<Toggle> toggles;
  std::vector<ScoringZone> zones;
  const PieceType* find_type(const std::string& name) const;
  // Names of elements whose dimensions are not confirmed against official sources.
  std::vector<std::string> unconfirmed() const;
  void validate() const;
};
Field load_field(const std::filesystem::path& path);
// V5RC Override v2.0 RSC4 setup: empty Goals and the reduced Skills reserve.
Field override_skills_field(Field field);
std::string field_assets(const Field& field);
std::string field_mjcf(const Field& field);
}
