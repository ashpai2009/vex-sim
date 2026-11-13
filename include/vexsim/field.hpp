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
  bool preload{}; // Reserved for a Robot's one starting Pin, never Loader stock.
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
  // Set by override_skills_field: score with Robot Skills rules (RSC3) instead of SC3/SC5.
  bool skills_rules{};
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
// V5RC Override RSC4 setup (unchanged in manual v2.1): empty Goals and the reduced
// Skills reserve. Also switches scoring to RSC3 (skills_rules).
Field override_skills_field(Field field);
// Add one red/yellow and one blue/yellow start option. Both park outside the
// field until Simulation selects the alliance's single held Preload.
void add_override_preloads(Field& field);
// Initially coaxial Cup+Pin placements; each piece still has its own free joint.
std::vector<std::array<int,2>> upright_cup_pin_pairs(const Field& field);
// Reserve stock for the Loaders' nested Cup+Pin load, which dispenses a Pin already
// sitting in a Cup as one object. Each pair is a match-load Cup and a match-load Pin
// of the same alliance; the constraint holding them together exists from model build
// but stays inactive until a pair is actually dispensed.
std::vector<std::array<int,2>> match_load_cup_pin_pairs(const Field& field);
// How far above a Cup's centre a nested Pin's centre sits, matching the field's own
// authored nested stacks. The Loaders' nested load is built at this spacing and the
// weld holding it together is authored with it, so nothing has to be rewritten at
// runtime when a pair is dispensed.
inline constexpr double nested_pin_seat_m = .0835;
// Largest rolling friction (m) allowed where a standing Override piece pivots: the
// Cup's rims and the Pin's tips (Field::validate, docs/PIECE_TRIALS.md).
inline constexpr double max_end_rolling_friction_m = .005;
std::string field_assets(const Field& field);
std::string field_mjcf(const Field& field);
}
