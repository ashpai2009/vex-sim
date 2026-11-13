cmake_minimum_required(VERSION 3.15)
project(vex_sim VERSION 0.0.1 LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
option(VEXSIM_BUILD_GUI "Build GLFW desktop simulator" ON)
set(VEXSIM_DEPS "${CMAKE_CURRENT_SOURCE_DIR}/.deps" CACHE PATH "Local dependencies")
if(NOT APPLE)
  message(FATAL_ERROR "V0 dependency bootstrap currently targets macOS")
endif()
set(MUJOCO_FRAMEWORK "${VEXSIM_DEPS}/mujoco-3.4.0/mujoco.framework")
if(NOT EXISTS "${MUJOCO_FRAMEWORK}/Versions/A/libmujoco.3.4.0.dylib")
  message(FATAL_ERROR "MuJoCo missing. Run ./tools/bootstrap-macos.sh first.")
endif()
add_library(mujoco_native SHARED IMPORTED GLOBAL)
set_target_properties(mujoco_native PROPERTIES
  IMPORTED_LOCATION "${MUJOCO_FRAMEWORK}/Versions/A/libmujoco.3.4.0.dylib"
  INTERFACE_INCLUDE_DIRECTORIES "${VEXSIM_DEPS}/include-3.4.0")
set(CMAKE_BUILD_RPATH "${VEXSIM_DEPS}/mujoco-3.4.0")
add_library(vexsim_config src/config.cpp src/field.cpp src/override_geometry.cpp src/start_placement.cpp)
target_include_directories(vexsim_config PUBLIC include PRIVATE "${VEXSIM_DEPS}/json")
target_compile_options(vexsim_config PRIVATE -Wall -Wextra -Wpedantic)
include(CTest)
add_library(vexsim_core src/simulation.cpp src/model.cpp src/visuals.cpp src/driver.cpp src/v5_input.cpp src/v5_usb.cpp src/autonomous.cpp src/external_auton.cpp src/saved_autons.cpp src/code_workspace.cpp src/override_scoring.cpp src/match_clock.cpp)
target_link_libraries(vexsim_core PUBLIC vexsim_config mujoco_native "-framework IOKit" "-framework CoreFoundation")
target_include_directories(vexsim_core PRIVATE "${VEXSIM_DEPS}/json")
target_compile_options(vexsim_core PRIVATE -Wall -Wextra -Wpedantic)
add_executable(vex-controller-check apps/controller_check.cpp)
target_link_libraries(vex-controller-check PRIVATE vexsim_core)
add_executable(vex-sim-headless apps/simulator/headless.cpp apps/simulator/impact.cpp apps/simulator/claw_trial.cpp apps/simulator/lift_trial.cpp apps/simulator/piece_trial.cpp apps/simulator/collision_audit.cpp)
target_link_libraries(vex-sim-headless PRIVATE vexsim_core)
if(VEXSIM_BUILD_GUI)
  if(NOT EXISTS "${VEXSIM_DEPS}/glfw-3.4/CMakeLists.txt")
    message(FATAL_ERROR "GLFW missing. Run ./tools/bootstrap-macos.sh")
  endif()
  set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
  add_subdirectory("${VEXSIM_DEPS}/glfw-3.4" glfw)
  find_package(OpenGL REQUIRED)
  add_executable(vex-sim apps/simulator/main.cpp)
  target_link_libraries(vex-sim PRIVATE vexsim_core glfw OpenGL::GL)
  target_compile_options(vex-sim PRIVATE -Wall -Wextra -Wpedantic)
endif()
if(BUILD_TESTING)
  add_executable(v5-usb-tests tests/v5_usb_tests.cpp)
  target_link_libraries(v5-usb-tests PRIVATE vexsim_core)
  add_test(NAME v5-usb COMMAND v5-usb-tests)
  add_executable(v5-input-tests tests/v5_input_tests.cpp)
  target_link_libraries(v5-input-tests PRIVATE vexsim_core)
  add_test(NAME v5-input COMMAND v5-input-tests)
  add_executable(visual-asset-tests tests/visual_asset_tests.cpp)
  target_link_libraries(visual-asset-tests PRIVATE vexsim_core)
  add_test(NAME visual-assets COMMAND visual-asset-tests "${CMAKE_CURRENT_SOURCE_DIR}/robots/example/robot.json")
  add_executable(camera-tests tests/camera_tests.cpp)
  target_link_libraries(camera-tests PRIVATE vexsim_core)
  add_test(NAME camera COMMAND camera-tests "${CMAKE_CURRENT_SOURCE_DIR}/robots/example/robot.json")
  add_executable(physics-tests tests/physics_tests.cpp)
  target_link_libraries(physics-tests PRIVATE vexsim_core)
  add_test(NAME physics COMMAND physics-tests "${CMAKE_CURRENT_SOURCE_DIR}/robots/example/robot.json")
  add_executable(native-smoke tests/native_smoke.cpp)
  target_link_libraries(native-smoke PRIVATE mujoco_native)
  add_test(NAME native-mujoco COMMAND native-smoke)
  add_executable(sensor-tests tests/sensor_tests.cpp)
  target_link_libraries(sensor-tests PRIVATE vexsim_core)
  add_test(NAME sensors COMMAND sensor-tests "${CMAKE_CURRENT_SOURCE_DIR}/robots/example/robot.json")
  # Override scoring per Game Manual v2.1 SC2-SC6 (docs/RULES_CHECK.md).
  add_executable(override-scoring-tests tests/override_scoring_tests.cpp)
  target_link_libraries(override-scoring-tests PRIVATE vexsim_core)
  add_test(NAME override-scoring COMMAND override-scoring-tests "${CMAKE_CURRENT_SOURCE_DIR}/robots/1516X/robot.json")
  add_executable(field-tests tests/field_tests.cpp)
  target_link_libraries(field-tests PRIVATE vexsim_core)
  target_include_directories(field-tests PRIVATE "${VEXSIM_DEPS}/json")
  add_test(NAME field COMMAND field-tests "${CMAKE_CURRENT_SOURCE_DIR}/robots/example/robot.json")
  add_executable(frame-worker-tests tests/frame_worker_tests.cpp)
  target_link_libraries(frame-worker-tests PRIVATE vexsim_core)
  add_test(NAME frame-worker COMMAND frame-worker-tests)
  add_executable(scoring-tests tests/scoring_tests.cpp)
  target_link_libraries(scoring-tests PRIVATE vexsim_core)
  target_include_directories(scoring-tests PRIVATE "${VEXSIM_DEPS}/json")
  add_test(NAME scoring COMMAND scoring-tests "${CMAKE_CURRENT_SOURCE_DIR}/robots/1516X/robot.json")
  add_test(NAME score-route COMMAND vex-sim-headless "${CMAKE_CURRENT_SOURCE_DIR}/robots/1516X/robot.json" score-route 36)
  # One simulated Head-to-Head Match (manual 2.1 clock, SC7 bonus, SC1 final score);
  # boundaries themselves are unit-tested in override-scoring.
  add_test(NAME match-clock COMMAND vex-sim-headless "${CMAKE_CURRENT_SOURCE_DIR}/robots/1516X/robot.json" match
           "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/match_midfield.script")
  set_tests_properties(match-clock PROPERTIES PASS_REGULAR_EXPRESSION
    "0:15.00 Autonomous ended: red 0.00, blue 0.00.*Autonomous Bonus red 6.00, blue 6.00.*1:50.00 Endgame.*2:00.00 Match ended.*with the Autonomous Bonus red 24.00, blue 6.00.*not official")
  add_executable(claw-clearance-tests tests/claw_clearance_tests.cpp)
  target_link_libraries(claw-clearance-tests PRIVATE vexsim_core)
  add_test(NAME claw-clearance COMMAND claw-clearance-tests "${CMAKE_CURRENT_SOURCE_DIR}/robots/1516X/robot.json")
  add_executable(loader-controls-tests tests/loader_controls_tests.cpp)
  target_link_libraries(loader-controls-tests PRIVATE vexsim_core)
  add_test(NAME loader-controls COMMAND loader-controls-tests "${CMAKE_CURRENT_SOURCE_DIR}/robots/1516X/robot.json")
  add_executable(tank-tests tests/tank_tests.cpp)
  target_link_libraries(tank-tests PRIVATE vexsim_core)
  add_test(NAME tank COMMAND tank-tests "${CMAKE_CURRENT_SOURCE_DIR}/robots/example/robot.json")
  add_executable(nested-pair-tests tests/nested_pair_tests.cpp)
  target_link_libraries(nested-pair-tests PRIVATE vexsim_core)
  add_test(NAME nested-pair COMMAND nested-pair-tests "${CMAKE_CURRENT_SOURCE_DIR}/robots/1516X/robot.json")
  # The field audit is a gate as well as a listing: it exits non-zero when an
  # element fails to compile, a Toggle reaches the wall, symmetry breaks, or the
  # starting layout overlaps or creeps.
  add_test(NAME field-audit COMMAND vex-sim-headless "${CMAKE_CURRENT_SOURCE_DIR}/robots/1516X/robot.json" field-audit)
  # The Skills preset is a different layout, so it is audited separately.
  add_test(NAME field-audit-skills COMMAND vex-sim-headless "${CMAKE_CURRENT_SOURCE_DIR}/robots/1516X/robot.json" field-audit skills)
  add_executable(autonomous-tests tests/autonomous_tests.cpp)
  target_link_libraries(autonomous-tests PRIVATE vexsim_core)
  target_include_directories(autonomous-tests PRIVATE "${VEXSIM_DEPS}/json")
  add_test(NAME autonomous COMMAND autonomous-tests "${CMAKE_CURRENT_SOURCE_DIR}/robots/example/robot.json")
  add_library(sample-auton-plugin MODULE tests/fixtures/sample_auton_plugin.cpp)
  target_include_directories(sample-auton-plugin PRIVATE include)
  add_library(arm-auton-plugin MODULE tests/fixtures/arm_auton_plugin.cpp)
  target_include_directories(arm-auton-plugin PRIVATE include)
  add_library(wheel-auton-plugin MODULE tests/fixtures/wheel_auton_plugin.cpp)
  target_include_directories(wheel-auton-plugin PRIVATE include)
  add_library(load-auton-plugin MODULE tests/fixtures/load_auton_plugin.cpp)
  target_include_directories(load-auton-plugin PRIVATE include)
  add_library(old-abi-auton-plugin MODULE tests/fixtures/invalid_auton_plugin.cpp)
  target_include_directories(old-abi-auton-plugin PRIVATE include)
  target_compile_definitions(old-abi-auton-plugin PRIVATE VEXSIM_TEST_OLD_ABI)
  add_library(invalid-command-auton-plugin MODULE tests/fixtures/invalid_auton_plugin.cpp)
  target_include_directories(invalid-command-auton-plugin PRIVATE include)
  add_executable(external-auton-tests tests/external_auton_tests.cpp)
  target_link_libraries(external-auton-tests PRIVATE vexsim_core)
  add_test(NAME external-auton COMMAND external-auton-tests
    "${CMAKE_CURRENT_SOURCE_DIR}/robots/example/robot.json" "$<TARGET_FILE:sample-auton-plugin>"
    "$<TARGET_FILE:old-abi-auton-plugin>" "$<TARGET_FILE:invalid-command-auton-plugin>"
    "${CMAKE_CURRENT_SOURCE_DIR}/robots/1516X/robot.json" "$<TARGET_FILE:load-auton-plugin>")
  add_test(NAME auton-plugin-headless COMMAND vex-sim-headless
    "${CMAKE_CURRENT_SOURCE_DIR}/robots/example/robot.json" auton-plugin "$<TARGET_FILE:sample-auton-plugin>" 5)
  add_test(NAME auton-plugin-mechanism COMMAND vex-sim-headless
    "${CMAKE_CURRENT_SOURCE_DIR}/tests/profiles/arm.json" auton-plugin "$<TARGET_FILE:arm-auton-plugin>" 5)
  add_test(NAME auton-plugin-wheels COMMAND vex-sim-headless
    "${CMAKE_CURRENT_SOURCE_DIR}/robots/example/robot.json" auton-plugin "$<TARGET_FILE:wheel-auton-plugin>" 5)
  add_executable(saved-auton-build-tests tests/saved_auton_build_tests.cpp)
  target_link_libraries(saved-auton-build-tests PRIVATE vexsim_core)
  add_test(NAME saved-auton-build COMMAND saved-auton-build-tests
    "${CMAKE_CURRENT_SOURCE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/profiles/pros_basic.json")
  # This test deliberately exercises a one-second build timeout. Keep it
  # isolated from other compiler-heavy tests so host load cannot fake a
  # timeout and hide an actual cache/build regression.
  set_tests_properties(saved-auton-build PROPERTIES RUN_SERIAL TRUE)
  add_executable(code-workspace-tests tests/code_workspace_tests.cpp)
  target_link_libraries(code-workspace-tests PRIVATE vexsim_core)
  add_test(NAME code-workspace COMMAND code-workspace-tests
    "${CMAKE_CURRENT_SOURCE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/profiles/pros_basic.json")
  set_tests_properties(code-workspace PROPERTIES RUN_SERIAL TRUE TIMEOUT 600)
  # Step 10 in the real window (hidden): edit, build errors at file:line, run, stop,
  # crash, save to source, routines. Needs a window session; skipped (77) without one.
  find_package(Python3 COMPONENTS Interpreter)
  add_test(NAME code-panel COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/code_panel_smoke.py" "$<TARGET_FILE:vex-sim>")
  set_tests_properties(code-panel PROPERTIES RUN_SERIAL TRUE TIMEOUT 900 SKIP_RETURN_CODE 77 WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
  add_executable(impact-ledger-tests tests/impact_ledger_tests.cpp)
  target_link_libraries(impact-ledger-tests PRIVATE vexsim_core)
  add_test(NAME impact-ledger COMMAND impact-ledger-tests "${CMAKE_CURRENT_SOURCE_DIR}/tests/profiles/impact_tank.json")
  add_executable(start-placement-tests tests/start_placement_tests.cpp)
  target_link_libraries(start-placement-tests PRIVATE vexsim_core)
  add_test(NAME start-placement COMMAND start-placement-tests
    "${CMAKE_CURRENT_SOURCE_DIR}/robots/example/robot.json"
    "${CMAKE_CURRENT_SOURCE_DIR}/robots/1516X/robot.json")
  add_executable(preload-tests tests/preload_tests.cpp)
  target_link_libraries(preload-tests PRIVATE vexsim_core)
  add_test(NAME preload COMMAND preload-tests
    "${CMAKE_CURRENT_SOURCE_DIR}/robots/1516X/robot.json")
  add_test(NAME auton-example COMMAND vex-sim-headless "${CMAKE_CURRENT_SOURCE_DIR}/robots/1516X/robot.json" auton "${CMAKE_CURRENT_SOURCE_DIR}/routines/skills-opener.json")
  add_test(NAME auton-start-pose COMMAND vex-sim-headless "${CMAKE_CURRENT_SOURCE_DIR}/robots/1516X/robot.json" auton "${CMAKE_CURRENT_SOURCE_DIR}/routines/start-pose.json")
  add_executable(driver-tests tests/driver_tests.cpp)
  target_link_libraries(driver-tests PRIVATE vexsim_core)
  add_test(NAME driver COMMAND driver-tests "${CMAKE_CURRENT_SOURCE_DIR}/robots/example/robot.json")
  add_executable(bodies-tests tests/bodies_tests.cpp)
  target_link_libraries(bodies-tests PRIVATE vexsim_core vexsim_config)
  add_test(NAME bodies COMMAND bodies-tests "${CMAKE_CURRENT_SOURCE_DIR}/tests/profiles/arm.json")
  # The same fixture driven through the physics: every imported joint to both of
  # its measured limits, then held there with the button released.
  add_test(NAME imported-mechanisms COMMAND vex-sim-headless "${CMAKE_CURRENT_SOURCE_DIR}/tests/profiles/arm.json" mechanisms 2)
  # A ratchet-driven claw, continuous hinges, 5.5 W motors and unassigned mechanism
  # ports on a six-wheel tank; then the same fixture through the mechanisms sweep and
  # a scripted V5 Controller run through the profile's own bindings.
  add_executable(claw-ratchet-tests tests/claw_ratchet_tests.cpp)
  target_link_libraries(claw-ratchet-tests PRIVATE vexsim_core vexsim_config)
  add_test(NAME claw-ratchet COMMAND claw-ratchet-tests "${CMAKE_CURRENT_SOURCE_DIR}/tests/profiles/ratchet_claw.json")
  add_test(NAME ratchet-mechanisms COMMAND vex-sim-headless "${CMAKE_CURRENT_SOURCE_DIR}/tests/profiles/ratchet_claw.json" mechanisms 2)
  add_test(NAME controller-script COMMAND vex-sim-headless "${CMAKE_CURRENT_SOURCE_DIR}/tests/profiles/ratchet_claw.json"
           controller "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/ratchet_claw.script")
  # The Python side of the import pipeline. These need only a plain python3: the
  # fixtures are synthetic assemblies built from VEX catalogue names, so they run
  # on a clean checkout with no CAD dependencies and nobody's private robot.
  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_Interpreter_FOUND)
    add_test(NAME body-mapping COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/body_mapping_tests.py")
    add_test(NAME import-end-to-end COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/import_end_to_end_tests.py"
             "$<TARGET_FILE:vex-sim-headless>")
    add_test(NAME quick-step COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/quick_step_tests.py")
    add_test(NAME robot-studio COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/robot_studio_tests.py")
    add_test(NAME code-audit COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_code_audit.py")
    add_test(NAME pros-compat COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/pros_compat_tests.py"
             "$<TARGET_FILE:vex-sim-headless>")
    add_test(NAME pros-driver COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/pros_driver_tests.py"
             "$<TARGET_FILE:vex-sim-headless>" "$<TARGET_FILE:sample-auton-plugin>")
    add_test(NAME saved-auton-hololib COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/saved_auton_hololib_tests.py"
             "$<TARGET_FILE:vex-sim-headless>")
    add_test(NAME vexcode-compat COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/vexcode_compat_tests.py"
             "$<TARGET_FILE:vex-sim-headless>")
    # This starts a native team-code child plus a headless simulator; concurrent
    # compiler stress can starve the protocol and create a false route failure.
    set_tests_properties(vexcode-compat PROPERTIES RUN_SERIAL TRUE)
    add_test(NAME driver-eval COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/driver_eval_tests.py"
             "$<TARGET_FILE:vex-sim-headless>")
    # Step 3 fitting: recovers deliberately changed drive_response values from synthetic
    # runs and guards held-out data. It runs eight simulators at once, so it runs alone.
    add_test(NAME driver-fit COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/driver_fit_tests.py"
             "$<TARGET_FILE:vex-sim-headless>")
    set_tests_properties(driver-fit PROPERTIES RUN_SERIAL TRUE TIMEOUT 600)
    # Step 4 contact model regressions (grip, omni slip, scrub, coast/brake, wall pressure)
    # and the contact fitting workflow on synthetic data with known coefficients.
    add_test(NAME contact COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/contact_tests.py" "$<TARGET_FILE:vex-sim-headless>")
    add_test(NAME contact-fit COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/contact_fit_tests.py" "$<TARGET_FILE:vex-sim-headless>")
    # Step 5 impact regressions (walls, Goals, Toggle pressure, loose pieces: no force
    # before contact, no unexplained energy, rebound and wheel lift kept) and the
    # comparison tooling for future real footage.
    add_test(NAME impact COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/impact_tests.py" "$<TARGET_FILE:vex-sim-headless>")
    add_test(NAME impact-eval COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/impact_eval_tests.py" "$<TARGET_FILE:vex-sim-headless>")
    # Step 6 claw trials on the public synthetic claw (pick-up, carry, release, score,
    # failed approaches, capacity, the retained-grip cause test) and a quick matrix
    # through the report tool, which fails on any error, phantom contact or launch.
    add_test(NAME claw-trials COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/claw_trial_tests.py" "$<TARGET_FILE:vex-sim-headless>")
    add_test(NAME claw-trials-matrix COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tools/claw-trials.py" "${CMAKE_CURRENT_SOURCE_DIR}/tests/profiles/claw_trial_tank.json"
             --quick --out "${CMAKE_CURRENT_BINARY_DIR}/claw-trials-quick" --headless "$<TARGET_FILE:vex-sim-headless>")
    set_tests_properties(claw-trials claw-trials-matrix PROPERTIES TIMEOUT 900)
    # Step 7 lift cascade, spool, claw heights, hold and piston linkage on the public
    # fixture; with the private tank package installed, its CAD heights, piston pin and
    # carriage obstruction too.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/robots/local/1516X-tank/robot.json")
      add_test(NAME lift-trials COMMAND "${Python3_EXECUTABLE}"
               "${CMAKE_CURRENT_SOURCE_DIR}/tests/lift_trial_tests.py" "$<TARGET_FILE:vex-sim-headless>" --tank)
    else()
      add_test(NAME lift-trials COMMAND "${Python3_EXECUTABLE}"
               "${CMAKE_CURRENT_SOURCE_DIR}/tests/lift_trial_tests.py" "$<TARGET_FILE:vex-sim-headless>")
    endif()
    set_tests_properties(lift-trials PROPERTIES TIMEOUT 900)
    # Step 8 Pin and Cup trials (tipping, tilt board, knocks, drops, nesting, the Cup
    # with four Pins, Goal stacks, releases) and the synthetic fit/validate workflow.
    add_test(NAME piece-trials COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/piece_trial_tests.py" "$<TARGET_FILE:vex-sim-headless>"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/profiles/impact_tank.json")
    add_test(NAME piece-trials-matrix COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tools/piece-trials.py" "${CMAKE_CURRENT_SOURCE_DIR}/tests/profiles/impact_tank.json"
             --quick --out "${CMAKE_CURRENT_BINARY_DIR}/piece-trials-quick" --headless "$<TARGET_FILE:vex-sim-headless>")
    set_tests_properties(piece-trials piece-trials-matrix PROPERTIES TIMEOUT 900)
    # Step 9 collision-shape audit: the public fixture's three deliberate render/proxy
    # differences, normal-corrected sizes, the report tool and clean stdout.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/robots/local/1516X-tank/robot.json")
      add_test(NAME collision-audit COMMAND "${Python3_EXECUTABLE}"
               "${CMAKE_CURRENT_SOURCE_DIR}/tests/collision_audit_tests.py" "$<TARGET_FILE:vex-sim-headless>" --tank)
    else()
      add_test(NAME collision-audit COMMAND "${Python3_EXECUTABLE}"
               "${CMAKE_CURRENT_SOURCE_DIR}/tests/collision_audit_tests.py" "$<TARGET_FILE:vex-sim-headless>")
    endif()
    set_tests_properties(collision-audit PROPERTIES TIMEOUT 1200)
    # Step 11 public template matrix: LemLib and EZ-Template original autonomous must
    # compile and run deterministically against their declared-robot profiles. Clones
    # pinned commits into build/compat-src; skipped (77) without network.
    add_test(NAME template-compat COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/template-compat.py"
             --check --headless "$<TARGET_FILE:vex-sim-headless>" --out "${CMAKE_CURRENT_BINARY_DIR}/template-compat")
    set_tests_properties(template-compat PROPERTIES RUN_SERIAL TRUE TIMEOUT 1800 SKIP_RETURN_CODE 77)
    set_tests_properties(contact contact-fit PROPERTIES RUN_SERIAL TRUE TIMEOUT 600)
    add_test(NAME drive-train-audit COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/drive_train_audit_tests.py")
    add_test(NAME import-failures COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/import_failure_tests.py")
    # The Onshape path: mates, relations and a program in, a driven robot out, with
    # no Onshape account -- the fixtures are fetched-document folders built in the test.
    add_test(NAME onshape-import COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/onshape_import_tests.py"
             "$<TARGET_FILE:vex-sim-headless>")
    # What that drivable import still has not proven: guarantees that guessed values
    # are flagged, and the known gaps docs/IMPORT_YOUR_ROBOT.md warns about.
    add_test(NAME import-review-gaps COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/import_review_gaps_tests.py")
    add_test(NAME import-acceptance COMMAND "${Python3_EXECUTABLE}"
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/acceptance_check_tests.py"
             "$<TARGET_FILE:vex-sim-headless>")
    # Step 13 blind-import rehearsal failures F1-F6 and the SG1 size / missing CAD
    # motor warnings, on synthetic public fixtures (docs/BLIND_IMPORT_REHEARSAL.md).
    add_test(NAME import-rehearsal-fixes COMMAND "${Python3_EXECUTABLE}" -B
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/import_rehearsal_fixes_tests.py"
             "$<TARGET_FILE:vex-sim-headless>")
    set_tests_properties(import-rehearsal-fixes PROPERTIES TIMEOUT 600)
    # Unattended import: body-keyed setup template, named import-review answers that
    # refuse by name and write nothing when incomplete, and the generated controller
    # sanity script (tools/controller-check.py) that never invents a binding.
    add_test(NAME import-unattended COMMAND "${Python3_EXECUTABLE}" -B
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/import_unattended_tests.py"
             "$<TARGET_FILE:vex-sim-headless>")
    set_tests_properties(import-unattended PROPERTIES TIMEOUT 900)
    # Second import fixture (synthetic 88X: X-drive with out-of-order ports, VEXcode
    # motor_group lift, pneumatic clamp fired by team code through its 3-wire port).
    # The STEP needs .deps/cad-venv; without it the parser and profile checks run alone.
    add_test(NAME synthetic-88x COMMAND "${Python3_EXECUTABLE}" -B
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/synthetic_88x_tests.py"
             "$<TARGET_FILE:vex-sim-headless>")
    set_tests_properties(synthetic-88x PROPERTIES TIMEOUT 1200)
    # The CAD proposer (catalogue, wheel axles from each wheel's measured thin dimension,
    # pivots, layout, refusals; plus the 1516X X-drive when its assets are installed)
    # and the legacy lift/claw import path.
    add_test(NAME mechanism-proposal COMMAND "${Python3_EXECUTABLE}" -B
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/mechanism_proposal_tests.py")
    add_test(NAME import-pipeline COMMAND "${Python3_EXECUTABLE}" -B
             "${CMAKE_CURRENT_SOURCE_DIR}/tests/import_pipeline_tests.py")
  endif()
  add_executable(config-tests tests/config_tests.cpp)
  target_link_libraries(config-tests PRIVATE vexsim_config)
  target_include_directories(config-tests PRIVATE "${VEXSIM_DEPS}/json")
  add_test(NAME config COMMAND config-tests "${CMAKE_CURRENT_SOURCE_DIR}/robots/example/robot.json")
endif()
