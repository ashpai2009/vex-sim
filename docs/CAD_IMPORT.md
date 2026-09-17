# CAD import strategy (future)

V0 uses reproducible primitives; no CAD converter is required at startup. Onshape STEP will later be converted offline with optional FreeCAD/OpenCascade. Store source CAD, converted visual meshes, and derived collision meshes under gitignored `assets/local/` and `assets/generated/` until redistribution rights are confirmed.

Visual geometry is detailed but non-colliding. Collision geometry is a small collection of primitives or verified convex hulls. One rigid assembly is one physics body; do not simulate every fastener. Raw CAD does not identify functioning mechanisms automatically.

A versioned manifest will name bodies/components and declare mass/inertia, parent/child joints, axes, limits, actuators, ratios, and sensor locations. Validate finite numeric values, mass, axes, relative asset paths, mesh types and containment before generating MJCF. Never execute asset-provided scripts. Generated meshes/model files should record input hashes and converter version.

Wheel drive direction and collision support must come from explicit drivetrain configuration. Mass properties require material/measurement data; visual STEP shape alone is insufficient. Official Override assets should be obtained locally and checked against official dimensions before replacing development placeholders.
