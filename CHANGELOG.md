# Unreleased

## Breaking Changes

- Removed support for Python 3.10, which `tinyobjloader` 2.0 no longer supports and which reached end of life in October 2026

## Features

- Extended `Converter(strict=True)` and `--strict` to fail on URDF specification violations, collecting all violations and missing mass-source errors before stage creation
  - Fails on missing `<limit>` for `revolute` and `prismatic` joints and missing `effort` or `velocity` on `<limit>` in URDF 1.0 / 1.1
  - Fails on existing parser warnings (unsupported version, invalid or empty `<geometry>`, misplaced reserved tags, missing `<mesh filename>`, missing `<safety_controller k_velocity>`, undefined material references, and version-gated features)
  - Fails on required `urdf.xsd` attributes and elements (`<sphere radius>`, `<cylinder radius>` / `length`, and `<visual>` / `<collision>` `<geometry>`)

## Dependencies

- Updated to `usd-exchange>=3.1.0,<4`, which still uses OpenUSD 26.08
- Updated to `tinyobjloader>=2.0.1,<3`, its first stable 2.0 release
  - Installing on Python 3.13 no longer builds `tinyobjloader` from source, which required a C++ compiler
  - OBJ meshes load faster and with less memory; the converted USD is unchanged
  - The warning for an OBJ file that cannot be opened now ends with `tinyobjloader`'s `I/O error` message

## Fixes

- Fixed a link attached to a merged inertial-only child (the KDL dummy-inertia pattern described under 0.4.0) being dropped along with its joint
  - The link is now authored under the rigid body that received the merged inertia, and its pose includes the fixed joint to the merged child
  - Its joint is authored with that rigid body as `body0`

# 0.4.0

## Breaking Changes

- Renamed `inputs:DiffuseTexture` to `inputs:ColorTexture` on textured materials, following `usd-exchange` 3
- Visual materials now include an OpenPBR (MaterialX) shader, so their Material Interface inputs have changed
  - `diffuseColor` is now `color`, and emissive materials have an `emissiveLuminance` input
  - `ior` is authored on the `UsdPreviewSurface` and OpenPBR shaders rather than on the Material Interface
  - Use `--no-openpbr` to author the previous `UsdPreviewSurface` only materials

## Features

- Added a warning for a link authored as a rigid body with no mass source
  - A link has no mass source when neither it nor any descendant has a collision or an `<inertial>` with positive mass. A visual does not count
  - An empty link and a link with only a visual follow the same rule. A descendant that supplies mass keeps the link silent
  - The link is still authored as a rigid body without `MassAPI`, so simulators use a default mass
  - A visual-only link on a fixed joint does not warn when no ancestor is a rigid body, because that joint welds it to the world
  - A link on a fixed joint that a mimic joint references is checked the same way
- Added `--strict` and `Converter(strict=True)` to fail conversion instead of warning
- Added OpenPBR (MaterialX) shaders to visual materials, alongside the existing `UsdPreviewSurface` shaders
  - Both shaders are driven by a shared Material Interface, so renderers with MaterialX support render the OpenPBR shader and all others fall back to `UsdPreviewSurface`
  - Emissive colors use an OpenPBR `emission_luminance` of 1000 nits, the `usd-exchange` default
  - OpenPBR limits emissive colors to 1.0, so brighter colors are normalized and the excess is carried by the luminance
  - Added the `--no-openpbr` CLI flag and `openpbr` converter argument to author only `UsdPreviewSurface` shaders
- Added support for Python 3.13
- Added a warning for an unrecognized `<robot version>`, which is converted as URDF 1.0
- Added URDF 1.1 `<capsule>` geometry as `UsdGeomCapsule`
  - `radius` and `length` are required and must be non-negative finite values
  - `length` is the cylindrical section only, not including the hemispherical caps
  - A `<capsule>` in a URDF older than 1.1 still converts, and a warning is emitted
- Added URDF 1.1 `origin.quat_xyzw` as an alternative to `origin.rpy`
  - The quaternion is `(x, y, z, w)` and is normalized after parsing
  - It applies to link inertial, visual, and collision origins, and to joint origins
  - Inertial orientation is baked into `physics:principalAxes` and `newton:inertia` the same way as `rpy`
  - Specifying both `rpy` and `quat_xyzw` on the same origin is an error in URDF 1.1 and newer
  - `quat_xyzw` in a URDF older than 1.1 still converts, and a warning is emitted. If `rpy` is also present, conversion uses `rpy` and leaves the parsed `quat_xyzw` unchanged
- Added URDF 1.2 joint limit attributes `acceleration`, `deceleration`, and `jerk`
  - On URDF 1.2, `urdf:limit:effort`, `urdf:limit:acceleration`, `urdf:limit:deceleration`, and `urdf:limit:jerk` are authored only when the URDF specifies them
  - In a URDF older than 1.2, `acceleration`, `deceleration`, and `jerk` warn and are not authored. An omitted `effort` is still authored as `0.0`
  - In URDF 1.2, revolute and prismatic joints must provide both `lower` and `upper`, with `upper` greater than or equal to `lower`. Other joint types default an omitted `lower` and `upper` to negative and positive infinity
  - In URDF 1.2, a negative `effort`, `velocity`, `acceleration`, `deceleration`, or `jerk` is an error

## Fixes

- Origin orientations are now computed in double precision
  - Authored values may differ in the last digit or by quaternion sign (`q` and `-q` are the same rotation)
- A fixed-joint child with only a visual is no longer authored as a rigid body without mass
  - When an ancestor is a rigid body, the prim and its visual stay, and the fixed joint is not authored
  - When no ancestor is a rigid body, the link stays a rigid body and the fixed joint is authored. That joint welds it to the world, so conversion does not warn
- Stopped authoring `newton:velocityLimit` for a missing or non-positive URDF `<limit velocity>`
  - A positive velocity is still converted and authored
  - An omitted velocity, or an explicit `0`, is left unlimited, with no warning
  - A negative velocity is left unlimited and a warning is emitted, because `NewtonJointAPI`'s range is `(0, inf]`
- Fixed `physics:centerOfMass` to be authored at the link origin when `<inertial>` omits `<origin>`
  - Previously it was left unauthored, so consumers derived the center of mass from collision geometry

## Dependencies

- Updated to `usd-exchange>=3.0.1`, which uses OpenUSD 26.08
  - `usd-exchange` 2.x and OpenUSD 25.05 are no longer supported

# 0.3.4

## Fixes

- Fixed duplicate mass for links whose inertia is stored on an inertial-only child connected by a fixed joint (the KDL dummy-inertia pattern)
  - Previously both links were authored as rigid bodies, and the parent had no `MassAPI`, so USD also derived mass for it from its collision volume
  - The child's mass, center of mass, and inertia tensor are now authored on the parent via `UsdPhysics.MassAPI` and `NewtonMassAPI`, transformed by the fixed joint origin
  - The child link and the fixed joint are no longer authored
  - A parent that already has `<inertial>` or a child on a non-fixed joint is left unchanged. When several children match, only the first is merged

# 0.3.3

## Fixes

- Fixed `physics:body0` to reference the closest ancestor with a rigid body, rather than a ghost link that has none
  - `UsdPhysics` already resolved such references by walking ancestors, so this does not change how the articulation is parsed; it makes the authored relationship more intuitive so consumers can read `body0` directly
  - The `origin` of any fixed joints dropped along the way is accumulated into `physics:localPos0` / `physics:localRot0`
- Ghost links no longer emit empty `over` prims into the Physics layer
- Fixed `physics:principalAxes` to be derived from the body-frame inertia tensor, the same source as `newton:inertia`
  - Previously the axes were eigendecomposed from the unrotated URDF tensor and `origin.rpy` was composed on afterward, which did not preserve the eigenvector sign convention
- Fixed eigenvalue degeneracy detection to use a relative tolerance, so principal axes depend on the inertia tensor's shape rather than its magnitude
- Fixed an invalid zero `physics:principalAxes` authored when `<inertial>` specifies `origin` and `mass` but no `<inertia>`
  - Principal axes and diagonal inertia are now authored only when an inertia tensor is present

# 0.3.2

## Fixes

- Fixed `newton:inertia` body-frame transform to account for inertial `origin.rpy`
- Fixed `newton:mimicCoef0` authoring to be in degrees for angular followers
  - URDF authors `<mimic offset>` in the follower joint's position units (radians for revolute and continuous)
  - NewtonMimicAPI documents coef0 in degrees, so angular need to be converted
  - Prismatic followers were already correct as were coef1, which is dimensionless.
  - Important: Newton 1.4 and older fail to handle the degrees-to-radians conversion for `coef0` when loading USD assets
    - This is fixed in Newton 1.5 and newer

# 0.3.1

## Fixes

- Stopped assigning an articulation root when there are no joints. Jointless URDFs are unarticulated props
- Improved error messages for invalid float3/float4 attributes in the source data
- Fixed a load error that occurred when material names or material ids are missing in Collada (DAE) files

# 0.3.0

## Features

- Added conversion support for `<dynamics>` friction & damping as well as `<limits>` velocity via `NewtonJointAPI`

## Fixes

- Fixed principal axes orientation extracted from the URDF inertia tensor with non-zero products of inertia
  - Previouly, the authored `physics:principalAxes` did not correctly reconstruct the URDF inertia tensor via `R * diag * R^T`, it had the correct eigenvalues, but the wrong orientation.

## Dependencies

- Updated to newton-usd-schemas>=0.4.0

# 0.2.0

## Features

- Inertia is now exported as a double[6] tensor via `NewtonMassAPI`, allowing exact URDF inertia to be round-tripped without decomposition.
  - The traditional `PhysicsMassAPI` principal axes & diagonal inertia are also exported for applications that do not read the `newton:inertia` attribute.

## Dependencies

- Updated to newton-usd-schemas>=0.3.1

# 0.1.3

## Fixes

- Changed interpretation for ghost links
  - Intermediate links with explicit 0 mass, 0 inertia, no visual/collision shapes, and connected via fixed joints are now also treated as Ghost Links (previously only leaf links were considered)
  - Ghost links with explicit 0 mass & 0 inertia no longer have PhysicsMassAPI applied

# 0.1.2

## Fixes

- Changed interpretation for leaf ghost links
  - When a chain of fixed joints connects links with no visual/collision/intertia data, those joints are ignored & those links are considered non-physics Xform prims in USD (i.e. no `RigidBodyAPI` will be applied).
- Enhanced error checking for mimic joints

# 0.1.1

## Fixes

- Fixed incorrect joint body0 targets for URDF files containing a Ghost Link

# 0.1.0

## Features

- Added support for the local `file://` protocol for external references (meshes and textures)
- Applied all current Newton USD Schemas (v0.1.0) alongside UsdPhysics schemas
  - URDF joint mimics are now converted via `NewtonMimicAPI`

## Fixes

- Corrected inertia calculations to be consistent across platforms during eigenvector decomposition 

## Dependencies

- Updated to usd-exchange>=2.2.2
- Updated to newton-usd-schemas>=0.1.0

# 0.1.0b1

## Features

- Calibration, Dynamics, Safety Controller, and Mimic are all converted as custom attributes on the Joint prim
- Convert custom elements as Scopes and custom attributes with `custom` and `urdf:` namespace
- Adapted link handling for URDF's "ghost link" convention, where the first link may be a
  purely used to identifiy fixed vs floating articulations

## Fixes

- Stopped triangulating OBJ meshes to support n-gons
- Fixed handling of URDF materials with no material name

## Documentation

- Added benchmarks reporting for several URDF datasets
- Added documentation on how to specify ROS packages

# 0.1.0a2

## Features

- Added conversion of DAE embedded materials to `UsdPreviewSurface` materials
- Improved performance by optimizing numpy processing when converting STL, OBJ, and DAE meshes

## Fixes

- Fixed several DAE mesh conversion issues
  - Fixed to correctly parse even when the DAE file structure is corrupted
  - Fixed an issue where the UV array could not be acquired correctly in some cases
  - Fixed `familyType` attribute when meshes contain subsets
- Fixed OBJ per-face material assignments via `UsdGeomSubsets`
- Fixed material overrides beween native URDF & embedded OBJ/DAE materials
  - We now match `rviz` & `urdfviewer` where embedded OBJ/DAE materials take priority over URDF materials
- Fixed texture wrapping behaviour using `repeat` mode on all `UsdUvTexture` shaders
  - The `wrapMode` is exposed on the material interface so users can change it as needed
- Fixed color issue related to the specular workflow
  - Specular workflow has been unconditionally disabled. There is no meaningful mapping of URDF specular color (phong based materials) to UsdPreviewSurface (simplistic PBR based materials) so we ignore specular color for now. This gives results more closely matching `rviz` & `urdfviewer`
- Fixed URDF Parser to allow invalid `axis` specification on `fixed` joints
  - Many sample assets have `axis="0 0 0"` on fixed joints, which is meaningless but harmless
- Fixed URDF Parser to handle errors when no links exist in the file

## Documention

- Update Concept Mapping document to reflect new stance on material overrides

# 0.1.0a1

## Features

- **USD Asset Structure**
  - Output Assets are completely standalone with no dependencies on the source URDF, OBJ, DAE, or STL files
  - Atomic Component structure with Asset Interface layer and payloaded contents
  - Separate geometry, material, and physics content layers for easy asset-reuse across domains
  - Library-based asset references for meshes and materials to avoid heavy data duplication
  - Explicit USD stage metadata with units (meters, kilograms) and up-axis (Z)
- **Link Conversion**
  - URDF links are converted as `UsdGeom.Xform` prims with `UsdPhysics.RigidBodyAPI` applied
  - The root link has `UsdPhysics.ArticulationRootAPI` applied to indicate the root of the kinematic tree
  - Links are nested in USD, reflecting the kinematic hierarchy of the source URDF rather than the XML file structure
  - Complete mass properties including explicit inertia & center of mass via `UsdPhysics.MassAPI`
- **Joint Conversion**
  - Revolute joints as `UsdPhysics.RevoluteJoint` with angular limits
  - Continuous joints as `UsdPhysics.RevoluteJoint` without limits
  - Prismatic joints as `UsdPhysics.PrismaticJoint` with linear limits
  - Fixed joints as `UsdPhysics.FixedJoint`
  - Planar joints as `UsdPhysics.Joint` with the appropriate `UsdPhysics.LimitAPI` applied to constrain the locked DOFs
  - Floating joints (bodies are free by default in USD)
  - All joints have automatic joint frame alignment between Body0 and Body1, accounting for URDF joint axis, position, and orientation.
  - Joint limits for velocity & effort have no equivalent in `UsdPhysics`, but are authored as custom attributes `urdf:limit:velocity` and `urdf:limit:effort` respectively.
- **Geometry Conversion**
  - All visual and collision geometry is converted to USD
    - Visuals are set with `default` UsdPurpose and colliders with `guide` UsdPurpose
  - `UsdPhysics.CollisionAPI` is applied to colliders
  - Meshes as `UsdGeom.Mesh`
    - Automatic mesh library generation with reference-based asset structure, to avoid duplicate topology
    - STL files converted to USD using `numpy-stl` and `usd-exchange` with normal processing
    - OBJ files converted using `tinyobjloader` and `usd-exchange` with UV coordinates and normal mapping
    - DAE files converted using `pycollada` and `usd-exchange` with UV coordinates, normal mapping, and `UsdGeom.Subset` support
    - OBJ and DAE files specifying multiple meshes convert as a list of meshes under a common parent prim
    - `UsdPhysics.MeshCollisionAPI` is applied to mesh colliders with convex hull specified as the approximation preference
  - Spheres as `UsdGeom.Sphere`
  - Boxes as `UsdGeom.Cube` with scale transforms
  - Cylinders as `UsdGeom.Cylinder`
- **Visual Material and Texture Conversion**
  - All materials are converted to `UsdShade.Material` graphs using `UsdPreviewSurface` shaders, and encapsulated as instanceable material interfaces
  - PNG texture support with automatic texture copying and path resolution
  - URDF materials convert rgba as diffuse color and opacity, with support for diffuse textures
  - OBJ embedded materials (MTL files) convert diffuse color, specular color, dissolve (opacity), roughness (not shininess), metallic, and ior
    - diffuse, specular, normal/bump, roughness, metallic, and opacity textures are all supported
- **Prim Naming**
  - If URDF/DAE/OBJ names are not valid USD specifiers they are automatically transcoded & made unique & valid
  - Display name metadata preserves the original source names on the USD Prims
- **Command Line Interface**
  - Input is an URDF file and default output is a USD Layer as a structured Atomic Component with an Asset Interface USDA layer
    - All heavy data is compressed binary data (via USDC layers) while lightweight data is plain text for legibility
  - Optional comment string embedded into all authored USD Layers
  - Optional Stage flattening for single-file output
  - Optionally skip the `UsdPhysics.Scene` (this may be desirable for multi-asset setups)
  - Error handling with graceful failures
  - Enable verbose output for debugging (exposes any traceback info)
- **Python API**
  - Full programmatic access via `urdf_usd_converter.Converter` class with configurable parameters for all CLI flags
  - Enables interactive editing of the USD Layers after conversion

# Known Limitations

## USD Data Conversion

- **Joint Conversion**
  - Calibration and Safety Controller have no equivalent in `UsdPhysics` nor `NewtonPhysics` schemas
  - These are all converted as custom attributes on the Joint prim
- **Geometry Conversion**
  - No other file formats beyond OBJ/DAE/STL are supported
  - For DAE files, only "TriangleSet", "Triangles", "Polylist", and "Polygons" are supported
  - For OBJ files, only objects with faces are supported (i.e. no points, lines, or free-form curves/surfaces)
- **Visual Material and Texture Conversion**
  - Projection shaders for basic geometry primitives (box, cylinder, sphere) are not implemented
  - More accurate PBR materials (e.g. OpenPBR via UsdMtlx) are not implemented
- **Other Elements**
  - Transmission, Gazebo, and other out-of-spec URDF extensions have no equivalent in `UsdPhysics`
  - These are all converted as Scope Prims with custom attributes to retain the data

## Using the USD Asset in other USD Ecosystem applications

- The USD Asset contains nested rigid bodies within articulations.
  - Support for nested bodies in UsdPhysics is fairly new (as of USD 25.11), and some existing applications may not support this style of nesting.
