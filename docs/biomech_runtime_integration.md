# Biomech runtime muscle visualization integration

## Contract

`muscle_viz_geometry` is a load-time, additive visualization capability. The
runtime resolves one optional path for each activation channel from the compiled
MuJoCo actuator transmission and its spatial-tendon path. A path contains body
indices, body-local points, source identifiers, tendon identity, and provenance
flags. Channels without two stable Cartesian points are listed as omitted and
are not represented by guessed coordinates.

The channel fingerprint covers the dense actuator index/name sequence. Consumers
compare the package manifest fingerprint with the runtime fingerprint before
using the paths. The AAR also validates every returned geometry channel index
and caches the point data at model load.

## Frame composition

Each point uses the same world-frame body pose contract as `BiomechState.bodyPose`:
`px, py, pz, qw, qx, qy, qz`. The renderer composes the point with the pose of
its `bodyIndex` for each frame. Dynamic tendon wrapping is not recomputed in the
Android renderer; stable anchors and the compiled path provenance are the
available visualization geometry.

## Activation semantics

The overlay uses `BiomechState.ctrl` as normalized excitation, labelled as
excitation or neural drive. `actuatorForce` is a separate optional diagnostic and
is not substituted into the overlay. Smoothing and onset effects are bounded UI
state. A travelling onset cue communicates a positive change in excitation only;
its animation phase is not a measured propagation velocity.

The default live-model overlay is the green model. A camera-reference overlay is
disabled unless a comparison explicitly requests target activation, so observed
camera pose is not conflated with EMG-derived excitation.

## Resource bounds

The contract contains a bounded number of tendon anchor points and never copies
raw STL vertices for the overlay. Geometry is resolved once and cached. Per-frame
work is limited to body-pose transforms, bounded channel state updates, and the
configured path draw budget. The manifest caps one stable path at 64 points; a
path outside that bound is omitted explicitly rather than copied into the render
hot path.

The MyoHID controller and Compose renderer are maintained outside this checkout;
this repository supplies the runtime, packager, AAR contract, and reusable pulse
state needed by that integration.
