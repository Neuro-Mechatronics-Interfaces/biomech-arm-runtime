# patches/mujoco/

Reserved for Phase 8. **Do not fork MuJoCo** to change activation dynamics.
Prefer, in order: standard MuJoCo muscle actuators → MJCF parameter changes →
MuJoCo callbacks → a custom actuator plugin (the right home for fatigue,
recruitment thresholds, history dependence, unusual force generation).

Only when behavior cannot be expressed through the public API or plugin system:

1. Vendor MuJoCo as a git submodule at an exact release tag (`vendor/mujoco`,
   built via the `windows-source-release` preset).
2. Store modifications as small `*.patch` files here.
3. Apply them automatically during CMake configuration.
4. Build the patched engine as a private DLL with an identifiable version string.
5. Run upstream MuJoCo tests plus project regression tests in CI, reconstructing
   the patched build from a clean checkout.

Never edit installed Python packages or global MuJoCo files.
