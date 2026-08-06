// biomech_viewer -- native GLFW/OpenGL renderer (Phase 6). STUB.
//
// The renderer is intentionally a separate process/thread that CONSUMES the
// state API (bio_poll_state) and never drives simulation timing. Target design:
//   * 60-120 Hz render loop, decoupled from the fixed-rate physics loop.
//   * Interpolate between the two most recent state snapshots.
//   * Display sim time and input age; color muscles by excitation/activation/
//     force; mark active fingertip contacts.
//   * Free camera movement without touching simulation state.
//   * A fully headless mode (this app simply not launched).
//
// Implementing the body requires GLFW + MuJoCo's mjv_/mjr_ visualization API
// (mjvScene, mjvCamera, mjvOption, mjrContext). That is deliberately deferred so
// the core runtime has no window-system dependency. Enable with
// -DBIOMECH_BUILD_VIEWER=ON once GLFW is available in the toolchain.
#include "biomech/biomech_api.h"

#include <cstdio>

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    std::printf(
        "biomech_viewer is a Phase 6 stub.\n"
        "It will render by polling bio_poll_state at 60-120 Hz and drawing with\n"
        "MuJoCo's mjv_/mjr_ API via GLFW, interpolating between the two most\n"
        "recent snapshots. The core runtime has no window-system dependency;\n"
        "the renderer is a decoupled consumer of the C ABI. See main.cpp header.\n");
    return 0;
}
