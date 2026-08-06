# MuJoCo Android compatibility patches

This directory holds **small, explained, deterministic** patches applied to the
pinned MuJoCo **3.2.6** source tree *only* for the Android (`arm64-v8a`)
cross-compile. They are applied by
`android/biomech-runtime/src/main/cpp/apply_mujoco_patches.cmake` as the
FetchContent `PATCH_COMMAND`, in sorted filename order, idempotently.

## Rules

- One concern per patch file; prefix with a two-digit order key (`00-`, `10-`…).
- Each `.patch` starts with a comment block explaining **why** it is needed and
  linking the exact NDK/compiler error it fixes.
- Never modify unrelated MuJoCo behavior. Never touch the desktop/Windows build —
  these patches are reached only through the Android FetchContent path.
- Keep 3.2.6. Do not upgrade MuJoCo to work around an Android issue; patch instead.

## Current status

**Empty.** No patch has been committed because the Android cross-compile has not
yet been run in this environment (no NDK is installed locally — see
`docs/android_port.md` → *Remaining blockers*). MuJoCo 3.2.6 is expected to build
for `arm64-v8a` with NDK r27 unmodified; if the first device build surfaces a
compile error, add the minimal patch here and document it. An empty directory is a
no-op: the unpatched pinned tree is used verbatim.

## Adding a patch (procedure)

```bash
# 1. Let CMake fetch MuJoCo once (into the module .cxx build dir), then:
cd <mujoco source dir>
git init -q && git add -A && git commit -qm base   # if not already a git tree
# 2. Make the minimal edit, then:
git diff > /path/to/repo/patches/mujoco/android/10-my-fix.patch
# 3. Prepend a comment header explaining the fix; re-run the Gradle build.
```
