package com.biomech.runtime

/**
 * One packaged render mesh geom (a MuJoCo geom of type mesh), resolved once from
 * the compiled model by [BiomechRuntime.meshGeometry]. This is load-time geometry,
 * not per-frame state: the mesh↔body binding and the mesh→body local frame live in
 * the compiled `mjModel` (not reliably in `model.xml`), so the runtime exports them.
 *
 * To draw the mesh skinned to the live pose, compose the owning body's world pose
 * (from [BiomechState.bodyPose], indexed by [bodyIndex]) with this geom's local
 * transform and each vertex:
 * ```
 * world_vertex = bodyPose[bodyIndex] ∘ {localPos, localQuatWxyz} ∘ vertex
 * ```
 *
 * @param bodyIndex owning MuJoCo body id; the index into [BiomechState.bodyPose]
 *        (7 doubles per body) and a [ModelInfo.bodies] entry.
 * @param localPos geom-frame position relative to its body, length 3 (metres).
 * @param localQuatWxyz geom-frame orientation relative to its body, `(w,x,y,z)`,
 *        length 4 — the same quaternion convention as `bodyPose`/`sitePose`.
 * @param vertices mesh-local vertex positions as `xyz` triples (length `3 · vertexCount`).
 * @param indices triangle vertex indices as int triples (length `3 · triangleCount`),
 *        **0-based within this geom's own [vertices]** — index directly, no offset.
 */
data class MeshGeom(
    val bodyIndex: Int,
    val localPos: DoubleArray,
    val localQuatWxyz: DoubleArray,
    val vertices: FloatArray,
    val indices: IntArray,
) {
    val vertexCount: Int get() = vertices.size / 3
    val triangleCount: Int get() = indices.size / 3

    // Arrays in a data class: use identity equals/hashCode (each resolve yields a
    // distinct instance); overridden only to silence the array-in-data-class warning.
    override fun equals(other: Any?): Boolean = this === other
    override fun hashCode(): Int = System.identityHashCode(this)
}
