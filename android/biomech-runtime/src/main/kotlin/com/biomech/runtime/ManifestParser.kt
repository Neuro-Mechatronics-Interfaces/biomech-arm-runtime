package com.biomech.runtime

import org.json.JSONObject

/**
 * Parses the runtime manifest JSON (`bio_get_manifest`) and the optional package
 * manifest JSON into a [ModelInfo]. Pure and dependency-light (android `org.json`
 * only) so it is unit-testable on the JVM without a device.
 */
internal object ManifestParser {

    fun build(runtimeJson: String, packageJson: String?): ModelInfo {
        val rt = JSONObject(runtimeJson)
        val counts = rt.getJSONObject("counts")

        val channels = mutableListOf<ActivationChannel>()
        val chArr = rt.optJSONArray("activation_channels")
        if (chArr != null) {
            for (i in 0 until chArr.length()) {
                val c = chArr.getJSONObject(i)
                channels += ActivationChannel(
                    index = c.optInt("index", i),
                    name = c.optString("name", "actuator_$i"),
                    minimum = c.optDouble("minimum", 0.0),
                    maximum = c.optDouble("maximum", 1.0),
                    isMuscle = c.optBoolean("is_muscle", false),
                    hasActivation = c.optBoolean("has_activation", false),
                )
            }
        }

        val viz = mutableListOf<MuscleVizGeometry>()
        val vizObj = rt.optJSONObject("muscle_viz_geometry")
        val channelFingerprint = vizObj?.optString("channel_fingerprint", "") ?: ""
        val omittedVizChannels = buildList {
            val omitted = vizObj?.optJSONArray("omitted_channel_indices")
            if (omitted != null) for (i in 0 until omitted.length()) {
                val index = omitted.optInt(i, -1)
                require(index in channels.indices) { "omitted muscle viz channel out of range: $index" }
                add(index)
            }
        }
        val vizArr = vizObj?.optJSONArray("geometries")
        if (vizArr != null) {
            val seen = HashSet<Int>()
            for (i in 0 until vizArr.length()) {
                val go = vizArr.getJSONObject(i)
                val channelIndex = go.optInt("channel_index", -1)
                require(channelIndex in channels.indices) {
                    "muscle visualization channel index out of range: $channelIndex"
                }
                require(seen.add(channelIndex)) {
                    "duplicate muscle visualization channel index: $channelIndex"
                }
                val points = mutableListOf<MuscleVizPoint>()
                val pa = go.optJSONArray("points")
                if (pa != null) {
                    for (p in 0 until pa.length()) {
                        val po = pa.getJSONObject(p)
                        val xyz = po.optJSONArray("local_pos")
                        require(xyz != null && xyz.length() >= 3) { "muscle viz point local_pos[3] required" }
                        points += MuscleVizPoint(
                            bodyIndex = po.optInt("body_index", -1),
                            kind = po.optInt("kind", -1),
                            sourceType = po.optInt("source_type", -1),
                            sourceIndex = po.optInt("source_index", -1),
                            localPosition = floatArrayOf(
                                xyz.optDouble(0).toFloat(), xyz.optDouble(1).toFloat(),
                                xyz.optDouble(2).toFloat(),
                            ),
                        )
                    }
                }
                require(points.size in 2..MUSCLE_VIZ_MAX_POINTS_PER_PATH) {
                    "muscle viz geometry point count must be in 2..$MUSCLE_VIZ_MAX_POINTS_PER_PATH"
                }
                viz += MuscleVizGeometry(
                    channelIndex = channelIndex,
                    tendonIndex = go.optInt("tendon_index", -1),
                    provenanceFlags = go.optInt("provenance_flags", 0),
                    points = points,
                )
            }
        }
        require(viz.none { it.channelIndex in omittedVizChannels }) {
            "muscle visualization channel cannot be both present and omitted"
        }

        // Joints (ABI minor 4): name/type/addresses/range for building inverse-
        // activation joint targets by name. Present since manifest schema_version 2.
        val joints = mutableListOf<JointInfo>()
        val jArr = rt.optJSONArray("joints")
        if (jArr != null) {
            for (i in 0 until jArr.length()) {
                val jo = jArr.getJSONObject(i)
                val rangeArr = jo.optJSONArray("range")
                val range = DoubleArray(2)
                if (rangeArr != null && rangeArr.length() >= 2) {
                    range[0] = rangeArr.optDouble(0, 0.0)
                    range[1] = rangeArr.optDouble(1, 0.0)
                }
                joints += JointInfo(
                    index = jo.optInt("index", i),
                    name = jo.optString("name", "joint_$i"),
                    type = jo.optInt("type", -1),
                    qposAdr = jo.optInt("qposadr", -1),
                    dofAdr = jo.optInt("dofadr", -1),
                    limited = jo.optBoolean("limited", false),
                    range = range,
                )
            }
        }

        // Bodies (ABI minor 6): index/name/parent, index-aligned to bodyPose (7
        // doubles per body). Present since manifest schema_version 2.
        val bodies = mutableListOf<BodyInfo>()
        val bArr = rt.optJSONArray("bodies")
        if (bArr != null) {
            for (i in 0 until bArr.length()) {
                val bo = bArr.getJSONObject(i)
                bodies += BodyInfo(
                    index = bo.optInt("index", i),
                    name = bo.optString("name", "body_$i"),
                    parent = bo.optInt("parent", -1),
                )
            }
        }

        // Identity/profiles come from the package manifest when available; the
        // runtime manifest uses a generic model_id ("biomech-model") and has no
        // package hash or output_profiles.
        var modelId = rt.optString("model_id", "")
        var packageHash = ""
        val profiles = mutableListOf<String>()
        if (packageJson != null) {
            val pkg = JSONObject(packageJson)
            val pkgViz = pkg.optJSONObject("muscle_viz_geometry")
            val pkgFingerprint = pkgViz?.optString("channel_fingerprint", "") ?: ""
            if (pkgFingerprint.isNotEmpty() && channelFingerprint.isNotEmpty()) {
                require(pkgFingerprint == channelFingerprint) {
                    "package/runtime activation channel fingerprint mismatch"
                }
            }
            modelId = pkg.optString("model_id", modelId)
            packageHash = pkg.optString("model_hash", "")
            val pkgObj = pkg.optJSONObject("package")
            if (packageHash.isEmpty() && pkgObj != null) {
                packageHash = pkgObj.optString("package_hash", "")
            }
            val profArr = pkg.optJSONArray("output_profiles")
            if (profArr != null) {
                for (i in 0 until profArr.length()) {
                    val p = profArr.optJSONObject(i)
                    val name = p?.optString("name") ?: profArr.optString(i)
                    if (!name.isNullOrEmpty()) profiles += name
                }
            }
        }
        // A default profile name is always advertised so callers have something to
        // pass to pollState even before packages declare profiles.
        if (profiles.isEmpty()) profiles += DEFAULT_PROFILE

        // Afferent (muscle-spindle) block: count of spindle muscles == afferent_ia
        // length, plus the active fusimotor mode (BioFusimotorMode; -1 if absent).
        var nspindle = 0
        var fusimotorMode = -1
        val aff = rt.optJSONObject("afferent")
        if (aff != null) {
            nspindle = aff.optJSONArray("spindle_muscles")?.length() ?: 0
            fusimotorMode = if (aff.isNull("fusimotor_mode")) -1 else aff.optInt("fusimotor_mode", -1)
        }

        return ModelInfo(
            modelId = modelId.ifEmpty { "unknown" },
            packageHash = packageHash,
            mujocoVersion = rt.optString("mujoco_version", ""),
            nq = counts.optInt("nq"),
            nv = counts.optInt("nv"),
            nu = counts.optInt("nu"),
            na = counts.optInt("na"),
            nsite = counts.optInt("nsite"),
            ntendon = counts.optInt("ntendon"),
            nspindle = nspindle,
            nbody = counts.optInt("nbody", bodies.size),
            fusimotorMode = fusimotorMode,
            modelTimestepS = rt.optDouble("physics_timestep_s", 0.002),
            activationIntervalS = rt.optDouble("activation_interval_s", 0.010),
            substepsPerFrame = rt.optInt("substeps_per_frame", 0),
            channels = channels,
            outputProfiles = profiles,
            channelFingerprint = channelFingerprint,
            muscleVizGeometry = viz,
            muscleVizOmittedChannels = omittedVizChannels,
            joints = joints,
            bodies = bodies,
        )
    }

    const val DEFAULT_PROFILE = "online_emg_default"
}
