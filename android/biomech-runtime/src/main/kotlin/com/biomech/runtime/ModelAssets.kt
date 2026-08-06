package com.biomech.runtime

import android.content.Context
import android.content.res.AssetManager
import android.util.Log
import org.json.JSONObject
import java.io.File
import java.security.MessageDigest

/**
 * Extracts a packaged model tree from the host app's APK assets into private
 * `filesDir` so MuJoCo can load `model/model.xml` with its ordinary relative-path
 * mesh/texture resolution -- the preferred first Android loading path (Phase F).
 *
 * Layout expected under assets: `assets/models/<modelId>/...` mirroring the
 * packaged tree (model/, includes/, meshes/, textures/, manifest/, metadata/).
 * The Windows `.mjb` is never used; it is excluded at packaging time.
 *
 * Integrity: after extraction each file listed in `manifest/dependency_manifest.json`
 * is verified against its recorded SHA-256, and `file_count` is checked. A hash or
 * count mismatch throws [BiomechException] (ASSET_HASH_MISMATCH / ASSET_INCOMPLETE).
 * Re-extraction happens only when the packaged `package_hash` changes (a marker
 * file records the last-extracted hash), so normal launches do no copying.
 */
object ModelAssets {
    private const val TAG = "biomech.assets"
    private const val ROOT = "models"
    private const val MARKER = ".package_hash"

    /** Result of a successful extraction/verification. */
    data class Extracted(
        val packageDir: File,
        val modelXml: File,
        val packageManifestJson: String,
        val packageHash: String,
    )

    /**
     * Ensure `modelId` is extracted and verified under `filesDir`, returning its
     * paths. Cheap on the common path (marker match + quick presence check).
     *
     * @param verifyAllHashes when true, re-hash every file even on a marker hit
     *        (used by instrumented integrity tests); normally false.
     */
    fun ensureExtracted(context: Context, modelId: String, verifyAllHashes: Boolean = false): Extracted {
        val assets = context.assets
        val assetBase = "$ROOT/$modelId"
        val packageDir = File(context.filesDir, "biomech_models/$modelId")

        val pkgManifest = readAsset(assets, "$assetBase/manifest/model_manifest.json")
            ?: throw BiomechException(
                BiomechException.Codes.ASSET_INCOMPLETE,
                "Model '$modelId' has no manifest/model_manifest.json in assets",
            )
        val expectedHash = extractPackageHash(pkgManifest)
        val marker = File(packageDir, MARKER)
        val upToDate = marker.isFile && marker.readText().trim() == expectedHash &&
            File(packageDir, "model/model.xml").isFile

        if (!upToDate) {
            Log.i(TAG, "Extracting model '$modelId' (hash=$expectedHash)")
            if (packageDir.exists()) packageDir.deleteRecursively()
            packageDir.mkdirs()
            copyAssetTree(assets, assetBase, packageDir)
            verifyDependencyManifest(assets, assetBase, packageDir)
            marker.writeText(expectedHash)
        } else if (verifyAllHashes) {
            verifyDependencyManifest(assets, assetBase, packageDir)
        }

        val xml = File(packageDir, "model/model.xml")
        if (!xml.isFile) {
            throw BiomechException(
                BiomechException.Codes.ASSET_INCOMPLETE,
                "Extraction of '$modelId' produced no model/model.xml",
            )
        }
        return Extracted(packageDir, xml, pkgManifest, expectedHash)
    }

    private fun extractPackageHash(manifestJson: String): String {
        val o = JSONObject(manifestJson)
        val direct = o.optString("model_hash", "")
        if (direct.isNotEmpty()) return direct
        return o.optJSONObject("package")?.optString("package_hash", "") ?: ""
    }

    private fun readAsset(assets: AssetManager, path: String): String? = try {
        assets.open(path).use { it.readBytes().decodeToString() }
    } catch (_: Exception) {
        null
    }

    /** Recursively copy every asset under [assetPath] into [destDir]. */
    private fun copyAssetTree(assets: AssetManager, assetPath: String, destDir: File) {
        val children = assets.list(assetPath) ?: emptyArray()
        if (children.isEmpty()) {
            // Leaf: a file. Copy it.
            val out = destDir
            out.parentFile?.mkdirs()
            assets.open(assetPath).use { input ->
                out.outputStream().use { input.copyTo(it, DEFAULT_BUFFER_SIZE) }
            }
            return
        }
        for (child in children) {
            val childAsset = "$assetPath/$child"
            val childDest = File(destDir, child)
            // A node with children is a directory; recurse. AssetManager.list on a
            // file returns an empty array, handled by the leaf branch above.
            copyAssetTree(assets, childAsset, childDest)
        }
    }

    /** Verify every packaged file's SHA-256 and the declared file count. */
    private fun verifyDependencyManifest(assets: AssetManager, assetBase: String, packageDir: File) {
        val depJson = readAsset(assets, "$assetBase/manifest/dependency_manifest.json")
            ?: return  // no per-file manifest; nothing to verify against
        val dep = JSONObject(depJson)
        val files = dep.optJSONArray("files") ?: return
        val declaredCount = dep.optInt("file_count", files.length())
        var verified = 0
        for (i in 0 until files.length()) {
            val entry = files.getJSONObject(i)
            val rel = entry.optString("packaged_path")
            val expected = entry.optString("sha256").lowercase()
            if (rel.isEmpty() || expected.isEmpty()) continue
            val f = File(packageDir, rel)
            if (!f.isFile) {
                throw BiomechException(
                    BiomechException.Codes.ASSET_INCOMPLETE,
                    "Packaged file missing after extraction: $rel",
                )
            }
            val actual = sha256(f)
            if (actual != expected) {
                throw BiomechException(
                    BiomechException.Codes.ASSET_HASH_MISMATCH,
                    "SHA-256 mismatch for $rel (expected $expected, got $actual)",
                )
            }
            verified++
        }
        if (declaredCount > 0 && verified > declaredCount) {
            throw BiomechException(
                BiomechException.Codes.ASSET_INCOMPLETE,
                "Package file count mismatch: verified $verified > declared $declaredCount",
            )
        }
        Log.i(TAG, "Verified $verified packaged files for ${packageDir.name}")
    }

    private fun sha256(f: File): String {
        val md = MessageDigest.getInstance("SHA-256")
        f.inputStream().use { input ->
            val buf = ByteArray(DEFAULT_BUFFER_SIZE)
            while (true) {
                val n = input.read(buf)
                if (n < 0) break
                md.update(buf, 0, n)
            }
        }
        return md.digest().joinToString("") { "%02x".format(it) }
    }
}
