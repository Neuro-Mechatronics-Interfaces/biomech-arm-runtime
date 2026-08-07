import org.gradle.api.GradleException

plugins {
    alias(libs.plugins.android.library)
    alias(libs.plugins.kotlin.android)
    alias(libs.plugins.maven.publish)
}

// ---------------------------------------------------------------------------
// Pins read from gradle.properties (see docs/android_port.md).
// ---------------------------------------------------------------------------
val biomechNdk: String = providers.gradleProperty("biomech.ndkVersion").get()
val biomechCmake: String = providers.gradleProperty("biomech.cmakeVersion").get()
val biomechAbi: String = providers.gradleProperty("biomech.abi").get()
val biomechCompileSdk: Int = providers.gradleProperty("biomech.compileSdk").get().toInt()
val biomechMinSdk: Int = providers.gradleProperty("biomech.minSdk").get().toInt()
val biomechMujocoTag: String = providers.gradleProperty("biomech.mujocoTag").get()
val biomechLibraryVersion: String = providers.gradleProperty("biomech.libraryVersion").get()

// Absolute path to the native runtime sources one level up from android/.
val repoRoot = rootProject.projectDir.parentFile

android {
    namespace = "com.biomech.runtime"
    compileSdk = biomechCompileSdk

    defaultConfig {
        minSdk = biomechMinSdk
        testInstrumentationRunner = "androidx.test.runner.AndroidJUnitRunner"
        consumerProguardFiles("consumer-rules.pro")

        ndk {
            // arm64-v8a ONLY for this milestone (see Phase C of the port brief).
            abiFilters += biomechAbi
        }

        externalNativeBuild {
            cmake {
                // Reuse the existing C++20 runtime; -std is set inside CMakeLists.
                arguments += listOf(
                    "-DBIOMECH_REPO_ROOT=${repoRoot.absolutePath.replace('\\', '/')}",
                    "-DBIOMECH_MUJOCO_TAG=$biomechMujocoTag",
                    "-DANDROID_STL=c++_shared",
                    // NDK r27 ships only lld (gold was removed). MuJoCo's
                    // MujocoLinkOptions.cmake probes `-fuse-ld=lld` and, if that probe
                    // spuriously fails (seen in the Release configure), falls back to
                    // `-fuse-ld=gold`, which clang then rejects as an invalid linker.
                    // Pre-seeding SUPPORTS_LLD skips the flaky probe and pins lld (which
                    // the Debug link already proved works in this NDK).
                    "-DSUPPORTS_LLD=ON",
                )
                // Build ONLY our library (+ its transitive libmujoco). Without this,
                // AGP builds every CMake target, including MuJoCo's sample/plugin
                // executables (user_eg*), which we neither need nor want to link.
                targets += "biomech_android"
            }
        }
    }

    ndkVersion = biomechNdk

    externalNativeBuild {
        cmake {
            path = file("src/main/cpp/CMakeLists.txt")
            version = biomechCmake
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            proguardFiles(getDefaultProguardFile("proguard-android-optimize.txt"), "proguard-rules.pro")
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_11
        targetCompatibility = JavaVersion.VERSION_11
    }
    kotlinOptions {
        jvmTarget = "11"
    }

    // The AAR carries libbiomech_android.so + libmujoco.so + libc++_shared.so for
    // arm64-v8a. No model assets ship in the library: the host app (sample or
    // MyoHID) supplies the packaged model tree so the AAR stays small and reusable.
    packaging {
        jniLibs {
            // Keep the debug symbols out of the release AAR; keep uncompressed .so
            // so Android can mmap them (extractNativeLibs=false semantics).
            useLegacyPackaging = false
        }
    }

    publishing {
        singleVariant("release") {
            withSourcesJar()
        }
    }

    testOptions {
        unitTests.isReturnDefaultValues = true
    }
}

dependencies {
    implementation(libs.androidx.core.ktx)
    implementation(libs.kotlinx.coroutines.android)

    // Pure-JVM unit tests (manifest parsing, arg validation, state decode). A real
    // org.json is added because the Android unit-test android.jar stubs it out.
    testImplementation(libs.junit)
    testImplementation("org.json:json:20240303")

    // Instrumented tests that load the native library on a device/emulator.
    androidTestImplementation(libs.androidx.junit)
    androidTestImplementation(libs.androidx.test.core)
    androidTestImplementation(libs.androidx.test.runner)
    androidTestImplementation(libs.androidx.test.rules)
}

// ---------------------------------------------------------------------------
// Fail fast with an actionable message if the pinned NDK / CMake are not
// installed, rather than letting CMake emit a cryptic toolchain error. This
// runs before any native configure.
// ---------------------------------------------------------------------------
val preflightNativeToolchain by tasks.registering {
    group = "verification"
    description = "Verify the pinned Android NDK and CMake are installed."
    doLast {
        val sdkDir = android.sdkDirectory
        val ndkDir = sdkDir.resolve("ndk/$biomechNdk")
        val cmakeDir = sdkDir.resolve("cmake/$biomechCmake")
        val problems = buildList {
            if (!ndkDir.isDirectory) add("Missing NDK $biomechNdk at $ndkDir")
            if (!cmakeDir.isDirectory) add("Missing CMake $biomechCmake at $cmakeDir")
        }
        if (problems.isNotEmpty()) {
            // Warn (do not fail): the Android Gradle Plugin auto-provisions the
            // pinned NDK/CMake from these coordinates when auto-download is enabled
            // (the default). This message is the actionable fallback for offline
            // setups or when auto-download is disabled.
            logger.warn(
                buildString {
                    appendLine("biomech-runtime: pinned native toolchain not yet installed:")
                    problems.forEach { appendLine("  - $it") }
                    appendLine("AGP will attempt to auto-provision it. If auto-download is off, run:")
                    appendLine("  sdkmanager \"ndk;$biomechNdk\" \"cmake;$biomechCmake\"")
                },
            )
        }
    }
}

tasks.matching { it.name.startsWith("externalNativeBuild") || it.name.startsWith("configureCMake") }
    .configureEach { dependsOn(preflightNativeToolchain) }

// ---------------------------------------------------------------------------
// 16 KB page-alignment guard (Google Play / Android 15+ 16 KB-page devices).
// Every packaged arm64-v8a .so must have its LOAD segments aligned to 0x4000.
// NDK r27 links 4 KB (0x1000) by default; the -Wl,-z,max-page-size=16384 flag in
// src/main/cpp/CMakeLists.txt bumps it to 16 KB. This task re-checks the built
// artifacts with llvm-readelf so a toolchain/flag regression fails the build
// instead of silently shipping a Play-non-compliant AAR. Runs after the release
// AAR is assembled. Set -Pbiomech.skipAlignCheck to bypass (e.g. offline NDK).
// ---------------------------------------------------------------------------
val verifySoAlignment by tasks.registering {
    group = "verification"
    description = "Assert every packaged arm64-v8a .so has 16 KB (0x4000) LOAD alignment."
    doLast {
        if (providers.gradleProperty("biomech.skipAlignCheck").isPresent) {
            logger.lifecycle("verifySoAlignment: skipped (biomech.skipAlignCheck set).")
            return@doLast
        }
        // Locate llvm-readelf in the pinned NDK.
        val ndkRoot = android.sdkDirectory.resolve("ndk/$biomechNdk")
        val hostTag = when {
            org.gradle.internal.os.OperatingSystem.current().isWindows -> "windows-x86_64"
            org.gradle.internal.os.OperatingSystem.current().isMacOsX -> "darwin-x86_64"
            else -> "linux-x86_64"
        }
        val exe = if (org.gradle.internal.os.OperatingSystem.current().isWindows) ".exe" else ""
        val readelf = ndkRoot.resolve("toolchains/llvm/prebuilt/$hostTag/bin/llvm-readelf$exe")
        if (!readelf.isFile) {
            throw GradleException(
                "verifySoAlignment: llvm-readelf not found at $readelf. " +
                    "Install NDK $biomechNdk or pass -Pbiomech.skipAlignCheck to bypass.",
            )
        }
        // Inspect ONLY the release-packaged arm64-v8a .so -- the exact set that
        // lands in the AAR. Scoping to the stripped (fallback: merged) RELEASE
        // native-libs dir avoids false failures from stale debug/.cxx copies left
        // in build/ by earlier builds, which are still 4 KB-aligned.
        val buildRoot = layout.buildDirectory.get().asFile
        val strippedRel = buildRoot.resolve("intermediates/stripped_native_libs/release")
        val mergedRel = buildRoot.resolve("intermediates/merged_native_libs/release")
        val nativeLibsRoot = when {
            strippedRel.isDirectory -> strippedRel
            mergedRel.isDirectory -> mergedRel
            else -> null
        } ?: throw GradleException(
            "verifySoAlignment: no release native-libs dir under $buildRoot. " +
                "Run after :biomech-runtime:assembleRelease / bundleReleaseAar.",
        )
        val soFiles = nativeLibsRoot
            .walkTopDown()
            .filter { it.isFile && it.name.endsWith(".so") && it.parentFile.name == "arm64-v8a" }
            .toList()
        if (soFiles.isEmpty()) {
            throw GradleException(
                "verifySoAlignment: no arm64-v8a *.so found under $nativeLibsRoot.",
            )
        }
        // Ignore libc++_shared.so: shipped by the NDK (already 16 KB-aligned) and
        // not produced by our link step.
        val ours = soFiles.filter { it.name != "libc++_shared.so" }.distinctBy { it.name }
        val bad = mutableListOf<String>()
        for (so in ours) {
            val out = providers.exec {
                commandLine(readelf.absolutePath, "-l", so.absolutePath)
            }.standardOutput.asText.get()
            // Each LOAD line ends with its alignment, e.g. "... R E 0x4000".
            val loadAligns = out.lineSequence()
                .filter { it.trimStart().startsWith("LOAD") }
                .mapNotNull { line -> line.trim().split(Regex("\\s+")).lastOrNull() }
                .toList()
            val misaligned = loadAligns.filter { it != "0x4000" }
            if (loadAligns.isEmpty() || misaligned.isNotEmpty()) {
                bad += "${so.name}: LOAD aligns=${loadAligns} (expected all 0x4000)"
            } else {
                logger.lifecycle("verifySoAlignment: ${so.name} OK (${loadAligns.size} LOAD @ 0x4000)")
            }
        }
        if (bad.isNotEmpty()) {
            throw GradleException(
                "verifySoAlignment FAILED -- not 16 KB-aligned:\n  " + bad.joinToString("\n  "),
            )
        }
        logger.lifecycle("verifySoAlignment: all ${ours.size} runtime .so are 16 KB-aligned.")
    }
}

// Run the guard whenever the release AAR is assembled.
tasks.matching { it.name == "assembleRelease" || it.name == "bundleReleaseAar" }
    .configureEach { finalizedBy(verifySoAlignment) }

// ---------------------------------------------------------------------------
// Local Maven publication: local.biomech:biomech-runtime:<version>
// ->  ./gradlew :biomech-runtime:publishToMavenLocal
// ---------------------------------------------------------------------------
afterEvaluate {
    extensions.configure<PublishingExtension>("publishing") {
        publications {
            create<MavenPublication>("release") {
                from(components["release"])
                groupId = "local.biomech"
                artifactId = "biomech-runtime"
                version = biomechLibraryVersion
                pom {
                    name.set("biomech-arm-runtime (Android)")
                    description.set("Native MuJoCo biomechanical arm/hand runtime for Android (arm64-v8a).")
                    licenses {
                        license {
                            name.set("Apache License 2.0")
                            url.set("https://www.apache.org/licenses/LICENSE-2.0")
                        }
                    }
                }
            }
        }
    }
}
