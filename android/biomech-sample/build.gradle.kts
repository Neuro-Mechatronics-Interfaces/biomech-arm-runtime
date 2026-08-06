plugins {
    alias(libs.plugins.android.application)
    alias(libs.plugins.kotlin.android)
    alias(libs.plugins.kotlin.compose)
}

val biomechCompileSdk: Int = providers.gradleProperty("biomech.compileSdk").get().toInt()
val biomechMinSdk: Int = providers.gradleProperty("biomech.minSdk").get().toInt()
val biomechTargetSdk: Int = providers.gradleProperty("biomech.targetSdk").get().toInt()
val biomechAbi: String = providers.gradleProperty("biomech.abi").get()

// Which packaged models to bundle. Excluding the huge .mjb, each model tree is
// ~10-15 MB; all three fit a debug APK. Override: -Pbiomech.sampleModels=myoElbow,myoArm
val sampleModels: List<String> = (providers.gradleProperty("biomech.sampleModels").orNull
    ?: "myoElbow,myoHand,myoArm").split(",").map { it.trim() }.filter { it.isNotEmpty() }

val repoRoot = rootProject.projectDir.parentFile

android {
    namespace = "com.biomech.sample"
    compileSdk = biomechCompileSdk

    defaultConfig {
        applicationId = "com.biomech.sample"
        minSdk = biomechMinSdk
        targetSdk = biomechTargetSdk
        versionCode = 1
        versionName = "0.1.0"
        testInstrumentationRunner = "androidx.test.runner.AndroidJUnitRunner"
        ndk { abiFilters += biomechAbi }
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
    kotlinOptions { jvmTarget = "11" }
    buildFeatures { compose = true }

    // Model packages + the replay fixture are staged into the APK's assets. The
    // Windows .mjb is excluded (the authoritative artifact is model/model.xml).
    sourceSets["main"].assets.srcDir(layout.buildDirectory.dir("generated/biomechAssets"))
}

dependencies {
    implementation(project(":biomech-runtime"))
    implementation(libs.androidx.core.ktx)
    implementation(libs.androidx.lifecycle.runtime.ktx)
    implementation(libs.androidx.lifecycle.viewmodel.compose)
    implementation(libs.androidx.activity.compose)
    implementation(platform(libs.androidx.compose.bom))
    implementation(libs.androidx.ui)
    implementation(libs.androidx.ui.graphics)
    implementation(libs.androidx.ui.tooling.preview)
    implementation(libs.androidx.material3)
    debugImplementation(libs.androidx.ui.tooling)
    testImplementation(libs.junit)
    androidTestImplementation(libs.androidx.junit)
    androidTestImplementation(libs.androidx.test.core)
    androidTestImplementation(libs.androidx.test.runner)
    androidTestImplementation(libs.androidx.test.rules)
}

// ---------------------------------------------------------------------------
// Stage model asset trees (excluding *.mjb) + the .bactr fixture into the APK.
// ---------------------------------------------------------------------------
val stageModels by tasks.registering(Copy::class) {
    description = "Copy packaged model trees (minus .mjb) into APK assets."
    val dest = layout.buildDirectory.dir("generated/biomechAssets/models")
    into(dest)
    sampleModels.forEach { model ->
        from(repoRoot.resolve("models/packaged/$model")) {
            into(model)
            exclude("**/*.mjb")
        }
    }
    doFirst {
        sampleModels.forEach { model ->
            val d = repoRoot.resolve("models/packaged/$model")
            if (!d.isDirectory) {
                logger.warn("biomech-sample: model package '$model' not found at $d; it will be absent from assets.")
            }
        }
    }
}

val stageFixtures by tasks.registering(Copy::class) {
    description = "Copy .bactr replay fixtures into APK assets."
    from(repoRoot.resolve("recordings/fixtures")) { include("**/*.bactr") }
    into(layout.buildDirectory.dir("generated/biomechAssets/recordings"))
}

tasks.named("preBuild").configure { dependsOn(stageModels, stageFixtures) }
