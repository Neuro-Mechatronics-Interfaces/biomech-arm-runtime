// Android subtree for biomech-arm-runtime.
//
// This is a SELF-CONTAINED Gradle build rooted at <repo>/android. It deliberately
// does NOT include the read-only MyoHID project; the deliverable is a reusable AAR
// (`:biomech-runtime`) plus a standalone validation app (`:biomech-sample`).
//
// Repository/plugin pins are aligned with the read-only MyoHID reference project
// (AGP 8.13.2 / Kotlin 2.1.20 / Gradle 8.13) so the produced AAR consumes cleanly.
pluginManagement {
    repositories {
        google {
            content {
                includeGroupByRegex("com\\.android.*")
                includeGroupByRegex("com\\.google.*")
                includeGroupByRegex("androidx.*")
            }
        }
        mavenCentral()
        gradlePluginPortal()
    }
}

dependencyResolutionManagement {
    repositoriesMode.set(RepositoriesMode.FAIL_ON_PROJECT_REPOS)
    repositories {
        google()
        mavenCentral()
    }
}

rootProject.name = "biomech-android"
include(":biomech-runtime")
include(":biomech-sample")
