# Consumer ProGuard/R8 rules -- applied automatically to any app that depends on
# the biomech-runtime AAR. These preserve the JNI boundary and the public API that
# the native layer and reflection-free consumers rely on.

# The native library resolves these Java methods/fields by JNI descriptor; R8 must
# not rename or strip them. NativeBridge holds every `external fun`.
-keepclasseswithmembernames,includedescriptorclasses class com.biomech.runtime.NativeBridge {
    native <methods>;
}
-keep class com.biomech.runtime.NativeBridge { *; }

# Public API surface consumed by the host app.
-keep public class com.biomech.runtime.BiomechRuntime { public *; }
-keep public class com.biomech.runtime.ModelInfo { *; }
-keep public class com.biomech.runtime.ActivationChannel { *; }
-keep public class com.biomech.runtime.BiomechState { *; }
-keep public class com.biomech.runtime.BodyInfo { *; }
-keep public class com.biomech.runtime.MeshGeom { *; }
-keep public class com.biomech.runtime.SubmitResult { *; }
-keep public class com.biomech.runtime.SubmitResult$* { *; }
-keep public class com.biomech.runtime.BiomechException { *; }
-keep public class com.biomech.runtime.BiomechException$* { *; }
# External kinematic fit value types (ABI minor 7).
-keep public class com.biomech.runtime.FitCandidate { *; }
-keep public class com.biomech.runtime.FitDiagnostics { *; }
-keep public class com.biomech.runtime.FitOptions { *; }
-keep public class com.biomech.runtime.KinematicObservation { *; }
-keep public class com.biomech.runtime.CameraMetadata { *; }
-keep public class com.biomech.runtime.CameraReferencePose { *; }
# CMC activation-trajectory value types (ABI minor 8).
-keep public class com.biomech.runtime.CmcTrajectoryInput { *; }
-keep public class com.biomech.runtime.CmcOptions { *; }
-keep public class com.biomech.runtime.CmcDiagnostics { *; }
-keep public class com.biomech.runtime.CmcTrajectoryResult { *; }
-keep public class com.biomech.runtime.SubMovement { *; }
-keepclassmembers enum com.biomech.runtime.** { *; }
