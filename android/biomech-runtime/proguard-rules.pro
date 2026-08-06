# R8 rules for building the library itself (release). The same JNI-preservation
# rules as consumer-rules.pro, so the library's own release variant is coherent.
-keepclasseswithmembernames,includedescriptorclasses class com.biomech.runtime.NativeBridge {
    native <methods>;
}
-keep class com.biomech.runtime.NativeBridge { *; }
