"""model_packager -- package a MyoSuite/MuJoCo MJCF model into a self-contained,
validated deployment directory the native biomech runtime can load without
MyoSuite or Python at runtime.

The pipeline is: resolve the recursive include/asset dependency graph -> copy and
rewrite into a staging dir -> validate with the native model_probe (pinned
MuJoCo) -> emit runtime + dependency manifests -> atomically replace the output.
"""

__version__ = "0.1.0"
