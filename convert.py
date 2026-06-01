import bpy
import sys

# Get arguments after '--'
argv = sys.argv
if "--" in argv:
    argv = argv[argv.index("--") + 1:]
else:
    sys.exit(1)

dae_path = argv[0]
glb_path = argv[1]

# Clear existing objects
bpy.ops.wm.read_factory_settings(use_empty=True)

# Import DAE
bpy.ops.wm.collada_import(filepath=dae_path)

# Export GLB
bpy.ops.export_scene.gltf(filepath=glb_path, export_format='GLB')
