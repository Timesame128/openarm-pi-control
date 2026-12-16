"""Build the installed scene with the reviewed geometry and checkout-local assets."""
import hashlib
import json
from pathlib import Path
from xml.sax.saxutils import escape

SCENE_PACKAGE = "pi_left_bottle_task_v2_20261027_cj31od5n"
GRAVITY_MODEL = "pi_left_peer_recovery_20261020/src/openarm_left_peer_recovery/model/peer_inertial.xml"


def digest(data):
    return hashlib.sha256(data).hexdigest()


def checked(path, expected):
    if digest(path.read_bytes()) != expected:
        raise ValueError(f"Field model source changed: {path}")
    return path


def scene_files(repo):
    """Produce the reviewed field scene with this checkout's asset paths."""
    repo = Path(repo).resolve()
    export = repo / "config/export-runtime"
    model = repo / "config/field-model"
    scene = export / SCENE_PACKAGE / "approach_preparation/scene"
    geom_path = scene / "geometry/geometry_provenance.json"
    assembly_path = scene / "assembly/assembly_provenance.json"
    geom = json.loads(geom_path.read_bytes())
    assembly = json.loads(assembly_path.read_bytes())
    paths = {}

    for original, expected in assembly["asset_sha256"].items():
        source = Path(original)
        shared = repo / "teaching/lib/openarm_mujoco/v2/assets/collision" / source.name
        local = model / "meshes" / source.parent.name / source.name
        candidate = local if local.is_file() else shared
        paths[original] = str(checked(candidate, expected))
    for original, expected in geom["python_dependency_sha256"].items():
        source = Path(original)
        paths[original] = str(checked(export / source.parent.name / source.name, expected))
    for key in ("source_xacro", "official_srdf"):
        geom[key] = str(model / "provenance" / Path(geom[key]).name)
    assembly["source_preset"] = str(model / "provenance" / Path(assembly["source_preset"]).name)

    # The original proof binds the archived XML bytes. Rebind only filenames in
    # the installed XML, then verify the frozen loaders' usual digest fields.
    files = {}
    for rel, metadata, key in (("geometry/geometry.urdf", geom, "expanded_urdf_sha256"),
                               ("assembly/assembly.urdf", assembly, "assembly_sha256"),
                               ("combined_scene.xml", None, None)):
        src = scene / rel
        raw = src.read_bytes()
        if metadata is not None:
            checked(src, metadata[key])
        for original, actual in paths.items():
            raw = raw.replace(escape(original).encode(), escape(actual).encode())
        files[rel] = raw
        if metadata is not None:
            metadata[key] = digest(raw)
    for meta, rel, keys in (
        (geom, "geometry/geometry_provenance.json", ("collision_mesh_sha256", "python_dependency_sha256")),
        (assembly, "assembly/assembly_provenance.json", ("asset_sha256",)),
    ):
        for key in keys:
            meta[key] = {paths[original]: value for original, value in meta[key].items()}
        files[rel] = (json.dumps(meta, indent=2, ensure_ascii=False) + "\n").encode()
    for name in ("selected_initialization.json", "task_scene.json"):
        files[name] = (scene / name).read_bytes()
    return files


def materialize_field_scene(repo, destination):
    files = scene_files(repo)
    destination = Path(destination)
    destination.mkdir(parents=True, exist_ok=False)
    for relative, data in files.items():
        path = destination / relative
        path.parent.mkdir(exist_ok=True)
        path.write_bytes(data)


def verify_field_model(repo, modules_root, scene):
    """Bind files actually consumed by MuJoCo to the reviewed source bytes."""
    for relative, expected in scene_files(repo).items():
        if (scene / relative).read_bytes() != expected:
            raise ValueError(f"Installed field scene changed: {scene / relative}")
    if (modules_root / GRAVITY_MODEL).read_bytes() != (repo / "config/field-model/peer_inertial.xml").read_bytes():
        raise ValueError("Installed gravity model changed")
