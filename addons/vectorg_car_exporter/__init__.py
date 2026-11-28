bl_info = {
    "name": "VectorG Car Exporter",
    "author": "VectorG",
    "version": (0, 8, 2),
    "blender": (3, 6, 0),
    "location": "View3D > Sidebar > VectorG",
    "description": "Export VectorG vehicle packages as <car_id>.glb + manifest.json + audio zip",
    "category": "Import-Export",
}

import base64
import hashlib
import json
import math
import os
import re
import shutil
import struct
import tempfile
import time
import traceback
import zipfile
from pathlib import Path

import blf
import bmesh
import bpy
import gpu
import numpy as np
from gpu_extras.batch import batch_for_shader
from bpy_extras.io_utils import ExportHelper
from bpy.app.handlers import persistent
from mathutils import Vector
from bpy.props import (
    BoolProperty,
    CollectionProperty,
    EnumProperty,
    FloatProperty,
    FloatVectorProperty,
    IntProperty,
    PointerProperty,
    StringProperty,
)
from bpy.types import Operator, Panel, PropertyGroup


DIFFERENTIAL_FIELDS = (
    ("frontAccelLock", "front_accel_lock", 0.0),
    ("frontDecelLock", "front_decel_lock", 0.0),
    ("rearAccelLock", "rear_accel_lock", 0.0),
    ("rearDecelLock", "rear_decel_lock", 0.0),
    ("centerBalance", "center_balance", 0.5),
    ("centerLock", "center_lock", 0.0),
)


def preset_differential_config(preset_data):
    """Manifest presets must supply all differential settings explicitly."""
    value = preset_data.get("differential")
    if not isinstance(value, dict) or set(value) != {key for key, _prop, _default in DIFFERENTIAL_FIELDS}:
        raise ValueError("Differential must contain exactly the six lock and balance settings")
    for key, number in value.items():
        if isinstance(number, bool) or not isinstance(number, (int, float)) or not math.isfinite(number) or not 0 <= number <= 1:
            raise ValueError(f"Differential {key} must be a finite number between 0 and 1")
    return dict(value)


WHEEL_KEYS = (
    ("front", "l", True),
    ("front", "r", True),
    ("rear", "l", False),
    ("rear", "r", False),
)

WHEEL_LABELS = {
    ("front", "l"): "Front Left Wheel",
    ("front", "r"): "Front Right Wheel",
    ("rear", "l"): "Rear Left Wheel",
    ("rear", "r"): "Rear Right Wheel",
}

ARMATURE_ATTACHMENT_ROLES = {
    "root": None,
    **{f"{role}_{group[0]}{key}": (group, key, prop)
       for role, prop in (("mount", "suspension_ref"), ("joint", "hub_ref"), ("spin", "wheel_ref"))
       for group, key, _steering in WHEEL_KEYS},
}
ARMATURE_ATTACHMENT_ITEMS = tuple(
    (role, role, "Use the existing car object assignment") for role in ARMATURE_ATTACHMENT_ROLES
)
ARMATURE_TIP_ITEMS = (("none", "None", "Follow Base Attachment without aiming"),) + ARMATURE_ATTACHMENT_ITEMS

TIRE_TYPE_ITEMS = (
    ("tarmac", "Tarmac", "Tire grip optimized for tarmac roads"),
    ("mixed", "Mixed", "Tire grip balanced between tarmac and gravel"),
    ("gravel", "Gravel", "Tire grip optimized for gravel and loose roads"),
    ("wet", "Wet", "Tire grip optimized for wet roads"),
    ("snow", "Snow", "Studless winter tire grip optimized for snow and ice"),
)
TIRE_TYPES = frozenset(item[0] for item in TIRE_TYPE_ITEMS)

SOUND_SLOTS = {
    "idle": {"label": "Idle", "default": "", "rpm": 1000, "volume": 0.4},
    "off_low": {"label": "Off Low", "default": "BAC_Mono_offlow.wav", "rpm": 1000, "volume": 0.3},
    "off_mid": {"label": "Off Mid", "default": "", "rpm": 1000, "volume": 0.3},
    "off_high": {"label": "Off High", "default": "BAC_Mono_offveryhigh.wav", "rpm": 1000, "volume": 0.3},
    "on_low": {"label": "On Low", "default": "BAC_Mono_onlow.wav", "rpm": 1000, "volume": 0.4},
    "on_mid": {"label": "On Mid", "default": "", "rpm": 1000, "volume": 0.4},
    "on_high": {"label": "On High", "default": "BAC_Mono_onhigh.wav", "rpm": 1000, "volume": 0.5},
    "tranny_off": {"label": "Transmission Off", "default": "tw_offlow_4.wav", "volume": 0.1},
    "tranny_on": {"label": "Transmission On", "default": "trany_power_high.wav", "volume": 0.6},
    "limiter": {"label": "Limiter", "default": "limiter.wav", "volume": 0.4},
    "turbo": {"label": "Turbo", "default": "turbo_whine.wav", "volume": 2.5},
    "turbo_blow": {"label": "Turbo Blow", "default": "turbo_flutter.wav", "volume": 0.36},
    "backfire": {"label": "Backfire", "default": "", "volume": 5.0},
    "traction_control": {"label": "Traction Control", "default": "", "rpm": 4000, "volume": 3.0},
    "engine_start": {"label": "Engine Start", "default": "", "volume": 0.8},
    "gear_grinding": {"label": "Gear Grinding", "default": "", "volume": 0.8},
    "gear_change": {"label": "Gear Change", "default": "", "volume": 1.0},
    "brake_squeal": {"label": "Brake Squeal", "default": "", "volume": 0.5},
    "horn": {"label": "Horn", "default": "", "volume": 1.0},
}
SOUND_RPM_SLOTS = {"idle", "on_high", "on_mid", "on_low", "off_high", "off_mid", "off_low", "traction_control"}

ORIENTATION_DOT_THRESHOLD = math.cos(math.radians(1.0))
# Minimum suspension-length change per metre of wheel travel along a pivot arm.
# The game engine rejects arms below this, where the spring cannot move the wheel.
MIN_SUSPENSION_ARM_MOTION_RATIO = 0.1
STEERING_WHEEL_DOT_THRESHOLD = math.cos(math.radians(45.0))
TORQUE_CURVE_NODE_GROUP = "_CarExporterTorqueCurve"
TORQUE_CURVE_NODE = "Torque Curve"
CAMERA_PREFIXES = ("chase", "cockpit", "hood", "roof")
GUIDE_PREFIX = "CAR_EXPORTER_GUIDE_"
GUIDE_PROP = "car_exporter_helper"
DOWNFORCE_HELPER_PROP = "vectorg_downforce_helper"
NEWTONS_PER_KILOGRAM = 9.81
BRAKE_LOCK_MARGIN = 1.15
CENTER_OF_MASS_HELPER_PROP = "vectorg_center_of_mass_helper"
PACKAGE_VERSION_PATTERN = re.compile(r"^[A-Za-z0-9._+-]{1,64}$")
# Family uses the car ID character rule; an empty panel value exports the car ID.
CAR_FAMILY_PATTERN = re.compile(r"^[A-Za-z0-9_-]{1,64}$")
MAX_CAR_STAGE = 9
MAX_UNLOCK_PRICE = 1_000_000
SWATCH_COLOR_PATTERN = re.compile(r"^#[0-9a-f]{6}$")
MAX_SWATCH_COLORS = 3
# Mirrors the canonical class registry in vectorg/vehicleClasses.js.
VEHICLE_CLASS_ITEMS = (
    ("K", "K Kart", "Kart class"),
    ("C", "C Street", "Street car class"),
    ("B", "B Sport", "Sport car class"),
    ("A", "A GT", "GT car class"),
    ("R", "R Rally", "Rally car class"),
    ("F", "F Formula", "Formula car class"),
)
VEHICLE_CLASS_CODES = frozenset(code for code, _label, _description in VEHICLE_CLASS_ITEMS)
DEFAULT_VEHICLE_CLASS = "A"
DEFAULT_MAX_TEXTURE_SIZE = 4096
DEFAULT_JPEG_QUALITY = 85
TEMP_IMAGE_FILE_PROPERTY = "vectorg_temp_file"
TEXTURE_SIZE_ITEMS = (
    ("1024", "1024", "Cap exported car textures to 1024 px on their longest side"),
    ("2048", "2048", "Cap exported car textures to 2048 px on their longest side"),
    ("4096", "4096", "Cap exported car textures to 4096 px on their longest side"),
)
AXIS_ITEMS = (
    ("x", "X", ""),
    ("y", "Y", ""),
    ("z", "Z", ""),
    ("-x", "-X", ""),
    ("-y", "-Y", ""),
    ("-z", "-Z", ""),
)
BLENDER_AXIS_TO_GAME = {
    "x": [1, 0, 0],
    "-x": [-1, 0, 0],
    "y": [0, 0, 1],
    "-y": [0, 0, -1],
    "z": [0, 1, 0],
    "-z": [0, -1, 0],
}
GAME_AXIS_TO_BLENDER = {tuple(value): key for key, value in BLENDER_AXIS_TO_GAME.items()}
BLENDER_AXIS_LOCAL = {
    "x": (1, 0, 0),
    "-x": (-1, 0, 0),
    "y": (0, 1, 0),
    "-y": (0, -1, 0),
    "z": (0, 0, 1),
    "-z": (0, 0, -1),
}

def scene_settings(context):
    return context.scene.car_exporter


def track_exporter_active(context):
    track_settings = getattr(context.scene, "track_exporter", None)
    return track_settings is not None and track_settings.is_configured


def find_object(name):
    return bpy.data.objects.get(name) if name else None


def object_config_name(obj):
    return obj.name if obj else ""


def set_object_pointer(data, prop_name, object_name):
    setattr(data, prop_name, find_object(object_name))


def set_material_pointer(data, prop_name, material_name):
    setattr(data, prop_name, bpy.data.materials.get(material_name) if material_name else None)


def object_axis(obj, local_axis):
    return (obj.matrix_world.to_quaternion() @ Vector(local_axis)).normalized()


def dot_axis(obj, local_axis, world_axis):
    return object_axis(obj, local_axis).dot(Vector(world_axis).normalized())


def abspath(path):
    return bpy.path.abspath(path) if path else ""


def sound_sample_path(sound):
    if not sound.filepath:
        raise ValueError(f'Sound "{sound.name}" has no audio file or packed data')
    path = Path(bpy.path.abspath(sound.filepath, library=sound.library))
    if not path.is_file():
        raise ValueError(f'Sound "{sound.name}" file does not exist: {path}')
    return path


def sound_export_name(sound, slot):
    # Slot names keep different datablocks with the same source filename distinct.
    # Blender's // prefix is relative to the blend file, not a Windows UNC share.
    suffix = Path(sound.filepath.replace("\\", "/").lstrip("/")).suffix
    if not suffix:
        suffix = Path(re.sub(r"\.\d{3}$", "", sound.name)).suffix
    if not suffix:
        if sound.packed_file is not None:
            header = bytes(sound.packed_file.data[:16])
        else:
            with sound_sample_path(sound).open("rb") as stream:
                header = stream.read(16)
        if header[:4] in (b"RIFF", b"RF64") and header[8:12] == b"WAVE":
            suffix = ".wav"
        elif header.startswith(b"OggS"):
            suffix = ".ogg"
        elif header.startswith(b"fLaC"):
            suffix = ".flac"
        elif header[:4] == b"FORM" and header[8:12] in (b"AIFF", b"AIFC"):
            suffix = ".aiff"
        elif header.startswith(b"ID3"):
            suffix = ".mp3"
        else:
            raise ValueError(f'Cannot determine audio extension for sound "{sound.name}"; give its datablock the original audio extension')
    return f"{slot}{suffix}"


def validate_sound_sample(sound):
    if sound.packed_file is not None:
        if sound.packed_file.size <= 0:
            raise ValueError(f'Sound "{sound.name}" has empty packed data')
    else:
        sound_sample_path(sound)


def sound_reference_rpm(settings, slot):
    if slot not in SOUND_RPM_SLOTS:
        return None
    rpm = getattr(settings, f"sound_{slot}_rpm")
    if isinstance(rpm, bool) or not isinstance(rpm, (int, float)) or not math.isfinite(rpm) or rpm <= 0:
        raise ValueError(f"Sound {slot} reference RPM must be a finite positive number")
    return rpm


def export_sound_samples(settings, sounds_path):
    if not settings.use_custom_sounds:
        return
    for slot in SOUND_SLOTS:
        if not getattr(settings, f"sound_{slot}_enabled"):
            continue
        sound = getattr(settings, f"sound_{slot}")
        if sound is None:
            continue
        validate_sound_sample(sound)
        destination = sounds_path / sound_export_name(sound, slot)
        if sound.packed_file is not None:
            destination.write_bytes(bytes(sound.packed_file.data))
        else:
            shutil.copy2(sound_sample_path(sound), destination)


def load_manifest_sound_samples(sounds, manifest_path):
    sound_root = (manifest_path.parent / "sounds").resolve()
    paths = {}
    for slot in SOUND_SLOTS:
        sound = sounds.get(slot)
        if not isinstance(sound, dict) or "source" not in sound:
            continue
        path = (sound_root / sound["source"].strip()).resolve()
        if not path.is_relative_to(sound_root) or not path.is_file():
            raise ValueError(f'Manifest sound {slot} must reference an existing file inside sounds/: {sound["source"]}')
        paths[slot] = path
    loaded = {}
    for slot, path in paths.items():
        try:
            loaded[slot] = bpy.data.sounds.load(str(path), check_existing=True)
        except RuntimeError as error:
            raise ValueError(f"Unable to load manifest sound {slot}: {error}") from error
    return loaded


def relative_to_car(car_obj, obj):
    if not car_obj or not obj:
        return None
    return car_obj.matrix_world.inverted() @ obj.matrix_world.translation


def blender_position_to_game(position):
    return [position.x, position.z, -position.y]


def game_position_to_blender(position):
    return Vector((position[0], -position[2], position[1]))


LIGHT_ROLES = (
    ("headlights", "headlights", "Headlights"),
    ("tail", "tail", "Tail Lights"),
    ("brake", "brake", "Brake Lights"),
    ("reverse", "reverse", "Reverse Lights"),
    ("indicatorLeft", "indicator_left", "Left Indicators"),
    ("indicatorRight", "indicator_right", "Right Indicators"),
)
# Each lamp material's full emission (manifest key, setting prefix); the tail lamps also glow while braking.
LIGHT_EMISSIONS = (
    ("headlights", "headlights"),
    ("tail", "tail"),
    ("tailBrake", "tail_brake"),
    ("brake", "brake"),
    ("reverse", "reverse"),
    ("indicatorLeft", "indicator_left"),
    ("indicatorRight", "indicator_right"),
)
LIGHT_MARKER_PROP = "vectorg_light_marker"
LIGHT_MARKERS = (("front", "front_light_marker", "LAMP_FRONT", "Front Lamp"), ("rear", "rear_light_marker", "LAMP_REAR", "Rear Lamp"))


def light_marker_poll(_settings, obj):
    return obj.type == "EMPTY"


def light_helper_objects():
    """The lamp markers: authoring helpers the manifest carries, left out of the GLB."""
    settings = getattr(bpy.context.scene, "car_exporter", None)
    assigned = [getattr(settings, prop) for _key, prop, _name, _label in LIGHT_MARKERS] if settings else []
    owned = [obj for obj in bpy.data.objects if obj.get(LIGHT_MARKER_PROP)]
    return list(dict.fromkeys(owned + [obj for obj in assigned if obj]))


def parse_lights_config(value):
    """The manifest's lamps: a lamp material and full emission per function, the tail lamps' emission
    while braking, and the front and rear markers; or None. Mirrors the game's reader."""
    if value is None:
        return None
    if not isinstance(value, dict) or set(value) != {"materials", "emission", "front", "rear"}:
        raise ValueError("Manifest lights must be null or have exactly materials, emission, front and rear")

    def number(entry, label, minimum=0, maximum=None):
        if (isinstance(entry, bool) or not isinstance(entry, (int, float)) or not math.isfinite(entry)
                or entry < minimum or (maximum is not None and entry > maximum)):
            raise ValueError(f"Manifest lights.{label} is invalid")
        return entry

    def vector(entry, label):
        if not isinstance(entry, (list, tuple)) or len(entry) != 3:
            raise ValueError(f"Manifest lights.{label} must have three components")
        return [number(component, label, minimum=-1e30, maximum=1e30) for component in entry]

    roles = [role for role, _prefix, _label in LIGHT_ROLES]
    materials, emission, front, rear = value["materials"], value["emission"], value["front"], value["rear"]
    if not isinstance(materials, dict) or set(materials) != set(roles):
        raise ValueError(f"Manifest lights.materials must have exactly {', '.join(roles)}")
    for role in roles:
        name = materials[role]
        if name is not None and (not isinstance(name, str) or not name.strip()):
            raise ValueError(f"Manifest lights.materials.{role} must be null or a material name")
    named = [name for name in materials.values() if name is not None]
    if not named:
        raise ValueError("Manifest lights.materials needs at least one lamp material")
    if len(set(named)) != len(named):
        raise ValueError("Manifest lights.materials must name a different material per function")
    emissions = [key for key, _prefix in LIGHT_EMISSIONS]
    if not isinstance(emission, dict) or set(emission) != set(emissions):
        raise ValueError(f"Manifest lights.emission must have exactly {', '.join(emissions)}")
    if not isinstance(front, dict) or set(front) != {"position", "direction"}:
        raise ValueError("Manifest lights.front must have exactly position and direction")
    direction = vector(front["direction"], "front.direction")
    length = math.sqrt(sum(component * component for component in direction))
    if length < 1e-8:
        raise ValueError("Manifest lights.front.direction must be nonzero")
    if direction[2] / length < 0.5:
        raise ValueError("Manifest lights.front.direction must aim forward")
    if not isinstance(rear, dict) or set(rear) != {"position"}:
        raise ValueError("Manifest lights.rear must have exactly position")
    return {
        "materials": {role: materials[role] for role in roles},
        "emission": {key: number(emission[key], f"emission.{key}") for key in emissions},
        "front": {"position": vector(front["position"], "front.position"),
                  "direction": [component / length for component in direction]},
        "rear": {"position": vector(rear["position"], "rear.position")},
    }


def light_marker_frame(root, obj):
    """A marker's car-local position and aim (its local +Z, the way its arrow points), in game axes."""
    try:
        local = root.matrix_world.inverted() @ obj.matrix_world
    except ValueError as error:
        raise ValueError(f"Light marker {obj.name} has a singular car transform") from error
    aim = (local.to_3x3() @ Vector((0, 0, 1))).normalized()
    return blender_position_to_game(local.translation), blender_position_to_game(aim)


def lamp_materials(settings):
    """Each function's lamp material, or None."""
    return {role: getattr(settings, f"{prefix}_material") for role, prefix, _label in LIGHT_ROLES}


def lamp_emission_strength(material):
    """The emission strength the lamp material is authored with, or None without a Principled BSDF."""
    if not material or not material.use_nodes:
        return None
    principled = next((node for node in material.node_tree.nodes if node.type == "BSDF_PRINCIPLED"), None)
    return principled.inputs["Emission Strength"].default_value if principled else None


def build_lights_config(settings):
    """The manifest's lights, or None without any lamp material."""
    materials = lamp_materials(settings)
    if not any(materials.values()):
        return None
    named = [material for material in materials.values() if material]
    if len(set(named)) != len(named):
        raise ValueError("Each light function needs its own lamp material")
    root = settings.car_root_object
    markers = {}
    for key, prop, _name, label in LIGHT_MARKERS:
        obj = getattr(settings, prop)
        if not obj:
            raise ValueError(f"Lights need the {label} marker")
        if not root or obj == root or not is_object_in_tree(root, obj) or obj not in set(bpy.context.scene.objects):
            raise ValueError(f"{label} marker {obj.name} must be in the scene beneath the car root")
        markers[key] = light_marker_frame(root, obj)
    (front, aim), (rear, _rear_aim) = markers["front"], markers["rear"]
    return parse_lights_config({
        "materials": {role: material.name if material else None for role, material in materials.items()},
        "emission": {key: getattr(settings, f"{prefix}_emissive_intensity") for key, prefix in LIGHT_EMISSIONS},
        "front": {"position": front, "direction": aim},
        "rear": {"position": rear},
    })


def validate_lights_scene(settings, exported_material_names, errors, warnings):
    try:
        config = build_lights_config(settings)
    except ValueError as error:
        errors.append(str(error))
        return
    if config is None:
        return
    for role, prefix, label in LIGHT_ROLES:
        material = getattr(settings, f"{prefix}_material")
        if not material:
            warnings.append(f"No {label} material: those lamps never light")
            continue
        if material.name not in exported_material_names:
            errors.append(f"{label} material is not used by an exported mesh: {material.name}")
        strength = lamp_emission_strength(material)
        if not strength:
            errors.append(f"{label} material {material.name} needs an Emission Strength above 0; "
                          "the game scales it by Full Emission")
    if config["front"]["direction"][1] > 0.2:
        warnings.append("The front lamp marker aims upward; its arrow should point ahead and slightly down")


def create_light_marker(context, settings, key):
    """An arrow empty under Car Root at the 3D cursor, aimed straight ahead (its arrow, local +Z, along car -Y)."""
    root = settings.car_root_object
    _key, prop, name, _label = next(marker for marker in LIGHT_MARKERS if marker[0] == key)
    previous = getattr(settings, prop)
    if previous and previous.get(LIGHT_MARKER_PROP):
        bpy.data.objects.remove(previous, do_unlink=True)
    obj = bpy.data.objects.new(name, None)
    (root.users_collection[0] if root.users_collection else context.scene.collection).objects.link(obj)
    obj[LIGHT_MARKER_PROP] = True
    obj.empty_display_type = "SINGLE_ARROW" if key == "front" else "PLAIN_AXES"
    obj.empty_display_size = 0.25
    obj.parent = root
    obj.matrix_parent_inverse.identity()
    obj.rotation_mode = "XYZ"
    obj.rotation_euler = (math.radians(90), 0, 0)
    setattr(settings, prop, obj)
    return obj


def place_light_marker(context, settings, key, position, direction=None):
    obj = create_light_marker(context, settings, key)
    obj.location = game_position_to_blender(position)
    if direction is not None:
        obj.rotation_euler = game_position_to_blender(direction).to_track_quat("Z", "Y").to_euler("XYZ")
    return obj


def import_lights_config(context, settings, config):
    """Restores each function's lamp material and full emissions, and both markers."""
    if config is None:
        for _role, prefix, _label in LIGHT_ROLES:
            setattr(settings, f"{prefix}_material", None)
        return
    if settings.car_root_object is None:
        raise ValueError("Manifest car root object is required to import lights")
    for role, prefix, _label in LIGHT_ROLES:
        set_material_pointer(settings, f"{prefix}_material", config["materials"][role])
    for key, prefix in LIGHT_EMISSIONS:
        setattr(settings, f"{prefix}_emissive_intensity", config["emission"][key])
    place_light_marker(context, settings, "front", config["front"]["position"], config["front"]["direction"])
    place_light_marker(context, settings, "rear", config["rear"]["position"])


def next_helper_name(prefix):
    index = 1
    while bpy.data.objects.get(f"{prefix}_{index:02d}"):
        index += 1
    return f"{prefix}_{index:02d}"


def downforce_point_display_name(point, index):
    return point.display_name.strip() or f"Downforce {index + 1}"


def next_downforce_point_display_name(settings):
    existing_names = {
        downforce_point_display_name(point, index).casefold()
        for index, point in enumerate(settings.down_force_points)
    }
    index = 1
    while f"downforce {index}" in existing_names:
        index += 1
    return f"Downforce {index}"


def calculate_max_speed_brake_force_kg(settings, preset):
    total_mass = sum(collider.mass for collider in settings.colliders)
    if total_mass <= 0.0:
        raise ValueError("Collider mass must be greater than zero")
    if not settings.car_root_object or not settings.center_of_mass_object:
        raise ValueError("Car Root and Center of Mass are required")

    # Use Blender world axes (Z up, -Y forward), including parent transforms.
    # Root-local axes can differ when the car root has unapplied rotation/scale.
    shared_wheels = {(wheel.group, wheel.key): wheel for wheel in settings.wheels}
    wheel_positions = {}
    contact_heights = []
    for group, key, _steering in WHEEL_KEYS:
        wheel = shared_wheels.get((group, key))
        if not wheel or not wheel.suspension_ref or not wheel.wheel_ref:
            raise ValueError("All wheel mounts and spin objects are required")
        mount_position = blender_position_to_game(
            wheel.suspension_ref.matrix_world.translation
        )
        spin_position = blender_position_to_game(
            wheel.wheel_ref.matrix_world.translation
        )
        wheel_positions[(group, key)] = mount_position
        contact_heights.append(spin_position[1] - wheel.radius)

    front_z = sum(wheel_positions[("front", key)][2] for key in ("l", "r")) / 2.0
    rear_z = sum(wheel_positions[("rear", key)][2] for key in ("l", "r")) / 2.0
    axle_span = front_z - rear_z
    wheelbase = abs(axle_span)
    if wheelbase <= 1.0e-4:
        raise ValueError("Front and rear wheel mounts must define a wheelbase")

    center_of_mass = blender_position_to_game(
        settings.center_of_mass_object.matrix_world.translation
    )
    front_static_fraction = min(max((center_of_mass[2] - rear_z) / axle_span, 0.0), 1.0)
    center_of_mass_height = max(center_of_mass[1] - sum(contact_heights) / len(contact_heights), 0.0)

    front_load = total_mass * front_static_fraction
    rear_load = total_mass * (1.0 - front_static_fraction)
    for point in settings.down_force_points:
        if not point.object_ref:
            raise ValueError("Every downforce point must have a helper object")
        position = blender_position_to_game(
            point.object_ref.matrix_world.translation
        )
        front_fraction = (position[2] - rear_z) / axle_span
        force_kg = point.max_force / NEWTONS_PER_KILOGRAM
        front_load += force_kg * front_fraction
        rear_load += force_kg * (1.0 - front_fraction)

    front_grip = 1.0
    rear_grip = 1.0
    denominator = total_mass - total_mass * center_of_mass_height / wheelbase * (front_grip - rear_grip)
    if denominator <= 1.0e-4:
        raise ValueError("Vehicle geometry and tire grip produce an invalid brake-force estimate")
    deceleration_g = (front_grip * front_load + rear_grip * rear_load) / denominator
    load_transfer = total_mass * deceleration_g * center_of_mass_height / wheelbase
    front_load += load_transfer
    rear_load -= load_transfer
    if front_load <= 0.0 or rear_load <= 0.0:
        raise ValueError("Predicted braking unloads an axle; adjust the vehicle setup")
    if preset.brake_bias <= 0.0 or preset.brake_bias >= 1.0:
        raise ValueError("Brake Bias must be greater than 0 and less than 1")

    front_force_kg = front_load * 0.5 * front_grip / preset.brake_bias * BRAKE_LOCK_MARGIN
    rear_force_kg = rear_load * 0.5 * rear_grip / (1.0 - preset.brake_bias) * BRAKE_LOCK_MARGIN
    return front_force_kg, rear_force_kg, deceleration_g


# Tire constants and curves mirror the game's vehicleTire.ts.
TIRE_PRESSURE_MIN = 1.0
TIRE_PRESSURE_MAX = 3.8
TIRE_PRESSURE_NOMINAL = 2.0
TIRE_DEFLECTION_MAX = 0.035
TIRE_MIN_RADIUS_FRACTION = 0.7
TIRE_STIFFNESS_RATIO = 4.0
# Matches the engine's steepest supported road contact.
MIN_SUPPORT_COS = 0.1


def tire_rate(pressure):
    return 0.4 + 0.6 * (pressure / TIRE_PRESSURE_NOMINAL)


def tire_stiffness_multiplier(pressure):
    rate = TIRE_STIFFNESS_RATIO * tire_rate(pressure)
    return (rate / (1.0 + rate)) * ((1.0 + TIRE_STIFFNESS_RATIO) / TIRE_STIFFNESS_RATIO)


def tire_squash(radius, pressure):
    """Radius lost to tire deflection at the static load, as the game's tireLoadedRadius."""
    softest = 1.0 / tire_rate(TIRE_PRESSURE_MIN)
    hardest = 1.0 / tire_rate(TIRE_PRESSURE_MAX)
    deflection = TIRE_DEFLECTION_MAX * (1.0 / tire_rate(pressure) - hardest) / (softest - hardest)
    return radius - max(radius - deflection, radius * TIRE_MIN_RADIUS_FRACTION)


def _sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _add(a, b):
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]


def _scale(a, factor):
    return [a[0] * factor, a[1] * factor, a[2] * factor]


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _length(a):
    return math.sqrt(_dot(a, a))


def suspension_travel_path(mount, joint, pivot):
    """Joint position, travel direction and motion ratio for a spring length, in game axes.

    Mirrors the game's suspensionGeometry.ts: a straight slide along mount to joint,
    or a swing about the pivot that keeps the pivot-to-joint distance.
    """
    to_joint = _sub(joint, mount)
    base = _length(to_joint)
    direction = _scale(to_joint, 1.0 / base)
    if pivot is None:
        return base, direction, lambda length: (_add(mount, _scale(direction, length)), direction, 1.0)
    to_mount = _sub(mount, pivot)
    arm_joint = _sub(joint, pivot)
    mount_distance = _length(to_mount)
    arm_length = _length(arm_joint)
    normal = _cross(to_mount, arm_joint)
    sine = _length(normal)
    axis = _scale(normal, 1.0 / sine)
    mount_direction = _scale(to_mount, 1.0 / mount_distance)

    def rotate(vector, angle):
        cos, sin = math.cos(angle), math.sin(angle)
        return _add(_add(_scale(vector, cos), _scale(_cross(axis, vector), sin)), _scale(axis, _dot(axis, vector) * (1.0 - cos)))

    def at(length):
        cosine = (mount_distance ** 2 + arm_length ** 2 - length ** 2) / (2.0 * mount_distance * arm_length)
        angle = math.acos(min(1.0, max(-1.0, cosine)))
        spoke = rotate(mount_direction, angle)
        ratio = mount_distance * math.sin(angle) / length if length > 0 else 0.0
        return _add(pivot, _scale(spoke, arm_length)), _cross(axis, spoke), ratio

    return base, direction, at


def calculate_suspension_offset(settings, preset, axle):
    """Rod length that rests the axle's wheels at their modeled height, and the mean spring sag.

    The resting joint sits below the modeled joint by the tire squash, so the body
    keeps its modeled height. There the spring must carry the wheel's share of the
    weight, split by the centre of mass as the game splits it; the spring's free
    point is that many metres of squash further out.
    """
    total_mass = sum(collider.mass for collider in settings.colliders)
    if total_mass <= 0.0:
        raise ValueError("Collider mass must be greater than zero")
    if not settings.car_root_object or not settings.center_of_mass_object:
        raise ValueError("Car Root and Center of Mass are required")
    wheel_preset = getattr(preset, axle)
    if wheel_preset.suspension_stiffness <= 0.0:
        raise ValueError("Suspension stiffness must be greater than zero")

    shared_wheels = {(wheel.group, wheel.key): wheel for wheel in settings.wheels}
    centers = {}
    for group, key, _steering in WHEEL_KEYS:
        wheel = shared_wheels.get((group, key))
        if not wheel or not wheel.suspension_ref or not wheel.hub_ref or not wheel.wheel_ref:
            raise ValueError("All wheel mounts, joints and spin objects are required")
        centers[(group, key)] = blender_position_to_game(wheel.wheel_ref.matrix_world.translation)
    center_of_mass = blender_position_to_game(settings.center_of_mass_object.matrix_world.translation)

    def lever(value, positive, negative):
        span = positive - negative
        return min(1.0, max(0.0, (value - negative) / span)) if abs(span) > 1e-9 else 0.5

    front_z = (centers[("front", "l")][2] + centers[("front", "r")][2]) / 2.0
    rear_z = (centers[("rear", "l")][2] + centers[("rear", "r")][2]) / 2.0
    axle_share = lever(center_of_mass[2], front_z, rear_z)
    if axle == "rear":
        axle_share = 1.0 - axle_share
    left_share = lever(center_of_mass[0], centers[(axle, "l")][0], centers[(axle, "r")][0])

    wheel_rate = wheel_preset.suspension_stiffness * tire_stiffness_multiplier(wheel_preset.pressure)
    offsets = []
    sags = []
    for key, side_share in (("l", left_share), ("r", 1.0 - left_share)):
        wheel = shared_wheels[(axle, key)]
        mount = blender_position_to_game(wheel.suspension_ref.matrix_world.translation)
        joint = blender_position_to_game(wheel.hub_ref.matrix_world.translation)
        pivot = blender_position_to_game(wheel.pivot_ref.matrix_world.translation) if wheel.pivot_ref else None
        base, direction, at = suspension_travel_path(mount, joint, pivot)

        def ratio(length):
            _point, tangent, motion_ratio = at(length)
            return motion_ratio / max(-tangent[1], MIN_SUPPORT_COS)

        load = total_mass * NEWTONS_PER_KILOGRAM * axle_share * side_share
        reference = ratio(base)
        low = base - wheel_preset.bump_travel
        high = base + wheel_preset.droop_travel
        target_height = joint[1] - tire_squash(wheel.radius, wheel_preset.pressure)
        if not at(high)[0][1] <= target_height <= at(low)[0][1]:
            raise ValueError(f"{axle.title()} {key.upper()} tire squash moves the wheel past its bump or droop stop")
        # The spring length that puts the joint at the target height; joint height falls as the spring extends.
        for _iteration in range(60):
            middle = (low + high) / 2.0
            if at(middle)[0][1] > target_height:
                low = middle
            else:
                high = middle
        rest = (low + high) / 2.0
        # Squash that carries the load there, as the engine turns spring force into road reaction.
        sag = load * reference * reference / (wheel_rate * ratio(rest))
        offsets.append(rest + sag - base)
        sags.append(sag)
    offset = sum(offsets) / len(offsets)
    if not -0.25 <= offset <= 0.5:
        raise ValueError(f"Required suspension offset {offset * 1000.0:.0f} mm is outside -250 to 500 mm")
    return offset, sum(sags) / len(sags)


def create_car_helper(context, settings, name, display_type, display_size, helper_prop):
    car_obj = settings.car_root_object
    if not car_obj:
        return None
    helper = bpy.data.objects.new(name, None)
    helper.empty_display_type = display_type
    helper.empty_display_size = display_size
    helper.show_in_front = True
    helper.hide_render = True
    helper[helper_prop] = True
    link_collection = car_obj.users_collection[0] if car_obj.users_collection else context.scene.collection
    link_collection.objects.link(helper)
    helper.parent = car_obj
    helper.matrix_parent_inverse.identity()
    helper.location = car_obj.matrix_world.inverted() @ context.scene.cursor.location
    helper.lock_rotation = (True, True, True)
    helper.lock_scale = (True, True, True)
    return helper


def object_world_bounds_size(obj):
    if not obj:
        return None
    if obj.type == "MESH" and obj.data and obj.data.vertices:
        points = [vertex.co for vertex in obj.data.vertices]
    else:
        points = [Vector(corner) for corner in obj.bound_box]
    min_corner = Vector((
        min(point.x for point in points),
        min(point.y for point in points),
        min(point.z for point in points),
    ))
    max_corner = Vector((
        max(point.x for point in points),
        max(point.y for point in points),
        max(point.z for point in points),
    ))
    local_size = max_corner - min_corner
    scale = obj.matrix_world.to_scale()
    return Vector((
        abs(local_size.x * scale.x),
        abs(local_size.y * scale.y),
        abs(local_size.z * scale.z),
    ))


def default_collider_mass(obj):
    size = object_world_bounds_size(obj)
    if not size:
        return 0.0
    volume = max(size.x, 0.01) * max(size.y, 0.01) * max(size.z, 0.01)
    return round(max(1.0, volume * 150.0), 2)


def default_collider_edge_radius(obj):
    size = object_world_bounds_size(obj)
    if not size:
        return 0.0
    smallest_half_extent = min(size.x, size.y, size.z) * 0.5
    if smallest_half_extent <= 0.0:
        return 0.0
    return round(min(smallest_half_extent * 0.1, 0.06), 4)


def update_collider_object(self, _context):
    if self.object_ref:
        self.mass = default_collider_mass(self.object_ref)
        if self.collider_type == "roundCuboid":
            self.edge_radius = default_collider_edge_radius(self.object_ref)
    else:
        self.collider_type = "trimesh"
        self.mass = 0.0
        self.edge_radius = 0.0


def collider_config(collider):
    config = {
        "obj": object_config_name(collider.object_ref),
        "type": collider.collider_type,
        "mass": collider.mass,
    }
    if collider.collider_type == "roundCuboid":
        config["edgeRadius"] = collider.edge_radius
    return config


def update_collider_type(self, _context):
    if self.collider_type != "roundCuboid":
        self.edge_radius = 0.0
    elif self.edge_radius <= 0.0:
        self.edge_radius = default_collider_edge_radius(self.object_ref)


def is_object_in_tree(root_obj, obj):
    if not root_obj or not obj:
        return False
    current = obj
    while current:
        if current == root_obj:
            return True
        current = current.parent
    return False


def hierarchy_objects(root_obj):
    objects = []
    pending = [root_obj] if root_obj else []
    while pending:
        obj = pending.pop()
        objects.append(obj)
        pending.extend(reversed(obj.children))
    return objects


WHEEL_NODE_ROLES = (("mount", "suspension_ref"), ("joint", "hub_ref"), ("spin", "wheel_ref"))

# A mesh named <part>_LOD<n> is level n of that part; a mesh without the suffix shows at every level.
LOD_NAME_PATTERN = re.compile(r"^(?P<part>.+)_LOD(?P<level>\d+)(?:\.\d+)?$")


def lod_name_level(name):
    """(part, level) for a name ending in _LOD<n>, otherwise None."""
    match = LOD_NAME_PATTERN.match(name)
    return (match["part"], int(match["level"])) if match else None


def lod_level_row(settings, level):
    return next((row for row in settings.lod_levels if row.level == level), None)


def car_lod_meshes(settings):
    """{level: [mesh]} for the meshes under Car Root named <part>_LOD<n>, finest level first, whatever their
    viewport visibility: the eyes on the level rows hide them in the viewport only."""
    root = settings.car_root_object
    if not root:
        return {}
    scene_objects = set(bpy.context.scene.objects)
    helpers = {collider.object_ref for collider in settings.colliders if collider.object_ref}
    helpers.update(obj for obj in (settings.shadow_object, settings.ambient_shadow_object,
                                   settings.ghost_shadow_object, settings.ghost_shadow_plane_object) if obj)
    levels = {}
    for obj in hierarchy_objects(root):
        if obj.type != "MESH" or obj not in scene_objects or obj in helpers:
            continue
        parsed = lod_name_level(obj.name)
        if parsed:
            levels.setdefault(parsed[1], []).append(obj)
    return dict(sorted(levels.items()))


def exported_lod_levels(settings, found=None):
    """The levels that reach the game, finest first: LOD0 alone with LODs off, otherwise every level found
    whose export box is ticked. LOD0 always exports."""
    found = car_lod_meshes(settings) if found is None else found
    if not settings.lods_enabled:
        return [0] if 0 in found else []
    levels = []
    for level in found:
        row = lod_level_row(settings, level)
        if level == 0 or row is None or row.export:
            levels.append(level)
    return levels


def lod_dropped_objects(settings):
    """LOD meshes whose level does not reach the game: left out of the export."""
    found = car_lod_meshes(settings)
    exported = set(exported_lod_levels(settings, found))
    return [obj for level, objects in found.items() if level not in exported for obj in objects]


def lod_object_ranges(settings):
    """{mesh: (first, last)}: the exported level positions each exported LOD mesh shows at. Each level
    shows its own meshes only: a part without a mesh at a level is not drawn there."""
    found = car_lod_meshes(settings)
    levels = exported_lod_levels(settings, found)
    position = {level: index for index, level in enumerate(levels)}
    return {obj: (position[level], position[level]) for level, objects in found.items() if level in position
            for obj in objects}


def ghost_lod_position(settings):
    """The ghost default level's position among the exported levels: 0 with LODs off, None when the
    chosen level does not export."""
    if not settings.lods_enabled:
        return 0
    levels = exported_lod_levels(settings)
    return levels.index(settings.ghost_lod) if settings.ghost_lod in levels else None


def export_visible(obj):
    """Whether Blender shows obj in the viewport, by the same test as the glTF exporter's Visible Objects:
    the eye, the monitor, and the monitor of every collection holding it."""
    return obj.visible_get() and not obj.hide_viewport and not all(
        collection.hide_viewport for collection in obj.users_collection
    )


def car_export_objects(settings):
    excluded = set(
        guide_objects() + downforce_helper_objects() + light_helper_objects()
        + lod_dropped_objects(settings) + excluded_shadow_objects(settings)
    )
    return [obj for obj in bpy.context.scene.objects if obj not in excluded]


SHADOW_MESH_NAME = "SHADOW_MESH"
GENERATED_SHADOW_PROP = "vectorg_generated_shadow"
BODY_MATERIAL_CARRIER_NAME = "VECTORG_BODY_MATERIALS"
MERGED_OBJECT_PREFIX = "MERGED_"
AMBIENT_SHADOW_NAME = "AMBIENT_SHADOW"
GENERATED_AMBIENT_SHADOW_PROP = "vectorg_generated_ambient_shadow"
# Pixels along the longer side of the ambient shadow's outline image; a blurrier image needs fewer.
AMBIENT_SHADOW_PIXELS = 128
# Metres of blur on each side of the outline, and of clear border around it, wider than the blur.
AMBIENT_SHADOW_SOFTNESS = 0.5
AMBIENT_SHADOW_BORDER = 0.6
# The outline is drawn from a light copy of the car, like the ghost shadow plane's.
AMBIENT_SHADOW_OUTLINE_RATIO = 0.02


def shadow_mesh_poll(_settings, obj):
    return obj.type == "MESH"


def excluded_shadow_objects(settings):
    """The shadow mesh and the AO plane while Custom Shadow is off: left out of the export."""
    if settings.shadow_enabled:
        return []
    return [obj for obj in (settings.shadow_object, settings.ambient_shadow_object) if obj]


def build_shadow_config(settings):
    if not settings.shadow_enabled:
        return None
    return {"obj": object_config_name(settings.shadow_object)}


def parse_shadow_config(value):
    if value is None:
        return None
    name = value.get("obj") if isinstance(value, dict) else None
    if not isinstance(name, str) or not name.strip():
        raise ValueError("Manifest shadow.obj must be a non-empty string")
    return {"obj": name}


def import_shadow_config(settings, config):
    settings.shadow_enabled = config is not None
    # Preserve a disabled selection so the mesh can still be excluded from export.
    if config is None:
        return
    set_object_pointer(settings, "shadow_object", config["obj"])


def build_ambient_shadow_config(settings):
    if not settings.shadow_enabled or not settings.ambient_shadow_object:
        return None
    return {"obj": object_config_name(settings.ambient_shadow_object)}


def parse_ambient_shadow_config(value):
    if value is None:
        return None
    name = value.get("obj") if isinstance(value, dict) else None
    if not isinstance(name, str) or not name.strip():
        raise ValueError("Manifest ambientShadow.obj must be a non-empty string")
    return {"obj": name}


def import_ambient_shadow_config(settings, config):
    set_object_pointer(settings, "ambient_shadow_object", config["obj"] if config else None)


def car_reference_objects(settings):
    """Objects the manifest names or the game moves at runtime."""
    refs = [settings.car_root_object, settings.center_of_mass_object, settings.steering_wheel_object,
            settings.dashboard_screen_object,
            settings.ghost_shadow_object, settings.ghost_shadow_plane_object]
    refs.extend(getattr(settings, f"{prefix}_camera_object") for prefix in CAMERA_PREFIXES)
    refs.extend(collider.object_ref for collider in settings.colliders)
    refs.extend(point.object_ref for point in settings.down_force_points)
    refs.extend(
        getattr(wheel, prop)
        for wheel in settings.wheels
        for prop in ("suspension_ref", "hub_ref", "pivot_ref", "wheel_ref")
    )
    if settings.armature_object:
        refs.append(settings.armature_object)
    refs.extend(animated_objects(settings))
    return {obj for obj in refs if obj}


def in_car_body(settings, obj):
    """Whether obj sits under Car Root, directly or in groups, outside the nodes the game moves (wheels,
    steering wheel, cameras and the other references), so it follows the car body alone."""
    root = settings.car_root_object
    if not root or obj == root or not is_object_in_tree(root, obj):
        return False
    moving = car_reference_objects(settings) - {root}
    parent = obj.parent
    while parent and parent != root:
        if parent in moving:
            return False
        parent = parent.parent
    return True


def refresh_parent(settings, previous):
    """Where a refresh builds a shadow mesh: in the group the one it replaces was in, else under Car Root."""
    return previous.parent if previous and in_car_body(settings, previous) else settings.car_root_object


def keep_parent(obj, parent):
    """Moves obj under parent, keeping where it is in the world."""
    world = obj.matrix_world.copy()
    obj.parent = parent
    obj.matrix_parent_inverse.identity()
    obj.matrix_world = world


def validate_shadow_scene(settings, errors, _warnings):
    if not settings.shadow_enabled:
        return
    obj = settings.shadow_object
    if not obj:
        errors.append("Custom shadow mesh is required")
        return
    if obj.type != "MESH" or not obj.data.polygons:
        errors.append("Custom shadow mesh must be a mesh with faces")
    if obj not in set(bpy.context.scene.objects):
        errors.append("Custom shadow mesh must belong to the current scene")
    if not in_car_body(settings, obj):
        errors.append("Custom shadow mesh must be under the car root, outside wheels and other moving nodes")
    if obj.children:
        errors.append("Custom shadow mesh must not have children")
    if obj in car_reference_objects(settings) or obj == settings.ambient_shadow_object:
        errors.append("Custom shadow mesh must not also be a wheel, camera, collider, ghost, the AO plane "
                      "or other car reference")


def hidden_export_objects(settings):
    """Objects under Car Root hidden in the viewport, which the export leaves out so the game never draws
    them. Nodes the manifest names or the game drives, the exported LOD meshes, whose eyes hide them in
    the viewport only, and the objects the add-on generates and hides itself, export whatever their
    visibility."""
    kept = car_reference_objects(settings) | set(lod_object_ranges(settings))
    kept.update(obj for obj in (settings.shadow_object, settings.ambient_shadow_object) if obj)
    generated = (GENERATED_GHOST_LOD_PROP, GENERATED_SHADOW_PROP, GENERATED_AMBIENT_SHADOW_PROP)
    scene_objects = set(bpy.context.scene.objects)
    return [
        obj for obj in hierarchy_objects(settings.car_root_object)
        if obj in scene_objects and obj not in kept and not any(obj.get(prop) for prop in generated)
        and not export_visible(obj)
    ]


# Names of the objects the running car export leaves out, or None outside a car export.
car_export_hidden_names = None


class glTF2ExportUserExtension:
    """Blender's glTF exporter runs this for every export while the add-on is enabled. During a car export
    it drops the hidden objects from the exported tree; their children stay, under the nearest exported
    ancestor, where they were."""

    def gather_tree_filter_tag_hook(self, vtree, _export_settings):
        if not car_export_hidden_names:
            return
        for node in vtree.nodes.values():
            if node.blender_object is not None and node.blender_object.name in car_export_hidden_names:
                node.keep_tag = False


def export_car_gltf(settings, **options):
    """Blender's glTF export of the scene, leaving out the hidden car objects. The picked needle, wiper and roof
    actions are the only animations it writes."""
    global car_export_hidden_names
    car_export_hidden_names = {obj.name for obj in hidden_export_objects(settings)}
    keep = exported_actions(settings)
    restore_filter = set_gltf_action_filter(keep) if keep else None
    try:
        # The action filter keeps every other action out, the rig's included.
        return bpy.ops.export_scene.gltf(**{**options, **gltf_animation_export_options(keep)})
    finally:
        car_export_hidden_names = None
        if restore_filter:
            restore_filter()


def needle_actions(settings):
    """The picked needle actions, RPM first."""
    return [action for action in (settings.rpm_needle_action, settings.speed_needle_action) if action]


def car_animation_picks(settings):
    """The Animations section's (manifest key, picked action or None) pairs."""
    return (("wipers", settings.wipers_action), ("roof", settings.roof_action))


def exported_actions(settings):
    """Every picked action, each once: the needles, then the wipers and the roof."""
    picked = needle_actions(settings) + [action for _key, action in car_animation_picks(settings) if action]
    return list(dict.fromkeys(picked))


def gltf_animation_export_options(keep):
    """glTF animation options: off without picked actions; otherwise each kept action becomes one animation
    named after it, sampled every frame over its own range."""
    if not keep:
        return {"export_animations": False}
    return {
        "export_animations": True,
        "export_animation_mode": "ACTIONS",
        "export_action_filter": True,
        "export_nla_strips": True,
        "export_merge_animation": "ACTION",
        "export_extra_animations": False,
        "export_bake_animation": False,
        "export_force_sampling": True,
        "export_frame_step": 1,
        "export_frame_range": False,
        "export_anim_slide_to_zero": False,
        "export_optimize_animation_keep_anim_object": True,
        "export_morph_animation": False,
        "export_pointer_animation": False,
    }


def set_gltf_action_filter(keep):
    """Marks every action but `keep` as skipped in the glTF add-on's action filter, which it reads from the first
    scene. Returns a function that puts the filter back as it was."""
    import io_scene_gltf2

    added = not hasattr(bpy.types.Scene, "gltf_action_filter")
    if added:
        bpy.types.Scene.gltf_action_filter = CollectionProperty(type=io_scene_gltf2.GLTF2_filter_action)
        bpy.types.Scene.gltf_action_filter_active = IntProperty()
    scene = bpy.data.scenes[0]
    saved = [(item.action, item.keep) for item in scene.gltf_action_filter]
    scene.gltf_action_filter.clear()
    for action in bpy.data.actions:
        item = scene.gltf_action_filter.add()
        item.action = action
        item.keep = action in keep

    def restore():
        scene.gltf_action_filter.clear()
        if added:
            del bpy.types.Scene.gltf_action_filter
            del bpy.types.Scene.gltf_action_filter_active
            return
        for action, kept in saved:
            item = scene.gltf_action_filter.add()
            item.action = action
            item.keep = kept

    return restore


def action_animates(obj, action):
    """Whether the glTF export takes `action` from `obj`: its active action, or the one unmuted strip of one of
    its NLA tracks."""
    data = obj.animation_data
    if not data:
        return False
    if data.action == action:
        return True
    for track in data.nla_tracks:
        strips = [strip for strip in track.strips if strip.action and not strip.mute]
        if len(strips) == 1 and strips[0].action == action:
            return True
    return False


def animated_objects(settings, actions=None):
    """Objects under Car Root, the root included, that a picked action moves."""
    actions = exported_actions(settings) if actions is None else actions
    if not actions or not settings.car_root_object:
        return []
    scene_objects = set(bpy.context.scene.objects)
    return [obj for obj in hierarchy_objects(settings.car_root_object)
            if obj in scene_objects and any(action_animates(obj, action) for action in actions)]


def validate_needle_actions(settings, errors):
    picked = (("RPM needle", settings.rpm_needle_action), ("Speed needle", settings.speed_needle_action))
    if picked[0][1] and picked[0][1] == picked[1][1]:
        errors.append("RPM and speed needles must use different actions")
    for label, action in picked:
        if not action:
            continue
        start, end = action.frame_range
        if end <= start:
            errors.append(f"{label} action must span more than one frame")
        if settings.car_root_object and not animated_objects(settings, [action]):
            errors.append(f"{label} action must be the active action or the only unmuted strip on an NLA track "
                          f"of an object under Car Root")


def validate_car_animations(settings, errors):
    """The wiper and roof actions follow the needles' rules, and each part has its own action."""
    picked = [(key.capitalize(), action) for key, action in car_animation_picks(settings) if action]
    needles = set(needle_actions(settings))
    if len(picked) == 2 and picked[0][1] == picked[1][1]:
        errors.append("Wipers and roof must use different actions")
    for label, action in picked:
        if action in needles:
            errors.append(f"{label} action must not also drive a gauge needle")
        start, end = action.frame_range
        if end <= start:
            errors.append(f"{label} action must span more than one frame")
        moved = animated_objects(settings, [action]) if settings.car_root_object else []
        if settings.car_root_object and not moved:
            errors.append(f"{label} action must be the active action or the only unmuted strip on an NLA track "
                          f"of an object under Car Root")
        # Ghosts drop the finer LOD meshes, so the action moves the node above them.
        for obj in moved:
            if LOD_NAME_PATTERN.match(obj.name):
                errors.append(f"{label} action must move the node above its LOD meshes, not LOD mesh {obj.name}")


def import_animation_configs(settings, animations):
    for key, prop in (("wipers", "wipers_action"), ("roof", "roof_action")):
        config = animations.get(key)
        name = config.get("animation") if isinstance(config, dict) else None
        setattr(settings, prop, bpy.data.actions.get(name) if isinstance(name, str) else None)
    wipers = animations.get("wipers")
    windshield = wipers.get("windshield") if isinstance(wipers, dict) else None
    set_material_pointer(settings, "windshield_material",
                         windshield.get("material") if isinstance(windshield, dict) else None)
    # The imported map was built from this model: keep it, matched to the scene as it is now.
    settings.windshield_wipe_map = json.dumps(windshield) if isinstance(windshield, dict) else ""
    settings.windshield_wipe_map_built = "imported" if isinstance(windshield, dict) else ""
    settings.windshield_wipe_map_fingerprint = wipe_map_fingerprint(settings) if isinstance(windshield, dict) else ""


# Wipe map columns across the windshield frame; the rows follow its height in square cells.
WIPE_MAP_COLUMNS = 64
# The most wipe moments a cell keeps: two blades, each out and back.
WIPE_MAP_MOMENTS = 4
# Samples of the wiper cycle for each frame of the action.
WIPE_SUBFRAMES = 4
# Windshield faces turned more than this from the frame normal, as a share of the area, give a warning.
WINDSHIELD_TURNED_ANGLE = math.radians(40.0)
WINDSHIELD_TURNED_SHARE = 0.1


def finest_level_meshes(objects):
    """The meshes of `objects` that show at the finest level: LOD0 meshes and meshes without a LOD suffix."""
    return [obj for obj in objects if obj.type == "MESH"
            and (lod_name_level(obj.name) is None or lod_name_level(obj.name)[1] == 0)]


def windshield_meshes(settings):
    """The exported finest-level meshes under Car Root with the windshield material."""
    material = settings.windshield_material
    root = settings.car_root_object
    if not material or not root:
        return []
    exported = set(car_export_objects(settings))
    return [obj for obj in finest_level_meshes(hierarchy_objects(root))
            if obj in exported and any(slot.material == material for slot in obj.material_slots)]


def wiper_blade_meshes(settings):
    """The finest-level meshes the wipers action moves: under the objects it animates, or bent by an armature
    it animates."""
    moved = set(animated_objects(settings, [settings.wipers_action])) if settings.wipers_action else set()
    if not moved:
        return []
    blades = []
    for obj in finest_level_meshes(hierarchy_objects(settings.car_root_object)):
        under = any(is_object_in_tree(parent, obj) for parent in moved)
        bent = any(modifier.type == "ARMATURE" and modifier.object in moved for modifier in obj.modifiers)
        if under or bent:
            blades.append(obj)
    return blades


def evaluated_triangles(obj, depsgraph, to_root):
    """`obj`'s evaluated triangles in the car root frame, as an (n, 3, 3) array, with their face materials."""
    evaluated = obj.evaluated_get(depsgraph)
    mesh = evaluated.to_mesh()
    try:
        mesh.calc_loop_triangles()
        matrix = to_root @ evaluated.matrix_world
        points = np.array([tuple(matrix @ vertex.co) for vertex in mesh.vertices], dtype=np.float64).reshape(-1, 3)
        indices = np.array([tuple(triangle.vertices) for triangle in mesh.loop_triangles], dtype=np.int64).reshape(-1, 3)
        # The evaluated object's slots hold evaluated copies of the materials; compare their originals.
        slots = [slot.material.original if slot.material else None for slot in evaluated.material_slots]
        materials = [slots[triangle.material_index] if triangle.material_index < len(slots) else None
                     for triangle in mesh.loop_triangles]
        return points[indices] if len(indices) else np.zeros((0, 3, 3)), materials
    finally:
        evaluated.to_mesh_clear()


def windshield_frame(settings, depsgraph):
    """The flat rectangle on the windshield in the car root frame (Blender axes): its corner, its across and up
    axes (unit), its normal, its width and height in metres, and the area share of windshield faces turned away
    from it. None without windshield faces."""
    root = settings.car_root_object
    to_root = root.matrix_world.inverted()
    triangles = []
    for obj in windshield_meshes(settings):
        found, materials = evaluated_triangles(obj, depsgraph, to_root)
        keep = [index for index, material in enumerate(materials) if material == settings.windshield_material]
        if keep:
            triangles.append(found[keep])
    if not triangles:
        return None
    triangles = np.concatenate(triangles)
    crosses = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    areas = np.linalg.norm(crosses, axis=1)
    if areas.sum() <= 1e-9:
        return None
    # Each face counts with its area and its side toward the outside of the car: forward (-Y) and up (+Z).
    outward = np.array([0.0, -1.0, 1.0])
    signs = np.where(crosses @ outward < 0, -1.0, 1.0)
    normal = Vector((crosses * signs[:, None]).sum(axis=0)).normalized()
    across = Vector((1.0, 0.0, 0.0))
    across = (across - normal * across.dot(normal)).normalized()
    up = normal.cross(across).normalized()
    if up.z < 0:
        up = -up
    unit_normals = crosses / np.maximum(areas, 1e-12)[:, None] * signs[:, None]
    turned = areas[unit_normals @ np.array(normal) < math.cos(WINDSHIELD_TURNED_ANGLE)].sum() / areas.sum()
    points = triangles.reshape(-1, 3)
    u = points @ np.array(across)
    v = points @ np.array(up)
    w = points @ np.array(normal)
    corner = across * float(u.min()) + up * float(v.min()) + normal * float(w.mean())
    return {
        "corner": corner, "across": across, "up": up, "normal": normal,
        "width": float(u.max() - u.min()), "height": float(v.max() - v.min()), "turned": float(turned),
    }


def triangle_cells(triangles, columns, rows):
    """Bool (rows, columns) map of the unit cells that 2D `triangles` ((n, 3, 2) in cell units) overlap."""
    covered = np.zeros((rows, columns), dtype=bool)
    if not len(triangles):
        return covered
    low = np.clip(np.floor(triangles.min(axis=1)).astype(np.int64), 0, [columns - 1, rows - 1])
    high = np.clip(np.floor(triangles.max(axis=1)).astype(np.int64), 0, [columns - 1, rows - 1])
    inside = (triangles.max(axis=1) >= 0).all(axis=1) & (triangles.min(axis=1)[:, 0] < columns) \
        & (triangles.min(axis=1)[:, 1] < rows)
    edges = np.roll(triangles, -1, axis=1) - triangles
    for index in np.nonzero(inside)[0]:
        xs = np.arange(low[index, 0], high[index, 0] + 1)
        ys = np.arange(low[index, 1], high[index, 1] + 1)
        cx, cy = np.meshgrid(xs + 0.5, ys + 0.5)
        hit = np.ones(cx.shape, dtype=bool)
        corners = triangles[index]
        # Separating axes: the cell's own axes are the bounding box; each edge normal is tested here. A cell is
        # clear of an edge when all four of its corners are on the far side of it from the third corner.
        for edge in range(3):
            ex, ey = edges[index, edge]
            nx, ny = -ey, ex
            origin = corners[edge]
            third = corners[(edge + 2) % 3]
            side = np.sign(nx * (third[0] - origin[0]) + ny * (third[1] - origin[1]))
            if side == 0:
                continue
            reach = 0.5 * (abs(nx) + abs(ny))
            distance = side * (nx * (cx - origin[0]) + ny * (cy - origin[1]))
            hit &= distance >= -reach
        covered[ys[0]:ys[-1] + 1, xs[0]:xs[-1] + 1] |= hit
    return covered


def wipe_moments(series):
    """The cycle positions, from 0 to under 1, at which the blade leaves a cell: the end of each covered run of the
    cyclic per-frame `series`, with the last frame's pose the same as the first."""
    count = len(series)
    if not series.any():
        return []
    if series.all():
        return [0.0]
    moments = []
    for index in range(count):
        if series[index] and not series[(index + 1) % count]:
            moments.append(((index + 1) % count) / count)
    while len(moments) > WIPE_MAP_MOMENTS:
        # Two moments close together act almost alike: keep the later of the closest pair.
        ordered = sorted(moments)
        gaps = [(ordered[(i + 1) % len(ordered)] - ordered[i]) % 1.0 for i in range(len(ordered))]
        closest = int(np.argmin(gaps))
        ordered.pop(closest)
        moments = ordered
    return sorted(moments)


def build_windshield_config(settings):
    """The wipers' windshield: its material, its frame in the game's car root frame, and the wipe map: for each
    cell of the frame, the moments of the wiper cycle at which a blade leaves it. None without a windshield."""
    if not settings.windshield_material:
        return None
    if not settings.wipers_action:
        raise ValueError("Windshield needs the Wipers action")
    scene = bpy.context.scene
    depsgraph = bpy.context.evaluated_depsgraph_get()
    frame = windshield_frame(settings, depsgraph)
    if frame is None:
        raise ValueError(f"Windshield material {settings.windshield_material.name} must be on an exported mesh")
    if frame["width"] <= 1e-3 or frame["height"] <= 1e-3:
        raise ValueError("Windshield faces must span an area")
    blades = wiper_blade_meshes(settings)
    if not blades:
        raise ValueError("Wipers action must move a mesh")
    cell = frame["width"] / WIPE_MAP_COLUMNS
    columns = WIPE_MAP_COLUMNS
    rows = max(1, math.ceil(frame["height"] / cell))
    start, end = (int(round(value)) for value in settings.wipers_action.frame_range)
    # A blade moves more than a cell between frames, so the cycle is sampled between them too.
    frames = [(number, step / WIPE_SUBFRAMES) for number in range(start, end) for step in range(WIPE_SUBFRAMES)]
    to_root = settings.car_root_object.matrix_world.inverted()
    axes = np.array([tuple(frame["across"]), tuple(frame["up"])]).T
    corner = np.array(tuple(frame["corner"]))
    # Each mesh's cover per frame, and whether its triangles move: the action can hold other parts still, as the roof.
    covers = {blade: np.zeros((len(frames), rows, columns), dtype=bool) for blade in blades}
    first = {}
    moving = set()
    saved_frame, saved_subframe = scene.frame_current, scene.frame_subframe
    try:
        for index, (number, subframe) in enumerate(frames):
            scene.frame_set(number, subframe=subframe)
            depsgraph = bpy.context.evaluated_depsgraph_get()
            for blade in blades:
                triangles, _materials = evaluated_triangles(blade, depsgraph, to_root)
                if blade not in first:
                    first[blade] = triangles
                elif triangles.shape != first[blade].shape or np.abs(triangles - first[blade]).max(initial=0.0) > 1e-5:
                    moving.add(blade)
                flat = ((triangles - corner) @ axes) / cell
                covers[blade][index] = triangle_cells(flat, columns, rows)
    finally:
        scene.frame_set(saved_frame, subframe=saved_subframe)
    if not moving:
        raise ValueError("Wipers action must move a mesh")
    coverage = np.zeros((len(frames), rows, columns), dtype=bool)
    for blade in moving:
        coverage |= covers[blade]
    if not coverage.any():
        raise ValueError("Wipers never cross the windshield")
    wipes = np.zeros((rows, columns, WIPE_MAP_MOMENTS), dtype=np.uint8)
    for y in range(rows):
        for x in range(columns):
            for slot, moment in enumerate(wipe_moments(coverage[:, y, x])):
                # 0 is no moment; 1 to 255 are the cycle position.
                wipes[y, x, slot] = 1 + min(254, int(moment * 255))
    return {
        "material": settings.windshield_material.name,
        "origin": blender_position_to_game(frame["corner"]),
        "across": blender_position_to_game(frame["across"]),
        "up": blender_position_to_game(frame["up"]),
        "width": frame["width"],
        "height": frame["height"],
        "columns": columns,
        "rows": rows,
        "wipes": base64.b64encode(wipes.tobytes()).decode("ascii"),
    }


def action_fcurves(action):
    """Every F-curve of `action`, in all its layers, strips and slots."""
    curves = []
    for layer in getattr(action, "layers", ()):
        for strip in layer.strips:
            for bag in getattr(strip, "channelbags", ()):
                curves.extend(bag.fcurves)
    return curves or list(getattr(action, "fcurves", ()))


def wipe_map_fingerprint(settings):
    """A hash of what the wipe map is made from: the wiper action's keys and range, the windshield material, the
    windshield and wiper meshes, and the rest placement of the wiper parents. A change to one of them makes the
    saved map out of date."""
    digest = hashlib.sha1()

    def add(*values):
        digest.update(repr(values).encode())

    action = settings.wipers_action
    root = settings.car_root_object
    add("map", WIPE_MAP_COLUMNS, WIPE_MAP_MOMENTS, WIPE_SUBFRAMES)
    add("material", settings.windshield_material.name if settings.windshield_material else None)
    if action:
        add("action", action.name, tuple(action.frame_range))
        for curve in sorted(action_fcurves(action), key=lambda item: (item.data_path, item.array_index)):
            points = np.zeros(len(curve.keyframe_points) * 2, dtype=np.float64)
            curve.keyframe_points.foreach_get("co", points)
            left = np.zeros(len(curve.keyframe_points) * 2, dtype=np.float64)
            curve.keyframe_points.foreach_get("handle_left", left)
            right = np.zeros(len(curve.keyframe_points) * 2, dtype=np.float64)
            curve.keyframe_points.foreach_get("handle_right", right)
            add(curve.data_path, curve.array_index, points.round(6).tobytes(), left.round(6).tobytes(),
                right.round(6).tobytes(), tuple(point.interpolation for point in curve.keyframe_points))
    if root:
        to_root = root.matrix_world.inverted()
        moved = animated_objects(settings, [action]) if action else []
        for obj in sorted(moved, key=lambda item: item.name):
            parent = to_root @ obj.parent.matrix_world if obj.parent else to_root
            add("moved", obj.name, tuple(tuple(round(value, 6) for value in row) for row in parent))
        for obj in sorted(windshield_meshes(settings) + wiper_blade_meshes(settings), key=lambda item: item.name):
            points = np.zeros(len(obj.data.vertices) * 3, dtype=np.float64)
            obj.data.vertices.foreach_get("co", points)
            add("mesh", obj.name, points.round(6).tobytes(),
                tuple(slot.material.name if slot.material else None for slot in obj.material_slots))
        for obj in windshield_meshes(settings):
            add("glass", obj.name, tuple(tuple(round(value, 6) for value in row) for row in to_root @ obj.matrix_world))
    return digest.hexdigest()


def saved_wipe_map(settings):
    """The saved wipe map (the manifest's windshield entry), or None."""
    if not settings.windshield_wipe_map:
        return None
    try:
        config = json.loads(settings.windshield_wipe_map)
    except ValueError:
        return None
    return config if isinstance(config, dict) else None


def windshield_manifest_config(settings):
    """The windshield entry the export writes: the saved wipe map as it was built. None without a windshield."""
    if not settings.windshield_material:
        return None
    config = saved_wipe_map(settings)
    if config is None:
        raise ValueError("Build the wipe map")
    if config.get("material") != settings.windshield_material.name:
        raise ValueError("Build the wipe map again: the windshield material changed")
    return config


def validate_windshield(settings, errors, warnings):
    """The windshield needs the wipers, its material on an exported mesh, and a saved wipe map."""
    material = settings.windshield_material
    if not material:
        return
    try:
        windshield_manifest_config(settings)
    except ValueError as error:
        errors.append(str(error))
    else:
        if settings.windshield_wipe_map_fingerprint != wipe_map_fingerprint(settings):
            warnings.append("Wipe map may be out of date: the wipers or the windshield changed since it was built")
    if not settings.wipers_action:
        errors.append("Windshield needs the Wipers action")
    if not windshield_meshes(settings):
        errors.append(f"Windshield material {material.name} must be on an exported mesh")
        return
    frame = windshield_frame(settings, bpy.context.evaluated_depsgraph_get())
    if frame is None or frame["width"] <= 1e-3 or frame["height"] <= 1e-3:
        errors.append("Windshield faces must span an area")
    elif frame["turned"] > WINDSHIELD_TURNED_SHARE:
        warnings.append(f"Windshield material {material.name} is also on faces turned away from the windshield "
                        f"({frame['turned'] * 100:.0f}% of its area); raindrops show only on the windshield")
    trees = node_trees(material.node_tree) if material.node_tree else []
    see_through = getattr(material, "blend_method", "OPAQUE") != "OPAQUE" or any(
        (socket.name == "Alpha" and (socket.is_linked or socket.default_value < 1.0))
        or (socket.name.startswith("Transmission") and not socket.is_linked
            and isinstance(socket.default_value, float) and socket.default_value > 0.0)
        for tree in trees
        for node in tree.nodes if node.bl_idname == "ShaderNodeBsdfPrincipled"
        for socket in node.inputs
    )
    if not see_through:
        warnings.append(f"Windshield material {material.name} is not see-through")
    if settings.wipers_action and not wiper_blade_meshes(settings):
        errors.append("Wipers action must move a mesh")


def import_needle_configs(settings, dashboard):
    for key, prefix in (("rpmNeedle", "rpm"), ("speedNeedle", "speed")):
        config = dashboard.get(key)
        if not isinstance(config, dict):
            setattr(settings, f"{prefix}_needle_action", None)
            continue
        name = config.get("animation")
        setattr(settings, f"{prefix}_needle_action", bpy.data.actions.get(name) if isinstance(name, str) else None)


def validate_hidden_objects(settings, _errors, warnings):
    hidden = hidden_export_objects(settings)
    if hidden:
        names = ", ".join(sorted(obj.name for obj in hidden)[:8]) + (", ..." if len(hidden) > 8 else "")
        warnings.append(f"{len(hidden)} hidden objects stay hidden: left out of the export ({names})")


def validate_ambient_shadow_scene(settings, errors, _warnings):
    obj = settings.ambient_shadow_object
    if not settings.shadow_enabled or not obj:
        return
    if obj.type != "MESH" or not obj.data.polygons:
        errors.append("AO plane must be a mesh with faces")
    if obj not in set(bpy.context.scene.objects):
        errors.append("AO plane must belong to the current scene")
    if not in_car_body(settings, obj):
        errors.append("AO plane must be under the car root, outside wheels and other moving nodes")
    if obj.children:
        errors.append("AO plane must not have children")
    if obj in car_reference_objects(settings) or obj == settings.shadow_object:
        errors.append("AO plane must not also be the shadow mesh, a wheel, camera, collider, ghost "
                      "or other car reference")
    material = obj.active_material if obj.type == "MESH" else None
    if not material or not material.use_nodes or not any(
        node.type == "TEX_IMAGE" and node.image for node in material.node_tree.nodes
    ):
        errors.append("AO plane needs a material with its outline image; use its refresh button")


def is_skinned_object(obj):
    return (obj.parent is not None and obj.parent.type == "ARMATURE") or any(
        modifier.type == "ARMATURE" for modifier in obj.modifiers
    )


def shadow_source_objects(context, settings, wheels=False, lod_position=0):
    """The car's meshes the game shows at exported LOD position `lod_position` (LOD0's by default), under the
    car root: LOD meshes whose level range covers it, whatever their eyes, and meshes without a LOD suffix
    unless hidden. Colliders, helpers, the generated shadows and, unless `wheels`, the wheel mount
    hierarchies are left out."""
    root = settings.car_root_object
    scene_objects = set(context.scene.objects)
    ranges = lod_object_ranges(settings)
    excluded = set()
    if not wheels:
        for wheel in settings.wheels:
            excluded.update(hierarchy_objects(wheel.suspension_ref))
    excluded.update(collider.object_ref for collider in settings.colliders if collider.object_ref)
    excluded.update(guide_objects() + downforce_helper_objects() + light_helper_objects())
    excluded.update(obj for obj in (settings.shadow_object, settings.ambient_shadow_object,
                                    settings.ghost_shadow_object, settings.ghost_shadow_plane_object) if obj)
    generated = (GENERATED_SHADOW_PROP, GENERATED_AMBIENT_SHADOW_PROP, GENERATED_GHOST_LOD_PROP)

    def shown(obj):
        if obj in ranges:
            first, last = ranges[obj]
            return first <= lod_position <= last
        return lod_name_level(obj.name) is None and export_visible(obj)

    return [
        obj for obj in hierarchy_objects(root)
        if obj is not root and obj.type == "MESH" and obj in scene_objects and obj not in excluded and shown(obj)
        and obj.data.polygons and not any(obj.get(prop) for prop in generated)
        and obj.name != BODY_MATERIAL_CARRIER_NAME
    ]


def evaluated_mesh_copy(obj, space, depsgraph):
    """The object's evaluated geometry in `space`'s coordinates, as a new mesh datablock."""
    mesh = bpy.data.meshes.new_from_object(obj.evaluated_get(depsgraph), preserve_all_data_layers=True, depsgraph=depsgraph)
    mesh.transform(space.matrix_world.inverted() @ obj.matrix_world)
    return mesh


def join_meshes(context, meshes, collection, name, space):
    """Joins mesh datablocks in `space`'s coordinates into one new object placed at `space`, so it sits
    exactly over the objects the meshes were copied from."""
    parts = []
    for mesh in meshes:
        part = bpy.data.objects.new(name, mesh)
        part.matrix_world = space.matrix_world.copy()
        collection.objects.link(part)
        parts.append(part)
    if len(parts) > 1:
        with context.temp_override(
            object=parts[0],
            active_object=parts[0],
            selected_objects=parts,
            selected_editable_objects=parts,
        ):
            if "FINISHED" not in bpy.ops.object.join():
                for part in parts:
                    bpy.data.objects.remove(part, do_unlink=True)
                raise RuntimeError(f"Blender could not join meshes into {name}")
    joined = parts[0]
    joined.name = name
    return joined


def generate_shadow_mesh(context, settings):
    root = settings.car_root_object
    if not root:
        raise ValueError("Car root object is required")
    sources = shadow_source_objects(context, settings)
    if not sources:
        raise ValueError("No body meshes found under the car root")
    previous = settings.shadow_object
    parent = refresh_parent(settings, previous)
    if previous and previous.get(GENERATED_SHADOW_PROP):
        previous_mesh = previous.data
        bpy.data.objects.remove(previous, do_unlink=True)
        if previous_mesh.users == 0:
            bpy.data.meshes.remove(previous_mesh)
    depsgraph = context.evaluated_depsgraph_get()
    meshes = [evaluated_mesh_copy(obj, root, depsgraph) for obj in sources]
    collection = root.users_collection[0] if root.users_collection else context.scene.collection
    shadow = join_meshes(context, meshes, collection, SHADOW_MESH_NAME, root)
    mesh = shadow.data
    mesh.name = SHADOW_MESH_NAME
    mesh.materials.clear()
    # Removing a layer invalidates references to the others, so look each one up again.
    while mesh.uv_layers:
        mesh.uv_layers.remove(mesh.uv_layers[0])
    while mesh.color_attributes:
        mesh.color_attributes.remove(mesh.color_attributes[0])
    shadow.parent = root
    shadow.matrix_parent_inverse.identity()
    shadow.matrix_basis.identity()
    # A refresh rebuilds the mesh in the group the previous one was in.
    if parent != root:
        context.view_layer.update()
        keep_parent(shadow, parent)
    shadow.display_type = "WIRE"
    shadow[GENERATED_SHADOW_PROP] = True
    for orphan in meshes[1:]:
        if orphan.name in bpy.data.meshes and orphan.users == 0:
            bpy.data.meshes.remove(orphan)
    return shadow, len(sources)


class CarMeshMergeResult:
    """Temporary joined objects made for one export, removed again afterwards."""

    def __init__(self):
        self.objects = []
        self.meshes = []
        self.source_states = []
        self.lod_ranges = {}

    @property
    def sources(self):
        return [state.obj for state in self.source_states]


def used_material_names(mesh):
    """Materials that faces actually use; unused slots do not reach the glTF."""
    names = set()
    for polygon in mesh.polygons:
        index = polygon.material_index
        material = mesh.materials[index] if index < len(mesh.materials) else None
        names.add(material.name if material else "")
    return frozenset(names)


def align_merge_layers(meshes):
    """Gives every mesh the first mesh's UV and color layer names, position by position, so joining
    maps layers by index while material UV references keep resolving to existing names."""
    uv_names = [layer.name for layer in meshes[0].uv_layers]
    color_names = [attribute.name for attribute in meshes[0].color_attributes]
    for mesh in meshes[1:]:
        for layer, name in zip(mesh.uv_layers, uv_names):
            layer.name = name
        for attribute, name in zip(mesh.color_attributes, color_names):
            attribute.name = name


def car_merge_groups(context, settings, ranges=None):
    """Meshes that join into one node each: same materials in use, same UV layer count and color
    layers, same LOD level range, under the same nearest anchor. Anchors are the car root and every node
    the manifest names or the game moves (wheel mount, joint, pivot and spin, steering wheel, cameras,
    dashboard, needles, wipers, roof, ghost shadow and shadow plane, shadow mesh, ambient shadow), so each
    wheel merges on its own spin node and moving parts keep moving. Colliders, skinned parts, referenced nodes, meshes with
    children and the body color carrier are never merged."""
    root = settings.car_root_object
    anchors = car_reference_objects(settings)
    anchors.update(obj for obj in (settings.shadow_object, settings.ambient_shadow_object) if obj)
    colliders = {collider.object_ref for collider in settings.colliders if collider.object_ref}
    ranges = lod_object_ranges(settings) if ranges is None else ranges
    scene_objects = set(context.scene.objects)
    groups = {}
    for obj in hierarchy_objects(root):
        if obj.type != "MESH" or obj not in scene_objects or obj in anchors or obj in colliders:
            continue
        # LOD meshes hidden by their eye still export.
        if obj not in ranges and not export_visible(obj):
            continue
        if obj.children or obj.name == BODY_MATERIAL_CARRIER_NAME or is_skinned_object(obj) or not obj.data.polygons:
            continue
        anchor = obj.parent
        while anchor and anchor not in anchors:
            anchor = anchor.parent
        if not anchor or anchor not in scene_objects:
            continue
        mesh = obj.data
        key = (
            anchor.name,
            used_material_names(mesh),
            len(mesh.uv_layers),
            tuple((attribute.domain, attribute.data_type) for attribute in mesh.color_attributes),
            mesh.color_attributes.render_color_index,
            ranges.get(obj),
        )
        groups.setdefault(key, (anchor, []))[1].append(obj)
    return [group for group in groups.values() if len(group[1]) > 1]


def apply_car_mesh_merge(context, settings, ranges=None):
    """Joins each merge group into one temporary object on its anchor, with the evaluated
    geometry in the anchor's space, and unlinks the sources from the scene for the export.
    The game pays per draw call, so this cuts the car's frame cost. A merged LOD group keeps its
    sources' level range in result.lod_ranges."""
    result = CarMeshMergeResult()
    ranges = lod_object_ranges(settings) if ranges is None else ranges
    groups = car_merge_groups(context, settings, ranges)
    if not groups:
        return result
    depsgraph = context.evaluated_depsgraph_get()
    try:
        for anchor, objects in groups:
            meshes = [evaluated_mesh_copy(obj, anchor, depsgraph) for obj in objects]
            result.meshes.extend(meshes)
            align_merge_layers(meshes)
            collection = anchor.users_collection[0] if anchor.users_collection else context.scene.collection
            merged = join_meshes(context, meshes, collection, f"{MERGED_OBJECT_PREFIX}{objects[0].name}", anchor)
            merged.parent = anchor
            merged.matrix_parent_inverse.identity()
            merged.matrix_basis.identity()
            result.objects.append(merged)
            if objects[0] in ranges:
                result.lod_ranges[merged] = ranges[objects[0]]
            result.source_states.extend(export_exclusions(objects))
        unlink_export_helpers(result.source_states)
    except Exception:
        restore_car_mesh_merge(result)
        raise
    print(f"VectorG car export: merged {len(result.source_states)} meshes into {len(result.objects)} nodes.")
    return result


def restore_car_mesh_merge(result):
    if not result:
        return
    for obj in result.objects:
        if obj.name in bpy.data.objects:
            bpy.data.objects.remove(obj, do_unlink=True)
    for mesh in result.meshes:
        if mesh.name in bpy.data.meshes and mesh.users == 0:
            bpy.data.meshes.remove(mesh)
    relink_export_helpers(result.source_states)
    result.objects.clear()
    result.meshes.clear()
    result.source_states.clear()


GHOST_SHADOW_NAME = "GHOST_SHADOW"
GHOST_SHADOW_PLANE_NAME = "GHOST_SHADOW_PLANE"
# Pixels along the longer side of the top-down silhouette image.
GHOST_SHADOW_PLANE_PIXELS = 256
# Metres of soft edge on each side of the outline, and of clear border around it.
GHOST_SHADOW_PLANE_SOFTNESS = 0.1
GHOST_SHADOW_PLANE_BORDER = 0.3
# The plane's colour in Blender only (linear): the game multiplies the ground under the silhouette by
# each track's own shadow tint. This is roughly how the live shadow looks on Apex Park's asphalt.
GHOST_SHADOW_PLANE_PREVIEW_COLOR = (0.00665, 0.00961, 0.01197)
# The silhouette is drawn from a light copy of the ghost.
GHOST_SHADOW_PLANE_OUTLINE_RATIO = 0.02
# About the density of a hand-decimated car shadow mesh (the Veyra's casts from 37.7k triangles).
GHOST_SHADOW_RATIO = 0.1
GENERATED_GHOST_LOD_PROP = "vectorg_generated_ghost_lod"
# Generated planes carry one UV map, written as TEXCOORD_0.
GHOST_LOD_UV_NAME = "UVMap"


def validate_ghost_helper(settings, obj, label, errors):
    if obj.type != "MESH" or not obj.data.polygons:
        errors.append(f"Ghost {label} must be a mesh with faces")
    if not in_car_body(settings, obj):
        errors.append(f"Ghost {label} must be under Car Root, outside wheels and other moving nodes")
    if obj.children:
        errors.append(f"Ghost {label} must not have children")
    if obj not in set(bpy.context.scene.objects):
        errors.append(f"Ghost {label} must belong to the current scene")
    if lod_name_level(obj.name):
        errors.append(f"Ghost {label} must not be named as a LOD mesh")


def validate_ghost_scene(settings, errors, _warnings):
    shadow, plane = settings.ghost_shadow_object, settings.ghost_shadow_plane_object
    if shadow:
        validate_ghost_helper(settings, shadow, "shadow", errors)
    if plane:
        validate_ghost_helper(settings, plane, "shadow plane", errors)
    if shadow and plane and shadow == plane:
        errors.append("Ghost shadow and shadow plane must be different objects")
    others = {settings.shadow_object, settings.ambient_shadow_object}
    if any(obj and obj in others for obj in (shadow, plane)):
        errors.append("Ghost shadow and shadow plane must not be the car's shadow mesh or AO plane")
    if settings.lods_enabled and len(exported_lod_levels(settings)) > 1 and not (shadow and plane):
        errors.append("LODs need the ghost Shadow and Shadow Plane; use their refresh buttons")


class GhostLodBuild:
    """Datablocks made while generating LODs. Temporary ones are always removed; the results are kept
    only when generation finishes, so a failed or cancelled run leaves the scene as it was."""

    def __init__(self):
        self.temporary = []
        self.results = []
        self.restores = []
        self.succeeded = False

    def assign(self, owner, attribute, value):
        previous = getattr(owner, attribute)
        self.restores.append(lambda: setattr(owner, attribute, previous))
        setattr(owner, attribute, value)

    def finish(self):
        for restore in reversed(self.restores):
            try:
                restore()
            except ReferenceError:
                pass
        remove_datablocks(self.temporary if self.succeeded else self.temporary + self.results)
        self.temporary, self.results, self.restores = [], [], []


def remove_datablocks(datablocks):
    """Removes the objects, then the meshes, materials and images nothing uses any more."""
    collections = (
        (bpy.types.Object, bpy.data.objects),
        (bpy.types.Mesh, bpy.data.meshes),
        (bpy.types.Material, bpy.data.materials),
        (bpy.types.Image, bpy.data.images),
    )
    for kind, collection in collections:
        for datablock in datablocks:
            try:
                if isinstance(datablock, kind) and (kind is bpy.types.Object or datablock.users == 0):
                    collection.remove(datablock)
            except ReferenceError:
                pass


def decimate_ghost_lod(context, build, obj, ratio, keep=True):
    """Replaces obj's mesh with its Collapse-decimated version and returns the triangle count. The new mesh
    is a result to keep, or temporary when obj is."""
    modifier = obj.modifiers.new("VectorG Ghost LOD", "DECIMATE")
    modifier.decimate_type = "COLLAPSE"
    modifier.ratio = ratio
    depsgraph = context.evaluated_depsgraph_get()
    mesh = bpy.data.meshes.new_from_object(obj.evaluated_get(depsgraph), preserve_all_data_layers=True, depsgraph=depsgraph)
    (build.results if keep else build.temporary).append(mesh)
    obj.modifiers.remove(modifier)
    build.temporary.append(obj.data)
    obj.data = mesh
    # Collapsing small parts leaves zero-area faces behind.
    mesh.validate(clean_customdata=False)
    mesh.calc_loop_triangles()
    return len(mesh.loop_triangles)


def box_blur(values, radius, axis):
    """A box blur of the given radius in pixels along one axis, with zeros beyond the edges."""
    if radius < 1:
        return values
    width = 2 * radius + 1
    padded = np.pad(values, [(radius + 1, radius) if index == axis else (0, 0) for index in range(values.ndim)])
    totals = np.cumsum(padded, axis=axis)
    upper = np.take(totals, range(width, totals.shape[axis]), axis=axis)
    lower = np.take(totals, range(0, totals.shape[axis] - width), axis=axis)
    return (upper - lower) / width


def silhouette_alpha(mesh, pixels, softness, border):
    """The mesh seen from straight above, in its own XY plane, `pixels` across its longer side with `border`
    metres of margin: coverage per pixel blurred by `softness` metres on each side of the outline, the XY
    position of the image's first pixel corner and the metres per pixel."""
    mesh.calc_loop_triangles()
    points = np.empty(len(mesh.vertices) * 3, dtype=np.float64)
    mesh.vertices.foreach_get("co", points)
    points = points.reshape(-1, 3)[:, :2]
    triangles = np.empty(len(mesh.loop_triangles) * 3, dtype=np.int64)
    mesh.loop_triangles.foreach_get("vertices", triangles)
    triangles = triangles.reshape(-1, 3)
    low = points.min(axis=0) - border
    high = points.max(axis=0) + border
    pixel = float((high - low).max()) / pixels
    columns, rows = (int(math.ceil(value)) for value in (high - low) / pixel)
    covered = np.zeros((rows, columns), dtype=bool)
    corners = (points - low) / pixel
    for a, b, c in corners[triangles]:
        area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        if area == 0.0:
            continue
        x0, y0 = (max(int(math.floor(min(a[i], b[i], c[i]) - 0.5)), 0) for i in (0, 1))
        x1 = min(int(math.ceil(max(a[0], b[0], c[0]) - 0.5)), columns - 1)
        y1 = min(int(math.ceil(max(a[1], b[1], c[1]) - 0.5)), rows - 1)
        if x1 < x0 or y1 < y0:
            continue
        xs, ys = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
        sign = 1.0 if area > 0.0 else -1.0
        inside = np.ones(xs.shape, dtype=bool)
        for p, q in ((a, b), (b, c), (c, a)):
            inside &= sign * ((q[0] - p[0]) * (ys - p[1]) - (q[1] - p[1]) * (xs - p[0])) >= 0.0
        covered[y0:y1 + 1, x0:x1 + 1] |= inside
        # A triangle smaller than a pixel still darkens the pixel it sits in.
        centre = ((a + b + c) / 3.0).astype(int)
        if 0 <= centre[0] < columns and 0 <= centre[1] < rows:
            covered[centre[1], centre[0]] = True
    alpha = covered.astype(np.float32)
    # Three box blurs approximate a Gaussian penumbra of the given width.
    radius = max(int(round(softness / pixel / 3.0)), 1)
    for _pass in range(3):
        alpha = box_blur(box_blur(alpha, radius, 0), radius, 1)
    return np.clip(alpha, 0.0, 1.0), low, pixel


def lowest_point(mesh):
    """The lowest Z of mesh's vertices: where the car meets the floor, for a mesh of the whole car."""
    coordinates = np.empty(len(mesh.vertices) * 3, dtype=np.float64)
    mesh.vertices.foreach_get("co", coordinates)
    return float(coordinates.reshape(-1, 3)[:, 2].min())


def build_shadow_plane(build, collection, parent, mesh, floor, name, prop, resolution, color, preview_color):
    """A single-sided quad under `parent`, on the floor `floor` metres up its Z, covering mesh's top-down
    silhouette, with a packed PNG of `color` whose alpha is the silhouette blurred per `resolution` (pixels,
    softness, border), shown by a blended material. `preview_color`, when not None, multiplies the colour in
    Blender only. The object, material and image are marked with `prop` and named `name` plus "_new"."""
    alpha, low, pixel = silhouette_alpha(mesh, *resolution)
    rows, columns = alpha.shape
    image = bpy.data.images.new(f"{name}_silhouette_new", columns, rows, alpha=True)
    build.results.append(image)
    image[prop] = True
    pixels = np.empty((rows, columns, 4), dtype=np.float32)
    pixels[:, :, :3] = color
    pixels[:, :, 3] = alpha
    image.pixels.foreach_set(pixels.ravel())
    image.pack()

    material = bpy.data.materials.new(f"{name}_new")
    build.results.append(material)
    material[prop] = True
    material.use_nodes = True
    # Single-sided: a double-sided blended material is drawn twice in the game, darkening it twice.
    material.use_backface_culling = True
    if hasattr(material, "blend_method"):
        material.blend_method = "BLEND"
    if hasattr(material, "surface_render_method"):
        material.surface_render_method = "BLENDED"
    tree = material.node_tree
    principled = next(node for node in tree.nodes if node.type == "BSDF_PRINCIPLED")
    principled.inputs["Roughness"].default_value = 1.0
    specular = principled.inputs.get("Specular IOR Level") or principled.inputs.get("Specular")
    if specular:
        specular.default_value = 0.0
    texture = tree.nodes.new("ShaderNodeTexImage")
    texture.name = "Silhouette"
    texture.image = image
    if preview_color is None:
        tree.links.new(texture.outputs["Color"], principled.inputs["Base Color"])
    else:
        preview = tree.nodes.new("ShaderNodeMix")
        preview.data_type = "RGBA"
        preview.blend_type = "MULTIPLY"
        # The mix node has a socket per data type under each name; pick the colour ones.
        sockets = {socket.identifier: socket for socket in list(preview.inputs) + list(preview.outputs)}
        sockets["Factor_Float"].default_value = 1.0
        sockets["B_Color"].default_value = (*preview_color, 1.0)
        tree.links.new(texture.outputs["Color"], sockets["A_Color"])
        tree.links.new(sockets["Result_Color"], principled.inputs["Base Color"])
    tree.links.new(texture.outputs["Alpha"], principled.inputs["Alpha"])

    high = low + np.array((columns, rows)) * pixel
    quad = bpy.data.meshes.new(f"{name}_new")
    build.results.append(quad)
    quad.from_pydata(
        [(low[0], low[1], 0.0), (high[0], low[1], 0.0), (high[0], high[1], 0.0), (low[0], high[1], 0.0)],
        [], [(0, 1, 2, 3)],
    )
    layer = quad.uv_layers.new(name=GHOST_LOD_UV_NAME)
    for loop, uv in zip(quad.loops, ((0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0))):
        layer.data[loop.index].uv = uv
    quad.materials.append(material)
    quad.update()

    plane = bpy.data.objects.new(f"{name}_new", quad)
    collection.objects.link(plane)
    build.results.append(plane)
    plane[prop] = True
    plane.parent = parent
    plane.matrix_parent_inverse.identity()
    plane.matrix_basis.identity()
    plane.location.z = floor
    return plane


def previous_generated(nodes, prop):
    """Datablocks an earlier refresh generated under these nodes, marked with `prop`: the objects, their
    meshes, and the materials and images those use. Shared ones are only removed once nothing uses them."""
    datablocks = []
    for node in nodes:
        for obj in hierarchy_objects(node):
            if not obj.get(prop):
                continue
            datablocks.append(obj)
            if obj.data is None:
                continue
            datablocks.append(obj.data)
            for material in obj.data.materials:
                if not material or not material.get(prop):
                    continue
                datablocks.append(material)
                datablocks.extend(
                    node.image for node in material.node_tree.nodes
                    if node.type == "TEX_IMAGE" and node.image and node.image.get(prop)
                )
    return list(dict.fromkeys(datablocks))


def strip_mesh_surface(mesh):
    """Leaves only geometry: no materials, UV maps or color attributes."""
    mesh.materials.clear()
    while mesh.uv_layers:
        mesh.uv_layers.remove(mesh.uv_layers[0])
    while mesh.color_attributes:
        mesh.color_attributes.remove(mesh.color_attributes[0])


def car_root_child(context, build, collection, root, meshes, name):
    """meshes, in Car Root's space, joined into one new object under Car Root."""
    obj = join_meshes(context, meshes, collection, f"{name}_new", root)
    build.results.append(obj)
    obj.parent = root
    obj.matrix_parent_inverse.identity()
    obj.matrix_basis.identity()
    return obj


GHOST_SHADOW_TARGETS = (
    ("SHADOW", "Shadow", "Join the ghost default LOD's meshes, without the wheels, into the ghost shadow mesh at "
     f"{round(GHOST_SHADOW_RATIO * 100)}% of their triangles"),
    ("SHADOW_PLANE", "Shadow Plane", "Bake the ghost default LOD's top-down silhouette, wheels included, into the "
     "shadow plane's texture"),
)


def iter_generate_ghost_shadow(context, settings, build, target):
    """Rebuilds the ghost's shadow mesh or shadow plane under Car Root from the meshes the game shows at the
    ghost default LOD, yielding (fraction, message) between steps, and replaces what an earlier refresh made.
    Results are hidden in the viewport.

    SHADOW: those meshes without the wheels, as one material-less mesh at GHOST_SHADOW_RATIO, which casts
    the ghost's shadow while it shows its default level.
    SHADOW_PLANE: a flat quad textured with their top-down silhouette, wheels included, which the game lays
    on the ground in place of the shadow at coarser levels."""
    root = settings.car_root_object
    if not root:
        raise ValueError("Set Car Root first")
    if context.mode != "OBJECT":
        raise ValueError("Switch to Object Mode to refresh the ghost shadow")
    position = ghost_lod_position(settings)
    if position is None:
        raise ValueError(f"Ghost Default LOD{settings.ghost_lod} is not exported; pick an exported level")
    sources = shadow_source_objects(context, settings, wheels=target == "SHADOW_PLANE", lod_position=position)
    if not sources:
        raise ValueError("The ghost default LOD has no meshes to build from")
    field = {"SHADOW": "ghost_shadow_object", "SHADOW_PLANE": "ghost_shadow_plane_object"}[target]
    name = {"SHADOW": GHOST_SHADOW_NAME, "SHADOW_PLANE": GHOST_SHADOW_PLANE_NAME}[target]
    previous = previous_generated([getattr(settings, field)], GENERATED_GHOST_LOD_PROP)
    parent = refresh_parent(settings, getattr(settings, field))
    existing = bpy.data.objects.get(name)
    if existing and existing not in set(previous):
        raise ValueError(f"Object name {name} is reserved for the generated ghost shadow; rename that object")

    depsgraph = context.evaluated_depsgraph_get()
    view_layer = context.view_layer
    collection = root.users_collection[0] if root.users_collection else context.scene.collection
    meshes = []
    for index, obj in enumerate(sources):
        yield 0.6 * index / len(sources), f"Copying {obj.name}..."
        mesh = evaluated_mesh_copy(obj, root, depsgraph)
        build.temporary.append(mesh)
        strip_mesh_surface(mesh)
        meshes.append(mesh)
    renames = []
    if target == "SHADOW":
        yield 0.7, f"Building {GHOST_SHADOW_NAME}..."
        result = car_root_child(context, build, collection, root, meshes, GHOST_SHADOW_NAME)
        result.display_type = "WIRE"
        triangles = decimate_ghost_lod(context, build, result, GHOST_SHADOW_RATIO)
        renames.append((result, GHOST_SHADOW_NAME))
        summary = f"{triangles} triangles"
    else:
        yield 0.7, "Simplifying the ghost for its silhouette..."
        outline = join_meshes(context, meshes, collection, f"{GHOST_SHADOW_PLANE_NAME}_outline", root)
        build.temporary.append(outline)
        floor = lowest_point(outline.data)
        decimate_ghost_lod(context, build, outline, GHOST_SHADOW_PLANE_OUTLINE_RATIO, keep=False)
        yield 0.85, f"Building {GHOST_SHADOW_PLANE_NAME}..."
        result = build_shadow_plane(
            build, collection, root, outline.data, floor, GHOST_SHADOW_PLANE_NAME, GENERATED_GHOST_LOD_PROP,
            (GHOST_SHADOW_PLANE_PIXELS, GHOST_SHADOW_PLANE_SOFTNESS, GHOST_SHADOW_PLANE_BORDER),
            (1.0, 1.0, 1.0), GHOST_SHADOW_PLANE_PREVIEW_COLOR,
        )
        renames.append((result, GHOST_SHADOW_PLANE_NAME))
        renames.append((result.active_material, GHOST_SHADOW_PLANE_NAME))
        renames.append((result.active_material.node_tree.nodes["Silhouette"].image, f"{GHOST_SHADOW_PLANE_NAME}_silhouette"))
        summary = f"from {len(sources)} meshes"

    # Done: the result replaces what an earlier refresh made and takes its name.
    remove_datablocks(previous)
    # Objects linked without an operator only show in the view layer, for hiding, after an update.
    view_layer.update()
    if parent != root:
        keep_parent(result, parent)
    for datablock, final_name in renames:
        datablock.name = final_name
        if isinstance(datablock, bpy.types.Object):
            datablock[GENERATED_GHOST_LOD_PROP] = True
            if datablock.data:
                datablock.data.name = final_name
            if datablock.name in view_layer.objects:
                datablock.hide_set(True)
        if datablock.name != final_name:
            raise RuntimeError(f"Generated ghost {final_name} could not take its name")
    setattr(settings, field, result)
    build.succeeded = True
    label = next(label for key, label, _description in GHOST_SHADOW_TARGETS if key == target)
    yield 1.0, f"Ghost {label} refreshed from LOD{settings.ghost_lod if settings.lods_enabled else 0}: {summary}"


def iter_generate_ambient_shadow(context, settings, build):
    """Rebuilds the ambient shadow plane under Car Root, yielding (fraction, message) between steps, and
    replaces what an earlier refresh made: a flat quad at the car's lowest point, the tyres' contact,
    textured with the whole car's top-down outline, wheels included, blurred by AMBIENT_SHADOW_SOFTNESS.
    The PNG is black with the outline as alpha; the game keeps the plane on the ground under the car."""
    root = settings.car_root_object
    if not root:
        raise ValueError("Set Car Root first")
    if context.mode != "OBJECT":
        raise ValueError("Switch to Object Mode to refresh the ambient shadow")
    sources = shadow_source_objects(context, settings, wheels=True)
    if not sources:
        raise ValueError("No car meshes found under the car root")
    previous = previous_generated([settings.ambient_shadow_object], GENERATED_AMBIENT_SHADOW_PROP)
    parent = refresh_parent(settings, settings.ambient_shadow_object)
    existing = bpy.data.objects.get(AMBIENT_SHADOW_NAME)
    if existing and existing not in set(previous):
        raise ValueError(f"Object name {AMBIENT_SHADOW_NAME} is reserved for the generated ambient shadow; rename that object")

    depsgraph = context.evaluated_depsgraph_get()
    view_layer = context.view_layer
    collection = root.users_collection[0] if root.users_collection else context.scene.collection
    selected = list(context.selected_objects)
    active = view_layer.objects.active

    def restore_selection():
        for obj in view_layer.objects:
            obj.select_set(obj in selected)
        view_layer.objects.active = active if active and active.name in view_layer.objects else None

    build.restores.append(restore_selection)
    meshes = []
    for index, obj in enumerate(sources):
        yield 0.6 * index / len(sources), f"Copying {obj.name}..."
        mesh = evaluated_mesh_copy(obj, root, depsgraph)
        build.temporary.append(mesh)
        strip_mesh_surface(mesh)
        meshes.append(mesh)
    yield 0.7, "Simplifying the car for its outline..."
    outline = join_meshes(context, meshes, collection, f"{AMBIENT_SHADOW_NAME}_source", root)
    build.temporary.append(outline)
    # The game reads the drop from Car Root to the ground at rest from the plane's height.
    ground = lowest_point(outline.data)
    decimate_ghost_lod(context, build, outline, AMBIENT_SHADOW_OUTLINE_RATIO, keep=False)
    yield 0.85, f"Building {AMBIENT_SHADOW_NAME}..."
    plane = build_shadow_plane(
        build, collection, root, outline.data, ground, AMBIENT_SHADOW_NAME, GENERATED_AMBIENT_SHADOW_PROP,
        (AMBIENT_SHADOW_PIXELS, AMBIENT_SHADOW_SOFTNESS, AMBIENT_SHADOW_BORDER), (0.0, 0.0, 0.0), None,
    )
    image = plane.active_material.node_tree.nodes["Silhouette"].image

    # Done: the result replaces what an earlier refresh made and takes its names.
    remove_datablocks(previous)
    # Objects linked without an operator only show in the view layer, for hiding, after an update.
    view_layer.update()
    if parent != root:
        keep_parent(plane, parent)
    for datablock, name in ((plane, AMBIENT_SHADOW_NAME), (plane.data, AMBIENT_SHADOW_NAME),
                            (plane.active_material, AMBIENT_SHADOW_NAME), (image, f"{AMBIENT_SHADOW_NAME}_outline")):
        datablock.name = name
        if datablock.name != name:
            raise RuntimeError(f"Generated ambient shadow {name} could not take its name")
    if plane.name in view_layer.objects:
        plane.hide_set(True)
    settings.ambient_shadow_object = plane
    build.succeeded = True
    yield 1.0, f"Ambient shadow refreshed: {image.size[0]} x {image.size[1]} px outline, {ground:.3f} m below Car Root"


def armature_object_poll(_settings, obj):
    return obj.type == "ARMATURE"


def armature_attachment_object(settings, role):
    if role not in ARMATURE_ATTACHMENT_ROLES:
        raise ValueError(f"Unknown armature attachment: {role}")
    assignment = ARMATURE_ATTACHMENT_ROLES[role]
    if assignment is None:
        obj = settings.car_root_object
    else:
        group, key, prop = assignment
        wheel = next((wheel for wheel in settings.wheels if (wheel.group, wheel.key) == (group, key)), None)
        obj = getattr(wheel, prop) if wheel else None
    if not obj or obj not in car_export_objects(settings) or not is_object_in_tree(settings.car_root_object, obj):
        raise ValueError(f"Armature attachment {role} requires an exported car object assignment")
    return obj


def armature_attachment_offset(obj, world_position):
    try:
        position = obj.matrix_world.inverted() @ world_position
    except ValueError as error:
        raise ValueError(f"Armature attachment {obj.name} has a singular transform") from error
    # Position conversion matches GLB's coordinate basis, not the axis-selector labels.
    return blender_position_to_game(position)


def parse_armature_config(value):
    if value is None:
        return None
    if not isinstance(value, dict) or set(value) != {"obj", "joints"}:
        raise ValueError("Manifest armature must contain obj and joints; recreate old wheel mappings with Add Joint")
    name = value.get("obj")
    if not isinstance(name, str) or not name.strip():
        raise ValueError("Manifest armature.obj must be a non-empty string")
    joints = value["joints"]
    if not isinstance(joints, list) or not joints:
        raise ValueError("Armature requires at least one joint mapping")
    result = {"obj": name, "joints": []}
    used_bones = set()
    for index, mapping in enumerate(joints):
        path = f"armature.joints[{index}]"
        if not isinstance(mapping, dict) or set(mapping) != {"bone", "base", "tip", "stretch", "tipOffset"}:
            raise ValueError(f"Manifest {path} must contain bone, base, tip, stretch and tipOffset")
        bone = mapping["bone"]
        if not isinstance(bone, str) or not bone.strip():
            raise ValueError(f"Manifest {path}.bone must be a non-empty string")
        if bone in used_bones:
            raise ValueError(f"Armature bone is assigned more than once: {bone}")
        used_bones.add(bone)
        for field in ("base", "tip"):
            role = mapping[field]
            if field == "tip" and role is None:
                continue
            if not isinstance(role, str) or role not in ARMATURE_ATTACHMENT_ROLES:
                raise ValueError(f"Manifest {path}.{field} must select an attachment role")
        if not isinstance(mapping["stretch"], bool):
            raise ValueError(f"Manifest {path}.stretch must be a boolean")
        if mapping["tip"] is None and (mapping["stretch"] or mapping["tipOffset"] is not None):
            raise ValueError(f"Manifest {path} without a tip must have stretch false and tipOffset null")
        if mapping["tip"] is not None:
            vector = mapping["tipOffset"]
            if (not isinstance(vector, list) or len(vector) != 3
                    or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in vector)):
                raise ValueError(f"Manifest {path}.tipOffset must be a finite three-component position")
        result["joints"].append({**mapping, "tipOffset": list(mapping["tipOffset"]) if mapping["tip"] is not None else None})
    return result


def build_armature_config(settings):
    if not settings.armature_enabled:
        return None
    rig = settings.armature_object
    if not rig or rig.type != "ARMATURE":
        raise ValueError("Armature object is required and must be an Armature")
    joints = []
    for mapping in settings.armature_joints:
        bone = rig.data.bones.get(mapping.bone)
        if bone is None:
            raise ValueError(f"Joint bone is missing from {rig.name}: {mapping.bone or '(unassigned)'}")
        if bone.use_connect:
            raise ValueError(f"Joint bone {bone.name} must have Connected disabled so it can translate")
        # Bone rest coordinates are independent of pose-mode animation and constraints.
        head = rig.matrix_world @ bone.head_local
        tail = rig.matrix_world @ bone.tail_local
        length = (tail - head).length
        if not math.isfinite(length) or length <= 1e-6:
            raise ValueError(f"Joint bone {bone.name} must have a non-zero finite rest length")
        base = armature_attachment_object(settings, mapping.base_attachment)
        # Validate the base transform; its bone-relative offset is derived from GLB rest transforms at runtime.
        armature_attachment_offset(base, head)
        tip_role = mapping.tip_attachment if mapping.tip_attachment != "none" else None
        tip = armature_attachment_object(settings, tip_role) if tip_role else None
        joints.append({
            "bone": bone.name, "base": mapping.base_attachment, "tip": tip_role,
            "stretch": bool(mapping.stretch) if tip else False,
            "tipOffset": armature_attachment_offset(tip, tail) if tip else None,
        })
    return parse_armature_config({"obj": object_config_name(rig), "joints": joints})


def import_armature_config(settings, config):
    settings.armature_enabled = config is not None
    # Disabling retains authoring selections; importing an enabled mapping replaces them.
    if config is None:
        return
    set_object_pointer(settings, "armature_object", config["obj"])
    settings.armature_joints.clear()
    for mapping in config["joints"]:
        joint = settings.armature_joints.add()
        joint.bone = mapping["bone"]
        joint.base_attachment = mapping["base"]
        joint.tip_attachment = mapping["tip"] or "none"
        joint.stretch = mapping["stretch"]


def validate_armature_scene(settings, errors, warnings):
    if not settings.armature_enabled:
        return
    rig = settings.armature_object
    if not rig or rig.type != "ARMATURE":
        errors.append("Armature object is required and must be an Armature")
        return
    exported_objects = set(car_export_objects(settings))
    if rig not in exported_objects or rig == settings.car_root_object or not is_object_in_tree(settings.car_root_object, rig):
        errors.append("Armature must be inside the exported car hierarchy below Car Root")
    # Sources and rig must not drive each other through object/bone parenting.
    for wheel in settings.wheels:
        for _role, prop in WHEEL_NODE_ROLES:
            obj = getattr(wheel, prop)
            if obj and (is_object_in_tree(obj, rig) or is_object_in_tree(rig, obj)):
                errors.append("Armature and normal wheel objects must use independent hierarchies")
                break
    try:
        build_armature_config(settings)
    except ValueError as error:
        errors.append(str(error))
        return


def gltf_armature_export_options(settings):
    if not settings.armature_enabled:
        return {}
    return {
        "export_skins": True,
        "export_rest_position_armature": True,
        "export_def_bones": False,
        "export_armature_object_remove": False,
        "export_hierarchy_flatten_bones": False,
        "export_hierarchy_flatten_objs": False,
        # Runtime wheel poses drive this rig; do not export Blender actions/drivers.
        "export_animations": False,
    }


def build_ghost_config(settings):
    shadow, plane = settings.ghost_shadow_object, settings.ghost_shadow_plane_object
    if not shadow and not plane:
        return None
    return {
        "shadow": {"obj": object_config_name(shadow)} if shadow else None,
        "shadowPlane": {"obj": object_config_name(plane)} if plane else None,
    }


def build_lods_config(settings, object_names=None):
    """The exported levels, finest first, with the share of the screen height above which each shows, the
    ghost default level's position among them, and the level positions every exported LOD mesh shows at,
    by the node name it exports under. object_names maps the exported names to (first, last); by default
    every exported LOD mesh exports under its own name."""
    if not settings.lods_enabled:
        return None
    levels = exported_lod_levels(settings)
    if object_names is None:
        object_names = {obj.name: span for obj, span in lod_object_ranges(settings).items()}
    return {
        "levels": [
            {"level": level, "screenHeight": lod_level_row(settings, level).screen_height / 100.0}
            for level in levels
        ],
        "ghost": ghost_lod_position(settings),
        "objects": {name: [first, last] for name, (first, last) in sorted(object_names.items())},
    }


def parse_ghost_config(value):
    if value is None:
        return None
    if not isinstance(value, dict):
        raise ValueError("Manifest ghost must be an object or null")
    result = {}
    for key in ("shadow", "shadowPlane"):
        record = value.get(key)
        if record is None:
            result[key] = None
            continue
        name = record.get("obj") if isinstance(record, dict) else None
        if not isinstance(name, str) or not name.strip():
            raise ValueError(f"Manifest ghost.{key}.obj must be a non-empty string")
        result[key] = {"obj": name}
    if result["shadow"] and result["shadowPlane"] and result["shadow"]["obj"] == result["shadowPlane"]["obj"]:
        raise ValueError("Manifest ghost.shadow and ghost.shadowPlane must be different nodes")
    return result


def parse_lods_config(value):
    if value is None:
        return None
    if not isinstance(value, dict):
        raise ValueError("Manifest lods must be an object or null")
    levels = value.get("levels")
    if not isinstance(levels, list) or not levels:
        raise ValueError("Manifest lods.levels must be a non-empty list")
    parsed = []
    for index, level in enumerate(levels):
        number = level.get("level") if isinstance(level, dict) else None
        height = level.get("screenHeight") if isinstance(level, dict) else None
        if not isinstance(number, int) or isinstance(number, bool) or number < 0:
            raise ValueError(f"Manifest lods.levels[{index}].level must be a non-negative integer")
        if not isinstance(height, (int, float)) or isinstance(height, bool) or not 0.0 < height <= 1.0:
            raise ValueError(f"Manifest lods.levels[{index}].screenHeight must be above 0 and at most 1")
        parsed.append({"level": number, "screenHeight": float(height)})
    if parsed[0]["level"] != 0:
        raise ValueError("Manifest lods.levels must start with LOD0")
    for finer, coarser in zip(parsed, parsed[1:]):
        if coarser["level"] <= finer["level"] or coarser["screenHeight"] >= finer["screenHeight"]:
            raise ValueError("Manifest lods.levels must rise in level and fall in screenHeight")
    ghost = value.get("ghost")
    if not isinstance(ghost, int) or isinstance(ghost, bool) or not 0 <= ghost < len(parsed):
        raise ValueError("Manifest lods.ghost must be the position of an exported level")
    objects = value.get("objects")
    if not isinstance(objects, dict):
        raise ValueError("Manifest lods.objects must be an object")
    for name, span in objects.items():
        if (not isinstance(span, list) or len(span) != 2 or not all(isinstance(v, int) and not isinstance(v, bool) for v in span)
                or not 0 <= span[0] <= span[1] < len(parsed)):
            raise ValueError(f"Manifest lods.objects.{name} must be [first, last] level positions")
    return {"levels": parsed, "ghost": ghost}


def import_ghost_config(settings, config):
    set_object_pointer(settings, "ghost_shadow_object", config["shadow"]["obj"] if config and config["shadow"] else None)
    set_object_pointer(settings, "ghost_shadow_plane_object",
                       config["shadowPlane"]["obj"] if config and config["shadowPlane"] else None)


def import_lods_config(settings, config):
    """Restores the level rows from the manifest: exported levels with their screen heights. Levels the
    manifest leaves out are unticked, as they did not export."""
    settings.lods_enabled = config is not None
    if config is None:
        return
    exported = {level["level"]: level["screenHeight"] for level in config["levels"]}
    for row in settings.lod_levels:
        row.export = row.level in exported
    for level, height in exported.items():
        row = lod_level_row(settings, level) or settings.lod_levels.add()
        row.level = level
        row.export = True
        row.screen_height = height * 100.0
    settings.ghost_lod = config["levels"][config["ghost"]]["level"]


def sync_lod_level_rows(settings):
    """Adds a row for every level found that has none yet, ticked and without a screen height. Rows of
    levels no longer found are kept, so their settings return with the meshes."""
    for level in car_lod_meshes(settings):
        if lod_level_row(settings, level) is None:
            row = settings.lod_levels.add()
            row.level = level
            row.export = True
            row.screen_height = 0.0


def validate_lods_scene(settings, errors, warnings):
    found = car_lod_meshes(settings)
    if settings.lods_enabled and not found:
        errors.append("LODs is on but no mesh under Car Root is named <part>_LOD<n>")
        return
    if found and 0 not in found:
        errors.append("LOD meshes need a LOD0 level")
    for level, objects in found.items():
        for obj in objects:
            if obj.children:
                errors.append(f"LOD mesh {obj.name} must not have children")
            if obj in car_reference_objects(settings):
                errors.append(f"LOD mesh {obj.name} must not also be a wheel, camera or other car reference")
    if not settings.lods_enabled:
        return
    levels = exported_lod_levels(settings, found)
    previous = None
    for level in levels:
        row = lod_level_row(settings, level)
        height = row.screen_height if row else 0.0
        if height <= 0.0:
            errors.append(f"LOD{level} needs a Screen Size value")
        elif previous is not None and height >= previous[1]:
            errors.append(f"LOD{level} needs a smaller Screen Size than LOD{previous[0]}")
        if height > 0.0:
            previous = (level, height)
    if ghost_lod_position(settings) is None:
        errors.append(f"Ghost Default LOD{settings.ghost_lod} is not an exported level")


def objects_with_unapplied_scale(root_obj):
    return [
        obj
        for obj in hierarchy_objects(root_obj)
        if any(abs(component - 1.0) > 1e-6 for component in obj.scale)
    ]


def apply_car_hierarchy_scales(context, root_obj):
    objects = hierarchy_objects(root_obj)
    if not objects_with_unapplied_scale(root_obj):
        return

    unavailable = [obj.name for obj in objects if obj.name not in context.view_layer.objects]
    if unavailable:
        raise RuntimeError(
            "Cannot apply scale because car hierarchy objects are excluded from the active view layer: "
            + ", ".join(unavailable)
        )

    previous_active = context.view_layer.objects.active
    previous_mode = previous_active.mode if previous_active else "OBJECT"
    try:
        if previous_active and previous_mode != "OBJECT":
            bpy.ops.object.mode_set(mode="OBJECT")
        with context.temp_override(
            object=root_obj,
            active_object=root_obj,
            selected_objects=objects,
            selected_editable_objects=objects,
        ):
            result = bpy.ops.object.transform_apply(
                location=False,
                rotation=False,
                scale=True,
                isolate_users=True,
            )
        if "FINISHED" not in result:
            raise RuntimeError("Blender could not apply scale to the car hierarchy")
    finally:
        context.view_layer.objects.active = previous_active
        if previous_active and previous_mode != "OBJECT":
            with context.temp_override(
                object=previous_active,
                active_object=previous_active,
            ):
                bpy.ops.object.mode_set(mode=previous_mode)

    unscaled = [
        obj.name
        for obj in objects
        if any(abs(component - 1.0) > 1e-6 for component in obj.scale)
    ]
    if unscaled:
        raise RuntimeError("Scale was not applied to car hierarchy objects: " + ", ".join(unscaled))


def suspension_arm_motion_ratio(mount_distance, arm_length, length):
    """Spring-length change per metre of joint travel on an arm, or None when unreachable.

    Mirrors the game engine: with the pivot-to-mount distance `a` and arm length `r`,
    the spring length `L` fixes the arm angle through L^2 = a^2 + r^2 - 2ar cos(phi).
    """
    if length <= 0:
        return None
    cosine = (mount_distance ** 2 + arm_length ** 2 - length ** 2) / (2 * mount_distance * arm_length)
    if not -1.0 < cosine < 1.0:
        return None
    return mount_distance * math.sqrt(1.0 - cosine * cosine) / length


def validate_object_in_car_tree(errors, car_obj, label, obj):
    if not car_obj:
        return
    if obj and obj != car_obj and not is_object_in_tree(car_obj, obj):
        errors.append(f"{label} must be inside car root hierarchy")


def camera_object_poll(_self, obj):
    return obj.type == "CAMERA"


def camera_fov(settings, prefix):
    camera_obj = getattr(settings, f"{prefix}_camera_object")
    if camera_obj and camera_obj.type == "CAMERA" and camera_obj.data:
        camera = camera_obj.data
        render = bpy.context.scene.render
        render_width = render.resolution_x * render.pixel_aspect_x
        render_height = render.resolution_y * render.pixel_aspect_y
        aspect_ratio = render_width / render_height
        vertical_fit = camera.sensor_fit == "VERTICAL" or (
            camera.sensor_fit == "AUTO" and aspect_ratio < 1.0
        )
        vertical_angle = camera.angle if vertical_fit else 2.0 * math.atan(
            math.tan(camera.angle * 0.5) / aspect_ratio
        )
        return math.degrees(vertical_angle)
    return getattr(settings, f"{prefix}_fov")


def camera_target_name(camera_obj):
    return f"{camera_obj.name}_target"


def camera_target_child(camera_obj):
    if not camera_obj:
        return None
    target_name = camera_target_name(camera_obj)
    for child in camera_obj.children:
        if child.type == "EMPTY" and child.name == target_name:
            return child
    return None


def position_camera_target(settings, prefix, target_obj):
    distance = getattr(settings, f"{prefix}_target_distance")
    target_obj.location = (0.0, 0.0, -distance)
    target_obj.rotation_euler = (0.0, 0.0, 0.0)
    target_obj.scale = (1.0, 1.0, 1.0)


def create_camera_target_on_selection(settings, prefix):
    camera_obj = getattr(settings, f"{prefix}_camera_object")
    if not camera_obj or camera_obj.type != "CAMERA":
        return

    target_obj = camera_target_child(camera_obj)
    if target_obj is None:
        target_obj = bpy.data.objects.new(camera_target_name(camera_obj), None)
        target_obj.empty_display_type = "PLAIN_AXES"
        target_obj.empty_display_size = 0.25
        link_collection = camera_obj.users_collection[0] if camera_obj.users_collection else bpy.context.scene.collection
        link_collection.objects.link(target_obj)
        target_obj.parent = camera_obj
        target_obj.matrix_parent_inverse.identity()

    position_camera_target(settings, prefix, target_obj)


def update_existing_camera_target(settings, prefix):
    camera_obj = getattr(settings, f"{prefix}_camera_object")
    target_obj = camera_target_child(camera_obj)
    if target_obj:
        position_camera_target(settings, prefix, target_obj)


def update_chase_camera_object(settings, _context):
    create_camera_target_on_selection(settings, "chase")


def update_cockpit_camera_object(settings, _context):
    create_camera_target_on_selection(settings, "cockpit")


def update_hood_camera_object(settings, _context):
    create_camera_target_on_selection(settings, "hood")


def update_roof_camera_object(settings, _context):
    create_camera_target_on_selection(settings, "roof")


def update_chase_target_distance(settings, _context):
    update_existing_camera_target(settings, "chase")


def update_cockpit_target_distance(settings, _context):
    update_existing_camera_target(settings, "cockpit")


def update_hood_target_distance(settings, _context):
    update_existing_camera_target(settings, "hood")


def update_roof_target_distance(settings, _context):
    update_existing_camera_target(settings, "roof")


def update_driver_assist_max_levels(settings, _context):
    for preset in settings.presets:
        preset.abs_level = min(preset.abs_level, settings.abs_max_level)
        preset.esc_level = min(preset.esc_level, settings.esc_max_level)
        preset.traction_control_level = min(
            preset.traction_control_level,
            settings.traction_control_max_level,
        )


def ensure_camera_targets(settings):
    for prefix in CAMERA_PREFIXES:
        create_camera_target_on_selection(settings, prefix)


def guide_objects():
    return [
        obj
        for obj in bpy.data.objects
        if obj.get(GUIDE_PROP) or obj.name.startswith(GUIDE_PREFIX)
    ]


def downforce_helper_objects():
    return [obj for obj in bpy.data.objects if obj.get(DOWNFORCE_HELPER_PROP)]


def remove_size_guide():
    for obj in guide_objects():
        data = obj.data
        bpy.data.objects.remove(obj, do_unlink=True)
        if data and data.users == 0:
            if isinstance(data, bpy.types.Curve):
                bpy.data.curves.remove(data)
            elif isinstance(data, bpy.types.Mesh):
                bpy.data.meshes.remove(data)


def guide_material(name, color):
    material = bpy.data.materials.get(name)
    if material is None:
        material = bpy.data.materials.new(name)
    material.diffuse_color = color
    return material


def create_guide_curve(name, splines, material, bevel_depth=0.015):
    curve = bpy.data.curves.new(name, "CURVE")
    curve.dimensions = "3D"
    curve.resolution_u = 1
    curve.bevel_depth = bevel_depth
    curve.bevel_resolution = 2
    for points in splines:
        spline = curve.splines.new("POLY")
        spline.points.add(len(points) - 1)
        for point, co in zip(spline.points, points):
            point.co = (co[0], co[1], co[2], 1.0)

    obj = bpy.data.objects.new(name, curve)
    obj[GUIDE_PROP] = True
    obj.show_in_front = True
    obj.hide_render = True
    obj.data.materials.append(material)
    bpy.context.scene.collection.objects.link(obj)
    return obj


def create_size_guide(settings):
    remove_size_guide()
    line_material = guide_material(f"{GUIDE_PREFIX}Lines", (0.0, 0.85, 1.0, 1.0))

    length = settings.guide_length
    width = settings.guide_width
    wheelbase = settings.guide_wheelbase
    track_width = settings.guide_track_width
    z = 0.02
    half_l = length * 0.5
    half_w = width * 0.5
    front_y = -half_l
    rear_y = half_l
    front_axle_y = -wheelbase * 0.5
    rear_axle_y = wheelbase * 0.5
    half_track = track_width * 0.5
    wheel_size = 0.35

    splines = [
        [(-half_w, front_y, z), (half_w, front_y, z), (half_w, rear_y, z), (-half_w, rear_y, z), (-half_w, front_y, z)],
        [(0.0, front_y - 0.45, z), (-0.35, front_y, z), (0.35, front_y, z), (0.0, front_y - 0.45, z)],
        [(0.0, front_y, z), (0.0, rear_y, z)],
    ]

    for _name, x, y in (
        ("Wheel_FL", half_track, front_axle_y),
        ("Wheel_FR", -half_track, front_axle_y),
        ("Wheel_RL", half_track, rear_axle_y),
        ("Wheel_RR", -half_track, rear_axle_y),
    ):
        half = wheel_size * 0.5
        splines.append([
            (x - half, y - half, z),
            (x + half, y - half, z),
            (x + half, y + half, z),
            (x - half, y + half, z),
            (x - half, y - half, z),
        ])

    create_guide_curve(
        f"{GUIDE_PREFIX}SizeGuide",
        splines,
        line_material,
    )


def with_helpers_unlinked(callback, excluded_objects=()):
    helpers = list(dict.fromkeys(guide_objects() + downforce_helper_objects() + light_helper_objects() + list(excluded_objects)))
    states = [(obj, list(obj.users_collection)) for obj in helpers]
    try:
        for obj, collections in states:
            for collection in collections:
                collection.objects.unlink(obj)
        return callback()
    finally:
        for obj, collections in states:
            if obj.name not in bpy.data.objects:
                continue
            for collection in collections:
                if obj.name not in collection.objects.keys():
                    collection.objects.link(obj)


class ExportExclusion:
    """An object's collections, parent link and eye, held while it is kept out of an export. Unlinking
    drops the object's place in the view layer, which holds the eye, so relinking sets it again."""

    def __init__(self, obj):
        self.obj = obj
        self.collections = list(obj.users_collection)
        view_layer = bpy.context.view_layer
        self.hidden = obj.hide_get(view_layer=view_layer) if obj.name in view_layer.objects else None
        self.parent = obj.parent
        self.parent_type = obj.parent_type
        self.parent_bone = obj.parent_bone
        self.matrix_parent_inverse = obj.matrix_parent_inverse.copy()


def export_exclusions(objects):
    return [ExportExclusion(obj) for obj in dict.fromkeys(objects)]


def export_helper_states(excluded_objects=()):
    return export_exclusions(guide_objects() + downforce_helper_objects() + light_helper_objects() + list(excluded_objects))


def unlink_export_helpers(states):
    """Unlinks the objects from every collection and from their parent: Blender's glTF exporter
    follows parent-to-child links, so a child left on an exported parent would still export."""
    for state in states:
        obj = state.obj
        for collection in state.collections:
            if obj.name in collection.objects.keys():
                collection.objects.unlink(obj)
        if obj.parent:
            obj.parent = None


def relink_export_helpers(states):
    view_layer = bpy.context.view_layer
    for state in states:
        obj = state.obj
        if obj.name not in bpy.data.objects:
            continue
        for collection in state.collections:
            if obj.name not in collection.objects.keys():
                collection.objects.link(obj)
        if state.parent and state.parent.name in bpy.data.objects:
            obj.parent = state.parent
            obj.parent_type = state.parent_type
            obj.parent_bone = state.parent_bone
            obj.matrix_parent_inverse = state.matrix_parent_inverse
    # The view layer lists relinked objects only after an update; set their eyes after it.
    view_layer.update()
    for state in states:
        obj = state.obj
        if state.hidden is not None and obj.name in bpy.data.objects and obj.name in view_layer.objects:
            obj.hide_set(state.hidden, view_layer=view_layer)


def node_trees(root_tree):
    trees = []
    seen = set()
    pending = [root_tree] if root_tree else []
    while pending:
        tree = pending.pop()
        if tree in seen:
            continue
        seen.add(tree)
        trees.append(tree)
        for node in tree.nodes:
            if node.bl_idname == "ShaderNodeGroup" and node.node_tree:
                pending.append(node.node_tree)
    return trees


def material_texture_nodes(material):
    if not material or not material.use_nodes or not material.node_tree:
        return []
    return [
        node
        for tree in node_trees(material.node_tree)
        for node in tree.nodes
        if node.bl_idname == "ShaderNodeTexImage" and node.image
    ]


def export_materials(objects, additional_materials=()):
    materials = []
    seen = set()
    for obj in objects:
        if obj.type != "MESH":
            continue
        for slot in obj.material_slots:
            material = slot.material
            if material and material.name not in seen:
                seen.add(material.name)
                materials.append(material)
    for material in additional_materials:
        if material and material.name not in seen:
            seen.add(material.name)
            materials.append(material)
    return materials


def object_with_assigned_material(material, objects):
    if not material:
        return None
    for obj in objects:
        if obj.type != "MESH":
            continue
        for polygon in obj.data.polygons:
            if polygon.material_index >= len(obj.material_slots):
                continue
            if obj.material_slots[polygon.material_index].material == material:
                return obj
    return None


def body_paint_slots(settings):
    """The car's material slots that hold one of its body color materials: where its paint shows."""
    materials = {body_color.material for body_color in settings.body_colors if body_color.material}
    return [
        slot
        for obj in hierarchy_objects(settings.car_root_object)
        for slot in obj.material_slots
        if slot.material in materials
    ]


def paint_body_color(settings, material):
    """Put `material` on every body paint slot; returns the slots and their previous materials."""
    slots = [(slot, slot.material) for slot in body_paint_slots(settings)]
    for slot, _previous in slots:
        if slot.material != material:
            slot.material = material
    return slots


def restore_body_paint(slots):
    for slot, material in slots:
        if slot.material != material:
            slot.material = material


def update_active_body_color(settings, _context):
    """Selecting a body color shows its material on the car."""
    index = settings.active_body_color_index
    if 0 <= index < len(settings.body_colors) and settings.body_colors[index].material:
        paint_body_color(settings, settings.body_colors[index].material)


def material_is_assigned_to_geometry(material, objects):
    return object_with_assigned_material(material, objects) is not None


def upstream_texture_nodes(socket, visited=None):
    if not socket or not socket.is_linked:
        return set()
    if visited is None:
        visited = set()
    result = set()
    for link in socket.links:
        node = link.from_node
        if node in visited:
            continue
        visited.add(node)
        if node.bl_idname == "ShaderNodeTexImage" and node.image:
            result.add(node)
            continue
        for input_socket in node.inputs:
            result.update(upstream_texture_nodes(input_socket, visited))
    return result


def classify_texture_usage(objects, additional_materials=()):
    usage_by_image = {}
    for material in export_materials(objects, additional_materials):
        texture_nodes = material_texture_nodes(material)
        classified_nodes = set()
        for node in texture_nodes:
            usage_by_image.setdefault(node.image, set())
        for tree in node_trees(material.node_tree):
            for node in tree.nodes:
                if node.bl_idname != "ShaderNodeBsdfPrincipled":
                    continue
                for socket in node.inputs:
                    if not socket.is_linked:
                        continue
                    if socket.name in {"Base Color", "Emission", "Emission Color"}:
                        usage = "color"
                    elif socket.name == "Alpha":
                        usage = "alpha"
                    else:
                        usage = "data"
                    for texture_node in upstream_texture_nodes(socket):
                        usage_by_image.setdefault(texture_node.image, set()).add(usage)
                        classified_nodes.add(texture_node)
        for node in texture_nodes:
            if node not in classified_nodes:
                usage_by_image[node.image].add("ambiguous")
    return usage_by_image


def alpha_material_warnings(objects, additional_materials=()):
    warnings = []
    for material in export_materials(objects, additional_materials):
        has_linked_alpha = any(
            socket.name == "Alpha" and socket.is_linked
            for tree in node_trees(material.node_tree)
            for node in tree.nodes
            if node.bl_idname == "ShaderNodeBsdfPrincipled"
            for socket in node.inputs
        )
        if has_linked_alpha and getattr(material, "blend_method", None) == "OPAQUE":
            warnings.append(
                f"Material {material.name} has a linked Alpha input but uses Opaque blend mode"
            )
    return warnings


def image_source_path(image):
    return Path(bpy.path.abspath(image.filepath, library=image.library)) if image else None


def image_source_exists(image):
    if image.packed_file or image.source != "FILE":
        return True
    source = image_source_path(image)
    return bool(source and source.is_file())


def texture_validation(objects, max_size, additional_materials=()):
    errors = []
    warnings = []
    for image, usages in classify_texture_usage(objects, additional_materials).items():
        width, height = image.size
        if width <= 0 or height <= 0:
            errors.append(f"Texture {image.name} has no pixel data")
        elif max(width, height) > max_size:
            warnings.append(f"Texture {image.name} will be scaled to a maximum of {max_size}px")
        if not image_source_exists(image):
            errors.append(f"Texture source does not exist: {image.name}")
        if "color" in usages and "data" in usages:
            warnings.append(f"Texture {image.name} is used as both color and data; its format will be preserved")
        if "ambiguous" in usages:
            warnings.append(f"Texture {image.name} has an unsupported or ambiguous node path; its format will be preserved")
    warnings.extend(alpha_material_warnings(objects, additional_materials))
    return errors, warnings


def image_extension(image):
    return Path(image.filepath_raw or image.filepath).suffix.lower()


def image_is_data(image):
    color_settings = image.colorspace_settings
    return bool(
        getattr(color_settings, "is_data", False)
        or color_settings.name.lower() in {"non-color", "raw"}
    )


def ensure_image_data_loaded(image):
    if image.has_data:
        return
    try:
        image.pixels[0]
    except Exception as error:
        raise RuntimeError(f"Texture {image.name} has no readable pixel data") from error
    if not image.has_data:
        raise RuntimeError(f"Texture {image.name} has no readable pixel data")


def duplicate_image_with_data(image):
    ensure_image_data_loaded(image)
    copy = image.copy()
    try:
        ensure_image_data_loaded(copy)
        return copy
    except RuntimeError:
        bpy.data.images.remove(copy)

    width, height = image.size
    copy = bpy.data.images.new(
        name=f"{image.name}_vectorg_export_source",
        width=width,
        height=height,
        alpha=image.channels == 4,
        float_buffer=image.is_float,
    )
    try:
        copy.colorspace_settings.name = image.colorspace_settings.name
        copy.alpha_mode = image.alpha_mode
        copy.pixels.foreach_set(image.pixels)
        copy.update()
        return copy
    except Exception as error:
        bpy.data.images.remove(copy)
        raise RuntimeError(f"Texture {image.name} pixel data could not be copied") from error


def optimized_export_image(
    image,
    usages,
    max_size,
    optimize_color_textures,
    temporary_directory,
    temporary_index,
    jpeg_quality,
):
    width, height = image.size
    if width <= 0 or height <= 0:
        return None
    longest_side = max(width, height)
    should_resize = longest_side > max_size
    source_extension = image_extension(image)
    should_use_jpeg = (
        optimize_color_textures
        and usages == {"color"}
        and not image_is_data(image)
        and source_extension not in {".jpg", ".jpeg", ".jpe", ".webp"}
    )
    if not should_resize and not should_use_jpeg:
        return None
    if should_resize:
        scale = max_size / longest_side
        target_width = max(1, round(width * scale))
        target_height = max(1, round(height * scale))
    else:
        target_width, target_height = width, height
    copy = duplicate_image_with_data(image)
    copy.name = f"{image.name}_vectorg_export_{target_width}x{target_height}"
    if should_resize:
        copy.scale(target_width, target_height)
    if should_use_jpeg:
        jpeg_path = Path(temporary_directory) / f"texture_{temporary_index}.jpg"
        copy.filepath_raw = str(jpeg_path)
        copy.file_format = "JPEG"
        replacement = None
        try:
            copy.save(quality=jpeg_quality)
            replacement = bpy.data.images.load(str(jpeg_path), check_existing=False)
            replacement.name = copy.name
            replacement[TEMP_IMAGE_FILE_PROPERTY] = str(jpeg_path)
            return replacement
        except Exception:
            if replacement and replacement.name in bpy.data.images:
                bpy.data.images.remove(replacement)
            jpeg_path.unlink(missing_ok=True)
            raise
        finally:
            bpy.data.images.remove(copy)
    return copy


def apply_export_texture_optimization(
    objects,
    max_size,
    optimize_color_textures,
    temporary_directory,
    jpeg_quality,
):
    usage_by_image = classify_texture_usage(objects)
    replacements = {}
    restored_nodes = []
    temp_images = []
    try:
        for material in export_materials(objects):
            for node in material_texture_nodes(material):
                source = node.image
                if source not in replacements:
                    replacement = optimized_export_image(
                        source,
                        usage_by_image.get(source, {"ambiguous"}),
                        max_size,
                        optimize_color_textures,
                        temporary_directory,
                        len(replacements),
                        jpeg_quality,
                    )
                    replacements[source] = replacement or source
                    if replacement:
                        temp_images.append(replacement)
                replacement = replacements[source]
                if replacement is not source:
                    restored_nodes.append((node, source))
                    node.image = replacement
    except Exception:
        restore_export_textures(restored_nodes, temp_images)
        raise
    return restored_nodes, temp_images


def restore_export_textures(restored_nodes, temp_images):
    for node, source in restored_nodes:
        node.image = source
    for image in temp_images:
        temporary_file = image.get(TEMP_IMAGE_FILE_PROPERTY)
        try:
            if image.name in bpy.data.images:
                bpy.data.images.remove(image)
        finally:
            if temporary_file:
                Path(temporary_file).unlink(missing_ok=True)


def iter_export_texture_optimization(
    objects,
    max_size,
    optimize_color_textures,
    temporary_directory,
    jpeg_quality,
    restored_nodes,
    temp_images,
):
    """Yield (index, total, image name) before each texture; the caller restores the collected nodes and images."""
    usage_by_image = classify_texture_usage(objects)
    nodes = [node for material in export_materials(objects) for node in material_texture_nodes(material)]
    sources = list(dict.fromkeys(node.image for node in nodes))
    replacements = {}
    for index, source in enumerate(sources):
        yield index, len(sources), source.name
        replacement = optimized_export_image(
            source,
            usage_by_image.get(source, {"ambiguous"}),
            max_size,
            optimize_color_textures,
            temporary_directory,
            len(replacements),
            jpeg_quality,
        )
        replacements[source] = replacement or source
        if replacement:
            temp_images.append(replacement)
    for node in nodes:
        replacement = replacements[node.image]
        if replacement is not node.image:
            restored_nodes.append((node, node.image))
            node.image = replacement


def gltf_image_export_options(jpeg_quality):
    properties = {
        prop.identifier
        for prop in bpy.ops.export_scene.gltf.get_rna_type().properties
    }
    options = {}
    for name, value in (
        ("export_image_format", "AUTO"),
        ("export_image_quality", jpeg_quality),
        ("export_jpeg_quality", jpeg_quality),
        ("export_unused_images", False),
        ("export_unused_textures", False),
    ):
        if name in properties:
            options[name] = value
    return options


def validate_scene(settings):
    errors = []
    warnings = []

    if not settings.is_configured:
        errors.append("Create car structure first")
        return errors, warnings
    if not PACKAGE_VERSION_PATTERN.fullmatch(settings.package_version):
        errors.append("Package version may only contain letters, numbers, dot, underscore, plus, and dash")
    if settings.car_class not in VEHICLE_CLASS_CODES:
        errors.append(f"Class must be one of {', '.join(code for code, _label, _description in VEHICLE_CLASS_ITEMS)}")
    if settings.family.strip() and not CAR_FAMILY_PATTERN.fullmatch(settings.family.strip()):
        errors.append("Family must be 1-64 letters, numbers, underscores, or dashes")
    if not 0 <= settings.stage <= MAX_CAR_STAGE:
        errors.append(f"Stage must be between 0 and {MAX_CAR_STAGE}")
    if not 0 <= settings.unlock_price <= MAX_UNLOCK_PRICE:
        errors.append(f"Unlock Price must be between 0 and {MAX_UNLOCK_PRICE}")

    car_obj = settings.car_root_object
    required = [
        ("car root", settings.car_root_object),
        ("center of mass", settings.center_of_mass_object),
        ("steering wheel", settings.steering_wheel_object),
        ("chase camera", settings.chase_camera_object),
        ("cockpit camera", settings.cockpit_camera_object),
        ("hood camera", settings.hood_camera_object),
        ("roof camera", settings.roof_camera_object),
    ]

    for label, obj in required:
        if not obj:
            errors.append(f"Missing {label} object")

    if car_obj:
        for label, obj in required[1:]:
            validate_object_in_car_tree(errors, car_obj, label, obj)

    downforce_objects = set()
    if not math.isfinite(settings.drag_per_downforce) or settings.drag_per_downforce < 0:
        errors.append("Drag per Downforce must be a finite non-negative number")
    downforce_names = set()
    for index, point in enumerate(settings.down_force_points, start=1):
        display_name = downforce_point_display_name(point, index - 1)
        normalized_name = display_name.casefold()
        if normalized_name in downforce_names:
            errors.append(f"Duplicate downforce point name: {display_name}")
        downforce_names.add(normalized_name)
        point_obj = point.object_ref
        if not point_obj:
            errors.append(f"Downforce point {index} object is required")
            continue
        if point_obj.type != "EMPTY":
            errors.append(f"Downforce point {index} must be an Empty object")
        if point_obj in downforce_objects:
            errors.append(f"Downforce point object is used more than once: {object_config_name(point_obj)}")
        downforce_objects.add(point_obj)
        validate_object_in_car_tree(errors, car_obj, f"Downforce point {index}", point_obj)
        position = relative_to_car(car_obj, point_obj)
        if position is None or not all(math.isfinite(value) for value in position):
            errors.append(f"Downforce point {index} position must be finite")
        if not math.isfinite(point.max_force) or point.max_force < 0:
            errors.append(f"Downforce point {index} max force must be non-negative")

    for label, prefix in (
        ("Chase camera", "chase"),
        ("Cockpit camera", "cockpit"),
        ("Hood camera", "hood"),
        ("Roof camera", "roof"),
    ):
        camera_obj = getattr(settings, f"{prefix}_camera_object")
        if not camera_obj:
            continue
        if camera_obj.type != "CAMERA":
            errors.append(f"{label} must be a Camera object")
            continue
        target_obj = camera_target_child(camera_obj)
        if target_obj and target_obj.parent != camera_obj:
            errors.append(f"{label} target must be a camera child")

    if len(settings.colliders) == 0:
        errors.append("At least one collider is required")

    collider_names = set()
    for index, collider in enumerate(settings.colliders, start=1):
        collider_name = object_config_name(collider.object_ref)
        if not collider.object_ref:
            errors.append(f"Collider {index} object is required")
            continue
        if collider_name in collider_names:
            warnings.append(f"Collider object is used more than once: {collider_name}")
        collider_names.add(collider_name)
        validate_object_in_car_tree(errors, car_obj, f"Collider {index}", collider.object_ref)
        if collider.collider_type == "roundCuboid":
            size = object_world_bounds_size(collider.object_ref)
            smallest_half_extent = min(size.x, size.y, size.z) * 0.5 if size else 0.0
            if collider.edge_radius <= 0.0:
                errors.append(f"Collider {index} edge radius must be greater than zero")
            elif collider.edge_radius >= smallest_half_extent:
                errors.append(
                    f"Collider {index} edge radius must be smaller than "
                    f"{smallest_half_extent:.3f} m, half of the object's smallest dimension")

    ensure_default_wheels(settings)
    ensure_default_presets(settings)
    sync_lod_level_rows(settings)
    validate_lods_scene(settings, errors, warnings)
    validate_ghost_scene(settings, errors, warnings)
    validate_shadow_scene(settings, errors, warnings)
    validate_ambient_shadow_scene(settings, errors, warnings)
    validate_hidden_objects(settings, errors, warnings)
    validate_armature_scene(settings, errors, warnings)

    wheel_positions = {}
    wheel_rest_lengths = {}
    wheel_arms = {}
    for index, wheel in enumerate(settings.wheels, start=1):
        if not math.isfinite(wheel.width) or wheel.width <= 0:
            errors.append(f"Wheel {index} width must be set to a positive number in metres")
        mount_obj = wheel.suspension_ref
        joint_obj = wheel.hub_ref
        wheel_obj = wheel.wheel_ref
        if not mount_obj:
            errors.append(f"Wheel {index} mount object is required")
        if not joint_obj:
            errors.append(f"Wheel {index} joint object is required")
        if not wheel_obj:
            errors.append(f"Wheel {index} spin object is required")
        validate_object_in_car_tree(errors, car_obj, f"Wheel {index} mount", mount_obj)
        validate_object_in_car_tree(errors, car_obj, f"Wheel {index} joint", joint_obj)
        validate_object_in_car_tree(errors, car_obj, f"Wheel {index} spin", wheel_obj)
        if mount_obj and joint_obj and not is_object_in_tree(mount_obj, joint_obj):
            errors.append(f"Wheel {index} joint must be inside mount hierarchy")
        if joint_obj and wheel_obj and not is_object_in_tree(joint_obj, wheel_obj):
            errors.append(f"Wheel {index} spin must be inside joint hierarchy")
        pivot_obj = wheel.pivot_ref
        if pivot_obj:
            validate_object_in_car_tree(errors, car_obj, f"Wheel {index} arm pivot", pivot_obj)
            if joint_obj and is_object_in_tree(joint_obj, pivot_obj):
                errors.append(f"Wheel {index} arm pivot must be fixed to the chassis, outside the joint hierarchy")
            if mount_obj and joint_obj:
                pivot = pivot_obj.matrix_world.translation
                to_mount = mount_obj.matrix_world.translation - pivot
                to_joint = joint_obj.matrix_world.translation - pivot
                sine = to_mount.cross(to_joint).length
                if sine <= 1e-6 * to_mount.length * to_joint.length or to_mount.length <= 1e-6:
                    errors.append(f"Wheel {index} arm pivot must not lie on the line through Mount and Joint")
                else:
                    wheel_arms[(wheel.group, wheel.key)] = (to_mount.length, to_joint.length)
        if wheel_obj:
            wheel_positions[(wheel.group, wheel.key)] = wheel_obj.matrix_world.translation.copy()
            up_axis_world = object_axis(wheel_obj, BLENDER_AXIS_LOCAL[wheel.up_local_axis]).normalized()
            up_alignment = up_axis_world.dot(Vector((0, 0, 1)))
            if up_alignment < ORIENTATION_DOT_THRESHOLD:
                warnings.append(f"{object_config_name(wheel_obj)} configured up axis should point world +Z")
            axle_alignment = abs(object_axis(wheel_obj, BLENDER_AXIS_LOCAL[wheel.spin_local_axis]).dot(Vector((1, 0, 0))))
            if axle_alignment < ORIENTATION_DOT_THRESHOLD:
                warnings.append(f"{object_config_name(wheel_obj)} configured spin axis should align with world X left/right")
            if mount_obj and joint_obj:
                mount_to_joint = joint_obj.matrix_world.translation - mount_obj.matrix_world.translation
                wheel_rest_lengths[(wheel.group, wheel.key)] = mount_to_joint.length
                if mount_to_joint.length <= 1e-6:
                    errors.append(f"Wheel {index} Mount and Joint must be at different positions")
            if joint_obj:
                steering_axis = object_axis(joint_obj, BLENDER_AXIS_LOCAL[wheel.up_local_axis]).normalized()
                if steering_axis.dot(Vector((0, 0, 1))) <= 0.1:
                    errors.append(f"Wheel {index} selected Up Local Axis on Joint must point upward along the kingpin")

    for group in ("front", "rear"):
        left_pos = wheel_positions.get((group, "l"))
        right_pos = wheel_positions.get((group, "r"))
        if left_pos is not None and right_pos is not None and left_pos.x <= right_pos.x:
            warnings.append(f"{group.title()} left wheel should be on world +X side of right wheel")

    for key in ("l", "r"):
        front_pos = wheel_positions.get(("front", key))
        rear_pos = wheel_positions.get(("rear", key))
        if front_pos is not None and rear_pos is not None and front_pos.y >= rear_pos.y:
            warnings.append(f"Front {key.upper()} wheel should be forward of rear {key.upper()} wheel on world -Y")

    assist_max_levels = {
        "ABS": settings.abs_max_level,
        "ESC": settings.esc_max_level,
        "Traction Control": settings.traction_control_max_level,
    }
    for assist_name, max_level in assist_max_levels.items():
        if not isinstance(max_level, int) or max_level < 1:
            errors.append(f"{assist_name} max level must be a positive integer")

    preset_ids = set()
    for index, preset in enumerate(settings.presets, start=1):
        label = preset.display_name.strip() or preset.preset_id or f"Preset {index}"
        if not preset.preset_id or not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", preset.preset_id):
            errors.append(f"{label} preset has an invalid ID")
        elif preset.preset_id in preset_ids:
            errors.append(f"Duplicate preset ID: {preset.preset_id}")
        preset_ids.add(preset.preset_id)
        if not preset.display_name.strip():
            errors.append(f"{label} preset name is required")
        if not math.isfinite(preset.max_steering_angle) or not 1.0 <= preset.max_steering_angle <= 90.0:
            errors.append(f"{label} max steering angle must be between 1 and 90 degrees")
        if not math.isfinite(preset.road_wheel_curve) or not 0.0 <= preset.road_wheel_curve <= 1.0:
            errors.append(f"{label} steering response curve must be between 0 and 1")
        if not math.isfinite(preset.ackermann) or not -1.0 <= preset.ackermann <= 1.0:
            errors.append(f"{label} Ackermann must be between -1 and 1")
        if not math.isfinite(preset.max_degrees_of_rotation) or not 90.0 <= preset.max_degrees_of_rotation <= 2160.0:
            errors.append(f"{label} steering wheel rotation must be between 90 and 2160 degrees")
        if not math.isfinite(preset.brake_bias) or not 0.0 <= preset.brake_bias <= 1.0:
            errors.append(f"{label} brake bias must be between 0 and 1")
        for key, prop, _default in DIFFERENTIAL_FIELDS:
            value = getattr(preset, prop)
            if not math.isfinite(value) or not 0.0 <= value <= 1.0:
                errors.append(f"{label} differential {key} must be between 0 and 1")
        if not math.isfinite(preset.final_drive_ratio) or preset.final_drive_ratio <= 0:
            errors.append(f"{label} final drive ratio must be positive")
        if not math.isfinite(preset.reverse_ratio) or preset.reverse_ratio >= 0:
            errors.append(f"{label} reverse ratio must be negative")
        for gear_index in range(1, preset.forward_gear_count + 1):
            gear_ratio = getattr(preset, f"gear_{gear_index}")
            if not math.isfinite(gear_ratio) or gear_ratio <= 0:
                errors.append(f"{label} gear {gear_index} ratio must be positive")
        for axle, stiffness in (
            ("front", preset.front_anti_roll_bar_stiffness),
            ("rear", preset.rear_anti_roll_bar_stiffness),
        ):
            if not math.isfinite(stiffness) or not 1.0 <= stiffness <= 40.0:
                errors.append(f"{label} {axle} anti-roll bar stiffness must be between 1 and 40")
        for assist_name, level, max_level in (
            ("ABS", preset.abs_level, settings.abs_max_level),
            ("ESC", preset.esc_level, settings.esc_max_level),
            ("Traction Control", preset.traction_control_level, settings.traction_control_max_level),
        ):
            if not isinstance(level, int) or not 0 <= level <= max_level:
                errors.append(f"{label} {assist_name} level must be between 0 and {max_level}")
        for group in ("front", "rear"):
            wheel = getattr(preset, group)
            if wheel.tire_type not in TIRE_TYPES:
                errors.append(f"{label} {group} tire type is invalid")
            if not all(math.isfinite(value) for value in (
                wheel.pressure,
                wheel.camber,
                wheel.caster,
                wheel.toe,
                wheel.suspension_offset,
                wheel.bump_travel,
                wheel.droop_travel,
                wheel.suspension_stiffness,
                wheel.damping_bump,
                wheel.damping_rebound,
                wheel.max_brake_force,
                wheel.grip_factor,
            )):
                errors.append(f"{label} {group} adjustments must be finite")
            if not -15.0 <= wheel.caster <= 15.0:
                errors.append(f"{label} {group} caster must be between -15 and 15 degrees")
            if any(value < 0 for value in (
                wheel.damping_bump,
                wheel.damping_rebound,
                wheel.max_brake_force,
            )):
                errors.append(f"{label} {group} handling values must be non-negative")
            if not wheel.suspension_stiffness > 0:
                errors.append(f"{label} {group} suspension stiffness must be positive")
            if not 0.5 <= wheel.grip_factor <= 2.0:
                errors.append(f"{label} {group} wheel grip factor must be between 0.5 and 2.0")
            if not -0.25 <= wheel.suspension_offset <= 0.5:
                errors.append(f"{label} {group} suspension offset must be between -0.25 and 0.5 m")
            if wheel.bump_travel <= 0 or wheel.droop_travel <= 0:
                errors.append(f"{label} {group} bump and droop must be positive")
            for key in ("l", "r"):
                rest_length = wheel_rest_lengths.get((group, key))
                if rest_length is None:
                    continue
                # The stops are fixed to the body; the offset moves only where the spring is free.
                if rest_length - wheel.bump_travel <= 0:
                    errors.append(
                        f"{label} {group} bump reaches the {key.upper()} wheel mount"
                    )
                arm = wheel_arms.get((group, key))
                if arm is not None:
                    for length in (rest_length - wheel.bump_travel, rest_length + wheel.droop_travel):
                        ratio = suspension_arm_motion_ratio(arm[0], arm[1], length)
                        if ratio is None or ratio < MIN_SUSPENSION_ARM_MOTION_RATIO:
                            errors.append(
                                f"{label} {group} {key.upper()} wheel arm cannot follow its travel to "
                                f"{length:.3f} m; move the pivot or reduce bump/droop travel"
                            )
                            break

    steering_obj = settings.steering_wheel_object
    if steering_obj:
        steering_spin_alignment = abs(object_axis(steering_obj, BLENDER_AXIS_LOCAL[settings.steering_wheel_spin_axis]).dot(Vector((0, 1, 0))))
        if steering_spin_alignment < STEERING_WHEEL_DOT_THRESHOLD:
            warnings.append("Steering wheel configured spin axis should align with world Y forward/back")

    dashboard_screen = settings.dashboard_screen_object
    if dashboard_screen:
        validate_object_in_car_tree(errors, car_obj, "Dashboard screen", dashboard_screen)
        if dashboard_screen.type != "MESH":
            errors.append("Dashboard screen must be a mesh object")
        else:
            uv_layer = dashboard_screen.data.uv_layers.active
            if not uv_layer or not uv_layer.data:
                errors.append("Dashboard screen must have an active UV map")
            else:
                u_values = [loop.uv.x for loop in uv_layer.data]
                v_values = [loop.uv.y for loop in uv_layer.data]
                if min(u_values) > 0.01 or max(u_values) < 0.99 or min(v_values) > 0.01 or max(v_values) < 0.99:
                    errors.append("Dashboard screen UV map must cover the full 0-1 texture area")

            screen_materials = {
                slot.material
                for slot in dashboard_screen.material_slots
                if slot.material
            }
            if len(screen_materials) != 1:
                errors.append("Dashboard screen must use exactly one material")
            else:
                screen_material = next(iter(screen_materials))
                material_users = [
                    obj.name
                    for obj in bpy.context.scene.objects
                    if obj != dashboard_screen
                    and obj.type == "MESH"
                    and any(slot.material == screen_material for slot in obj.material_slots)
                    and obj not in guide_objects()
                ]
                if material_users:
                    errors.append(
                        f"Dashboard screen material must not be shared with other meshes: {', '.join(material_users)}"
                    )

            screen_size = object_world_bounds_size(dashboard_screen)
            if not screen_size or screen_size.x <= 1e-6 or screen_size.z <= 1e-6:
                errors.append(
                    "Dashboard screen local X width and local Z length must be greater than zero"
                )

    validate_needle_actions(settings, errors)
    validate_car_animations(settings, errors)
    validate_windshield(settings, errors, warnings)

    exported_material_names = {
        material.name
        for material in export_materials(
            car_export_objects(settings)
        )
    }
    dropped_objects = set(lod_dropped_objects(settings))
    car_objects = [obj for obj in hierarchy_objects(car_obj) if obj not in dropped_objects]
    body_color_names = set()
    body_color_material_names = set()
    for index, body_color in enumerate(settings.body_colors):
        label = f"Body color {index + 1}"
        display_name = body_color.display_name.strip()
        normalized_name = display_name.casefold()
        if not display_name:
            errors.append(f"{label} name is required")
        elif normalized_name in body_color_names:
            errors.append(f"Duplicate body color name: {display_name}")
        body_color_names.add(normalized_name)

        material = body_color.material
        if not material:
            errors.append(f"{label} material is required")
            continue
        if material.name in body_color_material_names:
            errors.append(f"Body color material is used more than once: {material.name}")
        body_color_material_names.add(material.name)


    # The selected body color shows on the car; export puts the default color there.
    if settings.body_colors and not any(
        body_color.material and material_is_assigned_to_geometry(body_color.material, car_objects)
        for body_color in settings.body_colors
    ):
        errors.append("No body color material is assigned to car geometry")

    validate_lights_scene(settings, exported_material_names, errors, warnings)

    if settings.use_custom_sounds:
        for slot in SOUND_SLOTS:
            if not getattr(settings, f"sound_{slot}_enabled"):
                continue
            sound = getattr(settings, f"sound_{slot}")
            if sound is not None:
                try:
                    validate_sound_sample(sound)
                    sound_export_name(sound, slot)
                    sound_reference_rpm(settings, slot)
                except ValueError as error:
                    errors.append(f"Sound {slot}: {error}")

    if not settings.car_id:
        errors.append("Car ID is required")
    elif not settings.car_id.replace("_", "").replace("-", "").isalnum():
        errors.append("Car ID may only contain letters, numbers, underscore, and dash")

    if not (
        settings.idle_rpm
        < settings.redline_rpm
        <= settings.rev_limit
        <= settings.max_rpm
    ):
        errors.append("Engine RPM values must satisfy idleRPM < redlineRPM <= revLimit <= maxRPM")
    if not math.isfinite(settings.engine_braking) or settings.engine_braking < 0:
        errors.append("Engine Braking Factor must be a finite nonnegative number")

    if car_obj:
        body_color_materials = [body_color.material for body_color in settings.body_colors if body_color.material]
        texture_errors, texture_warnings = texture_validation(
            car_export_objects(settings),
            int(settings.max_texture_size),
            body_color_materials,
        )
        errors.extend(texture_errors)
        warnings.extend(texture_warnings)

    return errors, warnings


class CarBodyColorSettings(PropertyGroup):
    display_name: StringProperty(
        name="Name",
        description="Player-facing name for this selectable body color",
        default="",
    )
    material: PointerProperty(
        name="Material",
        description="Body material associated with this selectable color",
        type=bpy.types.Material,
    )
    swatch_color_count: IntProperty(
        name="Swatch Colors",
        description="Colors the game shows for this paint, side by side in its swatch",
        min=1,
        max=MAX_SWATCH_COLORS,
        default=1,
    )
    swatch_color_a: FloatVectorProperty(
        name="Swatch Color 1",
        description="First swatch color the game shows for this paint",
        subtype="COLOR_GAMMA",
        size=3,
        min=0.0,
        max=1.0,
        default=(1.0, 1.0, 1.0),
    )
    swatch_color_b: FloatVectorProperty(
        name="Swatch Color 2",
        description="Second swatch color the game shows for this paint",
        subtype="COLOR_GAMMA",
        size=3,
        min=0.0,
        max=1.0,
        default=(0.0, 0.0, 0.0),
    )
    swatch_color_c: FloatVectorProperty(
        name="Swatch Color 3",
        description="Third swatch color the game shows for this paint",
        subtype="COLOR_GAMMA",
        size=3,
        min=0.0,
        max=1.0,
        default=(0.5, 0.5, 0.5),
    )


SWATCH_COLOR_PROPS = ("swatch_color_a", "swatch_color_b", "swatch_color_c")


def swatch_hex(color):
    return "#" + "".join(f"{round(min(max(channel, 0.0), 1.0) * 255):02x}" for channel in color)


def hex_swatch(value):
    return tuple(int(value[index:index + 2], 16) / 255 for index in (1, 3, 5))


def body_color_swatch(body_color):
    """One to three #rrggbb colors the game shows side by side as the paint's swatch."""
    return [swatch_hex(getattr(body_color, prop)) for prop in SWATCH_COLOR_PROPS[:body_color.swatch_color_count]]


class CarColliderSettings(PropertyGroup):
    object_ref: PointerProperty(
        name="Object",
        description="Mesh object used as this physics collider",
        type=bpy.types.Object,
        update=update_collider_object,
    )
    collider_type: EnumProperty(
        name="Type",
        description="Collision shape generated from the selected object",
        items=(("trimesh", "Trimesh", ""), ("box", "Box", ""), ("roundCuboid", "Round Cuboid", "")),
        default="trimesh",
        update=update_collider_type,
    )
    edge_radius: FloatProperty(
        name="Edge Radius (m)",
        description="Radius rounding every edge of a Round Cuboid, in metres. The box is shrunk by "
                    "this radius, so the collider keeps the authored outer size",
        default=0.0,
        min=0.0,
    )
    mass: FloatProperty(
        name="Mass (kg)",
        description="Collider mass in kilograms",
        default=1230.0,
        min=0.0,
    )


class CarDownForcePointSettings(PropertyGroup):
    def get_max_force_kg(self):
        return self.max_force / NEWTONS_PER_KILOGRAM

    def set_max_force_kg(self, value):
        self.max_force = value * NEWTONS_PER_KILOGRAM

    display_name: StringProperty(
        name="Name",
        description="Name used to identify this aerodynamic load point",
        default="",
    )
    object_ref: PointerProperty(
        name="Point",
        description="Helper object defining where this downforce is applied",
        type=bpy.types.Object,
    )
    max_force: FloatProperty(name="Max Force", default=3000.0, min=0.0)
    max_force_kg: FloatProperty(
        name="Max Downforce (kg)",
        description="Equivalent weight added by this downforce point at maximum speed",
        min=0.0,
        get=get_max_force_kg,
        set=set_max_force_kg,
    )


class CarWheelSettings(PropertyGroup):
    group: StringProperty(name="Group", default="front")
    key: StringProperty(name="Key", default="l")
    steering: BoolProperty(
        name="Steering",
        description="Allow this wheel to turn with steering input",
        default=False,
    )
    suspension_ref: PointerProperty(
        name="Mount",
        description="Object marking where the suspension attaches to the chassis",
        type=bpy.types.Object,
    )
    hub_ref: PointerProperty(
        name="Joint",
        description="Steering pivot and kingpin orientation; also receives the neutral toe rotation",
        type=bpy.types.Object,
    )
    pivot_ref: PointerProperty(
        name="Arm Pivot",
        description=(
            "Optional chassis point the suspension arm swings about. The Joint then travels on an arc "
            "around it instead of straight along Mount to Joint"
        ),
        type=bpy.types.Object,
    )
    pivot_tilt: BoolProperty(
        name="Tilt With Arm",
        description="Rotate the Joint and wheel with the arm as it swings, changing camber or caster with travel",
        default=False,
    )
    wheel_ref: PointerProperty(
        name="Spin",
        description="Object that visually rotates with wheel speed",
        type=bpy.types.Object,
    )
    up_local_axis: EnumProperty(
        name="Up Local Axis",
        description="Shared local up axis: Joint defines the kingpin orientation and Spin defines the tire orientation",
        items=AXIS_ITEMS,
        default="z",
    )
    spin_local_axis: EnumProperty(
        name="Spin Local Axis",
        description="Wheel object's local axis around which the wheel rotates",
        items=AXIS_ITEMS,
        default="x",
    )
    radius: FloatProperty(
        name="Radius (m)",
        description="Wheel radius in metres, measured from the wheel centre to the tire contact surface",
        default=0.3,
        min=0.01,
    )
    width: FloatProperty(
        name="Width (m)",
        description="Full tire width along the rolling axle, centered on Spin; set manually before export",
        default=0.0,
        min=0.0,
    )
    section_height: FloatProperty(
        name="Section Height (m)",
        description=(
            "Sidewall height from the rim to the tread surface. Only this much of "
            "the wheel is rubber, so it is the depth the tire deforms over where it "
            "meets the road; the rim inside it stays rigid"
        ),
        default=0.10,
        min=0.005,
    )
    # Retained as hidden migration sources for blend files saved with preset schema 3.
    suspension_stiffness: FloatProperty(default=80.0, options={"HIDDEN"})
    damping_relaxation: FloatProperty(default=2.6, options={"HIDDEN"})
    damping_compression: FloatProperty(default=2.0, options={"HIDDEN"})
    max_brake_force: FloatProperty(default=1000.0, min=0.0, options={"HIDDEN"})
    pressure: FloatProperty(default=2.0, min=1.0, max=3.8, options={"HIDDEN"})
    camber: FloatProperty(default=-4.0, options={"HIDDEN"})
    toe: FloatProperty(default=-0.15, options={"HIDDEN"})
    grip_factor: FloatProperty(
        default=1.0,
        min=0.5,
        max=2.0,
        options={"HIDDEN"},
    )


class CarArmatureJointSettings(PropertyGroup):
    bone: StringProperty(name="Bone", description="Existing bone driven by the selected attachments")
    base_attachment: EnumProperty(
        name="Base Attachment", items=ARMATURE_ATTACHMENT_ITEMS, default="root",
        description="Existing car role followed by the bone head, preserving its authored offset",
    )
    tip_attachment: EnumProperty(
        name="Tip Attachment", items=ARMATURE_TIP_ITEMS, default="none",
        description="Existing car role followed by the bone tail; None follows only the base",
    )
    stretch: BoolProperty(
        name="Stretch", default=False,
        description="Scale the bone along its length to reach the tip, preserving thickness",
    )


class CarLodLevelSettings(PropertyGroup):
    level: IntProperty(name="Level", min=0)
    export: BoolProperty(
        name="Export",
        description="Export this level; the car skips to the next ticked level when it is off",
        default=True,
    )
    screen_height: FloatProperty(
        name="Screen Size (%)",
        description="The level shows while the car is taller on screen than this share of the screen height; "
                    "below the last exported level's share the car is not drawn",
        default=0.0,
        min=0.0,
        max=100.0,
        precision=1,
        subtype="PERCENTAGE",
    )
    expanded: BoolProperty(name="Show Meshes", default=False)


class CarWheelPresetSettings(PropertyGroup):
    def get_max_brake_force_kg(self):
        return self.max_brake_force / NEWTONS_PER_KILOGRAM

    def set_max_brake_force_kg(self, value):
        self.max_brake_force = value * NEWTONS_PER_KILOGRAM

    def get_suspension_stiffness_kg(self):
        return self.suspension_stiffness / NEWTONS_PER_KILOGRAM

    def set_suspension_stiffness_kg(self, value):
        self.suspension_stiffness = value * NEWTONS_PER_KILOGRAM

    def get_damping_bump_kg(self):
        return self.damping_bump / NEWTONS_PER_KILOGRAM

    def set_damping_bump_kg(self, value):
        self.damping_bump = value * NEWTONS_PER_KILOGRAM

    def get_damping_rebound_kg(self):
        return self.damping_rebound / NEWTONS_PER_KILOGRAM

    def set_damping_rebound_kg(self, value):
        self.damping_rebound = value * NEWTONS_PER_KILOGRAM

    group: StringProperty(name="Group", default="front")
    key: StringProperty(name="Key", default="l")
    tire_type: EnumProperty(
        name="Tire Compound",
        description="Tire compound used to determine available grip",
        items=TIRE_TYPE_ITEMS,
        default="mixed",
    )
    pressure: FloatProperty(
        name="Tire Pressure (bar)",
        description="Tire inflation pressure in bar; higher pressure reduces available grip",
        default=2.0,
        min=1.3,
        max=2.7,
    )
    camber: FloatProperty(
        name="Camber (°)",
        description="Wheel tilt viewed from the front; negative tilts the top inward and positive tilts it outward",
        default=-4.0,
    )
    caster: FloatProperty(
        name="Caster (°)",
        description="Steering-axis tilt viewed from the side; positive tilts the top toward the rear and negative toward the front",
        default=0.0,
        min=-15.0,
        max=15.0,
    )
    toe: FloatProperty(
        name="Toe (°)",
        description="Wheel direction viewed from above; positive points the fronts inward and negative points them outward",
        default=-0.15,
    )
    suspension_offset: FloatProperty(
        name="Suspension Offset (m)",
        description=(
            "Rod length, as in Assetto Corsa: where the spring is free, past the modeled Joint position. "
            "Positive lifts the car; the bump and droop stops stay on the body"
        ),
        default=0.1,
        min=-0.25,
        max=0.5,
        unit="LENGTH",
    )
    bump_travel: FloatProperty(
        name="Bump (m)",
        description="Compression from the modeled Joint position to the rigid bump stop",
        default=0.1,
        min=0.001,
        unit="LENGTH",
    )
    droop_travel: FloatProperty(
        name="Droop (m)",
        description="Extension from the modeled Joint position to the full-droop stop, where an airborne wheel hangs",
        default=0.1,
        min=0.001,
        unit="LENGTH",
    )
    suspension_stiffness: FloatProperty(
        name="Suspension Stiffness (N/m)",
        description="Wheel rate in newtons per metre; exported as is",
        default=4000.0 * NEWTONS_PER_KILOGRAM,
        min=0.0,
    )
    suspension_stiffness_kg: FloatProperty(
        name="Suspension Stiffness (kg/m)",
        description="Wheel rate: kilograms that squash the spring one metre at the wheel; exported in N/m",
        min=0.0,
        get=get_suspension_stiffness_kg,
        set=set_suspension_stiffness_kg,
    )
    damping_bump: FloatProperty(
        name="Bump Damping (N·s/m)",
        description="Damper force while the suspension compresses, at the wheel, in newton-seconds per metre; exported as is",
        default=200.0 * NEWTONS_PER_KILOGRAM,
        min=0.0,
    )
    damping_bump_kg: FloatProperty(
        name="Bump Damping (kg·s/m)",
        description="Damper force while the suspension compresses; higher values resist rapid compression over bumps; exported in N·s/m",
        min=0.0,
        get=get_damping_bump_kg,
        set=set_damping_bump_kg,
    )
    damping_rebound: FloatProperty(
        name="Rebound Damping (N·s/m)",
        description="Damper force while the suspension extends, at the wheel, in newton-seconds per metre; exported as is",
        default=300.0 * NEWTONS_PER_KILOGRAM,
        min=0.0,
    )
    damping_rebound_kg: FloatProperty(
        name="Rebound Damping (kg·s/m)",
        description="Damper force while the suspension extends; higher values slow rebound and reduce bouncing; exported in N·s/m",
        min=0.0,
        get=get_damping_rebound_kg,
        set=set_damping_rebound_kg,
    )
    # Retained as hidden migration sources: mass-normalized damping saved before Bump and Rebound.
    damping_relaxation: FloatProperty(default=2.6, options={"HIDDEN"})
    damping_compression: FloatProperty(default=2.0, options={"HIDDEN"})
    max_brake_force: FloatProperty(name="Max Brake Force (N)", default=1000.0, min=0.0)
    max_brake_force_kg: FloatProperty(
        name="Max Brake Force (kg)",
        description="Equivalent braking force available at each wheel; exported in newtons",
        min=0.0,
        get=get_max_brake_force_kg,
        set=set_max_brake_force_kg,
    )
    grip_factor: FloatProperty(
        name="Grip Factor",
        description="Multiplier for this wheel's pressure-derived grip",
        default=1.0,
        min=0.5,
        max=2.0,
    )


class CarPresetSettings(PropertyGroup):
    preset_id: StringProperty(
        name="ID",
        description="Stable unique identifier stored with this preset",
        default="default",
    )
    display_name: StringProperty(
        name="Name",
        description="Player-facing name for this vehicle preset",
        default="Default",
    )
    max_steering_angle: FloatProperty(
        name="Maximum Steering Angle (°)",
        description="Maximum angle the road wheels can turn from straight ahead",
        default=50.0,
        min=1.0,
        max=90.0,
    )
    road_wheel_curve: FloatProperty(
        name="Steering Response Curve",
        description="Blend between linear (0) and cubic (1) road-wheel response",
        default=0.5,
        min=0.0,
        max=1.0,
        step=5,
        precision=2,
    )
    ackermann: FloatProperty(
        name="Ackermann",
        description=(
            "Percent Ackermann: 1 steers the inner front wheel more (full Ackermann), "
            "0 keeps both wheels parallel and -1 steers the outer wheel more (anti-Ackermann)"
        ),
        default=1.0,
        min=-1.0,
        max=1.0,
        step=5,
        precision=2,
    )
    max_degrees_of_rotation: FloatProperty(
        name="Steering Wheel Rotation (°)",
        description="Total steering wheel rotation from full left lock to full right lock",
        default=540.0,
        min=90.0,
        max=2160.0,
    )
    front_anti_roll_bar_stiffness: FloatProperty(
        name="Front Anti-Roll Bar",
        description="Linear front-axle anti-roll coupling stiffness",
        default=15.0,
        min=1.0,
        max=40.0,
        step=25,
        precision=2,
    )
    rear_anti_roll_bar_stiffness: FloatProperty(
        name="Rear Anti-Roll Bar",
        description="Linear rear-axle anti-roll coupling stiffness",
        default=15.0,
        min=1.0,
        max=40.0,
        step=25,
        precision=2,
    )
    abs_level: IntProperty(
        name="ABS Level",
        description="Default anti-lock braking level for this preset; zero disables ABS",
        default=5,
        min=0,
    )
    esc_level: IntProperty(
        name="ESC Level",
        description="Default electronic stability control level for this preset; zero disables ESC",
        default=0,
        min=0,
    )
    traction_control_level: IntProperty(
        name="Traction Control Level",
        description="Default traction control level for this preset; zero disables traction control",
        default=5,
        min=0,
    )
    brake_bias: FloatProperty(
        name="Brake Bias",
        description="Front brake force proportion",
        default=0.6,
        min=0.0,
        max=1.0,
        subtype="FACTOR",
    )
    front_accel_lock: FloatProperty(
        name="Front Accel Lock",
        description="Axle lock: zero is open, one enforces equal left and right wheel angular speed",
        default=0.0,
        min=0.0,
        max=1.0,
        subtype="FACTOR",
    )
    front_decel_lock: FloatProperty(
        name="Front Decel Lock",
        description="Axle lock: zero is open, one enforces equal left and right wheel angular speed",
        default=0.0,
        min=0.0,
        max=1.0,
        subtype="FACTOR",
    )
    rear_accel_lock: FloatProperty(
        name="Rear Accel Lock",
        description="Axle lock: zero is open, one enforces equal left and right wheel angular speed",
        default=0.0,
        min=0.0,
        max=1.0,
        subtype="FACTOR",
    )
    rear_decel_lock: FloatProperty(
        name="Rear Decel Lock",
        description="Axle lock: zero is open, one enforces equal left and right wheel angular speed",
        default=0.0,
        min=0.0,
        max=1.0,
        subtype="FACTOR",
    )
    center_balance: FloatProperty(
        name="Center Balance",
        description="Front share of AWD drive torque; zero is all rear, one is all front",
        default=0.5,
        min=0.0,
        max=1.0,
        subtype="FACTOR",
    )
    center_lock: FloatProperty(
        name="Center Lock",
        description="AWD center lock: zero is open, one enforces equal front and rear mean wheel angular speed (a rigid shaft); the handbrake releases it",
        default=0.0,
        min=0.0,
        max=1.0,
        subtype="FACTOR",
    )
    final_drive_ratio: FloatProperty(
        name="Final Drive Ratio",
        description="Multiplier applied to every selected gear ratio before torque reaches the wheels",
        default=5.0,
        min=0.01,
    )
    reverse_ratio: FloatProperty(
        name="Reverse",
        description="Reverse gear ratio; negative values produce reverse wheel rotation",
        default=-3.57,
    )
    forward_gear_count: IntProperty(
        name="Forward Gears",
        description="Number of forward gear ratios exported for this preset",
        default=6,
        min=1,
        max=15,
    )
    gear_1: FloatProperty(name="Gear 1", description="First-gear ratio", default=4.08, min=0.01)
    gear_2: FloatProperty(name="Gear 2", description="Second-gear ratio", default=2.7, min=0.01)
    gear_3: FloatProperty(name="Gear 3", description="Third-gear ratio", default=1.9, min=0.01)
    gear_4: FloatProperty(name="Gear 4", description="Fourth-gear ratio", default=1.4, min=0.01)
    gear_5: FloatProperty(name="Gear 5", description="Fifth-gear ratio", default=1.06, min=0.01)
    gear_6: FloatProperty(name="Gear 6", description="Sixth-gear ratio", default=0.85, min=0.01)
    gear_7: FloatProperty(name="Gear 7", description="Seventh-gear ratio", default=0.70, min=0.01)
    gear_8: FloatProperty(name="Gear 8", description="Eighth-gear ratio", default=0.58, min=0.01)
    gear_9: FloatProperty(name="Gear 9", description="Ninth-gear ratio", default=0.50, min=0.01)
    gear_10: FloatProperty(name="Gear 10", description="Tenth-gear ratio", default=0.44, min=0.01)
    gear_11: FloatProperty(name="Gear 11", description="Eleventh-gear ratio", default=0.40, min=0.01)
    gear_12: FloatProperty(name="Gear 12", description="Twelfth-gear ratio", default=0.36, min=0.01)
    gear_13: FloatProperty(name="Gear 13", description="Thirteenth-gear ratio", default=0.33, min=0.01)
    gear_14: FloatProperty(name="Gear 14", description="Fourteenth-gear ratio", default=0.30, min=0.01)
    gear_15: FloatProperty(name="Gear 15", description="Fifteenth-gear ratio", default=0.28, min=0.01)
    front: PointerProperty(type=CarWheelPresetSettings)
    rear: PointerProperty(type=CarWheelPresetSettings)
    wheels: CollectionProperty(type=CarWheelPresetSettings)


class CarExporterSettings(PropertyGroup):
    is_configured: BoolProperty(name="Configured", default=False)
    car_id: StringProperty(
        name="Car ID",
        description="Stable package identifier used in filenames and game data",
        default="my_car",
    )
    package_version: StringProperty(
        name="Package Version",
        description="Explicit asset revision; increment when package contents change",
        default="1",
    )
    display_name: StringProperty(
        name="Display Name",
        description="Player-facing vehicle name shown in the game",
        default="My Car",
    )
    max_texture_size: EnumProperty(
        name="Maximum Texture Size",
        description="Maximum exported material-texture dimension",
        items=TEXTURE_SIZE_ITEMS,
        default=str(DEFAULT_MAX_TEXTURE_SIZE),
    )
    optimize_color_textures: BoolProperty(
        name="Compress Opaque Color Textures",
        description="Export unambiguous opaque color textures as JPEG while preserving alpha and data textures",
        default=True,
    )
    jpeg_quality: IntProperty(
        name="JPEG Quality",
        description="Quality used for optimized opaque color textures",
        default=DEFAULT_JPEG_QUALITY,
        min=1,
        max=100,
    )
    merge_meshes: BoolProperty(
        name="Merge Same-Material Meshes",
        description="On export, join meshes that share materials under the same wheel, camera or other moving node "
                    "into one node, so the game draws fewer objects. Colliders and referenced objects are kept",
        default=True,
    )
    car_class: EnumProperty(
        name="Class",
        description="Vehicle class used for display and multiplayer class matching",
        items=VEHICLE_CLASS_ITEMS,
        default=DEFAULT_VEHICLE_CLASS,
    )
    family: StringProperty(
        name="Family",
        description="Shared identifier of the stock car and its upgrade stages; empty exports the Car ID",
        default="",
    )
    stage: IntProperty(
        name="Stage",
        description="0 is the stock car; 1, 2, 3 and up are upgrade stages of the same family",
        default=0,
        min=0,
        max=MAX_CAR_STAGE,
    )
    unlock_price: IntProperty(
        name="Unlock Price",
        description="XP needed to unlock this car; 0 owns it from the start",
        default=0,
        min=0,
        max=MAX_UNLOCK_PRICE,
    )
    vehicle_tag_tarmac: BoolProperty(
        name="Tarmac",
        description="Mark this vehicle as suitable for tarmac tracks",
        default=True,
    )
    vehicle_tag_offroad: BoolProperty(
        name="Offroad",
        description="Mark this vehicle as suitable for off-road tracks",
        default=True,
    )
    abs_max_level: IntProperty(
        name="ABS Max Level",
        description="Highest player-selectable ABS level; preset levels are measured against this maximum",
        default=5,
        min=1,
        update=update_driver_assist_max_levels,
    )
    esc_max_level: IntProperty(
        name="ESC Max Level",
        description="Highest player-selectable ESC level; preset levels are measured against this maximum",
        default=5,
        min=1,
        update=update_driver_assist_max_levels,
    )
    traction_control_max_level: IntProperty(
        name="Traction Control Max Level",
        description="Highest player-selectable traction control level; preset levels are measured against this maximum",
        default=5,
        min=1,
        update=update_driver_assist_max_levels,
    )
    car_root_object: PointerProperty(
        name="Car Root",
        description="Root object containing the complete vehicle hierarchy",
        type=bpy.types.Object,
    )
    lods_enabled: BoolProperty(
        name="LODs",
        description="Export the levels found from mesh names ending in _LOD<n>; when off, only LOD0 and meshes "
                    "without the suffix export",
        default=False,
    )
    lod_levels: CollectionProperty(type=CarLodLevelSettings)
    ghost_lod: IntProperty(
        name="Ghost Default LOD",
        description="The finest level ghosts and multiplayer opponents show; coarser levels still take over "
                    "as they get smaller on screen",
        default=0,
        min=0,
    )
    ghost_shadow_object: PointerProperty(
        name="Shadow",
        description="Mesh under Car Root, outside wheels and other moving nodes, that casts the ghost's shadow while it shows its default LOD; "
                    "it never renders in the game",
        type=bpy.types.Object,
        poll=shadow_mesh_poll,
    )
    ghost_shadow_plane_object: PointerProperty(
        name="Shadow Plane",
        description="Flat mesh under Car Root, outside wheels and other moving nodes, textured with the ghost's top-down shadow; "
                    "the game lays it on the ground in place of the shadow at coarser levels",
        type=bpy.types.Object,
        poll=shadow_mesh_poll,
    )
    shadow_enabled: BoolProperty(
        name="Enable Custom Shadow",
        description="Cast the car's live shadow in the game from one shadow mesh instead of every part",
        default=False,
    )
    shadow_object: PointerProperty(
        name="Shadow Mesh",
        description="Mesh under Car Root, outside wheels and other moving nodes, that casts the car's shadow; it never renders in the game",
        type=bpy.types.Object,
        poll=shadow_mesh_poll,
    )
    ambient_shadow_object: PointerProperty(
        name="AO Plane",
        description="Flat mesh under Car Root, outside wheels and other moving nodes, textured with the car's blurred top-down outline; "
                    "the game keeps it on the ground under the car as its ambient shadow",
        type=bpy.types.Object,
        poll=shadow_mesh_poll,
    )
    armature_enabled: BoolProperty(
        name="Enable Armature",
        description="Export bone mappings that follow, aim and stretch between existing car attachments",
        default=False,
    )
    armature_object: PointerProperty(
        name="Object",
        description="Independent suspension armature inside Car Root",
        type=bpy.types.Object,
        poll=armature_object_poll,
    )
    armature_joints: CollectionProperty(type=CarArmatureJointSettings)
    center_of_mass_object: PointerProperty(
        name="Center of Mass",
        description="Helper object defining the vehicle's center of mass",
        type=bpy.types.Object,
    )
    steering_wheel_object: PointerProperty(
        name="Steering Wheel",
        description="Object visually rotated by player steering input",
        type=bpy.types.Object,
    )
    steering_wheel_spin_axis: EnumProperty(
        name="Steering Wheel Spin Axis",
        description="Steering wheel's local rotation axis",
        items=AXIS_ITEMS,
        default="y",
    )
    # Retained as hidden migration sources for blend files saved with preset schema 4.
    max_degrees_of_rotation: FloatProperty(default=540.0, min=90.0, max=2160.0, options={"HIDDEN"})
    headlights_material: PointerProperty(
        name="Headlights",
        description="Material of the headlamps: glows with the light switch",
        type=bpy.types.Material,
    )
    tail_material: PointerProperty(
        name="Tail Lights",
        description="Material of the tail lamps: glows with the light switch, and while braking at its Brake Lights emission",
        type=bpy.types.Material,
    )
    brake_material: PointerProperty(
        name="Brake Lights",
        description="Material of the brake lamps: glows while braking",
        type=bpy.types.Material,
    )
    reverse_material: PointerProperty(
        name="Reverse Lights",
        description="Material of the reverse lamps: glows in reverse gear",
        type=bpy.types.Material,
    )
    indicator_left_material: PointerProperty(
        name="Left Indicators",
        description="Material of the indicator lamps on the car's left side (Blender +X): flashes with the left "
                    "indicator or the hazard lights",
        type=bpy.types.Material,
    )
    indicator_right_material: PointerProperty(
        name="Right Indicators",
        description="Material of the indicator lamps on the car's right side (Blender -X): flashes with the right "
                    "indicator or the hazard lights",
        type=bpy.types.Material,
    )
    front_light_marker: PointerProperty(
        name="Front Lamp",
        description="Empty on one headlamp, its arrow (local +Z) aimed the way the headlight shines; the game "
                    "mirrors it to the other side and shines one beam from the centre line at its height",
        type=bpy.types.Object,
        poll=light_marker_poll,
    )
    rear_light_marker: PointerProperty(
        name="Rear Lamp",
        description="Empty on one tail lamp; the game mirrors it to the other side",
        type=bpy.types.Object,
        poll=light_marker_poll,
    )
    headlights_emissive_intensity: FloatProperty(name="Full Emission", default=10.0, min=0.0,
                                                 description="Headlamp glow with the light switch on")
    tail_emissive_intensity: FloatProperty(name="Tail Lights", default=10.0, min=0.0,
                                           description="Tail lamp glow with the light switch on")
    tail_brake_emissive_intensity: FloatProperty(name="Brake Lights", default=0.0, min=0.0,
                                                 description="Tail lamp glow added while braking; 0 leaves the tail "
                                                             "lamps to the light switch")
    brake_emissive_intensity: FloatProperty(name="Full Emission", default=10.0, min=0.0,
                                            description="Brake lamp glow while braking")
    reverse_emissive_intensity: FloatProperty(name="Full Emission", default=10.0, min=0.0,
                                              description="Reverse lamp glow in reverse gear")
    indicator_left_emissive_intensity: FloatProperty(name="Full Emission", default=10.0, min=0.0,
                                                     description="Left indicator lamp glow while it flashes on")
    indicator_right_emissive_intensity: FloatProperty(name="Full Emission", default=10.0, min=0.0,
                                                      description="Right indicator lamp glow while it flashes on")
    dashboard_screen_object: PointerProperty(
        name="Screen",
        description="Mesh object used as the in-game dashboard display",
        type=bpy.types.Object,
    )
    rpm_needle_action: PointerProperty(
        name="RPM Needle",
        description="Action that sweeps the tachometer needle from 0 RPM at its first frame to the car's Max RPM "
                    "at its last frame; only this and the speed needle's action export",
        type=bpy.types.Action,
    )
    speed_needle_action: PointerProperty(
        name="Speed Needle",
        description="Action that sweeps the speedometer needle from standstill at its first frame to the car's top "
                    "speed in top gear at Max RPM at its last frame; only this and the RPM needle's action export",
        type=bpy.types.Action,
    )
    wipers_action: PointerProperty(
        name="Wipers",
        description="Action of one full wiper cycle: at rest on its first frame, sweeping out and back, at rest on "
                    "its last frame; the game loops it while the wipers are on",
        type=bpy.types.Action,
    )
    windshield_material: PointerProperty(
        name="Windshield",
        description="Material of the windshield glass that the wipers clean: in rain the game puts raindrops on "
                    "it and the wipers clear them. Only this material gets raindrops",
        type=bpy.types.Material,
    )
    windshield_wipe_map: StringProperty(options={"HIDDEN"})
    windshield_wipe_map_fingerprint: StringProperty(options={"HIDDEN"})
    windshield_wipe_map_built: StringProperty(options={"HIDDEN"})
    show_wipe_map: BoolProperty(
        name="Show Wipe Map",
        description="Draw the saved wipe map on the windshield: how often a blade crosses each cell; while the "
                    "timeline plays, cells clear when a blade leaves them and turn wet again",
        default=False,
        update=lambda _self, _context: redraw_all_areas(),
    )
    roof_action: PointerProperty(
        name="Roof",
        description="Action that opens the roof: closed on its first frame, open on its last; the game plays it "
                    "forward to open and backward to close at the scene frame rate",
        type=bpy.types.Action,
    )
    # Retained as a hidden migration source for vehicle manifest version 6.
    down_force: FloatProperty(name="Downforce", default=3000.0)
    drag_per_downforce: FloatProperty(
        name="Drag per Downforce",
        description="Extra drag per unit of generated downforce, shared by all points; 0.2 adds 200 N of drag per 1000 N of downforce",
        default=0.2,
        min=0.0,
        precision=3,
    )
    air_drag: FloatProperty(
        name="Air Drag",
        description="Aerodynamic drag coefficient; higher values create more resistance as speed increases",
        default=0.5,
        min=0.0,
        max=1.0,
    )
    abs: FloatProperty(default=1.0, min=0.0, max=1.0, options={"HIDDEN"})
    esc: FloatProperty(default=0.0, min=0.0, max=1.0, options={"HIDDEN"})
    traction_control: FloatProperty(default=1.0, min=0.0, max=1.0, options={"HIDDEN"})
    # Retained as a hidden migration source for blend files saved with preset schema 3.
    max_steering_angle: FloatProperty(default=50.0, min=1.0, max=90.0, options={"HIDDEN"})
    use_custom_sounds: BoolProperty(
        name="Use Custom Sounds",
        description="Configure each vehicle sound to inherit the default, use a custom file, or be disabled",
        default=False,
    )
    sound_pitch_offset: IntProperty(
        name="Pitch Offset (cents)",
        description="Vehicle-wide engine sample pitch offset; 100 cents equals one semitone",
        default=0,
        min=-2400,
        max=2400,
    )
    body_colors: CollectionProperty(type=CarBodyColorSettings)
    active_body_color_index: IntProperty(name="Active Body Color", default=0, update=update_active_body_color)
    colliders: CollectionProperty(type=CarColliderSettings)
    down_force_points: CollectionProperty(type=CarDownForcePointSettings)
    wheels: CollectionProperty(type=CarWheelSettings)
    presets: CollectionProperty(type=CarPresetSettings)
    active_preset_index: IntProperty(name="Active Preset", default=0)
    preset_schema_version: IntProperty(default=0, options={"HIDDEN"})
    guide_length: FloatProperty(name="Guide Length", default=4.5, min=0.1, unit="LENGTH")
    guide_width: FloatProperty(name="Guide Width", default=2.0, min=0.1, unit="LENGTH")
    guide_wheelbase: FloatProperty(name="Wheelbase", default=2.7, min=0.1, unit="LENGTH")
    guide_track_width: FloatProperty(name="Track Width", default=1.65, min=0.1, unit="LENGTH")

    drive: EnumProperty(
        name="Drive",
        description="Wheels powered by the engine: all, front, or rear",
        items=(("awd", "AWD", ""), ("fwd", "FWD", ""), ("rwd", "RWD", "")),
        default="awd",
    )
    hp: FloatProperty(
        name="Power (hp) — Display Only",
        description="Rated engine power shown to players; the torque curve controls vehicle physics",
        default=590.0,
        min=1.0,
    )
    max_rpm: IntProperty(
        name="Max RPM",
        description="Maximum engine speed represented by the torque curve",
        default=8000,
        min=1,
    )
    idle_rpm: IntProperty(
        name="Idle RPM",
        description="Minimum running engine speed when the engine is idling",
        default=1000,
        min=1,
    )
    redline_rpm: IntProperty(
        name="Redline RPM",
        description="Engine speed marking the start of the redline range",
        default=7000,
        min=1,
    )
    rev_limit: IntProperty(
        name="Rev Limit",
        description="Engine speed where combustion torque is cut to prevent further revving",
        default=7900,
        min=1,
    )
    engine_inertia: FloatProperty(
        name="Engine Inertia (kg·m²)",
        description="Resistance to RPM changes; higher values make the engine rev more slowly",
        default=0.2,
        min=0.01,
    )
    engine_braking: FloatProperty(
        name="Engine Braking Factor",
        description="Unitless fraction of peak engine torque used for engine braking; 0.2 gives 20% at maximum RPM with zero throttle, decreasing toward idle or as throttle increases",
        default=0.2,
        min=0.0,
    )
    engine_friction_torque: FloatProperty(
        name="Friction Torque (N·m)",
        description="Internal engine drag; higher values make RPM fall faster when the throttle is released",
        default=70.0,
        min=0.0,
    )
    clutch_response: FloatProperty(
        name="Clutch Response (s⁻¹)",
        description="Rate at which the clutch synchronizes engine and wheel RPM; higher values engage faster and more sharply",
        default=12.0,
        min=0.0,
    )
    shift_cooldown: FloatProperty(
        name="Gear Change Cooldown (s)",
        description="Minimum time before another gear change is allowed; zero disables the delay",
        default=0.0,
        min=0.0,
        unit="TIME",
    )
    auto_blip: BoolProperty(
        name="Auto Blip",
        description="Allow the game auto-blip setting to operate for this vehicle",
        default=True,
    )
    auto_blip_duration: FloatProperty(
        name="Auto Blip Duration (s)",
        description="Maximum time allowed for clutch-open RPM matching during an automatic downshift blip",
        default=0.2,
        min=0.0,
        max=1.0,
        unit="TIME",
    )
    turbo_enabled: BoolProperty(
        name="Turbo Enabled",
        description="Enable turbo boost for this engine",
        default=True,
    )
    turbo_boost: FloatProperty(
        name="Turbo Boost (×)",
        description="Maximum turbo torque multiplier at full spool; 1.0 adds no boost",
        default=1.35,
        min=1.0,
        max=2.0,
    )
    turbo_boost_rpm: IntProperty(
        name="Full Boost RPM",
        description="Engine speed where full throttle gives full boost. Below it the boost is (RPM / Full Boost RPM) squared",
        default=4000,
        min=1,
    )
    turbo_spool_time: FloatProperty(
        name="Spool Time (s)",
        description="Time from opening the throttle to 90% boost at Full Boost RPM. After a lift the turbo slows down three times slower",
        default=1.15,
        min=0.0,
        soft_max=5.0,
        unit="TIME",
    )
    max_torque: FloatProperty(
        name="Maximum Torque (N·m)",
        description="Peak torque used to scale the editable torque curve",
        default=590.0,
        min=1.0,
    )
    torque_factor: FloatProperty(
        name="Torque Factor",
        description="Multiplier applied to drive and engine-braking torque before tire-force limits",
        default=1.0,
        min=0.01,
    )

    torque_1000: FloatProperty(name="1000 RPM", default=422)
    torque_2000: FloatProperty(name="2000 RPM", default=506)
    torque_3000: FloatProperty(name="3000 RPM", default=565)
    torque_4000: FloatProperty(name="4000 RPM", default=590)
    torque_5000: FloatProperty(name="5000 RPM", default=586)
    torque_6000: FloatProperty(name="6000 RPM", default=564)
    torque_7000: FloatProperty(name="7000 RPM", default=523)
    torque_8000: FloatProperty(name="8000 RPM", default=460)

    chase_camera_object: PointerProperty(
        name="Chase",
        description="Camera object used for the chase view",
        type=bpy.types.Object,
        poll=camera_object_poll,
        update=update_chase_camera_object,
    )
    cockpit_camera_object: PointerProperty(
        name="Cockpit",
        description="Camera object used for the cockpit view",
        type=bpy.types.Object,
        poll=camera_object_poll,
        update=update_cockpit_camera_object,
    )
    hood_camera_object: PointerProperty(
        name="Hood",
        description="Camera object used for the hood view",
        type=bpy.types.Object,
        poll=camera_object_poll,
        update=update_hood_camera_object,
    )
    roof_camera_object: PointerProperty(
        name="Roof",
        description="Camera object used for the roof view",
        type=bpy.types.Object,
        poll=camera_object_poll,
        update=update_roof_camera_object,
    )
    chase_fov: FloatProperty(name="Chase FOV", default=39.5)
    cockpit_fov: FloatProperty(name="Cockpit FOV", default=32.3)
    hood_fov: FloatProperty(name="Hood FOV", default=44.1)
    roof_fov: FloatProperty(name="Roof FOV", default=44.1)
    chase_target_distance: FloatProperty(
        name="Target Distance",
        description="Distance in metres from the chase camera to its viewing target",
        default=5.0,
        min=0.01,
        update=update_chase_target_distance,
    )
    cockpit_target_distance: FloatProperty(
        name="Target Distance",
        description="Distance in metres from the cockpit camera to its viewing target",
        default=1.0,
        min=0.01,
        update=update_cockpit_target_distance,
    )
    hood_target_distance: FloatProperty(
        name="Target Distance",
        description="Distance in metres from the hood camera to its viewing target",
        default=2.0,
        min=0.01,
        update=update_hood_target_distance,
    )
    roof_target_distance: FloatProperty(
        name="Target Distance",
        description="Distance in metres from the roof camera to its viewing target",
        default=2.0,
        min=0.01,
        update=update_roof_target_distance,
    )
    sound_tranny_on: PointerProperty(
        name="Transmission On",
        description="Transmission sound datablock played while engine torque is applied",
        type=bpy.types.Sound,
    )
    sound_tranny_on_enabled: BoolProperty(
        name="Transmission On Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_tranny_off: PointerProperty(
        name="Transmission Off",
        description="Transmission sound datablock played while coasting or using engine braking",
        type=bpy.types.Sound,
    )
    sound_tranny_off_enabled: BoolProperty(
        name="Transmission Off Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_idle: PointerProperty(
        name="Idle",
        description="Engine sound datablock used near idle RPM",
        type=bpy.types.Sound,
    )
    sound_idle_enabled: BoolProperty(
        name="Idle Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_idle_rpm: IntProperty(
        name="RPM",
        description="Reference engine speed for pitching the idle sample",
        default=1000,
        min=1,
    )
    sound_idle_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the idle sound",
        default=0.4,
        min=0.0,
        soft_max=1.0,
    )
    sound_on_mid: PointerProperty(
        name="On Mid",
        description="Mid-RPM engine sound datablock used while throttle is applied",
        type=bpy.types.Sound,
    )
    sound_on_mid_enabled: BoolProperty(
        name="On Mid Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_on_mid_rpm: IntProperty(
        name="RPM",
        description="Reference engine speed for pitching the on mid sample",
        default=1000,
        min=1,
    )
    sound_on_mid_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the on mid sound",
        default=0.4,
        min=0.0,
        soft_max=1.0,
    )
    sound_off_mid: PointerProperty(
        name="Off Mid",
        description="Mid-RPM engine sound datablock used while the throttle is released",
        type=bpy.types.Sound,
    )
    sound_off_mid_enabled: BoolProperty(
        name="Off Mid Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_off_mid_rpm: IntProperty(
        name="RPM",
        description="Reference engine speed for pitching the off mid sample",
        default=1000,
        min=1,
    )
    sound_off_mid_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the off mid sound",
        default=0.3,
        min=0.0,
        soft_max=1.0,
    )
    sound_on_high: PointerProperty(
        name="On High",
        description="High-RPM engine sound datablock used while throttle is applied",
        type=bpy.types.Sound,
    )
    sound_on_high_enabled: BoolProperty(
        name="On High Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_on_low: PointerProperty(
        name="On Low",
        description="Low-RPM engine sound datablock used while throttle is applied",
        type=bpy.types.Sound,
    )
    sound_on_low_enabled: BoolProperty(
        name="On Low Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_off_high: PointerProperty(
        name="Off High",
        description="High-RPM engine sound datablock used while the throttle is released",
        type=bpy.types.Sound,
    )
    sound_off_high_enabled: BoolProperty(
        name="Off High Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_off_low: PointerProperty(
        name="Off Low",
        description="Low-RPM engine sound datablock used while the throttle is released",
        type=bpy.types.Sound,
    )
    sound_off_low_enabled: BoolProperty(
        name="Off Low Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_limiter: PointerProperty(
        name="Limiter",
        description="Sound datablock played while the engine is touching the rev limiter",
        type=bpy.types.Sound,
    )
    sound_limiter_enabled: BoolProperty(
        name="Limiter Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_turbo: PointerProperty(
        name="Turbo",
        description="Turbo whine loop; its pitch follows the turbo speed and its volume follows the turbo speed and boost",
        type=bpy.types.Sound,
    )
    sound_turbo_enabled: BoolProperty(
        name="Turbo Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_turbo_blow: PointerProperty(
        name="Turbo Blow",
        description="Blow-off sound datablock played when the throttle closes under boost; less boost plays it higher and shorter",
        type=bpy.types.Sound,
    )
    sound_turbo_blow_enabled: BoolProperty(
        name="Turbo Blow Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_backfire: PointerProperty(
        name="Backfire",
        description="Exhaust pop sound datablock: a weak pop within its first 0.24 s followed by a strong pop. Plays on high-rev throttle lifts, loaded upshifts and the rev limiter",
        type=bpy.types.Sound,
    )
    sound_backfire_enabled: BoolProperty(
        name="Backfire Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_traction_control: PointerProperty(
        name="Traction Control",
        description="Engine stutter loop played while traction control cuts power; its pitch and speed follow engine RPM",
        type=bpy.types.Sound,
    )
    sound_traction_control_enabled: BoolProperty(
        name="Traction Control Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_traction_control_rpm: IntProperty(
        name="RPM",
        description="Reference engine speed for pitching the traction control sample",
        default=4000,
        min=1,
    )
    sound_engine_start: PointerProperty(
        name="Engine Start",
        description="Starter sound datablock played while the engine is starting",
        type=bpy.types.Sound,
    )
    sound_engine_start_enabled: BoolProperty(
        name="Engine Start Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_engine_start_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the engine start sound",
        default=0.8,
        min=0.0,
        soft_max=1.0,
    )
    sound_gear_grinding: PointerProperty(
        name="Gear Grinding",
        description="Sound datablock played when a gear shift is rejected",
        type=bpy.types.Sound,
    )
    sound_gear_grinding_enabled: BoolProperty(
        name="Gear Grinding Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_gear_grinding_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the gear grinding sound",
        default=0.8,
        min=0.0,
        soft_max=1.0,
    )
    sound_gear_change: PointerProperty(
        name="Gear Change",
        description="Sound datablock played each time the gear changes",
        type=bpy.types.Sound,
    )
    sound_gear_change_enabled: BoolProperty(
        name="Gear Change Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_gear_change_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the gear change sound",
        default=1.0,
        min=0.0,
        soft_max=1.0,
    )
    sound_brake_squeal: PointerProperty(
        name="Brake Squeal",
        description="Brake sound datablock played while rolling slowly to a stop under light braking",
        type=bpy.types.Sound,
    )
    sound_brake_squeal_enabled: BoolProperty(
        name="Brake Squeal Enabled",
        description="Use the default sound when no datablock is assigned, use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_brake_squeal_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the brake squeal sound",
        default=0.5,
        min=0.0,
        soft_max=1.0,
    )
    sound_horn: PointerProperty(
        name="Horn",
        description="Horn sound datablock looped while the horn is held; leave empty to use the game's default horn",
        type=bpy.types.Sound,
    )
    sound_horn_enabled: BoolProperty(
        name="Horn Enabled",
        description="Use the assigned custom sound, or turn off to disable it",
        default=True,
    )
    sound_horn_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the horn sound",
        default=1.0,
        min=0.0,
        soft_max=1.0,
    )
    sound_tranny_on_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the transmission-on sound",
        default=0.6,
        min=0.0,
        soft_max=1.0,
    )
    sound_tranny_off_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the transmission-off sound",
        default=0.1,
        min=0.0,
        soft_max=1.0,
    )
    sound_on_high_rpm: IntProperty(
        name="RPM",
        description="Reference engine speed for pitching the high-RPM throttle-on sample",
        default=1000,
        min=1,
    )
    sound_on_high_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the high-RPM throttle-on sound",
        default=0.5,
        min=0.0,
        soft_max=1.0,
    )
    sound_on_low_rpm: IntProperty(
        name="RPM",
        description="Reference engine speed for pitching the low-RPM throttle-on sample",
        default=1000,
        min=1,
    )
    sound_on_low_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the low-RPM throttle-on sound",
        default=0.4,
        min=0.0,
        soft_max=1.0,
    )
    sound_off_high_rpm: IntProperty(
        name="RPM",
        description="Reference engine speed for pitching the high-RPM throttle-off sample",
        default=1000,
        min=1,
    )
    sound_off_high_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the high-RPM throttle-off sound",
        default=0.3,
        min=0.0,
        soft_max=1.0,
    )
    sound_off_low_rpm: IntProperty(
        name="RPM",
        description="Reference engine speed for pitching the low-RPM throttle-off sample",
        default=1000,
        min=1,
    )
    sound_off_low_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the low-RPM throttle-off sound",
        default=0.3,
        min=0.0,
        soft_max=1.0,
    )
    sound_limiter_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the rev-limiter sound",
        default=0.4,
        min=0.0,
        soft_max=1.0,
    )
    sound_turbo_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the turbo whine",
        default=2.5,
        min=0.0,
        soft_max=3.0,
    )
    sound_turbo_blow_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the turbo blow-off sound",
        default=0.36,
        min=0.0,
        soft_max=1.0,
    )
    sound_backfire_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the backfire sound",
        default=5.0,
        min=0.0,
        soft_max=10.0,
    )
    sound_traction_control_volume: FloatProperty(
        name="Volume",
        description="Playback volume multiplier for the traction-control sound",
        default=3.0,
        min=0.0,
        soft_max=10.0,
    )
    sound_idle_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_off_low_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_off_mid_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_off_high_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_on_low_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_on_mid_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_on_high_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_tranny_off_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_tranny_on_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_limiter_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_turbo_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_turbo_blow_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_backfire_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_traction_control_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_engine_start_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_gear_grinding_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_gear_change_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_brake_squeal_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )
    sound_horn_override_volume: BoolProperty(
        name="Override Volume",
        description="Use this volume instead of the default volume",
        default=False,
    )


def clear_configuration_settings(settings):
    for _key, prop, _name, _label in LIGHT_MARKERS:
        marker = getattr(settings, prop)
        setattr(settings, prop, None)
        if marker and marker.get(LIGHT_MARKER_PROP):
            bpy.data.objects.remove(marker, do_unlink=True)
    center_of_mass = settings.center_of_mass_object
    if center_of_mass and center_of_mass.get(CENTER_OF_MASS_HELPER_PROP):
        bpy.data.objects.remove(center_of_mass, do_unlink=True)
    for point in settings.down_force_points:
        helper = point.object_ref
        if helper and helper.get(DOWNFORCE_HELPER_PROP):
            bpy.data.objects.remove(helper, do_unlink=True)
    settings.is_configured = False
    settings.car_id = ""
    settings.package_version = "1"
    settings.display_name = ""
    settings.max_texture_size = str(DEFAULT_MAX_TEXTURE_SIZE)
    settings.optimize_color_textures = True
    settings.jpeg_quality = DEFAULT_JPEG_QUALITY
    settings.merge_meshes = True
    settings.car_class = DEFAULT_VEHICLE_CLASS
    settings.family = ""
    settings.stage = 0
    settings.unlock_price = 0
    settings.vehicle_tag_tarmac = False
    settings.vehicle_tag_offroad = False
    settings.abs_max_level = 5
    settings.esc_max_level = 5
    settings.traction_control_max_level = 5
    settings.car_root_object = None
    settings.lods_enabled = False
    settings.lod_levels.clear()
    settings.ghost_lod = 0
    settings.ghost_shadow_object = None
    settings.ghost_shadow_plane_object = None
    settings.shadow_enabled = False
    settings.shadow_object = None
    settings.ambient_shadow_object = None
    settings.armature_enabled = False
    settings.armature_object = None
    settings.armature_joints.clear()
    settings.center_of_mass_object = None
    settings.steering_wheel_object = None
    settings.steering_wheel_spin_axis = "y"
    settings.max_degrees_of_rotation = 540.0
    settings.body_colors.clear()
    settings.active_body_color_index = 0
    for _role, prefix, _label in LIGHT_ROLES:
        setattr(settings, f"{prefix}_material", None)
    for _key, prefix in LIGHT_EMISSIONS:
        setattr(settings, f"{prefix}_emissive_intensity", 0.0 if prefix == "tail_brake" else 10.0)
    settings.dashboard_screen_object = None
    settings.rpm_needle_action = None
    settings.speed_needle_action = None
    settings.wipers_action = None
    settings.windshield_material = None
    settings.windshield_wipe_map = ""
    settings.windshield_wipe_map_fingerprint = ""
    settings.windshield_wipe_map_built = ""
    settings.show_wipe_map = False
    settings.roof_action = None
    settings.colliders.clear()
    settings.down_force_points.clear()
    settings.wheels.clear()
    settings.presets.clear()
    settings.active_preset_index = 0
    settings.preset_schema_version = 0
    settings.down_force = 0.0
    settings.drag_per_downforce = 0.2
    settings.air_drag = 0.0
    settings.abs = 0.0
    settings.esc = 0.0
    settings.traction_control = 0.0
    settings.max_steering_angle = 1.0
    settings.use_custom_sounds = False
    settings.sound_pitch_offset = 0
    settings.drive = "awd"
    settings.hp = 1.0
    settings.max_rpm = 1
    settings.idle_rpm = 1
    settings.redline_rpm = 1
    settings.rev_limit = 1
    settings.engine_inertia = 0.01
    settings.engine_braking = 0.2
    settings.engine_friction_torque = 0.0
    settings.clutch_response = 0.0
    settings.shift_cooldown = 0.0
    settings.auto_blip = False
    settings.auto_blip_duration = 0.0
    settings.turbo_enabled = False
    settings.turbo_boost = 1.0
    settings.turbo_boost_rpm = 4000
    settings.turbo_spool_time = 1.15
    settings.max_torque = 1.0
    settings.torque_factor = 0.01
    for rpm in (1000, 2000, 3000, 4000, 5000, 6000, 7000, 8000):
        setattr(settings, f"torque_{rpm}", 0.0)
    for prefix in CAMERA_PREFIXES:
        setattr(settings, f"{prefix}_camera_object", None)
        setattr(settings, f"{prefix}_fov", 0.0)
        setattr(settings, f"{prefix}_target_distance", 0.01)
    for slot, meta in SOUND_SLOTS.items():
        setattr(settings, f"sound_{slot}_enabled", True)
        setattr(settings, f"sound_{slot}", None)
        setattr(settings, f"sound_{slot}_override_volume", False)
        setattr(settings, f"sound_{slot}_volume", meta["volume"])
        if slot in SOUND_RPM_SLOTS:
            setattr(settings, f"sound_{slot}_rpm", meta["rpm"])
    settings.guide_length = 4.5
    settings.guide_width = 2.0
    settings.guide_wheelbase = 2.7
    settings.guide_track_width = 1.65
    remove_size_guide()


def initialize_configuration_settings(settings):
    clear_configuration_settings(settings)
    settings.is_configured = True
    settings.car_id = "my_car"
    settings.package_version = "1"
    settings.display_name = "My Car"
    settings.max_texture_size = str(DEFAULT_MAX_TEXTURE_SIZE)
    settings.optimize_color_textures = True
    settings.jpeg_quality = DEFAULT_JPEG_QUALITY
    settings.merge_meshes = True
    settings.car_class = DEFAULT_VEHICLE_CLASS
    settings.family = ""
    settings.stage = 0
    settings.unlock_price = 0
    settings.vehicle_tag_tarmac = True
    settings.vehicle_tag_offroad = True
    settings.abs_max_level = 5
    settings.esc_max_level = 5
    settings.traction_control_max_level = 5
    settings.down_force = 3000.0
    settings.drag_per_downforce = 0.2
    settings.air_drag = 0.5
    settings.abs = 1.0
    settings.esc = 0.0
    settings.traction_control = 1.0
    settings.max_steering_angle = 50.0
    settings.max_degrees_of_rotation = 540.0
    settings.drive = "awd"
    settings.hp = 590.0
    settings.max_rpm = 8000
    settings.idle_rpm = 1000
    settings.redline_rpm = 7000
    settings.rev_limit = 7900
    settings.engine_inertia = 0.2
    settings.engine_braking = 0.2
    settings.engine_friction_torque = 70.0
    settings.clutch_response = 12.0
    settings.shift_cooldown = 0.0
    settings.auto_blip = True
    settings.auto_blip_duration = 0.2
    settings.turbo_enabled = True
    settings.turbo_boost = 1.35
    settings.turbo_boost_rpm = 4000
    settings.turbo_spool_time = 1.15
    settings.max_torque = 590.0
    settings.torque_factor = 1.0
    for rpm, value in {
        1000: 422.292,
        2000: 506.974,
        3000: 565.453,
        4000: 590.0,
        5000: 586.53,
        6000: 564.822,
        7000: 523.597,
        8000: 460.2,
    }.items():
        setattr(settings, f"torque_{rpm}", value)
    settings.chase_fov = 39.500591632003015
    settings.cockpit_fov = 32.268804142808847
    settings.hood_fov = 44.095897188516894
    settings.roof_fov = 44.095897188516894
    settings.chase_target_distance = 5.0
    settings.cockpit_target_distance = 1.0
    settings.hood_target_distance = 2.0
    settings.roof_target_distance = 2.0
    reset_torque_curve_node()
    ensure_default_wheels(settings)
    ensure_default_presets(settings)
    preset = active_preset(settings)
    if preset:
        preset.front.caster = 6.0
        preset.rear.caster = 0.0
        settings.preset_schema_version = 8
    create_size_guide(settings)


def wheel_config(wheel):
    config = {
        "steering": bool(wheel.steering),
        "mount": {
            "obj": object_config_name(wheel.suspension_ref),
        },
        "joint": {
            "obj": object_config_name(wheel.hub_ref),
        },
        "spin": {
            "obj": object_config_name(wheel.wheel_ref),
            "upLocalAxis": BLENDER_AXIS_TO_GAME[wheel.up_local_axis],
            "spinLocalAxis": BLENDER_AXIS_TO_GAME[wheel.spin_local_axis],
            "radius": wheel.radius,
            "width": wheel.width,
            "sectionHeight": wheel.section_height,
        },
    }
    if wheel.pivot_ref:
        config["pivot"] = {
            "obj": object_config_name(wheel.pivot_ref),
            "tilt": bool(wheel.pivot_tilt),
        }
    return config


def build_wheels_config(settings):
    ensure_default_wheels(settings)
    wheels = {}
    for wheel in settings.wheels:
        wheels.setdefault(wheel.group, {})[wheel.key] = wheel_config(wheel)
    return wheels


def wheel_preset_config(wheel):
    return {
        "tireType": wheel.tire_type,
        "pressure": wheel.pressure,
        "camber": wheel.camber,
        "caster": wheel.caster,
        "toe": wheel.toe,
        "suspensionOffset": wheel.suspension_offset,
        "bumpTravel": wheel.bump_travel,
        "droopTravel": wheel.droop_travel,
        "suspensionStiffness": wheel.suspension_stiffness,
        "dampingBump": wheel.damping_bump,
        "dampingRebound": wheel.damping_rebound,
        "maxBrakeForce": wheel.max_brake_force,
        "gripFactor": wheel.grip_factor,
    }


def build_differential_config(preset, drive):
    values = {key: getattr(preset, prop) for key, prop, _default in DIFFERENTIAL_FIELDS}
    if drive.lower() == "fwd":
        values.update(rearAccelLock=0.0, rearDecelLock=0.0, centerBalance=1.0, centerLock=0.0)
    elif drive.lower() == "rwd":
        values.update(frontAccelLock=0.0, frontDecelLock=0.0, centerBalance=0.0, centerLock=0.0)
    return values


def build_presets_config(settings):
    ensure_default_presets(settings)
    return [
        {
            "id": preset.preset_id,
            "name": preset.display_name,
            "maxSteeringAngle": preset.max_steering_angle,
            "roadWheelCurve": preset.road_wheel_curve,
            "ackermann": preset.ackermann,
            "maxDegreesOfRotation": preset.max_degrees_of_rotation,
            "antiRollBars": {
                "front": preset.front_anti_roll_bar_stiffness,
                "rear": preset.rear_anti_roll_bar_stiffness,
            },
            "absLevel": preset.abs_level,
            "escLevel": preset.esc_level,
            "tractionControlLevel": preset.traction_control_level,
            "brakeBias": preset.brake_bias,
            "differential": build_differential_config(preset, settings.drive),
            "gearing": {
                "finalDriveRatio": preset.final_drive_ratio,
                "gearRatios": {
                    **{"0": 0, "-1": preset.reverse_ratio},
                    **{
                        str(index): getattr(preset, f"gear_{index}")
                        for index in range(1, preset.forward_gear_count + 1)
                    },
                },
            },
            "wheels": {
                group: {
                    key: wheel_preset_config(getattr(preset, group))
                    for key in ("l", "r")
                }
                for group in ("front", "rear")
            },
        }
        for preset in settings.presets
    ]


def sample_torque_curve(settings):
    max_rpm = max(1000, settings.max_rpm)
    sample_step = 1000
    torque_curve = {}

    sample_rpms = list(range(sample_step, max_rpm + 1, sample_step))
    if sample_rpms[-1] != max_rpm:
        sample_rpms.append(max_rpm)
    for rpm in sample_rpms:
        torque_curve[str(rpm)] = round(max(0, evaluate_torque_curve(rpm / max_rpm) * settings.max_torque), 3)

    return torque_curve


def default_torque_points():
    return [
        (0.125, 422.0 / 590.0),
        (0.250, 506.0 / 590.0),
        (0.375, 565.0 / 590.0),
        (0.500, 590.0 / 590.0),
        (0.625, 586.0 / 590.0),
        (0.750, 564.0 / 590.0),
        (0.875, 523.0 / 590.0),
        (1.000, 460.0 / 590.0),
    ]


def get_torque_curve_node(create=True):
    tree = bpy.data.node_groups.get(TORQUE_CURVE_NODE_GROUP)
    if tree is None:
        if not create:
            return None
        tree = bpy.data.node_groups.new(name=TORQUE_CURVE_NODE_GROUP, type="ShaderNodeTree")

    if create:
        # The curve node group is an internal data store and is not linked to a
        # material. Keep it when saving the blend file despite having no users.
        tree.use_fake_user = True

    node = tree.nodes.get(TORQUE_CURVE_NODE)
    if node is None:
        if not create:
            return None
        node = tree.nodes.new("ShaderNodeFloatCurve")
        node.name = TORQUE_CURVE_NODE
        node.label = TORQUE_CURVE_NODE
        reset_torque_curve_node(node)

    return node


def reset_torque_curve_node(node=None):
    node = node or get_torque_curve_node()
    mapping = node.mapping
    mapping.initialize()
    mapping.use_clip = True
    mapping.clip_min_x = 0.0
    mapping.clip_max_x = 1.0
    mapping.clip_min_y = 0.0
    mapping.clip_max_y = 1.0

    curve = mapping.curves[0]
    while len(curve.points) > 2:
        curve.points.remove(curve.points[-2])

    points = default_torque_points()
    curve.points[0].location = points[0]
    curve.points[-1].location = points[-1]
    for x, y in points[1:-1]:
        curve.points.new(x, y)

    mapping.update()


def evaluate_torque_curve(rpm_ratio):
    node = get_torque_curve_node()
    mapping = node.mapping
    curve = mapping.curves[0]
    rpm_ratio = max(0.0, min(1.0, rpm_ratio))
    result = mapping.evaluate(curve, rpm_ratio)
    return max(0.0, min(1.0, result))


def initialize_car_exporter_defaults():
    try:
        get_torque_curve_node()
        for scene in bpy.data.scenes:
            if hasattr(scene, "car_exporter"):
                ensure_default_wheels(scene.car_exporter)
                ensure_default_presets(scene.car_exporter)
    except AttributeError:
        return 0.2
    return None


def apply_imported_torque_curve(settings, torque_curve):
    node = get_torque_curve_node()
    mapping = node.mapping
    mapping.initialize()
    mapping.use_clip = True
    mapping.clip_min_x = 0.0
    mapping.clip_max_x = 1.0
    mapping.clip_min_y = 0.0
    mapping.clip_max_y = 1.0

    curve = mapping.curves[0]
    while len(curve.points) > 2:
        curve.points.remove(curve.points[-2])

    max_rpm = max(1000, settings.max_rpm)
    max_torque = max(settings.max_torque, 1.0)
    points = [
        (min(max(int(rpm) / max_rpm, 0.0), 1.0), min(max(float(torque) / max_torque, 0.0), 1.0))
        for rpm, torque in sorted(torque_curve.items(), key=lambda item: int(item[0]))
    ]
    if len(points) < 2:
        points = default_torque_points()

    curve.points[0].location = points[0]
    curve.points[-1].location = points[-1]
    for x, y in points[1:-1]:
        curve.points.new(x, y)

    mapping.update()


def shortest_float32(value):
    """Return the shortest decimal for float32-exact values, such as Blender float properties."""
    try:
        single = struct.unpack("<f", struct.pack("<f", value))[0]
    except OverflowError:
        return value
    if single != value:
        return value
    for digits in range(1, 10):
        candidate = float(f"{value:.{digits}g}")
        if struct.unpack("<f", struct.pack("<f", candidate))[0] == single:
            return candidate
    return value


def compact_manifest_floats(value):
    if isinstance(value, float):
        return shortest_float32(value)
    if isinstance(value, dict):
        return {key: compact_manifest_floats(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [compact_manifest_floats(item) for item in value]
    return value


def build_manifest(settings, lod_object_names=None):
    sounds = {"pitchOffset": settings.sound_pitch_offset}
    if settings.use_custom_sounds:
        for slot in SOUND_SLOTS:
            if not getattr(settings, f"sound_{slot}_enabled"):
                sounds[slot] = None
                continue
            sound = getattr(settings, f"sound_{slot}")
            if sound is None:
                sounds[slot] = {}
                if getattr(settings, f"sound_{slot}_override_volume"):
                    sounds[slot]["volume"] = getattr(settings, f"sound_{slot}_volume")
                continue
            sounds[slot] = {"source": sound_export_name(sound, slot)}
            rpm = sound_reference_rpm(settings, slot)
            if rpm is not None:
                sounds[slot]["rpm"] = rpm
            if getattr(settings, f"sound_{slot}_override_volume"):
                sounds[slot]["volume"] = getattr(settings, f"sound_{slot}_volume")

    lights = build_lights_config(settings)

    dashboard = {}
    if settings.dashboard_screen_object:
        dashboard["screen"] = {"obj": object_config_name(settings.dashboard_screen_object)}
    if settings.rpm_needle_action:
        dashboard["rpmNeedle"] = {"animation": settings.rpm_needle_action.name}
    if settings.speed_needle_action:
        dashboard["speedNeedle"] = {"animation": settings.speed_needle_action.name}

    animations = {key: {"animation": action.name} for key, action in car_animation_picks(settings) if action}
    windshield = windshield_manifest_config(settings)
    if windshield:
        animations["wipers"]["windshield"] = windshield

    body = {
        "obj": object_config_name(settings.car_root_object),
        "centerOfMass": object_config_name(settings.center_of_mass_object),
        "colliders": [collider_config(collider) for collider in settings.colliders],
        "downForcePoints": [
            {
                "name": downforce_point_display_name(point, index),
                "position": blender_position_to_game(
                    relative_to_car(settings.car_root_object, point.object_ref)
                ),
                "maxForce": point.max_force,
            }
            for index, point in enumerate(settings.down_force_points)
        ],
        "airDrag": settings.air_drag,
        "dragPerDownforce": settings.drag_per_downforce,
    }
    if settings.body_colors:
        body["colors"] = [
            {
                "name": body_color.display_name.strip(),
                "material": body_color.material.name,
                "swatch": body_color_swatch(body_color),
            }
            for body_color in settings.body_colors
        ]

    manifest = {
        "version": 8,
        "id": settings.car_id,
        "packageVersion": settings.package_version,
        "model": f"{settings.car_id}.glb",
        "lods": build_lods_config(settings, lod_object_names),
        "ghost": build_ghost_config(settings),
        "shadow": build_shadow_config(settings),
        "ambientShadow": build_ambient_shadow_config(settings),
        "displayName": settings.display_name,
        "class": settings.car_class,
        "family": car_family(settings),
        "stage": settings.stage,
        "unlockPrice": settings.unlock_price,
        "trackTypes": [
            tag
            for tag, enabled in (
                ("tarmac", settings.vehicle_tag_tarmac),
                ("offroad", settings.vehicle_tag_offroad),
            )
            if enabled
        ],
        "type": "car",
        "engine": {
            "hp": settings.hp,
            "drive": settings.drive,
            "maxRPM": settings.max_rpm,
            "idleRPM": settings.idle_rpm,
            "redlineRPM": settings.redline_rpm,
            "revLimit": settings.rev_limit,
            "inertia": settings.engine_inertia,
            "engineBraking": settings.engine_braking,
            "frictionTorque": settings.engine_friction_torque,
            "clutchResponse": settings.clutch_response,
            "shiftCooldown": settings.shift_cooldown,
            "autoBlip": settings.auto_blip,
            "autoBlipDuration": settings.auto_blip_duration,
            "torqueFactor": settings.torque_factor,
            "torqueCurve": sample_torque_curve(settings),
            "turbo": {
                "enabled": settings.turbo_enabled,
                "boost": settings.turbo_boost,
                "boostRpm": settings.turbo_boost_rpm,
                "spoolTime": settings.turbo_spool_time,
            },
        },
        "body": body,
        "wheels": build_wheels_config(settings),
        "driverAssists": {
            "abs": {"maxLevel": settings.abs_max_level},
            "esc": {"maxLevel": settings.esc_max_level},
            "tractionControl": {"maxLevel": settings.traction_control_max_level},
        },
        "presets": build_presets_config(settings),
        "steeringWheel": {
            "obj": object_config_name(settings.steering_wheel_object),
            "spinLocalAxis": BLENDER_AXIS_TO_GAME[settings.steering_wheel_spin_axis],
        },
        "lights": lights,
        "cameras": {
            "chase_cam": {
                "obj": object_config_name(settings.chase_camera_object),
                "fov": camera_fov(settings, "chase"),
            },
            "cockpit_cam": {
                "obj": object_config_name(settings.cockpit_camera_object),
                "fov": camera_fov(settings, "cockpit"),
            },
            "hood_cam": {
                "obj": object_config_name(settings.hood_camera_object),
                "fov": camera_fov(settings, "hood"),
            },
            "roof_cam": {
                "obj": object_config_name(settings.roof_camera_object),
                "fov": camera_fov(settings, "roof"),
            },
        },
        "sounds": sounds,
    }
    if dashboard:
        manifest["dashboard"] = dashboard
    if animations:
        manifest["animations"] = animations
    armature = build_armature_config(settings)
    if armature is not None:
        manifest["armature"] = armature
    return manifest


def show_validation_popup(context, errors, warnings):
    title = "Car Validation Failed" if errors else "Car Validation Passed"
    icon = "ERROR" if errors else ("ERROR" if warnings else "CHECKMARK")

    def draw_popup(self, _context):
        layout = self.layout
        if errors:
            layout.label(text=f"Errors: {len(errors)}")
            for message in errors:
                layout.label(text=message, icon="ERROR")
        else:
            layout.label(text="No errors", icon="CHECKMARK")

        if warnings:
            layout.separator()
            layout.label(text=f"Warnings: {len(warnings)}")
            for message in warnings:
                layout.label(text=message, icon="ERROR")

    context.window_manager.popup_menu(draw_popup, title=title, icon=icon)


EXPORT_RESULT_SECONDS = 4.0
EXPORT_PROGRESS_SPACES = (
    "SpaceView3D", "SpaceProperties", "SpaceOutliner", "SpaceImageEditor", "SpaceNodeEditor",
    "SpaceTextEditor", "SpaceSequenceEditor", "SpaceGraphEditor", "SpaceDopeSheetEditor",
    "SpaceNLA", "SpaceClipEditor", "SpaceInfo", "SpaceConsole", "SpaceFileBrowser",
    "SpacePreferences", "SpaceSpreadsheet",
)
EXPORT_PROGRESS_COLORS = {
    "RUNNING": (0.28, 0.52, 0.90, 1.0),
    "SUCCESS": (0.30, 0.70, 0.36, 1.0),
    "FAILED": (0.82, 0.30, 0.30, 1.0),
    "CANCELLED": (0.75, 0.60, 0.25, 1.0),
}
EXPORT_PROGRESS_TITLES = {
    "RUNNING": "Exporting Car",
    "SUCCESS": "Export Complete",
    "FAILED": "Export Failed",
    "CANCELLED": "Export Cancelled",
}
GHOST_SHADOW_PROGRESS_TITLES = {
    "RUNNING": "Refreshing Ghost Shadow",
    "SUCCESS": "Ghost Shadow Refreshed",
    "FAILED": "Ghost Shadow Refresh Failed",
    "CANCELLED": "Ghost Shadow Refresh Cancelled",
}
AMBIENT_SHADOW_PROGRESS_TITLES = {
    "RUNNING": "Refreshing Ambient Shadow",
    "SUCCESS": "Ambient Shadow Refreshed",
    "FAILED": "Ambient Shadow Refresh Failed",
    "CANCELLED": "Ambient Shadow Refresh Cancelled",
}
export_progress_state = {
    "status": None, "fraction": 0.0, "message": "", "detail": "", "handlers": [], "titles": EXPORT_PROGRESS_TITLES,
}


def export_progress_active():
    return export_progress_state["status"] is not None


def redraw_all_areas():
    window_manager = bpy.context.window_manager
    for window in window_manager.windows if window_manager else ():
        for area in window.screen.areas:
            area.tag_redraw()


def update_export_progress(status=None, fraction=None, message=None, detail=None):
    state = export_progress_state
    if not state["handlers"]:
        for space_name in EXPORT_PROGRESS_SPACES:
            space = getattr(bpy.types, space_name, None)
            if space:
                handler = space.draw_handler_add(draw_export_progress, (), "WINDOW", "POST_PIXEL")
                state["handlers"].append((space, handler))
    for key, value in (("status", status), ("fraction", fraction), ("message", message), ("detail", detail)):
        if value is not None:
            state[key] = value
    redraw_all_areas()


def hide_export_progress():
    state = export_progress_state
    for space, handler in state["handlers"]:
        space.draw_handler_remove(handler, "WINDOW")
    state.update(status=None, fraction=0.0, message="", detail="", handlers=[], titles=EXPORT_PROGRESS_TITLES)
    try:
        redraw_all_areas()
    except AttributeError:
        pass


def draw_export_rect(shader, x, y, width, height, color):
    batch = batch_for_shader(
        shader,
        "TRIS",
        {"pos": ((x, y), (x + width, y), (x + width, y + height), (x, y + height))},
        indices=((0, 1, 2), (0, 2, 3)),
    )
    shader.uniform_float("color", color)
    batch.draw(shader)


def fit_export_text(text, max_width, keep_end=False):
    if blf.dimensions(0, text)[0] <= max_width:
        return text
    while text:
        text = text[1:] if keep_end else text[:-1]
        fitted = "…" + text if keep_end else text + "…"
        if blf.dimensions(0, fitted)[0] <= max_width:
            return fitted
    return ""


def draw_export_text(text, x, y, size, color, max_width, align="LEFT", keep_end=False):
    blf.size(0, size)
    text = fit_export_text(text, max_width, keep_end)
    if align == "CENTER":
        x -= blf.dimensions(0, text)[0] / 2
    elif align == "RIGHT":
        x -= blf.dimensions(0, text)[0]
    blf.color(0, *color)
    blf.position(0, x, y, 0)
    blf.draw(0, text)


def draw_export_progress():
    state = export_progress_state
    context = bpy.context
    area, region = context.area, context.region
    if state["status"] is None or not area or not region or not context.window:
        return
    scale = context.preferences.system.ui_scale
    shader = gpu.shader.from_builtin("UNIFORM_COLOR")
    gpu.state.blend_set("ALPHA")
    shader.bind()
    draw_export_rect(shader, 0, 0, region.width, region.height, (0.0, 0.0, 0.0, 0.35))

    largest = max(
        (candidate for candidate in context.window.screen.areas if candidate.type != "EMPTY"),
        key=lambda candidate: candidate.width * candidate.height,
        default=None,
    )
    if area != largest:
        gpu.state.blend_set("NONE")
        return

    padding = 16 * scale
    width = min(460 * scale, region.width - 2 * padding)
    height = 138 * scale
    x = (region.width - width) / 2
    y = (region.height - height) / 2
    inner = width - 2 * padding
    finished = state["status"] != "RUNNING"
    draw_export_rect(shader, x - scale, y - scale, width + 2 * scale, height + 2 * scale, (0.36, 0.36, 0.36, 1.0))
    draw_export_rect(shader, x, y, width, height, (0.12, 0.12, 0.12, 0.97))

    bar_height = 14 * scale
    bar_y = y + height - 52 * scale
    fraction = min(max(state["fraction"], 0.0), 1.0)
    draw_export_rect(shader, x + padding, bar_y, inner, bar_height, (0.22, 0.22, 0.22, 1.0))
    if fraction > 0.0:
        draw_export_rect(shader, x + padding, bar_y, inner * fraction, bar_height, EXPORT_PROGRESS_COLORS[state["status"]])
    gpu.state.blend_set("NONE")

    white, dim = (0.93, 0.93, 0.93, 1.0), (0.62, 0.62, 0.62, 1.0)
    title_y = y + height - 28 * scale
    draw_export_text(state["titles"][state["status"]], x + padding, title_y, 16 * scale, white, inner * 0.75)
    draw_export_text(f"{round(fraction * 100)}%", x + width - padding, title_y, 14 * scale, dim, inner * 0.25, "RIGHT")
    draw_export_text(state["message"], x + padding, bar_y - 26 * scale, 13 * scale, white, inner)
    if state["detail"]:
        draw_export_text(state["detail"], x + padding, bar_y - 48 * scale, 12 * scale, dim, inner, keep_end=True)
    hint = "Click or press Esc to close" if finished else "Press Esc to cancel"
    draw_export_text(hint, x + width / 2, y + 12 * scale, 11 * scale, dim, inner, "CENTER")


def car_family(settings):
    return settings.family.strip() or settings.car_id


def iter_car_zip_export(context, settings, export_zip, apply_scales):
    """Export the car ZIP one step at a time, yielding (fraction, message) before each step."""
    export_zip.parent.mkdir(parents=True, exist_ok=True)
    ensure_camera_targets(settings)
    if apply_scales:
        yield 0.02, "Applying scales..."
        apply_car_hierarchy_scales(context, settings.car_root_object)

    with tempfile.TemporaryDirectory(prefix="car_exporter_") as temp_dir:
        temp_path = Path(temp_dir)
        sounds_path = temp_path / "sounds"
        if settings.use_custom_sounds:
            sounds_path.mkdir()

        yield 0.05, "Preparing export scene..."
        lod_ranges = lod_object_ranges(settings)
        states = export_helper_states(lod_dropped_objects(settings) + excluded_shadow_objects(settings))
        carrier = None
        merge_result = None
        restored_nodes, temp_images = [], []
        previewed_paint = []
        try:
            # The car ships in its default body color, whichever color the panel shows.
            if settings.body_colors and settings.body_colors[0].material:
                previewed_paint = paint_body_color(settings, settings.body_colors[0].material)
            unlink_export_helpers(states)
            carrier = create_body_material_export_carrier(context)
            if settings.merge_meshes:
                yield 0.05, "Merging same-material meshes..."
                merge_result = apply_car_mesh_merge(context, settings, lod_ranges)
            # The level ranges by the names the LOD meshes export under, merged or not.
            merged_sources = set(merge_result.sources) if merge_result else set()
            lod_object_names = {obj.name: span for obj, span in lod_ranges.items() if obj not in merged_sources}
            if merge_result:
                lod_object_names.update((obj.name, span) for obj, span in merge_result.lod_ranges.items())
            for index, total, name in iter_export_texture_optimization(
                list(context.scene.objects),
                int(settings.max_texture_size),
                settings.optimize_color_textures,
                temp_path,
                settings.jpeg_quality,
                restored_nodes,
                temp_images,
            ):
                yield 0.05 + 0.35 * index / total, f"Optimizing texture {index + 1}/{total}: {name}"

            yield 0.40, "Exporting GLB model (this may take a while)..."
            result = export_car_gltf(
                settings,
                filepath=str(temp_path / f"{settings.car_id}.glb"),
                export_format="GLB",
                use_selection=False,
                export_apply=True,
                export_cameras=True,
                export_lights=False,
                **gltf_image_export_options(settings.jpeg_quality),
                **gltf_armature_export_options(settings),
            )
            if "FINISHED" not in result:
                raise RuntimeError("Blender glTF export did not finish")
        finally:
            restore_export_textures(restored_nodes, temp_images)
            restore_car_mesh_merge(merge_result)
            remove_body_material_export_carrier(carrier)
            relink_export_helpers(states)
            restore_body_paint(previewed_paint)

        yield 0.85, "Writing manifest..."
        manifest = compact_manifest_floats(build_manifest(settings, lod_object_names))
        (temp_path / "manifest.json").write_text(json.dumps(manifest, indent=4), encoding="utf-8")

        if settings.use_custom_sounds:
            yield 0.88, "Copying sounds..."
            export_sound_samples(settings, sounds_path)

        yield 0.92, f"Writing {export_zip.name}..."
        with zipfile.ZipFile(export_zip, "w", compression=zipfile.ZIP_DEFLATED) as archive:
            if settings.use_custom_sounds:
                archive.writestr("sounds/", "")
            for path in temp_path.rglob("*"):
                if path.is_file():
                    archive.write(path, path.relative_to(temp_path).as_posix())


class CAR_EXPORTER_OT_build_wipe_map(Operator):
    bl_idname = "car_exporter.build_wipe_map"
    bl_label = "Build Wipe Map"
    bl_description = ("Play the wiper action and save, for each cell of the windshield, the moments a blade leaves "
                      "it. The export writes this saved map")
    bl_options = {"REGISTER"}

    def execute(self, context):
        settings = scene_settings(context)
        try:
            config = build_windshield_config(settings)
        except ValueError as error:
            self.report({"ERROR"}, str(error))
            return {"CANCELLED"}
        if config is None:
            self.report({"ERROR"}, "Pick the Windshield material first")
            return {"CANCELLED"}
        settings.windshield_wipe_map = json.dumps(config)
        settings.windshield_wipe_map_fingerprint = wipe_map_fingerprint(settings)
        settings.windshield_wipe_map_built = time.strftime("%Y-%m-%d %H:%M")
        redraw_all_areas()
        self.report({"INFO"}, f"Wipe map built: {config['columns']} × {config['rows']} cells")
        return {"FINISHED"}


class CAR_EXPORTER_OT_validate_car(Operator):
    bl_idname = "car_exporter.validate_car"
    bl_label = "Validate Car"
    bl_options = {"REGISTER"}

    def execute(self, context):
        settings = scene_settings(context)
        errors, warnings = validate_scene(settings)
        for msg in warnings:
            self.report({"WARNING"}, msg)
        for msg in errors:
            self.report({"ERROR"}, msg)
        if errors:
            show_validation_popup(context, errors, warnings)
            return {"CANCELLED"}
        show_validation_popup(context, errors, warnings)
        self.report({"INFO"}, f"Car validation passed with {len(warnings)} warning(s)")
        return {"FINISHED"}


class CAR_EXPORTER_OT_estimate_brake_force(Operator):
    bl_idname = "car_exporter.estimate_brake_force"
    bl_label = "Estimate Brake Force"
    bl_description = "Estimate wheel-lock brake force at maximum speed on dry tarmac with ABS off"
    bl_options = {"REGISTER", "UNDO"}

    axle: EnumProperty(
        items=(("front", "Front", ""), ("rear", "Rear", "")),
        options={"HIDDEN"},
    )

    def execute(self, context):
        settings = scene_settings(context)
        ensure_default_wheels(settings)
        ensure_default_presets(settings)
        preset = active_preset(settings)
        if not preset:
            self.report({"ERROR"}, "Add a car preset before estimating brake force")
            return {"CANCELLED"}
        try:
            front_kg, rear_kg, deceleration_g = calculate_max_speed_brake_force_kg(settings, preset)
        except ValueError as error:
            self.report({"ERROR"}, str(error))
            return {"CANCELLED"}
        force_kg = front_kg if self.axle == "front" else rear_kg
        getattr(preset, self.axle).max_brake_force_kg = force_kg
        self.report(
            {"INFO"},
            f"{self.axle.title()} brake force set to {force_kg:.0f} kg ({deceleration_g:.2f} g estimate)",
        )
        return {"FINISHED"}


class CAR_EXPORTER_OT_calculate_suspension_offset(Operator):
    bl_idname = "car_exporter.calculate_suspension_offset"
    bl_label = "Calculate Suspension Offset"
    bl_description = "Set the rod length that rests the car at its modeled height with this stiffness and tire pressure"
    bl_options = {"REGISTER", "UNDO"}

    axle: EnumProperty(
        items=(("front", "Front", ""), ("rear", "Rear", "")),
        options={"HIDDEN"},
    )

    def execute(self, context):
        settings = scene_settings(context)
        ensure_default_wheels(settings)
        ensure_default_presets(settings)
        preset = active_preset(settings)
        if not preset:
            self.report({"ERROR"}, "Add a car preset before calculating the suspension offset")
            return {"CANCELLED"}
        try:
            offset, sag = calculate_suspension_offset(settings, preset, self.axle)
        except ValueError as error:
            self.report({"ERROR"}, str(error))
            return {"CANCELLED"}
        getattr(preset, self.axle).suspension_offset = offset
        self.report(
            {"INFO"},
            f"{self.axle.title()} suspension offset set to {offset * 1000.0:.0f} mm (spring sag {sag * 1000.0:.0f} mm)",
        )
        return {"FINISHED"}


def calculate_peak_power_hp(settings):
    """Peak power of the exported torque curve, as the game's car menu calculates it."""
    boost = settings.turbo_boost if settings.turbo_enabled else 1.0
    peak_kw = max(
        torque * int(rpm) / 9549.297 for rpm, torque in sample_torque_curve(settings).items()
    )
    return peak_kw * settings.torque_factor * boost * 1.341022


class CAR_EXPORTER_OT_calculate_power(Operator):
    bl_idname = "car_exporter.calculate_power"
    bl_label = "Calculate Power"
    bl_description = (
        "Set power to the peak of the torque curve, with torque factor and turbo boost, "
        "as the game's car menu shows it"
    )
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        settings = scene_settings(context)
        settings.hp = max(round(calculate_peak_power_hp(settings), 1), 1.0)
        self.report({"INFO"}, f"Power set to {settings.hp:.1f} hp")
        return {"FINISHED"}


class CAR_EXPORTER_OT_add_armature_joint(Operator):
    bl_idname = "car_exporter.add_armature_joint"
    bl_label = "Add Joint"
    bl_description = "Add a mapping for an existing armature bone"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        settings = scene_settings(context)
        rig = settings.armature_object
        if not settings.armature_enabled or not rig or rig.type != "ARMATURE":
            self.report({"ERROR"}, "Enable Armature and select an armature first")
            return {"CANCELLED"}
        settings.armature_joints.add()
        return {"FINISHED"}


class CAR_EXPORTER_OT_remove_armature_joint(Operator):
    bl_idname = "car_exporter.remove_armature_joint"
    bl_label = "Remove Joint"
    bl_options = {"REGISTER", "UNDO"}

    index: IntProperty()

    def execute(self, context):
        joints = scene_settings(context).armature_joints
        if not 0 <= self.index < len(joints):
            return {"CANCELLED"}
        joints.remove(self.index)
        return {"FINISHED"}


class CAR_EXPORTER_OT_generate_shadow_mesh(Operator):
    bl_idname = "car_exporter.generate_shadow_mesh"
    bl_label = "Generate Shadow Mesh"
    bl_description = (
        "Join the car's meshes, without wheels, colliders or the ghost, into one shadow mesh under Car Root. "
        "Replaces a previously generated shadow mesh"
    )
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        settings = scene_settings(context)
        if context.mode != "OBJECT":
            self.report({"ERROR"}, "Switch to Object Mode to generate the shadow mesh")
            return {"CANCELLED"}
        try:
            shadow, source_count = generate_shadow_mesh(context, settings)
        except (RuntimeError, ValueError) as error:
            self.report({"ERROR"}, str(error))
            return {"CANCELLED"}
        settings.shadow_object = shadow
        settings.shadow_enabled = True
        self.report({"INFO"}, f"{shadow.name}: {len(shadow.data.polygons)} faces from {source_count} meshes")
        return {"FINISHED"}


class GeneratorProgressOperator:
    """Runs make_steps()'s (fraction, message) steps from a timer under the progress bar, so Blender stays
    responsive while they run; Esc cancels. Without a window the steps run in place. The steps record what
    they make in self.build, which keeps it only when they finish."""
    progress_titles = EXPORT_PROGRESS_TITLES
    cancelled_report = ""

    @classmethod
    def poll(cls, _context):
        return not export_progress_active()

    def make_steps(self, context, interactive):
        raise NotImplementedError

    def execute(self, context):
        self.build = GhostLodBuild()
        interactive = context.window is not None and not bpy.app.background
        self.steps = self.make_steps(context, interactive)
        self.message = ""
        if not interactive:
            try:
                for _fraction, self.message in self.steps:
                    pass
            except (RuntimeError, ValueError) as error:
                self.report({"ERROR"}, str(error))
                return {"CANCELLED"}
            finally:
                self.build.finish()
            self.report({"INFO"}, self.message)
            return {"FINISHED"}
        self.finished_at = None
        self.result = {"FINISHED"}
        self.timer = context.window_manager.event_timer_add(0.05, window=context.window)
        context.window_manager.modal_handler_add(self)
        export_progress_state["titles"] = self.progress_titles
        update_export_progress("RUNNING", 0.0, "Starting...", "")
        return {"RUNNING_MODAL"}

    def finish(self, status, fraction, message, detail=""):
        self.build.finish()
        self.finished_at = time.monotonic()
        self.result = {"FINISHED"} if status == "SUCCESS" else {"CANCELLED"}
        update_export_progress(status, fraction, message, detail)

    def step(self):
        try:
            fraction, message = next(self.steps)
        except StopIteration:
            self.report({"INFO"}, self.message)
            self.finish("SUCCESS", 1.0, self.message)
        except Exception as error:
            traceback.print_exc()
            self.report({"ERROR"}, str(error))
            self.finish("FAILED", export_progress_state["fraction"], str(error), "See the system console for details")
        else:
            self.message = message
            update_export_progress(fraction=fraction, message=message)

    def close(self, context):
        context.window_manager.event_timer_remove(self.timer)
        hide_export_progress()
        return self.result

    def modal(self, context, event):
        try:
            if self.finished_at is None:
                if event.type == "ESC" and event.value == "PRESS":
                    self.steps.close()
                    self.report({"WARNING"}, self.cancelled_report)
                    self.finish("CANCELLED", export_progress_state["fraction"], "Refresh cancelled")
                elif event.type == "TIMER":
                    self.step()
                return {"RUNNING_MODAL"}
            if event.type == "TIMER":
                if time.monotonic() - self.finished_at >= EXPORT_RESULT_SECONDS:
                    return self.close(context)
                return {"RUNNING_MODAL"}
            if event.value == "PRESS" and event.type in {"LEFTMOUSE", "RIGHTMOUSE", "ESC", "RET", "NUMPAD_ENTER", "SPACE"}:
                return self.close(context)
            return {"PASS_THROUGH"}
        except Exception as error:
            traceback.print_exc()
            self.report({"ERROR"}, str(error))
            if self.finished_at is None:
                self.steps.close()
                self.build.finish()
            self.result = {"CANCELLED"}
            return self.close(context)


class CAR_EXPORTER_OT_generate_ghost_shadow(GeneratorProgressOperator, Operator):
    bl_idname = "car_exporter.generate_ghost_shadow"
    bl_label = "Refresh"
    bl_options = {"REGISTER", "UNDO"}
    progress_titles = GHOST_SHADOW_PROGRESS_TITLES
    cancelled_report = "Ghost shadow refresh cancelled"

    target: EnumProperty(
        name="Target",
        items=[(key, label, description) for key, label, description in GHOST_SHADOW_TARGETS],
        default="SHADOW",
    )

    @classmethod
    def description(cls, _context, properties):
        return next(description for key, _label, description in GHOST_SHADOW_TARGETS if key == properties.target) \
            + ". Replaces what an earlier refresh made"

    def make_steps(self, context, _interactive):
        return iter_generate_ghost_shadow(context, scene_settings(context), self.build, self.target)


class CAR_EXPORTER_OT_toggle_lod_visibility(Operator):
    bl_idname = "car_exporter.toggle_lod_visibility"
    bl_label = "Show or Hide LOD"
    bl_description = "Show or hide this level's meshes in the viewport only; Ctrl+click shows this level alone"
    bl_options = {"REGISTER", "UNDO"}

    level: IntProperty(min=0)
    solo: BoolProperty(default=False, options={"SKIP_SAVE"})

    def invoke(self, context, event):
        self.solo = event.ctrl
        return self.execute(context)

    def execute(self, context):
        found = car_lod_meshes(scene_settings(context))
        view_layer = context.view_layer
        if self.solo:
            for level, objects in found.items():
                for obj in objects:
                    if obj.name in view_layer.objects:
                        obj.hide_set(level != self.level)
            return {"FINISHED"}
        objects = [obj for obj in found.get(self.level, ()) if obj.name in view_layer.objects]
        show = not any(obj.visible_get() for obj in objects)
        for obj in objects:
            obj.hide_set(not show)
        return {"FINISHED"}


class CAR_EXPORTER_OT_set_ghost_lod(Operator):
    bl_idname = "car_exporter.set_ghost_lod"
    bl_label = "Set Ghost Default LOD"
    bl_description = "Ghosts and multiplayer opponents show this level and coarser ones"
    bl_options = {"REGISTER", "UNDO"}

    level: IntProperty(min=0)

    def execute(self, context):
        scene_settings(context).ghost_lod = self.level
        return {"FINISHED"}


class CAR_EXPORTER_MT_ghost_lod(bpy.types.Menu):
    bl_idname = "CAR_EXPORTER_MT_ghost_lod"
    bl_label = "Ghost Default LOD"

    def draw(self, context):
        for level in exported_lod_levels(scene_settings(context)):
            self.layout.operator("car_exporter.set_ghost_lod", text=f"LOD{level}").level = level


class CAR_EXPORTER_OT_generate_ambient_shadow(GeneratorProgressOperator, Operator):
    bl_idname = "car_exporter.generate_ambient_shadow"
    bl_label = "Refresh"
    bl_description = (
        "Draw the whole car's top-down outline, wheels included, blurred by "
        f"{AMBIENT_SHADOW_SOFTNESS:g} m, into a flat black plane under Car Root at the tyres' lowest point. "
        "Replaces what an earlier refresh made"
    )
    bl_options = {"REGISTER", "UNDO"}
    progress_titles = AMBIENT_SHADOW_PROGRESS_TITLES
    cancelled_report = "Ambient shadow refresh cancelled"

    def make_steps(self, context, _interactive):
        return iter_generate_ambient_shadow(context, scene_settings(context), self.build)


class CAR_EXPORTER_OT_add_collider(Operator):
    bl_idname = "car_exporter.add_collider"
    bl_label = "Add Collider"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        settings = scene_settings(context)
        collider = settings.colliders.add()
        collider.object_ref = None
        collider.collider_type = "trimesh"
        collider.mass = 0.0
        return {"FINISHED"}


class CAR_EXPORTER_OT_remove_collider(Operator):
    bl_idname = "car_exporter.remove_collider"
    bl_label = "Remove Collider"
    bl_options = {"REGISTER", "UNDO"}

    index: IntProperty()

    def execute(self, context):
        settings = scene_settings(context)
        if 0 <= self.index < len(settings.colliders):
            collider = settings.colliders[self.index]
            collider.object_ref = None
            collider.collider_type = "trimesh"
            collider.mass = 0.0
            settings.colliders.remove(self.index)
        return {"FINISHED"}


class CAR_EXPORTER_OT_add_center_of_mass(Operator):
    bl_idname = "car_exporter.add_center_of_mass"
    bl_label = "Add Center of Mass"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        settings = scene_settings(context)
        if not settings.car_root_object:
            self.report({"ERROR"}, "Select Car Root before adding Center of Mass")
            return {"CANCELLED"}
        if settings.center_of_mass_object:
            self.report({"ERROR"}, "Center of Mass already exists")
            return {"CANCELLED"}
        helper = create_car_helper(
            context,
            settings,
            "centerOfMass" if not bpy.data.objects.get("centerOfMass") else next_helper_name("centerOfMass"),
            "SPHERE",
            0.18,
            CENTER_OF_MASS_HELPER_PROP,
        )
        helper.hide_render = False
        settings.center_of_mass_object = helper
        context.view_layer.objects.active = helper
        helper.select_set(True)
        return {"FINISHED"}


class CAR_EXPORTER_OT_remove_center_of_mass(Operator):
    bl_idname = "car_exporter.remove_center_of_mass"
    bl_label = "Remove Center of Mass"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        settings = scene_settings(context)
        helper = settings.center_of_mass_object
        settings.center_of_mass_object = None
        if helper and helper.get(CENTER_OF_MASS_HELPER_PROP):
            bpy.data.objects.remove(helper, do_unlink=True)
        return {"FINISHED"}


class CAR_EXPORTER_OT_add_light_marker(Operator):
    bl_idname = "car_exporter.add_light_marker"
    bl_label = "Add Lamp Marker"
    bl_description = "Add the marker at the 3D cursor under Car Root, replacing the one added before"
    bl_options = {"REGISTER", "UNDO"}

    marker: EnumProperty(items=(("front", "Front", ""), ("rear", "Rear", "")), options={"HIDDEN"})

    def execute(self, context):
        settings = scene_settings(context)
        root = settings.car_root_object
        if not root:
            self.report({"ERROR"}, "Select Car Root before adding a lamp marker")
            return {"CANCELLED"}
        try:
            position = root.matrix_world.inverted() @ context.scene.cursor.location
        except ValueError:
            self.report({"ERROR"}, "Car Root has a singular transform; correct its scale before adding a marker")
            return {"CANCELLED"}
        obj = create_light_marker(context, settings, self.marker)
        obj.location = position
        for selected in context.selected_objects:
            selected.select_set(False)
        context.view_layer.objects.active = obj
        obj.select_set(True)
        return {"FINISHED"}


class CAR_EXPORTER_OT_add_downforce_point(Operator):
    bl_idname = "car_exporter.add_downforce_point"
    bl_label = "Add Downforce Point"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        settings = scene_settings(context)
        if not settings.car_root_object:
            self.report({"ERROR"}, "Select Car Root before adding a downforce point")
            return {"CANCELLED"}
        helper = create_car_helper(
            context,
            settings,
            next_helper_name("downforce"),
            "SINGLE_ARROW",
            0.4,
            DOWNFORCE_HELPER_PROP,
        )
        helper.rotation_euler = (math.pi, 0.0, 0.0)
        display_name = next_downforce_point_display_name(settings)
        point = settings.down_force_points.add()
        point.display_name = display_name
        point.object_ref = helper
        point.max_force = 3000.0
        context.view_layer.objects.active = helper
        helper.select_set(True)
        return {"FINISHED"}


class CAR_EXPORTER_OT_remove_downforce_point(Operator):
    bl_idname = "car_exporter.remove_downforce_point"
    bl_label = "Remove Downforce Point"
    bl_options = {"REGISTER", "UNDO"}

    index: IntProperty()

    def execute(self, context):
        settings = scene_settings(context)
        if 0 <= self.index < len(settings.down_force_points):
            helper = settings.down_force_points[self.index].object_ref
            settings.down_force_points.remove(self.index)
            if helper and helper.get(DOWNFORCE_HELPER_PROP):
                bpy.data.objects.remove(helper, do_unlink=True)
        return {"FINISHED"}


class CAR_EXPORTER_UL_body_colors(bpy.types.UIList):
    def draw_item(self, _context, layout, _data, item, _icon, _active_data, _active_propname, index):
        row = layout.row(align=True)
        row.label(
            text=item.display_name or f"Color {index + 1}",
            icon="CHECKMARK" if index == 0 else "MATERIAL",
        )
        row.label(text=item.material.name if item.material else "No material")


class CAR_EXPORTER_OT_add_body_color(Operator):
    bl_idname = "car_exporter.add_body_color"
    bl_label = "Add Body Color"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        settings = scene_settings(context)
        existing_names = {body_color.display_name.strip().casefold() for body_color in settings.body_colors}
        if not settings.body_colors:
            display_name = "Default"
        else:
            number = 2
            while f"color {number}" in existing_names:
                number += 1
            display_name = f"Color {number}"
        body_color = settings.body_colors.add()
        body_color.display_name = display_name
        body_color.material = None
        settings.active_body_color_index = len(settings.body_colors) - 1
        return {"FINISHED"}


class CAR_EXPORTER_OT_remove_body_color(Operator):
    bl_idname = "car_exporter.remove_body_color"
    bl_label = "Remove Body Color"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        settings = scene_settings(context)
        index = settings.active_body_color_index
        if not (0 <= index < len(settings.body_colors)):
            return {"CANCELLED"}
        settings.body_colors[index].material = None
        settings.body_colors.remove(index)
        settings.active_body_color_index = min(index, max(len(settings.body_colors) - 1, 0))
        return {"FINISHED"}


class CAR_EXPORTER_OT_move_body_color(Operator):
    bl_idname = "car_exporter.move_body_color"
    bl_label = "Move Body Color"
    bl_description = "Reorder body colors; index 0 is the default"
    bl_options = {"REGISTER", "UNDO"}

    direction: EnumProperty(items=(("UP", "Up", ""), ("DOWN", "Down", "")))

    def execute(self, context):
        settings = scene_settings(context)
        index = settings.active_body_color_index
        target = index - 1 if self.direction == "UP" else index + 1
        if not (0 <= index < len(settings.body_colors) and 0 <= target < len(settings.body_colors)):
            return {"CANCELLED"}
        settings.body_colors.move(index, target)
        settings.active_body_color_index = target
        return {"FINISHED"}


class CAR_EXPORTER_OT_add_swatch_color(Operator):
    bl_idname = "car_exporter.add_swatch_color"
    bl_label = "Add Swatch Color"
    bl_description = "Add a color to the active body color's swatch, up to three"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        settings = scene_settings(context)
        index = settings.active_body_color_index
        if not 0 <= index < len(settings.body_colors):
            return {"CANCELLED"}
        body_color = settings.body_colors[index]
        if body_color.swatch_color_count >= MAX_SWATCH_COLORS:
            return {"CANCELLED"}
        body_color.swatch_color_count += 1
        return {"FINISHED"}


class CAR_EXPORTER_OT_remove_swatch_color(Operator):
    bl_idname = "car_exporter.remove_swatch_color"
    bl_label = "Remove Swatch Color"
    bl_description = "Remove the last color of the active body color's swatch"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        settings = scene_settings(context)
        index = settings.active_body_color_index
        if not 0 <= index < len(settings.body_colors):
            return {"CANCELLED"}
        body_color = settings.body_colors[index]
        if body_color.swatch_color_count <= 1:
            return {"CANCELLED"}
        body_color.swatch_color_count -= 1
        return {"FINISHED"}


class CAR_EXPORTER_UL_presets(bpy.types.UIList):
    def draw_item(self, _context, layout, _data, item, _icon, _active_data, _active_propname, index):
        row = layout.row(align=True)
        row.label(
            text=item.display_name or item.preset_id,
            icon="CHECKMARK" if index == 0 else "OUTLINER_COLLECTION",
        )
        row.label(text=item.preset_id)


class CAR_EXPORTER_OT_add_preset(Operator):
    bl_idname = "car_exporter.add_preset"
    bl_label = "Add Car Preset"
    bl_description = "Add a car preset with default handling values"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        settings = scene_settings(context)
        if len(settings.presets) > 0:
            ensure_default_presets(settings)
        first_preset = len(settings.presets) == 0
        preset_id = "default" if first_preset else next_preset_id(settings)
        preset = settings.presets.add()
        preset.preset_id = preset_id
        preset.display_name = "Default" if first_preset else f"Preset {len(settings.presets)}"
        ensure_preset_wheels(preset)
        apply_preset_values(default_preset_values(settings), preset)
        settings.preset_schema_version = 8
        settings.active_preset_index = len(settings.presets) - 1
        return {"FINISHED"}


class CAR_EXPORTER_OT_remove_preset(Operator):
    bl_idname = "car_exporter.remove_preset"
    bl_label = "Remove Car Preset"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        settings = scene_settings(context)
        if len(settings.presets) <= 1:
            self.report({"ERROR"}, "At least one car preset is required")
            return {"CANCELLED"}
        index = settings.active_preset_index
        if not (0 <= index < len(settings.presets)):
            return {"CANCELLED"}
        settings.presets.remove(index)
        settings.active_preset_index = min(index, len(settings.presets) - 1)
        return {"FINISHED"}


class CAR_EXPORTER_OT_move_preset(Operator):
    bl_idname = "car_exporter.move_preset"
    bl_label = "Move Car Preset"
    bl_options = {"REGISTER", "UNDO"}

    direction: EnumProperty(items=(("UP", "Up", ""), ("DOWN", "Down", "")))

    def execute(self, context):
        settings = scene_settings(context)
        index = settings.active_preset_index
        target = index - 1 if self.direction == "UP" else index + 1
        if not (0 <= index < len(settings.presets) and 0 <= target < len(settings.presets)):
            return {"CANCELLED"}
        settings.presets.move(index, target)
        settings.active_preset_index = target
        return {"FINISHED"}


class CAR_EXPORTER_OT_tooltip_label(Operator):
    bl_idname = "car_exporter.tooltip_label"
    bl_label = ""
    bl_options = {"INTERNAL"}

    tooltip: StringProperty()

    @classmethod
    def description(cls, _context, properties):
        return properties.tooltip

    def execute(self, _context):
        return {"FINISHED"}


def add_wheel_from_config(settings, group, key, data=None):
    data = data or {}
    mount = data.get("mount", {})
    joint_data = data.get("joint", {})
    spin_data = data.get("spin", {})
    wheel = settings.wheels.add()
    wheel.group = group
    wheel.key = key
    wheel.steering = bool(data.get("steering", group == "front"))
    set_object_pointer(wheel, "suspension_ref", mount.get("obj", ""))
    set_object_pointer(wheel, "hub_ref", joint_data.get("obj", ""))
    set_object_pointer(wheel, "wheel_ref", spin_data.get("obj", ""))
    pivot_data = data.get("pivot") or {}
    set_object_pointer(wheel, "pivot_ref", pivot_data.get("obj", ""))
    wheel.pivot_tilt = bool(pivot_data.get("tilt", False))
    wheel.up_local_axis = GAME_AXIS_TO_BLENDER.get(tuple(spin_data.get("upLocalAxis", [0, 1, 0])), "z")
    wheel.spin_local_axis = GAME_AXIS_TO_BLENDER.get(tuple(spin_data.get("spinLocalAxis", [1, 0, 0])), "x")
    # Populate legacy storage so schema migration can preserve version 2/3 blend data.
    wheel.suspension_stiffness = mount.get("stiffness", wheel.suspension_stiffness)
    wheel.damping_relaxation = mount.get("dampingRelaxation", wheel.damping_relaxation)
    wheel.damping_compression = mount.get("dampingCompression", wheel.damping_compression)
    wheel.radius = spin_data.get("radius", wheel.radius)
    wheel.width = spin_data.get("width", 0.0)
    wheel.section_height = spin_data.get("sectionHeight", wheel.section_height)
    wheel.max_brake_force = spin_data.get("maxBrakeForce", wheel.max_brake_force)
    wheel.pressure = spin_data.get("pressure", wheel.pressure)
    wheel.camber = spin_data.get("camber", wheel.camber)
    wheel.toe = spin_data.get("toe", wheel.toe)
    wheel.grip_factor = spin_data.get("gripFactor", wheel.grip_factor)
    return wheel


def ensure_default_wheels(settings):
    expected = [(group, key) for group, key, _steering in WHEEL_KEYS]
    current = [(wheel.group, wheel.key) for wheel in settings.wheels]
    if current == expected:
        return

    existing = {
        (wheel.group, wheel.key): {
            "steering": wheel.steering,
            "suspension_ref": wheel.suspension_ref,
            "hub_ref": wheel.hub_ref,
            "wheel_ref": wheel.wheel_ref,
            "pivot_ref": wheel.pivot_ref,
            "pivot_tilt": wheel.pivot_tilt,
            "up_local_axis": wheel.up_local_axis,
            "spin_local_axis": wheel.spin_local_axis,
            "suspension_stiffness": wheel.suspension_stiffness,
            "damping_relaxation": wheel.damping_relaxation,
            "damping_compression": wheel.damping_compression,
            "radius": wheel.radius,
            "width": wheel.width,
            "section_height": wheel.section_height,
            "max_brake_force": wheel.max_brake_force,
            "pressure": wheel.pressure,
            "camber": wheel.camber,
            "toe": wheel.toe,
            "grip_factor": wheel.grip_factor,
        }
        for wheel in settings.wheels
    }
    settings.wheels.clear()
    for group, key, steering in WHEEL_KEYS:
        imported = existing.get((group, key))
        if imported:
            wheel = settings.wheels.add()
            wheel.group = group
            wheel.key = key
            wheel.steering = imported["steering"]
            wheel.suspension_ref = imported["suspension_ref"]
            wheel.hub_ref = imported["hub_ref"]
            wheel.wheel_ref = imported["wheel_ref"]
            wheel.pivot_ref = imported["pivot_ref"]
            wheel.pivot_tilt = imported["pivot_tilt"]
            wheel.up_local_axis = imported["up_local_axis"]
            wheel.spin_local_axis = imported["spin_local_axis"]
            wheel.suspension_stiffness = imported["suspension_stiffness"]
            wheel.damping_relaxation = imported["damping_relaxation"]
            wheel.damping_compression = imported["damping_compression"]
            wheel.radius = imported["radius"]
            wheel.width = imported["width"]
            wheel.section_height = imported.get("section_height", wheel.section_height)
            wheel.max_brake_force = imported["max_brake_force"]
            wheel.pressure = imported["pressure"]
            wheel.camber = imported["camber"]
            wheel.toe = imported["toe"]
            wheel.grip_factor = imported["grip_factor"]
            continue

        front_wheel = group == "front"
        add_wheel_from_config(settings, group, key, {
            "steering": steering,
            "mount": {
                "stiffness": 80,
                "dampingRelaxation": 2.6,
                "dampingCompression": 2.0,
            },
            "joint": {},
            "spin": {
                "upLocalAxis": [0, 1, 0],
                "spinLocalAxis": [1, 0, 0],
                "radius": 0.3,
                "width": 0.0,
                "sectionHeight": 0.10,
                "maxBrakeForce": 1000,
                "pressure": 2.0,
                "camber": -4.0 if front_wheel else -3.0,
                "toe": -0.15 if front_wheel else 0.2,
                "gripFactor": 1.0,
            },
        })


def default_wheel_preset_values(group):
    front_wheel = group == "front"
    return {
        "tire_type": "mixed",
        "pressure": 2.0,
        "camber": -4.0 if front_wheel else -3.0,
        "caster": 6.0 if front_wheel else 0.0,
        "toe": -0.15 if front_wheel else 0.2,
        "suspension_offset": 0.1,
        "bump_travel": 0.1,
        "droop_travel": 0.1,
        "suspension_stiffness": 4000.0 * NEWTONS_PER_KILOGRAM,
        "damping_bump": 200.0 * NEWTONS_PER_KILOGRAM,
        "damping_rebound": 300.0 * NEWTONS_PER_KILOGRAM,
        "max_brake_force": 1000.0,
        "grip_factor": 1.0,
    }


def default_preset_values(settings):
    return {
        "max_steering_angle": 50.0,
        "road_wheel_curve": 0.5,
        "ackermann": 1.0,
        "max_degrees_of_rotation": 540.0,
        "front_anti_roll_bar_stiffness": 15.0,
        "rear_anti_roll_bar_stiffness": 15.0,
        "abs_level": settings.abs_max_level,
        "esc_level": 0,
        "traction_control_level": settings.traction_control_max_level,
        "brake_bias": 0.6,
        **{prop: default for _key, prop, default in DIFFERENTIAL_FIELDS},
        "final_drive_ratio": 5.0,
        "reverse_ratio": -3.57,
        "forward_gear_count": 6,
        "gear_ratios": {
            1: 4.08,
            2: 2.7,
            3: 1.9,
            4: 1.4,
            5: 1.06,
            6: 0.85,
            7: 0.70,
            8: 0.58,
            9: 0.50,
            10: 0.44,
            11: 0.40,
            12: 0.36,
            13: 0.33,
            14: 0.30,
            15: 0.28,
        },
        "front": default_wheel_preset_values("front"),
        "rear": default_wheel_preset_values("rear"),
    }


def ensure_preset_wheels(preset, source_wheels=None):
    expected = [(group, key) for group, key, _steering in WHEEL_KEYS]
    current = [(wheel.group, wheel.key) for wheel in preset.wheels]
    if current == expected:
        return

    existing = {
        (wheel.group, wheel.key): {
            "tire_type": wheel.tire_type,
            "pressure": wheel.pressure,
            "camber": wheel.camber,
            "caster": wheel.caster,
            "toe": wheel.toe,
            "suspension_offset": wheel.suspension_offset,
            "bump_travel": wheel.bump_travel,
            "droop_travel": wheel.droop_travel,
            "suspension_stiffness": wheel.suspension_stiffness,
            "damping_relaxation": wheel.damping_relaxation,
            "damping_compression": wheel.damping_compression,
            **set_damping_values(wheel),
            "max_brake_force": wheel.max_brake_force,
            "grip_factor": wheel.grip_factor,
        }
        for wheel in preset.wheels
    }
    legacy = {
        (wheel.group, wheel.key): {
            "tire_type": "mixed",
            "pressure": wheel.pressure,
            "camber": wheel.camber,
            "caster": 0.0,
            "toe": wheel.toe,
            "suspension_offset": 0.0,
            "bump_travel": 0.1,
            "droop_travel": 0.1,
            "suspension_stiffness": wheel.suspension_stiffness,
            "damping_relaxation": wheel.damping_relaxation,
            "damping_compression": wheel.damping_compression,
            "max_brake_force": wheel.max_brake_force,
            "grip_factor": wheel.grip_factor,
        }
        for wheel in (source_wheels or [])
    }
    preset.wheels.clear()
    for group, key, _steering in WHEEL_KEYS:
        values = existing.get((group, key)) or legacy.get((group, key)) or default_wheel_preset_values(group)
        wheel = preset.wheels.add()
        wheel.group = group
        wheel.key = key
        wheel.tire_type = values["tire_type"]
        wheel.pressure = values["pressure"]
        wheel.camber = values["camber"]
        wheel.caster = values["caster"]
        wheel.toe = values["toe"]
        apply_wheel_preset_values(values, wheel)


DAMPING_FIELDS = ("damping_bump", "damping_rebound")


def set_damping_values(source):
    """Bump and Rebound only where they were set; unset they mark a file for the load migration."""
    return {field: getattr(source, field) for field in DAMPING_FIELDS if source.is_property_set(field)}


def wheel_preset_values(source):
    return {
        **{
            field: getattr(source, field)
            for field in (
                "tire_type",
                "pressure",
                "camber",
                "caster",
                "toe",
                "suspension_offset",
                "bump_travel",
                "droop_travel",
                "suspension_stiffness",
                "damping_relaxation",
                "damping_compression",
                "max_brake_force",
                "grip_factor",
            )
        },
        **set_damping_values(source),
    }


def migrate_preset_suspension_units(settings):
    """Converts presets saved before Bump and Rebound to the wheel-rate units.

    Those presets stored stiffness and damping per kilogram of car, and the game held
    the car at its modeled height with a preload. Each axle whose Bump Damping was
    never set gets its values times the car mass, and the rod length that rests the
    car at its modeled height. Bump and droop travel keep their meaning.
    """
    mass = sum(collider.mass for collider in settings.colliders)
    for preset in settings.presets:
        for group in ("front", "rear"):
            wheel = getattr(preset, group)
            if wheel.is_property_set("damping_bump") or mass <= 0.0:
                continue
            wheel.suspension_stiffness = wheel.suspension_stiffness * mass
            wheel.damping_bump = wheel.damping_compression * mass
            wheel.damping_rebound = wheel.damping_relaxation * mass
            try:
                wheel.suspension_offset, _sag = calculate_suspension_offset(settings, preset, group)
            except ValueError as error:
                print(f"VectorG car exporter: {preset.display_name} {group} suspension offset not calculated: {error}")


def apply_wheel_preset_values(values, target):
    for field, value in values.items():
        setattr(target, field, value)


def copy_wheel_preset_values(source, target):
    apply_wheel_preset_values(wheel_preset_values(source), target)


def ensure_default_presets(settings):
    if len(settings.presets) == 0:
        preset = settings.presets.add()
        preset.preset_id = "default"
        preset.display_name = "Default"
        ensure_preset_wheels(preset, settings.wheels)
        settings.active_preset_index = 0
    for preset in settings.presets:
        ensure_preset_wheels(preset)
    if settings.preset_schema_version < 2:
        shared_wheels = {(wheel.group, wheel.key): wheel for wheel in settings.wheels}
        for preset in settings.presets:
            for wheel in preset.wheels:
                shared = shared_wheels.get((wheel.group, wheel.key))
                if not shared:
                    continue
                wheel.suspension_stiffness = shared.suspension_stiffness
                wheel.damping_relaxation = shared.damping_relaxation
                wheel.damping_compression = shared.damping_compression
    if settings.preset_schema_version < 3:
        for preset in settings.presets:
            for group in ("front", "rear"):
                source = next(
                    (wheel for wheel in preset.wheels if wheel.group == group and wheel.key == "l"),
                    None,
                )
                if source:
                    copy_wheel_preset_values(source, getattr(preset, group))
        settings.preset_schema_version = 3
    if settings.preset_schema_version < 4:
        shared_wheels = {(wheel.group, wheel.key): wheel for wheel in settings.wheels}
        for preset in settings.presets:
            preset.max_steering_angle = settings.max_steering_angle
            for group in ("front", "rear"):
                source = shared_wheels.get((group, "l")) or shared_wheels.get((group, "r"))
                if not source:
                    continue
                target = getattr(preset, group)
                target.max_brake_force = source.max_brake_force
                target.grip_factor = source.grip_factor
        settings.preset_schema_version = 4
    if settings.preset_schema_version < 5:
        for preset in settings.presets:
            preset.max_degrees_of_rotation = settings.max_degrees_of_rotation
            preset.abs_level = settings.abs_max_level
            preset.esc_level = 0
            preset.traction_control_level = settings.traction_control_max_level
            preset.brake_bias = 0.6
        settings.preset_schema_version = 5
    if settings.preset_schema_version < 6:
        for preset in settings.presets:
            preset.front.caster = 0.0
            preset.rear.caster = 0.0
        settings.preset_schema_version = 6
    if settings.preset_schema_version < 7:
        for preset in settings.presets:
            preset.abs_level = settings.abs_max_level
            preset.esc_level = 0
            preset.traction_control_level = settings.traction_control_max_level
        settings.preset_schema_version = 7
    if settings.preset_schema_version < 8:
        for preset in settings.presets:
            preset.front_anti_roll_bar_stiffness = 15.0
            preset.rear_anti_roll_bar_stiffness = 15.0
        settings.preset_schema_version = 8
    migrate_preset_suspension_units(settings)
    settings.active_preset_index = min(
        max(settings.active_preset_index, 0),
        len(settings.presets) - 1,
    )


def active_preset(settings):
    if 0 <= settings.active_preset_index < len(settings.presets):
        return settings.presets[settings.active_preset_index]
    return None


def next_preset_id(settings):
    existing = {preset.preset_id for preset in settings.presets}
    index = 1
    while f"preset_{index}" in existing:
        index += 1
    return f"preset_{index}"


def apply_preset_values(values, target):
    for field in (
        "max_steering_angle",
        "road_wheel_curve",
        "ackermann",
        "max_degrees_of_rotation",
        "front_anti_roll_bar_stiffness",
        "rear_anti_roll_bar_stiffness",
        "abs_level",
        "esc_level",
        "traction_control_level",
        "brake_bias",
        *(prop for _key, prop, _default in DIFFERENTIAL_FIELDS),
        "final_drive_ratio",
        "reverse_ratio",
        "forward_gear_count",
    ):
        setattr(target, field, values[field])
    for index, ratio in values["gear_ratios"].items():
        setattr(target, f"gear_{index}", ratio)
    apply_wheel_preset_values(values["front"], target.front)
    apply_wheel_preset_values(values["rear"], target.rear)


def schedule_defaults_initialization():
    if not bpy.app.timers.is_registered(initialize_car_exporter_defaults):
        bpy.app.timers.register(initialize_car_exporter_defaults, first_interval=0.1)


@persistent
def initialize_car_exporter_defaults_after_load(_dummy):
    schedule_defaults_initialization()



class CAR_EXPORTER_OT_reset_torque_curve(Operator):
    bl_idname = "car_exporter.reset_torque_curve"
    bl_label = "Reset Torque Curve"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        reset_torque_curve_node()
        return {"FINISHED"}


class CAR_EXPORTER_OT_create_configuration(Operator):
    bl_idname = "car_exporter.create_configuration"
    bl_label = "Create Car Structure"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        if track_exporter_active(context):
            cls.poll_message_set("Scene already has a VectorG track configuration")
            return False
        return True

    def execute(self, context):
        settings = scene_settings(context)
        initialize_configuration_settings(settings)
        return {"FINISHED"}


class CAR_EXPORTER_OT_remove_configuration(Operator):
    bl_idname = "car_exporter.remove_configuration"
    bl_label = "Remove Configuration"
    bl_options = {"REGISTER", "UNDO"}

    def invoke(self, context, _event):
        return context.window_manager.invoke_confirm(self, _event)

    def execute(self, context):
        settings = scene_settings(context)
        clear_configuration_settings(settings)
        return {"FINISHED"}


def create_body_material_export_carrier(context):
    settings = scene_settings(context)
    excluded = set(lod_dropped_objects(settings))
    car_objects = [obj for obj in hierarchy_objects(settings.car_root_object) if obj not in excluded]
    carrier_materials = [
        body_color.material
        for body_color in settings.body_colors
        if body_color.material and not material_is_assigned_to_geometry(body_color.material, car_objects)
    ]
    if not carrier_materials:
        return None

    vertices = []
    faces = []
    for _material in carrier_materials:
        vertex_index = len(vertices)
        vertices.extend(((0.0, 0.0, 0.0),) * 3)
        faces.append((vertex_index, vertex_index + 1, vertex_index + 2))

    mesh = bpy.data.meshes.new(BODY_MATERIAL_CARRIER_NAME)
    mesh.from_pydata(vertices, [], faces)
    mesh.update()
    for material in carrier_materials:
        mesh.materials.append(material)
    for index, polygon in enumerate(mesh.polygons):
        polygon.material_index = index

    carrier = bpy.data.objects.new(BODY_MATERIAL_CARRIER_NAME, mesh)
    context.scene.collection.objects.link(carrier)
    # Directly under Car Root: beneath any other node it would go with it when the game drops that node
    # (colliders, shadows, finer LODs).
    carrier.parent = settings.car_root_object
    carrier.location = (0.0, 0.0, 0.0)
    return carrier


def remove_body_material_export_carrier(carrier):
    if not carrier:
        return
    mesh = carrier.data
    bpy.data.objects.remove(carrier, do_unlink=True)
    if mesh and mesh.users == 0:
        bpy.data.meshes.remove(mesh)


def export_car_glb(context, filepath, max_texture_size, optimize_color_textures, jpeg_quality):
    carrier = create_body_material_export_carrier(context)
    restored_nodes = []
    temp_images = []
    try:
        export_objects = list(context.scene.objects)
        restored_nodes, temp_images = apply_export_texture_optimization(
            export_objects,
            max_texture_size,
            optimize_color_textures,
            Path(filepath).parent,
            jpeg_quality,
        )
        settings = scene_settings(context)
        result = export_car_gltf(
            settings,
            filepath=str(filepath),
            export_format="GLB",
            use_selection=False,
            export_apply=True,
            export_cameras=True,
            export_lights=False,
            **gltf_image_export_options(jpeg_quality),
            **gltf_armature_export_options(settings),
        )
        if "FINISHED" not in result:
            raise RuntimeError("Blender glTF export did not finish")
    finally:
        restore_export_textures(restored_nodes, temp_images)
        remove_body_material_export_carrier(carrier)


class CAR_EXPORTER_OT_export_car_zip(Operator, ExportHelper):
    bl_idname = "car_exporter.export_car_zip"
    bl_label = "Export Car Zip"
    bl_options = {"REGISTER"}
    filename_ext = ".zip"

    filepath: StringProperty(
        name="Export Zip",
        description="Destination path for the exported vehicle ZIP package",
        subtype="FILE_PATH",
    )
    filter_glob: StringProperty(default="*.zip", options={"HIDDEN"})
    apply_scales_before_export: BoolProperty(
        name="Apply scales",
        description="Apply scale to the car root and all descendants before export",
        default=True,
    )
    file_selector_opened: BoolProperty(default=False, options={"HIDDEN", "SKIP_SAVE"})

    def open_file_selector(self, context):
        settings = scene_settings(context)
        if not self.filepath:
            self.filepath = bpy.path.abspath(f"//{settings.car_id or 'car'}.zip")
        self.file_selector_opened = True
        context.window_manager.fileselect_add(self)
        return {"RUNNING_MODAL"}

    def draw(self, _context):
        if self.file_selector_opened:
            return
        layout = self.layout
        layout.label(text="One or more car hierarchy objects have unapplied scale.")
        layout.label(text="This may cause unexpected behaviour in game.")
        layout.separator()
        layout.prop(self, "apply_scales_before_export")

    @classmethod
    def poll(cls, _context):
        return not export_progress_active()

    def execute(self, context):
        if not self.file_selector_opened:
            return self.open_file_selector(context)

        settings = scene_settings(context)
        errors, warnings = validate_scene(settings)
        for msg in warnings:
            self.report({"WARNING"}, msg)
        interactive = context.window is not None and not bpy.app.background
        if errors:
            for msg in errors:
                self.report({"ERROR"}, msg)
            if not interactive:
                return {"CANCELLED"}
            more = f"+{len(errors) - 1} more error(s), see the Info log" if len(errors) > 1 else ""
            self.start_progress(context)
            self.finish_progress("FAILED", 0.0, errors[0], more)
            return {"RUNNING_MODAL"}

        export_zip = Path(abspath(self.filepath))
        if not export_zip.name.lower().endswith(".zip"):
            export_zip = export_zip.with_suffix(".zip")
        self.export_zip = export_zip
        self.warning_count = len(warnings)
        self.steps = iter_car_zip_export(context, settings, export_zip, self.apply_scales_before_export)
        if not interactive:
            try:
                for _step in self.steps:
                    pass
            except RuntimeError as error:
                self.report({"ERROR"}, str(error))
                return {"CANCELLED"}
            self.report({"INFO"}, f"Exported {export_zip}")
            return {"FINISHED"}

        self.start_progress(context)
        update_export_progress("RUNNING", 0.0, "Starting export...", "")
        return {"RUNNING_MODAL"}

    def start_progress(self, context):
        self.finished_at = None
        self.result = {"FINISHED"}
        self.timer = context.window_manager.event_timer_add(0.05, window=context.window)
        context.window_manager.modal_handler_add(self)

    def finish_progress(self, status, fraction, message, detail):
        self.finished_at = time.monotonic()
        self.result = {"FINISHED"} if status == "SUCCESS" else {"CANCELLED"}
        update_export_progress(status, fraction, message, detail)

    def close_progress(self, context):
        context.window_manager.event_timer_remove(self.timer)
        hide_export_progress()
        return self.result

    def step_export(self):
        try:
            fraction, message = next(self.steps)
        except StopIteration:
            warnings = f" with {self.warning_count} warning(s)" if self.warning_count else ""
            self.report({"INFO"}, f"Exported {self.export_zip}")
            self.finish_progress("SUCCESS", 1.0, f"Exported {self.export_zip.name}{warnings}", str(self.export_zip))
        except Exception as error:
            traceback.print_exc()
            self.report({"ERROR"}, str(error))
            self.finish_progress("FAILED", export_progress_state["fraction"], str(error), "See the system console for details")
        else:
            update_export_progress(fraction=fraction, message=message)

    def modal(self, context, event):
        try:
            return self.handle_event(context, event)
        except Exception as error:
            traceback.print_exc()
            self.report({"ERROR"}, str(error))
            if self.finished_at is None and getattr(self, "steps", None):
                self.steps.close()
            self.result = {"CANCELLED"}
            return self.close_progress(context)

    def handle_event(self, context, event):
        if self.finished_at is None:
            if event.type == "ESC" and event.value == "PRESS":
                try:
                    self.steps.close()
                except Exception as error:
                    traceback.print_exc()
                    self.report({"ERROR"}, str(error))
                self.report({"WARNING"}, "Car export cancelled")
                self.finish_progress("CANCELLED", export_progress_state["fraction"], "Export cancelled", "")
            elif event.type == "TIMER":
                self.step_export()
            return {"RUNNING_MODAL"}

        if event.type == "TIMER":
            if time.monotonic() - self.finished_at >= EXPORT_RESULT_SECONDS:
                return self.close_progress(context)
            return {"RUNNING_MODAL"}
        if event.value == "PRESS" and event.type in {"LEFTMOUSE", "RIGHTMOUSE", "ESC", "RET", "NUMPAD_ENTER", "SPACE"}:
            return self.close_progress(context)
        return {"PASS_THROUGH"}

    def invoke(self, context, _event):
        settings = scene_settings(context)
        if objects_with_unapplied_scale(settings.car_root_object):
            self.file_selector_opened = False
            return context.window_manager.invoke_props_dialog(
                self,
                width=420,
                title="Unapplied Scale",
                confirm_text="Export",
            )
        return self.open_file_selector(context)


class CAR_EXPORTER_OT_import_manifest(Operator):
    bl_idname = "car_exporter.import_car_manifest"
    bl_label = "Import Car Manifest"
    bl_options = {"REGISTER"}

    filepath: StringProperty(
        name="Manifest JSON",
        description="Vehicle manifest JSON file to import into the current scene",
        subtype="FILE_PATH",
    )

    @classmethod
    def poll(cls, context):
        if track_exporter_active(context):
            cls.poll_message_set("Scene already has a VectorG track configuration")
            return False
        return True

    def execute(self, context):
        settings = scene_settings(context)
        manifest_path = Path(abspath(self.filepath))
        data = json.loads(manifest_path.read_text(encoding="utf-8"))
        if not isinstance(data, dict):
            self.report({"ERROR"}, "Vehicle manifest must be an object")
            return {"CANCELLED"}
        try:
            lods_config = parse_lods_config(data.get("lods"))
            ghost_config = parse_ghost_config(data.get("ghost"))
            shadow_config = parse_shadow_config(data.get("shadow"))
            ambient_shadow_config = parse_ambient_shadow_config(data.get("ambientShadow"))
            armature_config = parse_armature_config(data.get("armature"))
            lights_config = parse_lights_config(data.get("lights"))
            import_body = data.get("body")
            import_root = find_object(import_body.get("obj", "")) if isinstance(import_body, dict) else None
            if lights_config and import_root is None:
                raise ValueError("Manifest car root object is required to import lights")
        except ValueError as error:
            self.report({"ERROR"}, str(error))
            return {"CANCELLED"}
        removed_wheel_fields = {"sideFrictionStiffness", "brakeFactor", "sideFactor", "forwardFactor", "contactDamping"}
        pending_values = [data]
        while pending_values:
            value = pending_values.pop()
            if isinstance(value, dict):
                removed = removed_wheel_fields.intersection(value)
                if removed:
                    self.report({"ERROR"}, f"Vehicle manifest field {sorted(removed)[0]} is no longer supported")
                    return {"CANCELLED"}
                pending_values.extend(value.values())
            elif isinstance(value, list):
                pending_values.extend(value)
        manifest_version = data.get("version")
        if manifest_version != 8:
            self.report({"ERROR"}, "Only vehicle manifest version 8 can be imported")
            return {"CANCELLED"}
        if data.get("class") not in VEHICLE_CLASS_CODES:
            codes = ", ".join(code for code, _label, _description in VEHICLE_CLASS_ITEMS)
            self.report({"ERROR"}, f"Vehicle manifest class must be one of {codes}")
            return {"CANCELLED"}
        family = data.get("family")
        if not isinstance(family, str) or not CAR_FAMILY_PATTERN.fullmatch(family):
            self.report({"ERROR"}, "Vehicle manifest family must be 1-64 letters, numbers, underscores, or dashes")
            return {"CANCELLED"}
        stage = data.get("stage")
        if isinstance(stage, bool) or not isinstance(stage, int) or not 0 <= stage <= MAX_CAR_STAGE:
            self.report({"ERROR"}, f"Vehicle manifest stage must be a whole number between 0 and {MAX_CAR_STAGE}")
            return {"CANCELLED"}
        unlock_price = data.get("unlockPrice")
        if isinstance(unlock_price, bool) or not isinstance(unlock_price, int) or not 0 <= unlock_price <= MAX_UNLOCK_PRICE:
            self.report({"ERROR"}, f"Vehicle manifest unlockPrice must be a whole number between 0 and {MAX_UNLOCK_PRICE}")
            return {"CANCELLED"}
        engine = data.get("engine", {})
        if not isinstance(engine, dict) or "redlineRPM" not in engine:
            self.report({"ERROR"}, "Manifest engine.redlineRPM is required")
            return {"CANCELLED"}
        engine_braking = engine.get("engineBraking")
        if (
            isinstance(engine_braking, bool)
            or not isinstance(engine_braking, (int, float))
            or not math.isfinite(engine_braking)
            or engine_braking < 0
        ):
            self.report({"ERROR"}, "Manifest engine.engineBraking must be a finite nonnegative number")
            return {"CANCELLED"}
        if "finalDriveRatio" in engine or "gearRatios" in engine:
            self.report({"ERROR"}, "Manifest version 8 gearing must be configured by presets")
            return {"CANCELLED"}
        sounds = data.get("sounds", {})
        if not isinstance(sounds, dict):
            self.report({"ERROR"}, "Manifest sounds must be an object")
            return {"CANCELLED"}
        sound_pitch_offset = sounds.get("pitchOffset", 0)
        if (
            isinstance(sound_pitch_offset, bool)
            or not isinstance(sound_pitch_offset, (int, float))
            or not math.isfinite(sound_pitch_offset)
            or not -2400 <= sound_pitch_offset <= 2400
        ):
            self.report({"ERROR"}, "Manifest sounds.pitchOffset must be between -2400 and 2400 cents")
            return {"CANCELLED"}
        for slot in SOUND_SLOTS:
            if slot not in sounds or sounds[slot] is None:
                continue
            sound = sounds[slot]
            if not isinstance(sound, dict):
                self.report({"ERROR"}, f"Manifest sounds.{slot} must be an object or null")
                return {"CANCELLED"}
            if "source" not in sound:
                if "rpm" in sound:
                    self.report({"ERROR"}, f"Manifest sounds.{slot}.rpm requires a source")
                    return {"CANCELLED"}
            elif not isinstance(sound["source"], str) or not sound["source"].strip():
                self.report({"ERROR"}, f"Manifest sounds.{slot}.source must be a non-empty string")
                return {"CANCELLED"}
            for field, default in (("rpm", 1000), ("volume", 1)):
                value = sound.get(field, default)
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
                    self.report({"ERROR"}, f"Manifest sounds.{slot}.{field} must be a finite non-negative number")
                    return {"CANCELLED"}
                if field == "rpm" and slot in SOUND_RPM_SLOTS and value <= 0:
                    self.report({"ERROR"}, f"Manifest sounds.{slot}.rpm must be positive")
                    return {"CANCELLED"}
        body = data.get("body")
        if not isinstance(body, dict):
            self.report({"ERROR"}, "Manifest body must be an object")
            return {"CANCELLED"}
        downforce_points_data = body.get("downForcePoints", [])
        drag_per_downforce = body.get("dragPerDownforce")
        if (isinstance(drag_per_downforce, bool)
                or not isinstance(drag_per_downforce, (int, float))
                or not math.isfinite(drag_per_downforce)
                or not 0 <= drag_per_downforce <= 3.4028234663852886e38):
            self.report({"ERROR"}, "Manifest body.dragPerDownforce must be a finite non-negative physics scalar")
            return {"CANCELLED"}
        if manifest_version == 8:
            if not isinstance(downforce_points_data, list):
                self.report({"ERROR"}, "Manifest body.downForcePoints must be an array")
                return {"CANCELLED"}
            downforce_point_names = set()
            for point_index, point_data in enumerate(downforce_points_data):
                if not isinstance(point_data, dict):
                    self.report({"ERROR"}, f"Manifest downforce point {point_index} must be an object")
                    return {"CANCELLED"}
                display_name = point_data.get("name")
                if not isinstance(display_name, str) or not display_name.strip():
                    self.report({"ERROR"}, f"Manifest downforce point {point_index} name is invalid")
                    return {"CANCELLED"}
                normalized_name = display_name.strip().casefold()
                if normalized_name in downforce_point_names:
                    self.report({"ERROR"}, f"Duplicate manifest downforce point name: {display_name.strip()}")
                    return {"CANCELLED"}
                downforce_point_names.add(normalized_name)
                position = point_data.get("position")
                if (
                    not isinstance(position, list)
                    or len(position) != 3
                    or any(
                        isinstance(value, bool)
                        or not isinstance(value, (int, float))
                        or not math.isfinite(value)
                        for value in position
                    )
                ):
                    self.report({"ERROR"}, f"Manifest downforce point {point_index} position is invalid")
                    return {"CANCELLED"}
                max_force = point_data.get("maxForce")
                if (
                    isinstance(max_force, bool)
                    or not isinstance(max_force, (int, float))
                    or not math.isfinite(max_force)
                    or max_force < 0
                ):
                    self.report({"ERROR"}, f"Manifest downforce point {point_index} maxForce is invalid")
                    return {"CANCELLED"}
            if "downForce" in body:
                self.report({"ERROR"}, "Manifest version 8 must use body.downForcePoints")
                return {"CANCELLED"}
        body_colors_data = []
        if "colors" in body:
            body_colors_data = body["colors"]
            if not isinstance(body_colors_data, list) or not body_colors_data:
                self.report({"ERROR"}, "Manifest body.colors must contain at least one color")
                return {"CANCELLED"}
            color_names = set()
            material_names = set()
            for color_index, body_color in enumerate(body_colors_data):
                if not isinstance(body_color, dict):
                    self.report({"ERROR"}, f"Manifest body.colors[{color_index}] must be an object")
                    return {"CANCELLED"}
                display_name = body_color.get("name")
                material_name = body_color.get("material")
                if not isinstance(display_name, str) or not display_name.strip():
                    self.report({"ERROR"}, f"Manifest body.colors[{color_index}].name is invalid")
                    return {"CANCELLED"}
                normalized_name = display_name.strip().casefold()
                if normalized_name in color_names:
                    self.report({"ERROR"}, f"Duplicate manifest body color name: {display_name.strip()}")
                    return {"CANCELLED"}
                color_names.add(normalized_name)
                if not isinstance(material_name, str) or not material_name.strip():
                    self.report({"ERROR"}, f"Manifest body.colors[{color_index}].material is invalid")
                    return {"CANCELLED"}
                if material_name in material_names:
                    self.report({"ERROR"}, f"Duplicate manifest body color material: {material_name}")
                    return {"CANCELLED"}
                material_names.add(material_name)
                swatch = body_color.get("swatch")
                if (not isinstance(swatch, list) or not 1 <= len(swatch) <= MAX_SWATCH_COLORS
                        or not all(isinstance(color, str) and SWATCH_COLOR_PATTERN.fullmatch(color) for color in swatch)):
                    self.report({"ERROR"}, f"Manifest body.colors[{color_index}].swatch must be 1 to {MAX_SWATCH_COLORS} #rrggbb colors")
                    return {"CANCELLED"}
        steering_wheel = data.get("steeringWheel")
        if not isinstance(steering_wheel, dict):
            self.report({"ERROR"}, "Manifest steeringWheel must be an object")
            return {"CANCELLED"}
        driver_assists = data.get("driverAssists")
        if not isinstance(driver_assists, dict):
            self.report({"ERROR"}, "Manifest driverAssists must be an object")
            return {"CANCELLED"}
        assist_max_levels = {}
        for field in ("abs", "esc", "tractionControl"):
            config = driver_assists.get(field)
            max_level = config.get("maxLevel") if isinstance(config, dict) else None
            if isinstance(max_level, bool) or not isinstance(max_level, int) or max_level < 1:
                self.report({"ERROR"}, f"Manifest driverAssists.{field}.maxLevel must be a positive integer")
                return {"CANCELLED"}
            assist_max_levels[field] = max_level
        presets_data = data.get("presets")
        if not isinstance(presets_data, list) or not presets_data:
            self.report({"ERROR"}, "Manifest presets must contain at least one preset")
            return {"CANCELLED"}
        for preset_index, preset_data in enumerate(presets_data):
            if not isinstance(preset_data, dict):
                self.report({"ERROR"}, f"Manifest preset {preset_index} must be an object")
                return {"CANCELLED"}
            try:
                preset_differential_config(preset_data)
            except ValueError as error:
                self.report({"ERROR"}, f"Manifest preset {preset_index}: {error}")
                return {"CANCELLED"}
            gearing = preset_data.get("gearing")
            if not isinstance(gearing, dict):
                self.report({"ERROR"}, f"Manifest preset {preset_index}.gearing must be an object")
                return {"CANCELLED"}
            final_drive_ratio = gearing.get("finalDriveRatio")
            if (
                not isinstance(final_drive_ratio, (int, float))
                or not math.isfinite(final_drive_ratio)
                or final_drive_ratio <= 0
            ):
                self.report({"ERROR"}, f"Manifest preset {preset_index}.gearing.finalDriveRatio must be positive")
                return {"CANCELLED"}
            gear_ratios = gearing.get("gearRatios")
            if not isinstance(gear_ratios, dict) or gear_ratios.get("0") != 0:
                self.report({"ERROR"}, f"Manifest preset {preset_index}.gearing.gearRatios is invalid")
                return {"CANCELLED"}
            reverse_ratio = gear_ratios.get("-1")
            if (
                not isinstance(reverse_ratio, (int, float))
                or not math.isfinite(reverse_ratio)
                or reverse_ratio >= 0
            ):
                self.report({"ERROR"}, f"Manifest preset {preset_index} reverse ratio must be negative")
                return {"CANCELLED"}
            positive_gears = sorted(
                int(key) for key in gear_ratios
                if isinstance(key, str) and key.isdigit() and int(key) > 0
            )
            if not positive_gears or positive_gears != list(range(1, len(positive_gears) + 1)) or len(positive_gears) > 15:
                self.report({"ERROR"}, f"Manifest preset {preset_index} forward gears must be contiguous from 1 to 15")
                return {"CANCELLED"}
            if any(
                not isinstance(gear_ratios[str(index)], (int, float))
                or not math.isfinite(gear_ratios[str(index)])
                or gear_ratios[str(index)] <= 0
                for index in positive_gears
            ):
                self.report({"ERROR"}, f"Manifest preset {preset_index} forward gear ratios must be positive")
                return {"CANCELLED"}
            if set(gear_ratios) != {"-1", "0", *(str(index) for index in positive_gears)}:
                self.report({"ERROR"}, f"Manifest preset {preset_index}.gearing.gearRatios contains unsupported gears")
                return {"CANCELLED"}
            steering_angle = preset_data.get("maxSteeringAngle")
            if not isinstance(steering_angle, (int, float)) or not math.isfinite(steering_angle) or not 1 <= steering_angle <= 90:
                self.report({"ERROR"}, f"Manifest preset {preset_index}.maxSteeringAngle is invalid")
                return {"CANCELLED"}
            road_wheel_curve = preset_data.get("roadWheelCurve", 0.5)
            if (
                isinstance(road_wheel_curve, bool)
                or not isinstance(road_wheel_curve, (int, float))
                or not math.isfinite(road_wheel_curve)
                or not 0 <= road_wheel_curve <= 1
            ):
                self.report({"ERROR"}, f"Manifest preset {preset_index}.roadWheelCurve must be between 0 and 1")
                return {"CANCELLED"}
            ackermann = preset_data.get("ackermann")
            if (
                isinstance(ackermann, bool)
                or not isinstance(ackermann, (int, float))
                or not math.isfinite(ackermann)
                or not -1 <= ackermann <= 1
            ):
                self.report({"ERROR"}, f"Manifest preset {preset_index}.ackermann must be between -1 and 1")
                return {"CANCELLED"}
            rotation = preset_data.get("maxDegreesOfRotation")
            if not isinstance(rotation, (int, float)) or not math.isfinite(rotation) or not 90 <= rotation <= 2160:
                self.report({"ERROR"}, f"Manifest preset {preset_index}.maxDegreesOfRotation is invalid")
                return {"CANCELLED"}
            brake_bias = preset_data.get("brakeBias")
            if (
                not isinstance(brake_bias, (int, float))
                or not math.isfinite(brake_bias)
                or not 0 <= brake_bias <= 1
            ):
                self.report({"ERROR"}, f"Manifest preset {preset_index}.brakeBias must be between 0 and 1")
                return {"CANCELLED"}
            anti_roll_bars = preset_data.get("antiRollBars")
            if not isinstance(anti_roll_bars, dict):
                self.report({"ERROR"}, f"Manifest preset {preset_index}.antiRollBars must be an object")
                return {"CANCELLED"}
            for axle in ("front", "rear"):
                value = anti_roll_bars.get(axle)
                if (
                    not isinstance(value, (int, float))
                    or not math.isfinite(value)
                    or not 1 <= value <= 40
                ):
                    self.report({"ERROR"}, f"Manifest preset {preset_index}.antiRollBars.{axle} must be between 1 and 40")
                    return {"CANCELLED"}
            for field, max_level in (
                ("absLevel", assist_max_levels["abs"]),
                ("escLevel", assist_max_levels["esc"]),
                ("tractionControlLevel", assist_max_levels["tractionControl"]),
            ):
                value = preset_data.get(field)
                if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= max_level:
                    self.report(
                        {"ERROR"},
                        f"Manifest preset {preset_index}.{field} must be an integer between 0 and {max_level}",
                    )
                    return {"CANCELLED"}
            preset_wheels = preset_data.get("wheels") or {}
            if not isinstance(preset_wheels, dict):
                self.report({"ERROR"}, f"Manifest preset {preset_index}.wheels must be an object")
                return {"CANCELLED"}
            for group, key, _steering in WHEEL_KEYS:
                group_wheels = preset_wheels.get(group)
                if not isinstance(group_wheels, dict) or not isinstance(group_wheels.get(key), dict):
                    self.report({"ERROR"}, f"Manifest preset {preset_index} {group} {key.upper()} must be an object")
                    return {"CANCELLED"}
                wheel_data = group_wheels[key]
                finite_fields = (
                    "pressure", "camber", "toe", "suspensionOffset",
                    "suspensionStiffness", "dampingBump", "dampingRebound",
                    "maxBrakeForce", "gripFactor",
                )
                finite_fields += ("caster",)
                if any(
                    not isinstance(wheel_data.get(field), (int, float))
                    or not math.isfinite(wheel_data[field])
                    for field in finite_fields
                ):
                    self.report({"ERROR"}, f"Manifest preset {preset_index} {group} {key.upper()} values must be finite")
                    return {"CANCELLED"}
                if wheel_data.get("tireType") not in TIRE_TYPES:
                    self.report({"ERROR"}, f"Manifest preset {preset_index} {group} {key.upper()} tireType is invalid")
                    return {"CANCELLED"}
                if not 1.0 <= wheel_data["pressure"] <= 3.8:
                    self.report({"ERROR"}, f"Manifest preset {preset_index} {group} {key.upper()} pressure is invalid")
                    return {"CANCELLED"}
                caster = wheel_data.get("caster", 0.0)
                if not -15.0 <= caster <= 15.0:
                    self.report({"ERROR"}, f"Manifest preset {preset_index} {group} {key.upper()} caster is invalid")
                    return {"CANCELLED"}
                if not -0.25 <= wheel_data["suspensionOffset"] <= 0.5:
                    self.report({"ERROR"}, f"Manifest preset {preset_index} {group} {key.upper()} suspensionOffset is invalid")
                    return {"CANCELLED"}
                non_negative_fields = (
                    "suspensionStiffness", "dampingBump", "dampingRebound",
                    "maxBrakeForce",
                )
                if any(wheel_data[field] < 0 for field in non_negative_fields):
                    self.report({"ERROR"}, f"Manifest preset {preset_index} {group} {key.upper()} handling values must be non-negative")
                    return {"CANCELLED"}
                if not 0.5 <= wheel_data["gripFactor"] <= 2.0:
                    self.report({"ERROR"}, f"Manifest preset {preset_index} {group} {key.upper()} gripFactor must be between 0.5 and 2.0")
                    return {"CANCELLED"}

        try:
            loaded_sounds = load_manifest_sound_samples(sounds, manifest_path)
        except ValueError as error:
            self.report({"ERROR"}, str(error))
            return {"CANCELLED"}

        settings.is_configured = True
        import_lods_config(settings, lods_config)
        import_ghost_config(settings, ghost_config)
        import_shadow_config(settings, shadow_config)
        import_ambient_shadow_config(settings, ambient_shadow_config)
        import_armature_config(settings, armature_config)
        settings.car_id = data.get("id", data.get("name", settings.car_id))
        settings.package_version = str(data.get("packageVersion", settings.package_version))
        settings.display_name = data.get("displayName", data.get("name", settings.display_name))
        settings.car_class = data["class"]
        settings.family = "" if data["family"] == settings.car_id else data["family"]
        settings.stage = data["stage"]
        settings.unlock_price = data["unlockPrice"]
        settings.sound_pitch_offset = round(sound_pitch_offset)
        settings.use_custom_sounds = any(slot in sounds for slot in SOUND_SLOTS)
        for slot, meta in SOUND_SLOTS.items():
            sound = sounds.get(slot)
            setattr(settings, f"sound_{slot}_enabled", slot not in sounds or sound is not None)
            setattr(settings, f"sound_{slot}", loaded_sounds.get(slot))
            setattr(settings, f"sound_{slot}_override_volume", isinstance(sound, dict) and "volume" in sound)
            if not isinstance(sound, dict):
                continue
            setattr(settings, f"sound_{slot}_volume", sound.get("volume", meta["volume"]))
            if slot in SOUND_RPM_SLOTS:
                setattr(settings, f"sound_{slot}_rpm", sound.get("rpm", meta["rpm"]))
        track_types = data.get("trackTypes")
        if isinstance(track_types, list):
            tags = set(track_types)
            settings.vehicle_tag_tarmac = "tarmac" in tags
            settings.vehicle_tag_offroad = "offroad" in tags
        settings.drive = engine.get("drive", settings.drive)
        settings.hp = engine.get("hp", settings.hp)
        settings.max_rpm = engine.get("maxRPM", settings.max_rpm)
        settings.idle_rpm = engine.get("idleRPM", settings.idle_rpm)
        settings.redline_rpm = engine["redlineRPM"]
        settings.rev_limit = engine.get("revLimit", settings.rev_limit)
        settings.engine_inertia = engine.get("inertia", settings.engine_inertia)
        settings.engine_braking = engine["engineBraking"]
        settings.engine_friction_torque = engine.get("frictionTorque", settings.engine_friction_torque)
        settings.clutch_response = engine.get("clutchResponse", settings.clutch_response)
        settings.shift_cooldown = engine.get("shiftCooldown", settings.shift_cooldown)
        settings.auto_blip = engine.get("autoBlip") is True
        settings.auto_blip_duration = engine.get("autoBlipDuration", settings.auto_blip_duration)
        settings.torque_factor = engine.get("torqueFactor", settings.torque_factor)
        set_object_pointer(settings, "car_root_object", body.get("obj", ""))
        if not settings.car_root_object and downforce_points_data:
            self.report({"ERROR"}, "Manifest car root object is required to import downforce points")
            return {"CANCELLED"}
        set_object_pointer(settings, "center_of_mass_object", body.get("centerOfMass", ""))
        settings.air_drag = body.get("airDrag", settings.air_drag)
        settings.drag_per_downforce = drag_per_downforce
        for point in settings.down_force_points:
            helper = point.object_ref
            if helper and helper.get(DOWNFORCE_HELPER_PROP):
                bpy.data.objects.remove(helper, do_unlink=True)
        settings.down_force_points.clear()
        if manifest_version == 8:
            for point_index, point_data in enumerate(downforce_points_data):
                helper = create_car_helper(
                    context,
                    settings,
                    next_helper_name("downforce"),
                    "SINGLE_ARROW",
                    0.4,
                    DOWNFORCE_HELPER_PROP,
                )
                helper.location = game_position_to_blender(point_data["position"])
                helper.rotation_euler = (math.pi, 0.0, 0.0)
                point = settings.down_force_points.add()
                point.display_name = point_data["name"].strip()
                point.object_ref = helper
                point.max_force = point_data["maxForce"]
        settings.abs_max_level = assist_max_levels["abs"]
        settings.esc_max_level = assist_max_levels["esc"]
        settings.traction_control_max_level = assist_max_levels["tractionControl"]
        settings.body_colors.clear()
        for body_color_data in body_colors_data:
            body_color = settings.body_colors.add()
            body_color.display_name = body_color_data["name"].strip()
            set_material_pointer(body_color, "material", body_color_data["material"])
            swatch = body_color_data["swatch"]
            body_color.swatch_color_count = len(swatch)
            for prop, value in zip(SWATCH_COLOR_PROPS, swatch):
                setattr(body_color, prop, hex_swatch(value))
        settings.active_body_color_index = 0

        colliders = body.get("colliders") or []
        settings.colliders.clear()
        for collider_data in colliders:
            collider = settings.colliders.add()
            set_object_pointer(collider, "object_ref", collider_data.get("obj", ""))
            collider.collider_type = collider_data.get("type", "trimesh")
            collider.mass = collider_data.get("mass", 0.0)
            collider.edge_radius = collider_data.get("edgeRadius", 0.0)

        wheels = data.get("wheels") or {}
        settings.wheels.clear()
        if isinstance(wheels, dict):
            for group, group_wheels in wheels.items():
                if isinstance(group_wheels, dict):
                    for key, wheel_data in group_wheels.items():
                        add_wheel_from_config(settings, group, key, wheel_data)
        ensure_default_wheels(settings)
        settings.presets.clear()
        settings.preset_schema_version = 8
        for preset_data in presets_data:
            if not isinstance(preset_data, dict):
                continue
            preset = settings.presets.add()
            preset.preset_id = str(preset_data.get("id", next_preset_id(settings)))
            preset.display_name = str(preset_data.get("name", preset.preset_id))
            preset.max_steering_angle = preset_data["maxSteeringAngle"]
            preset.road_wheel_curve = preset_data.get("roadWheelCurve", 0.5)
            preset.ackermann = preset_data["ackermann"]
            preset.max_degrees_of_rotation = preset_data["maxDegreesOfRotation"]
            preset.front_anti_roll_bar_stiffness = preset_data["antiRollBars"]["front"]
            preset.rear_anti_roll_bar_stiffness = preset_data["antiRollBars"]["rear"]
            preset.abs_level = preset_data["absLevel"]
            preset.esc_level = preset_data["escLevel"]
            preset.traction_control_level = preset_data["tractionControlLevel"]
            preset.brake_bias = preset_data["brakeBias"]
            differential = preset_differential_config(preset_data)
            for key, prop, _default in DIFFERENTIAL_FIELDS:
                setattr(preset, prop, differential[key])
            gearing = preset_data["gearing"]
            ratios = gearing["gearRatios"]
            preset.final_drive_ratio = gearing["finalDriveRatio"]
            preset.reverse_ratio = ratios["-1"]
            positive_gears = sorted(int(key) for key in ratios if key.isdigit() and int(key) > 0)
            preset.forward_gear_count = len(positive_gears)
            for gear_index in positive_gears:
                setattr(preset, f"gear_{gear_index}", ratios[str(gear_index)])
            preset_wheels = preset_data.get("wheels") or {}
            for group in ("front", "rear"):
                group_wheels = preset_wheels.get(group) or {}
                wheel_data = group_wheels.get("l") or group_wheels.get("r") or {}
                wheel = getattr(preset, group)
                wheel.tire_type = wheel_data.get("tireType", "mixed")
                wheel.pressure = wheel_data.get("pressure", 2.0)
                wheel.camber = wheel_data.get("camber", -4.0 if group == "front" else -3.0)
                wheel.caster = wheel_data.get("caster", 0.0)
                wheel.toe = wheel_data.get("toe", -0.15 if group == "front" else 0.2)
                wheel.suspension_offset = wheel_data.get("suspensionOffset", 0.0)
                wheel.bump_travel = wheel_data.get("bumpTravel", 0.1)
                wheel.droop_travel = wheel_data.get("droopTravel", 0.1)
                wheel.suspension_stiffness = wheel_data["suspensionStiffness"]
                wheel.damping_bump = wheel_data["dampingBump"]
                wheel.damping_rebound = wheel_data["dampingRebound"]
                wheel.max_brake_force = wheel_data.get("maxBrakeForce", 1000.0)
                wheel.grip_factor = wheel_data.get("gripFactor", 1.0)
        ensure_default_presets(settings)
        settings.active_preset_index = 0

        torque = engine.get("torqueCurve", {})
        if torque:
            settings.max_torque = max(float(value) for value in torque.values())
            apply_imported_torque_curve(settings, torque)
        for rpm in (1000, 2000, 3000, 4000, 5000, 6000, 7000, 8000):
            setattr(settings, f"torque_{rpm}", torque.get(str(rpm), getattr(settings, f"torque_{rpm}")))

        turbo = engine.get("turbo", {})
        settings.turbo_enabled = turbo.get("enabled", settings.turbo_enabled)
        settings.turbo_boost = turbo.get("boost", settings.turbo_boost)
        settings.turbo_boost_rpm = int(round(turbo.get("boostRpm", settings.turbo_boost_rpm)))
        settings.turbo_spool_time = turbo.get("spoolTime", settings.turbo_spool_time)
        set_object_pointer(settings, "steering_wheel_object", steering_wheel.get("obj", ""))
        settings.steering_wheel_spin_axis = GAME_AXIS_TO_BLENDER.get(
            tuple(steering_wheel.get("spinLocalAxis", [0, 0, -1])),
            "y",
        )

        import_lights_config(context, settings, lights_config)

        dashboard = data.get("dashboard", {})
        screen = dashboard.get("screen", {}) if isinstance(dashboard, dict) else {}
        if isinstance(screen, dict):
            set_object_pointer(settings, "dashboard_screen_object", screen.get("obj", ""))
        else:
            settings.dashboard_screen_object = None
        import_needle_configs(settings, dashboard if isinstance(dashboard, dict) else {})
        animations = data.get("animations", {})
        import_animation_configs(settings, animations if isinstance(animations, dict) else {})

        cameras = data.get("cameras", {})
        for name, attr in (
            ("chase_cam", "chase"),
            ("cockpit_cam", "cockpit"),
            ("hood_cam", "hood"),
            ("roof_cam", "roof"),
        ):
            camera = cameras.get(name, {})
            set_object_pointer(settings, f"{attr}_camera_object", camera.get("obj", ""))
            setattr(settings, f"{attr}_fov", camera.get("fov", getattr(settings, f"{attr}_fov")))

        create_size_guide(settings)
        self.report({"INFO"}, "Imported config values into scene settings")
        return {"FINISHED"}

    def invoke(self, context, event):
        context.window_manager.fileselect_add(self)
        return {"RUNNING_MODAL"}


# The wipe map preview: its draw handler, and the saved map's cells decoded once for each saved map.
wipe_map_preview = {"handler": None, "source": None, "moments": None}
# Seconds of the cycle, as a part of it, in which a wiped cell turns wet again in the preview.
WIPE_PREVIEW_WET_AGAIN = 0.55
WIPE_PREVIEW_COUNT_COLOURS = (
    (0.55, 0.55, 0.55, 0.25),
    (0.71, 0.83, 0.96, 0.7),
    (0.52, 0.72, 0.92, 0.7),
    (0.22, 0.54, 0.87, 0.75),
    (0.05, 0.27, 0.49, 0.8),
)
WIPE_PREVIEW_CLEAR = np.array((0.95, 0.95, 0.95, 0.15))
WIPE_PREVIEW_WET = np.array((0.09, 0.37, 0.65, 0.75))


def wipe_map_cells(config):
    """The saved map's moments as a (rows, columns, moments) array of cycle places from 0 to 1, NaN for none."""
    source = config["wipes"]
    if wipe_map_preview["source"] != source:
        raw = np.frombuffer(base64.b64decode(source), dtype=np.uint8).astype(np.float64)
        raw = raw.reshape(config["rows"], config["columns"], WIPE_MAP_MOMENTS)
        wipe_map_preview["moments"] = np.where(raw > 0, (raw - 1) / 255.0, np.nan)
        wipe_map_preview["source"] = source
    return wipe_map_preview["moments"]


def draw_wipe_map():
    context = bpy.context
    settings = getattr(context.scene, "car_exporter", None) if context.scene else None
    if not settings or not settings.show_wipe_map or not settings.car_root_object:
        return
    config = saved_wipe_map(settings)
    if not config:
        return
    try:
        moments = wipe_map_cells(config)
    except (KeyError, ValueError, TypeError):
        return
    rows, columns = moments.shape[:2]
    known = ~np.isnan(moments)
    playing = bool(context.screen and context.screen.is_animation_playing) and settings.wipers_action is not None
    if playing:
        # Where the cycle is now, and how long ago a blade left each cell, as parts of the cycle.
        start, end = settings.wipers_action.frame_range
        scene = context.scene
        place = ((scene.frame_current + scene.frame_subframe - start) % (end - start)) / (end - start)
        ages = np.where(known, (place - np.nan_to_num(moments)) % 1.0, np.inf).min(axis=2)
        wet = np.clip(np.where(np.isinf(ages), 1.0, ages / WIPE_PREVIEW_WET_AGAIN), 0.0, 1.0)
        colours = WIPE_PREVIEW_CLEAR + (WIPE_PREVIEW_WET - WIPE_PREVIEW_CLEAR) * wet[..., None]
    else:
        palette = np.array(WIPE_PREVIEW_COUNT_COLOURS)
        colours = palette[np.minimum(known.sum(axis=2), len(palette) - 1)]
    root = settings.car_root_object.matrix_world
    origin = game_position_to_blender(config["origin"])
    across = game_position_to_blender(config["across"])
    up = game_position_to_blender(config["up"])
    cell = config["width"] / columns
    # Two triangles for each cell, a little smaller than the cell so the grid shows.
    low, high = 0.06, 0.94
    offsets = np.array(((low, low), (high, low), (high, high), (low, low), (high, high), (low, high)))
    ys, xs = np.mgrid[0:rows, 0:columns]
    u = xs[..., None] + offsets[:, 0]
    v = ys[..., None] + offsets[:, 1]
    local = np.array(origin) + (u[..., None] * np.array(across) + v[..., None] * np.array(up)) * cell
    matrix = np.array(root)
    world = local.reshape(-1, 3) @ matrix[:3, :3].T + matrix[:3, 3]
    colour = np.repeat(colours.reshape(-1, 4), 6, axis=0)
    shader = gpu.shader.from_builtin("FLAT_COLOR")
    batch = batch_for_shader(shader, "TRIS", {"pos": world.astype(np.float32), "color": colour.astype(np.float32)})
    # Drawn over everything: the curved glass would hide parts of the flat map.
    gpu.state.blend_set("ALPHA")
    gpu.state.depth_test_set("NONE")
    shader.bind()
    batch.draw(shader)
    gpu.state.blend_set("NONE")


def draw_wipe_map_rows(layout, settings):
    row = layout.row(align=True)
    row.operator("car_exporter.build_wipe_map", icon="FILE_REFRESH")
    row.prop(settings, "show_wipe_map", text="Show", toggle=True, icon="HIDE_OFF" if settings.show_wipe_map else "HIDE_ON")
    config = saved_wipe_map(settings)
    if config:
        layout.label(text=f"Wipe map {config.get('columns')} × {config.get('rows')} cells, built "
                          f"{settings.windshield_wipe_map_built or 'earlier'}", icon="CHECKMARK")
    else:
        layout.label(text="No wipe map: build it before the export", icon="ERROR")


def draw_split_prop(layout, data, prop_name, label=None, **kwargs):
    split = layout.split(factor=0.4, align=True)
    property_label = label or data.bl_rna.properties[prop_name].name
    split.label(text=property_label)
    split.prop(data, prop_name, text="", **kwargs)


def draw_refresh_prop(layout, data, prop_name, operator):
    """A split property row ending in a refresh icon that runs `operator`; returns the operator's properties."""
    split = layout.split(factor=0.4, align=True)
    split.label(text=data.bl_rna.properties[prop_name].name)
    row = split.row(align=True)
    row.prop(data, prop_name, text="")
    return row.operator(operator, text="", icon="FILE_REFRESH")


def draw_split_label(layout, label, value, tooltip=""):
    split = layout.split(factor=0.4, align=True)
    split.label(text=label)
    value_row = split.row(align=True)
    value_row.label(text=value)
    if tooltip:
        help_op = value_row.operator("car_exporter.tooltip_label", text="", icon="HELP", emboss=False)
        help_op.tooltip = tooltip


def draw_body_colors(layout, settings):
    header = layout.row(align=True)
    header.label(text="Body Colors")
    header.operator("car_exporter.add_body_color", text="", icon="ADD")
    header.operator("car_exporter.remove_body_color", text="", icon="REMOVE")
    move_up = header.operator("car_exporter.move_body_color", text="", icon="TRIA_UP")
    move_up.direction = "UP"
    move_down = header.operator("car_exporter.move_body_color", text="", icon="TRIA_DOWN")
    move_down.direction = "DOWN"
    layout.template_list(
        "CAR_EXPORTER_UL_body_colors",
        "",
        settings,
        "body_colors",
        settings,
        "active_body_color_index",
        rows=3,
    )
    index = settings.active_body_color_index
    if not (0 <= index < len(settings.body_colors)):
        layout.label(text="Add body colors to export selectable material names", icon="INFO")
        return
    body_color = settings.body_colors[index]
    draw_split_prop(layout, body_color, "display_name")
    draw_split_prop(layout, body_color, "material")
    # One row: a square per swatch color, then add and remove buttons.
    split = layout.split(factor=0.4, align=True)
    split.label(text="Swatch")
    row = split.row(align=True)
    row.alignment = "LEFT"
    for prop in SWATCH_COLOR_PROPS[:body_color.swatch_color_count]:
        square = row.row(align=True)
        square.ui_units_x = 1.5
        square.prop(body_color, prop, text="")
    if body_color.swatch_color_count < MAX_SWATCH_COLORS:
        row.operator("car_exporter.add_swatch_color", text="", icon="ADD")
    if body_color.swatch_color_count > 1:
        row.operator("car_exporter.remove_swatch_color", text="", icon="REMOVE")
    if index == 0:
        layout.label(text="Index 0 is the default body color", icon="CHECKMARK")


def draw_vehicle_tags(layout, settings):
    split = layout.split(factor=0.4, align=True)
    split.label(text="Track Types")
    tag_buttons = split.grid_flow(row_major=True, columns=2, even_columns=True, even_rows=True, align=True)
    tag_buttons.prop(settings, "vehicle_tag_tarmac", text="Tarmac", toggle=True)
    tag_buttons.prop(settings, "vehicle_tag_offroad", text="Offroad", toggle=True)


def draw_torque_curve(layout, settings):
    draw_split_prop(layout, settings, "max_torque")
    draw_split_prop(layout, settings, "torque_factor")
    layout.operator("car_exporter.reset_torque_curve", text="Reset Curve")
    node = get_torque_curve_node(create=False)
    if node:
        layout.template_curve_mapping(node, "mapping", type="NONE")
    else:
        layout.label(text="Torque curve initializing")


def draw_colliders(layout, settings):
    header = layout.row(align=True)
    header.label(text="")
    header.operator("car_exporter.add_collider", text="Add", icon="ADD")

    if len(settings.colliders) == 0:
        layout.label(text="No colliders configured")
        return

    for index, collider in enumerate(settings.colliders):
        row = layout.row(align=True)
        row.label(text=f"Collider {index + 1}")
        remove = row.operator("car_exporter.remove_collider", text="", icon="REMOVE")
        remove.index = index
        draw_split_prop(layout, collider, "object_ref", label="Object")
        draw_split_prop(layout, collider, "collider_type", label="Type")
        if collider.collider_type == "roundCuboid":
            draw_split_prop(layout, collider, "edge_radius", label="Edge Radius")
        draw_split_prop(layout, collider, "mass")


def draw_wheels(layout, settings):
    if len(settings.wheels) == 0:
        ensure_default_wheels(settings)

    for index, wheel in enumerate(settings.wheels):
        if index > 0:
            layout.separator()
        row = layout.row(align=True)
        row.label(text=WHEEL_LABELS.get((wheel.group, wheel.key), f"Wheel {index + 1}"))
        draw_split_prop(layout, wheel, "steering")
        draw_split_prop(layout, wheel, "suspension_ref")
        draw_split_prop(layout, wheel, "hub_ref")
        draw_split_prop(layout, wheel, "wheel_ref", label="Spin")
        draw_split_prop(layout, wheel, "pivot_ref")
        if wheel.pivot_ref:
            draw_split_prop(layout, wheel, "pivot_tilt")
        draw_split_prop(layout, wheel, "up_local_axis")
        draw_split_prop(layout, wheel, "spin_local_axis")
        draw_split_prop(layout, wheel, "radius")
        draw_split_prop(layout, wheel, "width")
        draw_split_prop(layout, wheel, "section_height")


def draw_armature(layout, settings):
    header = layout.row(align=True)
    header.alignment = "LEFT"
    header.use_property_split = False
    header.use_property_decorate = False
    header.label(text="Armature")
    header.separator(factor=0.5)
    header.prop(settings, "armature_enabled", text="")
    if not settings.armature_enabled:
        return
    layout.separator()
    draw_split_prop(layout, settings, "armature_object")
    rig = settings.armature_object
    inputs = layout.column()
    inputs.enabled = rig is not None and rig.type == "ARMATURE"
    inputs.operator("car_exporter.add_armature_joint", icon="ADD")
    for index, joint in enumerate(settings.armature_joints):
        box = inputs.box()
        row = box.row(align=True)
        row.label(text=joint.bone or f"Joint {index + 1}")
        row.operator("car_exporter.remove_armature_joint", text="", icon="REMOVE").index = index
        if rig and rig.type == "ARMATURE":
            box.prop_search(joint, "bone", rig.data, "bones")
        else:
            box.prop(joint, "bone")
        draw_split_prop(box, joint, "base_attachment")
        draw_split_prop(box, joint, "tip_attachment")
        if joint.tip_attachment != "none":
            draw_split_prop(box, joint, "stretch")
    layout.label(text="Bone head and tail define the attachment offsets", icon="INFO")


def mesh_triangle_count(mesh):
    loops = np.empty(len(mesh.polygons), dtype=np.int32)
    mesh.polygons.foreach_get("loop_total", loops)
    return int(loops.sum()) - 2 * len(loops)


def sync_lod_level_rows_later():
    """Draw code may not change data: the rows for newly found levels are added from a timer."""
    for scene in bpy.data.scenes:
        settings = getattr(scene, "car_exporter", None)
        if settings and settings.is_configured:
            sync_lod_level_rows(settings)
    return None


# Share of the panel width for each LODs table column: unfold, eye, export, level, screen size, meshes, triangles.
LOD_COLUMN_SHARES = (0.06, 0.06, 0.06, 0.16, 0.26, 0.18, 0.22)


def lod_cells(layout):
    """One LODs table row's cells, split by fixed shares of the row, so the header and level rows line up
    at any panel width."""
    cells = []
    rest = layout
    remaining = sum(LOD_COLUMN_SHARES)
    for share in LOD_COLUMN_SHARES[:-1]:
        rest = rest.split(factor=share / remaining, align=True)
        cells.append(rest.row(align=True))
        remaining -= share
    cells.append(rest.row(align=True))
    return cells


def draw_lods(layout, settings):
    header = layout.row(align=True)
    header.alignment = "LEFT"
    header.use_property_split = False
    header.use_property_decorate = False
    header.label(text="LODs")
    header.separator(factor=0.5)
    header.prop(settings, "lods_enabled", text="")
    if not settings.lods_enabled:
        return
    found = car_lod_meshes(settings)
    if not found:
        layout.label(text="No mesh under Car Root is named <part>_LOD<n>", icon="INFO")
        return
    if any(lod_level_row(settings, level) is None for level in found):
        if not bpy.app.timers.is_registered(sync_lod_level_rows_later):
            bpy.app.timers.register(sync_lod_level_rows_later, first_interval=0.0)
    for cell, text in zip(lod_cells(layout), ("", "", "", "Level", "Screen Size (%)", "Meshes", "Triangles")):
        cell.label(text=text)
    exported = set(exported_lod_levels(settings, found))
    for level, objects in found.items():
        row_settings = lod_level_row(settings, level)
        if row_settings is None:
            continue
        unfold, eye, export, name, screen_size, meshes, triangles = lod_cells(layout)
        unfold.prop(row_settings, "expanded", text="", emboss=False,
                    icon="TRIA_DOWN" if row_settings.expanded else "TRIA_RIGHT")
        visible = any(obj.visible_get() for obj in objects)
        eye.operator("car_exporter.toggle_lod_visibility", text="", emboss=False,
                     icon="HIDE_OFF" if visible else "HIDE_ON").level = level
        export.enabled = level != 0
        export.prop(row_settings, "export", text="")
        for cell in (name, screen_size, meshes, triangles):
            cell.active = level in exported
        name.label(text=f"LOD{level}")
        screen_size.prop(row_settings, "screen_height", text="")
        meshes.label(text=str(len(objects)))
        triangles.label(text=f"{sum(mesh_triangle_count(obj.data) for obj in objects):,}")
        if row_settings.expanded:
            meshes = layout.box().column(align=True)
            for obj in objects:
                meshes.label(text=f"{obj.name} · {obj.parent.name if obj.parent else 'no parent'}")
    last = next((level for level in reversed(list(found)) if level in exported), None)
    if last is not None:
        layout.label(text=f"Culled below LOD{last}'s Screen Size")


def draw_ghost(layout, settings):
    layout.label(text="Ghost")
    if settings.lods_enabled:
        split = layout.split(factor=0.4)
        split.label(text="Ghost Default LOD")
        split.menu("CAR_EXPORTER_MT_ghost_lod", text=f"LOD{settings.ghost_lod}")
    for prop, target in (("ghost_shadow_object", "SHADOW"), ("ghost_shadow_plane_object", "SHADOW_PLANE")):
        draw_refresh_prop(layout, settings, prop, "car_exporter.generate_ghost_shadow").target = target


def draw_custom_shadow(layout, settings):
    header = layout.row(align=True)
    header.alignment = "LEFT"
    header.use_property_split = False
    header.use_property_decorate = False
    header.label(text="Custom Shadow")
    header.separator(factor=0.5)
    header.prop(settings, "shadow_enabled", text="")
    if not settings.shadow_enabled:
        return
    layout.separator()
    inputs = layout.column()
    draw_refresh_prop(inputs, settings, "shadow_object", "car_exporter.generate_shadow_mesh")
    draw_refresh_prop(inputs, settings, "ambient_shadow_object", "car_exporter.generate_ambient_shadow")


def draw_presets(layout, settings):
    header = layout.row(align=True)
    header.label(text="Car Presets")
    header.operator("car_exporter.add_preset", text="", icon="ADD")
    header.operator("car_exporter.remove_preset", text="", icon="REMOVE")
    move_up = header.operator("car_exporter.move_preset", text="", icon="TRIA_UP")
    move_up.direction = "UP"
    move_down = header.operator("car_exporter.move_preset", text="", icon="TRIA_DOWN")
    move_down.direction = "DOWN"
    layout.template_list(
        "CAR_EXPORTER_UL_presets",
        "",
        settings,
        "presets",
        settings,
        "active_preset_index",
        rows=3,
    )
    preset = active_preset(settings)
    if not preset:
        layout.label(text="Add a car preset to configure adjustments", icon="INFO")
        return
    draw_split_prop(layout, preset, "preset_id")
    draw_split_prop(layout, preset, "display_name")
    draw_split_prop(layout, preset, "max_steering_angle")
    draw_split_prop(layout, preset, "road_wheel_curve")
    draw_split_prop(layout, preset, "ackermann")
    draw_split_prop(layout, preset, "max_degrees_of_rotation")
    draw_split_prop(layout, preset, "front_anti_roll_bar_stiffness")
    draw_split_prop(layout, preset, "rear_anti_roll_bar_stiffness")
    draw_split_prop(layout, preset, "abs_level")
    draw_split_prop(layout, preset, "esc_level")
    draw_split_prop(layout, preset, "traction_control_level")
    draw_split_prop(layout, preset, "brake_bias")

    gearing_box = layout.box()
    gearing_box.label(text="Gearing")
    draw_split_prop(gearing_box, preset, "reverse_ratio")
    draw_split_prop(gearing_box, preset, "forward_gear_count")
    for index in range(1, preset.forward_gear_count + 1):
        draw_split_prop(gearing_box, preset, f"gear_{index}")
    draw_split_prop(gearing_box, preset, "final_drive_ratio")

    draw_differential(layout.box(), settings)

    for group in ("front", "rear"):
        axle_box = layout.box()
        axle_box.label(text=f"{group.title()} Wheels")
        wheel = getattr(preset, group)
        draw_split_prop(axle_box, wheel, "tire_type")
        draw_split_prop(axle_box, wheel, "pressure")
        draw_split_prop(axle_box, wheel, "camber")
        draw_split_prop(axle_box, wheel, "caster")
        draw_split_prop(axle_box, wheel, "toe")
        offset_row = axle_box.row(align=True)
        offset_split = offset_row.split(factor=0.4, align=True)
        offset_split.label(text=wheel.bl_rna.properties["suspension_offset"].name)
        offset_value = offset_split.row(align=True)
        offset_value.prop(wheel, "suspension_offset", text="")
        calculate = offset_value.operator("car_exporter.calculate_suspension_offset", text="", icon="FILE_REFRESH")
        calculate.axle = group
        draw_split_prop(axle_box, wheel, "bump_travel")
        draw_split_prop(axle_box, wheel, "droop_travel")
        draw_split_prop(axle_box, wheel, "suspension_stiffness_kg")
        draw_split_prop(axle_box, wheel, "damping_bump_kg")
        draw_split_prop(axle_box, wheel, "damping_rebound_kg")
        brake_row = axle_box.row(align=True)
        brake_split = brake_row.split(factor=0.4, align=True)
        brake_split.label(text=wheel.bl_rna.properties["max_brake_force_kg"].name)
        brake_value = brake_split.row(align=True)
        brake_value.prop(wheel, "max_brake_force_kg", text="")
        estimate = brake_value.operator("car_exporter.estimate_brake_force", text="", icon="FILE_REFRESH")
        estimate.axle = group
        draw_split_prop(axle_box, wheel, "grip_factor")


def draw_differential(layout, settings):
    layout.label(text="Differential")
    preset = active_preset(settings)
    if not preset:
        layout.label(text="Add a car preset to configure differential", icon="INFO")
        return
    drive = settings.drive.lower()
    for axle in ("front", "rear"):
        if drive == "awd" or drive == ("fwd" if axle == "front" else "rwd"):
            draw_split_prop(layout, preset, f"{axle}_accel_lock")
            draw_split_prop(layout, preset, f"{axle}_decel_lock")
    if drive == "awd":
        draw_split_prop(layout, preset, "center_balance", label="Center Balance")
        draw_split_prop(layout, preset, "center_lock", label="Center Lock")


def draw_cameras(layout, settings):
    cameras = (
        ("Chase Cam", "chase"),
        ("Cockpit Cam", "cockpit"),
        ("Hood Cam", "hood"),
        ("Roof Cam", "roof"),
    )

    for index, (label, prefix) in enumerate(cameras):
        if index > 0:
            layout.separator()
        row = layout.row(align=True)
        row.label(text=label)
        draw_split_prop(layout, settings, f"{prefix}_camera_object", label="Object")
        if not getattr(settings, f"{prefix}_camera_object"):
            continue
        draw_split_prop(layout, settings, f"{prefix}_target_distance", label="Target Distance")
        draw_split_label(layout, "Vertical FOV", f"{camera_fov(settings, prefix):.1f}", tooltip="Adjust FOV from Camera Properties")


def draw_body_physics(layout, settings):
    layout.label(text="Center of Mass")
    if settings.center_of_mass_object:
        row = layout.row(align=True)
        row.prop(settings, "center_of_mass_object", text="")
        row.operator("car_exporter.remove_center_of_mass", text="", icon="X")
    else:
        layout.operator("car_exporter.add_center_of_mass", icon="ADD")

    layout.separator(type="LINE")
    layout.label(text="Downforce Points")
    for index, point in enumerate(settings.down_force_points):
        point_box = layout.box()
        header = point_box.row(align=True)
        header.label(text=downforce_point_display_name(point, index), icon="TRIA_DOWN")
        remove = header.operator("car_exporter.remove_downforce_point", text="", icon="X")
        remove.index = index
        draw_split_prop(point_box, point, "display_name")
        draw_split_prop(point_box, point, "object_ref", label="Helper")
        draw_split_prop(point_box, point, "max_force_kg")
    layout.operator("car_exporter.add_downforce_point", icon="ADD")
    layout.separator(type="LINE")
    draw_split_prop(layout, settings, "air_drag")
    draw_split_prop(layout, settings, "drag_per_downforce")


def draw_vehicle_lights(layout, settings):
    for _role, prefix, label in LIGHT_ROLES:
        box = layout.box()
        box.label(text=label)
        draw_split_prop(box, settings, f"{prefix}_material", label="Material")
        emission = box.column()
        emission.enabled = getattr(settings, f"{prefix}_material") is not None
        draw_split_prop(emission, settings, f"{prefix}_emissive_intensity")
        if prefix == "tail":
            draw_split_prop(emission, settings, "tail_brake_emissive_intensity")
    if not any(lamp_materials(settings).values()):
        layout.label(text="No lamp materials: the car exports without lights")
        return
    markers = layout.box()
    markers.label(text="Markers (mirrored to the other side)")
    for key, prop, _name, label in LIGHT_MARKERS:
        row = markers.row(align=True)
        row.prop(settings, prop, text=label)
        row.operator("car_exporter.add_light_marker", text="", icon="ADD").marker = key


class CAR_EXPORTER_PT_car_export(Panel):
    bl_label = "VectorG Car Exporter"
    bl_idname = "CAR_EXPORTER_PT_car_export"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "VectorG"

    @classmethod
    def poll(cls, context):
        return not track_exporter_active(context)

    def draw(self, context):
        layout = self.layout
        settings = scene_settings(context)

        if not settings.is_configured:
            layout.operator("car_exporter.create_configuration", icon="ADD")
            return

        box = layout.box()
        box.label(text="Package")
        draw_split_prop(box, settings, "car_id")
        draw_split_prop(box, settings, "package_version")
        draw_split_prop(box, settings, "display_name")
        draw_split_prop(box, settings, "max_texture_size")
        draw_split_prop(box, settings, "optimize_color_textures")
        color_quality = box.row()
        color_quality.enabled = settings.optimize_color_textures
        draw_split_prop(color_quality, settings, "jpeg_quality")
        draw_split_prop(box, settings, "merge_meshes")
        draw_split_prop(box, settings, "car_class")
        draw_split_prop(box, settings, "family")
        draw_split_prop(box, settings, "stage")
        draw_split_prop(box, settings, "unlock_price")
        draw_vehicle_tags(box, settings)

        box = layout.box()
        box.label(text="Engine")
        draw_split_prop(box, settings, "drive")
        draw_refresh_prop(box, settings, "hp", "car_exporter.calculate_power")
        for prop in (
            "idle_rpm",
            "redline_rpm",
            "rev_limit",
            "max_rpm",
            "engine_inertia",
            "engine_braking",
            "engine_friction_torque",
            "clutch_response",
        ):
            draw_split_prop(box, settings, prop)
        draw_split_prop(box, settings, "turbo_enabled")
        turbo_boost = box.column()
        turbo_boost.enabled = settings.turbo_enabled
        for prop in (
            "turbo_boost",
            "turbo_boost_rpm",
            "turbo_spool_time",
        ):
            draw_split_prop(turbo_boost, settings, prop)

        box = layout.box()
        box.label(text="Torque Curve")
        draw_torque_curve(box, settings)

        box = layout.box()
        box.label(text="Driver Assists")
        draw_split_prop(box, settings, "abs_max_level")
        draw_split_prop(box, settings, "esc_max_level")
        draw_split_prop(box, settings, "traction_control_max_level")

        box = layout.box()
        box.label(text="Gears")
        draw_split_prop(box, settings, "shift_cooldown")
        draw_split_prop(box, settings, "auto_blip")
        auto_blip_duration_row = box.row()
        auto_blip_duration_row.enabled = settings.auto_blip
        draw_split_prop(auto_blip_duration_row, settings, "auto_blip_duration")

        box = layout.box()
        box.label(text="Body Physics")
        draw_body_physics(box, settings)

        box = layout.box()
        box.label(text="Body")
        draw_split_prop(box, settings, "car_root_object")
        box.separator(type="LINE")
        draw_body_colors(box, settings)

        box = layout.box()
        box.label(text="Colliders")
        draw_colliders(box, settings)

        box = layout.box()
        box.label(text="Steering Wheel")
        draw_split_prop(box, settings, "steering_wheel_object")
        draw_split_prop(box, settings, "steering_wheel_spin_axis")

        box = layout.box()
        box.label(text="Dashboard")
        draw_split_prop(box, settings, "dashboard_screen_object")
        draw_split_prop(box, settings, "rpm_needle_action")
        draw_split_prop(box, settings, "speed_needle_action")

        box = layout.box()
        box.label(text="Animations")
        draw_split_prop(box, settings, "wipers_action")
        draw_split_prop(box, settings, "windshield_material")
        if settings.windshield_material:
            draw_wipe_map_rows(box, settings)
        draw_split_prop(box, settings, "roof_action")

        box = layout.box()
        box.label(text="Lights")
        draw_vehicle_lights(box, settings)

        box = layout.box()
        box.label(text="Wheel Setup")
        draw_wheels(box, settings)

        box = layout.box()
        draw_presets(box, settings)

        box = layout.box()
        box.label(text="Cameras")
        draw_cameras(box, settings)

        draw_armature(layout.box(), settings)

        draw_lods(layout.box(), settings)

        draw_ghost(layout.box(), settings)

        draw_custom_shadow(layout.box(), settings)

        box = layout.box()
        box.label(text="Audio")
        draw_split_prop(box, settings, "sound_pitch_offset")
        draw_split_prop(box, settings, "use_custom_sounds")
        if settings.use_custom_sounds:
            box.separator(type="LINE")
            for index, (slot, meta) in enumerate(SOUND_SLOTS.items()):
                if index:
                    box.separator(type="LINE")
                sound_section = box.column()
                draw_split_prop(
                    sound_section,
                    settings,
                    f"sound_{slot}_enabled",
                    label=meta["label"],
                )
                controls = sound_section.column()
                controls.enabled = getattr(settings, f"sound_{slot}_enabled")
                sound_picker = controls.split(factor=0.4, align=True)
                sound_picker.label(text="Sound")
                sound_picker.template_ID(settings, f"sound_{slot}", open="sound.open")
                if slot in SOUND_RPM_SLOTS and getattr(settings, f"sound_{slot}") is not None:
                    draw_split_prop(controls, settings, f"sound_{slot}_rpm")
                volume = controls.split(factor=0.4, align=True)
                volume.label(text=settings.bl_rna.properties[f"sound_{slot}_volume"].name)
                volume_row = volume.row(align=True)
                volume_row.prop(settings, f"sound_{slot}_override_volume", text="")
                volume_input = volume_row.row(align=True)
                volume_input.enabled = getattr(settings, f"sound_{slot}_override_volume")
                volume_input.prop(settings, f"sound_{slot}_volume", text="")
        box = layout.box()
        box.operator("car_exporter.remove_configuration", icon="TRASH")

        box = layout.box()
        row = box.row()
        row.operator("car_exporter.validate_car", icon="CHECKMARK")
        row.operator("car_exporter.import_car_manifest", icon="IMPORT")
        box.operator("car_exporter.export_car_zip", icon="EXPORT")


classes = (
    CAR_EXPORTER_OT_build_wipe_map,
    CarBodyColorSettings,
    CarColliderSettings,
    CarDownForcePointSettings,
    CarWheelSettings,
    CarArmatureJointSettings,
    CarLodLevelSettings,
    CarWheelPresetSettings,
    CarPresetSettings,
    CarExporterSettings,
    CAR_EXPORTER_UL_body_colors,
    CAR_EXPORTER_UL_presets,
    CAR_EXPORTER_OT_validate_car,
    CAR_EXPORTER_OT_estimate_brake_force,
    CAR_EXPORTER_OT_calculate_power,
    CAR_EXPORTER_OT_add_armature_joint,
    CAR_EXPORTER_OT_remove_armature_joint,
    CAR_EXPORTER_OT_generate_shadow_mesh,
    CAR_EXPORTER_OT_generate_ghost_shadow,
    CAR_EXPORTER_OT_toggle_lod_visibility,
    CAR_EXPORTER_OT_set_ghost_lod,
    CAR_EXPORTER_MT_ghost_lod,
    CAR_EXPORTER_OT_generate_ambient_shadow,
    CAR_EXPORTER_OT_add_collider,
    CAR_EXPORTER_OT_remove_collider,
    CAR_EXPORTER_OT_add_center_of_mass,
    CAR_EXPORTER_OT_remove_center_of_mass,
    CAR_EXPORTER_OT_calculate_suspension_offset,
    CAR_EXPORTER_OT_add_downforce_point,
    CAR_EXPORTER_OT_remove_downforce_point,
    CAR_EXPORTER_OT_add_light_marker,
    CAR_EXPORTER_OT_add_body_color,
    CAR_EXPORTER_OT_remove_body_color,
    CAR_EXPORTER_OT_move_body_color,
    CAR_EXPORTER_OT_add_swatch_color,
    CAR_EXPORTER_OT_remove_swatch_color,
    CAR_EXPORTER_OT_add_preset,
    CAR_EXPORTER_OT_remove_preset,
    CAR_EXPORTER_OT_move_preset,
    CAR_EXPORTER_OT_tooltip_label,
    CAR_EXPORTER_OT_reset_torque_curve,
    CAR_EXPORTER_OT_create_configuration,
    CAR_EXPORTER_OT_remove_configuration,
    CAR_EXPORTER_OT_export_car_zip,
    CAR_EXPORTER_OT_import_manifest,
    CAR_EXPORTER_PT_car_export,
)


def register():
    for cls in classes:
        bpy.utils.register_class(cls)
    bpy.types.Scene.car_exporter = PointerProperty(type=CarExporterSettings)
    wipe_map_preview["handler"] = bpy.types.SpaceView3D.draw_handler_add(draw_wipe_map, (), "WINDOW", "POST_VIEW")
    if initialize_car_exporter_defaults_after_load not in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.append(initialize_car_exporter_defaults_after_load)
    schedule_defaults_initialization()


def unregister():
    hide_export_progress()
    if wipe_map_preview["handler"] is not None:
        bpy.types.SpaceView3D.draw_handler_remove(wipe_map_preview["handler"], "WINDOW")
        wipe_map_preview["handler"] = None
    if bpy.app.timers.is_registered(initialize_car_exporter_defaults):
        bpy.app.timers.unregister(initialize_car_exporter_defaults)
    if initialize_car_exporter_defaults_after_load in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.remove(initialize_car_exporter_defaults_after_load)
    del bpy.types.Scene.car_exporter
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)


if __name__ == "__main__":
    register()
