"""Suspension arm and travel export tests; no Blender required."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace
import unittest


ADDON = Path(__file__).resolve().parents[1] / "addons/vectorg_car_exporter/__init__.py"
FUNCTIONS = {
    "object_config_name", "wheel_config", "wheel_preset_config", "suspension_arm_motion_ratio",
    "blender_position_to_game", "tire_rate", "tire_stiffness_multiplier", "tire_squash",
    "_sub", "_add", "_scale", "_dot", "_cross", "_length", "suspension_travel_path", "calculate_suspension_offset",
    "migrate_preset_suspension_units",
}
CONSTANTS = {
    "BLENDER_AXIS_TO_GAME", "MIN_SUSPENSION_ARM_MOTION_RATIO", "NEWTONS_PER_KILOGRAM",
    "TIRE_PRESSURE_MIN", "TIRE_PRESSURE_MAX", "TIRE_PRESSURE_NOMINAL", "TIRE_DEFLECTION_MAX",
    "TIRE_MIN_RADIUS_FRACTION", "TIRE_STIFFNESS_RATIO", "MIN_SUPPORT_COS", "WHEEL_KEYS",
}


class SuspensionExportTests(unittest.TestCase):
    def setUp(self):
        selected = []
        for node in ast.parse(ADDON.read_text(encoding="utf-8")).body:
            if isinstance(node, ast.FunctionDef) and node.name in FUNCTIONS:
                selected.append(node)
            elif isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name):
                if node.targets[0].id in CONSTANTS:
                    selected.append(node)
        self.api = {"math": math}
        exec(compile(ast.Module(body=selected, type_ignores=[]), str(ADDON), "exec"), self.api)

    def wheel(self, pivot=None, tilt=False):
        obj = lambda name: SimpleNamespace(name=name)
        return SimpleNamespace(
            steering=False, suspension_ref=obj("Mount"), hub_ref=obj("Joint"), wheel_ref=obj("Spin"),
            up_local_axis="z", spin_local_axis="x", radius=0.3, width=0.2, section_height=0.1,
            pivot_ref=obj(pivot) if pivot else None, pivot_tilt=tilt,
        )

    def test_pivot_is_exported_only_when_assigned(self):
        self.assertNotIn("pivot", self.api["wheel_config"](self.wheel()))
        self.assertEqual(self.api["wheel_config"](self.wheel("Pivot", True))["pivot"], {"obj": "Pivot", "tilt": True})
        self.assertEqual(self.api["wheel_config"](self.wheel("Pivot"))["pivot"], {"obj": "Pivot", "tilt": False})

    def test_preset_exports_bump_and_droop_travel(self):
        preset = SimpleNamespace(
            tire_type="medium", pressure=2.0, camber=-3.0, caster=6.0, toe=0.0, suspension_offset=-0.02,
            bump_travel=0.08, droop_travel=0.12, suspension_stiffness=39240.0, damping_bump=2000.0,
            damping_rebound=3000.0, max_brake_force=1000.0, grip_factor=1.0,
        )
        config = self.api["wheel_preset_config"](preset)
        self.assertEqual((config["bumpTravel"], config["droopTravel"]), (0.08, 0.12))
        # Stiffness and damping leave in N/m and N·s/m.
        self.assertEqual(
            (config["suspensionStiffness"], config["dampingBump"], config["dampingRebound"]),
            (39240.0, 2000.0, 3000.0),
        )

    def test_arm_motion_ratio_matches_the_spring_triangle(self):
        ratio = self.api["suspension_arm_motion_ratio"]
        mount_distance, arm_length = math.hypot(0.4, 0.5), 0.5
        for length in (0.3, 0.4, 0.5):
            cosine = (mount_distance ** 2 + arm_length ** 2 - length ** 2) / (2 * mount_distance * arm_length)
            angle = math.acos(cosine)
            step = 1e-7
            ahead = math.sqrt(mount_distance ** 2 + arm_length ** 2
                              - 2 * mount_distance * arm_length * math.cos(angle + step / arm_length))
            self.assertAlmostEqual(ratio(mount_distance, arm_length, length), (ahead - length) / step, places=5)
        # Outside the arm's reach, and on the spring itself, there is no ratio.
        self.assertIsNone(ratio(mount_distance, arm_length, 1.2))
        self.assertIsNone(ratio(mount_distance, arm_length, 0.1))
        self.assertIsNone(ratio(mount_distance, arm_length, 0.0))
        self.assertLess(ratio(mount_distance, arm_length, 1.138), self.api["MIN_SUSPENSION_ARM_MOTION_RATIO"])


class SuspensionOffsetTests(unittest.TestCase):
    """Calculate rests the car at its modeled height; no Blender required."""

    def setUp(self):
        selected = []
        for node in ast.parse(ADDON.read_text(encoding="utf-8")).body:
            if isinstance(node, ast.FunctionDef) and node.name in FUNCTIONS:
                selected.append(node)
            elif isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name):
                if node.targets[0].id in CONSTANTS:
                    selected.append(node)
        self.api = {"math": math}
        exec(compile(ast.Module(body=selected, type_ignores=[]), str(ADDON), "exec"), self.api)

    def car(self, stiffness, droop=0.1, bump=0.1, pressure=2.0, pivot=None):
        def obj(x, y, z):
            # Blender axes: Z up, -Y forward.
            return SimpleNamespace(matrix_world=SimpleNamespace(translation=SimpleNamespace(x=x, y=-z, z=y)))
        wheels = []
        for group, key, _steering in self.api["WHEEL_KEYS"]:
            x = 0.8 if key == "l" else -0.8
            z = 1.3 if group == "front" else -1.3
            wheels.append(SimpleNamespace(
                group=group, key=key, radius=0.3,
                pivot_ref=obj(x, pivot[0], z + pivot[1]) if pivot else None,
                suspension_ref=obj(x, 0.7, z), hub_ref=obj(x, 0.3, z), wheel_ref=obj(x, 0.3, z),
            ))
        settings = SimpleNamespace(
            colliders=[SimpleNamespace(mass=1000.0)], car_root_object=object(),
            center_of_mass_object=obj(0.0, 0.5, 0.0), wheels=wheels,
        )
        axle = SimpleNamespace(suspension_stiffness=stiffness, droop_travel=droop, bump_travel=bump, pressure=pressure)
        return settings, SimpleNamespace(front=axle, rear=axle)

    def test_rod_length_rests_the_joint_at_the_modeled_height_less_the_tire_squash(self):
        calculate = self.api["calculate_suspension_offset"]
        load = 1000.0 * self.api["NEWTONS_PER_KILOGRAM"] / 4.0
        squash = self.api["tire_squash"](0.3, 2.0)
        # Nominal pressure leaves the wheel rate as set. The spring is free its sag past the resting
        # joint, which sits the tire squash below the modeled joint: a soft road spring needs a long rod.
        for stiffness, sag in ((load / 0.25, 0.25), (load / 0.05, 0.05)):
            settings, preset = self.car(stiffness)
            offset, found_sag = calculate(settings, preset, "front")
            self.assertAlmostEqual(found_sag, sag, places=9)
            self.assertAlmostEqual(offset, squash + sag, places=9)

    def test_arm_offset_moves_the_resting_joint_to_the_modeled_height(self):
        calculate = self.api["calculate_suspension_offset"]
        load = 1000.0 * self.api["NEWTONS_PER_KILOGRAM"] / 4.0
        # A trailing arm pivoting 0.5 m ahead at joint height.
        settings, preset = self.car(load / 0.08, pivot=(0.3, 0.5))
        offset, sag = calculate(settings, preset, "front")
        wheel = settings.wheels[0]
        position = self.api["blender_position_to_game"]
        mount = position(wheel.suspension_ref.matrix_world.translation)
        joint = position(wheel.hub_ref.matrix_world.translation)
        pivot = position(wheel.pivot_ref.matrix_world.translation)
        base, _direction, at = self.api["suspension_travel_path"](mount, joint, pivot)
        # The spring rests its sag short of the rod length, with the joint the tire squash below the model.
        resting = at(base + offset - sag)[0]
        self.assertAlmostEqual(resting[1], joint[1] - self.api["tire_squash"](0.3, 2.0), places=9)

    def test_a_rod_longer_than_the_range_is_refused(self):
        calculate = self.api["calculate_suspension_offset"]
        settings, preset = self.car(1000.0)
        with self.assertRaisesRegex(ValueError, "outside -250 to 500 mm"):
            calculate(settings, preset, "rear")

    def test_kg_units_are_the_exported_newtons_over_gravity(self):
        # The panel shows kg/m and kg·s/m; the manifest stores N/m and N·s/m.
        self.assertAlmostEqual(self.api["NEWTONS_PER_KILOGRAM"], 9.81)

    def test_presets_saved_before_bump_and_rebound_convert_once(self):
        load = 1000.0 * self.api["NEWTONS_PER_KILOGRAM"] / 4.0
        settings, _preset = self.car(load / 0.1)

        class Wheel(SimpleNamespace):
            def is_property_set(self, name):
                return name in self.__dict__.get("set_names", set())

            def __setattr__(self, name, value):
                if name in ("damping_bump", "damping_rebound"):
                    self.__dict__.setdefault("set_names", set()).add(name)
                super().__setattr__(name, value)

        old = dict(suspension_stiffness=45.0, damping_compression=2.0, damping_relaxation=3.5, suspension_offset=0.0,
                   droop_travel=0.1, bump_travel=0.1, pressure=2.0)
        preset = SimpleNamespace(display_name="Default", front=Wheel(**old), rear=Wheel(**old))
        settings.presets = [preset]
        migrate = self.api["migrate_preset_suspension_units"]
        migrate(settings)
        # Per-kilogram values times the 1,000 kg car; the rod length rests the car at its modeled height.
        self.assertAlmostEqual(preset.front.suspension_stiffness, 45000.0)
        self.assertAlmostEqual(preset.front.damping_bump, 2000.0)
        self.assertAlmostEqual(preset.front.damping_rebound, 3500.0)
        sag = load / 45000.0
        self.assertAlmostEqual(preset.front.suspension_offset, sag + self.api["tire_squash"](0.3, 2.0), places=9)
        # Bump Damping is now set, so a second load leaves the values alone.
        migrate(settings)
        self.assertAlmostEqual(preset.front.suspension_stiffness, 45000.0)


if __name__ == "__main__":
    unittest.main()
