"""Windshield wipe map: cell cover, wipe moments and the saved map the export writes; no host application required.

The wipe map uses numpy. Run with a Python that has it, such as Blender's own:
`<Blender>/Contents/Resources/<version>/python/bin/python3.11 -m unittest tests.test_car_windshield`.
"""
import ast
import base64
import json
from pathlib import Path
from types import SimpleNamespace
import unittest

try:
    import numpy as np
except ImportError:
    np = None


ADDON = Path(__file__).resolve().parents[1] / "addons/vectorg_car_exporter/__init__.py"
FUNCTIONS = {"triangle_cells", "wipe_moments", "saved_wipe_map", "windshield_manifest_config"}
CONSTANTS = {"WIPE_MAP_MOMENTS"}


@unittest.skipIf(np is None, "the wipe map needs numpy, as in Blender's Python")
class WindshieldTests(unittest.TestCase):
    def setUp(self):
        self.api = {"np": np, "json": json}
        selected = []
        for node in ast.parse(ADDON.read_text(encoding="utf-8")).body:
            if isinstance(node, ast.FunctionDef) and node.name in FUNCTIONS:
                selected.append(node)
            elif isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name) and node.targets[0].id in CONSTANTS:
                selected.append(node)
        exec(compile(ast.Module(body=selected, type_ignores=[]), str(ADDON), "exec"), self.api)

    def call(self, name, *args):
        return self.api[name](*args)

    def test_a_triangle_covers_every_cell_it_touches(self):
        # A thin sliver across the grid, narrower than a cell, still marks each cell it crosses.
        sliver = np.array([[[0.1, 0.5], [7.9, 0.55], [0.1, 0.6]]])
        covered = self.call("triangle_cells", sliver, 8, 2)
        self.assertTrue(covered[0].all())
        self.assertFalse(covered[1].any())
        # Off the grid: nothing.
        self.assertFalse(self.call("triangle_cells", np.array([[[20, 20], [21, 20], [20, 21]]]), 8, 2).any())

    def test_a_blade_leaves_a_cell_at_the_end_of_each_covered_run(self):
        frames = np.zeros(10, dtype=bool)
        self.assertEqual(self.call("wipe_moments", frames), [])
        frames[2:4] = True
        frames[6:8] = True
        self.assertEqual(self.call("wipe_moments", frames), [0.4, 0.8])
        # A run over the end of the cycle leaves at its start: the last pose is the first.
        wrap = np.zeros(10, dtype=bool)
        wrap[8:] = True
        wrap[0] = True
        self.assertEqual(self.call("wipe_moments", wrap), [0.1])
        self.assertEqual(self.call("wipe_moments", np.ones(10, dtype=bool)), [0.0])

    def test_a_cell_keeps_at_most_four_moments(self):
        frames = np.zeros(20, dtype=bool)
        for start in (0, 4, 8, 12, 16):
            frames[start] = True
        moments = self.call("wipe_moments", frames)
        self.assertEqual(len(moments), self.api["WIPE_MAP_MOMENTS"])
        self.assertEqual(moments, sorted(moments))

    def test_the_export_writes_the_saved_map_and_needs_one(self):
        config = {"material": "glass", "columns": 1, "rows": 1, "wipes": base64.b64encode(bytes(4)).decode()}
        settings = SimpleNamespace(windshield_material=None, windshield_wipe_map="")
        self.assertIsNone(self.call("windshield_manifest_config", settings))
        settings.windshield_material = SimpleNamespace(name="glass")
        with self.assertRaisesRegex(ValueError, "Build the wipe map"):
            self.call("windshield_manifest_config", settings)
        settings.windshield_wipe_map = "not json"
        with self.assertRaisesRegex(ValueError, "Build the wipe map"):
            self.call("windshield_manifest_config", settings)
        settings.windshield_wipe_map = json.dumps(config)
        self.assertEqual(self.call("windshield_manifest_config", settings), config)
        settings.windshield_material = SimpleNamespace(name="other glass")
        with self.assertRaisesRegex(ValueError, "material changed"):
            self.call("windshield_manifest_config", settings)


if __name__ == "__main__":
    unittest.main()
