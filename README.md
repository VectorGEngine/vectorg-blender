# VectorG Blender Exporters

The VectorG Car Exporter and the VectorG Track Exporter are Blender add-ons. They make the car and track DLC
packages (ZIP files) of the game.

## Install

1. In Blender, open **Edit > Preferences > File Paths**. Add this `vectorg-blender` folder to **Script Directories**
   (**Scripts** in Blender 3.6). Blender loads the add-ons from its `addons` folder.
2. Restart Blender.
3. Open **Edit > Preferences > Add-ons**. Enable **VectorG Car Exporter** and **VectorG Track Exporter**.
4. The panels are in **View3D > Sidebar > VectorG**.

To make an install archive, run this in the `addons` folder. Then use **Install from Disk** in Blender.

```text
zip -r ../vectorg_car_exporter.zip vectorg_car_exporter
zip -r ../vectorg_track_exporter.zip vectorg_track_exporter
```

## Export

- Car: **Validate Car**, then **Export Car Zip**.
- Track: **Validate Track**, then **Export Track Zip**.

## Test

Run these in the `vectorg-blender` folder:

```text
python -m unittest discover -s tests -v
blender --background --factory-startup --python-exit-code 1 --python tests/test_surface_refresh.py -- --blender
blender --background --factory-startup --python-exit-code 1 --python tests/test_lightmaps.py -- --blender
blender --background --factory-startup --python-exit-code 1 --python tests/test_car_export_visibility.py -- --blender
blender --background --factory-startup --python-exit-code 1 --python tests/test_layout_visibility.py -- --blender
```

Wiki: [DLC packages](../vectorg/WIKI.md#dlc-packages)
