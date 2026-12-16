"""Check geometry, image orientation and reproducibility of warehouse assets."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import yaml

spec = importlib.util.spec_from_file_location(
    'warehouse', Path(__file__).resolve().parents[1] / 'scripts/generate_world.py')
warehouse = importlib.util.module_from_spec(spec)
spec.loader.exec_module(warehouse)


class GeneratedMapTest(unittest.TestCase):
    def test_map_matches_world_collision_boxes(self):
        width, height, ox, oy, grid = warehouse.occupancy_grid()
        boxes = []
        root = ET.fromstring(warehouse.world_xml())
        for model in root.findall('./world/model'):
            box = model.find('./link/collision/geometry/box/size')
            if box is not None:
                x, y, *_ = map(float, model.findtext('pose').split())
                sx, sy, _ = map(float, box.text.split())
                boxes.append((x, y, sx, sy))
        self.assertEqual(len(boxes), len(warehouse.OBSTACLES) + 4)
        for row in range(height):
            y = oy + (row + 0.5) * 0.05
            for col in range(width):
                x = ox + (col + 0.5) * 0.05
                occupied = any(abs(x-bx) < sx/2 and abs(y-by) < sy/2
                               for bx, by, sx, sy in boxes)
                expected = 0 if occupied else (
                    254 if abs(x) < warehouse.HALF_X and abs(y) < warehouse.HALF_Y else 205)
                self.assertEqual(grid[row * width + col], expected, (x, y))
        for _, x, y, _ in warehouse.STATIONS:
            self.assertEqual(grid[int((y-oy)/0.05) * width + int((x-ox)/0.05)], 254)

    def test_pgm_orientation_and_repeatable_generation(self):
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp)
            warehouse.generate_assets(output)
            files = {str(f.relative_to(output)): f.read_bytes()
                     for f in output.rglob('*') if f.is_file()}
            warehouse.generate_assets(output)
            for name, content in files.items():
                self.assertEqual((output / name).read_bytes(), content)
            points = yaml.safe_load(files['maps/stations.yaml'])['stations']
            self.assertEqual(set(points), set('ABCD'))
            self.assertEqual(points['A'], [-5.0, -3.0, 0.0])
            for name, x, y, _ in warehouse.STATIONS:
                self.assertEqual(points[warehouse.ROUTE_LABELS[name]], [x, y, 0.0])
            _, size, maxval, pixels = files['maps/warehouse.pgm'].split(b'\n', 3)
            width, height = map(int, size.split())
            self.assertEqual(maxval, b'255')
            self.assertEqual(len(pixels), width * height)
            def pixel(x, y):
                col, row = int((x + 6.5)/0.05), int((y + 4.5)/0.05)
                return pixels[(height - 1 - row) * width + col]
            self.assertEqual(pixel(-2, 1.5), 0)  # northern shelf
            self.assertEqual(pixel(-2, -1.5), 254)  # mirrored position is free
            self.assertEqual(pixel(-6.4, 0), 205)
            self.assertIn(b'origin: [-6.5, -4.5, 0.0]', files['maps/warehouse.yaml'])

    def test_resolution_validation(self):
        for value in (0, -0.05, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                warehouse.occupancy_grid(value)


if __name__ == '__main__':
    unittest.main()
