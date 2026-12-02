"""Geographic alignment and bundled-data integrity for the offline New York scene."""
import math
import unittest

from anti_drone.config import ScenarioConfig, apply_world_profile
from anti_drone.geography import (NY_I95_ORIGIN, ORIGIN, distance_to_footprint, geography_metadata,
                                  load_world, nearby_collision_buildings, to_geographic, to_local)


class TestSharedGeography(unittest.TestCase):
    def test_shared_origin_and_metre_roundtrip(self):
        self.assertEqual(to_geographic(0, 0), ORIGIN)
        for x, y in [(123.4, -57.8), (-150, 150), (0, 1000)]:
            a, b = to_local(*to_geographic(x, y))
            self.assertAlmostEqual(a, x, places=6)
            self.assertAlmostEqual(b, y, places=6)

    def test_extract_has_real_roads_buildings_and_attribution(self):
        world = load_world()
        self.assertGreater(len(world['buildings']), 400)
        self.assertGreater(len(world['roads']), 1000)
        self.assertTrue(world['water'])
        self.assertIn('New York', world['attribution']['text'])
        self.assertEqual(world['attribution']['license'], 'CC BY 4.0')
        for building in world['buildings']:
            self.assertTrue(building['id'].isdigit())
            self.assertGreaterEqual(len(building['polygon']), 4)
            self.assertGreater(building['height'], building.get('base_z', 0))
            self.assertIn(building['height_source'], ('osm', 'levels', 'estimated'))
            for x, y in building['polygon']:
                self.assertTrue(math.isfinite(x) and math.isfinite(y))

    def test_geometry_is_shared_in_live_config(self):
        meta = ScenarioConfig().to_dict()['site']['geography']
        self.assertEqual(meta['origin'], list(ORIGIN))
        self.assertEqual(meta['world_url'], '/assets/ny-i95-world.json')
        self.assertEqual(meta['available_worlds'], ['ny_i95'])
        self.assertTrue(meta['training_site']['fictional'])
        self.assertEqual(meta['building_count'], len(load_world()['buildings']))

    def test_polygon_collision_handles_concave_footprints(self):
        shape = [[0, 0], [4, 0], [4, 1], [1, 1], [1, 4], [0, 4], [0, 0]]
        self.assertEqual(distance_to_footprint(.5, 3, shape), 0)
        self.assertEqual(distance_to_footprint(0, 2, shape), 0)
        self.assertAlmostEqual(distance_to_footprint(3, 3, shape), 2)
        self.assertAlmostEqual(distance_to_footprint(5, 0, shape), 1)

    def test_training_route_is_clear_of_city_geometry(self):
        world = load_world()
        corridor = world['training_site']['approach_corridor']
        for building in nearby_collision_buildings():
            if float(building.get('base_z', 0)) > 26:
                continue
            for a, b in zip(corridor, corridor[1:]):
                for i in range(21):
                    t = i / 20
                    x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
                    self.assertGreater(distance_to_footprint(x, y, building['polygon']), 2,
                                       f"Mapped building {building['id']} obstructs the virtual approach")


class TestNewYorkI95Geography(unittest.TestCase):
    def test_ny_origin_roundtrip_and_world_integrity(self):
        self.assertEqual(to_geographic(0, 0, world_id='ny_i95'), NY_I95_ORIGIN)
        for x, y in [(155.0, -10.0), (-250.0, 180.0), (900.0, -400.0)]:
            rx, ry = to_local(*to_geographic(x, y, world_id='ny_i95'), world_id='ny_i95')
            self.assertAlmostEqual(rx, x, places=5)
            self.assertAlmostEqual(ry, y, places=5)

        world = load_world('ny_i95')
        self.assertEqual(world['world_id'], 'ny_i95')
        self.assertGreater(len(world['buildings']), 400)
        self.assertGreater(len(world['roads']), 1000)
        self.assertTrue(world['water'])
        bridges = [b for b in world['buildings'] if b.get('kind') == 'bridge' and b.get('base_z', 0) >= 12.0]
        self.assertGreater(len(bridges), 20)

        cfg = apply_world_profile(ScenarioConfig(), 'ny_i95')
        meta = cfg.to_dict()['site']['geography']
        self.assertEqual(meta['world_id'], 'ny_i95')
        self.assertEqual(meta['world_url'], '/assets/ny-i95-world.json')
        self.assertEqual(meta['scene_bin_url'], '/assets/ny_i95_scene.bin')
        self.assertEqual(cfg.safety.max_alt, 220.0)
        self.assertEqual(cfg.site.outer_half_size, 1200.0)
        self.assertEqual(cfg.site.buildings, [])

    def test_ny_i95_baseline_corridor_is_clear(self):
        world = load_world('ny_i95')
        corridor = world['training_site']['approach_corridor']
        for building in nearby_collision_buildings(world_id='ny_i95'):
            if float(building.get('base_z', 0.0)) > 26.0:
                continue
            for a, b in zip(corridor, corridor[1:]):
                for i in range(21):
                    t = i / 20
                    x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
                    self.assertGreater(
                        distance_to_footprint(x, y, building['polygon']),
                        2,
                        f"NY I-95 structure {building['id']} obstructs the approach corridor",
                    )


if __name__ == '__main__':
    unittest.main()
