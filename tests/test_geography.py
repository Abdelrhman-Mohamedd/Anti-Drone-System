"""Geographic alignment and bundled-data integrity for the offline Port Said scene."""
import math
import unittest

from anti_drone.config import ScenarioConfig
from anti_drone.geography import (ORIGIN, distance_to_footprint, geography_metadata,
                                  load_world, nearby_collision_buildings, to_geographic, to_local)


class TestPortSaidGeography(unittest.TestCase):
    def test_shared_origin_and_metre_roundtrip(self):
        self.assertEqual(to_geographic(0, 0), ORIGIN)
        for x, y in [(123.4, -57.8), (-150, 150), (0, 1000)]:
            a, b = to_local(*to_geographic(x, y))
            self.assertAlmostEqual(a, x, places=6)
            self.assertAlmostEqual(b, y, places=6)

    def test_extract_has_real_roads_buildings_and_attribution(self):
        world = load_world()
        self.assertGreater(len(world['buildings']), 100)
        self.assertGreater(len(world['roads']), 100)
        self.assertTrue(world['coastline'])
        self.assertTrue(world['water'])
        self.assertIn('OpenStreetMap', world['attribution']['text'])
        self.assertEqual(world['attribution']['license'], 'ODbL 1.0')
        for building in world['buildings']:
            self.assertTrue(building['id'].isdigit())
            self.assertGreaterEqual(len(building['polygon']), 4)
            self.assertGreaterEqual(building['height'], 3)
            self.assertIn(building['height_source'], ('osm', 'levels', 'estimated'))
            for x, y in building['polygon']:
                self.assertTrue(math.isfinite(x) and math.isfinite(y))

    def test_geometry_is_shared_in_live_config(self):
        meta = ScenarioConfig().to_dict()['site']['geography']
        self.assertEqual(meta['origin'], list(ORIGIN))
        self.assertEqual(meta['world_url'], '/assets/port-said-world.json')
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
            for a, b in zip(corridor, corridor[1:]):
                for i in range(21):
                    t = i / 20
                    x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
                    self.assertGreater(distance_to_footprint(x, y, building['polygon']), 2,
                                       f"Mapped building {building['id']} obstructs the virtual approach")


if __name__ == '__main__':
    unittest.main()
