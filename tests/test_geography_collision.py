"""Shared New York footprints drive rendered-building safety and physical contact."""

import unittest
from unittest.mock import patch

from anti_drone.config import BuildingBox, ScenarioConfig
from anti_drone.event_bus import TelemetryEventBus
from anti_drone.geography import distance_to_footprint, nearby_collision_buildings
from anti_drone.models import Attitude, UAVState, Vec3
from anti_drone.physics import RigidBody6DoFUAVBackend
from anti_drone.safety import SafetyAndEvaluationModule
from anti_drone.simulation import SimulationEngine


DIAMOND = {'id': 'test-diamond', 'name': 'Rotated mapped building', 'height': 10.0,
           'polygon': [[95, 100], [100, 95], [105, 100], [100, 105], [95, 100]],
           'collision': True}


class TestGeographicCollision(unittest.TestCase):
    def backend(self):
        with patch('anti_drone.physics.nearby_collision_buildings', return_value=(DIAMOND,)):
            return RigidBody6DoFUAVBackend(wind_std=0)

    def test_rotated_footprint_does_not_create_invisible_bbox_wall(self):
        backend = self.backend()
        previous, candidate, velocity = Vec3(94, 95, 5), Vec3(95, 95, 5), Vec3(2, 0, 0)
        position, result_velocity = backend._resolve_building_contacts(previous, candidate, velocity)
        self.assertEqual(position, candidate)
        self.assertEqual(result_velocity, velocity)
        self.assertIsNone(backend.last_collision)

    def test_side_contact_stops_penetration_but_allows_vertical_motion(self):
        backend = self.backend()
        previous, candidate = Vec3(94.6, 100, 5), Vec3(94.9, 100, 5.1)
        position, velocity = backend._resolve_building_contacts(previous, candidate, Vec3(2, 0, 1))
        self.assertEqual(position, Vec3(previous.x, previous.y, candidate.z))
        self.assertEqual(velocity, Vec3(0, 0, 1))
        self.assertEqual(backend.last_collision, DIAMOND['name'])

    def test_roof_contact_uses_exact_shared_height_and_body_envelope(self):
        backend = self.backend()
        position, velocity = backend._resolve_building_contacts(Vec3(100, 100, 11),
                                                                Vec3(100, 100, 10.2), Vec3(0, 0, -2))
        self.assertAlmostEqual(position.z, DIAMOND['height'] + backend.body_radius_m)
        self.assertEqual(velocity.z, 0)
        self.assertEqual(backend.contact_surface, "Roof")
        lift, _ = backend._resolve_building_contacts(position, Vec3(100, 100, 10.6), Vec3(0, 0, 2))
        self.assertEqual(lift.z, 10.6)
        high, high_velocity = backend._resolve_building_contacts(Vec3(100, 100, 14),
                                                                Vec3(100, 100, 13), Vec3(0, 0, -2))
        self.assertEqual(high.z, 13)
        self.assertEqual(high_velocity.z, -2)

    def test_physics_substeps_cannot_drive_through_a_mapped_wall(self):
        backend = self.backend()
        backend.reset(Vec3(93, 100, 5), seed=42)
        for _ in range(60):
            truth = backend.step(Vec3(8, 0, 0), 0, .1)
            self.assertGreaterEqual(distance_to_footprint(truth.position.x, truth.position.y,
                                                         DIAMOND['polygon']), backend.body_radius_m - 1e-8)
        # At a pointed corner the aircraft can slide around either face.
        self.assertGreater(truth.position.x, 93)

    def test_glancing_wall_preserves_slide_and_climb(self):
        backend = self.backend()
        backend.set_collision_geometry([BuildingBox("Test wall", 0, 10, -20, 20, 160)])
        p, v = backend._resolve_building_contacts(Vec3(-.5, 0, 150), Vec3(-.2, .2, 150.1), Vec3(3, 2, 1))
        self.assertEqual(p, Vec3(-.4, .2, 150.1))
        self.assertEqual(v, Vec3(0, 2, 1))
        self.assertEqual(backend.contact_surface, "Wall")
        for x in [-.1, 0, .1]:
            # Previously overlapping or exactly on an edge: backing away must
            # work even before the entire body has cleared the buffer.
            p, v = backend._resolve_building_contacts(Vec3(x, 0, 150), Vec3(x - .05, 0, 150), Vec3(-1, 0, 0))
            self.assertAlmostEqual(p.x, x - .05)
            self.assertEqual(v, Vec3(-1, 0, 0))

    def test_pilot_can_release_wall_then_clear_live_alert_without_reset(self):
        cfg = ScenarioConfig(seed=42, wind_std=0)
        cfg.site.default_start = (-5, 0, 100)
        cfg.site.buildings = [BuildingBox("Test wall", 0, 10, -30, 30, 110)]
        engine = SimulationEngine(cfg)
        engine.controller.last_yaw_deg = 0
        engine.controller.set_pilot_input(5, 0, 0)
        for _ in range(40):
            snap = engine.step()
            self.assertLessEqual(snap.p_reference.x, -.4 + 1e-8)
        latest = engine.get_live_state()["latest"]
        self.assertEqual(latest["contact_surface"], "Wall")
        self.assertTrue(latest["active_safety_breach"])
        engine.controller.set_pilot_input(0, 4, 0)
        for _ in range(20):
            engine.step()
        self.assertLess(engine.backend.get_ground_truth().position.y, -2)
        engine.controller.set_pilot_input(-5, 0, 0)
        for _ in range(35):
            engine.step()
        latest = engine.get_live_state()["latest"]
        self.assertLess(latest["p_reference"]["x"], -cfg.safety.min_clearance)
        self.assertIsNone(latest["contact_surface"])
        self.assertFalse(latest["active_safety_breach"])
        self.assertTrue(latest["safety_breach"])
        self.assertNotEqual(latest["security_status"], "SAFETY_ALERT")
        self.assertFalse(engine.finished)

    def test_safety_checks_actual_bundled_building_footprints(self):
        building = next(b for b in nearby_collision_buildings() if b['height'] >= 4)
        vertex = building['polygon'][0]
        cfg = ScenarioConfig()
        cfg.site.buildings = []
        safety = SafetyAndEvaluationModule(cfg, TelemetryEventBus())
        safety.reset()
        point = Vec3(vertex[0], vertex[1], max(2.5, (building.get('base_z', 0) + building['height']) / 2))
        result = safety.evaluate_step(UAVState(1, point, Vec3(), Attitude(), 0))
        expected = building.get('name') or f"OSM-{building['id']}"
        self.assertIn(f'OBSTACLE_CLEARANCE({expected})', result['safety_reasons'])
        self.assertTrue(result['safety_breach'])

    def test_safety_and_contact_share_polygon_not_just_its_bounding_box(self):
        cfg = ScenarioConfig()
        cfg.site.buildings = []
        with patch('anti_drone.safety.nearby_collision_buildings', return_value=(DIAMOND,)):
            safety = SafetyAndEvaluationModule(cfg, TelemetryEventBus())
            safety.reset()
        result = safety.evaluate_step(UAVState(1, Vec3(95, 95, 5), Vec3(), Attitude(), 0))
        self.assertFalse(result['safety_breach'])
        result = safety.evaluate_step(UAVState(2, Vec3(95, 100, 5), Vec3(), Attitude(), 0))
        self.assertIn('OBSTACLE_CLEARANCE(Rotated mapped building)', result['safety_reasons'])

    def test_simulation_reset_reloads_configurable_training_obstacles(self):
        cfg = ScenarioConfig()
        cfg.site.buildings = [BuildingBox('Test campus', 10, 20, 10, 20, 12)]
        engine = SimulationEngine(cfg)
        names = [entry[0]['name'] for entry in engine.backend._collision_obstacles]
        self.assertIn('Test campus', names)
        cfg.site.buildings = []
        engine.reset(cfg)
        self.assertNotIn('Test campus', [entry[0]['name'] for entry in engine.backend._collision_obstacles])

    def test_city_grid_keeps_contacts_beyond_the_containment_envelope(self):
        backend = RigidBody6DoFUAVBackend(wind_std=0)
        building = next(entry[0] for entry in backend._collision_obstacles
                        if all(point[0] > 1200 for point in entry[0]['polygon']))
        a, b = building['polygon'][:2]
        mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        length = ((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2) ** .5
        normal = ((b[1] - a[1]) / length, -(b[0] - a[0]) / length)
        outside = (mid[0] + normal[0], mid[1] + normal[1])
        if distance_to_footprint(*outside, building['polygon']) < .5:
            outside = (mid[0] - normal[0], mid[1] - normal[1])
        altitude = (building.get('base_z', 0) + building['height']) / 2
        previous = Vec3(*outside, altitude)
        position, _ = backend._resolve_building_contacts(previous, Vec3(*mid, altitude), Vec3(1, 0, 0))
        self.assertAlmostEqual(distance_to_footprint(position.x, position.y, building["polygon"]),
                               backend.body_radius_m)
        self.assertIsNotNone(backend.last_collision)

    def test_geographic_collision_preserves_safe_baseline_route(self):
        result = SimulationEngine(ScenarioConfig(seed=42)).run_to_completion()
        self.assertEqual(result.outcome, 'completed')
        self.assertFalse(result.safety_breach)

    def test_elevated_bridge_span_allows_underpass_flight_and_blocks_deck_hit(self):
        span = {
            'id': 'bridge-span-1',
            'name': 'I-95 Overpass Span',
            'height': 32.0,
            'base_z': 24.0,
            'polygon': [[40, -20], [55, -20], [55, 20], [40, 20], [40, -20]],
            'collision': True,
        }
        with patch('anti_drone.physics.nearby_collision_buildings', return_value=(span,)):
            backend = RigidBody6DoFUAVBackend(wind_std=0)
        # Underpass at z=14m passes freely with zero collision
        pos_under, vel_under = backend._resolve_building_contacts(Vec3(39, 0, 14), Vec3(45, 0, 14), Vec3(6, 0, 0))
        self.assertEqual(pos_under, Vec3(45, 0, 14))
        self.assertEqual(vel_under, Vec3(6, 0, 0))
        self.assertIsNone(backend.last_collision)
        below, vel = backend._resolve_building_contacts(Vec3(47, 0, 23.5), Vec3(47.1, 0, 23.9), Vec3(1, 0, 2))
        self.assertEqual(below, Vec3(47.1, 0, 23.6))
        self.assertEqual(vel, Vec3(1, 0, 0))
        self.assertEqual(backend.contact_surface, "Underside")
        released, _ = backend._resolve_building_contacts(below, Vec3(47.2, 0, 23.4), Vec3(1, 0, -2))
        self.assertEqual(released.z, 23.4)
        # Hitting bridge deck side at z=27m stops horizontal penetration
        pos_deck, vel_deck = backend._resolve_building_contacts(Vec3(39, 0, 27), Vec3(40.2, 0, 27), Vec3(6, 0, 0))
        self.assertEqual(pos_deck, Vec3(40 - backend.body_radius_m, 0, 27))
        self.assertEqual(vel_deck, Vec3(0, 0, 0))
        self.assertEqual(backend.last_collision, 'I-95 Overpass Span')

        cfg = ScenarioConfig()
        cfg.site.buildings = []
        with patch('anti_drone.safety.nearby_collision_buildings', return_value=(span,)):
            safety = SafetyAndEvaluationModule(cfg, TelemetryEventBus())
            safety.reset()
        self.assertFalse(safety.evaluate_step(UAVState(1, Vec3(47, 0, 14), Vec3(), Attitude(), 0))['safety_breach'])
        breach = safety.evaluate_step(UAVState(2, Vec3(47, 0, 27), Vec3(), Attitude(), 0))
        self.assertTrue(breach['safety_breach'])
        self.assertIn('OBSTACLE_CLEARANCE(I-95 Overpass Span)', breach['safety_reasons'])


if __name__ == '__main__':
    unittest.main()
