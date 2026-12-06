"""6-DoF rigid-body quadrotor dynamics + cascaded inner flight controller + 4-motor mixer.

The plant integrates Newton-Euler rigid-body translational and rotational dynamics
driven solely by 4 individual rotor thrusts (f_1..f_4) with motor spin-up lag,
aerodynamic drag, and turbulent wind gusts. It has zero knowledge of cyberattacks.
"""

from __future__ import annotations

import math
import random
from abc import ABC, abstractmethod
from typing import Tuple

from .models import Attitude, UAVState, Vec3, clamp
from .geography import distance_to_footprint, footprint_wall_normal, load_world, nearby_collision_buildings, terrain_height


def _wrap_deg(angle_deg: float) -> float:
    return (angle_deg + 180.0) % 360.0 - 180.0


class SimulationBackend(ABC):
    """Adapter interface decoupling CPS guidance/security logic from physics."""

    name: str = "abstract"
    last_collision: str | None = None
    contact_surface: str | None = None

    @abstractmethod
    def reset(self, start_pos: Vec3, seed: int) -> UAVState:
        """Reset UAV to initial ground-truth state."""

    @abstractmethod
    def step(self, vel_cmd: Vec3, yaw_cmd_deg: float, dt: float) -> UAVState:
        """Advance physics by dt using desired world-frame velocity and yaw."""

    @abstractmethod
    def get_ground_truth(self) -> UAVState:
        """Return latest ground-truth UAVState."""


class RigidBody6DoFUAVBackend(SimulationBackend):
    """Deterministic 6-DoF Newton-Euler quadrotor with cascaded PID & 4-motor mixer."""

    name: str = "6dof-rigid-body-quadrotor"

    def __init__(
        self,
        mass_kg: float = 1.40,
        arm_length_m: float = 0.22,
        max_horiz_speed: float = 9.5,
        max_ascent_rate: float = 4.0,
        max_descent_rate: float = 3.5,
        wind_std: float = 0.35,
    ) -> None:
        self.mass = mass_kg
        self.g = 9.81
        self.arm = arm_length_m
        self.ixx = 0.018
        self.iyy = 0.018
        self.izz = 0.032
        self.drag_xy = 0.22
        self.drag_z = 0.28
        self.tau_motor = 0.035
        # Thrust coefficient k_t such that hover (~5200 RPM per motor) supports 1.4 kg
        hover_thrust_per_motor = (self.mass * self.g) / 4.0
        self.hover_rpm = 5200.0
        self.k_thrust = hover_thrust_per_motor / (self.hover_rpm ** 2)
        self.k_yaw_drag = 0.018  # reaction torque per N of thrust
        self.max_rpm = 9200.0
        self.min_rpm = 1200.0

        self.max_horiz_speed = max_horiz_speed
        self.max_ascent_rate = max_ascent_rate
        self.max_descent_rate = max_descent_rate
        self.wind_std = wind_std

        self._rng = random.Random(42)
        self._wind = Vec3(0.0, 0.0, 0.0)
        self._p = Vec3()
        self._v = Vec3()
        self._roll = 0.0   # rad
        self._pitch = 0.0  # rad
        self._yaw = 0.0    # rad
        self._rates = Vec3()  # body angular rates (p, q, r) in rad/s
        self._rpms: list[float] = [self.hover_rpm] * 4
        self._state = UAVState(0.0, Vec3(), Vec3(), Attitude(), 0.0)
        # Approximate physical body envelope; the UI may enlarge the model solely
        # for visibility. World footprints/heights remain the exact shared data.
        self.body_radius_m = 0.40
        self.set_collision_geometry(())

    def set_collision_geometry(
        self,
        training_buildings,
        outer_half_size: float = 1200.0,
        world_id: str = "ny_i95",
    ) -> None:
        """Cache broad-phase bounds for the visible city and configurable campus."""
        # Index the whole bundled city, because interactive pilots may deliberately
        # leave the containment envelope. Only nearby grid cells enter the hot path.
        self.world_id = world_id
        world_extent = max(abs(bound) for bound in load_world(world_id)["bounds"])
        obstacles = list(nearby_collision_buildings(max(outer_half_size + 20, world_extent + 1), world_id=world_id))
        for building in training_buildings:
            obstacles.append({"id": building.name, "name": building.name, "height": building.height, "base_z": 0.0,
                              "polygon": [[building.x_min, building.y_min], [building.x_max, building.y_min],
                                          [building.x_max, building.y_max], [building.x_min, building.y_max]]})
        self._collision_obstacles = tuple(
            (obstacle,
             min(point[0] for point in obstacle["polygon"]), max(point[0] for point in obstacle["polygon"]),
             min(point[1] for point in obstacle["polygon"]), max(point[1] for point in obstacle["polygon"]))
            for obstacle in obstacles
        )
        self._collision_cell_m = 64.0
        grid = {}
        radius = self.body_radius_m
        for entry in self._collision_obstacles:
            _, xmin, xmax, ymin, ymax = entry
            for col in range(math.floor((xmin - radius) / self._collision_cell_m),
                             math.floor((xmax + radius) / self._collision_cell_m) + 1):
                for row in range(math.floor((ymin - radius) / self._collision_cell_m),
                                 math.floor((ymax + radius) / self._collision_cell_m) + 1):
                    grid.setdefault((col, row), []).append(entry)
        self._collision_grid = {key: tuple(entries) for key, entries in grid.items()}

    def _resolve_building_contacts(self, previous: Vec3, position: Vec3, velocity: Vec3) -> tuple[Vec3, Vec3]:
        """Inelastic contact against vertical footprint prisms and elevated bridge decks."""
        radius = self.body_radius_m
        cell = (math.floor(position.x / self._collision_cell_m), math.floor(position.y / self._collision_cell_m))
        walls = []
        for building, xmin, xmax, ymin, ymax in self._collision_grid.get(cell, ()):
            roof = float(building["height"])
            base = float(building.get("base_z", 0.0))
            if (position.z >= roof + radius or position.z < base - radius
                    or position.x < xmin - radius or position.x > xmax + radius
                    or position.y < ymin - radius or position.y > ymax + radius):
                continue
            if distance_to_footprint(position.x, position.y, building["polygon"]) >= radius:
                continue
            self.last_collision = building.get("name") or f"OSM-{building['id']}"
            if previous.z >= roof + radius - 1e-8:
                self.contact_surface = "Roof"
                position = Vec3(position.x, position.y, roof + radius)
                velocity = Vec3(velocity.x, velocity.y, max(0.0, velocity.z))
            elif base > 0.0 and previous.z <= base - radius + 1e-8:
                self.contact_surface = "Underside"
                position = Vec3(position.x, position.y, base - radius)
                velocity = Vec3(velocity.x, velocity.y, min(0.0, velocity.z))
            else:
                self.contact_surface = "Wall"
                polygon = building["polygon"]
                clearance, nx, ny = footprint_wall_normal(previous.x, previous.y, polygon)
                # Spend the remaining gap, then slide along the wall. An overlapping
                # start can move outward immediately without a jump in position.
                dx, dy = position.x - previous.x, position.y - previous.y
                inward = min(0.0, dx * nx + dy * ny + max(0.0, clearance - radius))
                position = Vec3(position.x - inward * nx, position.y - inward * ny, position.z)
                vn = min(0.0, velocity.x * nx + velocity.y * ny)
                velocity = Vec3(velocity.x - vn * nx, velocity.y - vn * ny, velocity.z)
                walls.append((polygon, min(radius, clearance)))

        # At re-entrant corners a second face may constrain the proposed slide.
        # Keep the last feasible XY if the combined corrections overlap that face.
        for polygon, limit in walls:
            gap, _, _ = footprint_wall_normal(position.x, position.y, polygon)
            if gap < limit - 1e-8:
                position = Vec3(previous.x, previous.y, position.z)
                velocity = Vec3(0.0, 0.0, velocity.z)
                break
        return position, velocity

    def reset(self, start_pos: Vec3, seed: int) -> UAVState:
        self._rng = random.Random(seed)
        self._wind = Vec3(0.0, 0.0, 0.0)
        self._p = start_pos
        self._v = Vec3(0.0, 0.0, 0.0)
        self._roll = 0.0
        self._pitch = 0.0
        self._yaw = math.radians(35.0)
        self._rates = Vec3(0.0, 0.0, 0.0)
        self._rpms = [self.hover_rpm] * 4
        self.last_collision = None
        self.contact_surface = None
        self._state = UAVState(
            time_s=0.0,
            position=start_pos,
            velocity=Vec3(0.0, 0.0, 0.0),
            attitude=Attitude(0.0, 0.0, 35.0),
            speed=0.0,
            angular_vel_dps=Vec3(0.0, 0.0, 0.0),
            motor_rpms=(self.hover_rpm, self.hover_rpm, self.hover_rpm, self.hover_rpm),
        )
        return self._state

    def step(self, vel_cmd: Vec3, yaw_cmd_deg: float, dt: float) -> UAVState:
        self.last_collision = None
        self.contact_surface = None
        # Clamp outer velocity setpoint
        h_mag = math.hypot(vel_cmd.x, vel_cmd.y)
        if h_mag > self.max_horiz_speed and h_mag > 1e-9:
            s = self.max_horiz_speed / h_mag
            vx_ref = vel_cmd.x * s
            vy_ref = vel_cmd.y * s
        else:
            vx_ref = vel_cmd.x
            vy_ref = vel_cmd.y
        vz_ref = clamp(vel_cmd.z, -self.max_descent_rate, self.max_ascent_rate)

        # Ornstein-Uhlenbeck turbulent wind field Force (N)
        alpha_w = math.exp(-dt / 3.0)
        gust_scale = math.sqrt(max(0.0, 1.0 - alpha_w * alpha_w)) * self.wind_std
        self._wind = Vec3(
            clamp(alpha_w * self._wind.x + self._rng.gauss(0.0, gust_scale), -2.5, 2.5),
            clamp(alpha_w * self._wind.y + self._rng.gauss(0.0, gust_scale), -2.5, 2.5),
            clamp(alpha_w * self._wind.z + self._rng.gauss(0.0, gust_scale * 0.25), -0.6, 0.6),
        )

        # Integrate 6-DoF rigid-body + inner attitude/motor loops at 50 Hz (5 substeps per 0.1s)
        n_sub = 5
        sub_dt = dt / n_sub
        for _ in range(n_sub):
            self._substep(vx_ref, vy_ref, vz_ref, yaw_cmd_deg, sub_dt)

        rpms_tuple: Tuple[float, float, float, float] = (
            self._rpms[0],
            self._rpms[1],
            self._rpms[2],
            self._rpms[3],
        )
        self._state = UAVState(
            time_s=self._state.time_s + dt,
            position=self._p,
            velocity=self._v,
            attitude=Attitude(
                roll_deg=math.degrees(self._roll),
                pitch_deg=math.degrees(self._pitch),
                yaw_deg=math.degrees(self._yaw) % 360.0,
            ),
            speed=math.sqrt(self._v.x ** 2 + self._v.y ** 2 + self._v.z ** 2),
            angular_vel_dps=Vec3(
                math.degrees(self._rates.x),
                math.degrees(self._rates.y),
                math.degrees(self._rates.z),
            ),
            motor_rpms=rpms_tuple,
        )
        return self._state

    def _substep(self, vx_ref: float, vy_ref: float, vz_ref: float, yaw_cmd_deg: float, dt: float) -> None:
        # 1. Outer Velocity P-controller -> desired world acceleration (ENU: x=East, y=North, z=Up)
        kv_xy = 2.0
        kv_z = 3.0
        ax_des = (vx_ref - self._v.x) * kv_xy
        ay_des = (vy_ref - self._v.y) * kv_xy
        max_a_xy = 4.0  # ~22 deg max commanded bank angle in normal flight
        a_xy = math.hypot(ax_des, ay_des)
        if a_xy > max_a_xy and a_xy > 1e-9:
            ax_des *= max_a_xy / a_xy
            ay_des *= max_a_xy / a_xy
        az_des = clamp((vz_ref - self._v.z) * kv_z, -4.0, 5.0)

        # 2. Rotate desired horizontal acceleration into yaw-aligned frame to get desired pitch & roll
        cy = math.cos(self._yaw)
        sy = math.sin(self._yaw)
        # Forward axis = (cos(yaw), sin(yaw)); Left axis = (-sin(yaw), cos(yaw))
        a_fwd = ax_des * cy + ay_des * sy
        a_left = -ax_des * sy + ay_des * cy

        max_tilt = math.radians(24.0)
        pitch_des = clamp(math.atan2(a_fwd, self.g + az_des), -max_tilt, max_tilt)
        roll_des = clamp(math.atan2(-a_left, self.g + az_des), -max_tilt, max_tilt)

        cos_tilt = max(0.5, math.cos(self._roll) * math.cos(self._pitch))
        total_thrust_des = clamp(self.mass * (self.g + az_des) / cos_tilt, 0.5, 4.0 * self.k_thrust * (self.max_rpm ** 2))

        # 3. Critically-damped Inner Attitude & Angular Rate PD Controller -> Body Torques
        kp_att, kd_att = 16.0, 8.0
        kp_yaw, kd_yaw = 6.0, 3.5
        yaw_err = math.radians(_wrap_deg(yaw_cmd_deg - math.degrees(self._yaw)))

        tau_x = self.ixx * (kp_att * (roll_des - self._roll) - kd_att * self._rates.x)
        tau_y = self.iyy * (kp_att * (pitch_des - self._pitch) - kd_att * self._rates.y)
        tau_z = self.izz * (kp_yaw * yaw_err - kd_yaw * self._rates.z)

        # 4. Quad-X 4-Motor Mixer (1: Front-Left CW, 2: Front-Right CCW, 3: Rear-Right CW, 4: Rear-Left CCW)
        arm_eff = self.arm * 0.70710678  # L / sqrt(2)
        t_base = total_thrust_des * 0.25
        r_term = tau_x / (4.0 * arm_eff)
        p_term = tau_y / (4.0 * arm_eff)
        y_term = tau_z / (4.0 * self.k_yaw_drag)

        f_motors = [
             t_base + r_term - p_term + y_term,  # M1 Front-Left (White)
             t_base - r_term - p_term - y_term,  # M2 Front-Right (White)
             t_base - r_term + p_term + y_term,  # M3 Rear-Right (Red)
             t_base + r_term + p_term - y_term,  # M4 Rear-Left (Red)
        ]

        # 5. Motor ESC first-order spin-up lag
        alpha_m = clamp(dt / max(self.tau_motor, dt), 0.0, 1.0)
        actual_f = [0.0, 0.0, 0.0, 0.0]
        for i in range(4):
            rpm_cmd = clamp(math.sqrt(max(0.0, f_motors[i]) / self.k_thrust), self.min_rpm, self.max_rpm)
            self._rpms[i] += alpha_m * (rpm_cmd - self._rpms[i])
            actual_f[i] = self.k_thrust * (self._rpms[i] ** 2)

        # 6. True forces and torques produced by the 4 spinning rotors
        thrust_total = sum(actual_f)
        tau_actual_x = arm_eff * (actual_f[0] - actual_f[1] - actual_f[2] + actual_f[3])
        tau_actual_y = arm_eff * (-actual_f[0] - actual_f[1] + actual_f[2] + actual_f[3])
        tau_actual_z = self.k_yaw_drag * (actual_f[0] - actual_f[1] + actual_f[2] - actual_f[3])

        # Euler rotational dynamics: I * omega_dot = tau - omega x (I * omega)
        p_rate, q_rate, r_rate = self._rates.x, self._rates.y, self._rates.z
        p_dot = (tau_actual_x - (self.izz - self.iyy) * q_rate * r_rate) / self.ixx
        q_dot = (tau_actual_y - (self.ixx - self.izz) * r_rate * p_rate) / self.iyy
        r_dot = (tau_actual_z - (self.iyy - self.ixx) * p_rate * q_rate) / self.izz

        p_rate = clamp(p_rate + p_dot * dt, -6.0, 6.0)
        q_rate = clamp(q_rate + q_dot * dt, -6.0, 6.0)
        r_rate = clamp(r_rate + r_dot * dt, -4.5, 4.5)
        self._rates = Vec3(p_rate, q_rate, r_rate)

        self._roll = clamp(self._roll + p_rate * dt, math.radians(-44.0), math.radians(44.0))
        self._pitch = clamp(self._pitch + q_rate * dt, math.radians(-44.0), math.radians(44.0))
        self._yaw = (self._yaw + r_rate * dt) % (2.0 * math.pi)

        # 7. World-frame translational dynamics: R(yaw, pitch, roll) * [0, 0, thrust]^T
        cr, sr = math.cos(self._roll), math.sin(self._roll)
        cp, sp = math.cos(self._pitch), math.sin(self._pitch)
        cy, sy = math.cos(self._yaw), math.sin(self._yaw)

        # Unit thrust axis in ENU world frame (Forward = (cy, sy, 0), Left = (-sy, cy, 0), Up = (0, 0, 1))
        # Pitch > 0 pitches nose forward (+Forward); Roll > 0 banks right (-Left)
        uz_x = cy * sp * cr + sy * sr
        uz_y = sy * sp * cr - cy * sr
        uz_z = cp * cr

        fx = thrust_total * uz_x - self.drag_xy * (self._v.x - self._wind.x)
        fy = thrust_total * uz_y - self.drag_xy * (self._v.y - self._wind.y)
        fz = thrust_total * uz_z - self.mass * self.g - self.drag_z * (self._v.z - self._wind.z)

        new_vx = self._v.x + (fx / self.mass) * dt
        new_vy = self._v.y + (fy / self.mass) * dt
        new_vz = self._v.z + (fz / self.mass) * dt

        new_z = self._p.z + 0.5 * (self._v.z + new_vz) * dt
        next_x = self._p.x + 0.5 * (self._v.x + new_vx) * dt
        next_y = self._p.y + 0.5 * (self._v.y + new_vy) * dt
        floor = terrain_height(next_x, next_y, self.world_id) + self.body_radius_m
        if floor > max(self._p.z, new_z) + 0.25:
            # Stop at a raised ledge instead of lifting through it on lateral contact.
            next_x, next_y = self._p.x, self._p.y
            new_vx = new_vy = 0.0
            floor = terrain_height(next_x, next_y, self.world_id) + self.body_radius_m
        if new_z <= floor:
            new_z = floor
            if new_vz < 0.0:
                new_vz = 0.0
            self._roll *= 0.65
            self._pitch *= 0.65
            # Ground-contact skid friction when descending/resting on the pad (prevents wind sliding)
            if vz_ref <= 0.05 and math.hypot(vx_ref, vy_ref) < 0.2:
                new_vx *= 0.35
                new_vy *= 0.35
                for i in range(4):
                    self._rpms[i] = max(self.min_rpm, self._rpms[i] * 0.92)

        candidate = Vec3(next_x, next_y, new_z)
        self._p, self._v = self._resolve_building_contacts(
            self._p, candidate, Vec3(new_vx, new_vy, new_vz)
        )

    def get_ground_truth(self) -> UAVState:
        return self._state

    def teleport(self, pos: Vec3) -> None:
        """Instantly reposition rigid body (used for boundary/safety unit tests)."""
        self._p = pos
        self._state.position = pos


# Alias preserved so existing imports continue working seamlessly
DeterministicUAVBackend = RigidBody6DoFUAVBackend
