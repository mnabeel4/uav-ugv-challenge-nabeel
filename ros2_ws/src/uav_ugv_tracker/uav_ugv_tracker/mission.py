"""Deterministic mission logic. Input and output positions are local ENU."""
from dataclasses import dataclass
from enum import Enum
from math import hypot, isfinite

Point = tuple[float, float, float]


class State(str, Enum):
    TAKEOFF = "TAKEOFF"
    SEARCH = "SEARCH"
    TRACK = "TRACK"
    HOLD = "HOLD"
    ASSIST = "ASSIST"
    LAND = "LAND"
    DONE = "DONE"


def enu_ned(point: Point) -> Point:
    east, north, up = point
    return north, east, -up


def horizontal(a: Point, b: Point) -> float:
    return hypot(a[0] - b[0], a[1] - b[1])


def fresh(now: float, stamp: float, timeout: float) -> bool:
    return isfinite(stamp) and 0.0 <= now - stamp <= timeout


@dataclass(frozen=True)
class Target:
    position: Point
    stamp: float


@dataclass(frozen=True)
class Config:
    hover_altitude: float = 5.0
    tolerance: float = 2.0
    stale_after: float = 1.0
    hold_time: float = 2.0
    assist_altitude: float = 1.5
    assist_time: float = 2.0
    land_offset: float = 1.0
    search_radius: float = 2.0

    def __post_init__(self):
        if not all(isfinite(value) and value > 0 for value in vars(self).values()):
            raise ValueError("Mission settings must be finite and positive")
        if self.assist_altitude >= self.hover_altitude or self.land_offset >= 1.5:
            raise ValueError("Assist must descend, and landing offset must be under 1.5 m")


@dataclass(frozen=True)
class Setpoint:
    position: Point | None
    request_land: bool = False


class Mission:
    def __init__(self, home: Point, config: Config = Config()):
        self.home = home
        self.config = config
        self.state = State.TAKEOFF
        self.search_origin = home
        self.search_leg = 0
        self.hold_point = home
        self.hold_since = 0.0
        self.assist_since = None
        self.land_point = home

    def step(
        self, now: float, uav: Point, ugv: Target | None,
        goal: bool = False, landed: bool = False, armed: bool = True,
    ) -> Setpoint:
        cfg = self.config
        altitude = self.home[2] + cfg.hover_altitude
        if self.state is State.DONE:
            return Setpoint(None)

        if self.state is State.LAND:
            if landed and not armed:
                self.state = State.DONE
                return Setpoint(None)
            return Setpoint(self.land_point, request_land=True)

        if self.state is State.TAKEOFF:
            takeoff = (*self.home[:2], altitude)
            if abs(uav[2] - altitude) > 0.35:
                return Setpoint(takeoff)
            self.state = State.SEARCH

        # Pose timestamps share the ROS clock. A stale target is never pursued.
        if ugv is None or not fresh(now, ugv.stamp, cfg.stale_after):
            self.assist_since = None
            if self.state in (State.TRACK, State.ASSIST):
                self.state = State.HOLD
                self.hold_point = uav
                self.hold_since = now
            if self.state is State.HOLD:
                if now - self.hold_since < cfg.hold_time:
                    return Setpoint(self.hold_point)
                self.state = State.SEARCH
                self.search_origin = self.hold_point
                self.search_leg = 0
            dx, dy = ((1, 0), (0, 1), (-1, 0), (0, -1))[self.search_leg]
            point = (
                self.search_origin[0] + dx * cfg.search_radius,
                self.search_origin[1] + dy * cfg.search_radius,
                altitude,
            )
            if horizontal(uav, point) < 0.40:
                self.search_leg = (self.search_leg + 1) % 4
            return Setpoint(point)

        target = ugv.position
        if not goal:
            self.state = State.TRACK
            self.assist_since = None
            return Setpoint((*target[:2], altitude))

        if self.state is not State.ASSIST and (
            horizontal(uav, target) > min(cfg.tolerance, 0.6)
            or abs(uav[2] - altitude) > 0.45
        ):
            self.state = State.TRACK
            return Setpoint((*target[:2], altitude))

        self.state = State.ASSIST
        assist = (target[0], target[1], target[2] + cfg.assist_altitude)
        if self.assist_since is None:
            if horizontal(uav, assist) <= 0.35 and abs(uav[2] - assist[2]) <= 0.3:
                self.assist_since = now
            return Setpoint(assist)
        if now - self.assist_since < cfg.assist_time:
            if horizontal(uav, assist) > 0.35 or abs(uav[2] - assist[2]) > 0.3:
                self.assist_since = None
            return Setpoint(assist)

        beside = (target[0] + cfg.land_offset, target[1], assist[2])
        if horizontal(uav, beside) <= 0.2 and abs(uav[2] - beside[2]) <= 0.3:
            self.state = State.LAND
            self.land_point = beside
            return Setpoint(beside, request_land=True)
        return Setpoint(beside)
