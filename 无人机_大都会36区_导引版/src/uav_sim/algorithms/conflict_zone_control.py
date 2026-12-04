"""Conflict-zone yielding for a configured pair of road edges."""
import math
from types import SimpleNamespace

from uav_sim.algorithms.regional_control import RegionalControl
from uav_sim.entities.partition_motion import endpoints

_CLEARANCE = 30.0001


def _sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _zone(segment, other):
    start, end = segment
    origin, target = other
    along = _sub(end, start)
    cross = _sub(target, origin)
    length, cross_squared = math.sqrt(_dot(along, along)), _dot(cross, cross)
    if not length or not cross_squared:
        return None
    offset = _sub(start, origin)

    def clearance(fraction):
        point = tuple(a + fraction * v for a, v in zip(offset, along))
        projection = max(0., min(1., _dot(point, cross) / cross_squared))
        vector = tuple(x - projection * y for x, y in zip(point, cross))
        return _dot(vector, vector) - _CLEARANCE ** 2

    left, right = 0., 1.
    for _ in range(60):
        third = (right - left) / 3.
        if clearance(left + third) <= clearance(right - third):
            right -= third
        else:
            left += third
    closest = min((0., (left + right) / 2., 1.), key=clearance)
    if clearance(closest) > 0.:
        return None

    def boundary(outside):
        if clearance(outside) <= 0.:
            return outside * length
        inside = closest
        for _ in range(52):
            middle = (inside + outside) / 2.
            if clearance(middle) <= 0.:
                inside = middle
            else:
                outside = middle
        return inside * length

    return boundary(0.), boundary(1.)


class ConflictZoneControl(RegionalControl):
    """Choose a passage order before asking the normal controller to certify motion."""

    def __init__(self, graph, region_id, conflict_edges=()):
        super().__init__(graph)
        self.region_id = region_id
        self.owner = None
        self.zones = {}
        streams = tuple(conflict_edges)
        if not streams or any(key not in graph.edges for key in streams):
            return
        first, second = (graph.edges[key] for key in streams)
        lane = SimpleNamespace(lane_id=0, transit_ramp=None)
        first_segment, second_segment = (endpoints(edge, lane, graph) for edge in (first, second))
        first_zone = _zone(first_segment, second_segment)
        second_zone = _zone(second_segment, first_segment)
        if first_zone is None or second_zone is None:
            return
        self.zones = {first.edge_id: first_zone, second.edge_id: second_zone}
        self.exit_clearance = _CLEARANCE if first.target == second.target else 0.

    def _yielding(self, fleet, dt):
        approaches = {}
        for uid, uav in fleet.items():
            state = uav._road_state
            if state.status == 'ARRIVED':
                continue
            for edge_id, (entry, exit) in self.zones.items():
                if edge_id not in state.route:
                    continue
                index = state.route.index(edge_id)
                if index >= state.route_index:
                    start = sum(self.graph.edges[key].length_m
                                for key in state.route[state.route_index:index]) - state.progress
                else:
                    start = -sum(self.graph.edges[key].length_m
                                 for key in state.route[index:state.route_index]) - state.progress
                remaining = start + exit + self.exit_clearance
                if remaining > 0.:
                    cap = self.graph.edges[edge_id].speed_limit_mps
                    approaches[uid] = (edge_id, start + entry, remaining, cap)
                break
        if self.owner not in approaches:
            self.owner = None
        if len({item[0] for item in approaches.values()}) < 2:
            return set()
        if self.owner is None:
            self.owner = min(approaches, key=lambda uid: (approaches[uid][1] / approaches[uid][3], uid))

        winner, _, remaining, limit = approaches[self.owner]
        held = set()
        for uid, (edge_id, approach, _, cap) in approaches.items():
            if edge_id == winner or approach / cap > remaining / limit + dt:
                continue
            if self.region_id == 17 and self._can_approach(fleet[uid], approach, dt):
                continue
            held.add(uid)
        return held

    def _can_approach(self, uav, approach, dt):
        state = uav._road_state
        edge_id = state.edge_id or state.route[state.route_index]
        cap = self.graph.edges[edge_id].speed_limit_mps
        acceleration, deceleration = self._bounds(uav)
        ramp_time = min(dt, max(0., (cap - state.speed) / acceleration))
        step = state.speed * ramp_time + .5 * acceleration * ramp_time ** 2 + cap * (dt - ramp_time)
        end_speed = min(cap, state.speed + acceleration * dt)
        return approach > step + end_speed ** 2 / (2. * deceleration) + 1e-4

    def compute(self, uavs, now, dt, next_region_callback=None, new_ids=(), locked_predictions=None):
        held = self._yielding(uavs, float(dt)) if self.zones and locked_predictions is None else ()
        return super().compute(uavs, now, dt, next_region_callback, new_ids,
                               locked_predictions, yield_ids=held)
