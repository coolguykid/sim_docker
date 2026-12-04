"""Adapters between regional database DTOs and the delivered partition model."""
from __future__ import annotations

from dataclasses import asdict, dataclass, replace
from bisect import bisect_right
import math

from uav_sim.airspace.partition_contracts import PartitionGraph, RoadEdge, RoadNode


def regional_node_id(external_id, region_id):
    """给数据库节点 ID 加上区域命名空间。

    输入
        external_id：数据库节点编号。
        region_id：区域编号。
    输出
        内部节点 ID 字符串。
    """
    return "N:{}:R{}".format(int(external_id), int(region_id))


def pipe_edge_id(region_id, pipe_id):
    """把数据库航道编号转成带区域前缀的图边 ID。

    输入
        region_id：区域编号。
        pipe_id：数据库航道编号。
    输出
        航道图边 ID。
    """
    return "P:R{}:{}".format(int(region_id), int(pipe_id))


def ramp_edge_id(region_id, ramp_id):
    """把数据库坡道编号转成带区域前缀的图边 ID。

    输入
        region_id：区域编号。
        ramp_id：数据库坡道编号。
    输出
        坡道图边 ID。
    """
    return "R:R{}:{}".format(int(region_id), int(ramp_id))


@dataclass(frozen=True, order=True)
class EdgeRef:
    edge_type: str
    edge_id: int


class StatisticsEdge:
    def __init__(self, road_edge, capacity=50):
        """将路网边的几何、限速和容量封装为统计对象。

        输入
            road_edge：内部路网边。
            capacity：道路边容量。
        输出
            None。
        """
        self.length = float(road_edge.length_m)
        self.num_lanes = int(road_edge.lane_count)
        self.max_speed = float(road_edge.speed_limit_mps)
        self.max_capacity = int(capacity or 50)


class StatisticsEnvironment:
    def __init__(self, edges):
        """保存供统计器查询的道路边映射。

        输入
            edges：待索引的道路边集合。
        输出
            None。
        """
        self._edges = dict(edges)
        self.edges = tuple(sorted(self._edges))

    def edge(self, ref):
        """按数据库边引用查找统计边。

        输入
            ref：数据库边引用。
        输出
            匹配的统计边。
        """
        return self._edges[ref]


def _point(value):
    """将坐标分量转换为浮点数。

    输入
        value：待转换的三维坐标序列。
    输出
        浮点坐标元组或列表，以所在模块约定为准。
    """
    return tuple(float(part) for part in value)


def _path_points(path):
    """Decode both PostgreSQL flat coordinate arrays and legacy point lists."""
    if not path:
        return ()
    if isinstance(path[0], (list, tuple)):
        points = tuple(_point(point) for point in path)
    else:
        if len(path) % 3:
            raise ValueError("path must contain complete x/y/z triples")
        points = tuple(_point(path[i:i+3]) for i in range(0, len(path), 3))
    if len(points) < 2 or any(len(point) != 3 for point in points):
        raise ValueError("path must contain at least two 3D points")
    return points


def _lane_offsets(lanes, start, end, lane_count):
    """根据车道端点和航道中心线计算车道偏移。

    输入
        lanes：参与偏移计算的车道几何记录。
        start：起点坐标或帧开始时刻，依所在函数而定。
        end：终点坐标或帧结束时刻，依所在函数而定。
        lane_count：使用的车道数。
    输出
        起点和终点偏移元组。
    """
    ordered = sorted(lanes, key=lambda row: int(row.get("lane_id", 0)))
    starts = [tuple(a-b for a, b in zip(_point(row["start_pt"]), start)) for row in ordered]
    ends = [tuple(a-b for a, b in zip(_point(row["end_pt"]), end)) for row in ordered]
    while len(starts) < lane_count:
        starts.append((0., 0., 0.))
        ends.append((0., 0., 0.))
    return tuple(starts[:lane_count]), tuple(ends[:lane_count])


def _pipe_attachments(region_id, network):
    """Index the lane geometry at directed pipe endpoints."""
    positions = {int(row["node_id"]): _point(row["position"]) for row in network["nodes"]}
    lanes = {}
    for row in network.get("lanes", ()):
        lanes.setdefault(int(row["pipe_id"]), []).append(row)
    incoming, outgoing = {}, {}
    for pipe in network["pipes"]:
        pid = int(pipe["pipe_id"])
        a, b = int(pipe["start_node_id"]), int(pipe["end_node_id"])
        ordered = lanes.get(pid, ())
        if not ordered:
            continue
        count = max(1, int(pipe.get("lane_number", 1)))
        start, end = _lane_offsets(ordered, positions[a], positions[b], count)
        speed = float(pipe.get("speed_limit") or 15.0)
        length = float(pipe.get("length") or math.dist(positions[a], positions[b]))
        incoming.setdefault(regional_node_id(b, region_id), (pid, length, end, speed))
        outgoing.setdefault(regional_node_id(a, region_id), (pid, 0.0, start, speed))
    return incoming, outgoing


def _ramp_fragments(edge, edges, segment_ids, metadata):
    """Use the native ramp fragment contract over the full centerline arc."""
    fragments = [edges[eid] for eid in segment_ids]
    total = sum(fragment.length_m for fragment in fragments)
    if total <= 0:
        return
    distance = 0.0
    for fragment in fragments:
        end = distance + fragment.length_m
        metadata[fragment.edge_id] = dict(
            ramp_id=edge.ramp_id, direction="forward",
            fraction_start=distance/total, fraction_end=end/total,
            offsets_at_entry=edge.offsets_start, offsets_at_exit=edge.offsets_end,
        )
        distance = end


def _arc_distances(points):
    distances = [0.0]
    for start, end in zip(points, points[1:]):
        distances.append(distances[-1] + math.dist(start, end))
    return distances


def _sample_path(points, distances, fraction):
    distance = fraction * distances[-1]
    index = bisect_right(distances, distance) - 1
    if index >= len(points) - 1:
        return points[-1]
    ratio = (distance - distances[index]) / (distances[index+1] - distances[index])
    return tuple(a + (b-a)*ratio for a, b in zip(points[index], points[index+1]))


def _split_curve(edge, nodes, edges, layers, groups, offsets, lanes):
    """Replace a curved facility with straight edges that share its facility ID."""
    if len(edge.points) <= 2:
        return
    points = [nodes[edge.source].position]
    indices = [0]
    for index, point in enumerate((*edge.points[1:-1], nodes[edge.target].position), 1):
        if math.dist(points[-1], point) > 1e-9:
            points.append(point)
            indices.append(index)
        elif index == len(edge.points) - 1:
            points[-1], indices[-1] = point, index
    if len(points) <= 2:
        return
    distances = _arc_distances(points)
    total = distances[-1]
    ends = [edge.source, *(f"V:{edge.edge_id}:{i}" for i in range(1, len(points)-1)), edge.target]
    for node_id, point in zip(ends[1:-1], points[1:-1]):
        nodes[node_id] = RoadNode(node_id, edge.region_id, point)
    paths = [_path_points(row.get("lane_path")) for row in lanes[:edge.lane_count]]
    samples = []
    for start, end in zip(edge.offsets_start, edge.offsets_end):
        lane_index = len(samples)
        path = paths[lane_index] if lane_index < len(paths) else ()
        if len(path) == len(edge.points):
            positions = [path[index] for index in indices]
        elif path:
            lane_distances = _arc_distances(path)
            positions = [_sample_path(path, lane_distances, distance/total)
                         for distance in distances]
        else:
            samples.append([tuple(a + (b-a)*distance/total for a, b in zip(start, end))
                            for distance in distances])
            continue
        samples.append([tuple(a-b for a, b in zip(lane_point, center))
                        for lane_point, center in zip(positions, points)])
    vertex_offsets = list(zip(*samples)) if samples else [()] * len(points)

    ids = []
    for i, (distance, end_distance) in enumerate(zip(distances, distances[1:])):
        edge_id = edge.edge_id if i == 0 else f"{edge.edge_id}:S{i}"
        ids.append(edge_id)
        offsets[edge_id] = distance
        edges[edge_id] = replace(
            edge, edge_id=edge_id, source=ends[i], target=ends[i+1],
            points=(points[i], points[i+1]), length_m=end_distance-distance,
            offsets_start=vertex_offsets[i], offsets_end=vertex_offsets[i+1])
        layers[edge_id] = layers[edge.edge_id]
    groups[edge.edge_id] = ids


def edge_ref(edge):
    """Return the database facility associated with a movement edge."""
    if edge.kind in ("FLY", "GOAL_APPROACH") and edge.pipe_id is not None:
        return EdgeRef("pipe", edge.pipe_id)
    if edge.kind == "RAMP" and edge.ramp_id is not None:
        return EdgeRef("ramp", edge.ramp_id)
    raise KeyError(edge.edge_id)


def segment_lane_length(edge, lane):
    if not edge.offsets_start:
        return edge.length_m
    lane = min(lane, len(edge.offsets_start) - 1)
    start = tuple(a+b for a, b in zip(edge.points[0], edge.offsets_start[lane]))
    end = tuple(a+b for a, b in zip(edge.points[-1], edge.offsets_end[lane]))
    return math.dist(start, end)


def pipe_endpoint_destination(graph, destination, pipe_id, lane_id):
    """Bind a node-level route goal to a specified pipe's physical lane endpoint."""
    edge_id = pipe_edge_id(destination.region_id, pipe_id)
    ids = graph.metadata.get("facility_segments", {}).get(edge_id, (edge_id,))
    first, last = graph.edges.get(ids[0]), graph.edges.get(ids[-1])
    if first is None or last is None:
        raise ValueError(f"destination pipe {pipe_id} is closed or absent")
    if destination.node_id == last.target:
        edge, point, offsets = last, last.points[-1], last.offsets_end
        distance = sum(graph.edges[eid].length_m for eid in ids)
    elif destination.node_id == first.source:
        edge, point, offsets = first, first.points[0], first.offsets_start
        distance = 0.0
    else:
        raise ValueError(f"node {destination.node_id} is not an endpoint of pipe {pipe_id}")
    if not 0 <= lane_id < edge.lane_count:
        raise ValueError(f"destination lane {lane_id} is outside pipe {pipe_id}")
    position = (tuple(value + delta for value, delta in zip(point, offsets[lane_id]))
                if offsets else point)
    return replace(destination, pipe_id=int(pipe_id), lane_id=lane_id,
                   distance_m=distance, position=position)


def mission_pipe_goal(mission):
    """Return the physical pipe goal shared by both execution modes."""
    edge = mission.get("destination_edge") or {}
    if edge.get("edge_type") != "pipe":
        return None
    lane = mission.get("destination_lane_id")
    return (int(mission["destination_region_id"]), int(edge["edge_id"]),
            int(mission["destination_node_id"]), 0 if lane is None else int(lane))


def pipe_goal_node_id(spec):
    region_id, pipe_id, node_id, lane_id = spec
    return f"GOAL:R{region_id}:P{pipe_id}:N{node_id}:L{lane_id}"


def install_pipe_goals(graph, specs):
    """Compile pipe endpoint goals with native GOAL_APPROACH edges."""
    from uav_sim.airspace.partition_contracts import Destination

    goals = graph.metadata.setdefault("goal_specs", {})
    groups = graph.metadata.get("facility_segments", {})
    segment_offsets = graph.metadata.setdefault("segment_offsets", {})
    for spec in sorted({tuple(value) for value in specs}):
        region_id, pipe_id, external_node, lane_id = spec
        physical_node = regional_node_id(external_node, region_id)
        base_id = pipe_edge_id(region_id, pipe_id)
        if base_id not in graph.edges:
            continue
        terminal = pipe_goal_node_id(spec)
        edge_id = f"{terminal}:APPROACH"
        if edge_id in graph.edges:
            continue
        last_id = groups.get(base_id, (base_id,))[-1]
        approach = graph.edges[last_id]
        if approach.target != physical_node:
            raise ValueError(f"destination {physical_node} must be the directed end of pipe {pipe_id}")
        destination = pipe_endpoint_destination(
            graph, Destination(physical_node, region_id, {}), pipe_id, lane_id)
        offset = (approach.offsets_end[lane_id] if approach.offsets_end else (0., 0., 0.))
        graph.nodes[terminal] = RoadNode(terminal, region_id, approach.points[-1],
                                         pipe_id, destination.distance_m)
        graph.edges[edge_id] = replace(
            approach, edge_id=edge_id, target=terminal, kind="GOAL_APPROACH",
            offsets_end=(offset,) * approach.lane_count)
        if last_id in segment_offsets:
            segment_offsets[edge_id] = segment_offsets[last_id]
        goals[terminal] = {
            "node_id": terminal, "pipe_id": pipe_id, "lane_id": lane_id,
            "distance_m": destination.distance_m,
        }


def _boundary_edge(name, source, target, region_id, point, speed,
                   lane_count, offsets=(), *, pipe_id=None, ramp_id=None):
    """Use the same lane geometry on both sides of a zero-length boundary."""
    return RoadEdge(name, source, target, region_id, "BOUNDARY", 0.0, speed,
                    (point, point), pipe_id=pipe_id, ramp_id=ramp_id,
                    lane_count=lane_count, offsets_start=offsets, offsets_end=offsets)


def _add_outbound_boundaries(region_id, raw_nodes, nodes, edges, pipes, lanes_by_pipe):
    """Build directed exits from the region's own database node rows."""
    transitions = {}
    pipes_ending_at = {}
    for pipe in pipes:
        pipes_ending_at.setdefault(int(pipe["end_node_id"]), []).append(pipe)
    for external_id, row in raw_nodes.items():
        if int(row.get("boundary_type", row.get("boundary_role", 0))) != 2:
            continue
        memberships = {int(value) for value in row["region_ids"]}
        if region_id not in memberships or len(memberships) != 2:
            continue
        target_region, = memberships - {region_id}
        layer = int(row["layer_id"])
        source = regional_node_id(external_id, region_id)
        target = regional_node_id(external_id, target_region)
        point = nodes[source].position
        nodes[target] = RoadNode(target, target_region, point)
        name = "B:N{}:R{}L{}:R{}L{}".format(
            external_id, region_id, layer, target_region, layer)
        incoming = pipes_ending_at.get(external_id, ())
        if len(incoming) > 1:
            raise ValueError(f"shared exit {source} has ambiguous incoming pipe geometry")
        if incoming:
            pipe = incoming[0]
            pipe_id = int(pipe["pipe_id"])
            lane_count = max(1, int(pipe.get("lane_number", 1)))
            pipe_start = nodes[regional_node_id(pipe["start_node_id"], region_id)].position
            _, shift = _lane_offsets(lanes_by_pipe.get(pipe_id, ()), pipe_start, point, lane_count)
            if not lanes_by_pipe.get(pipe_id):
                shift = ()
            edges[name] = _boundary_edge(
                name, source, target, region_id, point,
                float(pipe.get("speed_limit") or 15.0), lane_count, shift, pipe_id=pipe_id)
        else:
            edges[name] = _boundary_edge(name, source, target, region_id, point, 15.0, 1)
        transitions[name] = {
            "shared_node_id": external_id,
            "source_region": region_id, "target_region": target_region,
            "source_layer": layer, "target_layer": layer,
        }
    return transitions


def _ramp_side_speed(node, pipe_speeds, ramp_neighbours):
    """Find the lowest pipe limit at the nearest connected level."""
    frontier = {node}
    seen = {node}
    while frontier:
        limits = [speed for node in frontier for speed in pipe_speeds.get(node, ())]
        if limits:
            return min(limits)
        frontier = {other for node in frontier
                    for other in ramp_neighbours.get(node, ())} - seen
        seen.update(frontier)
    return None


def build_region_topology(region_id, version, network, include_lanes=True, *, external_ramp_exits=None):
    """将有效区域数据库拓扑建成导引版区域图和索引。

    输入
        region_id：区域编号。
        version：路网拓扑版本号。
        network：区域网络及设施记录。
        include_lanes：是否计算并保留车道偏移。
    输出
        原生图、统计环境、节点数据库 ID 映射和边层号映射。

    原有说明
        Build one current regional physical graph from its database snapshot.
    """
    region_id = int(region_id)
    incoming_attachments, outgoing_attachments = _pipe_attachments(region_id, network)
    external_ramp_exits = external_ramp_exits or {}
    raw_nodes = {int(row["node_id"]): dict(row) for row in network["nodes"]}
    nodes, external_ids = {}, {}
    for external_id, row in raw_nodes.items():
        name = regional_node_id(external_id, region_id)
        nodes[name] = RoadNode(name, region_id, _point(row["position"]))
        external_ids[name] = external_id
    node_pipe_distances = {}
    for row in network["pipes"]:
        pid = int(row["pipe_id"])
        source = regional_node_id(row["start_node_id"], region_id)
        target = regional_node_id(row["end_node_id"], region_id)
        distance = float(row.get("length") or math.dist(nodes[source].position, nodes[target].position))
        node_pipe_distances.setdefault(source, {})[pid] = 0.0
        node_pipe_distances.setdefault(target, {})[pid] = distance
    for node_id, attachments in node_pipe_distances.items():
        if len(attachments) == 1:
            (pid, distance), = attachments.items()
            nodes[node_id] = replace(nodes[node_id], pipe_id=pid, distance_m=distance)
    lanes_by_pipe = {}
    for row in network.get("lanes", ()):
        lanes_by_pipe.setdefault(int(row["pipe_id"]), []).append(dict(row))
    edges, stats, layers = {}, {}, {}
    incoming_pipe_speeds, outgoing_pipe_speeds = {}, {}
    for row in network["pipes"]:
        if not bool(row.get("is_open", True)):
            continue
        pid = int(row["pipe_id"])
        source = regional_node_id(row["start_node_id"], region_id)
        target = regional_node_id(row["end_node_id"], region_id)
        start, end = nodes[source].position, nodes[target].position
        count = max(1, int(row.get("lane_number", 1)))
        offsets = (_lane_offsets(lanes_by_pipe.get(pid, ()), start, end, count)
                   if include_lanes else ((), ()))
        name = pipe_edge_id(region_id, pid)
        edge = RoadEdge(name, source, target, region_id, "FLY",
                        float(row.get("length") or math.dist(start, end)),
                        float(row.get("speed_limit") or 15.),
                        _path_points(row.get("pipe_path")) or (start, end),
                        pipe_id=pid, lane_count=count,
                        offsets_start=offsets[0], offsets_end=offsets[1])
        edges[name] = edge
        incoming_pipe_speeds.setdefault(target, []).append(edge.speed_limit_mps)
        outgoing_pipe_speeds.setdefault(source, []).append(edge.speed_limit_mps)
        ref = EdgeRef("pipe", pid)
        stats[ref] = StatisticsEdge(edge, row.get("max_capacity", 50))
        layers[name] = int(row.get("layer_id") or 0)
    open_ramps = [row for row in network["ramps"] if bool(row.get("is_open", True))]
    ramp_targets, ramp_boundaries, ramp_edges = {}, {}, []
    layer_heights = {
        float(row["position"][2]): int(row["layer_id"])
        for row in raw_nodes.values() if row.get("layer_id") is not None
    }
    incoming_ramps, outgoing_ramps = {}, {}
    for row in open_ramps:
        rid = int(row["ramp_id"])
        source = regional_node_id(row["start_node_id"], region_id)
        target_region = int(row.get("end_region_id") or region_id)
        target = regional_node_id(row["end_node_id"], target_region)
        path = _path_points(row.get("ramp_path"))
        if target_region != region_id:
            if not path:
                raise ValueError(f"cross-region ramp {rid} requires ramp_path")
            point = path[-1]
            boundary_target = target
            target = f"X:R{region_id}:{rid}"
            nodes[target] = RoadNode(target, region_id, point)
            nodes.setdefault(boundary_target, RoadNode(boundary_target, target_region, point))
            source_layer = int(raw_nodes[int(row["start_node_id"])].get("layer_id") or 0)
            target_layer = layer_heights[min(layer_heights, key=lambda z: abs(z-point[2]))] if layer_heights else 0
            ramp_boundaries[rid] = (target, boundary_target, {
                "shared_node_id": int(row["end_node_id"]),
                "source_region": region_id, "target_region": target_region,
                "source_layer": source_layer, "target_layer": target_layer,
            })
        ramp_targets[rid] = (target, path)
        incoming_ramps.setdefault(target, []).append(source)
        outgoing_ramps.setdefault(source, []).append(target)
    for row in open_ramps:
        rid = int(row["ramp_id"])
        source = regional_node_id(row["start_node_id"], region_id)
        target, path = ramp_targets[rid]
        start, end = nodes[source].position, nodes[target].position
        name = ramp_edge_id(region_id, rid)
        entry = incoming_attachments.get(source)
        exit_node = ramp_boundaries[rid][1] if rid in ramp_boundaries else target
        exit_pipe = (outgoing_attachments.get(exit_node)
                     or external_ramp_exits.get(exit_node))
        if include_lanes:
            for node_id, attachment in ((source, entry), (target, exit_pipe)):
                if attachment:
                    nodes[node_id] = replace(nodes[node_id], pipe_id=int(attachment[0]),
                                             distance_m=float(attachment[1]))
        start_offsets = tuple(map(tuple, entry[2])) if entry and include_lanes else ((0., 0., 0.),)
        end_offsets = tuple(map(tuple, exit_pipe[2])) if exit_pipe and include_lanes else ((0., 0., 0.),)
        limits = (
            entry[3] if entry else _ramp_side_speed(source, incoming_pipe_speeds, incoming_ramps),
            exit_pipe[3] if exit_pipe else _ramp_side_speed(target, outgoing_pipe_speeds, outgoing_ramps),
        )
        # A funnel endpoint can have no connected pipe on one side.
        speed_limit = min((speed for speed in limits if speed is not None), default=15.0)
        edge = RoadEdge(name, source, target, region_id, "RAMP",
                        float(row.get("length") or math.dist(start, end)), speed_limit,
                        path or (start, end),
                        ramp_id=rid, lane_count=min(len(start_offsets), len(end_offsets)),
                        offsets_start=start_offsets if include_lanes else (),
                        offsets_end=end_offsets if include_lanes else ())
        edges[name] = edge
        if include_lanes:
            ramp_edges.append(edge)
        ref = EdgeRef("ramp", rid)
        stats[ref] = StatisticsEdge(replace(edge, lane_count=max(1, int(row.get("lane_number", 1)))))
        layers[name] = int(raw_nodes[int(row["start_node_id"])].get("layer_id") or 0)
    transitions = _add_outbound_boundaries(
        region_id, raw_nodes, nodes, edges, network["pipes"], lanes_by_pipe)
    for rid, (source, target, transition) in ramp_boundaries.items():
        name = f"B:RAMP:R{region_id}:{rid}"
        point = nodes[source].position
        ramp = edges[ramp_edge_id(region_id, rid)]
        edges[name] = _boundary_edge(name, source, target, region_id, point,
                                     ramp.speed_limit_mps, ramp.lane_count,
                                     ramp.offsets_end, ramp_id=rid)
        transitions[name] = transition
    groups, offsets = {}, {}
    for edge in tuple(edges.values()):
        lanes = sorted(lanes_by_pipe.get(edge.pipe_id, ()), key=lambda row: int(row["lane_id"])) if include_lanes else ()
        _split_curve(edge, nodes, edges, layers, groups, offsets, lanes)
    ramp_fragments = {}
    for edge in ramp_edges:
        _ramp_fragments(edge, edges, groups.get(edge.edge_id, (edge.edge_id,)), ramp_fragments)
        if edge.ramp_id in ramp_boundaries:
            boundary_id = f"B:RAMP:R{region_id}:{edge.ramp_id}"
            ramp_fragments[boundary_id] = dict(
                direction="forward", ramp_id=edge.ramp_id,
                fraction_start=1.0, fraction_end=1.0,
                offsets_at_entry=edge.offsets_start, offsets_at_exit=edge.offsets_end,
            )
    graph = PartitionGraph(nodes, edges, {region_id: {"region_id": region_id}},
                           {"database_adapter": "region-dt-topology-v2",
                            "boundary_transitions": transitions,
                            "ramp_fragments": ramp_fragments,
                            "facility_segments": groups, "segment_offsets": offsets}, int(version),
                           {int(row["ramp_id"]): bool(row.get("is_open", True))
                            for row in network["ramps"]})
    return graph, StatisticsEnvironment(stats), external_ids, layers


def build_global_partition_graph(networks, version):
    """汇总各区域拓扑及目标节点存在于汇总范围内的出境边。

    输入
        networks：按区域 ID 索引的区域网络集合。
        version：路网拓扑版本号。
    输出
        全局 PartitionGraph。

    原有说明
        Compile the temporary center-DT global routing graph from all regions.
    """
    shared_ramp_targets = {
        regional_node_id(row["end_node_id"], int(row["end_region_id"]))
        for rid, network in networks.items() for row in network["ramps"]
        if row.get("end_region_id") and int(row["end_region_id"]) != int(rid)
    }
    ramp_exit_attachments = {
        node: attachment
        for rid, network in networks.items() if shared_ramp_targets
        for node, attachment in _pipe_attachments(rid, network)[1].items()
        if node in shared_ramp_targets
    }
    topologies = {int(rid): build_region_topology(rid, version, network, False,
                                                 external_ramp_exits=ramp_exit_attachments)
                  for rid, network in networks.items()}
    nodes, edges, regions, ramp_states, transitions, groups = {}, {}, {}, {}, {}, {}
    for rid, (graph, _, _, _) in topologies.items():
        nodes.update((name, node) for name, node in graph.nodes.items()
                     if node.region_id == rid)
        regions[rid] = {"region_id": rid}
        groups.update(graph.metadata["facility_segments"])
        ramp_states.update({"R{}:{}".format(rid, key): value
                            for key, value in graph.ramp_states.items()})
    for graph, _, _, _ in topologies.values():
        for edge in graph.edges.values():
            if edge.target not in nodes:
                continue
            edges[edge.edge_id] = edge
            if edge.kind == "BOUNDARY":
                transitions[edge.edge_id] = graph.metadata["boundary_transitions"][edge.edge_id]
    guidance_layers = {}
    for network in networks.values():
        layer_rows = network.get("layers") or [
            {"layer_id": row["layer_id"], "height": row["position"][2]}
            for row in network["nodes"] if row.get("layer_id") is not None
        ]
        for row in layer_rows:
            height, layer_id = float(row["height"]), int(row["layer_id"])
            if guidance_layers.setdefault(height, layer_id) != layer_id:
                raise ValueError("inconsistent database layer IDs at height {}".format(height))
    return PartitionGraph(nodes, edges, regions,
                          {"database_adapter": "center-dt-test-v1",
                           "boundary_transitions": transitions,
                           "ramp_exit_attachments": ramp_exit_attachments,
                           "facility_segments": groups,
                           "guidance_layers": sorted(guidance_layers.items())},
                          int(version), ramp_states)


def overlay_local_region(global_graph, local_graph, region_id, node_external_ids):
    """将当前尝试的本地有效路网覆盖进全局图。

    输入
        global_graph：覆盖参与区域的全局路网。
        local_graph：当前区域有效图。
        region_id：当前区域编号。
        node_external_ids：实际数据库节点的索引。
    输出
        更新后的全局图。

    """
    obsolete = [
        edge_id
        for edge_id, edge in global_graph.edges.items()
        if int(edge.region_id) == region_id
    ]
    transitions = global_graph.metadata.setdefault("boundary_transitions", {})
    groups = global_graph.metadata.setdefault("facility_segments", {})
    fragments = global_graph.metadata.setdefault("ramp_fragments", {})
    for edge_id in obsolete:
        del global_graph.edges[edge_id]
        transitions.pop(edge_id, None)
        groups.pop(edge_id, None)
        fragments.pop(edge_id, None)
    groups.update(local_graph.metadata.get("facility_segments", {}))
    fragments.update(local_graph.metadata.get("ramp_fragments", {}))
    global_graph.ramp_states.update({
        f"R{region_id}:{ramp_id}": enabled
        for ramp_id, enabled in local_graph.ramp_states.items()
    })
    global_graph.nodes.update((name, node) for name, node in local_graph.nodes.items()
                              if node.region_id == region_id)
    for edge in local_graph.edges.values():
        if edge.target not in global_graph.nodes:
            continue
        global_graph.edges[edge.edge_id] = edge
        if edge.kind == "BOUNDARY":
            transitions[edge.edge_id] = local_graph.metadata["boundary_transitions"][edge.edge_id]
    # Native PartitionMaps reads numeric ramp IDs. Apply the regional state
    # keys here, where identical ramp IDs in different regions are distinct.
    closed_ramps = [
        edge.edge_id for edge in global_graph.edges.values()
        if edge.ramp_id is not None
        and not global_graph.ramp_states.get(f"R{edge.region_id}:{edge.ramp_id}", True)
    ]
    for edge_id in closed_ramps:
        del global_graph.edges[edge_id]
        transitions.pop(edge_id, None)
    return global_graph


def graph_to_dict(graph):
    """把内部路网打包成可以放入 JSON 请求的结构。

    输入
        graph：内部路网对象。
    输出
        序列化路网字典。
    """
    return {
        "version": graph.version,
        "regions": graph.regions,
        "nodes": [asdict(node) for node in graph.nodes.values()],
        "edges": [asdict(edge) for edge in graph.edges.values()],
        "metadata": graph.metadata,
        "ramp_states": graph.ramp_states,
    }


def graph_from_dict(value):
    """从请求中的序列化路网恢复节点、边与元数据。

    输入
        value：序列化路网字典。
    输出
        PartitionGraph。
    """
    nodes = {row["node_id"]: RoadNode(**row) for row in value["nodes"]}
    edges = {}
    for raw in value["edges"]:
        row = dict(raw)
        for name in ("points", "offsets_start", "offsets_end"):
            row[name] = tuple(tuple(float(v) for v in point) for point in row.get(name, ()))
        edges[row["edge_id"]] = RoadEdge(**row)
    return PartitionGraph(nodes, edges,
                          {int(k): v for k, v in value["regions"].items()},
                          dict(value.get("metadata") or {}), int(value["version"]),
                          dict(value.get("ramp_states") or {}))


def guidance_transitions(graph):
    """按端点的区域和最近高度层识别可加权的有向边。

    输入
        graph：内部路网对象。
    输出
        边 ID 到源、目标单元的映射。

    原有说明
        Map directed edges whose endpoints belong to different guidance cells.
    """
    layers = sorted(tuple(row) for row in graph.metadata.get("guidance_layers", ()))
    if not layers:
        # Older serialized database graphs retain layer IDs on their boundary records.
        boundaries = graph.metadata.get("boundary_transitions", {})
        layers = sorted({
            (graph.nodes[node_id].position[2], int(item[layer_key]))
            for edge_id, item in boundaries.items() if edge_id in graph.edges
            for node_id, layer_key in (
                (graph.edges[edge_id].source, "source_layer"),
                (graph.edges[edge_id].target, "target_layer"),
            )
        })
    if not layers:
        layers = [(height, index) for index, height in enumerate(
            sorted({node.position[2] for node in graph.nodes.values()}), start=1)]
    cells = {
        node_id: (int(node.region_id), min(
            layers, key=lambda row: abs(float(row[0]) - node.position[2]))[1])
        for node_id, node in graph.nodes.items()
    }
    groups = graph.metadata.get("facility_segments", {})
    continuations = {edge_id for group in groups.values() for edge_id in group[1:]}
    transitions = {}
    for edge_id, edge in graph.edges.items():
        if edge_id in continuations:
            continue
        group = groups.get(edge_id)
        last = graph.edges.get(group[-1], edge) if group else edge
        if cells[edge.source] != cells[last.target] and (
            edge.ramp_id is None or graph.ramp_states.get(
                f"R{edge.region_id}:{edge.ramp_id}",
                graph.ramp_states.get(edge.ramp_id, True))
        ):
            transitions[edge_id] = (cells[edge.source], cells[last.target])
    return transitions


def guidance_penalties(graph, transfers, weight_seconds=15.0):
    """对已启用源单元按导引比例计算边的附加寻路代价。

    输入
        graph：内部路网对象。
        transfers：按源和目标区域层定义的导引比例。
        weight_seconds：导引附加代价的权重，单位秒。
    输出
        边 ID 到惩罚秒数的映射。
    """
    if weight_seconds <= 0:
        return {}
    policy = {
        ((int(row["source_region_id"]), int(row["source_layer"])),
         (int(row["target_region_id"]), int(row["target_layer"]))): float(row["proportion"])
        for row in transfers
    }
    guided_sources = {source for source, _ in policy}
    penalties = {}
    for edge_id, (source, target) in guidance_transitions(graph).items():
        if source in guided_sources:
            probability = policy.get((source, target), 0.0)
            if probability < 1.0:
                penalties[edge_id] = -float(weight_seconds) * math.log(max(probability, 1e-6))
    return penalties
