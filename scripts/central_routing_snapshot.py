"""Read the center DT road network for the global routing graph."""
from datetime import datetime
import os


def load_central_networks(region_ids, snapshot_time: datetime):
    """Load facility lengths and endpoints for routing, without motion samples."""
    import psycopg
    from psycopg.rows import dict_row

    dsn = os.environ.get(
        "CENTRAL_DB_DSN",
        "host=127.0.0.1 port=15430 dbname=airspace user=postgres password=postgres",
    )
    region_ids = tuple(region_ids)
    networks = {}
    with psycopg.connect(dsn, row_factory=dict_row, connect_timeout=10) as conn:
        conn.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
        versions = conn.execute(
            """
            SELECT DISTINCT ON (region_id) region_id, version_id
            FROM topology_version
            WHERE region_id = ANY(%s) AND valid_from <= %s
              AND (valid_to IS NULL OR valid_to > %s)
            ORDER BY region_id, valid_from DESC, version_id DESC
            """,
            (list(region_ids), snapshot_time, snapshot_time),
        ).fetchall()
        missing = set(region_ids) - {row["region_id"] for row in versions}
        if missing:
            raise ValueError(f"No active central topology for regions {sorted(missing)}")
        for row in versions:
            region_id, version = row["region_id"], row["version_id"]
            network = {"_topology_version": version}
            for key, table, id_column in (
                ("nodes", "node_info", "node_id"),
                ("layers", "layer_info", "layer_id"),
            ):
                network[key] = conn.execute(
                    f"SELECT * FROM {table} WHERE region_id=%s AND version_id=%s ORDER BY {id_column}",
                    (region_id, version),
                ).fetchall()
            network["lanes"] = conn.execute(
                """
                SELECT lane_id, pipe_id, layer_id, length, start_pt, end_pt
                FROM lane_info WHERE region_id=%s AND version_id=%s ORDER BY lane_id
                """,
                (region_id, version),
            ).fetchall()
            network["pipes"] = conn.execute(
                """
                SELECT p.pipe_id, p.start_node_id, p.end_node_id, p.layer_id,
                       p.length, p.lane_number, COALESCE(s.is_open, TRUE) AS is_open,
                       COALESCE(s.speed_limit, 15.0) AS speed_limit
                FROM pipe_info p
                LEFT JOIN LATERAL (
                    SELECT is_open, speed_limit FROM pipe_status s
                    WHERE (s.region_id, s.version_id, s.pipe_id) =
                          (p.region_id, p.version_id, p.pipe_id) AND s.time <= %s
                    ORDER BY s.time DESC LIMIT 1
                ) s ON TRUE
                WHERE p.region_id=%s AND p.version_id=%s ORDER BY p.pipe_id
                """,
                (snapshot_time, region_id, version),
            ).fetchall()
            network["ramps"] = conn.execute(
                """
                SELECT r.ramp_id, r.start_node_id, r.end_node_id, r.end_region_id,
                       r.length, r.lane_number, COALESCE(s.is_open, TRUE) AS is_open,
                       r.ramp_path[1:3] ||
                         r.ramp_path[(cardinality(r.ramp_path) - 2):cardinality(r.ramp_path)]
                         AS ramp_path
                FROM ramp_info r
                LEFT JOIN LATERAL (
                    SELECT is_open FROM ramp_status s
                    WHERE (s.region_id, s.version_id, s.ramp_id) =
                          (r.region_id, r.version_id, r.ramp_id) AND s.time <= %s
                    ORDER BY s.time DESC LIMIT 1
                ) s ON TRUE
                WHERE r.region_id=%s AND r.version_id=%s ORDER BY r.ramp_id
                """,
                (snapshot_time, region_id, version),
            ).fetchall()
            networks[region_id] = network
    return networks
