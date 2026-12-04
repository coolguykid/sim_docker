-- PostgreSQL 15/16. Column order and defaults follow the project schema reference.
BEGIN;

CREATE OR REPLACE FUNCTION is_valid_point3(p REAL[]) RETURNS BOOLEAN
LANGUAGE SQL IMMUTABLE PARALLEL SAFE AS $$
    SELECT CASE
        WHEN array_ndims(p) = 1 AND array_lower(p, 1) = 1 AND cardinality(p) = 3
        THEN NOT EXISTS (
            SELECT 1 FROM unnest(p) AS a(x)
            WHERE x IS NULL OR NOT (x > '-Infinity'::real AND x < 'Infinity'::real)
        )
        ELSE FALSE
    END;
$$;

CREATE OR REPLACE FUNCTION is_valid_path3d(p REAL[]) RETURNS BOOLEAN
LANGUAGE SQL IMMUTABLE PARALLEL SAFE AS $$
    SELECT CASE
        WHEN array_ndims(p) = 1 AND array_lower(p, 1) = 1
             AND cardinality(p) >= 6 AND cardinality(p) % 3 = 0
        THEN NOT EXISTS (
            SELECT 1 FROM unnest(p) AS a(x)
            WHERE x IS NULL OR NOT (x > '-Infinity'::real AND x < 'Infinity'::real)
        )
        ELSE FALSE
    END;
$$;

CREATE TABLE region_info (
    region_id INTEGER NOT NULL PRIMARY KEY,
    bandwidth REAL NOT NULL DEFAULT 0,
    computing_resource REAL NOT NULL DEFAULT 0,
    load REAL NOT NULL DEFAULT 0,
    neighbourhood INTEGER[] NOT NULL DEFAULT ARRAY[0]::INTEGER[],
    region_range REAL[] NOT NULL CHECK (cardinality(region_range) = 4)
);

CREATE TABLE topology_version (
    region_id INTEGER NOT NULL REFERENCES region_info (region_id),
    version_id BIGINT NOT NULL,
    valid_from TIMESTAMPTZ NOT NULL,
    valid_to TIMESTAMPTZ,
    reason TEXT,
    PRIMARY KEY (region_id, version_id),
    CONSTRAINT ck_topology_version_dates CHECK (valid_to IS NULL OR valid_to > valid_from)
);
CREATE UNIQUE INDEX uq_topology_version_current ON topology_version (region_id) WHERE valid_to IS NULL;

CREATE TABLE layer_info (
    region_id INTEGER NOT NULL,
    version_id BIGINT NOT NULL,
    layer_id INTEGER NOT NULL,
    angle REAL NOT NULL,
    height REAL NOT NULL,
    pipe_number INTEGER NOT NULL CHECK (pipe_number >= 0),
    PRIMARY KEY (region_id, version_id, layer_id),
    FOREIGN KEY (region_id, version_id) REFERENCES topology_version (region_id, version_id)
);

CREATE TABLE node_info (
    region_id INTEGER NOT NULL,
    version_id BIGINT NOT NULL,
    node_id BIGINT NOT NULL,
    position REAL[] NOT NULL CHECK (is_valid_point3(position)),
    region_ids INTEGER[] NOT NULL CHECK (cardinality(region_ids) >= 1),
    layer_id INTEGER,
    node_type SMALLINT NOT NULL DEFAULT 0 CHECK (node_type IN (0, 1, 2, 3)),
    boundary_type SMALLINT NOT NULL DEFAULT 0 CHECK (boundary_type IN (0, 1, 2)),
    funnel_meta JSONB DEFAULT NULL,
    PRIMARY KEY (region_id, version_id, node_id),
    FOREIGN KEY (region_id, version_id) REFERENCES topology_version (region_id, version_id)
);

CREATE TABLE pipe_info (
    region_id INTEGER NOT NULL,
    version_id BIGINT NOT NULL,
    pipe_id INTEGER NOT NULL,
    main_pipe_id BIGINT NOT NULL,
    main_pipe_pair_id BIGINT NOT NULL,
    layer_id INTEGER NOT NULL,
    type SMALLINT NOT NULL DEFAULT 0 CHECK (type IN (0, 1)),
    angle REAL NOT NULL,
    length REAL NOT NULL CHECK (length > 0),
    lane_number INTEGER NOT NULL DEFAULT 5 CHECK (lane_number > 0),
    pipe_width REAL NOT NULL DEFAULT 30 CHECK (pipe_width > 0),
    lane_width REAL NOT NULL DEFAULT 6 CHECK (lane_width > 0),
    start_node_id BIGINT NOT NULL,
    end_node_id BIGINT NOT NULL,
    geometry_type SMALLINT NOT NULL DEFAULT 0 CONSTRAINT ck_pipe_geometry_type CHECK (geometry_type IN (0, 1)),
    pipe_path REAL[] DEFAULT NULL,
    PRIMARY KEY (region_id, version_id, pipe_id),
    FOREIGN KEY (region_id, version_id, layer_id) REFERENCES layer_info (region_id, version_id, layer_id),
    FOREIGN KEY (region_id, version_id, start_node_id) REFERENCES node_info (region_id, version_id, node_id),
    FOREIGN KEY (region_id, version_id, end_node_id) REFERENCES node_info (region_id, version_id, node_id),
    CHECK (start_node_id <> end_node_id),
    CONSTRAINT ck_pipe_geometry_path CHECK (
        (geometry_type = 0 AND pipe_path IS NULL) OR (geometry_type = 1 AND is_valid_path3d(pipe_path))
    )
);

CREATE TABLE ramp_info (
    region_id INTEGER NOT NULL,
    version_id BIGINT NOT NULL,
    ramp_id INTEGER NOT NULL,
    type SMALLINT NOT NULL CHECK (type IN (0, 1, 2)),
    length REAL NOT NULL CHECK (length > 0),
    ramp_width REAL,
    lane_number INTEGER NOT NULL DEFAULT 1 CHECK (lane_number > 0),
    lane_width REAL NOT NULL DEFAULT 5 CHECK (lane_width > 0),
    start_node_id BIGINT NOT NULL,
    end_node_id BIGINT NOT NULL,
    ramp_path REAL[] NOT NULL CONSTRAINT ck_ramp_geometry_path CHECK (is_valid_path3d(ramp_path)),
    end_region_id INTEGER NOT NULL,
    is_cross_region BOOLEAN NOT NULL DEFAULT FALSE,
    is_curved_avoidance BOOLEAN NOT NULL DEFAULT FALSE,
    source_ramp_id INTEGER DEFAULT NULL,
    PRIMARY KEY (region_id, version_id, ramp_id),
    FOREIGN KEY (region_id, version_id) REFERENCES topology_version (region_id, version_id),
    FOREIGN KEY (region_id, version_id, start_node_id) REFERENCES node_info (region_id, version_id, node_id),
    CHECK (start_node_id <> end_node_id),
    CONSTRAINT ck_ramp_cross_region CHECK (is_cross_region = (end_region_id <> region_id))
);
CREATE INDEX ix_ramp_info_end_node ON ramp_info (end_region_id, version_id, end_node_id);

CREATE TABLE lane_info (
    region_id INTEGER NOT NULL,
    version_id BIGINT NOT NULL,
    lane_id INTEGER NOT NULL,
    layer_id INTEGER NOT NULL,
    pipe_id INTEGER NOT NULL,
    length REAL NOT NULL CHECK (length > 0),
    start_pt REAL[] NOT NULL CHECK (is_valid_point3(start_pt)),
    end_pt REAL[] NOT NULL CHECK (is_valid_point3(end_pt)),
    lane_path REAL[] DEFAULT NULL,
    PRIMARY KEY (region_id, version_id, lane_id),
    FOREIGN KEY (region_id, version_id, layer_id) REFERENCES layer_info (region_id, version_id, layer_id),
    FOREIGN KEY (region_id, version_id, pipe_id) REFERENCES pipe_info (region_id, version_id, pipe_id),
    CONSTRAINT ck_lane_geometry_path CHECK (lane_path IS NULL OR is_valid_path3d(lane_path))
);

CREATE TABLE pipe_status (
    time TIMESTAMPTZ NOT NULL,
    region_id INTEGER NOT NULL,
    version_id BIGINT NOT NULL,
    pipe_id INTEGER NOT NULL,
    is_open BOOLEAN NOT NULL DEFAULT TRUE,
    d_safe REAL NOT NULL DEFAULT 20,
    speed_limit REAL NOT NULL DEFAULT 15,
    max_capacity INTEGER NOT NULL DEFAULT 50,
    PRIMARY KEY (time, region_id, version_id, pipe_id),
    FOREIGN KEY (region_id, version_id, pipe_id) REFERENCES pipe_info (region_id, version_id, pipe_id)
);

CREATE TABLE ramp_status (
    time TIMESTAMPTZ NOT NULL,
    region_id INTEGER NOT NULL,
    version_id BIGINT NOT NULL,
    ramp_id INTEGER NOT NULL,
    is_open BOOLEAN NOT NULL DEFAULT TRUE,
    PRIMARY KEY (time, region_id, version_id, ramp_id),
    FOREIGN KEY (region_id, version_id, ramp_id) REFERENCES ramp_info (region_id, version_id, ramp_id)
);

CREATE TABLE pipe_flow (
    time TIMESTAMPTZ NOT NULL,
    region_id INTEGER NOT NULL,
    version_id BIGINT NOT NULL,
    pipe_id INTEGER NOT NULL,
    uav_number INTEGER NOT NULL DEFAULT 0,
    flow REAL NOT NULL DEFAULT 0,
    density REAL NOT NULL DEFAULT 0,
    average_speed REAL NOT NULL DEFAULT 0,
    PRIMARY KEY (time, region_id, version_id, pipe_id),
    FOREIGN KEY (region_id, version_id, pipe_id) REFERENCES pipe_info (region_id, version_id, pipe_id)
);

CREATE TABLE ramp_flow (
    time TIMESTAMPTZ NOT NULL,
    region_id INTEGER NOT NULL,
    version_id BIGINT NOT NULL,
    ramp_id INTEGER NOT NULL,
    uav_number INTEGER NOT NULL DEFAULT 0,
    flow REAL NOT NULL DEFAULT 0,
    density REAL NOT NULL DEFAULT 0,
    average_speed REAL NOT NULL DEFAULT 0,
    PRIMARY KEY (time, region_id, version_id, ramp_id),
    FOREIGN KEY (region_id, version_id, ramp_id) REFERENCES ramp_info (region_id, version_id, ramp_id)
);

CREATE TABLE lane_flow (
    time TIMESTAMPTZ NOT NULL,
    region_id INTEGER NOT NULL,
    version_id BIGINT NOT NULL,
    lane_id INTEGER NOT NULL,
    pipe_id INTEGER NOT NULL,
    uav_number INTEGER NOT NULL DEFAULT 0,
    flow REAL NOT NULL DEFAULT 0,
    density REAL NOT NULL DEFAULT 0,
    average_speed REAL NOT NULL DEFAULT 0,
    PRIMARY KEY (time, region_id, version_id, lane_id),
    FOREIGN KEY (region_id, version_id, lane_id) REFERENCES lane_info (region_id, version_id, lane_id),
    FOREIGN KEY (region_id, version_id, pipe_id) REFERENCES pipe_info (region_id, version_id, pipe_id)
);

CREATE TABLE uav_info (
    uav_id INTEGER NOT NULL PRIMARY KEY,
    source REAL[] NOT NULL CHECK (is_valid_point3(source)),
    destination REAL[] NOT NULL CHECK (is_valid_point3(destination))
);

CREATE TABLE uav_data (
    time TIMESTAMPTZ NOT NULL,
    uav_id INTEGER NOT NULL REFERENCES uav_info (uav_id),
    region_id INTEGER NOT NULL,
    version_id BIGINT NOT NULL,
    layer_id INTEGER,
    edge_type SMALLINT NOT NULL,
    pipe_id INTEGER,
    lane_id INTEGER,
    ramp_id INTEGER,
    node_id BIGINT,
    distance_on_edge REAL,
    speed REAL,
    acceleration REAL,
    position REAL[] NOT NULL CHECK (is_valid_point3(position)),
    status SMALLINT NOT NULL DEFAULT 0,
    PRIMARY KEY (time, uav_id),
    FOREIGN KEY (region_id, version_id) REFERENCES topology_version (region_id, version_id),
    FOREIGN KEY (region_id, version_id, pipe_id) REFERENCES pipe_info (region_id, version_id, pipe_id),
    FOREIGN KEY (region_id, version_id, lane_id) REFERENCES lane_info (region_id, version_id, lane_id),
    FOREIGN KEY (region_id, version_id, ramp_id) REFERENCES ramp_info (region_id, version_id, ramp_id),
    FOREIGN KEY (region_id, version_id, node_id) REFERENCES node_info (region_id, version_id, node_id),
    CHECK (
        (edge_type = 0 AND pipe_id IS NOT NULL AND ramp_id IS NULL AND node_id IS NULL) OR
        (edge_type = 1 AND pipe_id IS NULL AND lane_id IS NULL AND ramp_id IS NOT NULL AND node_id IS NULL) OR
        (edge_type = 2 AND pipe_id IS NULL AND lane_id IS NULL AND ramp_id IS NULL AND node_id IS NOT NULL)
    )
);

CREATE TABLE flow_prediction (
    region_id INTEGER NOT NULL PRIMARY KEY REFERENCES region_info (region_id),
    result REAL[] NOT NULL
);

CREATE TABLE flow_guidance (
    region_id INTEGER NOT NULL PRIMARY KEY REFERENCES region_info (region_id),
    result REAL[] NOT NULL
);

CREATE OR REPLACE FUNCTION ramp_info_set_end_region() RETURNS TRIGGER
LANGUAGE plpgsql AS $$
BEGIN
    NEW.end_region_id := COALESCE(NEW.end_region_id, NEW.region_id);
    NEW.is_cross_region := (NEW.end_region_id <> NEW.region_id);
    RETURN NEW;
END;
$$;

DROP TRIGGER IF EXISTS ramp_info_set_end_region ON ramp_info;
CREATE TRIGGER ramp_info_set_end_region
BEFORE INSERT OR UPDATE ON ramp_info
FOR EACH ROW EXECUTE FUNCTION ramp_info_set_end_region();

CREATE TABLE obstacle_info (
    region_id INTEGER NOT NULL,
    version_id BIGINT NOT NULL,
    obstacle_id INTEGER NOT NULL,
    name TEXT NOT NULL CHECK (btrim(name) <> ''),
    region_ids INTEGER[] NOT NULL CHECK (
        CASE WHEN array_ndims(region_ids) = 1 AND array_lower(region_ids, 1) = 1
                  AND cardinality(region_ids) > 0
             THEN array_position(region_ids, NULL) IS NULL AND region_id = ANY (region_ids)
             ELSE FALSE END
    ),
    center_pos REAL[] NOT NULL CHECK (is_valid_point3(center_pos) AND center_pos[3] = 0),
    half_extents REAL[] NOT NULL CHECK (
        CASE WHEN array_ndims(half_extents) = 1 AND array_lower(half_extents, 1) = 1
                  AND cardinality(half_extents) = 2
             THEN half_extents[1] IS NOT NULL AND half_extents[2] IS NOT NULL
                  AND half_extents[1] > 0 AND half_extents[1] < 'Infinity'::real
                  AND half_extents[2] > 0 AND half_extents[2] < 'Infinity'::real
             ELSE FALSE END
    ),
    height REAL NOT NULL CHECK (height > 0 AND height < 'Infinity'::real),
    clearance REAL NOT NULL CHECK (clearance >= 0 AND clearance < 'Infinity'::real),
    fade_top REAL NOT NULL CHECK (fade_top >= height AND fade_top < 'Infinity'::real),
    yaw_deg REAL NOT NULL CHECK (yaw_deg >= 0 AND yaw_deg < 360),
    bypass_sign SMALLINT NOT NULL CHECK (bypass_sign IN (-1, 1)),
    affected_layers INTEGER[] NOT NULL CHECK (
        CASE WHEN array_ndims(affected_layers) = 1 AND array_lower(affected_layers, 1) = 1
                  AND cardinality(affected_layers) > 0
             THEN array_position(affected_layers, NULL) IS NULL
                  AND affected_layers <@ ARRAY[1, 2, 3, 4, 5, 6]
             ELSE FALSE END
    ),
    model_name TEXT NOT NULL CHECK (btrim(model_name) <> ''),
    model_sha256 TEXT NOT NULL CHECK (model_sha256 ~ '^[0-9a-f]{64}$'),
    PRIMARY KEY (region_id, version_id, obstacle_id),
    FOREIGN KEY (region_id, version_id) REFERENCES topology_version (region_id, version_id)
);

COMMIT;
