#!/bin/sh
set -eu

data_dir="${REGION_DATA_DIR:-/region_data/current}"
if [ ! -f "$data_dir/region_info.csv" ]; then
    echo "Missing regional data: $data_dir/region_info.csv" >&2
    exit 1
fi
csv_region_id="$(awk -F, 'NR==2 {gsub(/\r/,"",$1); print $1}' "$data_dir/region_info.csv")"
if [ "$csv_region_id" != "$REGION_ID" ]; then
    echo "Regional data mismatch: container=$REGION_ID csv=$csv_region_id" >&2
    exit 1
fi
existing="$(psql -h 127.0.0.1 -U "$POSTGRES_USER" -d "$POSTGRES_DB" -Atc 'SELECT COUNT(*) FROM node_info')"
if [ "$existing" -gt 0 ]; then
    echo "Region $REGION_ID database already contains topology data; import skipped."
    exit 0
fi
echo "Importing region $REGION_ID data from $data_dir..."
psql -h 127.0.0.1 -U "$POSTGRES_USER" -d "$POSTGRES_DB" -v ON_ERROR_STOP=1 <<SQL
BEGIN;
\copy region_info (region_id, bandwidth, computing_resource, load, neighbourhood, region_range) FROM '$data_dir/region_info.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy topology_version (region_id, version_id, valid_from, valid_to, reason) FROM '$data_dir/topology_version.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy layer_info (region_id, version_id, layer_id, angle, height, pipe_number) FROM '$data_dir/layer_info.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy node_info (region_id, version_id, node_id, position, region_ids, layer_id, node_type, boundary_type, funnel_meta) FROM '$data_dir/node_info.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy pipe_info (region_id, version_id, pipe_id, main_pipe_id, main_pipe_pair_id, layer_id, type, angle, length, lane_number, pipe_width, lane_width, start_node_id, end_node_id, geometry_type, pipe_path) FROM '$data_dir/pipe_info.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy ramp_info (region_id, version_id, ramp_id, type, length, ramp_width, lane_number, lane_width, start_node_id, end_node_id, ramp_path, end_region_id, is_cross_region, is_curved_avoidance, source_ramp_id) FROM '$data_dir/ramp_info.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy lane_info (region_id, version_id, lane_id, layer_id, pipe_id, length, start_pt, end_pt, lane_path) FROM '$data_dir/lane_info.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy pipe_status (time, region_id, version_id, pipe_id, is_open, d_safe, speed_limit, max_capacity) FROM '$data_dir/pipe_status.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy ramp_status (time, region_id, version_id, ramp_id, is_open) FROM '$data_dir/ramp_status.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy obstacle_info (region_id, version_id, obstacle_id, name, region_ids, center_pos, half_extents, height, clearance, fade_top, yaw_deg, bypass_sign, affected_layers, model_name, model_sha256) FROM '$data_dir/obstacle_info.csv' WITH (FORMAT csv, HEADER true, NULL '')
COMMIT;
SQL
