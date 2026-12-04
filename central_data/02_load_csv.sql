\set ON_ERROR_STOP on
BEGIN;
\copy region_info (region_id, bandwidth, computing_resource, load, neighbourhood, region_range) FROM '/central_data/region_info.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy topology_version (region_id, version_id, valid_from, valid_to, reason) FROM '/central_data/topology_version.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy layer_info (region_id, version_id, layer_id, angle, height, pipe_number) FROM '/central_data/layer_info.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy node_info (region_id, version_id, node_id, position, region_ids, layer_id, node_type, boundary_type, funnel_meta) FROM '/central_data/node_info.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy pipe_info (region_id, version_id, pipe_id, main_pipe_id, main_pipe_pair_id, layer_id, type, angle, length, lane_number, pipe_width, lane_width, start_node_id, end_node_id, geometry_type, pipe_path) FROM '/central_data/pipe_info.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy ramp_info (region_id, version_id, ramp_id, type, length, ramp_width, lane_number, lane_width, start_node_id, end_node_id, ramp_path, end_region_id, is_cross_region, is_curved_avoidance, source_ramp_id) FROM '/central_data/ramp_info.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy lane_info (region_id, version_id, lane_id, layer_id, pipe_id, length, start_pt, end_pt, lane_path) FROM '/central_data/lane_info.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy pipe_status (time, region_id, version_id, pipe_id, is_open, d_safe, speed_limit, max_capacity) FROM '/central_data/pipe_status.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy ramp_status (time, region_id, version_id, ramp_id, is_open) FROM '/central_data/ramp_status.csv' WITH (FORMAT csv, HEADER true, NULL '')
\copy obstacle_info (region_id, version_id, obstacle_id, name, region_ids, center_pos, half_extents, height, clearance, fade_top, yaw_deg, bypass_sign, affected_layers, model_name, model_sha256) FROM '/central_data/obstacle_info.csv' WITH (FORMAT csv, HEADER true, NULL '')
COMMIT;
