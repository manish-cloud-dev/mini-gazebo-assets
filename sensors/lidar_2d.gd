extends Node3D

@export var ray_count: int = 120
@export var fov_degrees: float = 240.0
@export var min_range: float = 0.25
@export var max_range: float = 8.0
@export var scan_hz: float = 10.0
@export var draw_rays: bool = true

var _timer: float = 0.0
var _ros_bus: Node = null
var _mesh_instance: MeshInstance3D
var _immediate_mesh: ImmediateMesh
var _laser_mat: StandardMaterial3D

var latest_ranges: PackedFloat32Array = PackedFloat32Array()

func _ready() -> void:
	_ros_bus = get_node_or_null("/root/Main/RosBus")
	latest_ranges.resize(ray_count)
	latest_ranges.fill(max_range)

	_immediate_mesh = ImmediateMesh.new()
	_laser_mat = StandardMaterial3D.new()
	_laser_mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	_laser_mat.albedo_color = Color(1.0, 0.15, 0.15, 0.85)

	_mesh_instance = MeshInstance3D.new()
	_mesh_instance.mesh = _immediate_mesh
	_mesh_instance.material_override = _laser_mat
	_mesh_instance.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(_mesh_instance)

func _physics_process(delta: float) -> void:
	_timer += delta
	var interval := 1.0 / max(scan_hz, 1.0)
	if _timer >= interval:
		_timer -= interval
		_perform_scan()

func _perform_scan() -> void:
	var space_state := get_world_3d().direct_space_state
	var origin := global_position
	var half_fov := deg_to_rad(fov_degrees * 0.5)
	var angle_step := deg_to_rad(fov_degrees) / float(max(ray_count - 1, 1))

	if draw_rays:
		_immediate_mesh.clear_surfaces()
		_immediate_mesh.surface_begin(Mesh.PRIMITIVE_LINES)

	var query := PhysicsRayQueryParameters3D.new()
	query.from = origin
	# Exclude parent robot body so LiDAR doesn't hit its own chassis
	if get_parent() is CollisionObject3D:
		query.exclude = [get_parent().get_rid()]

	for i in range(ray_count):
		var local_angle := -half_fov + i * angle_step
		# Forward in Godot is -Z
		var local_dir := Vector3(sin(local_angle), 0.0, -cos(local_angle))
		var world_dir := (global_transform.basis * local_dir).normalized()
		var target_world := origin + world_dir * max_range

		query.to = target_world
		var result := space_state.intersect_ray(query)

		var hit_dist := max_range
		var local_hit := local_dir * max_range

		if not result.is_empty():
			hit_dist = origin.distance_to(result["position"])
			if hit_dist < min_range:
				hit_dist = max_range
			else:
				local_hit = to_local(result["position"])

		latest_ranges[i] = hit_dist

		if draw_rays and (i % 2 == 0):
			_immediate_mesh.surface_add_vertex(Vector3.ZERO)
			_immediate_mesh.surface_add_vertex(local_hit)

	if draw_rays:
		_immediate_mesh.surface_end()

	if _ros_bus and _ros_bus.has_method("publish"):
		_ros_bus.publish("/scan", {
			"angle_min": -half_fov,
			"angle_max": half_fov,
			"angle_increment": angle_step,
			"range_min": min_range,
			"range_max": max_range,
			"ranges": latest_ranges
		})

func get_sector_min_distances() -> Dictionary:
	if latest_ranges.is_empty():
		return {"front_dist": max_range, "left_dist": max_range, "right_dist": max_range}

	var third := ray_count / 3
	var left_min := max_range
	var front_min := max_range
	var right_min := max_range

	for i in range(ray_count):
		var d := latest_ranges[i]
		if i < third:
			left_min = min(left_min, d)
		elif i < third * 2:
			front_min = min(front_min, d)
		else:
			right_min = min(right_min, d)

	return {
		"front_dist": front_min,
		"left_dist": left_min,
		"right_dist": right_min
	}
