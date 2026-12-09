extends CharacterBody3D

@export var max_linear_speed: float = 3.0
@export var max_angular_speed: float = 3.5
@export var wheel_radius: float = 0.09
@export var track_width: float = 0.48

var cmd_linear: float = 0.0
var cmd_angular: float = 0.0
var _ros_bus: Node = null

@onready var wheel_fl: MeshInstance3D = $WheelFL
@onready var wheel_fr: MeshInstance3D = $WheelFR
@onready var wheel_rl: MeshInstance3D = $WheelRL
@onready var wheel_rr: MeshInstance3D = $WheelRR
@onready var lidar: Node3D = $Lidar2D

func _ready() -> void:
	_ros_bus = get_node_or_null("/root/Main/RosBus")
	if _ros_bus and _ros_bus.has_method("subscribe"):
		_ros_bus.subscribe("/cmd_vel", _on_cmd_vel)

func _on_cmd_vel(msg: Dictionary) -> void:
	cmd_linear = clampf(float(msg.get("linear_x", 0.0)), -max_linear_speed, max_linear_speed)
	cmd_angular = clampf(float(msg.get("angular_z", 0.0)), -max_angular_speed, max_angular_speed)
	if absf(cmd_linear) < 0.01:
		cmd_linear = 0.0
	if absf(cmd_angular) < 0.01:
		cmd_angular = 0.0

func _physics_process(delta: float) -> void:
	if not is_on_floor():
		velocity.y -= 9.8 * delta
	else:
		velocity.y = 0.0

	if cmd_linear == 0.0 and cmd_angular == 0.0:
		velocity.x = 0.0
		velocity.z = 0.0
		if not is_on_floor():
			move_and_slide()
	else:
		rotate_y(cmd_angular * delta)
		var forward := -global_transform.basis.z
		velocity.x = forward.x * cmd_linear
		velocity.z = forward.z * cmd_linear
		move_and_slide()

		var v_left := cmd_linear - (cmd_angular * track_width * 0.5)
		var v_right := cmd_linear + (cmd_angular * track_width * 0.5)
		var rot_left := (v_left / wheel_radius) * delta
		var rot_right := (v_right / wheel_radius) * delta

		wheel_fl.rotate_x(-rot_left)
		wheel_rl.rotate_x(-rot_left)
		wheel_fr.rotate_x(-rot_right)
		wheel_rr.rotate_x(-rot_right)

	if _ros_bus and _ros_bus.has_method("publish"):
		_ros_bus.publish("/odom", {
			"position": global_position,
			"yaw": rotation.y,
			"linear_x": cmd_linear,
			"angular_z": cmd_angular
		})

func get_lidar_sectors() -> Dictionary:
	if lidar and lidar.has_method("get_sector_min_distances"):
		return lidar.get_sector_min_distances()
	return {"front_dist": 10.0, "left_dist": 10.0, "right_dist": 10.0}
