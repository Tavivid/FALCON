from launch import LaunchDescription
from launch_ros.actions import Node


def vehicle_node(vehicle_id, x, y, velocity, heading, success, latency_ms):
    return Node(
        package="pointcloud_sharing_ros2",
        executable="vehicle_publisher_ros2",
        name=f"{vehicle_id}_publisher",
        output="screen",
        parameters=[{
            "vehicle_id": vehicle_id,
            "x": x,
            "y": y,
            "velocity": velocity,
            "heading": heading,
            "send_success_rate": success,
            "latency_ms": latency_ms,
        }],
    )


def generate_launch_description():
    vehicles = ["vehicle_A", "vehicle_B", "vehicle_C", "vehicle_D"]

    return LaunchDescription([
        Node(
            package="pointcloud_sharing_ros2",
            executable="coordinator_broker_ros2",
            name="coordinator_broker",
            output="screen",
            parameters=[{"vehicle_ids": vehicles}],
        ),
        vehicle_node("vehicle_A", 2.0, 3.0, 6.0, 0.15, 0.93, 8.0),
        vehicle_node("vehicle_B", 8.0, 4.0, 5.0, 0.35, 0.87, 12.0),
        vehicle_node("vehicle_C", 6.0, 9.0, 4.5, -0.15, 0.91, 10.0),
        vehicle_node("vehicle_D", 10.0, 8.0, 3.8, -0.35, 0.74, 22.0),
        Node(
            package="pointcloud_sharing_ros2",
            executable="vehicle_subscriber_ros2",
            name="receiver_1",
            output="screen",
            parameters=[{
                "receiver_id": "receiver_1",
                "center_i": 4,
                "center_j": 2,
                "quality": "medium",
                "radius": 1,
            }],
        ),
    ])
