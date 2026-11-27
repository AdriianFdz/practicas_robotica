"""Publica las imagenes de la camara con usb_cam y las muestra en rqt_image_view.

Uso:
    ros2 launch practica2 camara.launch.py dispositivo:=/dev/video0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TOPIC_IMAGEN: str = "/usb_cam/image_raw"
TOPIC_INFO_CAMARA: str = "/usb_cam/camera_info"


def generate_launch_description() -> LaunchDescription:
    """Lanza el nodo publicador usb_cam y el visor de imagenes."""
    dispositivo = LaunchConfiguration("dispositivo")

    publicador_camara = Node(
        package="usb_cam",
        executable="usb_cam_node_exe",
        name="usb_cam",
        output="screen",
        parameters=[{
            "video_device": dispositivo,
            "image_width": 640,
            "image_height": 480,
            "pixel_format": "yuyv",
            "camera_frame_id": "usb_cam",
            "io_method": "mmap",
        }],
        # Se fija el nombre absoluto de los topics para que el suscriptor y la
        # calibracion no dependan de como resuelva usb_cam sus nombres relativos.
        remappings=[
            ("image_raw", TOPIC_IMAGEN),
            ("camera_info", TOPIC_INFO_CAMARA),
        ],
    )

    visor = Node(
        package="rqt_image_view",
        executable="rqt_image_view",
        name="visor_camara",
        output="screen",
        arguments=[TOPIC_IMAGEN],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "dispositivo",
            default_value="/dev/video0",
            description="Dispositivo de video de la camara",
        ),
        publicador_camara,
        visor,
    ])
