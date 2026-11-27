"""
Publica las imágenes de la cámara con usb_cam y las muestra en rqt_image_view.

Uso:
    ros2 launch practica2 camara.launch.py dispositivo:=/dev/video2
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TOPIC_IMAGEN: str = '/usb_cam/image_raw'
TOPIC_INFO_CAMARA: str = '/usb_cam/camera_info'
DISPOSITIVO_POR_DEFECTO: str = '/dev/video2'
# Resolución con la que se calibró la cámara (config/calibracion_camara.yaml).
ANCHO_IMAGEN: int = 640
ALTO_IMAGEN: int = 480
# YUYV sin comprimir: la cámara lo ofrece a 640x480 sin coste de decodificar MJPEG.
FORMATO_PIXEL: str = 'yuyv'
FRAME_CAMARA: str = 'usb_cam'
# mmap comparte los buffers del driver en vez de copiarlos en cada frame.
METODO_LECTURA: str = 'mmap'


def generate_launch_description() -> LaunchDescription:
    """Lanza el nodo publicador usb_cam y el visor de imágenes."""
    dispositivo = LaunchConfiguration('dispositivo')

    publicador_camara = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam',
        output='screen',
        parameters=[{
            'video_device': dispositivo,
            'image_width': ANCHO_IMAGEN,
            'image_height': ALTO_IMAGEN,
            'pixel_format': FORMATO_PIXEL,
            'camera_frame_id': FRAME_CAMARA,
            'io_method': METODO_LECTURA,
        }],
        # Se fija el nombre absoluto de los topics para que el suscriptor y la
        # calibración no dependan de cómo resuelva usb_cam sus nombres relativos.
        remappings=[
            ('image_raw', TOPIC_IMAGEN),
            ('camera_info', TOPIC_INFO_CAMARA),
        ],
    )

    visor = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        name='visor_camara',
        output='screen',
        arguments=[TOPIC_IMAGEN],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'dispositivo',
            default_value=DISPOSITIVO_POR_DEFECTO,
            description='Dispositivo de vídeo de la cámara',
        ),
        publicador_camara,
        visor,
    ])
