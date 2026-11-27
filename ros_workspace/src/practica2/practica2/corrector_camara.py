"""
Corrige la distorsión de la cámara aplicando su calibración con OpenCV.

Uso:
    ros2 run practica2 corrector_camara
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
import yaml

TOPIC_IMAGEN: str = '/usb_cam/image_raw'
TOPIC_IMAGEN_CORREGIDA: str = '/usb_cam/image_corregida'
TAMANO_COLA: int = 10
CODIFICACION_IMAGEN: str = 'bgr8'
ARCHIVO_CALIBRACION: Path = (
    Path(get_package_share_directory('practica2')) / 'config' / 'calibracion_camara.yaml'
)
# 0 recorta los bordes negros que deja la corrección; 1 conserva todos los píxeles
# de la imagen original a cambio de esas zonas negras curvadas en los bordes.
ESCALA_LIBRE: float = 0.0


class CorrectorCamara(Node):
    """Nodo que elimina la distorsión de la imagen de la cámara y publica el resultado."""

    def __init__(self) -> None:
        """Carga la calibración, prepara la matriz corregida y crea suscriptor y publicador."""
        super().__init__('corrector_camara')
        self.bridge: CvBridge = CvBridge()

        self.matriz_camara, self.coeficientes_distorsion, tamano_imagen = (
            self._cargar_calibracion(ARCHIVO_CALIBRACION)
        )
        # La matriz de cámara de la imagen corregida solo depende de la calibración y
        # del tamaño de imagen, así que se calcula una vez y no en cada frame.
        self.matriz_camara_corregida, _ = cv2.getOptimalNewCameraMatrix(
            self.matriz_camara, self.coeficientes_distorsion,
            tamano_imagen, ESCALA_LIBRE, tamano_imagen,
        )

        self.suscriptor = self.create_subscription(
            Image, TOPIC_IMAGEN, self._corregir_imagen, TAMANO_COLA
        )
        self.publicador = self.create_publisher(Image, TOPIC_IMAGEN_CORREGIDA, TAMANO_COLA)
        self.get_logger().info(f'Calibración cargada de {ARCHIVO_CALIBRACION}')

    @staticmethod
    def _cargar_calibracion(ruta: Path) -> tuple[np.ndarray, np.ndarray, tuple[int, int]]:
        """
        Lee el YAML de calibración generado por camera_calibration.

        Parameters
        ----------
        ruta : Path
            Ruta al archivo YAML de calibración.

        Returns
        -------
        tuple[np.ndarray, np.ndarray, tuple[int, int]]
            Matriz de cámara 3x3, coeficientes de distorsión y tamaño
            (ancho, alto) de la imagen con la que se calibró.

        """
        with ruta.open() as archivo:
            calibracion = yaml.safe_load(archivo)

        # camera_calibration guarda las matrices aplanadas en 'data' junto a su forma.
        datos_matriz = calibracion['camera_matrix']
        matriz_camara = np.array(datos_matriz['data']).reshape(
            datos_matriz['rows'], datos_matriz['cols']
        )
        coeficientes_distorsion = np.array(calibracion['distortion_coefficients']['data'])
        tamano_imagen = (calibracion['image_width'], calibracion['image_height'])
        return matriz_camara, coeficientes_distorsion, tamano_imagen

    def _corregir_imagen(self, mensaje: Image) -> None:
        """
        Convierte la imagen a OpenCV, le quita la distorsión y la publica.

        Parameters
        ----------
        mensaje : Image
            Imagen recibida del topic TOPIC_IMAGEN.

        """
        imagen = self.bridge.imgmsg_to_cv2(mensaje, desired_encoding=CODIFICACION_IMAGEN)

        imagen_corregida = cv2.undistort(
            imagen, self.matriz_camara, self.coeficientes_distorsion,
            None, self.matriz_camara_corregida,
        )

        mensaje_corregido = self.bridge.cv2_to_imgmsg(
            imagen_corregida, encoding=CODIFICACION_IMAGEN
        )
        # Se conserva la cabecera para mantener la marca de tiempo y el frame originales.
        mensaje_corregido.header = mensaje.header
        self.publicador.publish(mensaje_corregido)


def main() -> None:
    """Punto de entrada del nodo."""
    rclpy.init()
    nodo = CorrectorCamara()
    try:
        rclpy.spin(nodo)
    # Con Ctrl+C, rclpy puede cerrar el contexto antes de que llegue el
    # KeyboardInterrupt y lanzar ExternalShutdownException en su lugar.
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    nodo.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
