"""
Ingiere 10 imágenes seguidas y distintas de la cámara y las almacena en disco.

Uso:
    ros2 run practica2 suscriptor_camara
"""
from pathlib import Path

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image

TOPIC_IMAGEN: str = '/usb_cam/image_raw'
TAMANO_COLA: int = 10
CODIFICACION_IMAGEN: str = 'bgr8'
NUMERO_IMAGENES: int = 10
PERIODO_MUESTREO: float = 0.1  # segundos -> se intenta almacenar 10 imágenes por segundo
DIRECTORIO_SALIDA: Path = Path.home() / 'ros_workspace' / 'resultados' / 'practica2'
FORMATO_NOMBRE_IMAGEN: str = 'imagen_{indice:02d}.png'


class SuscriptorCamara(Node):
    """Nodo que ingiere 10 imágenes seguidas y distintas de la cámara y las guarda en disco."""

    def __init__(self) -> None:
        """Crea el suscriptor de la cámara y el temporizador que almacena las imágenes."""
        super().__init__('suscriptor_camara')
        self.bridge: CvBridge = CvBridge()
        self.ultima_imagen: Image | None = None
        self.imagenes: list[np.ndarray] = []

        self.suscriptor = self.create_subscription(
            Image, TOPIC_IMAGEN, self._recibir_imagen, TAMANO_COLA
        )
        # La cámara publica más rápido de lo que se almacena: el suscriptor solo
        # recuerda la última imagen y el temporizador decide cuándo se almacena.
        self.temporizador = self.create_timer(PERIODO_MUESTREO, self._almacenar_imagen)

    def _recibir_imagen(self, mensaje: Image) -> None:
        """
        Recuerda la última imagen recibida para que la almacene el temporizador.

        Parameters
        ----------
        mensaje : Image
            Imagen recibida del topic TOPIC_IMAGEN.

        """
        self.ultima_imagen = mensaje

    def _almacenar_imagen(self) -> None:
        """Almacena la última imagen recibida si es distinta de todas las ya almacenadas."""
        if self.ultima_imagen is None or len(self.imagenes) >= NUMERO_IMAGENES:
            return

        imagen = self.bridge.imgmsg_to_cv2(
            self.ultima_imagen, desired_encoding=CODIFICACION_IMAGEN
        )

        # Si la cámara no ha enviado un frame nuevo desde el último tick, la imagen
        # se repetiría. Se descarta para que las 10 almacenadas sean distintas.
        if not self._es_distinta(imagen):
            self.get_logger().debug('Imagen repetida descartada')
            return

        self.imagenes.append(imagen)
        self.get_logger().info(f'Imagen {len(self.imagenes)}/{NUMERO_IMAGENES} almacenada')

        if len(self.imagenes) == NUMERO_IMAGENES:
            self.temporizador.cancel()
            self._guardar_en_disco()

    def _es_distinta(self, imagen: np.ndarray) -> bool:
        """
        Comprueba si la imagen difiere, píxel a píxel, de todas las almacenadas.

        Parameters
        ----------
        imagen : np.ndarray
            Imagen OpenCV a comprobar.

        Returns
        -------
        bool
            True si no coincide con ninguna imagen ya almacenada.

        """
        return not any(np.array_equal(imagen, guardada) for guardada in self.imagenes)

    def _guardar_en_disco(self) -> None:
        """Escribe las imágenes almacenadas como PNG en DIRECTORIO_SALIDA."""
        DIRECTORIO_SALIDA.mkdir(parents=True, exist_ok=True)
        for indice, imagen in enumerate(self.imagenes, start=1):
            ruta = DIRECTORIO_SALIDA / FORMATO_NOMBRE_IMAGEN.format(indice=indice)
            cv2.imwrite(str(ruta), imagen)
        self.get_logger().info(f'{NUMERO_IMAGENES} imágenes guardadas en {DIRECTORIO_SALIDA}')


def main() -> None:
    """Punto de entrada del nodo."""
    rclpy.init()
    nodo = SuscriptorCamara()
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
