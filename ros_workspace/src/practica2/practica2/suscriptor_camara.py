from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

TOPIC_IMAGEN: str = "/usb_cam/image_raw"  # fijado por launch/camara.launch.py
NUMERO_IMAGENES: int = 10
PERIODO_MUESTREO: float = 0.1  # segundos -> 10 imagenes por segundo
DIRECTORIO_SALIDA: Path = Path.home() / "ros_workspace" / "resultados" / "practica2"


class SuscriptorCamara(Node):
    """Ingiere 10 imagenes seguidas y distintas entre si de la camara y las almacena en disco."""

    def __init__(self) -> None:
        """Constructor de la clase SuscriptorCamara."""
        super().__init__("suscriptor_camara")
        self.bridge: CvBridge = CvBridge()
        self.ultima_imagen: Image | None = None
        self.imagenes: list[np.ndarray] = []

        self.suscriptor = self.create_subscription(
            Image, TOPIC_IMAGEN, self._guardar_imagen, 10
        )
        self.publicador = self.create_publisher(Image, "imagen_camara", 10)
        self.temporizador = self.create_timer(PERIODO_MUESTREO, self._publicar)

    def _guardar_imagen(self, mensaje: Image) -> None:
        """Guarda la ultima imagen recibida; se procesa en el temporizador, no al llegar.

        Args:
            mensaje (Image): Imagen recibida del topic TOPIC_IMAGEN.
        """
        self.ultima_imagen = mensaje

    def _publicar(self) -> None:
        """Toma la ultima imagen y la almacena solo si es distinta de todas las ya guardadas."""
        if self.ultima_imagen is None or len(self.imagenes) >= NUMERO_IMAGENES:
            return

        imagen = self.bridge.imgmsg_to_cv2(self.ultima_imagen, desired_encoding="bgr8")

        # Si la camara no ha enviado un frame nuevo desde el ultimo tick, la imagen
        # se repetiria. Se descarta para que las 10 almacenadas sean distintas.
        if not self._es_distinta(imagen):
            self.get_logger().debug("Imagen repetida descartada")
            return

        self.imagenes.append(imagen)
        self.publicador.publish(self.ultima_imagen)
        self.get_logger().info(f"Imagen {len(self.imagenes)}/{NUMERO_IMAGENES} almacenada")

        if len(self.imagenes) == NUMERO_IMAGENES:
            self.temporizador.cancel()
            self._guardar_en_disco()

    def _es_distinta(self, imagen: np.ndarray) -> bool:
        """Comprueba si la imagen difiere, pixel a pixel, de todas las almacenadas.

        Args:
            imagen (np.ndarray): Imagen OpenCV a comprobar.

        Returns:
            bool: True si no coincide con ninguna imagen ya almacenada.
        """
        return not any(np.array_equal(imagen, guardada) for guardada in self.imagenes)

    def _guardar_en_disco(self) -> None:
        """Escribe las imagenes almacenadas como PNG en DIRECTORIO_SALIDA."""
        DIRECTORIO_SALIDA.mkdir(parents=True, exist_ok=True)
        for indice, imagen in enumerate(self.imagenes, start=1):
            cv2.imwrite(str(DIRECTORIO_SALIDA / f"imagen_{indice:02d}.png"), imagen)
        self.get_logger().info(f"{NUMERO_IMAGENES} imagenes guardadas en {DIRECTORIO_SALIDA}")


def main() -> None:
    """Punto de entrada del nodo."""
    rclpy.init()
    nodo = SuscriptorCamara()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    nodo.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
