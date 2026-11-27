#!/usr/bin/python3
"""Nodo que registra posición, velocidad y aceleración de las articulaciones del UR3e."""

import csv
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.publisher import Publisher
from sensor_msgs.msg import JointState
from ur3e_interfaces.msg import EstadoRobot

TOPIC_JOINT_STATES = '/joint_states'
TOPIC_ESTADO_ARTICULACIONES = '/estado_articulaciones'
TAMANO_COLA = 10
ARTICULACION_PINZA = 'finger_joint'
UMBRAL_VELOCIDAD = 1e-3  # rad/s, por debajo se considera que la articulación está quieta
NANOSEGUNDOS_POR_SEGUNDO = 1_000_000_000
TRAYECTORIA_JOINT = 'joint'
TRAYECTORIA_LINEAL = 'lineal'
TRAYECTORIA_CIRCULAR = 'circular'
SIN_TRAYECTORIA = 'sin_trayectoria'


class SuscriptorArticulaciones(Node):
    """
    Nodo que se suscribe a /joint_states y procesa el estado de las articulaciones.

    Calcula la aceleración de cada articulación, guarda las muestras mientras el
    robot se mueve y las publica con el mensaje personalizado EstadoRobot.

    """

    def __init__(self) -> None:
        """Inicializa el nodo, la suscripción y el publicador."""
        super().__init__('suscriptor_articulaciones')
        self.create_subscription(JointState, TOPIC_JOINT_STATES, self._procesar_estado,
                                 TAMANO_COLA)
        self.historial: list[dict[str, float | str | None]] = []
        self.muestras_anteriores: dict[str, tuple[float, float]] = {}
        self.trayectoria_actual: str = SIN_TRAYECTORIA
        self.publicador_estado: Publisher = self.create_publisher(
            EstadoRobot, TOPIC_ESTADO_ARTICULACIONES, TAMANO_COLA
        )

    def _procesar_estado(self, mensaje: JointState) -> None:
        """
        Calcula la aceleración de cada articulación y guarda las muestras en movimiento.

        Parameters
        ----------
        mensaje : JointState
            Estado de todas las articulaciones del brazo en un instante.

        """
        # La pinza publica sus propios mensajes en /joint_states; solo interesan los del brazo
        if ARTICULACION_PINZA in mensaje.name:
            return

        tiempo: float = (
            mensaje.header.stamp.sec
            + mensaje.header.stamp.nanosec / NANOSEGUNDOS_POR_SEGUNDO
        )

        en_movimiento: bool = False
        for velocidad in mensaje.velocity:
            if abs(velocidad) > UMBRAL_VELOCIDAD:
                en_movimiento = True

        estado = EstadoRobot()
        estado.header = mensaje.header

        for i, nombre in enumerate(mensaje.name):
            posicion = mensaje.position[i]
            aceleracion: float | None = None
            velocidad_actual = mensaje.velocity[i]

            # Aceleración por diferencias finitas: cambio de velocidad entre dos muestras seguidas
            if nombre in self.muestras_anteriores:
                tiempo_anterior, velocidad_anterior = (
                    self.muestras_anteriores[nombre]
                )
                diferencia_tiempo = tiempo - tiempo_anterior

                if diferencia_tiempo > 0:
                    aceleracion = (
                        velocidad_actual - velocidad_anterior
                    ) / diferencia_tiempo

            # Se actualiza aunque el robot esté quieto para que al arrancar no se use
            # una muestra antigua
            self.muestras_anteriores[nombre] = (
                tiempo,
                velocidad_actual,
            )
            estado.nombres.append(nombre)
            estado.posiciones.append(posicion)
            estado.velocidades.append(velocidad_actual)
            estado.aceleraciones.append(aceleracion if aceleracion is not None else 0.0)
            if en_movimiento:
                self.historial.append({
                    'tiempo': tiempo,
                    'articulacion': nombre,
                    'posicion': posicion,
                    'velocidad': velocidad_actual,
                    'aceleracion': aceleracion,
                    'trayectoria': self.trayectoria_actual,
                })

        if en_movimiento:
            self.publicador_estado.publish(estado)

    def iniciar_trayectoria(self, nombre: str) -> None:
        """
        Indica qué trayectoria se está ejecutando para etiquetar las muestras.

        Parameters
        ----------
        nombre : str
            Nombre de la trayectoria (TRAYECTORIA_JOINT, TRAYECTORIA_LINEAL...).

        """
        self.trayectoria_actual = nombre
        self.get_logger().info(f'Registrando trayectoria: {nombre}')

    def guardar_csv(self, ruta: Path) -> None:
        """
        Guarda el historial en un CSV con una fila por articulación y muestra.

        Parameters
        ----------
        ruta : Path
            Ruta del archivo CSV. Si la carpeta no existe, se crea.

        """
        ruta.parent.mkdir(parents=True, exist_ok=True)

        campos = [
            'trayectoria',
            'tiempo',
            'articulacion',
            'posicion',
            'velocidad',
            'aceleracion',
        ]

        muestras = self.historial.copy()

        with ruta.open('w', newline='', encoding='utf-8') as fichero:
            escritor = csv.DictWriter(fichero, fieldnames=campos)
            escritor.writeheader()
            escritor.writerows(muestras)


def main() -> None:
    """Función principal del nodo SuscriptorArticulaciones."""
    rclpy.init()
    nodo = SuscriptorArticulaciones()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    nodo.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
