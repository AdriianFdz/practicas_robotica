from math import cos, pi, sin
import threading
import time
from typing import Any

from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
)
from moveit_msgs.srv import GetCartesianPath
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from suscriptor_articulaciones import SuscriptorArticulaciones

# Interfaces de MoveIt
ACCION_MOVE_GROUP = 'move_action'
SERVICIO_TRAYECTORIA_CARTESIANA = '/compute_cartesian_path'
ACCION_EJECUTAR_TRAYECTORIA = '/execute_trajectory'

# Configuración del robot
GRUPO_PLANIFICACION = 'robot'
MARCO_REFERENCIA = 'world'
EFECTOR_FINAL = 'wrist_3_link'
ARTICULACIONES = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                  'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']

# Parámetros de planificación
FACTOR_ESCALA = 0.1
INTENTOS_PLANIFICACION = 10
TIEMPO_MAXIMO_PLANIFICACION = 5.0  # s
TOLERANCIA_ARTICULACION = 0.001  # rad
PESO_RESTRICCION = 1.0
PASO_MAXIMO_LINEAL = 0.01  # m
PASO_MAXIMO_CIRCULAR = 0.005  # m, menor que el lineal para suavizar la curva
FRACCION_MINIMA_TRAYECTORIA = 0.99
PUNTOS_CIRCULO = 40

# Tiempos de espera
PERIODO_COMPROBACION = 0.01  # s
TIEMPO_ESPERA_TF = 2.0  # s
ESPERA_ULTIMAS_MUESTRAS = 1.0  # s

# Trayectorias de la práctica
POSICION_JOINT_OBJETIVO = [0.5, -pi / 2, -pi / 2, -pi / 2, pi / 2, 0.0]  # rad
DESPLAZAMIENTO_LINEAL = 0.1  # m
RADIO_CIRCULO = 0.02  # m


class ControlRobot(Node):
    """Nodo que planifica y ejecuta trayectorias del robot con MoveIt."""

    def __init__(self, suscriptor_articulaciones: SuscriptorArticulaciones) -> None:
        """
        Inicializa el nodo de control y sus clientes de MoveIt.

        Parameters
        ----------
        suscriptor_articulaciones : SuscriptorArticulaciones
            Nodo que registra el estado de las articulaciones durante los movimientos.

        """
        super().__init__('control_robot')
        self.suscriptor_articulaciones = suscriptor_articulaciones

        self.articulaciones: list[str] = ARTICULACIONES.copy()
        self.nombre_grupo: str = GRUPO_PLANIFICACION

        # Cliente de acción para mover el robot a una posición de articulaciones
        self.cliente_move_group = ActionClient(
            self,
            MoveGroup,
            ACCION_MOVE_GROUP,
        )

        # Cliente de servicio para calcular la trayectoria cartesiana
        self.cliente_calculo_trayectoria = self.create_client(
            GetCartesianPath,
            SERVICIO_TRAYECTORIA_CARTESIANA,
        )

        # Cliente de acción para ejecutar la trayectoria calculada
        self.cliente_ejecucion_trayectoria = ActionClient(
            self,
            ExecuteTrajectory,
            ACCION_EJECUTAR_TRAYECTORIA,
        )

        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
        )

    @staticmethod
    def _esperar(futuro: Future) -> Any:
        """
        Espera a que termine una operación asíncrona de ROS.

        Parameters
        ----------
        futuro : Future
            Operación devuelta por un cliente de acción o de servicio.

        Returns
        -------
        Any
            Resultado de la operación una vez completada.

        """
        while not futuro.done():
            time.sleep(PERIODO_COMPROBACION)
        return futuro.result()

    def mover_articulaciones(self, posiciones_objetivo: list[float],
                             esperar_resultado: bool = True) -> bool:
        """
        Mueve el robot a una posición articular (movimiento joint).

        Parameters
        ----------
        posiciones_objetivo : list[float]
            Posición de cada articulación, en radianes y en el orden de ARTICULACIONES.
        esperar_resultado : bool
            Si es True, no devuelve hasta que termina el movimiento.

        Returns
        -------
        bool
            True si el movimiento se acepta y, si se espera, termina con éxito.

        """
        restricciones = Constraints()
        for nombre, valor in zip(self.articulaciones, posiciones_objetivo):
            restricciones.joint_constraints.append(JointConstraint(
                joint_name=nombre,
                position=float(valor),
                tolerance_above=TOLERANCIA_ARTICULACION,
                tolerance_below=TOLERANCIA_ARTICULACION,
                weight=PESO_RESTRICCION,
            ))
        return self._ir_a(restricciones, esperar_resultado)

    def _ir_a(self, restricciones: Constraints, esperar_resultado: bool) -> bool:
        """
        Planifica y ejecuta un movimiento hasta cumplir unas restricciones.

        Parameters
        ----------
        restricciones : Constraints
            Restricciones que debe cumplir el robot al final del movimiento.
        esperar_resultado : bool
            Si es True, no devuelve hasta que termina el movimiento.

        Returns
        -------
        bool
            True si el movimiento se acepta y, si se espera, termina con éxito.

        """
        objetivo = MoveGroup.Goal()
        objetivo.request.group_name = self.nombre_grupo
        objetivo.request.num_planning_attempts = INTENTOS_PLANIFICACION
        objetivo.request.allowed_planning_time = TIEMPO_MAXIMO_PLANIFICACION
        objetivo.request.max_velocity_scaling_factor = FACTOR_ESCALA
        objetivo.request.max_acceleration_scaling_factor = FACTOR_ESCALA
        objetivo.request.goal_constraints.append(restricciones)
        objetivo.request.start_state.is_diff = True
        objetivo.planning_options.planning_scene_diff.is_diff = True
        objetivo.planning_options.planning_scene_diff.robot_state.is_diff = True
        objetivo.planning_options.plan_only = False

        manejador_objetivo = self._esperar(self.cliente_move_group.send_goal_async(objetivo))
        if not manejador_objetivo.accepted:
            return False
        if not esperar_resultado:
            return True
        resultado = self._esperar(manejador_objetivo.get_result_async()).result
        return resultado.error_code.val == MoveItErrorCodes.SUCCESS

    def _pose_actual(self) -> Pose:
        """
        Obtiene la pose actual del efector final.

        Returns
        -------
        Pose
            Posición y orientación de EFECTOR_FINAL respecto a MARCO_REFERENCIA.

        """
        transformacion = self.tf_buffer.lookup_transform(
            MARCO_REFERENCIA,
            EFECTOR_FINAL,
            Time(),
            timeout=Duration(seconds=TIEMPO_ESPERA_TF),
        )

        pose = Pose()

        pose.position.x = transformacion.transform.translation.x
        pose.position.y = transformacion.transform.translation.y
        pose.position.z = transformacion.transform.translation.z

        pose.orientation.x = transformacion.transform.rotation.x
        pose.orientation.y = transformacion.transform.rotation.y
        pose.orientation.z = transformacion.transform.rotation.z
        pose.orientation.w = transformacion.transform.rotation.w

        return pose

    def _generar_circulo(self, radio: float) -> list[Pose]:
        """
        Genera los puntos de un círculo horizontal que empieza en la pose actual.

        Parameters
        ----------
        radio : float
            Radio del círculo, en metros.

        Returns
        -------
        list[Pose]
            Poses que recorren el círculo completo y terminan en la pose inicial.

        """
        pose_inicial = self._pose_actual()
        poses: list[Pose] = []

        for i in range(1, PUNTOS_CIRCULO + 1):
            angulo = 2 * pi * i / PUNTOS_CIRCULO

            pose = Pose()
            # Se resta 1 para que el círculo pase por la pose actual en lugar de
            # estar centrado en ella
            pose.position.x = (
                pose_inicial.position.x + radio * (cos(angulo) - 1)
            )
            pose.position.y = (
                pose_inicial.position.y + radio * sin(angulo)
            )
            pose.position.z = pose_inicial.position.z
            pose.orientation = pose_inicial.orientation

            poses.append(pose)

        return poses

    def mover_circular(self, radio: float) -> bool:
        """
        Calcula y ejecuta una trayectoria circular del efector final.

        Parameters
        ----------
        radio : float
            Radio del círculo, en metros.

        Returns
        -------
        bool
            True si la trayectoria se calcula completa y se ejecuta con éxito.

        """
        solicitud = GetCartesianPath.Request()
        solicitud.header.frame_id = MARCO_REFERENCIA
        solicitud.start_state.is_diff = True
        solicitud.group_name = self.nombre_grupo
        solicitud.link_name = EFECTOR_FINAL
        solicitud.max_step = PASO_MAXIMO_CIRCULAR
        solicitud.avoid_collisions = True
        solicitud.waypoints = self._generar_circulo(radio)

        self.cliente_calculo_trayectoria.wait_for_service()
        respuesta = self._esperar(
            self.cliente_calculo_trayectoria.call_async(solicitud)
        )

        if (
            respuesta.error_code.val != MoveItErrorCodes.SUCCESS
            or respuesta.fraction < FRACCION_MINIMA_TRAYECTORIA
        ):
            self.get_logger().error(
                f'No se pudo completar el círculo: {respuesta.fraction:.1%}'
            )
            return False

        objetivo = ExecuteTrajectory.Goal()
        objetivo.trajectory = respuesta.solution

        self.cliente_ejecucion_trayectoria.wait_for_server()
        manejador = self._esperar(
            self.cliente_ejecucion_trayectoria.send_goal_async(objetivo)
        )

        if not manejador.accepted:
            self.get_logger().error('MoveIt ha rechazado el círculo.')
            return False

        resultado = self._esperar(manejador.get_result_async()).result
        return resultado.error_code.val == MoveItErrorCodes.SUCCESS

    def mover_lineal(self, desplazamiento_x: float) -> bool:
        """
        Mueve el efector final en línea recta a lo largo del eje X.

        Parameters
        ----------
        desplazamiento_x : float
            Distancia a recorrer en el eje X, en metros (puede ser negativa).

        Returns
        -------
        bool
            True si la trayectoria se calcula completa y se ejecuta con éxito.

        """
        pose_inicial = self._pose_actual()

        pose_final = Pose()
        pose_final.position.x = pose_inicial.position.x + desplazamiento_x
        pose_final.position.y = pose_inicial.position.y
        pose_final.position.z = pose_inicial.position.z
        pose_final.orientation = pose_inicial.orientation

        solicitud = GetCartesianPath.Request()
        solicitud.header.frame_id = MARCO_REFERENCIA
        solicitud.group_name = self.nombre_grupo
        solicitud.link_name = EFECTOR_FINAL
        solicitud.max_step = PASO_MAXIMO_LINEAL
        # 0.0 desactiva la comprobación de saltos bruscos entre articulaciones
        solicitud.jump_threshold = 0.0
        solicitud.avoid_collisions = True

        solicitud.waypoints = [pose_final]

        futuro = self.cliente_calculo_trayectoria.call_async(solicitud)
        respuesta = self._esperar(futuro)

        if respuesta.error_code.val != MoveItErrorCodes.SUCCESS:
            self.get_logger().error('No se pudo calcular la trayectoria lineal.')
            return False

        if respuesta.fraction < FRACCION_MINIMA_TRAYECTORIA:
            self.get_logger().error(
                f'Trayectoria incompleta: {respuesta.fraction:.1%}'
            )
            return False

        self.get_logger().info('Trayectoria lineal calculada correctamente.')

        objetivo = ExecuteTrajectory.Goal()
        objetivo.trajectory = respuesta.solution

        manejador = self._esperar(
            self.cliente_ejecucion_trayectoria.send_goal_async(objetivo)
        )

        if not manejador.accepted:
            self.get_logger().error('MoveIt ha rechazado la trayectoria.')
            return False

        resultado = self._esperar(
            manejador.get_result_async()
        )

        if resultado.result.error_code.val != MoveItErrorCodes.SUCCESS:
            self.get_logger().error('La ejecución de la trayectoria ha fallado.')
            return False

        self.get_logger().info('Trayectoria lineal ejecutada correctamente.')
        return True


def main() -> None:
    """Función principal del nodo ControlRobot."""
    rclpy.init()
    suscriptor = SuscriptorArticulaciones()
    control = ControlRobot(suscriptor)

    ejecutor = MultiThreadedExecutor()
    ejecutor.add_node(suscriptor)
    ejecutor.add_node(control)

    hilo = threading.Thread(target=ejecutor.spin, daemon=True)
    hilo.start()

    try:
        control.get_logger().info('Esperando a que se reciban datos de las articulaciones...')
        control.cliente_move_group.wait_for_server()
        control.get_logger().info('Conexión con el servidor de MoveIt establecida.')

        suscriptor.trayectoria_actual = 'joint'

        # Movimiento Joint
        resultado_joint = control.mover_articulaciones(POSICION_JOINT_OBJETIVO)
        print(f'Resultado del movimiento a articulaciones: {resultado_joint}')

        suscriptor.trayectoria_actual = 'lineal'

        # Movimiento lineal
        resultado_lineal = control.mover_lineal(DESPLAZAMIENTO_LINEAL)

        print(f'Resultado del movimiento lineal: {resultado_lineal}')

        suscriptor.trayectoria_actual = 'circular'

        # Movimiento circular
        resultado_circular = control.mover_circular(RADIO_CIRCULO)
        print(f'Resultado del movimiento circular: {resultado_circular}')

        suscriptor.trayectoria_actual = 'sin_trayectoria'

        time.sleep(ESPERA_ULTIMAS_MUESTRAS)
        print(suscriptor.obtener_datos())

        print(f'Muestras guardadas: {len(suscriptor.historial)}')
        print('Primeras dos muestras con aceleración calculada:')
        mostradas = 0

        for muestra in suscriptor.historial:
            if muestra['aceleracion'] is not None:
                print(muestra)
                mostradas += 1

                if mostradas == 2:
                    break

        velocidad_maxima = max(
            (abs(m['velocidad']) for m in suscriptor.historial),
            default=0.0,
        )
        print(f'Máxima velocidad registrada: {velocidad_maxima} rad/s')

        for trayectoria in ('joint', 'lineal', 'circular'):
            cantidad = sum(
                1 for muestra in suscriptor.historial
                if muestra['trayectoria'] == trayectoria
            )
            print(f'Muestras de {trayectoria}: {cantidad}')

        ruta_csv = '/home/laboratorio/ros_workspace/resultados/practica1.csv'
        suscriptor.guardar_csv(ruta_csv)
        print(f'Datos guardados en: {ruta_csv}')

    except KeyboardInterrupt:
        control.get_logger().info('Nodo ControlRobot detenido por el usuario.')
    finally:
        ejecutor.shutdown()
        suscriptor.destroy_node()
        control.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
