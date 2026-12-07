#!/usr/bin/env python3
"""
robot_trajectory_publisher.py
=============================
Nodo de ROS 2 "nodo_publicador" (ejecutable: trajectory_publisher).

Recibe una posición objetivo del efector final, calcula la trayectoria con
la clase Robot (Kinematics.py) y publica, muestra por muestra, las
posiciones deseadas de las juntas.

Tópicos
-------
Suscripciones:
  /goals_twist     (geometry_msgs/Twist)        objetivo x, z (linear) y
                                                beta (angular.y).
  /clicked_point   (geometry_msgs/PointStamped) objetivo x, z dado con la
                                                herramienta "Publish Point"
                                                de RViz (beta = 0).
  /joint_states    (sensor_msgs/JointState)     posición actual de las
                                                juntas (la publica el nodo
                                                de hardware).
Publicaciones:
  /joint_states_goals (sensor_msgs/JointState)  posición deseada de las
                                                juntas en cada instante.
"""
import rclpy
from rclpy.node import Node
from robot_kinematics.Kinematics import Robot
from geometry_msgs.msg import Twist, PointStamped
from sensor_msgs.msg import JointState


class PublicadorTrayectoria(Node):
  """
  Nodo que genera y publica trayectorias de las juntas.

  Flujo:
    1. Llega un objetivo por /goals_twist o /clicked_point.
    2. Se toma la posición actual de las juntas (última de /joint_states)
       como punto inicial y se llama a Robot.def_tray().
    3. Se crea un timer con periodo dt (= 1/frec de la trayectoria) que
       publica una muestra de th_m en /joint_states_goals en cada ciclo.
    4. Mientras se ejecuta un movimiento (is_moving = True) se ignoran
       objetivos nuevos.
  """

  def __init__(self):
    super().__init__("nodo_publicador")
    # Instanciar robot
    # (aquí se calculan una sola vez la cinemática directa y el Jacobiano)
    self.robot = Robot()

    # ---- Comunicación ROS: suscriptores y publicador ------------------
    # Suscriptor para posiciones deseadas (Twist)
    self.sub_twist = self.create_subscription(Twist,
                                              "/goals_twist",
                                              self.twist_callback,
                                              1)
    # Suscriptor para posiciones deseadas (Point)
    self.sub_ps = self.create_subscription(PointStamped,
                                            "/clicked_point",
                                            self.ps_callback,
                                            1)
    # Publicador estado de las juntas deseado
    self.js_pub = self.create_publisher(JointState,
                                        "/joint_states_goals",
                                        1)
    # Suscriptor a estado de las juntas actual
    self.js_sub = self.create_subscription(
      JointState,"/joint_states",
      self.js_callback, 10)

    # ---- Variables de estado ------------------------------------------
    # Variable de estado de movimiento
    self.is_moving = False
    # Mensaje de estado de las juntas
    # Los nombres deben coincidir con los <joint name> del URDF
    self.joint_state_msg = JointState()
    self.joint_state_msg.name = ["shoulder_joint",
                                 "arm_joint",
                                 "forearm_joint"]

  # Callback de posición deseada como twist
  def twist_callback(self, msg:Twist):
    """
    Objetivo recibido como Twist (/goals_twist).

    Usa msg.linear.x y msg.linear.z como posición deseada y msg.angular.y
    como orientación beta. Calcula la trayectoria, la grafica (las ventanas
    de matplotlib detienen el nodo hasta cerrarlas) e inicia el timer de
    publicación.
    """
    # Ignorar el objetivo si el robot sigue en movimiento
    if self.is_moving:
      return
    self.is_moving = True
    self.get_logger().info("Posición recibida: {}".format(str(msg.linear)))
    # Calcular trayectoria desde la posición actual de las juntas
    self.robot.def_tray(
      th_i=(self.js_current.position[0],
            self.js_current.position[1],
            self.js_current.position[2]),
      xi_f=(msg.linear.x,
            msg.linear.z,
            msg.angular.y))
    self.get_logger().info("Posición final EF: {}".format
    (self.robot.xi_m[:, self.robot.muestras - 1]))

    self.get_logger().info("Posición final juntas: {}".format
    (self.robot.th_m[:, self.robot.muestras - 1]))
    self.robot.imp_tray()
    self.robot.imp_junt()
    # Publicando trayectoria de las juntas
    # current_pos es el índice de la muestra que se va a publicar
    self.current_pos = 0
    self.timer_pub = self.create_timer(self.robot.dt,self.timer_pub_callback)

  # Callback de posición deseada como PointStamped
  def ps_callback(self, msg:PointStamped):
    """
    Objetivo recibido como PointStamped (/clicked_point, desde RViz).

    Usa msg.point.x y msg.point.z como posición deseada y fija beta = 0.
    No grafica (las líneas de gráficas están comentadas) para que el
    movimiento empiece de inmediato.
    """
    # Ignorar el objetivo si el robot sigue en movimiento
    if self.is_moving:
      return
    self.is_moving = True
    self.get_logger().info("Posición recibida: {}".format(str(msg.point)))
    # Calcular trayectoria desde la posición actual de las juntas
    self.robot.def_tray(
      th_i=(self.js_current.position[0],
            self.js_current.position[1],
            self.js_current.position[2]),
      xi_f=(msg.point.x,
            msg.point.z,
            0))
    self.get_logger().info("Posición final EF: {}".format
    (self.robot.xi_m[:, self.robot.muestras - 1]))

    self.get_logger().info("Posición final juntas: {}".format
    (self.robot.th_m[:, self.robot.muestras - 1]))
    #self.robot.imp_tray()
    #self.robot.imp_junt()
    # Publicando trayectoria de las juntas
    self.current_pos = 0
    self.timer_pub = self.create_timer(self.robot.dt,self.timer_pub_callback)


  def timer_pub_callback(self):
    """
    Se ejecuta cada dt segundos mientras hay una trayectoria activa.

    Publica en /joint_states_goals la muestra current_pos de th_m, avanza el
    índice y, al llegar a la última muestra, libera el movimiento
    (is_moving = False) y destruye el timer.
    """
    # Agregar marca de tiempo
    self.joint_state_msg.header.stamp = self.get_clock().now().to_msg()
    # Agregar posición de las juntas
    self.joint_state_msg.position = [
      float(self.robot.th_m[0, self.current_pos]),
      float(self.robot.th_m[1, self.current_pos]),
      float(self.robot.th_m[2, self.current_pos])]
    # Publicar
    self.js_pub.publish(self.joint_state_msg)
    # Incrementar posición actual
    self.current_pos += 1
    # Liberar el movimiento del robot cuando llegue a la última
    if self.current_pos == (self.robot.muestras - 1):
      self.is_moving = False
      self.timer_pub.destroy()

  def js_callback(self, msg:JointState):
    """
    Guarda el último estado de las juntas recibido en /joint_states.
    Se usa como posición inicial (th_i) de la siguiente trayectoria.
    """
    # Guardar en una variable el estado actual de las juntas
    self.js_current = msg


def main():
  """Punto de entrada del ejecutable trajectory_publisher (ver setup.py)."""
  try:
    rclpy.init()
    publicador = PublicadorTrayectoria()
    # Mantiene el nodo activo atendiendo callbacks
    rclpy.spin(publicador)
    rclpy.shutdown()
  except KeyboardInterrupt as e:
    print(e)

if __name__ == "__main__":
  main()
