#!/usr/bin/env python3
"""
rviz_bringup.launch.py
======================
Archivo de lanzamiento para VISUALIZAR el robot y moverlo a mano.

Lanza tres nodos:
  - rviz2                      : visualizador 3D, con la configuración
                                 rviz.conf.rviz del paquete robot_description.
  - robot_state_publisher      : lee el modelo URDF (robot_rrr.urdf) y, con
                                 /joint_states, publica las transformaciones
                                 (TF) de cada eslabón.
  - joint_state_publisher_gui  : ventana con deslizadores que publica
                                 /joint_states para mover cada junta.

Uso:  ros2 launch robot_bringup rviz_bringup.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python import get_package_share_directory
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
  """
  Función que ROS 2 llama al ejecutar `ros2 launch`. Arma y regresa el
  LaunchDescription con los nodos a ejecutar.
  """
  # ---- Rutas de archivos ----------------------------------------------
  # Ruta del paquete robot_description
  # (carpeta share/ del paquete instalado tras colcon build)
  description_path = get_package_share_directory(
    "robot_description"
  )
  # Rutas de urdf y rviz conf
  urdf_path = description_path + "/urdf/robot_rrr.urdf"
  rviz_path = description_path + "/rviz/rviz.conf.rviz"

  # ---- Modelo del robot como parámetro --------------------------------
  # URDF como xacro
  # Se procesa el archivo con el comando `xacro` (expande macros y
  # propiedades) y el texto resultante se pasa como parámetro
  # "robot_description" a robot_state_publisher.
  urdf_xacro  = Command(["xacro ", urdf_path])
  # Modelo URDF como parámetro
  urdf_param = {"robot_description":
                ParameterValue(urdf_xacro, value_type=str)}

  # ---- Nodos ----------------------------------------------------------

  # Rviz
  rviz_node = Node(
    package="rviz2",
    executable="rviz2",
    arguments=["-d", rviz_path]
  )
  # Robot description (publica urdf)
  robot_description_node = Node(
    package="robot_state_publisher",
    executable="robot_state_publisher",
    parameters=[urdf_param]
  )
  # Interfaz gráfica para publicar estado de juntas
  joint_publisher_node = Node(
    package="joint_state_publisher_gui",
    executable="joint_state_publisher_gui"
  )

  # ---- Descripción del lanzamiento ------------------------------------
  launch_description = LaunchDescription([
    rviz_node, robot_description_node,
    joint_publisher_node
  ])
  return launch_description
