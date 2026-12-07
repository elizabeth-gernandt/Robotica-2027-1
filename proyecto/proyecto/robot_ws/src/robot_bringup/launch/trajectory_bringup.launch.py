#!/usr/bin/env python3
"""
trajectory_bringup.launch.py
============================
Archivo de lanzamiento del SISTEMA COMPLETO: el robot se mueve solo
siguiendo trayectorias calculadas.

Lanza cuatro nodos:
  - rviz2                  : visualizador (con la herramienta "Publish Point"
                             que publica en /clicked_point).
  - robot_state_publisher  : publica las TF del robot a partir del URDF
                             (robot_rrr.urdf) y de /joint_states.
  - trajectory_publisher   : (paquete robot_kinematics) recibe el objetivo,
                             calcula la trayectoria y publica
                             /joint_states_goals.
  - robot_hardware         : (paquete robot_hardware) simula el hardware:
                             toma /joint_states_goals y publica /joint_states.

A diferencia de rviz_bringup.launch.py, aquí NO se usa
joint_state_publisher_gui: /joint_states lo publica el nodo de hardware.

Uso:  ros2 launch robot_bringup trajectory_bringup.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python import get_package_share_directory
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
  """
  Función que ROS 2 llama al ejecutar `ros2 launch`. Arma y regresa el
  LaunchDescription con los cuatro nodos del sistema.
  """
  # ---- Rutas de archivos ----------------------------------------------
  # Ruta del paquete robot_description
  description_path = get_package_share_directory(
    "robot_description"
  )
  # Rutas de urdf y rviz conf
  urdf_path = description_path + "/urdf/robot_rrr.urdf"
  rviz_path = description_path + "/rviz/rviz.conf.rviz"

  # ---- Modelo del robot como parámetro --------------------------------
  # URDF como xacro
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
  # Nodo de cinemática
  # (ejecutable definido en entry_points del setup.py de robot_kinematics)
  kinematics_node = Node(
    package="robot_kinematics",
    executable="trajectory_publisher"
  )
  # Nodo de hardware
  # (ejecutable definido en entry_points del setup.py de robot_hardware)
  hardware_node = Node(
    package="robot_hardware",
    executable="robot_hardware"
  )

  # ---- Descripción del lanzamiento ------------------------------------
  launch_description = LaunchDescription([
    rviz_node, robot_description_node,
    kinematics_node, hardware_node
  ])
  return launch_description
