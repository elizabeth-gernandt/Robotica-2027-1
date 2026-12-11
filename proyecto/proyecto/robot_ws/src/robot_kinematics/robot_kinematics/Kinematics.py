#!/usr/bin/env python3
"""
Kinematics.py
=============
Modelo cinemático del robot planar RRR (3 juntas rotacionales) usado en el
espacio de trabajo robot_ws.

El archivo define la clase Robot, que:
  1. Construye de forma simbólica (SymPy) la cinemática directa del robot
     multiplicando matrices de transformación homogénea.
  2. Obtiene el vector de postura del efector final xi = [x, z, beta] y su
     Jacobiano J (y su inversa) para resolver la cinemática inversa de
     velocidad.
  3. Genera trayectorias en el espacio de la tarea usando un polinomio de
     quinto grado lambda(t) (perfil suave: posición, velocidad y aceleración
     nulas al inicio y al final).
  4. Convierte esa trayectoria a posiciones de las juntas integrando
     numéricamente th_dot = J^-1 * xi_dot (método de Euler).
  5. Grafica los resultados con matplotlib.

Este módulo lo importa el nodo robot_trajectory_publisher.py; también puede
ejecutarse solo (función main) para probar y graficar una trayectoria.
"""
from sympy import *
import matplotlib.pyplot as plt


class Robot():
  """
  Robot planar RRR de tres eslabones.

  Al crearse calcula simbólicamente la cinemática directa, el vector de
  postura xi_0_p, la inversa del Jacobiano J_inv y el polinomio de
  interpolación lambda(t) con sus derivadas. Estas expresiones se guardan en
  el objeto para reutilizarlas cada vez que se pide una trayectoria nueva.

  Parámetros
  ----------
  l : tuple[float]
      Longitudes de los tres eslabones en metros (por defecto 0.3 m cada uno,
      igual que en los archivos URDF).
  """

  def __init__(self,
               l:tuple[float]=(0.3, 0.3, 0.3)):
    # Variables simbólicas de las juntas (ángulos en rad)
    th1, th2, th3 = symbols("theta_1,theta_2,theta_3")

    # ---- Cinemática directa -------------------------------------------
    # Transformaciones homogéneas entre marcos consecutivos. Coinciden con
    # las juntas del URDF:
    #   T_0_1: base -> hombro, rotación de 90° en x (rpy="1.57 0 0") + th1
    #   T_1_2: hombro -> brazo, traslación l1 en x + th2
    #   T_2_3: brazo -> antebrazo, traslación l2 en x + th3
    #   T_3_p: antebrazo -> punta (efector final), traslación l3 en x
    T_0_1 = self.tr_h(gamma=pi/2,
                      act=th1)
    T_1_2 = self.tr_h(x = l[0],
                      act=th2)
    T_2_3 = self.tr_h(x = l[1],
                      act=th3)
    T_3_p = self.tr_h(x=l[2])

    # Transformación total de la base al efector final
    T_0_p = T_0_1 * T_1_2 * T_2_3 * T_3_p
    T_0_p = simplify(T_0_p)
    # print(T_0_p[:3, 3])

    # Vector de postura
    # El robot se mueve en el plano XZ, por eso la postura se describe con
    # la posición x, la posición z y la orientación beta = th1 + th2 + th3.
    xi_0_p = Matrix([T_0_p[0, 3],
                     T_0_p[2, 3],
                     th1 + th2 + th3])
    # Jacobiano
    # Derivadas parciales de la postura respecto a cada junta (matriz 3x3).
    # Su inversa permite pasar de velocidades del efector a velocidades de
    # las juntas (cinemática inversa de velocidad).
    J = Matrix([[diff(xi_0_p, th1),
                 diff(xi_0_p, th2),
                 diff(xi_0_p, th3)]])
    J_inv = J.inv()

    # Velocidades del E.F. como variables
    x_dot, z_dot, beta_dot = symbols("x_dot, z_dot, beta_dot")

    # ---- Polinomio de interpolación lambda(t) -------------------------
    # Polinomio de 5º grado que va de 0 a 1; sus coeficientes se calculan
    # en def_tray según el tiempo final deseado.
    # Construir polinomio lambda
    t = symbols("t")
    a_0, a_1, a_2, a_3, a_4, a_5 = symbols("a_0, a_1, a_2, a_3, a_4, a_5")
    lam = a_0 + a_1 * t + a_2 * t**2 + a_3 * t**3 + a_4 * t**4 + a_5 * t**5
    lam_dot = diff(lam, t)
    lam_dot_dot = diff(lam_dot, t)
    #print(lam)
    #print(lam_dot)
    #print(lam_dot_dot)

    # ---- Guardar expresiones simbólicas en el objeto ------------------
    # Almacenar variables en el objeto
    self.th1, self.th2, self.th3 = th1, th2, th3
    self.xi_0_p = xi_0_p
    self.J_inv = J_inv
    self.x_dot, self.z_dot, self.beta_dot = symbols("x_dot, z_dot, beta_dot")
    self.a_0, self.a_1, self.a_2, self.a_3, self.a_4, self.a_5 = a_0, a_1, a_2, a_3, a_4, a_5
    self.t = t
    self.lam, self.lam_dot, self.lam_dot_dot = lam, lam_dot, lam_dot_dot
    pass

  def def_tray(self, t_f:float=2, frec:float=15,
               th_i:tuple[float]=(0.1, 0.1,0.1),
               xi_f:tuple[float]=(0.6, 0.1, 0)):
    """
    Calcula una trayectoria en línea recta del efector final y la convierte
    a posiciones de las juntas.

    Parámetros
    ----------
    t_f  : tiempo total del movimiento [s].
    frec : frecuencia de muestreo [Hz]; define dt = 1/frec y el número de
           muestras = t_f*frec + 1.
    th_i : posición inicial de las juntas (th1, th2, th3) [rad]; en ROS se
           toma del tópico /joint_states.
    xi_f : postura final deseada del efector (x [m], z [m], beta [rad]).

    Resultado (se guarda en el objeto)
    ----------------------------------
    t_m                           : vector de tiempos.
    xi_m, xi_dot_m, xi_dot_dot_m  : posición, velocidad y aceleración del
                                    efector final en cada muestra.
    th_m, th_dot_m, th_dot_dot_m  : posición, velocidad y aceleración de las
                                    juntas en cada muestra.
    """

    # Posición del efector final substituyendo en la postura (m, rad)
    # (cinemática directa evaluada en la posición inicial de las juntas)
    xi_i = self.xi_0_p.subs({self.th1: th_i[0],
                             self.th2: th_i[1],
                             self.th3: th_i[2]})
    # Muestreo y dt
    self.dt = 1.0/frec
    self.muestras = t_f * frec + 1

    # ---- Coeficientes de lambda(t) ------------------------------------
    # Seis condiciones de frontera -> seis coeficientes:
    #   lambda(0)=0, lambda(t_f)=1, velocidades y aceleraciones nulas en
    #   t=0 y t=t_f (arranque y paro suaves).
    #Eq. de restricción para trayectoria
    eq1 = self.lam.subs({self.t: 0})
    eq2 = self.lam.subs({self.t: t_f}) - 1
    eq3 = self.lam_dot.subs({self.t: 0})
    eq4 = self.lam_dot.subs({self.t: t_f})
    eq5 = self.lam_dot_dot.subs({self.t: 0})
    eq6 = self.lam_dot_dot.subs({self.t: t_f})
    solutions = solve((eq1, eq2, eq3, eq4, eq5, eq6),
                  (self.a_0, self.a_1, self.a_2, self.a_3, self.a_4, self.a_5))
    # Sustituyendo solución en polinimio lambda
    lam_s         = self.lam.subs(solutions)
    lam_dot_s     = self.lam_dot.subs(solutions)
    lam_dot_dot_s = self.lam_dot_dot.subs(solutions)
    """
    print("Polinomios lambda con valores sustituidos")
    print(lam_s)
    print(lam_dot_s)
    print(lam_dot_dot_s)
    """

    # ---- Trayectoria en el espacio de la tarea ------------------------
    # xi(t) = xi_i + (xi_f - xi_i) * lambda(t)  -> línea recta de xi_i a xi_f
    # Ecuación de posiciones, velocidades y acc.
    xi_f = Matrix([xi_f[0], xi_f[1], xi_f[2]])
    xi_eq         = xi_i + (xi_f - xi_i) * lam_s
    xi_dot_eq     = (xi_f - xi_i) * lam_dot_s
    xi_dot_dot_eq = (xi_f - xi_i) * lam_dot_dot_s
    # print("Ecuaciones de posición en el tiempo")
    # print(xi_eq)

    # ---- Muestreo del efector final -----------------------------------
    # Arreglos para almacenar muestreo
    # Tiempo
    t_m = Matrix.zeros(1, self.muestras)
    for i in range(self.muestras):
      t_m[i] = self.dt * i
    # Posición, velocidad y aceleración del E.F.
    xi_m         = Matrix.zeros(3, self.muestras)
    xi_dot_m     = Matrix.zeros(3, self.muestras)
    xi_dot_dot_m = Matrix.zeros(3, self.muestras)
    # Muestreo E.F.
    for i in range(self.muestras):
      xi_m[:, i]         = xi_eq.        subs({self.t: t_m[i]})
      xi_dot_m[:, i]     = xi_dot_eq.    subs({self.t: t_m[i]})
      xi_dot_dot_m[:, i] = xi_dot_dot_eq.subs({self.t: t_m[i]})
    print("Posición inicial del EF: ")
    print(xi_m[:, 0])
    print("Posición final del EF: ")
    print(xi_m[:, self.muestras - 1])

    # ---- Cinemática inversa (de velocidad) ----------------------------
    # th_dot = J^-1(th) * xi_dot. En cada muestra se evalúa J^-1 con la
    # posición actual de las juntas, se obtiene th_dot y se integra con
    # Euler: th[i+1] = th[i] + th_dot[i]*dt. La aceleración de las juntas
    # se aproxima con diferencias finitas.
    # Velocidades de las juntas como ecuación
    # No queremos que la punta se desvie ni que pierda su orientación
    th_dot_eq = self.J_inv * Matrix([self.x_dot,
                                     self.z_dot,
                                     self.beta_dot])
    # Posición, velocidad y aceleración de las juntas
    th_m         = Matrix.zeros(3, self.muestras)
    th_dot_m     = Matrix.zeros(3, self.muestras)
    th_dot_dot_m = Matrix.zeros(3, self.muestras)
    # Agregar valor conocido
    th_m[:, 0] = Matrix([th_i[0],
                         th_i[1],
                         th_i[2]])
    #Muestreo de las juntas
    for i in range(self.muestras):
      # Velocidades
      th_dot_m[:, i] = th_dot_eq.subs({
        self.th1: th_m[0, i],
        self.th2: th_m[1, i],
        self.th3: th_m[2, i],
        self.x_dot:    xi_dot_m[0, i],
        self.z_dot:    xi_dot_m[1, i],
        self.beta_dot: xi_dot_m[2, i]})
      th_dot_m[:, i] = th_dot_m[:, i].evalf()
      if i < self.muestras - 1:
        # Posiciones
        th_m[:, i+1] = th_m[:, i] + th_dot_m[:, i] * self.dt
      if not (i == 0):
        # Aceleración
        th_dot_dot_m[:, i-1] = (th_dot_m[:, i] - th_dot_m[:, i-1]) / self.dt

    # ---- Guardar resultados en el objeto ------------------------------
    # Guardar variables en la clase
    # Efector final
    self.xi_m         = xi_m
    self.xi_dot_m     = xi_dot_m
    self.xi_dot_dot_m = xi_dot_dot_m
    # Juntas
    self.th_m         = th_m
    self.th_dot_m     = th_dot_m
    self.th_dot_dot_m = th_dot_dot_m
    # Tiempo
    self.t_m = t_m

  def imp_tray(self):
    """
    Grafica la trayectoria calculada del efector final: x, z y beta contra
    el tiempo (tres subgráficas). Debe llamarse después de def_tray.
    plt.show() detiene la ejecución hasta cerrar la ventana.
    """
    fig, (x_g, z_g, be_g) = plt.subplots(nrows = 1, ncols = 3)
    fig.suptitle("Posiciones del efector final")
    x_g.set_title("x")
    z_g.set_title("z")
    be_g.set_title("beta")
    x_g.plot(self.t_m.T,  self.xi_m[0, :].T, color="RED")
    z_g.plot(self.t_m.T,  self.xi_m[1, :].T, color="green")
    be_g.plot(self.t_m.T, self.xi_m[2, :].T, color=(0,0,1))
    plt.show()
    pass

  def imp_junt(self):
    """
    Grafica la posición de las tres juntas (th1, th2, th3) contra el tiempo.
    Debe llamarse después de def_tray.
    """
    fig, (th1_g, th2_g, th3_g) = plt.subplots(nrows = 1, ncols = 3)
    fig.suptitle("Posiciones de las juntas")
    th1_g.set_title("th1")
    th2_g.set_title("th2")
    th3_g.set_title("th3")
    th1_g.plot(self.t_m.T,  self.th_m[0, :].T, color="RED")
    th2_g.plot(self.t_m.T,  self.th_m[1, :].T, color="green")
    th3_g.plot(self.t_m.T,  self.th_m[2, :].T, color=(0,0,1))
    plt.show()
    pass

  # ---- Funciones auxiliares para transformaciones homogéneas ----------
  def _pos(self, x=0, y=0, z=0):
    """Regresa el vector columna de traslación [x, y, z]^T (3x1)."""
    pos = Matrix([[x],
                  [y],
                  [z]])

    return pos

  def _rot(self, gamma:float=0, beta:float=0, alpha:float=0, act:Symbol=0):
        """
        Regresa la matriz de rotación 3x3 de un marco.

        gamma, beta, alpha : rotaciones fijas alrededor de x, y, z (equivalen
                             a roll, pitch, yaw del atributo rpy del URDF).
        act                : ángulo de la junta (variable), que gira
                             alrededor del eje z local (axis="0 0 1").
        """
        R_x = Matrix([[1,          0,           0],
                      [0, cos(gamma), -sin(gamma)],
                      [0, sin(gamma),  cos(gamma)]])
        R_y = Matrix([[cos(beta),  0, sin(beta)],
                      [        0,  1,         0],
                      [-sin(beta), 0, cos(beta)]])
        R_z = Matrix([[cos(alpha), -sin(alpha), 0],
                      [sin(alpha),  cos(alpha), 0],
                      [         0,           0, 1]])
        R_act = Matrix([[cos(act), -sin(act), 0],
                        [sin(act),  cos(act), 0],
                        [         0,           0, 1]])
        # URDF maneja las rotaciones como zyx, y al final rotación de la junta
        return R_z * R_y * R_x * R_act

  def tr_h(self, x=0, y=0, z=0, gamma:float=0, beta:float=0, alpha:float=0, act:Symbol=0):
    """
    Construye la matriz de transformación homogénea 4x4:

        | R  p |
        | 0  1 |

    con R = _rot(gamma, beta, alpha, act) y p = _pos(x, y, z). Equivale al
    <origin xyz rpy> de una junta del URDF más el giro de la propia junta.
    """
    pos = self._pos(x, y, z)
    rot = self._rot(gamma, beta, alpha, act)
    tr = Matrix.vstack(Matrix.hstack(rot, pos), Matrix([0, 0, 0, 1]).T)
    return tr


def main():
  """Prueba fuera de ROS: calcula la trayectoria por defecto y la grafica."""
  robot = Robot()
  robot.def_tray()
  robot.imp_tray()
  robot.imp_junt()

if __name__ == "__main__":
  main()
