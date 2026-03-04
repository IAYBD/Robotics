import matplotlib.pyplot as plt
import numpy as np


# Genera una matriz de transformación homogénea 4x4 usando los parámetros de Denavit-Hartenberg (DH).
# Cada eslabón del robot se describe con 4 parámetros:
# θ (theta) → rotación alrededor del eje Z
# d → desplazamiento a lo largo del eje Z
# a → longitud del eslabón (a lo largo de X)
# α (alpha) → rotación alrededor del eje X
# En tu brazo planar 2 DOF:
# d = 0
# α = 0
# Solo cambian θ y a (longitud del eslabón)
def transformation_matrix(theta, d, a, alpha):
    """
    Genera una matriz de transformación homogénea
    usando los parámetros de Denavit-Hartenberg.
    """
    return np.array([
        [np.cos(theta), -np.sin(theta)*np.cos(alpha),  np.sin(theta)*np.sin(alpha), a*np.cos(theta)],
        [np.sin(theta),  np.cos(theta)*np.cos(alpha), -np.cos(theta)*np.sin(alpha), a*np.sin(theta)],
        [0,              np.sin(alpha),               np.cos(alpha),              d],
        [0,              0,                           0,                          1]
    ])


# Calcula la cinemática directa del brazo.
# La cinemática directa responde a: Si conozco los ángulos de las articulaciones, ¿dónde está el efector final?
# Crea las matrices individuales
# T1 → transformación del eslabón 1
# T2 → transformación del eslabón 2
# 2️ Multiplica matrices
# En robótica SIEMPRE se multiplican matrices para avanzar desde la base hasta el efector final.
def direct_kinematics(theta1, theta2, L1, L2):
    """
    Calcula la posición final del efector final
    para un brazo robótico de 2 DOF.
    """

    # Parámetros DH
    T1 = transformation_matrix(theta1, 0, L1, 0)
    T2 = transformation_matrix(theta2, 0, L2, 0)

    # Transformación total
    total_T = np.dot(T1, T2)

    # Posición final
    position = total_T[0:3, 3]

    return total_T, position

def draw_arm(theta1, theta2, L1, L2, case):

    # Posición articulación 1
    x1 = L1 * np.cos(theta1)
    y1 = L1 * np.sin(theta1)

    # Posición efector final
    x2 = x1 + L2 * np.cos(theta1 + theta2)
    y2 = y1 + L2 * np.sin(theta1 + theta2)

    plt.figure()
    plt.plot([0, x1], [0, y1], marker='o')
    plt.plot([x1, x2], [y1, y2], marker='o')

    plt.title(f"Brazo 2 DOF - Caso {case}")
    plt.xlabel("X")
    plt.ylabel("Y")
    plt.grid()
    plt.axis("equal")
    plt.xlim(-4, 4)
    plt.ylim(-4, 4)

    plt.show()

if __name__ == "__main__":

    L1 = 2
    L2 = 1.5

    cases = [ # Coordenadas en radianes
        (0, 0),
        (np.pi/4, np.pi/4),
        (np.pi/2, -np.pi/4),
        (np.pi/3, np.pi/6)
    ]

    for i, (t1, t2) in enumerate(cases):
        T, pos = direct_kinematics(t1, t2, L1, L2)
        
        print("\n-----------------------------")
        print(f"CASO {i+1}")
        print(f"Theta1 = {np.degrees(t1):.2f} grados")
        print(f"Theta2 = {np.degrees(t2):.2f} grados")
        print("\nMatriz de Transformación Total:")
        print(T)
        print("\nPosición final (x, y, z):")
        print(pos)

        draw_arm(t1, t2, L1, L2, i+1)