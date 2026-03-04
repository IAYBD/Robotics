import numpy as np

def inverse_kinematics(x, y, L1, L2):
    """
    Calcula los ángulos theta1 y theta2 necesarios
    para que el efector final alcance la posición (x, y).

    Parámetros:
    x, y -> posición deseada
    L1, L2 -> longitudes de los eslabones

    Retorna:
    theta1, theta2 (en radianes)
    """

    # Distancia al punto objetivo
    r2 = x**2 + y**2

    # Cálculo de cos(theta2) usando ley del coseno
    cos_theta2 = (r2 - L1**2 - L2**2) / (2 * L1 * L2)

    # Verificación de alcanzabilidad
    if abs(cos_theta2) > 1:
        return None, None  # Punto fuera del espacio de trabajo

    # Solución "codo abajo"
    sin_theta2 = np.sqrt(1 - cos_theta2**2)
    theta2 = np.arctan2(sin_theta2, cos_theta2)

    # Cálculo de theta1
    k1 = L1 + L2 * cos_theta2
    k2 = L2 * sin_theta2

    theta1 = np.arctan2(y, x) - np.arctan2(k2, k1)

    return theta1, theta2

if __name__ == "__main__":

    # Longitudes del brazo
    L1 = 2
    L2 = 1.5

    # Radio máximo alcanzable
    max_reach = L1 + L2

    print("------------------------------------------------------------")
    print("  x        y        Theta1 (deg)     Theta2 (deg)")
    print("------------------------------------------------------------")

    count = 0

    while count < 10:
        # Generar punto aleatorio dentro del espacio alcanzable
        x = np.random.uniform(-max_reach, max_reach)
        y = np.random.uniform(-max_reach, max_reach)

        # Verificar que esté dentro del círculo de trabajo
        if x**2 + y**2 <= max_reach**2:

            theta1, theta2 = inverse_kinematics(x, y, L1, L2)

            if theta1 is not None:

                print(f"{x: .3f}   {y: .3f}     "
                      f"{np.degrees(theta1): .3f}        "
                      f"{np.degrees(theta2): .3f}")

                count += 1

    print("------------------------------------------------------------")