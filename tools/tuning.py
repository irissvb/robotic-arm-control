import time
import json
import serial
import numpy as np
import optuna

# =====================================================================
# CONFIGURACIÓN DEL ENSAYO (FASE 2: REFINAMIENTO DE RANGO COMPLETO)
# =====================================================================
PUERTO_SERIE = "COM5"      # Windows: "COM3", "COM4"... | Linux/Mac: "/dev/ttyACM0"
BAUDIOS = 115200

EJE_OBJETIVO = 2           # 0: Base, 1: Hombro, 2: Codo
N_TRIALS = 15              # 15 ensayos bastan al partir de los parámetros ganadores

# Semilla inicial obtenida en la Fase 1
PARAMETROS_INICIALES = {
    1: {"Kp": 0.9834, "Ki": 0.2779, "Kd": 0.1257},  # Hombro (Fase 1)
    2: {"Kp": 0.6000, "Ki": 0.1500, "Kd": 0.004},  # Codo (base inicial)
    0: {"Kp": 0.8000, "Ki": 0.2000, "Kd": 0.0500},  # Base (base inicial)
}

# Rangos de búsqueda acotados alrededor de la semilla para cada eje
RANGOS_BUSQUEDA = {
    1: {"Kp": (0.65, 1.25), "Ki": (0.00, 0.35), "Kd": (0.00, 0.25)},
    2: {"Kp": (0.20, 1.40), "Ki": (0.00, 0.35), "Kd": (0.00, 0.25)},
    0: {"Kp": (0.20, 1.40), "Ki": (0.00, 0.35), "Kd": (0.00, 0.25)},
}

# Trayectorias de entrenamiento de rango completo: (angulo_destino, duracion_seg)
TRAYECTORIAS = {
    1: [  # Hombro: zona lineal limpia sin riesgo de bloqueo ni golpe
        (26.0, 2.5),
        (80.0, 2.5),
        (60.0, 2.0),
        (40.0, 1.8),
    ],
    2: [  # Codo: abajo (250°), arriba (140°), horizontal (200°) y paso corto (185°)
        (220.0, 2.8),
        (160.0, 3.0),
        (200.0, 2.2),
        (185.0, 1.8),
    ],
    0: [  # Base: origen (0°), giro amplio (180°), centro (90°) y paso corto (110°)
        (0.0, 2.5),
        (180.0, 3.0),
        (90.0, 2.2),
        (110.0, 1.8),
    ],
}


class BrazoRoboticoClient:
    def __init__(self, puerto, baudios):
        self.ser = serial.Serial(puerto, baudios, timeout=0.05)
        time.sleep(2.2)  # Esperar reinicio del Arduino Mega al abrir el puerto
        self.ser.reset_input_buffer()

    def enviar_cmd(self, cmd):
        self.ser.write(("\n" + cmd + "\n").encode("utf-8"))
        self.ser.flush()
        time.sleep(0.08)

    def grabar_salto(self, objetivo, duracion_seg):
        """Envía una consigna y graba (tiempo_s, consigna, angulo) durante duracion_seg."""
        self.ser.reset_input_buffer()
        self.enviar_cmd("m1")
        self.enviar_cmd(f"s{objetivo:.2f}")

        datos = []
        t0 = time.time()
        t_origen_ms = None

        while (time.time() - t0) < duracion_seg:
            linea = self.ser.readline().decode("utf-8", errors="ignore").strip()
            if not linea:
                continue
            partes = linea.split(",")
            if len(partes) == 3:
                try:
                    t_ms = float(partes[0])
                    sp = float(partes[1])
                    ang = float(partes[2])
                    if t_origen_ms is None:
                        t_origen_ms = t_ms
                    datos.append(((t_ms - t_origen_ms) / 1000.0, sp, ang))
                except ValueError:
                    pass

        self.enviar_cmd("m0")
        return np.array(datos)

    def detener(self):
        self.enviar_cmd("m0")
        self.enviar_cmd("x")
        self.ser.close()


def calcular_coste_movimiento(datos, ang_ini, ang_fin):
    """
    Evalúa la calidad del tramo (menor es mejor):
    - ITAE: premia llegar rápido y mantener error mínimo.
    - Sobreimpulso (rebote): penalización severa si cruza el objetivo.
    - Oscilación final: penaliza inversiones de sentido en el último 40% del tiempo.
    """
    if len(datos) < 15:
        return 1e6

    t = datos[:, 0]
    ang = datos[:, 2]
    direccion = 1.0 if ang_fin > ang_ini else -1.0
    recorrido = abs(ang_fin - ang_ini)

    # 1. Error integral ponderado por tiempo (ITAE) normalizado por recorrido
    error_abs = np.abs(ang_fin - ang)
    itae = np.trapezoid(t * error_abs, t) / max(recorrido, 1.0)

    # 2. Sobreimpulso / rebote más allá de la consigna
    exceso = (ang - ang_fin) * direccion
    max_rebote = max(0.0, float(np.max(exceso)))

    # 3. Estabilidad en el tramo de frenada (último 40% del tiempo)
    idx_final = int(len(ang) * 0.6)
    tramo_final = ang[idx_final:]
    vel_final = np.diff(tramo_final)
    cambios_sentido = np.sum(np.diff(np.sign(vel_final)) != 0)
    error_estacionario = float(np.mean(np.abs(ang_fin - tramo_final)))

    coste = (
        1.0 * itae
        + 12.0 * (max_rebote ** 1.5)
        + 2.5 * error_estacionario
        + 0.4 * cambios_sentido
    )
    return coste


def main():
    if EJE_OBJETIVO not in TRAYECTORIAS:
        raise ValueError(f"EJE_OBJETIVO inválido: {EJE_OBJETIVO}. Usa 0, 1 o 2.")

    puntos_ruta = TRAYECTORIAS[EJE_OBJETIVO]
    semilla = PARAMETROS_INICIALES[EJE_OBJETIVO]
    rangos = RANGOS_BUSQUEDA[EJE_OBJETIVO]

    robot = BrazoRoboticoClient(PUERTO_SERIE, BAUDIOS)
    robot.enviar_cmd(f"e{EJE_OBJETIVO}")

    # Posicionar suavemente en el punto de inicio usando la semilla conocida
    robot.enviar_cmd(f"p{semilla['Kp']:.4f}")
    robot.enviar_cmd(f"i{semilla['Ki']:.4f}")
    robot.enviar_cmd(f"d{semilla['Kd']:.4f}")
    print(f"Posicionando eje {EJE_OBJETIVO} en punto inicial ({puntos_ruta[0][0]}°)...")
    robot.grabar_salto(puntos_ruta[0][0], 3.0)

    def objective(trial):
        kp = trial.suggest_float("Kp", rangos["Kp"][0], rangos["Kp"][1])
        ki = trial.suggest_float("Ki", rangos["Ki"][0], rangos["Ki"][1])
        kd = trial.suggest_float("Kd", rangos["Kd"][0], rangos["Kd"][1])

        robot.enviar_cmd(f"p{kp:.4f}")
        robot.enviar_cmd(f"i{ki:.4f}")
        robot.enviar_cmd(f"d{kd:.4f}")

        costes = []
        ang_actual = puntos_ruta[0][0]
        secuencia = puntos_ruta[1:] + [puntos_ruta[0]]

        for destino, duracion in secuencia:
            datos = robot.grabar_salto(destino, duracion)
            c = calcular_coste_movimiento(datos, ang_actual, destino)
            costes.append(c)
            ang_actual = destino

        coste_medio = float(np.mean(costes))
        peor_tramo = float(np.max(costes))
        coste_total = 0.7 * coste_medio + 0.3 * peor_tramo

        trial.set_user_attr("peor_tramo", round(peor_tramo, 3))
        trial.set_user_attr("tramos", [round(x, 2) for x in costes])
        return coste_total

    try:
        optuna.logging.set_verbosity(optuna.logging.WARNING)
        study = optuna.create_study(direction="minimize")

        # Trial 1 ejecuta exactamente los parámetros ganadores de la Fase 1
        study.enqueue_trial(semilla)

        print(f"Iniciando Fase 2 en Eje {EJE_OBJETIVO} ({N_TRIALS} trials) desde semilla {semilla}...")
        for i in range(N_TRIALS):
            study.optimize(objective, n_trials=1)
            t = study.trials[-1]
            print(
                f"Trial {i+1:02d}/{N_TRIALS} | Coste: {t.value:6.3f} "
                f"(Peor tramo: {t.user_attrs['peor_tramo']}) | "
                f"Kp={t.params['Kp']:.4f}, Ki={t.params['Ki']:.4f}, Kd={t.params['Kd']:.4f}"
            )

        best = study.best_params
        resultado = {
            "eje": EJE_OBJETIVO,
            "Kp": round(best["Kp"], 4),
            "Ki": round(best["Ki"], 4),
            "Kd": round(best["Kd"], 4),
            "coste_minimo": round(study.best_value, 4),
        }

        archivo_salida = f"pid_optimo_eje_{EJE_OBJETIVO}_fase2.json"
        with open(archivo_salida, "w", encoding="utf-8") as f:
            json.dump(resultado, f, indent=2)

        print("\n========================================================")
        print(f"MEJORES PARÁMETROS FINALES PARA EJE {EJE_OBJETIVO}:")
        print(f"  Kp = {resultado['Kp']}")
        print(f"  Ki = {resultado['Ki']}")
        print(f"  Kd = {resultado['Kd']}")
        print(f"  Coste mínimo: {resultado['coste_minimo']}")
        print(f"  Guardado en: {archivo_salida}")
        print("========================================================")

        # Aplicar los parámetros ganadores y llevar el eje a posición neutra
        robot.enviar_cmd(f"p{resultado['Kp']}")
        robot.enviar_cmd(f"i{resultado['Ki']}")
        robot.enviar_cmd(f"d{resultado['Kd']}")
        robot.grabar_salto(puntos_ruta[2][0], 2.5)

    except KeyboardInterrupt:
        print("\nOptimización detenida por el usuario (Ctrl+C).")
    finally:
        robot.detener()


if __name__ == "__main__":
    main()