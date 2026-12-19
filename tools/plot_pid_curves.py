import csv
import sys
import time
import matplotlib.pyplot as plt
import serial

PORT = "COM16"          # Cambia a tu puerto (ej. COM4 o /dev/ttyUSB0)
BAUD = 115200
JOINT = 0              # 0: Base
SETPOINT = 180.0       # De 0° (origen tras reset) a 180°
MAX_SAFE_DEG = 185.0   # Corte extra por si se pasa del giro previsto
DURATION_S = 6.0       # Segundos de grabación
OUT_PREFIX = "pid_joint_0_0_to_180"


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else PORT
    times_s, setpoints, angles = [], [], []
    t0 = None

    with serial.Serial(port, BAUD, timeout=1) as ser:
        time.sleep(2.0)  # Espera breve tras abrir el Mega
        ser.reset_input_buffer()

        # Seleccionar Base, activar telemetría (m1) y lanzar escalón a 180°
        ser.write(f"e{JOINT}\n".encode())
        time.sleep(0.1)
        ser.write(b"m1\n")
        time.sleep(0.1)
        ser.write(f"s{SETPOINT}\n".encode())

        start_wall = time.monotonic()
        while time.monotonic() - start_wall < DURATION_S:
            raw = ser.readline().decode("utf-8", errors="ignore").strip()
            if not raw:
                continue
            parts = raw.split(",")
            if len(parts) != 3:
                continue
            try:
                t_ms = float(parts[0])
                sp = float(parts[1])
                ang = float(parts[2])
            except ValueError:
                continue

            if t0 is None:
                t0 = t_ms
            times_s.append((t_ms - t0) / 1000.0)
            setpoints.append(sp)
            angles.append(ang)

            if abs(ang) > MAX_SAFE_DEG:
                print("Corte de seguridad: se superó el margen de 180°.")
                break

        # Apagar telemetría y soltar/parar motores al terminar
        ser.write(b"m0\n")
        time.sleep(0.05)
        ser.write(b"x\n")

    if not times_s:
        print("No se recibieron tramas 'ms,consigna,angulo'. Revisa el puerto o el sketch.")
        return

    csv_path = f"{OUT_PREFIX}.csv"
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["time_s", "setpoint_deg", "angle_deg"])
        writer.writerows(zip(times_s, setpoints, angles))

    plt.figure(figsize=(8, 4.5))
    plt.plot(times_s, setpoints, "--", label="Setpoint (deg)")
    plt.plot(times_s, angles, label="Measured angle (deg)")
    plt.title("PID Step Response — Base (0° to 180°)")
    plt.xlabel("Time (s)")
    plt.ylabel("Angle (deg)")
    plt.grid(True, linestyle=":", alpha=0.6)
    plt.legend()
    plt.tight_layout()

    png_path = f"{OUT_PREFIX}.png"
    plt.savefig(png_path, dpi=300)
    print(f"Guardados: {csv_path} y {png_path}")


if __name__ == "__main__":
    main()