import sys, time
import serial
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

PUERTO = sys.argv[1] if len(sys.argv) > 1 else "COM5"   # cambia a tu puerto
BAUD = 250000
ARCHIVO = "lazo_abierto.csv"
POLOS = 7

# ---------- 1. Captura ----------
print(f"Abriendo {PUERTO}... (la placa se reinicia y arranca el ensayo)")
ser = serial.Serial(PUERTO, BAUD, timeout=2)
lineas = []
inicio = False
t_ini = time.time()
while time.time() - t_ini < 60:
    linea = ser.readline().decode(errors="ignore").strip()
    if linea.startswith("t_ms"):
        inicio = True
    if not inicio or not linea:
        continue
    if linea == "FIN":
        break
    lineas.append(linea)
ser.close()

if len(lineas) < 10:
    sys.exit("No llegaron datos. ¿Puerto correcto? ¿Monitor serie cerrado?")

with open(ARCHIVO, "w") as f:
    f.write("\n".join(lineas))
print(f"{len(lineas)-1} muestras guardadas en {ARCHIVO}")

# ---------- 2. Análisis ----------
df = pd.read_csv(ARCHIVO)
df["t"] = df.t_ms / 1000.0
df["err_vel"] = df.vel_obj - df.vel_med
df["err_ang_deg"] = np.degrees(df.err_ang)            # grados mecánicos
df["err_ang_elec"] = df.err_ang_deg * POLOS           # grados eléctricos

vmax = df.vel_obj.max()
mant = df[df.vel_obj >= 0.98 * vmax]                  # tramo de velocidad constante

if mant.vel_med.mean() < 0:
    print("AVISO: la velocidad medida es negativa. Pon SENTIDO = -1.0 en el sketch.")

print("\n--- Resultados en el tramo de velocidad constante ---")
print(f"Velocidad objetivo : {vmax:.2f} rad/s")
print(f"Velocidad media    : {mant.vel_med.mean():.3f} rad/s")
print(f"Error vel. medio   : {mant.err_vel.mean():.3f} rad/s")
print(f"Desv. típica vel.  : {mant.vel_med.std():.3f} rad/s")
print(f"Error ángulo máx.  : {df.err_ang_deg.abs().max():.1f}° mecánicos "
      f"({df.err_ang_elec.abs().max():.0f}° eléctricos)")
print(f"Error ángulo final : {df.err_ang_deg.iloc[-1]:.1f}° mecánicos")

# ---------- 3. Gráficas ----------
fig, ax = plt.subplots(3, 1, figsize=(10, 9), sharex=True)

ax[0].plot(df.t, df.vel_obj, "--", label="Objetivo")
ax[0].plot(df.t, df.vel_med, label="Medida (sensor)", alpha=0.8)
ax[0].set_ylabel("Velocidad [rad/s]")
ax[0].legend(); ax[0].grid(True)
ax[0].set_title("Lazo abierto: velocidad")

ax[1].plot(df.t, df.err_vel, color="tab:red")
ax[1].axhline(0, color="k", lw=0.5)
ax[1].set_ylabel("Error vel. [rad/s]")
ax[1].grid(True)

ax[2].plot(df.t, df.err_ang_deg, color="tab:purple")
ax[2].axhline(0, color="k", lw=0.5)
ax[2].set_ylabel("Error ángulo [° mec.]")
ax[2].set_xlabel("Tiempo [s]")
ax[2].grid(True)

plt.tight_layout()
plt.savefig("lazo_abierto.png", dpi=150)
plt.show()