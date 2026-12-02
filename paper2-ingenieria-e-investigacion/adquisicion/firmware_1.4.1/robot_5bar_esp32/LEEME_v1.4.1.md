# Firmware 1.4.1 (30 nov 2026) — para el Paper 2

Es el firmware 1.4 (EKF, corrección con IMU y prealimentación por modelo) con tres cambios. **Con la corrección apagada y la prealimentación apagada, los pulsos son idénticos a los de la 1.3 y la 1.4** (verificado en el PC, muestra por muestra).

## Qué cambia

1. **Modelo del servo del Paper 1 por defecto** (identificado después del mantenimiento del 22 nov):
   K = 1.2934 / 1.0566 N·m/rad, B = 0.03156 / 0.05524 N·m·s/rad, ff = 0.500, tau = 0.0257 s.
   Lo usan el EKF y la prealimentación. Ya no hay que mandar `CTL MOD` en cada arranque.
2. **Comando `LAT <eje 1|2> <n>`** para medir la latencia (sesión S8):
   - hace n escalones de ida y vuelta de 1.5° en el eje elegido, con 1.5 s de pausa entre escalones;
   - el LED del **GPIO 2** se enciende justo antes del primer pulso de cada escalón y se apaga al terminar;
   - responde `LAT k eje signo t_us` (t_us en el mismo reloj que las líneas `I` de la IMU);
   - exige cero fijado y robot quieto; `STOP` lo cancela.
3. **Contadores de saturación** al final de la línea `CTL`: `sat` (muestras con la corrección recortada a ±dmax; cuenta también en modo Sombra) y `satff` (ticks con la prealimentación recortada a ±FFMAX). Se reinician al reiniciar la ESP32.

## Cargarlo

1. Arduino IDE, placa **ESP32S3 Dev Module**, la misma configuración de siempre; librería **FastAccelStepper** (gin66).
2. La carpeta debe llamarse `robot_5bar_esp32` y tener el `.ino` y los 5 `.h` juntos.
3. **No** usar *Erase All Flash* (borra la calibración guardada de la BNO055).
4. En el Monitor Serie debe aparecer:
   ```
   OK ready - 5bar ESP32-S3 v1.4.1 (geom 120/180/150 mm)
   CTL modo=0 ley=ALFA alfa=0.300 ... ff=0 ffgan=1.00 ffmax=10.0 sat=0 satff=0
   CTL modelo K=1.2934/1.0566 B=0.03156/0.05524 ff=0.500 tau=0.0257
   ```
5. Cerrar el Monitor Serie antes de abrir la app R5B Lab 0.4.1 (no hay que cambiar la app).

## LED para `LAT` (solo S8)

LED en serie con una resistencia de 220 Ω entre el **GPIO 2** y **GND** (pata larga del LED hacia el GPIO). Sin el LED el firmware funciona igual.

## Validación en el PC

- Cuadrado 200/2000, corrección y prealimentación apagadas: pulsos idénticos a la 1.4 (diferencia 0).
- `LAT 1 2`: 4 escalones de ±1.5°, el robot vuelve exactamente a 90°/90°; `STOP` cancela.
- Simulación del lazo con el modelo del Paper 1 (la planta es el modelo, así que el resultado real será menor): cuadrado 200/2000, contorno RMS 5.9 mm (A) → 0.65 mm (D).
