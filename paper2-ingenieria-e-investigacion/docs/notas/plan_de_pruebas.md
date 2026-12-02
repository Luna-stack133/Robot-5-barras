# Paper 2 (control inercial, Ingeniería e Investigación) — plan de pruebas (30 nov 2026)

- Título sugerido por el docente: *Active Vibration Suppression in a Parallel-SCARA Robot Using Single-IMU State Estimation and Pulse-Commanded Servomotors*. Manuscrito en inglés ≤ 6000 palabras contando todo.
- Hipótesis: H1 IMU mejora sobrepaso y asentamiento; H2 prealimentación mejora el recorrido pero es sensible al modelo; H3 combinadas sin sesgo estático.
- DOE: FF × IMU × carga (0 / **100 g**, la pesa de S4 del Paper 1; la guía sugiere 150–250 g, se declara) × tarea (cuadrado 200/2000 / transferencia X-Y 10 ciclos (0,180)↔(150,250) a 100/1000) × n = 4 = 64 corridas. Bloque = carga + tarea + 4 estrategias (A base, B FF, C IMU, D FF+IMU) en orden aleatorio; 16 bloques. S6: bloques 1–8 empezando sin carga; S7: 9–16 empezando con carga.
- Asentamiento: primera entrada a la banda que se mantiene ≥ 0,2 s. Métricas principales: asentamiento ±1 mm y sobrepaso (H1), contorno RMS (H2), error estático y RP (H3). Estadística: modelo factorial con bloque.
- Sesiones: S5 verificación (firmware 1.4.1, validación EKF en Sombra con video, rampa de α con golpes, piloto de prealimentación con ganancia 0,5 → 1,0; decisión de ganancia fija), S6 y S7 DOE, S8 círculos A/C (100/1000 y 200/2000, n = 4) + latencia con LED en GPIO 2 a 240 fps.
- Firmware 1.4.1 = 1.4 + modelo del Paper 1 por defecto (K 1.2934/1.0566, B 0.03156/0.05524, ff 0.5, τ 0.0257) + comando `LAT <eje> <n>` (LED en GPIO 2, escalones de ±1.5°, 1.5 s de pausa) + contadores `sat`/`satff` en la línea CTL. Con todo apagado, pulsos idénticos a la 1.4. App R5B Lab 0.4.1 sin cambios.
- La sesión del 15 nov es piloto pre-mantenimiento; no entra al DOE.
