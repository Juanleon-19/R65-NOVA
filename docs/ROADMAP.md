# Hoja de ruta aprobada

| Versión | Entrega | Criterio de aceptación |
|---|---|---|
| v8.4 | Wi-Fi y referencias | Hito funcional confirmado; archivar CSV, video y perfil |
| v9 | FreeRTOS / dual core | Control y red separados, un único propietario PWM, colas seguras; comparar jitter, deadline misses, fallos y RMS con v8.4 |
| v10 | Operación continua supervisada | Máquina de estados, parada física, watchdog, pérdida de red, registro periódico, sin autoarmado |
| v11 | Modelo inverso de actuación | Identificación por motor, compensación tensión/velocidad, validación de par; corriente permanente si viable |
| v12 | Control avanzado | LQI, MPC, NMPC; simulación y comparación experimental reproducible con LQR |
| v13 | Navegación | Odometría XY, trayectorias, interfaz móvil/iPhone, límites de referencia |
| v14 | Autonomía | Modelo de contacto, autoenderezamiento, transición segura al equilibrio |

Mantener el LQR de referencia. No introducir Kalman externo salvo evidencia de necesidad. Validar cada fase por separado. Los controladores avanzados, FreeRTOS y operación continua aún no se consideran implementados.
