# R65 NOVA

**Two-wheeled self-balancing robot | Experimental control platform**

Plataforma TWIP basada en ESP32, BNO085, encoders, motores DC Namiki y MATLAB. Proyecto de robótica móvil, sistemas embebidos y control multivariable.

## Estado del proyecto

- **v7/R1:** autoequilibrio físico con comunicación USB.
- **R2/R3:** desarrollo experimental de referencias y comunicación Wi-Fi.
- **v8.4:** autoequilibrio inalámbrico y seguimiento de referencias confirmados por el equipo en pruebas físicas; conexión por hotspot y router/Ethernet. Los CSV de las últimas pruebas aún no están publicados.
- **Siguiente etapa:** v9, arquitectura FreeRTOS de doble núcleo.

## Arquitectura

```mermaid
flowchart LR
  H[MATLAB HMI: diseño LQR y referencias] -->|TCP 4215| E[ESP32: estados y LQR local]
  E -->|UDP telemetría| H
  E --> P[DRV8871 / PWM]
  P --> M[Planta TWIP]
  M --> S[BNO085 y encoders]
  S --> E
```

El modelo R01 utiliza seis estados y dos entradas de par ideal. El periodo objetivo de control es 10 ms. La conversión de par a PWM es experimental; no existe realimentación continua de corriente ni un filtro Kalman externo.

## Organización prevista

| Ruta | Contenido |
|---|---|
| control/v8.4 | Firmware ESP32, interfaz MATLAB, modelo R01 y perfiles |
| archive | Versiones históricas v7/R1, R2, R3 y v8 |
| modeling | Modelamiento, Simulink e identificación |
| hardware | CAD, electrónica, PCB y fabricación |
| tests | Protocolos, datos y resultados |
| media | Demostraciones y registro audiovisual |
| docs | Documentación, historial y hoja de ruta |

La importación se realiza por etapas. Esta publicación inicial no constituye todavía un paquete ejecutable completo.

## Demostración

[Video de proyecto en YouTube](https://youtube.com/shorts/TRcPg6yXQDA?feature=share). La identificación exacta del ensayo queda pendiente.

## Seguridad y publicación

Prototipo experimental: operar con retención anticaídas, supervisión y corte físico accesible. No es un vehículo de transporte personal. No se publican credenciales, configuraciones locales ni enlaces privados de Drive. Licencia y derechos de colaboradores pendientes de definir; no se otorga una licencia de distribución en esta entrega.
