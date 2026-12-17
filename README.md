# Llenado y clasificación automática de botellas con STM32

Tres placas Blue Pill (STM32F103C8T6) coordinan una cinta transportadora, el llenado de botellas y su clasificación por peso. El firmware está escrito en C con STM32 HAL.

**[Ver video del proceso](https://drive.google.com/file/d/16ziQj0htBEQHr0au6mLrFx2Uhjh90Q3G/view?usp=sharing)** · [Informe técnico](Informe%20Proyecto%20MyEP%20-%20Caprioli%2C%20Ortiz.docx) · [Fotos y esquemas](images/)

<img src="images/montaje_completo_1.jpg" alt="Montaje del prototipo de llenado y clasificación" width="680">

## Mi aporte

En este proyecto en equipo desarrollé la línea de pesaje y clasificación, integré la dosificadora al ciclo automático e implementé la comunicación RS-485 entre los tres nodos. Usé IA como apoyo para programar la comunicación.

- [Control de la cinta y clasificación por peso](Proyectos/Cinta_final/Core/Src/main.c) y [lectura de la balanza](Proyectos/Cinta_final/Core/Src/hx711.c).
- [Comandos y eventos del protocolo](Proyectos/maestro_final/Core/Inc/protocolo_rs485.h) y [coordinación del ciclo](Proyectos/maestro_final/Core/Src/main.c).

## Cómo se coordina el ciclo

La cinta avisa al maestro cuando hay una botella en posición. El maestro solicita la dosificación al tanque. Al recibir el evento de llenado completo, habilita el pesaje. La cinta compara el peso con los rangos configurados y usa colas FIFO para accionar los clasificadores a medida que avanzan las botellas.

| Nodo y firmware | Función | Hardware |
| --- | --- | --- |
| [Maestro](Proyectos/maestro_final/Core/Src/main.c) | Interpreta comandos de la PC, consulta eventos y supervisa alarmas y tiempos de respuesta. | [Esquema del maestro](images/Esquema_nodo_maestro.png) |
| [Tanque](Proyectos/tanque_final/Core/Src/main.c) | Mide el nivel con un HC-SR04 y cuenta pulsos del caudalímetro para dosificar el volumen solicitado. | [Esquema del tanque](images/Esquema_nodo_tanque.png) |
| [Cinta](Proyectos/Cinta_final/Core/Src/main.c) | Controla el motor, lee la celda de carga con un HX711 y acciona tres servomotores. | [Esquema de la cinta](images/Esquema_nodo_cinta.png) |

El [protocolo RS-485](Proyectos/maestro_final/Core/Src/rs485.c) usa tramas de 8 bytes. Cada trama contiene inicio, destino, origen, comando, dos bytes de parámetros, CRC-8 y fin. El maestro consulta a los nodos por USART3 y se comunica con la PC por USART1.

## Compilación y prueba de comunicación

1. Abrí un espacio de trabajo nuevo en STM32CubeIDE. En **File → Import → General → Existing Projects into Workspace**, seleccioná la carpeta [Proyectos](Proyectos/) e importá los tres proyectos.
2. Compilá cada proyecto con **Build Project**. Grabá cada placa con el firmware de su nodo mediante ST-LINK y SWD.
3. Verificá las conexiones según los esquemas. Para la prueba inicial mantené desconectada la alimentación de potencia de motores y bombas.
4. Conectá un adaptador USB-UART de 3,3 V al USART1 del maestro. Usá **115200 baudios, 8N1** y terminación CR o LF. Enviá un comando por vez, incluidos los dos puntos.

| Comando | Respuesta esperada |
| --- | --- |
| `:MN` | Estado del maestro, por ejemplo `MAESTRO: INACTIVO` |
| `:TP` | `RX <- TANQUE: PONG CORRECTO` |
| `:CP` | `RX <- CINTA: PONG CORRECTO` |

Estos comandos permiten verificar la comunicación. Para ensayar el ciclo completo también hay que calibrar la balanza y verificar la dosificación con el montaje físico.
