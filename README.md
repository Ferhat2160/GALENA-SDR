# GALENA SDR

![GALENA SDR funcionando en una Malahit DSP1](docs/img/radio_real.jpg)

Firmware libre y personal para el receptor **Malahit DSP1** (microcontrolador STM32H743), con una interfaz táctil rehecha, más herramientas de recepción y un conjunto amplio de decodificadores digitales.

Construido a partir de [Cooee.SDR](NOTICE.md), de VK3TR, y se distribuye bajo **GPLv3**. Los créditos completos y las licencias de terceros están en [`NOTICE.md`](NOTICE.md) y al final de este documento.

> **Aviso.** Este es un proyecto personal, sin garantía y sin relación con malahiteam. Grabar un firmware distinto puede dejar la radio inutilizable si algo sale mal. Haz siempre un respaldo del firmware de fábrica antes de instalar nada (ver [Respaldar el firmware de fábrica](#respaldar-el-firmware-de-fábrica)).

## Contenido

- [Capturas](#capturas)
- [Qué ofrece](#qué-ofrece)
- [Cómo se usa](#cómo-se-usa)
- [Hardware](#hardware)
- [Instalar el firmware](#instalar-el-firmware)
- [Compilar desde el código](#compilar-desde-el-código)
- [Consola USB](#consola-usb)
- [Pruebas en el PC](#pruebas-en-el-pc)
- [Estructura del repositorio](#estructura-del-repositorio)
- [Estado del proyecto](#estado-del-proyecto)
- [Créditos y licencias](#créditos-y-licencias)

## Capturas

### En la radio real

![Decodificación SSTV real del satélite UMKA-1 en 437.625 MHz](docs/img/sstv_real.jpg)

Decodificación real de SSTV (modo Robot 36) en 437.625 MHz, con el decodificador del propio firmware y la imagen ya recibida en pantalla. Es una transmisión del satélite UMKA-1, en un pase bajo (elevación máxima de unos 35°), recibida con una antena Yagi de 5 elementos y un LNA.

![Decodificador FT8 en el mapa mundi](docs/img/mapa_ft8_real.jpg)

Mapa mundi con una estación decodificada por el decodificador FT8 del firmware en 7.074 MHz: el mapa marca su posición (por locator), con la distancia y el rumbo desde tu QTH.

### Del simulador

Imágenes generadas con el simulador de pantalla del repositorio (`host/test_ui`), con datos de ejemplo: el espectro, la cascada y los mensajes son sintéticos. Son 480x320 píxeles, igual que la pantalla de la radio.

| | |
|---|---|
| ![Pantalla principal](docs/img/principal.png) | ![Frecuencia coloreada por propagación](docs/img/frecuencia_propagacion.png) |
| Pantalla principal | Frecuencia coloreada según la propagación |
| ![Menú HARD](docs/img/menu_hard.png) | ![Menú AUDIO](docs/img/menu_audio.png) |
| Menú HARD | Menú AUDIO |
| ![Menú NOISE](docs/img/menu_noise.png) | ![Menú VISUAL](docs/img/menu_visual.png) |
| Menú NOISE | Menú VISUAL |
| ![Menú MODE](docs/img/menu_mode.png) | ![Menú TOOLS](docs/img/menu_tools.png) |
| Menú MODE | Menú TOOLS |
| ![Bandas](docs/img/menu_band.png) | ![Modo fácil](docs/img/modo_facil.png) |
| Bandas | Modo fácil |
| ![Propagación](docs/img/propagacion.png) | ![Mapa mundi](docs/img/mapa_mundi.png) |
| Propagación | Mapa mundi con propagación |
| ![Satélites](docs/img/satelites.png) | ![Tema alternativo](docs/img/tema_alternativo.png) |
| Satélites | Otro tema de color |

## Qué ofrece

### Recepción

- Sintonía de 100 kHz a 2 GHz. El panorama abarca unos 160 kHz a zoom x1, y tiene zoom x2 y x4.
- Modos **AM** (con preajuste de radiodifusión), **LSB**, **USB**, **NFM**, **WFM**, **CW** y **SAM**.
- Pasos de sintonía de 10 Hz, 100 Hz, 1 kHz, 5 kHz, 9 kHz, 10 kHz y 100 kHz.
- Filtro de paso de banda ajustable, con preajustes (estrecho, normal, ancho) para cada modo y desplazamiento de la banda de paso (PBT).
- Control de ganancia completo: preamplificador, atenuador, ganancia de RF, reducción de ganancia del LNA y del mezclador, y detección de sobrecarga.
- Corrección de frecuencia del oscilador de referencia y desplazamiento de FI para apartar la señal de espurias internas.
- WFM estéreo y decodificación **RDS** completa (nombre de emisora, RadioText, tipo de programa, frecuencias alternativas, reloj de la emisora), con recuperación de bloques dañados.
- Squelch normal y adaptativo.

### Audio y reducción de ruido

- AGC con modos rápido, medio, lento y largo, límite de AGC y ganancia manual.
- Ecualizador con preajustes: suave, live, club, rock, bajos, jazz, pop y voz.
- Supresor de impulsos (NB) con interpolación y umbral ajustable.
- Reducción de ruido (NR) con **ocho modelos**: clásico, sustracción, LSA, estadístico mínimo, impulsivo, voz, el original de fábrica y **NEURAL** (red neuronal de Cooee.SDR, VK3TR).
- Notch automático y notch manual con frecuencia ajustable.
- Preajustes de ruido que combinan los ajustes anteriores.
- Reducción de EMI: baja la frecuencia de actualización de la pantalla cuando no hay actividad, para disminuir las interferencias que genera.
- Salida por auriculares, altavoz o ambos, y modo de tarjeta de sonido USB.

### Pantalla y espectro

- Pantalla de 480x320 con **espectro y cascada** (waterfall).
- La pantalla principal muestra la frecuencia centrada, un medidor S en barra, la lectura de SNR o dBm, la banda, el decodificador activo y el ancho del panorama en kHz.
- La **frecuencia cambia de color según la propagación**. En HF (de 1,6 a 30 MHz), con la hora puesta, usa el estado de su banda: verde (buena), amarillo (regular), rojo (mala) o gris (cerrada). Fuera de HF (FM, aire, VHF, UHF) se muestra en azul, que significa servicio local. Son los mismos colores de los mosaicos de BAND y del mapa. Se puede desactivar con el ajuste *Freq color*.
- Seis temas de color: GALENA, CLASSIC (aspecto plano de fábrica), AMBER, NEON, DAY (para sol directo) y NIGHT (rojo, para conservar la visión nocturna).
- Espectro configurable: promedio, nivel máximo y mínimo, paleta de colores, relleno, línea, picos, rejilla, y retardo y ganancia de la cascada.
- Brillo mínimo y máximo, atenuación por inactividad y apagado de pantalla.

### Decodificadores

| Decodificador | Qué recibe |
|---|---|
| **CW** | Telegrafía |
| **RTTY** | Baudios, desplazamiento e inversión ajustables |
| **FT8 / FT4** | Modos digitales de aficionados (con sincronización por reloj) |
| **WSPR** | Balizas de propagación |
| **SONDE** | Radiosondas RS41 |
| **HORUS** | Telemetría de globos de gran altitud |
| **APRS** | Paquetes de posición y mensajes (incluye Mic-E) |
| **AIS** | Barcos en VHF marino |
| **POCSAG** | Buscapersonas |
| **SSTV** | Imágenes: Robot 36/72, Martin M1/M2, Scottie S1/S2/DX y PD 50 a PD 290 |
| **MESH** | Meshtastic (LoRa), solo recepción |
| **NAVTEX** | Avisos marítimos |
| **WEFAX** | Cartas meteorológicas por fax |
| **LRPT** | Imágenes de los satélites Meteor-M N2-3 / N2-4 (137,100 / 137,900 MHz). Experimental |

### Herramientas

- **Escáner** con rango, nivel de umbral y tiempo de espera.
- **Memorias**: 50 celdas en 5 páginas.
- **Propagación por banda**: mosaicos de colores que indican qué bandas están abiertas, según la hora, tu ubicación y el flujo solar (SFI) que introduzcas.
- **Mapa mundial** con la zona de día y noche, y una capa opcional de propagación para la banda elegida.
- **Satélites** con seguimiento y corrección Doppler (hasta 8, cargados desde el PC).
- **Registro de escucha** de las frecuencias que anotes.
- **Reloj** UTC con zona horaria, necesario para FT8, FT4 y WSPR.
- **Aviso de batería baja** y lectura de tensión y carga.

### Modo fácil y modo experto

- **Modo experto**: los seis menús de siempre (HARD, AUDIO, VISUAL, NOISE, MODE y BAND) con todos los ajustes.
- **Modo fácil**: cinco pantallas (LISTEN, TUNE, SOUND, SCREEN y MORE) con botones grandes y nombres claros. LISTEN ofrece las bandas habituales (radio FM y AM, onda corta, aviones, barcos, PMR, CB y radioaficionados) coloreadas según la propagación. Se puede cambiar de modo en cualquier momento.
- **Asistente de primera configuración**: pregunta la ubicación, la hora, el tema y el modo de uso la primera vez.

### Energía

- Pulsación corta del botón de encendido: apaga o enciende la pantalla (la radio sigue funcionando).
- Pulsación larga (1,5 s): **suspensión profunda** o apagado, a elegir en el ajuste *Power hold*.
- Dos velocidades de CPU para ahorrar batería.
- La suspensión profunda apaga la radio de verdad (unos 0,4 mA).
- Icono de batería con rayo mientras carga por USB, y voltaje que se actualiza rápido.

## Cómo se usa

**Desde la pantalla principal**

| Acción | Efecto |
|---|---|
| Tocar un indicador de la franja superior (SQL, NB, NR, AGC, ANT, PRE) | Activa o cambia esa función |
| Tocar el modo o el filtro | Abre el menú de modo o edita el filtro y el PBT |
| Tocar la frecuencia | Abre el teclado para escribirla |
| Tocar el bloque S/SNR | Alterna entre SNR y dBm |
| Tocar la barra del medidor S | Abre el menú HARD |
| Tocar el espectro | Sintoniza la señal tocada |
| Arrastrar sobre la escala de frecuencia | Sintoniza arrastrando |
| Tocar la cascada | Cambia el zoom (x1, x2, x4) |
| Tocar el texto decodificado | En FT8/FT4 abre la lista de los últimos 50 llamados; en los demás lo borra |
| Botones inferiores | HARD, AUDIO, VISUAL, NOISE, MODE y BAND |

Hay dos codificadores rotativos: uno para sintonizar y otro para el volumen. En un menú, el codificador de volumen edita el valor del ajuste seleccionado. El sentido de giro de cada uno se puede invertir en HARD (*EN1 reverse* y *EN2 reverse*). Para codificadores desgastados o de poca calidad existe el ajuste *Enc filter* (TOOLS): recupera los pasos que se pierden cuando A y B cambian a la vez, y descarta los rebotes de contacto, es decir, un paso suelto en sentido contrario justo después de otro. Tiene tres niveles (OFF, LOW y HIGH); con OFF el comportamiento es el original.

## Hardware

Pensado para el **Malahit DSP1** y sus clones basados en el mismo diseño:

| Componente | Función |
|---|---|
| STM32H743VIT6 | Microcontrolador (Cortex-M7, 2 MB de flash) |
| MSi001 | Sintonizador |
| NAU88C22 | Códec de audio |
| ILI9488 | Pantalla de 480x320 |
| FT6x36 | Controlador táctil |
| FRAM | Almacén de ajustes, memorias y satélites |

Solo se ha probado con la pantalla ILI9488 original y no se ha verificado en otras variantes de la placa.

## Instalar el firmware

### Forma recomendada: GalenaFlasher.exe (Windows)

La manera más fácil, sin escribir direcciones ni puertos:

1. Descarga `GalenaFlasher.exe` de [Releases](../../releases) y ábrelo.
2. Conecta la radio por USB (encendida normalmente, con GALENA, o en modo DFU).
3. Pulsa **Actualizar a la última versión**.

El programa pone la radio en DFU por sí solo, hace un respaldo de tu firmware actual si todavía no tienes uno, descarga la última versión, comprueba su suma SHA-256 y la graba. Más detalles, el controlador USB de la primera vez (Zadig) y los otros botones: [tools/FLASHER.md](tools/FLASHER.md).

### Otras formas

Si prefieres hacerlo a mano, con **STM32CubeProgrammer** o **dfu-util** y el `.bin` de [Releases](../../releases): [docs/INSTALAR.md](docs/INSTALAR.md). El resto de esta sección explica los pasos manuales.

### Respaldar el firmware de fábrica

**⚠️Hazlo siempre antes de instalar⚠️** El firmware original es propiedad de sus autores y no está incluido en este repositorio: guarda tu copia en un lugar seguro y no la compartas.


También puedes hacerlo a mano con `dfu-util`:

```
dfu-util -a 0 -s 0x08000000:0x200000 -U respaldo_fabrica.bin
```

### Poner la radio en modo DFU

- Con GALENA ya instalado: `make dfu` (envía el comando `dfu` por la consola USB).
- En cualquier caso: apaga la radio, mantén pulsado el botón del codificador de volumen y enciéndela. La radio aparece en USB como `0483:df11` (STM32 BOOTLOADER).
- En Windows hace falta el controlador **WinUSB** para ese dispositivo (se instala con Zadig). En WSL, adjunta el USB con `usbipd`.

### Grabar

El firmware se graba en la dirección **`0x08000000`**.

```
make flash-dfu                                  # compila y graba por USB DFU
dfu-util -a 0 -s 0x08000000:leave -D build/malahit.bin   # equivalente directo
make flash-swd                                  # alternativa con ST-Link y OpenOCD
```

No interrumpas la grabación. Si falla a medias, el cargador DFU sigue en la radio y puedes repetir el proceso.

### Volver al firmware de fábrica

Con la radio en DFU, graba tu respaldo en la misma dirección:

```
dfu-util -a 0 -s 0x08000000:leave -D respaldo_fabrica.bin
```

## Compilar desde el código

Requisitos: `arm-none-eabi-gcc` 13 o superior, `make`, `python3`, `dfu-util` y, para SWD, `openocd`.

```
make                 # genera build/malahit.elf, .bin y .hex
make flash-dfu       # graba por USB
make settime         # pone en hora la radio desde el PC (por la consola USB)
make test            # pruebas en el PC
make smoke           # arranca el firmware en un emulador y compara su inicio con el de fábrica
```

El USB de la radio se identifica como `Galena_SDR` (las versiones anteriores usaban `Cooee_SDR` o `Malahit_open_firmware`; el Makefile reconoce los tres).

## Consola USB

La radio ofrece un puerto serie por USB (CDC) con comandos de texto. Escribe `help` para ver la lista. Algunos ejemplos:

| Comando | Para qué sirve |
|---|---|
| `status`, `ver` | Estado y versión |
| `tune N` | Sintoniza (en kHz) |
| `mode am\|usb\|lsb\|nfm\|wfm\|cw\|sam` | Cambia el modo |
| `dec off\|cw\|ft8\|...` | Elige el decodificador |
| `gain N`, `att N`, `preamp 0\|1` | Ganancias y preamplificador |
| `utc N`, `tz N` | Hora UTC y zona horaria |
| `sfi N` | Flujo solar para la propagación (60 a 300) |
| `qth ...`, `mycall ...` | Ubicación e indicativo |
| `mem N ...` | Memorias |
| `sat ...`, `tle ...` | Satélites (se cargan con `tools/sat_load.py`) |
| `save` | Guarda los ajustes en la FRAM |
| `dfu` | Reinicia en el cargador DFU |

## Pruebas en el PC

La carpeta `host/` contiene pruebas que se ejecutan sin la radio: procesado de audio, decodificadores (con vectores de referencia de los proyectos originales), controladores, ajustes, consola e interfaz. Esta última dibuja las pantallas en archivos `.ppm` para revisarlas.

```
cd host
make test_ui test_settings test_console test_audio_proc test_input
```

## Estructura del repositorio

| Carpeta | Contenido |
|---|---|
| `app/` | Programa principal, ajustes, plan de bandas, propagación, escáner y satélites |
| `ui/` | Interfaz, gráficos, espectro, mapa mundial y consola |
| `dsp/` | Cadena de recepción, FFT, reducción de ruido, RDS y filtros |
| `decoders/` | Los decodificadores digitales |
| `drivers/` | Sintonizador, códec, pantalla, táctil, codificadores y etapa de entrada |
| `hal/` | Acceso al hardware, reloj y entradas |
| `host/` | Pruebas para el PC |
| `tools/` | Generadores de fuentes y filtros, cargador de satélites y herramienta de respaldo e instalación |
| `third_party/` | Bibliotecas de terceros (ver `third_party/VERSIONS.txt`) |
| `docs/` | Esquema de la arquitectura (`architecture.drawio`) |

## Estado del proyecto

Es un proyecto personal en desarrollo. Las funciones se prueban en el PC con las pruebas de `host/`; las más recientes no se han comprobado en todas las condiciones reales de uso. Se ha probado en una sola unidad de Malahit DSP1. Si encuentras un fallo, abre una incidencia indicando la versión, la radio y los pasos para reproducirlo.

## Créditos y licencias

GALENA SDR es obra de **Selenium2106** y se publica bajo la licencia **GNU GPL v3** (archivo [`LICENSE`](LICENSE)).

basado en **Cooee.SDR**, de **VK3TR**, el firmware libre para el Malahit DSP1. Los avisos de autor originales se conservan en los archivos fuente.

El Malahit DSP es un producto de Malahiteam (RX9CIM, R6DAN, R6DCY). Este proyecto no está afiliado a ellos.

Código portado de otros proyectos libres, que conserva su autoría y su licencia:

- Decodificador WSPR: portado de `wsprd`, de WSJT-X (GPLv3; K1JT, K9AN, KA9Q).
- Decodificador Horus: portado de `horusdemodlib` (LGPL-2.1, usado bajo su opción GPL).

Componentes de terceros con su propia licencia:

- `ft8_lib` (MIT) y `kiss_fft` (BSD-3-Clause)
- TinyUSB (MIT)
- CMSIS 5 (Apache-2.0) y `cmsis_device_h7` de ST (Apache-2.0)
- Fuentes DejaVu (licencia de Bitstream Vera; ver `ui/FONTS-LICENSE.txt`)

Los detalles de versiones están en `third_party/VERSIONS.txt` y los avisos completos en [`NOTICE.md`](NOTICE.md).
