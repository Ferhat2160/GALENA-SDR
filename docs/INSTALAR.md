# Instalar GALENA SDR

Para la Malahit DSP1 (STM32H743VIT6). El archivo `GALENA-SDR_v0.5.0.bin` está en la sección **Releases** del repositorio. Se graba en la dirección **`0x08000000`**.

## Lo más fácil: GalenaFlasher.exe (Windows)

Descarga `GalenaFlasher.exe` de **Releases**, ábrelo con la radio conectada por USB y pulsa **Actualizar a la última versión**. Se encarga del modo DFU, del respaldo, de la descarga, de la comprobación SHA-256 y de la grabación. Ver [tools/FLASHER.md](../tools/FLASHER.md). Lo que sigue es el método manual.

> **Antes de nada, respalda el firmware de fábrica** (ver el README). Sin copia no hay vuelta atrás. Este firmware no se ha probado en todas las variantes de la placa.

Suma de control SHA-256 de `GALENA-SDR_v0.5.0.bin`:

```
a0fda353b5c73e21579d9a12aebccbf9c4eb4c295bd3d09b2534419f6ac6cbd8
```

## 1. Poner la radio en modo DFU

1. Apaga la radio.
2. Mantén pulsado el botón del codificador de volumen y enciéndela.
3. Conéctala al PC por USB. Debe aparecer como **STM32 BOOTLOADER** (`0483:df11`).

## 2. Con STM32CubeProgrammer (Windows)

1. Instala [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html).
2. Elige **USB** en el selector de conexión (arriba a la derecha) y pulsa el botón de refrescar junto a "USB configuration". Debe salir un dispositivo (Port USB1). Pulsa **Connect**.
3. Ve a la pestaña **Erasing & Programming** (icono de lápiz a la izquierda).
4. En **File path** elige `GALENA-SDR_v0.5.0.bin`. En **Start address** escribe `0x08000000`.
5. Marca **Verify programming** y **Run after programming**. No marques "Full chip erase".
6. Pulsa **Start Programming** y espera a "File download complete". No desconectes el USB.
7. Pulsa **Disconnect**. La radio reinicia con GALENA.

## 3. Con dfu-util (Linux, WSL o Windows)

```
dfu-util -a 0 -s 0x08000000:leave -D GALENA-SDR_v0.5.0.bin
```

Al terminar, `dfu-util` suele mostrar un error de `get_status`: es normal, la radio reinicia de inmediato. Lo importante es ver `File downloaded successfully`.

- En Windows hace falta el controlador **WinUSB** para el dispositivo `0483:df11` (se instala con [Zadig](https://zadig.akeo.ie)). CubeProgrammer instala el suyo.
- En WSL, adjunta el USB con `usbipd` (`usbipd attach --wsl --busid <id>`) y usa `sudo`.

Para comprobar la grabación en Linux/WSL: `sha256sum GALENA-SDR_v0.5.0.bin`.

## 4. Si algo sale mal

- Si la grabación se interrumpe, el cargador DFU sigue en la radio: vuelve al paso 1 y repite.
- Para volver al firmware original, graba tu respaldo en `0x08000000` con cualquiera de los dos métodos.
- No alimentes la radio con batería débil durante la grabación.

## Novedades de esta versión (0.5.0): energía y reducción de ruido

- **Apagado real:** la pulsación larga ahora apaga la radio de verdad (modo Standby del procesador). El consumo cae a unos 0,4 mA, y la suspensión deja de mantener la radio encendida. Se enciende de nuevo con el botón.
- **Batería:** el voltaje se actualiza cuatro veces por segundo y ya no se ve amortiguado. Mientras la radio carga por USB, el icono de la batería se pone cian con un rayo, y verde cuando está llena. El aviso de batería baja se silencia durante la carga.
- **Reducción de ruido neuronal:** nuevo modelo **NEURAL** en AUDIO, NR Model. Usa la red de voz de Cooee.SDR (VK3TR) y el modelo HamNoise para CW. Gasta cerca de un 27 % de CPU y 47 KB de memoria mientras está activo. Al arrancar FT8/FT4 o LRPT se desactiva solo, con un aviso. En la consola, `nrbench` mide su consumo.
- Créditos y licencias de la red neuronal en `NOTICE.md`.

## Novedades de la 0.4.0

- **Mapa mundial:** se arrastra con el dedo y se amplía pellizcando con dos dedos. Además de la línea a la estación seleccionada, se ven líneas tenues a las estaciones recientes, y se muestra la bandera del país del llamado.
- **FT8 / FT4:** al tocar la zona de decodificación se abre una ventana con los últimos 50 llamados. Al tocar uno se ve su detalle (hora, SNR, locator, distancia, rumbo) y se puede ver en el mapa. El botón CLEAR borra la lista.
- **RTTY:** el panorama pasa a ser un pequeño espectro de audio con cascada y dos líneas guía (mark y space) para centrar la señal.
- **Decodificadores:** el tile "Decoder" del menú MODE abre un submenú con todos los decodificadores, en vez de cambiarlos con la perilla.
- **Consola USB:** nuevos comandos `dec lrpt`, `lrpt sim [Es/N0]` (señal Meteor sintética por software, no emite nada por radio, para probar el decodificador) y `lrpt stop`.

## Novedades de la 0.3.1

- El logo de arranque muestra el número de versión.
- FFT min en su valor más bajo pasa a **AUTO**: usa la escala de fábrica de Malahit y FFT max se ve en gris.

Las versiones menores suben el último número (0.4.1, 0.4.2). Los cambios importantes suben el número del medio (0.5).

## Novedades de la 0.3

- Cascada más suave (promedio en el tiempo y entre frecuencias vecinas) y nuevos iconos de audífonos y altavoz.

## Novedades de la 0.2

- Decodificador **LRPT** para los satélites Meteor-M N2-3 / N2-4 (137,100 / 137,900 MHz). Es experimental.
- Filtro del codificador, color de la frecuencia según la propagación y nueva pantalla principal.
