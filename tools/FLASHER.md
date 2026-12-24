# Actualizador de firmware GALENA SDR (Windows)

`tools/galena_flasher.py` instala, respalda y restaura el firmware de la Malahit DSP1. No hay que escribir
direcciones ni puertos: la dirección de la flash (`0x08000000`) y el dispositivo USB se buscan solos.

## Para el usuario final: el .exe

1. Descarga `GalenaFlasher.exe` de la sección **Releases** del repositorio y ábrelo.
2. Conecta la radio por USB. Si el programa no la ve, ponla en **modo DFU**: apágala, mantén pulsado el botón del volumen, enciéndela y sigue manteniéndolo 2 segundos.
3. Pulsa **Actualizar a la última versión**. El programa:
   - hace un respaldo de tu firmware actual si todavía no tienes uno (dos lecturas que deben coincidir),
   - descarga la última versión publicada en GitHub,
   - comprueba su suma SHA-256 contra la publicada en la release (si no coincide, no instala),
   - la graba y la radio reinicia.

Otros botones: **Respaldar la radio**, **Instalar un archivo...** (un `.bin` que ya tengas) y **Restaurar el respaldo**.
Los respaldos se guardan en la carpeta `GalenaSDR_backups` de tu usuario.

### Controlador USB (solo la primera vez en Windows)

Si el programa dice "falta el controlador USB":
1. Descarga [Zadig](https://zadig.akeo.ie) y ábrelo con la radio en modo DFU.
2. Menú *Options* → *List All Devices*. Elige **STM32 BOOTLOADER** en la lista.
3. A la derecha del cuadro de controlador elige **WinUSB** y pulsa **Install Driver**.

(El botón **Instalar controlador** del programa lo hace solo si `wdi-simple.exe` está junto al programa; no viene incluido.)

## Para desarrolladores

Por consola: `python galena_flasher.py status | backup | update | flash ARCHIVO.bin | restore | driver`.
Necesita `dfu-util` (y `libusb-1.0.dll` en Windows) junto al programa o en el PATH, y `pyserial` para pedirle a la radio
que entre sola en DFU.

Pruebas (sin radio): `python tools/test_flasher.py`.

El `.exe` lo construye `.github/workflows/flasher.yml` (PyInstaller + dfu-util) y lo adjunta a la release.
A mano: `pyinstaller --onefile --windowed --name GalenaFlasher --add-binary "dfu-util.exe;." --add-binary "libusb-1.0.dll;." tools/galena_flasher.py`.

## Seguridad

- No instala sin un respaldo verificado (o lo crea primero en el modo "Actualizar").
- Solo instala una descarga cuya suma SHA-256 coincide con la publicada en la release.
- Comprueba que el archivo sea un firmware STM32H7 antes de grabar.
- Si algo falla, el cargador DFU sigue en la radio: puedes repetir.
- No incluyas tu respaldo del firmware original en nada que compartas.
- Probado: la lógica (descarga, verificación, flujo de actualización) con pruebas simuladas. **No probado** con una radio real ni en Windows.

## Idioma

La ventana habla español, inglés, portugués, francés, alemán, italiano y ruso. Al abrirla usa el idioma de Windows (o el que elegiste la última vez); se cambia con la lista **Idioma** de arriba a la derecha y la elección se guarda en `~/.galena_flasher.json`. Por consola: `galena_flasher.py --lang en status`. Los textos están en `flasher_i18n.py`: para añadir un idioma se copia un bloque, se traduce y se añade su nombre.
