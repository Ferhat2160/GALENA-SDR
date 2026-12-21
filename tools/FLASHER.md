# Herramienta de firmware GALENA (Windows)

`tools/galena_flasher.py`: respaldar, instalar y restaurar el firmware del Malahit.

## Preparar Windows (una vez)
1. Instala Python 3 desde python.org (marca "Add to PATH") y luego `pip install pyserial pyinstaller`.
2. Descarga **dfu-util** para Windows (dfu-util.sourceforge.net) y copia `dfu-util.exe` y `libusb-1.0.dll` junto a `galena_flasher.py`.
3. Pon la radio en DFU (apagada, mantén pulsado el botón del volumen y enciéndela) y conecta el USB. Con **Zadig** elige "STM32 BOOTLOADER" y instala el controlador **WinUSB**.

## Usar
- Doble clic en `galena_flasher.py` abre la ventana con tres botones: **1. Respaldar**, **2. Instalar GALENA...**, **3. Restaurar**.
- Primero haz siempre el respaldo. Se guarda en la carpeta `GalenaSDR_backups` de tu usuario, con su suma de control.
- Por consola: `python galena_flasher.py backup`, `... flash galena.bin`, `... restore`, `... status`.

## Un solo .exe
```
pyinstaller --onefile --windowed --add-binary "dfu-util.exe;." --add-binary "libusb-1.0.dll;." galena_flasher.py
```
El .exe queda en `dist/`.

## Seguridad
- No instala si no hay un respaldo verificado (dos lecturas iguales).
- Revisa que el archivo sea un firmware STM32H7 antes de grabar.
- Si algo falla, el cargador DFU sigue ahí: puedes repetir.
- No incluyas tu respaldo del firmware original en nada que compartas.
