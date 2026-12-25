# Cambios

Las versiones menores suben el último número (0.5.1, 0.5.2). Los cambios importantes suben el número del medio.

## 0.5.1: lectura de la batería estable con la CPU lenta

- **Arreglo:** con la CPU a 1/2 o 1/4 el voltaje de la batería saltaba y el icono pasaba de "cargando" a "descargada". El audio ocupaba tanto tiempo que la espera de 10 ms de la lectura del ADC se vencía y la siguiente lectura devolvía el valor de otro canal (la batería leía las perillas y al revés). La espera ahora es de 100 ms y se limpia cualquier resultado pendiente antes de cada lectura.
- Una lectura fallida de la batería conserva el último valor; se necesitan 8 seguidas para mostrar "sin lectura".
- La carga detectada solo por voltaje (sin USB) pide una subida de 90 mV mantenida 6 s, y la salida de ese modo una caída de 70 mV.
- Si las lecturas oscilan mucho, el voltaje mostrado se suaviza más.

## 0.5.0: energía y reducción de ruido neuronal

### Energía
- **Apagado real.** La pulsación larga (suspensión profunda o apagado, según *Power hold*) deja el procesador en modo Standby. El consumo cae a unos 0,4 mA; antes la radio seguía encendida y gastaba cientos de mA. Se enciende de nuevo con el botón.
- **Batería más viva.** El voltaje se mide cuatro veces por segundo y ya no se ve amortiguado.
- **Indicador de carga.** Mientras la radio está conectada a un USB activo, el icono de la batería se pone cian con un rayo, y verde cuando se llena. El aviso de batería baja se silencia durante la carga.
- La carga se deduce del USB y de la subida del voltaje, porque la placa no tiene un pin de estado. Un cargador de pared que suba el voltaje menos de 45 mV puede no detectarse.

### Reducción de ruido
- **Nuevo modelo NEURAL** en AUDIO, *NR Model*: red neuronal para voz tomada de Cooee.SDR (VK3TR), y modelo HamNoise para CW. El nivel 1 a 10 elige cuánto ruido se atenúa.
- Gasta cerca de un 27 % de la CPU y 47 KB de memoria mientras está activo.
- Al arrancar FT8/FT4 o LRPT se apaga solo, con un aviso, porque esos decodificadores necesitan la memoria.
- Consola USB: nuevo comando `nrbench` para medir su consumo de CPU.

### Otros
- Créditos y licencias de la red neuronal en `NOTICE.md` (Cooee.SDR, GPLv3; HamNoise, MIT; LibriSpeech, CC BY 4.0).
- Scripts de entrenamiento en `tools/nr_train`.

## 0.4.0
- **Mapa mundial** con arrastre y zoom con dos dedos, líneas a las estaciones recientes y bandera del país.
- **FT8 / FT4:** ventana con los últimos 50 llamados, con detalle y vista en el mapa.
- **RTTY:** mini espectro con cascada y líneas guía mark y space.
- **Decodificadores:** el tile *Decoder* del menú MODE abre un submenú.
- **LRPT:** arreglo de memoria; comandos de consola `dec lrpt`, `lrpt sim [Es/N0]` (señal Meteor sintética, sin emitir por radio) y `lrpt stop`.
- GalenaFlasher en siete idiomas.

## 0.3.1
- El logo de arranque muestra la versión.
- FFT min en su valor más bajo pasa a AUTO.

## 0.3
- Cascada más suave y nuevos iconos de audífonos y altavoz.

## 0.2
- Decodificador LRPT experimental para Meteor-M N2-3 / N2-4.
- Filtro del codificador, color de la frecuencia según la propagación y nueva pantalla principal.
