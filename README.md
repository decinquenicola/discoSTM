# discoSTM 🎶 – Visualizzatore musicale con STM32

Visualizzatore musicale in tempo reale per la **NUCLEO-H755ZI-Q**: il PC cattura l'audio di Windows (Spotify, YouTube, qualsiasi cosa stia suonando), ne calcola lo spettro e lo invia alla scheda via USB. La scheda fa "ballare" **6 file di LED** a tempo e disegna **5 effetti diversi** su un display **OLED SSD1306**.

![Effetti OLED](docs/anteprima_effetti.png)

## Come funziona

```
Windows ──► Python cattura l'audio di sistema (WASAPI loopback)
            └► FFT → 32 barre (OLED) + 6 bande (LED) + rilevamento del beat
               └► pacchetto da 44 byte, 60 volte al secondo, sulla porta COM virtuale dell'ST-LINK
NUCLEO ──► USART3 a interrupt → decodifica del pacchetto
            ├► TIM1 / TIM4 in PWM → 6 file di LED con luminosità variabile
            └► I2C1 a interrupt → OLED 128x64 a ~40 fps, senza bloccare i LED
```

Non servono cavi extra per i dati: si usa lo stesso cavo USB con cui si programma la scheda.

## Hardware

- NUCLEO-H755ZI-Q (STM32H755, dual core Cortex-M7 + Cortex-M4; il progetto usa il M7)
- Display OLED SSD1306 128x64, I2C
- LED (meglio rossi, gialli o verdi) e 6 resistenze, breadboard e cavetti

### Collegamenti

| Cosa | Label sulla scheda | Connettore | Pin MCU | Periferica |
|---|---|---|---|---|
| OLED SDA | D14 | CN7 | PB9 | I2C1 |
| OLED SCL | D15 | CN7 | PB8 | I2C1 |
| OLED VCC / GND | 3V3 / GND | CN8 | – | – |
| Fila 1 – sub-bass (20–60 Hz) | D6 | CN10 | PE9 | TIM1_CH1 |
| Fila 2 – bass (60–250 Hz) | D5 | CN10 | PE11 | TIM1_CH2 |
| Fila 3 – low-mid (250–500 Hz) | D3 | CN10 | PE13 | TIM1_CH3 |
| Fila 4 – mid (500 Hz–2 kHz) | D38 (pin 28) | CN10 | PE14 | TIM1_CH4 |
| Fila 5 – high-mid (2–4 kHz) | D10 | CN7 | PD14 | TIM4_CH3 |
| Fila 6 – treble (4–16 kHz) | D9 | CN7 | PD15 | TIM4_CH4 |

Schema di una fila (si ripete 6 volte):

```
Pin ──[R]──┬──►|── LED ──┐
           ├──►|── LED ──┤
           └──►|── LED ──┴── GND
```

Indicazioni per i LED:
- La scheda lavora a 3,3 V: tieni la corrente di ogni pin sotto circa 8 mA. Con LED rossi e una resistenza da 220 Ω ottieni circa 6 mA per fila.
- Metti al massimo 3–4 LED per fila, tutti dello stesso colore.
- I LED blu e bianchi a 3,3 V si accendono appena: per quelli serve un transistor alimentato a 5 V.

## Struttura del repository

```
discoSTM.ioc            configurazione STM32CubeMX (pin, clock, periferiche)
CM7/                    firmware Cortex-M7 (tutta la logica)
  Core/Src/visualizer.c   protocollo, LED in PWM, effetti OLED
  Core/Src/ssd1306.c      driver OLED I2C non bloccante + primitive grafiche
  Core/Src/main.c         init generato da CubeMX + chiamate al visualizzatore
  discoSTM_CM7.launch     configurazione di debug (carica anche il CM4)
CM4/                    firmware Cortex-M4 (solo avvio, poi va in stop)
Common/, Drivers/       HAL, CMSIS e BSP di ST
pc/visualizer.py        script per Windows: cattura audio, FFT, invio seriale
docs/                   immagini
```

## Firmware

Requisiti: **STM32CubeIDE** (dalla 2.x serve anche **STM32CubeMX** standalone per modificare il `.ioc`).

1. *File → Import → General → Existing Projects into Workspace*. Come *root directory* scegli questa cartella e spunta **Search for nested projects**.
2. Compila **sia `discoSTM_CM4` sia `discoSTM_CM7`**. Il M7 aspetta che il M4 si avvii, quindi anche il M4 deve essere programmato.
3. Avvia la configurazione di debug `discoSTM_CM7`, che carica entrambi i core.

Per modificare le periferiche apri `discoSTM.ioc` con STM32CubeMX e rigenera il codice. Il codice personalizzato sta solo nei blocchi `USER CODE` e nei file `visualizer.*` / `ssd1306.*`, quindi la rigenerazione non lo cancella.

Funzioni del firmware:
- **5 effetti OLED**: barre con picchi, specchio a farfalla, linee, radiale, stelle in "warp".
- **Cambio effetto** automatico ogni 32 beat o 20 secondi, oppure con il **pulsante blu B1**.
- **I LED cambiano comportamento con l'effetto**: una fila per banda, VU meter, inseguimento sul beat.
- **Spie**:
  - LD1 verde lampeggiante: dati in arrivo.
  - LD3 rosso lampeggiante: OLED non trovato.
  - Onda sull'OLED: nessun dato dal PC.

## Script PC (Windows)

Requisiti: Python 3.11 o più recente.

```bash
cd pc
pip install -r requirements.txt
python visualizer.py --demo   # ritmo sintetico: prova la scheda senza musica
python visualizer.py          # musica vera dall'uscita audio predefinita
```

| Opzione | Effetto |
|---|---|
| `--list` | elenca porte COM e dispositivi audio |
| `--port COM5` | porta seriale esplicita (default: trova l'ST-LINK da solo) |
| `--device "Cuffie"` | cattura un'uscita audio specifica |
| `--mode 0..4` | fissa un effetto (default: automatico) |
| `--led-range 4` | LED più sensibili (default 6) |
| `--led-offset 0` | più contrasto tra un colpo e l'altro (default 1) |
| `--led-tau 0.5` | LED più reattivi ai cambi rapidi (default 0.8) |
| `--show --no-serial` | anteprima nel terminale, senza scheda |

Prima di avviare lo script chiudi i terminali seriali aperti (anche quello di CubeIDE): la porta COM la può usare un solo programma alla volta.

## Protocollo seriale

115200 baud 8N1, un pacchetto da 44 byte circa 60 volte al secondo:

| Byte | Contenuto |
|---|---|
| 0–1 | sync `0xA5 0x5A` |
| 2–33 | 32 barre dello spettro (0–255) |
| 34–39 | 6 livelli LED (0–255) |
| 40 | flag (bit0 = beat) |
| 41 | livello generale (0–255) |
| 42 | effetto (0–4, `0xFF` = automatico) |
| 43 | checksum = somma dei byte 2–42 & 0xFF |

## Licenze

Il codice del progetto è rilasciato con licenza MIT (vedi LICENSE).
I driver in `Drivers/` (HAL, CMSIS, BSP) sono di STMicroelectronics e ARM e mantengono le loro licenze (vedi i `LICENSE.txt` nelle rispettive cartelle).
