# Delta-PoE-DAC

**A PoE-powered Ethernet remote control for Delta Elektronika power supplies.**

An ESP32 board that plugs into the analog programming interface of a
Delta Elektronika SM / ES series supply and makes it controllable over the
network, through a web panel or SCPI over a raw TCP socket. It programs the
voltage and current setpoints with a 16-bit DAC, reads back the monitor
outputs with a 16-bit ADC, and shows the supply's CC and OT status lines.
The board is powered entirely over Power-over-Ethernet: one cable to the
supply's sub-D connector, one network cable.

> **Status:** firmware 1.5.1. Tested on real hardware: setpoints, readback,
> status lines and PoE power all work (see [Tested hardware](#tested-hardware)).

---

## Features

- **Vprog / Iprog** via an AD5667 dual 16-bit DAC (0–5 V, Delta standard levels)
- **Vmon / Imon readback** via an ADS1119 16-bit ADC on an external 5.000 V reference (REF5050)
- **CC (constant current) and OT (overtemperature) status inputs**, debounced,
  shown as LEDs in the web UI; OT trips are counted and raise a SCPI error
- **10/100 Ethernet** (RTL8201F RMII PHY), **static IP**
- **PoE powered** (AG9905 PoE module)
- **Web control panel** on port 80
- **SCPI** on TCP port 5025 (LXI "SCPI-RAW" style, one command per line)
- **Built-in model table** for 31 Delta Elektronika supplies (ES150, ES300,
  SM800, SM1500, SM3300, SM6K, SM15K) plus *CUSTOM* ratings; scaling follows
  the selected model
- **Safe defaults:** output off and both setpoints at 0 V at boot, after
  `*RST` and on every model change
- **Calibration** of DAC reference, ADC reference and monitor divider,
  stored in flash (NVS)

## Hardware

| Function            | Part                         |
|---------------------|------------------------------|
| MCU                 | ESP32-U4WDH (single core, 4 MB flash in package) |
| Ethernet PHY        | Realtek RTL8201F (RMII), PHY address 0 |
| PoE                 | Silvertel AG9905-MTB         |
| DAC                 | Analog Devices AD5667BRMZ (I²C 0x0F) |
| ADC                 | TI ADS1119 (I²C 0x40)        |
| Reference           | TI REF5050 (5.000 V)         |
| Op-amp              | TI OPA2186                   |
| I²C level shifter   | NXP PCA9306                  |
| Supply connector    | 15-pin D-sub (to the Delta analog interface) |

The PCB is a 4-layer KiCad 9 design. The Ethernet/PoE section is based on
[jorticus/esp32-poe-dev](https://github.com/jorticus/esp32-poe-dev).

### Pin map (ESP32)

| Signal             | GPIO | Notes |
|--------------------|------|-------|
| RMII TXD0/TXD1/TX_EN | 19 / 22 / 21 | fixed by silicon |
| RMII RXD0/RXD1/CRS_DV | 25 / 26 / 27 | fixed by silicon |
| RMII 50 MHz clock  | 0    | output from the ESP32 to PHY pin 32 (CKXTAL2) |
| MDC / MDIO         | 23 / 18 | |
| I²C SDA / SCL      | 32 / 33 | 100 kHz |
| CC status in       | 13   | active high |
| OT status in       | 4    | active high |

### Signal mapping

| Board               | Delta supply |
|---------------------|--------------|
| DAC channel A       | Vprog        |
| DAC channel B       | Iprog        |
| ADC AIN0            | Vmon         |
| ADC AIN1            | Imon         |

All levels follow Delta's 0–5 V standard: 5 V programming = rated voltage /
current, 5 V monitor = 100 %. See the schematic for the D-sub pinout.

## Tested hardware

| Item                    | Result |
|-------------------------|--------|
| Power supply            | Delta Elektronika ES030-5 (30 V / 5 A) |
| Boards tested           | all 5 built |
| Ethernet (RMSR fix)     | ✅ 10/10 cold boots, ping stable at 1400-byte payloads |
| PoE power               | ✅ |
| Vprog / Iprog (DAC)     | ✅ |
| Vmon / Imon (ADC)       | ✅ |
| CC / OT status lines    | ✅ |

## Repository layout

```
main/
├── main.kicad_sch / .kicad_pcb    KiCad 9 schematic and PCB
├── ESP.pretty/                    custom footprint (ESP32-U4WDH QFN-48)
├── jlcpcb/production_files/       Gerbers, BOM and CPL for JLCPCB
├── production/                    BOM, positions, netlist
└── software/                      PlatformIO firmware
    ├── platformio.ini
    └── src/main.cpp
```

## Building the firmware

Requires [PlatformIO](https://platformio.org/) and the **Arduino-ESP32 core 3.x**
(the RTL8201 RX-timing fix uses `esp_eth_ioctl`, which is not available in core 2.x).

```sh
cd main/software
pio run -t upload
pio device monitor        # 115200 baud
```

Before flashing, set the network address in `src/main.cpp`:

```c
#define NET_IP          192,168,1,215
#define NET_GATEWAY     192,168,1,1
#define NET_MASK        255,255,255,0
#define NET_DNS         192,168,1,1
```

The boot log shows the I²C scan, DAC/ADC status, the selected model and the
PHY RMSR register before and after the fix.

## The Ethernet fix (RTL8201F RX timing)

With the RTL8201F's default RMII RX timing offset the board links up but
**receives nothing**. The firmware writes RMSR (page 7, register 16) =
`0x0F2A` (rx_offset = 2) right after `ETH.begin()` and then waits 200 ms;
the delay is required. The register is re-applied on every link-up because
it reverts after a PHY software reset.

Measured working window: rx_offset 2 and 3 work, 1, 4 and 15 (default) do not.
That is roughly 4 ns of margin on a 20 ns bit period. The fixed value
`0x0F2A` works on all 5 boards built so far. If a board does not
receive packets, check `DIAG:PHY:RMSR?` first.

## Usage

### Web interface

Browse to `http://<board-ip>/`. The panel lets you:

- select the connected supply model (or enter custom ratings)
- set voltage and current with a number field or slider
- switch the output on and off
- see measured voltage/current, CC and OT status, and link/DAC/ADC health

Changing the model asks for confirmation, then turns the output off and sets
both setpoints to 0.

### HTTP API

| Method | Path          | Body / result |
|--------|---------------|---------------|
| GET    | `/api/state`  | JSON with setpoints, readings, status, link info |
| GET    | `/api/psus`   | JSON list of supported models |
| POST   | `/api/set`    | `v=<volts>`, `i=<amps>`, `out=0|1` (form-encoded) |
| POST   | `/api/psu`    | `id=<model>` or `id=CUSTOM&v=<V>&i=<A>` |

### SCPI (TCP port 5025)

Newline-terminated, `;` separates commands on one line.

```
*IDN?                 -> ESP32,PROG-SOURCE-AD5667,0,1.5.1
SYST:PSU SM70-22      select model (output off, setpoints 0)
SYST:PSU?             -> SM70-22,70.000,22.000
SOUR:VOLT 12.5
SOUR:CURR 2
OUTP ON
MEAS:ALL?             -> 12.4987,2.0010   (V, A from Vmon/Imon)
STAT:ALL?             -> 0,0,0            (CC, OT, OT trip count)
SYST:ERR?
```

Full command set:

| Command | Description |
|---------|-------------|
| `*IDN?`, `*RST`, `*CLS`, `*OPC?` | standard; `*RST` turns the output off and zeroes both channels |
| `*TST?` | 0 = OK, bit 0 = DAC fault, bit 1 = ADC fault |
| `[SOUR:]VOLT <V>` / `VOLT?` | voltage setpoint |
| `[SOUR:]CURR <A>` / `CURR?` | current setpoint |
| `[SOUR:]VOLT:RAW <code>` / `CURR:RAW <code>` | raw DAC code (capped at 100 % of rating) |
| `OUTP ON\|OFF` / `OUTP?` | enable / disable the DAC outputs |
| `MEAS:VOLT?` / `MEAS:CURR?` / `MEAS:ALL?` | readback; returns `9.91E37` if no fresh reading |
| `STAT:CC?` / `STAT:OTEMP?` / `STAT:TRIP?` / `STAT:ALL?` | status lines |
| `SYST:PSU <id>` / `SYST:PSU?` / `SYST:PSU:LIST?` | model selection |
| `SYST:ERR?` | error queue (8 entries) |
| `SYST:IP?` / `SYST:MAC?` / `SYST:LINK?` | network info |
| `CAL:VOLT <V>` / `CAL:CURR <A>` | custom ratings (selects CUSTOM) |
| `CAL:VREF <V>` | measured DAC reference voltage |
| `CAL:AREF <V>` | measured ADC reference voltage |
| `CAL:MDIV <ratio>` | monitor divider (1 = direct) |
| `DIAG:ADC?` | raw ADC codes and pin voltages |
| `DIAG:PINS?` | raw CC/OT pin levels |
| `DIAG:PHY:RMSR?` / `DIAG:PHY:APPL` | read / re-apply the Ethernet fix |

Quick test from a shell:

```sh
echo "*IDN?" | nc 192.168.1.215 5025
```

## Calibration

1. Measure the DAC reference pin with a good multimeter → `CAL:VREF <value>`
2. Measure the ADC REFP pin → `CAL:AREF <value>`
3. Compare `DIAG:ADC?` pin voltages with a multimeter on AIN0/AIN1
4. Verify against the supply's actual output terminals

If the DAC and ADC share the same reference, a reference error moves setpoint
and readback together, so they agree even when both are off. Always check
absolute accuracy at the supply output.

## Supported models

| Series | Models | Notes |
|--------|--------|-------|
| ES150  | ES015-10, ES030-5, ES075-2, ES0300-0.45 | analog interface built in |
| ES300  | ES030-10 | built in |
| SM800  | SM7.5-80, SM18-50, SM70-AR-24, SM400-AR-4 | built in |
| SM1500 | SM15-100, SM35-45, SM52-30, SM52-AR-60, SM70-22, SM120-13, SM300-5, SM400-AR-8 | built in |
| SM3300 | SM18-220, SM66-AR-110, SM100-AR-75, SM330-AR-22, SM660-AR-11 | needs INT MOD ANA, 0–5 V range |
| SM6K   | SM40-CP-450, SM75-CP-250, SM330-CP-55, SM1000-CP-18 | needs INT MOD ANA; see CP note |
| SM15K  | SM70-CP-450 … SM1500-CP-30 | needs INT MOD ANA; see CP note |
| —      | CUSTOM | any rating up to 1500 V / 2000 A |

Series/parallel combinations: use CUSTOM with the combined ratings.

## ⚠️ Safety and known limitations

- **No authentication and no CSRF protection.** Anyone on the LAN, and any
  web page opened in a browser on the LAN, can command the supply. Use a
  trusted, isolated network segment.
- **Grounding.** On SM800 / SM1500 / ES the analog common is tied to the
  supply's minus terminal, so this board sits at that potential. Earth loops
  (USB to a PC, grounded loads) can cause offsets or trip the supply's PTC.
  Above 60 V with a floating minus, ground the minus or use an isolated
  interface (INT MOD ANA is isolated). PoE provides isolation on the network side.
- **CP models (SM6K / SM15K):** Imon is −5…+5 V. Negative (sink) current is
  not measured by the single-ended ADC, and Iprog sets source and sink limit together.
- **ADC headroom:** with a 5.000 V reference the ADC clips at 4.99985 V, so a
  monitor at exactly 100 % may show as clipped (red `>` in the UI, SCPI error −231).
- **If `ETH.begin()` fails** there is no network access, only the serial
  console. The outputs are already at 0 V and disabled at that point.

## License

- Firmware (`main/software/`): [MIT](https://opensource.org/licenses/MIT)
- Hardware (KiCad design files, Gerbers): [CERN-OHL-S v2](https://ohwr.org/cern_ohl_s_v2.txt)

## Acknowledgements

- [jorticus/esp32-poe-dev](https://github.com/jorticus/esp32-poe-dev) for the
  ESP32 + RTL8201 + PoE reference design
- Delta Elektronika for documenting the analog programming interface

*Delta Elektronika is a trademark of its owner. This is an independent
project, not affiliated with or endorsed by Delta Elektronika.*
****
