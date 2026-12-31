# Raspberry Pi 4 (ARM64) — ověření Netivex-lib v0.2.0

**Datum:** 31. 12. 2026  
**Autor:** Josef Němec  
**Testovaná revize:** `v0.2.0` (`eaebc83`, zkrácený identifikátor commitu)  
**Výsledek:** Úspěšná nativní kompilace, všech 12 sad testů C, 10 integračních testů Pythonu a vybrané operace s fyzickým robotem bez úprav zdrojového kódu.

[Anglická verze](raspberry_pi_arm64.md) · [Surové vzorky ADC](raspberry_pi_arm64_adc.csv)

## 1. Cíl experimentu

Ověřit, že zveřejněné rozhraní C a Python funguje na platformě Linux ARM64 stejně jako na již testované platformě Linux x86-64. Nativně přeložit stejnou označenou revizi zdrojového kódu, provést automatizované testy a následně ověřit vybrané funkce na fyzickém robotu Dobot Magician.

## 2. Experimentální prostředí

| Položka | Zjištěná hodnota |
| --- | --- |
| Hardware | Raspberry Pi 4 Model B Rev 1.5 |
| Architektura procesoru | `aarch64` |
| OS | Debian GNU/Linux 13 (trixie), 13.8; Raspberry Pi OS 64-bit |
| Jádro | `6.18.65+rpt-rpi-v8` |
| GCC | 14.2.0 (Debian 14.2.0-19) |
| CMake | 3.31.6 |
| Git | 2.47.3 |
| Python | 3.13.5 |
| Robot | Dobot Magician, USB sériové rozhraní `/dev/ttyUSB0` |
| Připojení k Raspberry Pi | SSH z notebooku s Kubuntu |
| Stav zdrojů | Detached HEAD na tagu `v0.2.0`; bez zobrazených změn pracovního stromu |

Kontrola sdílené knihovny:

```text
build/libnetivex.so: ELF 64-bit LSB shared object, ARM aarch64,
version 1 (SYSV), dynamically linked,
BuildID[sha1]=01c346f25d857ae21cd5293143c4aa13b9a43bde,
with debug_info, not stripped
```

## 3. Reprodukce

Příkazy reprodukují zamýšlený postup softwarových testů na nakonfigurovaném Raspberry Pi. Původní zdroje byly staženy ve verzi určené tagem; nebylo nutné je upravovat.

```bash
git clone --branch v0.2.0 https://github.com/j-nemec/netivex-lib.git
cd netivex-lib
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j"$(nproc)" &&
ctest --test-dir build --output-on-failure &&
PYTHONPATH=python python3 -m unittest discover -s python/tests -v
file -L build/libnetivex.so
git describe --tags --always
git rev-parse --short HEAD
```

## 4. Automatizované softwarové testy

| Testovací sada C | Výsledek | Čas (s) |
| --- | --- | ---: |
| protocol | PASS | 0,00 |
| serialization | PASS | 0,00 |
| queue_wait | PASS | 0,50 |
| ptp | PASS | 0,00 |
| transport | PASS | 0,03 |
| alarms | PASS | 0,00 |
| transaction | PASS | 0,00 |
| suction | PASS | 0,00 |
| io | PASS | 0,00 |
| queue_control | PASS | 0,00 |
| communication | PASS | 0,40 |
| motion | PASS | 2,01 |

CTest oznámil `100% tests passed, 0 tests failed out of 12` a celkovou dobu běhu **2,99 s**. Všech deset integračních testů Pythonu prošlo: context_manager, diagnostics, invalid_adc_response, invalid_arguments, invalid_device, io, motion, ptp_configuration, suction a unprepared_motion. Python unittest oznámil čas **0,035 s**.

Dřívější výsledky na vývojovém notebooku x86-64 byly 12/12 sad C (2,99 s) a 10/10 testů Pythonu (0,009 s). Jde o časy jednotlivých testovacích běhů, nikoli standardizovaný výkonnostní benchmark; testy C obsahují i záměrné časové prodlevy při testování timeoutů.

## 5. Testy na fyzickém robotu

### 5.1 Diagnostika bez pohybu

Vysokoúrovňové příklady C a Python vrátily shodnou polohu při zobrazeném rozlišení a žádné aktivní alarmy.

| Souřadnice | Výchozí poloha (mm nebo °) |
| --- | ---: |
| X | 185,336 |
| Y | 142,395 |
| Z | 99,771 |
| R | 37,535 |
| J1 | 37,535 |
| J2 | 13,052 |
| J3 | 12,470 |
| J4 | 0,000 |

Příkazy:

```bash
./build/dobot_highlevel /dev/ttyUSB0 pose
PYTHONPATH=python python3 python/examples/dobot_highlevel.py /dev/ttyUSB0 pose
```

### 5.2 Relativní pohyb

Při nastavení společné rychlosti PTP 30 % a zrychlení 20 % provedl příklad v C posun +10 mm po ose Z a příklad v Pythonu posun -10 mm po ose Z. Oba příklady vyžadovaly výslovné potvrzení obsluhy.

| Fáze | X (mm) | Y (mm) | Z (mm) | R (°) | J2 (°) | J3 (°) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Výchozí | 185,336 | 142,395 | 99,771 | 37,535 | 13,052 | 12,470 |
| C +10 mm | 185,336 | 142,395 | 109,771 | 37,535 | 12,274 | 8,664 |
| Python -10 mm | 185,336 | 142,395 | 99,771 | 37,535 | 13,052 | 12,470 |

J1 zůstal v reportovaných koncových polohách 37,535° a J4 0,000°. Obě operace byly úspěšně dokončeny, demonstrační programy ověřily cílovou polohu a robot nehlásil aktivní alarmy. Příklad C vypsal odchylky polohy a natočení zaokrouhlené na nulu. Jedná se o telemetrii zařízení, nikoli nezávislé metrologické měření mechanické přesnosti.

Zaznamenané příkazy (nejde o univerzálně bezpečné pohyby):

```bash
./build/dobot_highlevel /dev/ttyUSB0 relative +10
PYTHONPATH=python python3 python/examples/dobot_highlevel.py /dev/ttyUSB0 relative --dz -10
```

### 5.3 Přísavka

Vysokoúrovňový příklad v Pythonu potvrdil přechody stavů nezatížené přísavky.

| Stav | Enabled | Sucking |
| --- | --- | --- |
| Výchozí | false | false |
| ON | true | true |
| OFF | true | false |
| DISABLE | false | false |

Příznaky potvrzují řídicí stav, nikoli změřenou hodnotu podtlaku.

### 5.4 GPIO a zpětnovazební test ADC

Python příklad využil digitální výstup EIO14, analogový vstup EIO15 a ověřené zapojení odporového děliče. Sekvence LOW → HIGH → LOW; v každé fázi bylo zaznamenáno pět vzorků.

| Fáze | Surové vzorky ADC | Min | Max | Průměr |
| --- | --- | ---: | ---: | ---: |
| LOW 1 | 8, 6, 6, 6, 6 | 6 | 8 | 6,4 |
| HIGH | 2037, 2039, 2040, 2039, 2039 | 2037 | 2040 | 2038,8 |
| LOW 2 | 8, 6, 6, 6, 8 | 6 | 8 | 6,8 |

Jednotlivé odečty jsou v přiloženém CSV. Rozdíl mezi maximem a minimem ve fázi HIGH je 3 kódy; průměr odpovídá přibližně 49,79 % maximálního 12bitového kódu (4095). Jde o funkční test, nikoli kalibraci převodu kódu na napětí. Před opakováním je nutné ověřit zapojení a povolené elektrické úrovně.

```bash
PYTHONPATH=python python3 python/examples/dobot_highlevel.py /dev/ttyUSB0 suction
PYTHONPATH=python python3 python/examples/dobot_highlevel.py /dev/ttyUSB0 adc
```

## 6. Závěr a omezení

- Nativní sdílená ARM64 knihovna byla potvrzena kontrolou formátu ELF.
- Všech 12 sad testů C a 10 integračních testů Pythonu prošlo; stejné počty prošly dříve na x86-64.
- Na fyzickém robotu byla prostřednictvím obou rozhraní ověřena USB komunikace, pasivní diagnostika a relativní pohyb.
- Ovládání přísavky a zpětnovazební test GPIO/ADC byly fyzicky ověřeny v Pythonu (volajícím nativní knihovnu C).
- Další pohybové režimy na ARM64 pokrývají automatizované testy; tento protokol netvrdí, že byly HOME, MOVJ, absolutní MOVL či JUMP samostatně provedeny na fyzickém robotu s ARM64.
- Stejný zdrojový kód označený tagem fungoval na obou testovaných architekturách. Z toho nevyplývá kompatibilita se všemi zařízeními, systémy nebo verzemi firmwaru.

**Bezpečnost:** Automatizované testy využívaly simulovanou komunikaci. Fyzické pohyby vyžadují stacionární robot, výhradní přístup ke komunikaci, ověřenou celou trajektorii, bezpečný pracovní prostor a výslovný souhlas s vymazáním čekajících příkazů. Softwarový STOP a timeout nenahrazují nezávislá fyzická bezpečnostní opatření.

Dalším milníkem je síťový kamerový systém: komunikace TCP/IP, zpracování obrazu OpenCV, kalibrovaná transformace souřadnic kamery do souřadného systému robota a lokální dotykové HMI.
