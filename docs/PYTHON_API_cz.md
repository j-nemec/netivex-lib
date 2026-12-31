# Netivex-lib – referenční příručka Python API

Balíček pro Python zpřístupňuje objektově orientované rozhraní nativní knihovny Netivex v jazyce C prostřednictvím modulu `ctypes`. Využívá stejný komunikační protokol, logiku fronty i zpracování chyb jako C API.

Žádná druhá implementace protokolu. Žádné záhadné zaklínání bajt po bajtu v Pythonu. Jen trocha kouzel nativní knihovny s docela obyčejným vysvětlením.

Tato příručka popisuje implementované rozhraní Pythonu ke dni 31. prosince 2026. Nízkoúrovňové příkazy C, které zatím nejsou zpřístupněny v Pythonu, najdete v [referenční příručce C API](C_API_cz.md).

## 1. Sestavení a import

Nejprve sestavte nativní sdílenou knihovnu:

```bash
cmake -S . -B build
cmake --build build -j"$(nproc)"
```

Z kořenového adresáře repozitáře spusťte Python s balíčkem ze zdrojového stromu:

```bash
PYTHONPATH=python python3
```

```python
from netivex import Dobot, PinMode, Pose, SuctionState, PTPCommonParams
```

Výchozí cesta k nativní knihovně ve zdrojovém stromu je `build/libnetivex.so`. Lze ji přepsat proměnnou prostředí `NETIVEX_LIBRARY` nebo výslovně předaným argumentem konstruktoru `library_path`. Instalace balíčku prostřednictvím pip není v této vývojové verzi nutná ani poskytována.

Sdílená knihovna musí odpovídat architektuře hostitelského systému. Sdílenou knihovnu pro x86-64 nelze použít jako binární soubor pro ARM64; sestavte ji pro cílový systém.

## 2. Připojení a odpojení

### `Dobot(device="/dev/ttyUSB0", library_path=None)`

Vytvoří připojení k určenému sériovému zařízení.

| Parametr | Popis |
| --- | --- |
| `device` | Cesta k sériovému zařízení, například `/dev/ttyUSB0`. |
| `library_path` | Volitelná cesta k nativní sdílené knihovně. Má přednost před výchozím umístěním i nastavením proměnné prostředí. |

Vyvolá `OSError`, pokud se nepodaří otevřít nativní knihovnu nebo připojit k robotu. Konstruktor automaticky neprovádí HOME, nemaže frontu ani nezahajuje pohyb.

### `close()`

Uzavře připojení a uvolní nativní ukazatel. Po úspěšném uzavření je možné metodu zavolat znovu. Nezaručuje, že se pohyb zastavil nebo že byl koncový efektor vypnut.

Správce kontextu (context manager) automaticky uzavře připojení:

```python
with Dobot("/dev/ttyUSB0") as robot:
    print(robot.get_pose())
```

Sériové připojení musí mít jediného vlastníka. Souběžné používání stejné instance `Dobot` z více vláken není podporováno.

## 3. Vracené datové typy

Balíček exportuje neměnné datové třídy pro telemetrii a nastavení.

| Třída | Položky | Význam |
| --- | --- | --- |
| `Pose` | `x, y, z, r, j1, j2, j3, j4` | Hlášené kartézské souřadnice v mm, natočení a kloubové úhly ve stupních. |
| `SuctionState` | `enabled, sucking` | Logické hodnoty představující hlášené příznaky přísavky. |
| `PTPCommonParams` | `velocity_percent, acceleration_percent` | Společné procentuální parametry pohybu PTP. |

`PinMode` je celočíselný výčtový typ (viz I/O).

## 4. Telemetrie a diagnostika

| Metoda | Vrací | Popis |
| --- | --- | --- |
| `get_pose()` | `Pose` | Načte kartézskou polohu, natočení a kloubové úhly. |
| `get_queue_index()` | `int` | Načte aktuální index fronty hlášený zařízením (nativní 64bitová neznaménková hodnota). Nezpřístupňuje interní obsah fronty. |
| `get_alarms()` | `tuple[int, ...]` | Vrátí ID aktivních alarmů. Prázdná n-tice znamená, že nebyly hlášeny žádné alarmy. |
| `clear_alarms()` | `None` | Výslovně požádá o vymazání alarmů. Neodstraňuje příčinu poruchy ani nespouští frontu. |

Příklad:

```python
with Dobot("/dev/ttyUSB0") as robot:
    pose = robot.get_pose()
    print(f"X={pose.x:.3f}, Y={pose.y:.3f}, Z={pose.z:.3f}")
    print("Queue index:", robot.get_queue_index())
    print("Alarms:", robot.get_alarms())
```

## 5. Vysokoúrovňové pohybové API

Všechny pohybové metody jsou blokující. Vyžadují připravenou pohybovou vrstvu, platné připojení a fyzicky ověřenou dosažitelnou trajektorii.

| Metoda | Parametry | Popis |
| --- | --- | --- |
| `prepare_motion(timeout_ms=5000)` | Kladný časový limit v ms | Požádá o STOP a CLEAR a připraví vysokoúrovňovou pohybovou vrstvu. **Zahodí čekající příkazy ve frontě.** |
| `home(timeout_ms=60000)` | Časový limit | Vykoná HOME a čeká na dokončení příslušného indexu fronty. |
| `movj(x, y, z, r, timeout_ms=60000)` | Absolutní kartézský cíl a časový limit | Vykoná MOVJ. XYZ v mm a R ve stupních. |
| `movl(x, y, z, r, timeout_ms=60000)` | Absolutní cíl a časový limit | Vykoná MOVL. |
| `jump(x, y, z, r, timeout_ms=60000)` | Absolutní cíl a časový limit | Vykoná JUMP s aktuálními parametry JUMP zařízení. Ověřte celou trajektorii. |
| `movl_relative(dx, dy, dz, dr, timeout_ms=60000)` | Relativní posunutí, natočení a časový limit | Vykoná relativní MOVL. |

Všechny tyto metody při úspěchu vracejí `None`; při selhání nativního API vyvolají `OSError`. Souřadnice jsou převáděny na konečné hodnoty typu C s jednoduchou přesností podle IEEE 754. Časové limity musí být kladná celá čísla v rozsahu nativního celočíselného typu C.

### Příklad pohybu (ilustrační úryvek)

U připojeného, stojícího robota ověřte cíl i celou trajektorii, potvrďte, že je možné vymazat čekající příkazy, a poté metody zavolejte výslovně. `verified_target` v tomto úryvku je volajícím předaná n-tice dosažitelných souřadnic X/Y/Z/R, nikoli předem definovaná bezpečná poloha.

```python
robot.prepare_motion()
robot.movl(*verified_target, timeout_ms=60000)
print(robot.get_pose())
```

Volání přípravy a pohybu jsou záměrně oddělena. Knihovna automaticky nemaže čekající příkazy jen proto, aby pokus o pohyb uspěl.

Po úspěšném pohybu zůstává vrstva připravena na další vysokoúrovňový pohyb. Selhání pohybové posloupnosti nebo zásah do fronty připravený stav zneplatní. Následující platné volání pohybové metody může vyvolat `OSError` s `errno.EPERM`.

Úspěch pohybu závisí na dosažení indexu fronty a softwarových kontrolách. Neověřuje nezávisle mechanickou přesnost ani nezaručuje bezkolizní trajektorii. Pokud to aplikace vyžaduje, načtěte a ověřte výslednou polohu.

Běžná pohybová posloupnost využívá společný časový limit operace. Samostatný pokus o zastavení po selhání může prodloužit celkovou dobu do návratu metody.

## 6. Vstupy a výstupy (I/O)

### `PinMode`

| Člen výčtového typu | Nativní hodnota |
| --- | ---: |
| `PinMode.DUMMY` | 0 |
| `PinMode.DO` | 1 |
| `PinMode.PWM` | 2 |
| `PinMode.DI` | 3 |
| `PinMode.ADC` | 4 |

### Metody

| Metoda | Vrací | Popis |
| --- | --- | --- |
| `pin_mode(pin, mode)` | `None` | Výslovně nastaví režim multiplexování pinu. |
| `digital_write(pin, value)` | `None` | Zapíše LOW (0) nebo HIGH (1) na nakonfigurovaný digitální výstup. |
| `analog_read(pin)` | `int` | Načte hodnotu ADC v rozsahu 0 až 4095. |

Čísla pinů musí být celá čísla v rozsahu 1–20 přijímaném knihovnou. Jednotlivé piny nemusí podporovat každý režim. Volba režimů DI/PWM je zpřístupněna, ale čtení digitálních vstupů a řízení střídy PWM nejsou v současném Python API implementovány.

Pro ověřenou výstupní zátěž a analogové zapojení vypadá rozhraní následovně:

```python
robot.pin_mode(13, PinMode.DO)
robot.digital_write(13, 1)
robot.digital_write(13, 0)

robot.pin_mode(15, PinMode.ADC)
raw_value = robot.analog_read(15)
```

Jde o ilustrační úryvek pro již ověřený připojený hardware. Nepředepisuje konkrétní fyzické zapojení ani nedokazuje, že daný signál splňuje limity analogového vstupu. Vracené hodnoty ADC jsou surové číselné údaje; převod na napětí vyžaduje vhodnou referenci a kalibraci.

Režim pinu se nastavuje výslovně, protože elektronika na rozdíl od magie z fantasy příběhů příliš nemá ráda kreativní výklad napětí.

## 7. Přísavka

| Metoda | Vrací | Popis |
| --- | --- | --- |
| `suction_on()` | `None` | Požádá o enabled=1 a sucking=1. |
| `suction_off()` | `None` | Požádá o enabled=1 a sucking=0. |
| `suction_disable()` | `None` | Požádá o enabled=0 a sucking=0. |
| `get_suction_state()` | `SuctionState` | Načte hlášené příznaky řízení přísavky. |

Pravdivý příznak `sucking` není nezávislým měřením podtlaku a nezaručuje bezpečné držení břemene. Před změnou stavu přísavky ověřte skutečný stav břemene.

## 8. Společné parametry PTP

| Metoda | Vrací | Popis |
| --- | --- | --- |
| `get_ptp_common_params()` | `PTPCommonParams` | Načte společné procentuální hodnoty rychlosti a zrychlení. |
| `set_ptp_common_params(velocity, acceleration)` | `None` | Požádá o nové procentuální hodnoty rychlosti a zrychlení. Podle kontrol C knihovny musí být každá hodnota konečná a v rozsahu 1–100. |

Po nastavení požadované hodnoty načtěte parametry zpět a ověřte je. Procentuální hodnoty neurčují univerzální bezpečnou provozní rychlost.

Ostatní nativní funkce konfigurace PTP (kloubové, souřadnicové a JUMP parametry), nízkoúrovňové funkce zařazování příkazů a přímé nízkoúrovňové ovládání fronty jsou v současnosti dostupné prostřednictvím C API, nikoli však prostřednictvím dokumentované třídy `Dobot` v Pythonu.

## 9. Výjimky a obnova po chybě

| Výjimka | Význam |
| --- | --- |
| `OSError` | Selhání nativní operace nebo načtení knihovny. Při chybě nativního API zkontrolujte `exc.errno`. |
| `ValueError` | Neplatná hodnota na úrovni Pythonu (například režim, pin, logická úroveň, časový limit nebo nekonečná či nedefinovaná pohybová souřadnice). |
| `TypeError` | Parametr má nekompatibilní datový typ Pythonu. |
| `RuntimeError` | Pokus o použití uzavřeného připojení k robotu. |
| `OverflowError` | Hodnota může být příliš velká pro převod do požadované číselné reprezentace Pythonu nebo nativní vrstvy. |

Mezi běžné nativní chyby patří `EINVAL`, `EPERM` (nepřipravený stav), `ECANCELED` (aktivní alarm), `EPROTO` (chyba protokolu nebo indexu), `ETIMEDOUT` a `EIO` (neplatná komunikace).

```python
import errno

try:
    with Dobot("/dev/ttyUSB0") as robot:
        print(robot.get_pose())
except OSError as exc:
    if exc.errno == errno.ETIMEDOUT:
        print("Communication timed out")
    else:
        print(f"Netivex error: {exc}")
```

Po neúspěšném pohybu nebo transakci zkontrolujte skutečný stav robota. Příkaz mohl být přijat, i když se odpověď ztratila. Operaci automaticky neopakujte ani znovu nespouštějte frontu.

Uzavření připojení a správce kontextu Pythonu uvolňují komunikační prostředky, nikoli mechanickou energii. Ani jedno není funkcí nouzového zastavení. Chování časových limitů a pokusů o zastavení závisí na dostupnosti komunikace; používejte nezávislá fyzická bezpečnostní opatření.

## 10. Automatizované testování

Z kořenového adresáře repozitáře:

```bash
PYTHONPATH=python python3 -m unittest discover -s python/tests -v
```

Integrační testy komunikují se simulovaným robotem prostřednictvím linuxového pseudoterminálu (PTY). Používají skutečnou nativní knihovnu `libnetivex.so` a kontrolují vysílané binární rámce, dekódování odpovědí a zpracování chyb bez pohybu fyzického robota.

Ke dni 31. prosince 2026 bylo na Linuxu x86-64 úspěšných všech 10 integračních testů Pythonu. Zkoušky na fyzickém robotu rovněž ověřily polohu a diagnostiku, relativní pohyb, přísavku a zpětnou smyčku ADC.

## 11. Demonstrační program pro fyzického robota

Repozitář obsahuje `python/examples/dobot_highlevel.py`. Začněte v režimu pouze pro čtení:

```bash
PYTHONPATH=python python3 python/examples/dobot_highlevel.py /dev/ttyUSB0 pose
```

Příklad rovněž přijímá režimy `home`, `movj`, `movl`, `relative`, `jump`, `suction`, `digital` a `adc`. Demonstrační pohyby PTP používají výslovně zadané `--dz` +10 nebo -10 mm s výzvou k potvrzení. Jde o testovací volby, nikoli o univerzálně bezpečné pohyby. Před fyzickou zkouškou podle potřeby ověřte konfiguraci, dosažitelnost cíle, celou trajektorii pohybu, zátěž a elektrické zapojení.

## 12. Plánovaná rozšíření Pythonu

- Instalovatelný balíček Pythonu s jednoznačným postupem distribuce nativní knihovny.
- Ověření ARM64 na Raspberry Pi.
- Další obalové metody pro nízkoúrovňovou správu front a konfiguraci PTP.
- Rozšířené diagnostické a telemetrické nástroje pro plánovaný síťový systém strojového vidění.

Současná verze si záměrně ponechává malé a výslovně definované API. Je snazší zdokumentovat deset dobrých nápadů než ladit stovku geniálních.
