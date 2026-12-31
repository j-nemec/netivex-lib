<p align="center">
  <img src="docs/assets/netivex-logo.png"
       alt="Netivex"
       width="400">
</p>

# Netivex-lib

**Nezávislý framework v jazycích C a Python pro řízení robotických ramen, komunikaci a telemetrii.**

Robot se stará o pohyb. Netivex o komunikaci. Vývojář dodává kávu.

Netivex-lib představuje modulární alternativu k proprietárním knihovnám pro řízení robotů. Prvním podporovaným robotem je **Dobot Magician**. Implementace v jazyce C zajišťuje kódování binárního protokolu, sériovou komunikaci, správu fronty příkazů a zpracování chyb. Rozhraní v Pythonu využívá tutéž nativní knihovnu, místo aby znovu implementovalo komunikační protokol.

## Stav projektu

**Vývojová verze — 0.2.0 (31. prosince 2026).**

Současná implementace byla zkompilována a otestována na Linuxu x86-64 (Kubuntu), včetně komunikace s fyzickým robotem Dobot Magician. První ověření na architektuře ARM64 je dalším plánovaným milníkem, nikoli již dokončeným testem.

### Implementované funkce

- Sériový transport POSIX pro Linux, výhradní přístup k portu a podpora virtuálních sériových terminálů (PTY).
- Kódování a dekódování binárních rámců, kontrola kontrolního součtu, serializace a komunikační transakce s časovým omezením.
- Nízkoúrovňové rozhraní v jazyce C pro HOME, absolutní i relativní pohyby PTP, správu fronty, alarmy a parametry pohybu.
- Blokující vysokoúrovňové pohybové rozhraní v jazyce C se společným časovým limitem operace a explicitní přípravou fronty.
- Telemetrie kartézské polohy a kloubových úhlů, čtení indexu fronty a detekce alarmů.
- Ovládání přísavky, multiplexování I/O, digitální výstup a čtení surové hodnoty analogového vstupu (ADC).
- Statická i dynamická knihovna v jazyce C.
- Vysokoúrovňové rozhraní v Pythonu využívající standardní modul `ctypes`, včetně podpory kontextového manažeru.
- Automatické testy v jazyce C a integrační testy v Pythonu se simulovanými sériovými zařízeními.

### Ověření projektu

| Test | Výsledek |
| --- | --- |
| Automatické testovací sady v C | 12/12 úspěšných |
| Integrační testy v Pythonu | 10/10 úspěšných |
| Fyzické testy rozhraní C | Ověřeny HOME, MOVJ, MOVL, relativní MOVL, JUMP, přísavka, digitální výstup, multiplexování a ADC |
| Fyzické testy rozhraní Python | Ověřeno čtení polohy a diagnostiky, relativní pohyb, přísavka, digitální výstup a smyčkové měření ADC |
| Zpracování skutečného alarmu | Detekován a oznámen alarm při plánování pohybu JUMP; následný test z jiné výchozí polohy byl úspěšný |
| Raspberry Pi ARM64 | Plánováno jako další milník |

Fyzické ověření pohybu využívalo polohu hlášenou robotem; nejde o nezávislé měření mechanické přesnosti. Napětí digitálního výstupu bylo měřeno externě a zpětnovazební test ADC byl proveden pomocí ověřeného odporového děliče.

## Architektura

```text
 Aplikace v C                        Aplikace v Pythonu
      |                                      |
 libnetivex.a                          Python API (ctypes)
      |                                      |
      |                                libnetivex.so
      +------------------+-------------------+
                         |
               Veřejné C API pro Dobot
                         |
             Pohyb / Fronta / I/O / Alarmy
                         |
          Transakce / Protokol / Kódování
                         |
                 Sériový transport POSIX
                         |
                    Dobot Magician
```

Veškerá komunikace s robotem je implementována v jazyce C. Python nabízí pohodlné objektově orientované rozhraní ke stejným funkcím, takže komunikační protokol má jen jedno místo, kam může schovávat svá překvapení.

## Struktura repozitáře

```text
include/          Veřejný hlavičkový soubor C (netivex.h)
src/core/         Protokol, serializace a transakce
src/transport/    Sériový transport POSIX pro Linux
src/dobot/        Příkazy robota a vysokoúrovňové řízení pohybu
examples/         Demonstrační programy v C
tests/            Automatické testy v C
python/netivex/   Python balíček a rozhraní k nativní knihovně
python/examples/  Demonstrační programy v Pythonu
python/tests/     Integrační testy v Pythonu
docs/             Referenční dokumentace API a záznamy experimentů
reference/legacy/ Původní experimentální implementace
```

## Sestavení na Linuxu

Požadavky: překladač podporující C11 (GCC nebo Clang), CMake 3.20 nebo novější, sestavovací nástroj, Git a Python 3 pro Python příklady a testy. Pythonové rozhraní nevyžaduje externí balíčky.

Z kořenového adresáře repozitáře:

```bash
cmake -S . -B build
cmake --build build -j"$(nproc)"
```

Výsledkem sestavení jsou:

- `build/libnetivex.a` — statická knihovna pro aplikace v C.
- `build/libnetivex.so` — dynamická knihovna pro Python a dynamicky linkované aplikace.

Na Linuxu CMake vytváří také soubor dynamické knihovny s číslem verze a odpovídající symbolické odkazy.

### Spuštění testů

```bash
ctest --test-dir build --output-on-failure
PYTHONPATH=python python3 -m unittest discover -s python/tests -v
```

Tyto automatické testy nevyžadují fyzického robota a nelze je považovat za fyzické bezpečnostní zkoušky.

## Rychlý start

Připojte Dobota, ujistěte se, že sériový port nepoužívá jiná aplikace, a zjistěte cestu k zařízení (například `/dev/ttyUSB0`). Jsou vyžadována odpovídající přístupová oprávnění k sériovému zařízení.

### C: načtení polohy robota

```c
#include <stdio.h>
#include "netivex.h"

int main(void) {
    nv_dobot_t *robot = NULL;
    nv_pose_t pose;

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror("Open robot");
        return 1;
    }

    if (nv_dobot_get_pose(robot, &pose) < 0) {
        perror("Read pose");
        nv_dobot_close(&robot);
        return 1;
    }

    printf("X = %.3f mm, Y = %.3f mm, Z = %.3f mm, R = %.3f deg\n",
           pose.x, pose.y, pose.z, pose.r);

    if (nv_dobot_close(&robot) < 0) {
        perror("Close robot");
        return 1;
    }

    return 0;
}
```

Nebo spusťte přiložený příklad, který pouze čte stav:

```bash
./build/dobot_highlevel /dev/ttyUSB0 pose
```

### Python: načtení polohy a stavu

```python
from netivex import Dobot

with Dobot("/dev/ttyUSB0") as robot:
    print(robot.get_pose())
    print(robot.get_alarms())
    print(robot.get_queue_index())
    print(robot.get_suction_state())
```

Přiložený příklad spusťte z kořenového adresáře repozitáře:

```bash
PYTHONPATH=python python3 python/examples/dobot_highlevel.py /dev/ttyUSB0 pose
```

Python balíček se v současnosti spouští přímo ze zdrojového adresáře. Instalační balíček je plánován. Možnosti umístění dynamické knihovny uvádí [referenční dokumentace Python API](docs/PYTHON_API_cz.md).

## Dokumentace API

- [Referenční dokumentace C API](docs/C_API_cz.md) — všechny veřejné datové typy a funkce v jazyce C.
- [Referenční dokumentace Python API](docs/PYTHON_API_cz.md) — aktuálně implementované třídy, metody a výjimky Pythonu.

Před spuštěním pohybových příkladů ověřte polohu robota, konfiguraci, dosažitelnost cíle a celou dráhu pohybu. Vysokoúrovňové řízení vyžaduje explicitní přípravu fronty; ta odstraní čekající příkazy. Připojení k robotu musí mít jediného vlastníka.

Řízení fronty, softwarové časové limity a zpracování chyb komunikace nejsou certifikovanými funkcemi nouzového zastavení. Uzavření spojení nezaručuje zastavení robota ani vypnutí jeho výstupů.

## Podporované a cílové platformy

| Platforma | Stav |
| --- | --- |
| Linux x86-64 | Zkompilováno a otestováno s fyzickým robotem Dobot |
| Raspberry Pi ARM64 | Další platforma určená k ověření |
| Windows | Plánováno; odpovídající implementace transportu zatím chybí |
| macOS | Plánováno; odpovídající implementace transportu zatím chybí |

Současné sestavení pomocí CMake poskytuje transport robota POSIX pro Linux. Multiplatformní podpora je cílem návrhu, nikoli tvrzením, že aktuální verze pracuje beze změn na všech platformách.

## Plán dalšího vývoje

### Knihovna

- Ověření nativní kompilace ARM64 a komunikace s fyzickým robotem na Raspberry Pi.
- Příprava prvního zdokumentovaného vydání a postupu instalace balíčku Python.
- Rozšíření Python rozhraní o nízkoúrovňové řízení fronty a konfiguraci PTP.
- Rozšíření podpory zařízení, transportů a diagnostiky, včetně čitelných popisů alarmů.
- Údržba automatických regresních testů a vymezení podporovaných konfigurací firmwaru a platforem.

### Síťový systém strojového vidění Netivex

Širší projekt je určen k propojení Raspberry Pi, kamery, robota Dobot Magician a vzdáleného klienta na PC:

- Snímání obrazu a přenos snímků na vyžádání prostřednictvím TCP/IP.
- Detekce a segmentace objektů pomocí OpenCV.
- Kalibrace kamery a převod souřadnic detekovaných objektů v obraze do souřadnic pracovní plochy robota.
- Lokální robotická manipulace na Raspberry Pi se vzdáleným klientem pro vizualizaci, telemetrii a řídicí požadavky.
- Monitorování kartézské polohy, kloubových úhlů, alarmů a průběhu fronty. Plánováno je softwarové zrcadlo fronty; čtení úplného obsahu interní fronty robota nyní není podporováno.
- Experimentální měření doby přenosu, doby zpracování obrazu, latence telemetrie a jejího kolísání (jitter).

Navrhovaná architektura ponechává vlastnictví sériové komunikace na Raspberry Pi. Síťové řídicí požadavky nenahrazují nezávislá fyzická bezpečnostní opatření.

Plán dalšího vývoje popisuje zamýšlenou práci, nikoli funkcionalitu zahrnutou v této verzi knihovny. Malá pocta Zeměploše: pokud něco vypadá, že funguje díky magii, dalším úkolem je napsat test, který vysvětlí proč.

## Akademický kontext

Netivex-lib podporuje bakalářskou práci zaměřenou na síťový systém strojového vidění a robotické manipulace. Nativní knihovna poskytuje základ pro řízení robota, zatímco přenos a zpracování obrazu představují samostatné plánované části.

Původní experimentální kód je zachován v adresáři `reference/legacy/` pro historické porovnání.

> Důvěřujte měřením, ne pouze dokumentaci.
>
> — Josef Nemec, poznámka ve zdrojovém kódu, 30. prosince 2026 (překlad z angličtiny)

## Autor

Josef Nemec

## Licence

Projekt je vydán pod licencí MIT.

Copyright (c) 2026 Josef Němec.

Podrobné licenční podmínky jsou uvedeny v souboru [LICENSE](LICENSE).
