# Netivex-lib – referenční příručka C API

Tato příručka popisuje veřejné rozhraní deklarované v souboru `include/netivex.h` ke dni 31. prosince 2026. Interní funkce komunikačního protokolu, serializace a transportní vrstvy záměrně nejsou součástí tohoto veřejného API.

V aplikacích v jazyce C nebo C++ vložte hlavičkový soubor:

```c
#include "netivex.h"
```

## 1. Konvence a životní cyklus připojení

- Odkaz na robota je neprůhledný ukazatel typu `nv_dobot_t *` (handle). Vytvářejte jej pomocí `nv_dobot_open()`, nikoli vlastní alokací struktury.
- Není-li uvedeno jinak, návratová hodnota typu `int` je `0` při úspěchu a `-1` při chybě; v druhém případě je nastaveno `errno`. Po úspěšném volání hodnotu `errno` nevyhodnocujte.
- Funkce vracející data používají výstupní ukazatele. Zajistěte platnou paměť a výsledek používejte pouze po úspěšném volání.
- Kartézské souřadnice jsou uvedeny v milimetrech, natočení a kloubové úhly ve stupních.
- Časové limity jsou kladná celá čísla v milisekundách. Výchozí časový limit jednotlivé komunikační transakce je 2000 ms.
- Připojení musí mít jediného výhradního vlastníka. Souběžná volání nad stejným ukazatelem nejsou podporována.
- Neúspěšná komunikační transakce nebo neplatná dekódovaná odpověď mohou zneplatnit komunikační stav. Další výměny zpráv jsou odmítnuty; před uzavřením, opětovným připojením a výslovnou přípravou nové operace zkontrolujte skutečný stav robota.
- Úspěšné potvrzení příkazu ani hlášená poloha samy o sobě nezaručují skutečný mechanický pohyb nebo bezpečnost.

### Připojení k zařízení

| Funkce | Parametry | Popis |
| --- | --- | --- |
| `nv_dobot_open(robot, device)` | `nv_dobot_t **robot`, `const char *device` | Otevře a nakonfiguruje sériové zařízení. Před voláním inicializujte ukazatel volajícího na `NULL`. Odmítne ukazatel, který již není NULL. Neprovádí HOME ani nečistí frontu. |
| `nv_dobot_close(robot)` | `nv_dobot_t **robot` | Uzavře připojení, uvolní ukazatel a nastaví jej na `NULL`. Uzavření již nulového ukazatele je úspěšné. Nezastavuje pohyb ani nevypíná koncový efektor. |

```c
nv_dobot_t *robot = NULL;

if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
    perror("Open robot");
    return 1;
}

/* Use the connected robot. */

if (nv_dobot_close(&robot) < 0) {
    perror("Close robot");
    return 1;
}
```

Ukazatel na robota není kouzelná hůlka: nemávejte jím ze dvou vláken současně.

## 2. Veřejné datové typy

| Typ | Položky | Význam |
| --- | --- | --- |
| `nv_dobot_t` | Neprůhledný typ | Nativní připojení robota a interní stav. |
| `nv_pose_t` | `x, y, z, r; j1, j2, j3, j4` (float) | Hlášená kartézská poloha a čtyři kloubové úhly. |
| `nv_ptp_target_t` | `x, y, z, r` (float) | Absolutní kartézský cíl; XYZ v mm, R ve stupních. |
| `nv_ptp_delta_t` | `dx, dy, dz, dr` (float) | Relativní kartézské posunutí a natočení. |
| `nv_ptp_common_params_t` | `velocity_percent, acceleration_percent` (float) | Společné procentuální nastavení rychlosti a zrychlení PTP. |
| `nv_ptp_joint_params_t` | `velocity[4], acceleration[4]` (pole typu float) | Rychlost a zrychlení PTP jednotlivých kloubů v jednotkách protokolu zařízení. |
| `nv_ptp_coordinate_params_t` | `xyz_velocity, r_velocity, xyz_acceleration, r_acceleration` (float) | Rychlost a zrychlení kartézského pohybu a natočení PTP v jednotkách protokolu zařízení. |
| `nv_ptp_jump_params_t` | `jump_height_mm, z_limit_mm` (float) | Výška pohybu JUMP a omezení Z v milimetrech. |
| `nv_alarms_t` | `bits[16]` (uint8_t) | Bitová maska alarmů obsahující 128 bitů. |
| `nv_suction_state_t` | `enabled, sucking` (uint8_t) | Hlášené nebo požadované příznaky řízení přísavky (0 nebo 1). |
| `nv_io_mode_t` | Výčtový typ | Režim multiplexování pinu (viz část o I/O). |

`NV_ALARM_BYTES` je 16; `NV_ALARM_COUNT` je 128.

## 3. Telemetrie a alarmy

| Funkce | Parametry | Popis |
| --- | --- | --- |
| `nv_dobot_get_pose(robot, pose)` | Ukazatel na robota; `nv_pose_t *pose` | Načte XYZ/R a J1–J4. Jde o telemetrii robota, nikoli výsledek nezávislého metrologického měření. |
| `nv_dobot_get_alarms(robot, alarms)` | Ukazatel na robota; `nv_alarms_t *alarms` | Načte úplnou bitovou masku alarmů. |
| `nv_alarms_is_active(alarms, alarm_id)` | `const nv_alarms_t *alarms`; `unsigned int alarm_id` | Zkontroluje jeden bit alarmu (ID 0–127). Vrací **1** při aktivním alarmu, **0** při neaktivním a **-1** při chybě. Nekomunikuje s robotem. |
| `nv_dobot_clear_alarms(robot)` | Ukazatel na robota | Výslovně požádá o vymazání alarmů. Neodstraňuje příčinu poruchy ani znovu nespouští frontu. |

Příklad: výpis identifikátorů aktivních alarmů.

```c
nv_alarms_t alarms;

if (nv_dobot_get_alarms(robot, &alarms) == 0) {
    for (unsigned int i = 0; i < NV_ALARM_COUNT; ++i) {
        if (nv_alarms_is_active(&alarms, i) == 1) {
            printf("Active alarm: %u (0x%02X)\n", i, i);
        }
    }
}
```

Před vymazáním alarmu vždy diagnostikujte jeho příčinu. Knihovna záměrně nemaže alarmy automaticky.

## 4. Nízkoúrovňová správa fronty

Nízkoúrovňové rozhraní umožňuje volajícímu zařazovat a vykonávat vlastní posloupnosti příkazů. Operace přímo ovlivňují frontu robota a mohou zneplatnit stav připravenosti vysokoúrovňového pohybu.

| Funkce | Parametry | Popis |
| --- | --- | --- |
| `nv_dobot_queue_get_index(robot, index)` | Ukazatel na robota; `uint64_t *index` | Načte aktuální index fronty hlášený zařízením. Nezískává obsah ani délku fronty. |
| `nv_dobot_queue_start(robot)` | Ukazatel na robota | Požádá o spuštění vykonávání fronty včetně dříve čekajících příkazů. |
| `nv_dobot_queue_stop(robot)` | Ukazatel na robota | Požádá o zastavení vykonávání fronty. Potvrzení příkazu není důkazem okamžitého fyzického zastavení. |
| `nv_dobot_queue_force_stop(robot)` | Ukazatel na robota | Odešle příkaz vynuceného zastavení fronty. Nejde o bezpečnostně certifikované nouzové zastavení. |
| `nv_dobot_queue_clear(robot)` | Ukazatel na robota | Výslovně požádá o vymazání čekajících příkazů z fronty. |
| `nv_dobot_queue_wait(robot, target_index, timeout_ms)` | Ukazatel na robota; `uint64_t target_index`; `int timeout_ms` | Opakovaně čte aktuální index a alarmy, dokud není dosažen cílový index. Odmítne index vyšší než cílový nebo pokles indexu mezi měřeními (`EPROTO`); skončí při alarmu nebo uplynutí časového limitu. Sama frontu nespouští ani nezastavuje. |

### Pohyby zařazované do fronty

Každá funkce pro zařazení příkazu vrací přes `uint64_t *index` index fronty přidělený zařízením. Zařazení příkazu není totéž jako potvrzení jeho dokončení.

| Funkce | Další parametry | Popis |
| --- | --- | --- |
| `nv_dobot_home_enqueue(robot, index)` | Výstupní index | Zařadí HOME. |
| `nv_dobot_movj_enqueue(robot, target, index)` | `const nv_ptp_target_t *target`, výstupní index | Zařadí absolutní MOVJ (pohyb interpolovaný v kloubových souřadnicích do kartézského cíle). |
| `nv_dobot_movl_enqueue(robot, target, index)` | Cíl, výstupní index | Zařadí absolutní MOVL (režim lineárního pohybu). |
| `nv_dobot_jump_enqueue(robot, target, index)` | Cíl, výstupní index | Zařadí absolutní JUMP s nastavenými parametry JUMP. |
| `nv_dobot_movl_relative_enqueue(robot, delta, index)` | `const nv_ptp_delta_t *delta`, výstupní index | Zařadí relativní MOVL. |

Volající musí vědomě řídit obsah fronty, vykonávání, časové limity a ověřování dokončení. Nekombinujte vlastní správu fronty s vysokoúrovňovým pohybem bez výslovného obnovení připraveného stavu vysokoúrovňového rozhraní.

Další index ve frontě ještě není příslibem, že s námi bude vesmír spolupracovat.

## 5. Vysokoúrovňové blokující pohybové API

Toto rozhraní použijte, pokud jsou jednotlivé blokující pohyby vhodnější než ruční správa transakcí fronty.

| Funkce | Další parametry | Popis |
| --- | --- | --- |
| `nv_dobot_motion_prepare(robot, timeout_ms)` | `int timeout_ms` | Výslovně požádá o STOP a CLEAR v rámci společného časového limitu a označí vysokoúrovňovou pohybovou vrstvu za připravenou. **Zahodí čekající příkazy.** |
| `nv_dobot_home(robot, timeout_ms)` | Časový limit | Vykoná HOME a čeká na příslušný index fronty. |
| `nv_dobot_movj(robot, target, timeout_ms)` | `const nv_ptp_target_t *target`, časový limit | Vykoná absolutní MOVJ. |
| `nv_dobot_movl(robot, target, timeout_ms)` | Cíl, časový limit | Vykoná absolutní MOVL. |
| `nv_dobot_jump(robot, target, timeout_ms)` | Cíl, časový limit | Vykoná absolutní JUMP. Celá nastavená trajektorie JUMP musí být dosažitelná. |
| `nv_dobot_movl_relative(robot, delta, timeout_ms)` | `const nv_ptp_delta_t *delta`, časový limit | Vykoná relativní MOVL. |

### Pravidla vysokoúrovňového pohybu

1. Ověřte, že robot stojí, pracovní prostor je volný a připojení nevlastní jiná aplikace.
2. Výslovně připravte pohybovou vrstvu. Příprava zastaví vykonávání fronty a vymaže čekající příkazy; tím se mění stav zařízení.
3. Pro každý blokující pohyb Netivex zkontroluje alarmy, získá počáteční index, zařadí příkaz, ověří jeho vrácený index, spustí frontu, počká na dokončení, požádá o STOP a znovu zkontroluje alarmy.
4. Běžná posloupnost využívá jediný absolutní časový limit operace. Samostatný pokus o STOP po selhání může prodloužit celkovou dobu do návratu funkce.
5. Po úspěšném dokončení zůstává pohybová vrstva připravena na další vysokoúrovňový pohyb. Selhání posloupnosti, přímá manipulace s frontou nebo výpadek komunikace tento stav zneplatní.
6. Platné volání pohybové funkce na nepřipraveném připojení selže s `EPERM`. Následující výměny zpráv při neplatném komunikačním stavu selžou s `EIO`.
7. Úspěch potvrzuje očekávaný index fronty a úspěšné softwarové kontroly, nikoli nezávisle ověřenou přesnost polohy, bezkolizní trajektorii ani bezpečnostně certifikované zastavení.

Po selhání frontu automaticky znovu nespouštějte. Zkontrolujte skutečný stav robota, pokud to komunikace dovolí, načtěte diagnostiku, odstraňte příčinu poruchy a novou operaci výslovně připravte.

### Příklad (ilustrační úryvek)

Předpokládejme, že robot je připojený, stojí a `verified_target` je ověřený dosažitelný cíl typu `nv_ptp_target_t`. Uživatel schválil vymazání fronty.

```c
if (nv_dobot_motion_prepare(robot, 5000) < 0) {
    perror("Prepare motion");
    /* Cancel operation and inspect robot state. */
    return 1;
}

if (nv_dobot_movl(robot, &verified_target, 60000) < 0) {
    perror("MOVL");
    /* Do not automatically restart the queue. */
    return 1;
}

/* Read pose and verify the actual target separately if required. */
```

## 6. Konfigurace PTP

Následující funkce čtou nebo nastavují parametry nezávisle na provádění pohybu. Nastavovací funkce nezařazují pohyb do fronty.

| Funkce | Parametry za ukazatelem na robota | Popis |
| --- | --- | --- |
| `nv_dobot_ptp_get_common_params(robot, params)` | `nv_ptp_common_params_t *params` | Načte společné procentuální hodnoty rychlosti a zrychlení. |
| `nv_dobot_ptp_set_common_params(robot, params)` | `const nv_ptp_common_params_t *params` | Nastaví společné procentuální hodnoty. Obě musí být konečné a v rozsahu 1–100 včetně. |
| `nv_dobot_ptp_get_joint_params(robot, params)` | `nv_ptp_joint_params_t *params` | Načte rychlosti a zrychlení PTP jednotlivých kloubů. |
| `nv_dobot_ptp_set_joint_params(robot, params)` | `const nv_ptp_joint_params_t *params` | Nastaví hodnoty jednotlivých kloubů. Každá musí být konečná a větší než nula. |
| `nv_dobot_ptp_get_coordinate_params(robot, params)` | `nv_ptp_coordinate_params_t *params` | Načte parametry rychlosti a zrychlení kartézského pohybu a natočení PTP. |
| `nv_dobot_ptp_set_coordinate_params(robot, params)` | `const nv_ptp_coordinate_params_t *params` | Nastaví souřadnicové parametry. Každá hodnota musí být konečná a větší než nula. |
| `nv_dobot_ptp_get_jump_params(robot, params)` | `nv_ptp_jump_params_t *params` | Načte výšku JUMP a omezení Z. |
| `nv_dobot_ptp_set_jump_params(robot, params)` | `const nv_ptp_jump_params_t *params` | Nastaví parametry JUMP. Hodnoty musí být konečné a výška JUMP nezáporná. |

Uvedená validace popisuje kontroly prováděné knihovnou; neurčuje bezpečný provozní rozsah pro každou polohu robota nebo verzi firmwaru. Používejte vhodnou konfiguraci robota a výsledné hodnoty ověřte opětovným načtením parametrů.

JUMP není jen MOVL s větším nadšením: záleží na celé trajektorii.

## 7. Multiplexování I/O, digitální výstup a ADC

### Režimy pinů

| Konstanta | Hodnota | Význam |
| --- | ---: | --- |
| `NV_IO_MODE_DUMMY` | 0 | Neaktivní/nepřiřazený režim |
| `NV_IO_MODE_DO` | 1 | Digitální výstup |
| `NV_IO_MODE_PWM` | 2 | Režim PWM |
| `NV_IO_MODE_DI` | 3 | Režim digitálního vstupu |
| `NV_IO_MODE_ADC` | 4 | Režim analogového vstupu |

Číselné hodnoty DO a PWM odpovídají implementovanému a experimentálně zkoumanému mapování protokolu v tomto projektu. Ne všechny fyzické piny podporují všechny režimy. Čtení digitálních vstupů a řízení střídy PWM zatím nejsou zpřístupněny jako implementované veřejné funkce.

### Nízkoúrovňové API

| Funkce | Další parametry | Popis |
| --- | --- | --- |
| `nv_dobot_io_set_mode(robot, address, mode)` | `unsigned int address`, `nv_io_mode_t mode` | Výslovně nastaví multiplexor pinu. |
| `nv_dobot_digital_output_set(robot, address, level)` | Adresa, `unsigned int level` | Zapíše LOW (0) nebo HIGH (1) na digitální výstup. |
| `nv_dobot_io_get_adc(robot, address, value)` | Adresa, `uint16_t *value` | Načte neznaménkovou surovou hodnotu ADC (0–4095). Neplatná adresa v odpovědi a hodnoty mimo rozsah se považují za chyby protokolu. |

### Zjednodušené vysokoúrovňové API

| Funkce | Další parametry | Popis |
| --- | --- | --- |
| `nv_dobot_pin_mode(robot, pin, mode)` | `unsigned int pin`, `nv_io_mode_t mode` | Zjednodušené rozhraní nad `nv_dobot_io_set_mode()`. |
| `nv_dobot_digital_write(robot, pin, value)` | Pin, `unsigned int value` | Zjednodušené rozhraní nad `nv_dobot_digital_output_set()`. |
| `nv_dobot_analog_read(robot, pin, value)` | Pin, `uint16_t *value` | Zjednodušené rozhraní nad `nv_dobot_io_get_adc()`. |

Knihovna přijímá číselné adresy pinů 1–20; nejde však o potvrzení elektrických vlastností jednotlivých pinů. Požadovaný režim nastavte výslovně; čtení ani zápis jej automaticky nemění.

Hodnota ADC je surová, nikoli kalibrovaná hodnota napětí. Před přivedením jakéhokoli signálu ověřte napěťové limity, referenční napětí, zapojení a kompatibilitu zátěže. Při předchozích zkouškách byl použit externě změřený digitální výstup a ověřená zpětná smyčka s odporovým děličem.

## 8. Přísavka

| Funkce | Další parametry | Popis |
| --- | --- | --- |
| `nv_dobot_suction_get(robot, state)` | `nv_suction_state_t *state` | Načte hlášené příznaky povolení a sání. |
| `nv_dobot_suction_set(robot, state)` | `const nv_suction_state_t *state` | Nastaví oba příznaky. Každý musí být 0 nebo 1; kombinace enabled=0 a sucking=1 je odmítnuta. |
| `nv_dobot_suction_on(robot)` | Žádné | Nastaví enabled=1, sucking=1. |
| `nv_dobot_suction_off(robot)` | Žádné | Nastaví enabled=1, sucking=0. |
| `nv_dobot_suction_disable(robot)` | Žádné | Nastaví enabled=0, sucking=0. |

Tyto funkce ovládají koncový efektor a nezahajují pohyb robotického ramene. Neměří podtlak, kvalitu uchopení ani spolehlivost držení břemene. Před vypnutím sání nebo deaktivací přísavky ověřte skutečný stav břemene.

## 9. Zpracování chyb

| Typické errno | Význam |
| --- | --- |
| `EINVAL` | Neplatný ukazatel, argument, režim, parametr nebo časový limit. |
| `EBUSY` | Pokus otevřít již inicializovaný ukazatel nebo obsazený prostředek. |
| `EPERM` | Vysokoúrovňová pohybová vrstva není připravena. |
| `EIO` | Neplatný komunikační stav nebo chyba vstupu/výstupu. |
| `ECANCELED` | Pohyb nebo čekání na frontu byly zrušeny kvůli zjištěnému aktivnímu alarmu. |
| `EPROTO` | Neplatná odpověď nebo neočekávaný vývoj indexu fronty. |
| `ETIMEDOUT` | Uplynul časový limit komunikace nebo operace. |

Ze sériové transportní vrstvy mohou být předány i další systémové chyby. Tabulka tedy není vyčerpávající.

Kontrolujte návratové hodnoty. Při selhání zachovejte diagnostické informace před zahájením obnovy. Neúspěšný příkaz mohl být robotem přijat, i když nedorazila odpověď. Vyhněte se slepému opakování příkazů.

Knihovna nemůže zaručit úspěšné zastavení po ztrátě komunikace. Používejte nezávislá fyzická bezpečnostní opatření; STOP ani FORCE STOP fronty nepovažujte za bezpečnostně certifikované nouzové zastavení.

## 10. Sestavení a příklady

Postup sestavení je uveden v [README repozitáře](../README_cz.md), spustitelné programy v jazyce C najdete v adresáři `examples/`. Adresář `tests/` obsahuje automatizované testy protokolu, transportu, fronty, pohybu a I/O.

Pro pohodlné rozhraní v Pythonu viz [referenční příručka Python API](PYTHON_API_cz.md).
