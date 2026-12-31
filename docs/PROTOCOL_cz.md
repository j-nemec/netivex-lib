# Netivex-lib — binární komunikační protokol Dobot Magician

**Technická reference implementace · vývojová verze 0.2.0 · 31. prosince 2026**

## 1. Rozsah a značení

Tento dokument popisuje přenosové formáty používané knihovnou Netivex-lib pro Dobot Magician. Doplňuje [referenční dokumentaci C API](C_API_cz.md) a [referenční dokumentaci Python API](PYTHON_API_cz.md). Zahrnuje 17 identifikátorů příkazů a 26 variant operací implementovaných v tomto vývojovém milníku; nejde o specifikaci všech příkazů podporovaných firmwarem Dobotu.

Podkladem jsou zaznamenané výřezy zdrojového kódu, testovací vektory, rozbor USB komunikace a hardwarové experimenty projektu z 29.–31. prosince 2026. Popis základních vrstev vychází ze zaznamenané implementace; úplný aktuální repozitář a původní USB záznam nebyly pro tento dokument nezávisle znovu načteny. Původní dokumentace výrobce není rozmnožována. Pozorování konkrétního zařízení nelze automaticky zobecnit na všechny verze firmwaru.

- TX: hostitelský počítač → robot; RX: robot → hostitelský počítač.
- Všechny výpisy rámců a sloupce ID/CTRL/MODE používají hexadecimální bajty bez prefixu `0x`.
- B znamená bajt (8 bitů). Délky a offsety jsou uvedeny dekadicky, není-li výslovně řečeno, že jsou hexadecimální.
- Offsety dat začínají nulou v oblasti PARAMS, nikoli na začátku celého rámce. Přičtením 5 získáme odpovídající offset v rámci.
- ACK označuje strukturálně platnou odpověď s očekávaným ID a CTRL bez datových parametrů, nikoli nutně ověření požadované fyzické akce.
- Není-li výslovně uvedeno, že jde o pozorované bajty, jsou hexadecimální příklady vypočtené ilustrační rámce nebo známé testovací vektory. Nejde o nové USB záznamy. Hodnoty pohybu a výstupů demonstrují serializaci, nikoli pokyny k jejich vykonání na zařízení.

## 2. Architektura implementace

```text
Aplikace C / Python
        |
Veřejné API Dobotu (include/netivex.h)
        |
src/dobot/   ID, CTRL, formát dat        <--> src/core/serialization.c
        |
nv_dobot_exchange / nv_dobot_exchange_until
        |
src/core/transaction.c
        +----> src/core/protocol.c          kódování/dekódování rámce
        |
        +----> src/transport/serial_posix.c  sériový proud bajtů POSIX
                        |
                   Dobot Magician
```

Serializační vrstvu volají obslužné funkce příkazů při sestavování a dekódování PARAMS; sama rámce neodesílá. Architektura odděluje formát rámce od jednotlivých příkazů robota a umožňuje testovat kodér a dekodér bez hardwaru.

| Zdrojový soubor | Odpovědnost |
| --- | --- |
| `src/core/protocol.h`, `protocol.c` | Konstanty rámce, kontrolní součet, kódování, dekódování a strukturální kontroly. |
| `src/core/serialization.h`, `serialization.c` | Explicitní převod mezi číselnými hodnotami C a poli bajtů v Little Endian. |
| `src/core/transaction.h`, `transaction.c` | Jedna transakce požadavek/odpověď, volání transportu, přiřazení odpovědi a přesná délka dat. |
| `src/transport/serial.h`, `serial_posix.c` | Konfigurace sériového portu, úplné zápisy, čtení přesného počtu bajtů a monotónní časové limity. |
| `src/dobot/device.c`, `device_internal.h` | Životní cyklus připojení, platnost komunikace a rozhraní pro výměnu zpráv se zařízením. |
| `src/dobot/pose.c`, `alarms.c`, `queue.c`, `home.c`, `ptp.c`, `suction.c`, `io.c` | Datové formáty jednotlivých příkazů, validace a interpretace. |
| `src/dobot/motion.c` | Vysokoúrovňové skládání operací fronty a pohybu. |

## 3. Transportní vrstva

Implementovaný linuxový transport používá sériové zařízení POSIX (například `/dev/ttyUSB0`) s následující konfigurací:

| Parametr | Nastavení |
| --- | --- |
| Přenosová rychlost | 115200 baud |
| Datové bity | 8 |
| Parita | Žádná |
| Stop bity | 1 (8N1) |
| Režim terminálu | Raw, binární |
| Hardwarové/softwarové řízení toku | Vypnuto |
| DTR/RTS | Výslovně vynulovány |
| Přístup | Neblokující, výhradní (`TIOCEXCL`), jediný vlastník |

Nepoužívá se textový oddělovač konce řádku. Proud bajtů může být předáván několika dílčími operacemi čtení nebo zápisu. Transport proto opakuje operace až do přenosu požadovaného počtu bajtů nebo vypršení absolutního časového limitu. Hranice paketů v USB záznamu nejsou hranicemi rámců Dobotu; jeden rámec může být rozdělen do více transportních přenosů.

## 4. Společný formát rámce

```text
+------+------+------+------+------+-----------------+------+
|  AA  |  AA  | LEN  |  ID  | CTRL | PARAMS (N bajtů)| CHK  |
+------+------+------+------+------+-----------------+------+
   0      1      2      3      4       5 ... 4+N       5+N
```

| Pole | Velikost | Popis |
| --- | ---: | --- |
| Hlavička | 2 B | Pevné bajty `AA AA` v tomto pořadí. |
| LEN | 1 B | Délka ID + CTRL + PARAMS. Nezahrnuje hlavičku, samotné LEN ani CHK. |
| ID | 1 B | Identifikátor příkazu. |
| CTRL | 1 B | Volba čtení/zápisu a zařazení do fronty. |
| PARAMS | N B | Binární data konkrétního příkazu; mohou být prázdná. |
| CHK | 1 B | Aditivní kontrolní součet jako dvojkový doplněk součtu ID, CTRL a PARAMS. |

```text
LEN = N + 2
total_frame_length = LEN + 4 = N + 6
2 <= LEN <= 255
0 <= N <= 253
6 <= total_frame_length <= 259
```

Příklad: TX GetPose neobsahuje žádná data, takže LEN je `02`. RX GetPose obsahuje 32 datových bajtů, takže LEN je `22` (dekadicky 34) a celý rámec má 38 bajtů.

Zaznamenané konstanty kodéru a dekodéru jsou `NV_FRAME_HEADER` (0xAA), `NV_FRAME_MIN_SIZE` (6), `NV_FRAME_MAX_SIZE` (259) a `NV_MAX_PARAMS_SIZE` (253).

### 4.1 CTRL

| CTRL | Binárně | RW bit 0 | Queue bit 1 | Význam v Netivexu |
| --- | --- | ---: | ---: | --- |
| 00 | 00000000 | 0 | 0 | Čtení |
| 01 | 00000001 | 1 | 0 | Okamžitý zápis/řízení |
| 03 | 00000011 | 1 | 1 | Zápis do fronty |

Dokumentované operace používají pouze tyto hodnoty CTRL. Nevyužité bity a ostatní kombinace jsou mimo implementovanou množinu příkazů. Podle popsaných smluv odpovědi musejí ID a CTRL odpovídat požadavku. Odpovědi na zařazený pohyb vracejí přidělený index místo prázdného ACK.

### 4.2 Kontrolní součet

```text
S   = ID + CTRL + sum(PARAMS)
CHK = (-S) mod 256
(ID + CTRL + sum(PARAMS) + CHK) mod 256 = 0
```

Hlavička a bajt délky se nezahrnují. Následující úryvek C vyjadřuje aritmetiku funkce `nv_checksum()`:

```c
uint8_t sum = 0;
for (size_t i = 0; i < length; ++i)
    sum = (uint8_t)(sum + data[i]);
return (uint8_t)(0u - sum);
```

Výpočet pro konfiguraci EIO14 jako DO:

```text
AA AA 04 82 01 0E 01 6E

S   = 0x82 + 0x01 + 0x0E + 0x01 = 0x92
CHK = 0x100 - 0x92 = 0x6E
0x92 + 0x6E = 0x100 -> 0x00 modulo 256
```

Změna jediného datového bajtu změní tento kontrolní součet, ale vzájemně se kompenzující změny bajtů nebo jejich záměna pořadí jej mohou ponechat nezměněný. Nejde o CRC, autentizační mechanismus ani bezpečnostní kontrolu.

## 5. Kódování čísel a pořadí bajtů

### 5.1 Little Endian a Big Endian

Little Endian (LE) ukládá nejméně významný bajt jako první. Big Endian (BE), běžně používaný u vícebajtových celých čísel v síťovém pořadí, ukládá nejvýznamnější bajt jako první.

| Bitový vzor čísla | Šířka | Pořadí bajtů LE | Pořadí bajtů BE |
| --- | ---: | --- | --- |
| `0x1234` | 16 | `34 12` | `12 34` |
| `0x12345678` | 32 | `78 56 34 12` | `12 34 56 78` |
| `0x0123456789ABCDEF` | 64 | `EF CD AB 89 67 45 23 01` | `01 23 45 67 89 AB CD EF` |

Vícebajtová pole Dobotu používaná v Netivexu mají pořadí LE. ID, CTRL, LEN, MODE, adresy pinů, jednotlivé příznaky a kontrolní součet jsou jednobajtové a pořadí bajtů se jich netýká. Data alarmů jsou pole bajtů, nikoli jedno celé číslo. Hlavička rámce je pevná posloupnost bajtů.

I na počítačích s Little Endian implementace výslovně serializuje číselná pole místo přímého odeslání struktury C. Výplň struktury (padding), zarovnání, reprezentace typu a pořadí bajtů hostitele nejsou zárukami přenosového formátu. To je důležité zejména při portování na jiný procesor nebo zpřístupnění knihovny pomocí `ctypes`. Síťové protokoly vytvářené nad Netivexem si mohou nezávisle zvolit vlastní pořadí bajtů; TCP/IP automaticky nemění pořadí bajtů aplikačních dat.

### 5.2 Neznaménková celá čísla

Indexy fronty jsou 64bitová neznaménková celá čísla; hodnoty ADC se přenášejí v 16 bitech. U pole bajtů `b` v Little Endian je hodnota rovna součtu členů `b[i] * 2^(8*i)`.

```c
uint64_t value = 0;
for (unsigned int i = 0; i < 8; ++i)
    value |= (uint64_t)data[i] << (8 * i);
```

Přetypování před posunem je důležité: operace musí proběhnout v požadované šířce celočíselného typu. Opačný převod získává jednotlivé bajty postupnými posuny doprava a zkrácením na `uint8_t`.

```text
queue index 42: 2A 00 00 00 00 00 00 00
ADC value 4095: FF 0F
```

### 5.3 Čísla s plovoucí řádovou čárkou IEEE 754 binary32

Kartézské souřadnice, úhly a parametry PTP využívají 32bitové hodnoty s plovoucí řádovou čárkou (jeden znaménkový bit, osm bitů exponentu, 23 bitů zlomkové části). Pro normalizované hodnoty má mantisa implicitní vedoucí jedničku a exponent posun (bias) 127.

| Hodnota | Bity binary32 (hex) | Přenosové bajty LE |
| --- | --- | --- |
| 1.0 | 3F800000 | `00 00 80 3F` |
| 2.0 | 40000000 | `00 00 00 40` |
| -10.0 | C1200000 | `00 00 20 C1` |
| 20.0 | 41A00000 | `00 00 A0 41` |
| 30.0 | 41F00000 | `00 00 F0 41` |

Převod musí zachovat bitovou reprezentaci, nikoli numericky převést `float` na celé číslo. Zaznamenaná implementace kontroluje požadovanou šířku typu float a vlastnosti binary32 již při překladu. Využívá `memcpy` mezi hodnotou float a její 32bitovou reprezentací a explicitní bitové posuny (na běžných platformách s kompatibilním pořadím bajtů celočíselné a plovoucí reprezentace).

```c
uint32_t bits;
memcpy(&bits, &value, sizeof(bits));
for (unsigned int i = 0; i < 4; ++i)
    data[i] = (uint8_t)(bits >> (8 * i));
```

Dekódování zrekonstruuje celočíselný bitový vzor a zkopíruje jej do hodnoty float. Samotný kodér/dekodér neodmítá NaN a nekonečno; konečnost číselných hodnot ověřuje vrstva jednotlivých příkazů. Serializační funkce předpokládá, že volající poskytne platnou paměť požadované velikosti.

### 5.4 Serializační funkce

| Interní funkce | Bajty | Směr |
| --- | ---: | --- |
| `nv_encode_u64_le` | 8 | uint64_t → LE |
| `nv_decode_u64_le` | 8 | LE → uint64_t |
| `nv_encode_f32_le` | 4 | float → LE |
| `nv_decode_f32_le` | 4 | LE → float |

Dekódování ADC typu uint16_t je implementováno přímo v `src/dobot/io.c` pomocí bitových posunů. Tyto funkce jsou interními stavebními prvky, nikoli součástí stabilního veřejného API.

## 6. Kodér, dekodér a zpracování transakce

### 6.1 Kodér a dekodér rámce

Zaznamenaná funkce `nv_frame_encode()` přijímá ID, CTRL, vstupní data a jejich délku, cílový buffer a jeho kapacitu. Vrací počet zakódovaných bajtů nebo nulu při neúspěchu. Před kódováním kontroluje cílový buffer, maximální délku dat, nenulový ukazatel na data při nenulové délce a výstupní kapacitu.

`nv_frame_decode()` ověřuje celý rámec: ukazatele, minimální a maximální délku, pevnou hlavičku, LEN >= 2, přesnou délku vyplývající z LEN a kontrolní součet. Při úspěchu zpřístupní ID, CTRL, ukazatel na PARAMS a délku dat ve struktuře `nv_frame_view_t`. Při neúspěchu vrací nulu. Pohled odkazuje na původní buffer rámce, a proto platí pouze po dobu existence tohoto nezměněného bufferu.

Zaznamenané interní rozhraní:

```c
uint8_t nv_checksum(const uint8_t *data, size_t length);

size_t nv_frame_encode(uint8_t id, uint8_t ctrl,
                       const uint8_t *params, size_t params_length,
                       uint8_t *frame, size_t frame_capacity);

typedef struct {
    uint8_t id;
    uint8_t ctrl;
    const uint8_t *params;
    size_t params_length;
} nv_frame_view_t;

size_t nv_frame_decode(const uint8_t *frame, size_t frame_length,
                       nv_frame_view_t *decoded);
```

Dekodér vrací ověřenou délku celého rámce. Kapacity bufferů musejí odpovídat skutečně dostupné paměti a vstupní a výstupní buffer při kódování se nesmějí překrývat. Dekódovaný pohled není kopií; při nulové délce PARAMS není dovoleno dereferencovat ukazatel jako parametr.

### 6.2 Transakce a časové limity

`nv_transaction()` vytvoří absolutní časovou hranici z relativního časového limitu; `nv_transaction_until()` přijímá předem vypočtenou absolutní časovou hranici (deadline). Společná logika požadavku a odpovědi:

1. Ověřit data a očekávanou kapacitu odpovědi; zakódovat TX rámec.
2. Zapsat celý TX rámec.
3. Načíst přesně tři bajty: AA, AA, LEN.
4. Odmítnout chybnou hlavičku nebo LEN menší než 2. Odvodit délku RX = LEN + 4.
5. Načíst zbývajících LEN + 1 bajtů se stejnou časovou hranicí.
6. Dekódovat rámec a ověřit kontrolní součet a celkovou strukturu.
7. Vyžadovat shodu ID, CTRL a přesnou očekávanou délku dat RX.
8. Zkopírovat pouze ověřené PARAMS do bufferu volajícího; vrátit 0.

Transport používá `CLOCK_MONOTONIC` a `poll()` k časovému omezení vstupu/výstupu. Zpracovává dílčí přenosy a přerušení bez přidělování nového časového limitu pro každý bajt. Vrstva zařízení používá výchozí limit transakce 2000 ms; nadřazený časový limit operace může být kratší. Transakce není atomická operace s možností návratu původního stavu: platný požadavek mohl být vykonán, i když se odpověď ztratila.

Zaznamenaný parser očekává, že následující odpověď začíná platnou hlavičkou. Nehledá neomezeně nový rámec ani slepě neopakuje příkazy. Na připojení čeká vždy nejvýše jeden požadavek na odpověď; implementovaný rámec nemá samostatné sekvenční ID transakce.

### 6.3 Klasifikace chyb

| Podmínka | Typická chyba |
| --- | --- |
| Neplatné argumenty, nedostatečná cílová kapacita | `EINVAL` |
| Chybná hlavička, kontrolní součet, délka, ID nebo CTRL | `EPROTO` |
| Uplynutí časového limitu | `ETIMEDOUT` |
| Přerušená nebo neplatná komunikace | `EIO` nebo předaná chyba transportu v errno |
| Aktivní alarm při pohybové posloupnosti | `ECANCELED` |
| Nepřipravená vysokoúrovňová pohybová vrstva | `EPERM` |

Kontroly odpovědí na úrovni zařízení navíc odmítají sémanticky neplatný obsah (například odpověď ADC s nesprávným pinem nebo hodnotou vyšší než 4095). Neplatný komunikační stav zabrání dalším výměnám a zneplatní připravenost pohybu. Obnovení provozu je výslovným rozhodnutím aplikace po kontrole skutečného stavu, nikoli automatickým opakováním příkazu.

## 7. Přehled implementovaných příkazů

Velikosti TX a RX uvádějí jak velikost PARAMS, tak velikost celého rámce. Operace se stejným ID a různým CTRL nebo MODE jsou uvedeny zvlášť. Každý řádek má úplné ukázkové rámce v kapitole 14.
| ID / CTRL | Operace | Funkce C | TX data / rámec (B) | RX data / rámec (B) |
| --- | --- | --- | ---: | ---: |
| `0A/00` | GetPose | `nv_dobot_get_pose` | 0 / 6 | 32 / 38 |
| `14/00` | GetAlarms | `nv_dobot_get_alarms` | 0 / 6 | 16 / 22 |
| `14/01` | ClearAlarms | `nv_dobot_clear_alarms` | 0 / 6 | 0 / 6 |
| `F0/01` | QueueStart | `nv_dobot_queue_start` | 0 / 6 | 0 / 6 |
| `F1/01` | QueueStop | `nv_dobot_queue_stop` | 0 / 6 | 0 / 6 |
| `F2/01` | QueueForceStop | `nv_dobot_queue_force_stop` | 0 / 6 | 0 / 6 |
| `F5/01` | QueueClear | `nv_dobot_queue_clear` | 0 / 6 | 0 / 6 |
| `F6/00` | QueueGetIndex | `nv_dobot_queue_get_index` | 0 / 6 | 8 / 14 |
| `1F/03` | HOME | `nv_dobot_home_enqueue` | 4 / 10 | 8 / 14 |
| `50/00` | PTP Joint GET | `nv_dobot_ptp_get_joint_params` | 0 / 6 | 32 / 38 |
| `50/01` | PTP Joint SET | `nv_dobot_ptp_set_joint_params` | 32 / 38 | 0 / 6 |
| `51/00` | PTP Coordinate GET | `nv_dobot_ptp_get_coordinate_params` | 0 / 6 | 16 / 22 |
| `51/01` | PTP Coordinate SET | `nv_dobot_ptp_set_coordinate_params` | 16 / 22 | 0 / 6 |
| `52/00` | PTP Jump GET | `nv_dobot_ptp_get_jump_params` | 0 / 6 | 8 / 14 |
| `52/01` | PTP Jump SET | `nv_dobot_ptp_set_jump_params` | 8 / 14 | 0 / 6 |
| `53/00` | PTP Common GET | `nv_dobot_ptp_get_common_params` | 0 / 6 | 8 / 14 |
| `53/01` | PTP Common SET | `nv_dobot_ptp_set_common_params` | 8 / 14 | 0 / 6 |
| `54/03` | JUMP | `nv_dobot_jump_enqueue` | 17 / 23 | 8 / 14 |
| `54/03` | MOVJ | `nv_dobot_movj_enqueue` | 17 / 23 | 8 / 14 |
| `54/03` | MOVL | `nv_dobot_movl_enqueue` | 17 / 23 | 8 / 14 |
| `54/03` | MOVL relative | `nv_dobot_movl_relative_enqueue` | 17 / 23 | 8 / 14 |
| `3E/00` | Suction GET | `nv_dobot_suction_get` | 0 / 6 | 2 / 8 |
| `3E/01` | Suction SET | `nv_dobot_suction_set` | 2 / 8 | 0 / 6 |
| `82/01` | I/O multiplex SET | `nv_dobot_io_set_mode` | 2 / 8 | 0 / 6 |
| `83/01` | Digital output SET | `nv_dobot_digital_output_set` | 2 / 8 | 0 / 6 |
| `86/00` | Analog input GET | `nv_dobot_io_get_adc` | 1 / 7 | 3 / 9 |

## 8. Telemetrie a alarmy

### 8.1 GetPose — 0A/00

TX neobsahuje parametry. RX obsahuje 32 bajtů, osm za sebou uložených hodnot binary32 LE:

| Pole | Offset PARAMS | Offset rámce | Jednotka |
| --- | ---: | ---: | --- |
| X | 0 | 5 | mm |
| Y | 4 | 9 | mm |
| Z | 8 | 13 | mm |
| R | 12 | 17 | stupně |
| J1 | 16 | 21 | stupně |
| J2 | 20 | 25 | stupně |
| J3 | 24 | 29 | stupně |
| J4 | 28 | 33 | stupně |

Hlášené hodnoty popisují polohu robota; nejde o nezávislé měření polohy. Nekonečné a nedefinované dekódované hodnoty jsou odmítnuty.

### 8.2 GetAlarms a ClearAlarms — 14/00 a 14/01

GET vrací přesně 16 bajtů bitové masky (128 identifikátorů alarmů). Alarm n se nachází v bajtu PARAMS `n / 8`, na bitu `n % 8`; nejméně významný bit je číslován nulou.

```c
unsigned int byte_index = alarm_id / 8u;
unsigned int bit_index = alarm_id % 8u;
int active = (alarms.bits[byte_index] >> bit_index) & 1u;
```

Pro alarm 18 (hex 12) je index bajtu = 2 a index bitu = 2. Maska obsahující pouze tento alarm má `04` na offsetu PARAMS 2 (offset rámce 7). Při zkoušce JUMP 31. prosince byl pozorován aktivní alarm ID 18; příklad v kapitole 14 je vypočtený rámec s jediným alarmem, nikoli jeho nezpracovaný záznam.

CLEAR neposílá žádné PARAMS a očekává prázdný ACK. Neodstraňuje mechanickou závadu ani znovu nespouští frontu. Funkce `nv_alarms_is_active()` pouze vyhodnocuje již načtenou masku v místní paměti; neodesílá samostatný příkaz.

## 9. Řízení fronty a HOME

| ID / CTRL | Operace | Význam v protokolu |
| --- | --- | --- |
| F0/01 | Start | Požadavek na vykonávání aktuálně zařazených příkazů. |
| F1/01 | Stop | Požadavek na zastavení vykonávání fronty. |
| F2/01 | Force stop | Odeslání samostatného příkazu vynuceného zastavení fronty. |
| F5/01 | Clear | Požadavek na vymazání čekajících příkazů fronty. |
| F6/00 | Get index | Čtení aktuálního indexu, uint64_t LE na offsetu PARAMS 0. |

Všechny čtyři zápisové/řídicí operace mají nulový počet datových bajtů TX a RX; jejich úplné rámce mají šest bajtů. Jde o samostatná ID, nikoli dílčí příkazy jednoho společného ID. Vrácený index není počet položek fronty; současné API nedokáže číst úplný obsah fronty.

HOME používá ID `1F`, CTRL `03`. TX obsahuje čtyři nulové bajty (parametry podle zaznamenané implementace); RX obsahuje přidělený index fronty typu uint64_t LE. TX má LEN `06`, zatímco RX má LEN `0A`. V datech HOME se nepředává kartézský cíl.

Zařazení a vykonání příkazu jsou odlišné operace. Příkaz může začít ihned po zařazení, pokud je vykonávání fronty již povoleno. Přijetí přiděleného indexu nedokazuje dokončení. Rozhraní pro čekání na frontu opakovaně čte index a alarmy, odmítá neplatný průběh indexu a čeká na cíl v rámci společného časového limitu. Vysokoúrovňové API výslovně připraví frontu (STOP/CLEAR), následně kontroluje alarmy a počáteční index, zařadí pohyb, ověří přidělený index, spustí frontu, čeká, požádá o STOP a znovu zkontroluje alarmy.

Softwarové STOP a FORCE STOP nejsou bezpečnostně certifikované funkce nouzového zastavení. Ztracená odpověď může znamenat neznámý skutečný stav robota.

## 10. Konfigurace a pohyb PTP

### 10.1 Parametry PTP Joint — 50/00 GET, 50/01 SET

Velikost dat je 32 bajtů. GET má prázdný TX a tato data v RX; SET odesílá stejné uspořádání dat a očekává prázdný ACK.

| Pole | Offsety PARAMS | Typ |
| --- | --- | --- |
| Rychlost J1, J2, J3, J4 | 0, 4, 8, 12 | každá f32 LE |
| Zrychlení J1, J2, J3, J4 | 16, 20, 24, 28 | každé f32 LE |

Nejprve jsou seskupeny rychlosti, po nich zrychlení; nejsou střídány po jednotlivých kloubech. Hodnoty používají jednotky protokolu zařízení. Knihovna ověřuje konečné kladné parametry, nestanovuje však univerzální mechanické limity.

### 10.2 Parametry PTP Coordinate — 51/00 GET, 51/01 SET

Velikost dat je 16 bajtů se stejným principem GET/SET.

| Pole | Offset PARAMS | Typ |
| --- | ---: | --- |
| Rychlost XYZ | 0 | f32 LE |
| Rychlost R | 4 | f32 LE |
| Zrychlení XYZ | 8 | f32 LE |
| Zrychlení R | 12 | f32 LE |

Parametry používají jednotky protokolu zařízení. Na rozdíl od PTP Common nejde o procentuální hodnoty. Nastavované hodnoty musejí být konečné a kladné.

### 10.3 Parametry PTP Jump — 52/00 GET, 52/01 SET

| Pole | Offset PARAMS | Typ / jednotka |
| --- | ---: | --- |
| Výška skoku | 0 | f32 LE, mm |
| Omezení Z | 4 | f32 LE, mm |

Osm bajtů v RX GET nebo TX SET. Obě hodnoty musejí být konečné; výška skoku nezáporná. Nastavení hodnot nezařazuje pohyb do fronty. Konfigurovaná trajektorie skoku a dosažitelnost robota jsou důležité nezávisle na kódování.

### 10.4 Parametry PTP Common — 53/00 GET, 53/01 SET

| Pole | Offset PARAMS | Typ / jednotka |
| --- | ---: | --- |
| Rychlost | 0 | f32 LE, procenta |
| Zrychlení | 4 | f32 LE, procenta |

Osm bajtů v RX GET nebo TX SET. Obě nastavované hodnoty musejí být konečné a v rozsahu 1 až 100 včetně. Příklad 30 % / 20 % se serializuje jako `00 00 F0 41 00 00 A0 41`. Dne 31. prosince uživatel načetl 80 % / 80 %, nastavil 30 % / 20 % a zpětně načetl 30 % / 20 %. Hodnoty jsou poměry, nikoli změřená rychlost v mm/s.

### 10.5 Příkaz PTP — 54/03

Všechny implementované režimy PTP sdílejí jedinou dvojici ID/CTRL. První parametr vybírá režim; následujících 16 bajtů obsahuje čtyři hodnoty binary32 LE.

| Pole | Offset PARAMS | Offset rámce | Velikost |
| --- | ---: | ---: | ---: |
| MODE | 0 | 5 | 1 |
| X nebo dX | 1 | 6 | 4 |
| Y nebo dY | 5 | 10 | 4 |
| Z nebo dZ | 9 | 14 | 4 |
| R nebo dR | 13 | 18 | 4 |

| MODE | Interpretace |
| --- | --- |
| 00 | JUMP do absolutního kartézského cíle s nastavenými parametry skoku. |
| 01 | MOVJ do absolutního kartézského cíle s interpolací kloubů. |
| 02 | MOVL do absolutního kartézského cíle v režimu lineárního pohybu. |
| 07 | Relativní MOVL; hodnotami jsou přírůstky souřadnic a natočení. |

XYZ jsou vyjádřeny v mm a R ve stupních; pro relativní pohyb jde o přírůstky ve stejných jednotkách. TX obsahuje přesně 17 datových bajtů; LEN je `13` (dekadicky 19); celý TX rámec má 23 bajtů. RX obsahuje pouze přidělený osmibajtový LE index fronty. Nezarovnané offsety hodnot float 1, 5, 9 a 13 jsou důvodem, proč nepřetypovávat bajtový buffer na strukturu C.

Změna bajtu MODE změní kontrolní součet, i když všechny ostatní hodnoty zůstanou stejné. Pro ilustrační hodnoty 1, 2, 3, 4 jsou kontrolní součty čtyř režimů postupně 6A, 69, 68 a 63 (viz kapitola 14). Tyto hodnoty jsou pouze testovacími vektory, nikoli ověřenými dosažitelnými cíli.

## 11. Koncový efektor – přísavka — 3E

| Operace | CTRL | TX PARAMS | RX PARAMS |
| --- | --- | --- | --- |
| GET | 00 | Prázdné | enabled, sucking |
| SET | 01 | enabled, sucking | Prázdný ACK |

Oba příznaky jsou samostatné bajty na offsetech 0 a 1, nikoli bity umístěné do jednoho bajtu. Platné kombinace zápisu:

| Stav | enabled | sucking | Úplný TX |
| --- | ---: | ---: | --- |
| ON | 1 | 1 | `AA AA 04 3E 01 01 01 BF` |
| OFF | 1 | 0 | `AA AA 04 3E 01 01 00 C0` |
| DISABLE | 0 | 0 | `AA AA 04 3E 01 00 00 C1` |

ACK SET je ve všech třech případech `AA AA 02 3E 01 C1`. GET odmítá příznaky s hodnotou vyšší než 1; SET navíc odmítá enabled=0 se sucking=1. Tyto příznaky popisují požadovaný/hlášený stav řízení, nikoli senzorové měření podtlaku nebo kvality uchopení.

## 12. Multiplexování I/O, digitální výstup a ADC

### 12.1 Nastavení multiplexoru — 82/01

TX má přesně dvě nezávislá jednobajtová pole typu uint8_t:

| Offset PARAMS | Pole |
| ---: | --- |
| 0 | Adresa pinu (číslo EIO) |
| 1 | Režim multiplexoru |

| Režim | Hodnota v Netivexu | Význam |
| --- | ---: | --- |
| DUMMY | 0 | Nepřiřazený/neaktivní |
| DO | 1 | Digitální výstup |
| PWM | 2 | Pulzně šířková modulace |
| DI | 3 | Digitální vstup |
| ADC | 4 | Analogový vstup |

Knihovna přijímá adresy 1–20; nejde o tvrzení, že každý pin podporuje všechny režimy. Čtení DI a řízení střídy PWM v současnosti nejsou implementovány. RX je prázdný ACK.

Příklady (konfigurace, nikoli úroveň výstupu):

```text
EIO13 -> DO   TX AA AA 04 82 01 0D 01 6F
EIO14 -> DO   TX AA AA 04 82 01 0E 01 6E
EIO15 -> ADC  TX AA AA 04 82 01 0F 04 6A
              RX AA AA 02 82 01 7D
```

### 12.2 Zápis digitálního výstupu — 83/01

TX má dvě pole uint8_t: adresu pinu na offsetu 0 a logickou úroveň výstupu na offsetu 1. Úroveň je 0 nebo 1. RX neobsahuje data.

```text
EIO13 LOW     TX AA AA 04 83 01 0D 00 6F
EIO13 HIGH    TX AA AA 04 83 01 0D 01 6E
              RX AA AA 02 83 01 7C
```

Poslední datový bajt příkazu 83 volí LOW/HIGH. Poslední datový bajt příkazu 82 vybírá funkci pinu. Jde o odlišná pole v odlišných příkazech. Zápis HIGH automaticky nekonfiguruje DO a ACK nezávisle nepotvrzuje napětí na svorce.

### 12.3 Čtení analogového vstupu — 86/00

TX obsahuje jednobajtovou adresu pinu uint8_t; RX obsahuje tři bajty:

| Offset PARAMS | Offset rámce | Pole |
| ---: | ---: | --- |
| 0 | 5 | Vrácená adresa pinu |
| 1 | 6 | Dolní bajt ADC (LSB) |
| 2 | 7 | Horní bajt ADC (MSB) |

```text
TX EIO15: AA AA 03 86 00 0F 6B
RX 11:    AA AA 05 86 00 0F 0B 00 60
RX 4095:  AA AA 05 86 00 0F FF 0F 5D
```

```c
uint16_t raw = (uint16_t)(response[1] |
                          ((uint16_t)response[2] << 8));
```

Pro FF 0F vychází 255 + 15 × 256 = 4095. Přenášené celé číslo má šířku 16 bitů, přípustný rozsah je však 0–4095 (12bitový kód). Vrácená adresa musí odpovídat požadavku. Chybná adresa nebo hodnota nad 4095 vyvolá EPROTO a zneplatní komunikaci; výstupní parametr volajícího není přepsán neplatnou hodnotou.

Následující příklad má správný kontrolní součet rámce, ale hodnotu ADC mimo rozsah (4096), a musí být odmítnut:

```text
RX AA AA 05 86 00 0F 00 10 5B
```

Výstupem ADC je surový číselný údaj, nikoli kalibrovaná hodnota napětí. Fyzické vstupní napětí, elektrické limity pinu a referenční vlastnosti je třeba ověřit nezávisle.

### 12.4 Experimentálně zjištěný rozpor v publikované dokumentaci (30. prosince 2026)

Během vývoje vracel test digitálního výstupu syntakticky platné ACK pro HIGH i LOW, ale EIO13 zůstával na 0 V. Ani dřívější referenční program nedokázal změnit změřené napětí na výstupu. Příčinu se podařilo dohledat v multiplexované funkci pinu a rozporu mezi verzemi dokumentace výrobce, se kterými jsme při vývoji pracovali.

| Režim | Dobot Communication Protocol V1.1.5, podle dokumentace použité v projektu | API Description V1.2.3 / mapování Netivexu |
| --- | ---: | ---: |
| DUMMY | 0 | 0 |
| DO | **2** | **1** |
| PWM | **1** | **2** |
| DI | 3 | 3 |
| ADC | 4 | 4 |

Při původním porovnání dokumentů byly nalezeny vzájemně zaměněné hodnoty DO a PWM. Rozbor USB komunikace v projektovém záznamu identifikoval následující rámce (zaznamenané ze souboru `ADC(1).pcapng`; čísla paketů odkazují na původní záznam):

| Paket | Operace | Pozorovaný TX |
| ---: | --- | --- |
| 251 | Nastavení EIO15 jako ADC | `AA AA 04 82 01 0F 04 6A` |
| 263 | Nastavení EIO14 jako DO | `AA AA 04 82 01 0E 01 6E` |
| 271 | Nastavení EIO14 na HIGH | `AA AA 04 83 01 0E 01 6D` |

Rozhodujícím polem druhého řádku je MODE = 01, nikoli 02. Původní mapování mohlo vytvořit strukturálně platný paket `AA AA 04 82 01 0E 02 6D`, ale zvolit nesprávný režim. Kontrolní součet ani ACK samy o sobě tuto sémantickou chybu nedokážou zjistit.

Netivex používá DO=1, PWM=2. Po opravě bylo samostatným měřením zjištěno přibližně 5,0 V na EIO13 a 3,3 V na EIO14 při HIGH. Dne 31. prosince přinesla zkouška ve smyčce z EIO14 přes předem ověřený odporový dělič na EIO15 v jazyce C vzorky ADC přibližně 6 při LOW a 2032 při HIGH; naměřené napětí analogového uzlu bylo přibližně 1,6 V. Následná zkouška smyčky v Pythonu zopakovala rozdíl mezi nízkou a vysokou úrovní.

Tato pozorování ověřují mapování DO a testovanou konfiguraci ADC na projektovém robotu. Neprokazují nezávisle chování PWM, elektrické parametry všech pinů ani kompatibilitu se všemi verzemi firmwaru. Názvy verzí dokumentace i čísla paketů jsou převzaty ze zaznamenaných vývojových poznámek; zde neproběhlo nové ověření původních dokumentů výrobce nebo surového záznamu.

Případ ukazuje tři nezávislé úrovně ověřování: správnou strukturu rámce, správný význam příkazu a fyzické měření. Při ověřování elektrického výstupu jsou důležité všechny tři.

## 13. Testování a reprodukovatelnost

| Testovací sada | Zaměření |
| --- | --- |
| `protocol` | Známé vektory rámců a kontrolních součtů, odmítnutí chybných rámců. |
| `serialization` | Známé LE bajtové vzory a převody čísel. |
| `transport` | Přenos proudu bajtů a chování při časovém limitu. |
| `transaction` | Přesné rámce TX/RX, přiřazení odpovědi a odmítnutí chyb. |
| `alarms`, `ptp`, `suction`, `io`, `queue_control` | Obsah dat a validace jednotlivých příkazů. |
| `queue_wait`, `communication`, `motion` | Průběh fronty, zpracování selhání a složené posloupnosti. |
| Integrační testy Pythonu | Volání nativní knihovny přes ctypes, simulovaný linuxový PTY, chování protokolu a API. |

Podle záznamu z 31. prosince prošlo na Linuxu x86-64 všech 12/12 testovacích sad C a 10/10 integračních testů Pythonu. Hardwarové experimenty projektu navíc zahrnují skutečné operace HOME/PTP, zpracování alarmu, přísavku a I/O. Nejsou důkazem funkčnosti všech kombinací firmwaru nebo mechanické bezpečnosti. Ověření ARM64 zůstává samostatným milníkem.

Podklady k implementaci a původu údajů: `include/netivex.h`; výše uvedené cesty ke zdrojům a testům; historické projektové dokumenty *Netivex-lib_Atlas_prikazu_a_komunikacnich_ramcu.pdf* (29. prosince), *Netivex-lib_01_Vyvoj_knihovny_studijni_skripta.pdf*, *Netivex-lib_02_Transport_transakce_a_API_studijni_skripta.pdf*, *Netivex-lib_04_PTP_IO_Pick_and_Place_studijni_skripta.pdf* (30. prosince; zejména str. 16–22) a uživatelem poskytnuté terminálové výpisy z 31. prosince. Aktualizované formáty příkazů nahrazují údaje o stavu implementace ve starším atlasu.

## 14. Úplné hexadecimální referenční vektory

Každá následující dvojice představuje celý požadavek a očekávanou strukturálně platnou odpověď. Hodnoty měnící se podle stavu zařízení (poloha, maska alarmů, indexy, parametry a ADC) jsou ilustrační vzorky, není-li výše uvedeno jinak. U každého rámce jsou nezávisle vypočteny LEN a kontrolní součet. Pohybové a výstupní příklady neposílejte fyzickému robotu pouze na základě správného bajtového kódování.
### 0A/00 — GetPose

Modelová poloha X/Y/Z/R/J1–J4 = 1…8.

```text
TX  AA AA 02 0A 00 F6
RX  AA AA 22 0A 00 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 00 00 A0 40 00 00 C0 40 00 00 E0 40 00 00 00 41 76
```

### 14/00 — GetAlarms

Model: aktivní pouze alarm 18.

```text
TX  AA AA 02 14 00 EC
RX  AA AA 12 14 00 00 00 04 00 00 00 00 00 00 00 00 00 00 00 00 00 E8
```

### 14/01 — ClearAlarms

```text
TX  AA AA 02 14 01 EB
RX  AA AA 02 14 01 EB
```

### F0/01 — QueueStart

```text
TX  AA AA 02 F0 01 0F
RX  AA AA 02 F0 01 0F
```

### F1/01 — QueueStop

```text
TX  AA AA 02 F1 01 0E
RX  AA AA 02 F1 01 0E
```

### F2/01 — QueueForceStop

```text
TX  AA AA 02 F2 01 0D
RX  AA AA 02 F2 01 0D
```

### F5/01 — QueueClear

```text
TX  AA AA 02 F5 01 0A
RX  AA AA 02 F5 01 0A
```

### F6/00 — QueueGetIndex

Aktuální index = 1.

```text
TX  AA AA 02 F6 00 0A
RX  AA AA 0A F6 00 01 00 00 00 00 00 00 00 09
```

### 1F/03 — HOME

Čtyři nulové bajty požadavku; přidělený index = 2.

```text
TX  AA AA 06 1F 03 00 00 00 00 DE
RX  AA AA 0A 1F 03 02 00 00 00 00 00 00 00 DC
```

### 50/00 — PTP Joint GET

Modelové hodnoty 1…8.

```text
TX  AA AA 02 50 00 B0
RX  AA AA 22 50 00 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 00 00 A0 40 00 00 C0 40 00 00 E0 40 00 00 00 41 30
```

### 50/01 — PTP Joint SET

Modelové hodnoty 1…8.

```text
TX  AA AA 22 50 01 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 00 00 A0 40 00 00 C0 40 00 00 E0 40 00 00 00 41 2F
RX  AA AA 02 50 01 AF
```

### 51/00 — PTP Coordinate GET

Modelové hodnoty 1…4.

```text
TX  AA AA 02 51 00 AF
RX  AA AA 12 51 00 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 70
```

### 51/01 — PTP Coordinate SET

Modelové hodnoty 1…4.

```text
TX  AA AA 12 51 01 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 6F
RX  AA AA 02 51 01 AE
```

### 52/00 — PTP Jump GET

Modelová výška skoku 20 mm, limit Z 100 mm.

```text
TX  AA AA 02 52 00 AE
RX  AA AA 0A 52 00 00 00 A0 41 00 00 C8 42 C3
```

### 52/01 — PTP Jump SET

Modelová výška skoku 20 mm, limit Z 100 mm.

```text
TX  AA AA 0A 52 01 00 00 A0 41 00 00 C8 42 C2
RX  AA AA 02 52 01 AD
```

### 53/00 — PTP Common GET

Rychlost 30 %, zrychlení 20 %.

```text
TX  AA AA 02 53 00 AD
RX  AA AA 0A 53 00 00 00 F0 41 00 00 A0 41 9B
```

### 53/01 — PTP Common SET

Rychlost 30 %, zrychlení 20 %.

```text
TX  AA AA 0A 53 01 00 00 F0 41 00 00 A0 41 9A
RX  AA AA 02 53 01 AC
```

### 54/03 — JUMP

MODE = 00; testovací hodnoty 1, 2, 3, 4; přidělený index 42.

```text
TX  AA AA 13 54 03 00 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 6A
RX  AA AA 0A 54 03 2A 00 00 00 00 00 00 00 7F
```

### 54/03 — MOVJ

MODE = 01; testovací hodnoty 1, 2, 3, 4; přidělený index 42.

```text
TX  AA AA 13 54 03 01 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 69
RX  AA AA 0A 54 03 2A 00 00 00 00 00 00 00 7F
```

### 54/03 — MOVL

MODE = 02; testovací hodnoty 1, 2, 3, 4; přidělený index 42.

```text
TX  AA AA 13 54 03 02 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 68
RX  AA AA 0A 54 03 2A 00 00 00 00 00 00 00 7F
```

### 54/03 — MOVL relative

MODE = 07; testovací hodnoty 1, 2, 3, 4; přidělený index 42.

```text
TX  AA AA 13 54 03 07 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 63
RX  AA AA 0A 54 03 2A 00 00 00 00 00 00 00 7F
```

### 3E/00 — Suction GET

Oba příznaky = 1.

```text
TX  AA AA 02 3E 00 C2
RX  AA AA 04 3E 00 01 01 C0
```

### 3E/01 — Suction SET

ON; varianty OFF a DISABLE jsou uvedeny níže.

```text
TX  AA AA 04 3E 01 01 01 BF
RX  AA AA 02 3E 01 C1
```

### 82/01 — I/O multiplex SET

EIO13 → DO; varianta EIO15 → ADC je uvedena níže.

```text
TX  AA AA 04 82 01 0D 01 6F
RX  AA AA 02 82 01 7D
```

### 83/01 — Digital output SET

EIO13 HIGH; varianta LOW je uvedena níže.

```text
TX  AA AA 04 83 01 0D 01 6E
RX  AA AA 02 83 01 7C
```

### 86/00 — Analog input GET

EIO15, surová hodnota 4095.

```text
TX  AA AA 03 86 00 0F 6B
RX  AA AA 05 86 00 0F FF 0F 5D
```
