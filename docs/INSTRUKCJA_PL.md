# NODO — instrukcja obsługi

Sterownik przekaźników sterowany magistralą CAN · Erko-Electronics
Firmware open source (GPL-3.0): https://github.com/erkoelectronics/NODO
Kontakt: office@erkoelectronics.com

---

## Spis treści

1. [Czym jest NODO](#1-czym-jest-nodo)
2. [Bezpieczeństwo — przeczytaj przed montażem](#2-bezpieczeństwo--przeczytaj-przed-montażem)
3. [Dane techniczne](#3-dane-techniczne)
4. [Podłączenie](#4-podłączenie)
5. [Obsługa: przyciski, ekran, dioda](#5-obsługa-przyciski-ekran-dioda)
6. [Pierwsze uruchomienie](#6-pierwsze-uruchomienie)
7. [Nauka przycisku](#7-nauka-przycisku)
8. [Wyzwalacze i warunki](#8-wyzwalacze-i-warunki)
9. [Tryby pracy](#9-tryby-pracy)
10. [Antykradzież: blokada rozruchu i alarm paliwa](#10-antykradzież-blokada-rozruchu-i-alarm-paliwa)
11. [Live data i paliwo](#11-live-data-i-paliwo)
12. [Adapter USB-CAN (SLCAN)](#12-adapter-usb-can-slcan)
13. [Polecenia na porcie szeregowym](#13-polecenia-na-porcie-szeregowym)
14. [Mapa menu](#14-mapa-menu)
15. [Rozwiązywanie problemów](#15-rozwiązywanie-problemów)
16. [Kompilacja i wgrywanie firmware](#16-kompilacja-i-wgrywanie-firmware)
17. [Licencja](#17-licencja)

---

## 1. Czym jest NODO

NODO podłącza się dwoma przewodami do magistrali CAN pojazdu lub maszyny. Odbiera ramki, uczy się ramki wybranego przycisku i na jej podstawie steruje dwoma przekaźnikami.

Przykłady zastosowań:

- **klapa wydechu** otwierana przyciskiem na kierownicy albo tylko w trybie Sport,
- **oświetlenie dodatkowe** włączane fabrycznym przełącznikiem,
- **blokada rozruchu** maszyny (np. koparki) zdejmowana ukrytą sekwencją kliknięć,
- **zapis poziomu paliwa** i alarm, gdy paliwo ubywa.

Konfiguracja odbywa się na urządzeniu (ekran OLED i 3 przyciski). Komputer jest potrzebny tylko do opcji zaawansowanych (Live data, eksport logów, adapter USB-CAN).

## 2. Bezpieczeństwo — przeczytaj przed montażem

- Montaż wykonuj przy odłączonym akumulatorze lub wyłączonym zapłonie, z bezpiecznikiem na przewodzie zasilania.
- **Nie używaj NODO do sterowania układami odpowiedzialnymi za bezpieczeństwo**: hamulcami, układem kierowniczym, poduszkami powietrznymi, zasilaniem sterownika silnika czy pompy paliwa.
- Przekaźnik blokady rozruchu podłączaj **wyłącznie w obwód sygnału rozrusznika** (żądanie rozruchu). Wtedy zablokowanie w czasie jazdy nie zgasi silnika.
- Domyślnie NODO pracuje **w trybie tylko-nasłuch**: niczego nie nadaje na magistralę i nie potwierdza ramek. Włączenie ACK (Ustawienia > CAN) zmienia to — rób to świadomie.
- Nie dodawaj terminatora 120 Ω — NODO wpinasz w istniejącą magistralę, która ma już swoje terminatory.
- Zmiany w układzie wydechowym i oświetleniu muszą być zgodne z przepisami obowiązującymi w Twoim kraju.
- Oprogramowanie jest dostarczane **bez żadnej gwarancji** (patrz licencja GPL-3.0). Montaż i użytkowanie na własną odpowiedzialność.

## 3. Dane techniczne

| Parametr | Wartość |
|---|---|
| Procesor | ESP32-S3 |
| Kontroler CAN | MCP2518FD (zegar 40 MHz), CAN 2.0A/2.0B — ID 11- i 29-bitowe |
| Transceiver | TJA1462 (High-Speed CAN) |
| Prędkości magistrali | 100k, 125k, 250k, 500k, 1M — wybór ręczny lub autodetekcja |
| Wyjścia | 2 przekaźniki · [__ A / __ V] |
| Interfejs | OLED 128×64, 3 przyciski, dioda RGB, menu PL / EN |
| Łączność | USB (konsola i adapter SLCAN), QWIIC (I2C, 3,3 V) |
| Zasilanie | [__ V] |

> NODO obsługuje **High-Speed CAN**. Wolna magistrala odporna na błędy (np. K-CAN 100k w starszych BMW), FlexRay i MOST to inne standardy — NODO ich nie odczyta.

## 4. Podłączenie

| Przewód NODO | Podłącz do |
|---|---|
| CAN-H | CAN-H magistrali |
| CAN-L | CAN-L magistrali |
| +12 V | zasilanie przez bezpiecznik (stałe lub po zapłonie — patrz niżej) |
| GND | masa pojazdu |
| Przekaźnik RL1 / RL2 | odbiornik (zawór klapy, oświetlenie, linia rozrusznika…) |

**Zasilanie stałe czy po zapłonie?**

- *Po zapłonie* — NODO działa tylko przy włączonym zapłonie. Wystarcza do klapy wydechu i oświetlenia.
- *Stałe* — NODO działa cały czas (ekran można wygasić). W trybie Antykradzież oba warianty działają, bo poziom paliwa jest zapamiętywany w pamięci nieulotnej.

**Złącze QWIIC.** Standardowe 4-pinowe gniazdo JST-SH (zgodne z SparkFun Qwiic / Adafruit STEMMA QT) do zewnętrznych modułów I2C. To osobna magistrala I2C (SCL = IO2, SDA = IO3, 3,3 V, 100 kHz), niezależna od wyświetlacza. Podłączaj tylko moduły 3,3 V. Polecenie `i2c` na porcie szeregowym wypisuje adresy podłączonych modułów.

**Gdzie się wpiąć?** Najlepiej w magistralę, na której pojawia się ramka przycisku, możliwie blisko miejsca montażu odbiornika. Przykład sprawdzony w praktyce: **BMW F06** — magistrala K-CAN2 (500 kbit/s) przy module TCB w bagażniku, para skręcona żółto-czerwona (CAN-H) i żółto-brązowa (CAN-L).

## 5. Obsługa: przyciski, ekran, dioda

| Przycisk | Działanie |
|---|---|
| Prawy | kursor w górę |
| Lewy | kursor w dół |
| OK | wybór / zmiana wartości |
| Lewy + Prawy razem | powrót / anuluj |
| OK przytrzymany 3 s | uczenie wybranego bajtu (w monitorze ramek) |

Po starcie przez 2 s widać logo, potem menu główne. Wygaszacz (Ustawienia > Ekran) gasi ekran i diodę po minucie bezczynności — CAN i przekaźniki pracują dalej. Pierwsze naciśnięcie tylko budzi ekran.

**Dioda RGB**

| Kolor | Znaczenie |
|---|---|
| zielony | tryb Aktywny |
| niebieski | tryb Nasłuch |
| krótki czerwony błysk co 2 s | Antykradzież — zablokowany |
| turkusowy | Antykradzież — odblokowany |
| szybko migający czerwony | alarm paliwa (czeka na potwierdzenie) |
| migający żółty | błąd magistrali CAN |
| biały | podczas nauki: „wciśnij i trzymaj” |

## 6. Pierwsze uruchomienie

1. Podłącz NODO i włącz zapłon.
2. Wejdź w **Ustawienia > CAN > Auto-wykrywanie**. NODO sprawdzi po kolei prędkości (tylko nasłuch) i wybierze tę, na której odbiera najwięcej poprawnych ramek. Wynik jest zapamiętywany.
3. Sprawdź w **Logi > Uczenie**, czy rośnie licznik RX i liczba ID. Stan „OK” oznacza, że magistrala pracuje.
4. Język zmienisz w **Ustawienia > Jezyk / Language**.

## 7. Nauka przycisku

### Sposób 1 — prowadzony (zalecany)

**Wyjścia > Szukaj przycisku**

1. **Nauka tła (10 s)** — niczego nie dotykaj. NODO poznaje normalny ruch na magistrali (liczniki, zegary), żeby ich nie pomylić z przyciskiem.
2. **3 próby** — ekran na zmianę pokazuje **WCIŚNIJ i trzymaj** (dioda biała) oraz **PUŚĆ**. Czasy są losowe; reaguj na polecenia na bieżąco.
3. Po trzech próbach NODO pokazuje znalezioną ramkę i podgląd na żywo: *Teraz: WCIŚNIĘTY / puszczony*. Sprawdź, czy reaguje na Twój przycisk, i wybierz **Zapisz -> RL1**, **RL2** albo **Kod** (kod antykradzieżowy).

Jeśli pojawi się „Nie znaleziono”, powtórz i trzymaj przycisk przez cały czas polecenia WCIŚNIJ.

### Sposób 2 — ręczny (dla zaawansowanych)

**Logi > Uczenie** → OK = lista ID → wybierz ID → monitor bajtów (wartość hex i bity). Ustaw kursor na bajcie, który się zmienia, **przytrzymaj OK 3 s**, puść i wywołaj zdarzenie w pojeździe. Pierwsza zmiana tego bajtu zostaje zapisana — przypisz ją do RL1, RL2 lub kodu.

## 8. Wyzwalacze i warunki

**Wyjścia > Wyzwalacz RL1 / RL2** (dostępne po nauczeniu ramki)

| Opcja | Wartości |
|---|---|
| Tryb | **ZBOCZE +** (przycisk wciśnięty), **ZBOCZE −** (puszczony), **STAN** (przekaźnik załączony tak długo, jak trwa stan), **2x KLIK** (dwa wciśnięcia w ciągu 3 s), **WYŁ** |
| Akcja | WŁĄCZ, WYŁĄCZ, PRZEŁĄCZ, IMPULS (w trybie STAN nie dotyczy) |
| Impuls | 100, 250, 500, 1000, 2000, 5000 ms |
| Warunek | dodatkowy warunek, np. „tylko w trybie Sport” |
| Usuń | kasuje wyzwalacz |

**Warunek** uczysz z menu wyzwalacza: *Warunek > Naucz warunek*. Nauka przebiega jak dla przycisku, ale zamiast WCIŚNIJ/PUŚĆ ekran pokazuje **WŁĄCZ / WYŁĄCZ** stan (np. tryb Sport) i okna są dłuższe.

- **Warunek: WL / WYŁ** — szybkie wyłączenie warunku bez kasowania.
- **Odwróć: TAK** — wyzwalacz działa tylko, gdy warunek *nie* jest spełniony.
- Gdy ramka warunku zniknie na 3 s, warunek uznaje się za niespełniony (bezpiecznie).

Przykład: klapa wydechu — tryb STAN na ramce trybu jazdy (otwarta tylko w Sport) albo ZBOCZE + / PRZEŁĄCZ na przycisku kierownicy z warunkiem „Sport”.

## 9. Tryby pracy

**Tryb pracy** w menu głównym:

| Tryb | Działanie |
|---|---|
| Aktywny | wyzwalacze sterują przekaźnikami |
| Nasłuch | tylko podgląd i nauka; przekaźniki wyłącznie ręcznie (Wyjścia) |
| Antykradzież | blokada rozruchu + alarm paliwa; drugi przekaźnik działa jak w trybie Aktywny |

Całkowite wyłączenie CAN: **Ustawienia > CAN > CAN: WYŁĄCZONY**.

## 10. Antykradzież: blokada rozruchu i alarm paliwa

### Konfiguracja (menu **Antykradzież**)

1. **Kod: naucz** — naucz przycisk, którym będziesz odblokowywać (np. rzadko używany przełącznik w kabinie).
2. **Kliknięć** — ile razy trzeba nacisnąć przycisk (1–5, domyślnie 2). Liczy się dokładna liczba: przerwa 1,5 s kończy wpisywanie, za dużo lub za mało = blokada zostaje.
3. **Przekaźnik** — RL1 lub RL2 jako przekaźnik blokady.
4. **Styk**:
   - **NO** (zalecany) — przekaźnik załączony = rozruch dozwolony. Na postoju przekaźnik nie pobiera prądu; odłączenie NODO również uniemożliwia rozruch.
   - **NC** — przekaźnik załączony = blokada.
5. **Alarm paliwa** — próg spadku (WYŁ, 5, 10, 15, 20, 30, 50) w jednostkach źródła paliwa (rozdz. 11).
6. **Włącz tryb**.

Trybu nie da się włączyć bez nauczonego kodu.

### Działanie

- Po włączeniu zasilania NODO jest **zawsze zablokowany**.
- Poprawny kod → **odblokowany** (dioda turkusowa, w menu „[ODBLOKOWANY]”).
- **30 s ciszy na CAN** (zapłon wyłączony, magistrala śpi) → ponowna **blokada**.
- W menu: *Odblokuj* / *Zablokuj teraz* (np. serwis).
- Przekaźnika blokady nie da się przełączyć ręcznie w menu Wyjścia (widnieje jako „BLOKADA”).

### Alarm paliwa

- **Po postoju**: NODO zapamiętuje ostatni poziom paliwa (także po odłączeniu zasilania). Po włączeniu zapłonu odczekuje 10 s, aż wskazanie się ustali, i porównuje. Spadek ≥ próg → alarm „w czasie postoju”.
- **W czasie pracy**: spadek ≥ próg w ciągu 10 minut → alarm.
- Alarm: ekran budzi się z komunikatem (*OK = potwierdź*), dioda szybko miga na czerwono, zdarzenie trafia do pliku `alarms.csv` (eksport — rozdz. 11).

> Gdy zapłon jest wyłączony, magistrala zwykle nie nadaje — kradzieży w trakcie nie widać na bieżąco, ale zostanie wykryta przy następnym włączeniu zapłonu.

## 11. Live data i paliwo

### Live data

Do 6 parametrów wyliczanych z ramek CAN, wyświetlanych w **Logi > Live data**. Definiujesz je przez port szeregowy:

```
sig <1-6> <nazwa> <id hex> <bajt> <1|2> <le|be|les|bes> <skala> <offset> <jednostka> [miejsca po przecinku]
```

- `le` / `be` — kolejność bajtów dla wartości 2-bajtowej (Intel / Motorola), `les` / `bes` — ze znakiem.
- wartość = surowa × skala + offset.

Przykłady:

```
sig 1 RPM 0F3 4 2 le 0.25 0 rpm 0
sig 2 FUEL 3E0 1 1 le 0.5 0 % 1
sig 2 del
```

Nazwa: do 7 znaków, jednostka: do 5. Identyfikator powyżej 0x7FF jest traktowany jako 29-bitowy.

### Paliwo

**Logi > Paliwo**

- **Źródło** — który parametr Live data jest poziomem paliwa (np. `L2 FUEL`). Jednostka parametru jest jednostką progu alarmu.
- **Bargraf Live** — bieżący poziom (pasek dla jednostki %).
- **Sesje** — każde włączenie zasilania to nowa sesja (do 50, najstarsze są nadpisywane). Zapis co 60 s, tylko świeże dane.
- **Eksport Serial** — wszystkie logi jako CSV na porcie USB.
- **Usuń logi**.

Format eksportu (linie z `#` to znaczniki; resztę zapiszesz wprost jako .csv):

```
#BEGIN fuel_export.csv
session,time_ms,fuel_percent
12,60000,48.6
#END fuel_export.csv rows=1
#BEGIN alarms.csv
session,time_ms,type,before,after
12,605000,stop,71.0,33.0
#END alarms.csv rows=1
```

`time_ms` to czas od włączenia zasilania (NODO nie ma zegara czasu rzeczywistego). `type`: `stop` = ubyło w czasie postoju, `live` = w czasie pracy.

## 12. Adapter USB-CAN (SLCAN)

NODO działa jako adapter USB-CAN w protokole **SLCAN (Lawicel)**, np. z programem **SavvyCAN**:

1. Podłącz NODO przez USB.
2. SavvyCAN → *Connection > Add new device* → **LAWICEL/SLCAN Serial**, wybierz port NODO.
3. Prędkość ustaw w programie albo zostaw prędkość z urządzenia.

- Otwarcie poleceniem `L` = zawsze tylko nasłuch.
- Nadawanie ramek działa tylko przy otwarciu `O` **i** włączonym ACK (Ustawienia > CAN).
- Gdy port pracuje jako adapter, komunikaty diagnostyczne są wstrzymane.

## 13. Polecenia na porcie szeregowym

Terminal szeregowy (USB), każde polecenie zakończ Enterem:

| Polecenie | Działanie |
|---|---|
| `help` | lista poleceń |
| `can` | stan magistrali (prędkość, ACK, liczniki, błędy) |
| `ver` | wersja firmware |
| `i2c` | skan magistrali QWIIC i lista adresów urządzeń |
| `export` | logi paliwa i alarmów jako CSV |
| `sigs` | lista parametrów Live data |
| `sig …` | definicja parametru (rozdz. 11) |

## 14. Mapa menu

```
MENU
├── Tryb pracy ............ Aktywny / Nasłuch / Antykradzież
├── Antykradzież .......... Włącz tryb | Odblokuj | Zablokuj teraz
│                           Kod · Kliknięć · Przekaźnik · Styk · Alarm paliwa
├── Logi
│   ├── Uczenie ........... stan CAN → lista ID → monitor bajtów (OK 3 s = ucz)
│   ├── Live data
│   └── Paliwo ............ Bargraf · Sesje · Eksport · Usuń logi · Źródło
├── Wyjścia ............... RL1 / RL2 ręcznie · Wyzwalacz RL1 / RL2 · Szukaj przycisku
└── Ustawienia ............ Bluetooth* · Ekran · CAN · Info · Reset · Język / Language
```

\* Bluetooth: na razie tylko zapamiętane ustawienie — funkcja nie jest jeszcze zaimplementowana.

## 15. Rozwiązywanie problemów

| Objaw | Co sprawdzić |
|---|---|
| RX = 0, „Brak ruchu na CAN” | zapłon włączony? CAN-H/CAN-L zamienione? Czy to High-Speed CAN (nie K-CAN 100k, FlexRay, MOST)? Uruchom auto-wykrywanie. |
| Stan „BŁĄD MAGISTR.”, dioda miga na żółto | zła prędkość lub zwarcie linii; auto-wykrywanie |
| „OK (OVF)” | zgubione ramki przy bardzo dużym ruchu; zwykle nieszkodliwe |
| Nauka: „Nie znaleziono” | trzymaj przycisk przez całe okno WCIŚNIJ i puść na PUŚĆ; może ramka przycisku jest na innej magistrali |
| Przycisk nie działa w trybie Aktywny | Tryb wyzwalacza ≠ WYŁ? Warunek spełniony („Teraz: SPEŁNIONY”)? |
| Antykradzież nie daje się włączyć | najpierw naucz kod |
| Maszyna nie odpala | tryb Antykradzież zablokowany — wpisz kod lub odblokuj w menu |

## 16. Kompilacja i wgrywanie firmware

Wymagany [PlatformIO](https://platformio.org/) (VS Code lub CLI).

```
git clone https://github.com/erkoelectronics/NODO.git
cd NODO
pio run                 # kompilacja
pio run -t upload       # wgranie przez USB
pio device monitor      # konsola, 115200
```

Biblioteki (pobierane automatycznie): Longan_CANFD, Adafruit SSD1306, Adafruit GFX, Adafruit BusIO.

Opcje kompilacji (w `src/main.cpp` lub `build_flags`):

| Stała | Znaczenie |
|---|---|
| `CAN_RATE_DEFAULT` | domyślna prędkość (indeks: 0=100k … 3=500k, 4=1M) |
| `CAN_ACK_DEFAULT` | 0 = tylko nasłuch (domyślnie), 1 = z ACK |
| `FUEL_CAN_ID`, `FUEL_BYTE`, `FUEL_SCALE` | domyślne źródło paliwa bez Live data |
| `CAN_SERIAL_DUMP` | 1 = wypisuj każdą ramkę (diagnostyka) |

Ustawienia użytkownika są w pamięci NVS i przetrwają aktualizację firmware.

## 17. Licencja

Firmware NODO jest oprogramowaniem open source na licencji **GNU GPL v3.0 lub nowszej** — możesz go używać, zmieniać i rozpowszechniać, pod warunkiem udostępnienia kodu źródłowego zmian na tej samej licencji. Pełny tekst: plik [LICENSE](../LICENSE).

Projekt sprzętu (schemat, PCB) nie jest częścią repozytorium. Gotowe urządzenia: **office@erkoelectronics.com**.

© 2026 Eryk Kozina, Erko-Electronics, Tarnowskie Góry
