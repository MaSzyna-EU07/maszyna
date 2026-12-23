# SP32: co trzeba zrobić w modelach

W danych gry (SVN `pctga`) nie ma SP32: nie ma modelu, kabiny ani tekstur. Ten dokument mówi, co muszą mieć modele, żeby
działały z plikami `docs/sp32_v1/sp32.fiz` i `docs/sp32_v1/sp32.mmd`. Wszystkie nazwy wpisów i submodeli poniżej są tymi,
które czyta kod gry (`vehicle/dynamic/mmd.cpp`, `vehicle/dynamic/lifecycle.cpp`, `vehicle/cab/setup.cpp`).

Źródło wymiarów i wyposażenia: „Obsługa i utrzymanie lokomotywy spalinowej serii SP32", tom 1A (strony podane w nawiasach).

## Pliki

Katalog w danych: `dynamic/pkp/sp32_v1/`.

| Plik | Co to jest |
| --- | --- |
| `sp32.fiz` | fizyka, gotowa (`docs/sp32_v1/sp32.fiz`) |
| `sp32.mmd` | multimedia, gotowe jako wzorzec (`docs/sp32_v1/sp32.mmd`) |
| `sp32.t3d` / `.e3d` | model zewnętrzny, do zrobienia |
| `sp32-kabina-1.t3d` / `.e3d` | kabina widziana z pulpitu I, do zrobienia |
| `sp32-kabina-2.t3d` / `.e3d` | kabina widziana z pulpitu II, do zrobienia |
| `sp32-kabina-lowpoly.t3d` / `.e3d` | uproszczone wnętrze widoczne z zewnątrz, opcjonalne |

Nazwy plików modeli można zmienić, byle tak samo w `sp32.mmd` (`models:`, `cab1model:`, `cab2model:`, `lowpolyinterior:`).
Gdy uproszczonego wnętrza nie będzie, wiersz `lowpolyinterior:` trzeba usunąć.

## Układ i wymiary

- Oś +Z modelu to przód lokomotywy: przedział urządzeń elektrycznych. Tam stoi pulpit I. Pulpit II jest od strony
  przedziału silnika (s. 5, 124).
- Długość ze zderzakami 16,0 m, szerokość 3,1 m, wysokość 4,22 m (s. 8). Środek modelu w połowie długości, na poziomie
  główki szyny.
- Czopy skrętu wózków: Z = +4,0 m i −4,0 m. Osie: Z = +5,25, +2,75, −2,75, −5,25 m (rozstaw osi w wózku 2,5 m, s. 8).
- Koła o średnicy 1,1 m (obręcze nowe, s. 8).
- Kabina jest jedna, pośrodku. Drzwi są w ścianach czołowych kabiny, po przekątnej, po lewej stronie patrząc w kierunku
  jazdy; pulpity po prawej (s. 47).

Wymiary kabiny i miejsca maszynisty w `sp32.mmd` (`cab1definition:`, `driver1pos:` itd.) są orientacyjne. Trzeba je
przepisać z gotowego modelu.

## Model zewnętrzny: submodele, których szuka gra

| Submodel | Do czego |
| --- | --- |
| `wheel01` … `wheel04` | zestawy kołowe, obracane; od przodu (+Z) do tyłu. Pivot w osi zestawu |
| `bogie1`, `bogie2` | wózki, skręcane na łukach; pivot w czopie skrętu. Koła jako dzieci wózka |
| `buffer_left01`, `buffer_right01`, `buffer_left02`, `buffer_right02` | tarcze zderzaków, wsuwane; 01 to przód |
| `headlamp11`, `headlamp12`, `headlamp13` | reflektory przodu: górny, prawy, lewy |
| `headlamp21`, `headlamp22`, `headlamp23` | reflektory tyłu: górny, prawy, lewy |
| `endsignal12`, `endsignal13`, `endsignal22`, `endsignal23` | światła końca pociągu: prawe i lewe, przód i tył |
| `endtab1`, `endtab2` | tablice końca pociągu, opcjonalne |
| `wiper01_p1` … `wiper04_p1` | ramiona wycieraczek szyb czołowych; 01 i 02 przy pulpicie I, 03 i 04 przy pulpicie II |
| `wiper0N_p2`, `wiper0N_p3` | drugie ramię i pióro wycieraczki, opcjonalne |

Uwagi:

- Wycieraczki szyb czołowych są pneumatyczne (s. 47, 56). Pivot ramienia w osi jego obrotu; pozycja spoczynkowa to ta
  z modelu, wychylenie 70° (`Angle` w `WiperList:` pliku `.fiz`, do dopasowania).
- Wycieraczki szyb w drzwiach kabiny są ręczne (s. 47) i gra ich nie rusza: zwykła geometria.
- Liczby w `animations:` pliku `.mmd` (4 koła, 4 zderzaki, 2 wózki, 4 wycieraczki) muszą się zgadzać z modelem. Gdy
  model nie ma wycieraczek, ostatnia liczba przed `-1` to 0, a wiersz `animwiperprefix:` wypada.
- Drzwi kabiny, żaluzje chłodnic i wentylatory dachowe nie mają w tym `.mmd` animacji.

## Kabina: dwa pulpity, jedna lista wpisów

Gra czyta jedną listę przyrządów dla obu pulpitów i szuka ich nazw w modelu tej kabiny, w której siedzi maszynista.
Dlatego potrzebne są dwa pliki tego samego wnętrza:

- w `sp32-kabina-1` nazwy z tabel poniżej noszą elementy pulpitu I,
- w `sp32-kabina-2` te same nazwy noszą elementy pulpitu II.

Elementy drugiego pulpitu mogą w danym pliku zostać jako zwykła geometria pod inną nazwą. `jointcabs: true` w `.mmd`
mówi grze, że oba „caby" to jedno pomieszczenie (wspólne oświetlenie, jedna postać maszynisty).

Pivot każdego ruchomego elementu musi leżeć w jego osi obrotu. Wpis `rot` obraca submodel wokół jego własnej osi Y,
wpis `mov` przesuwa go wzdłuż jego własnej osi Z (`vehicle/Gauge.cpp`).

### Nastawniki i zawory

| Submodel | Wpis | Element | Ruch |
| --- | --- | --- | --- |
| `nastawnik_jazdy` | `jointctrl:` | nastawnik jazdy b1 | wartości od −8 do 16: 16 pozycji jazdy, 0 i 8 pozycji hamowania ED (s. 124) |
| `nastawnik_kierunku` | `dirkey:` | nastawnik kierunku b2 | −1, 0, 1: T, 0, P |
| `zawor_fv4a` | `brakectrl:` | zawór maszynisty FV4a | pozycje od −1 do 6 |
| `zawor_fd1` | `localbrake:` | zawór hamulca dodatkowego FD1 | płynnie |
| `hamulec_reczny` | `manualbrake:` | koło hamulca ręcznego | obrót |
| `przestawiacz_top` | `brakeprofile_sw:` | przestawiacz hamulca b28: T, O, P | 3 pozycje |
| `zawor_wycieraczek` | `wipers_sw:` | zawór wycieraczek | 0, wolno, szybko |

### Łączniki i przyciski

| Submodel | Wpis | Element (oznaczenie z instrukcji, s. 124–126, 135–137) |
| --- | --- | --- |
| `lacznik_b14` | `main_sw:` | łącznik rozruchu silnika: Stop, Praca, Start |
| `przycisk_b17` | `main_off_bt:` | zatrzymanie awaryjne silnika |
| `odlacznik_a3` | `battery_sw:` | odłącznik baterii, szafa NN |
| `przelacznik_b24` | `compressor_sw:` | przełącznik sprężarki, szafa NN |
| `klucz_ogrzewania` | `trainheating_sw:` | klucz ogrzewania pociągu, szafa NN |
| `podgrzewacz` | `waterheater_sw:` | włącznik podgrzewacza Vapor |
| `lacznik_b18` | `antislip_bt:` | hamowanie przeciwpoślizgowe |
| `lacznik_b27` | `sand_bt:` | piasecznica |
| `lacznik_b50` | `dimheadlights_sw:` | przyciemnianie reflektorów |
| `lacznik_b51`, `lacznik_b55` | `leftend_sw:`, `rightend_sw:` | światło pozycyjne lewe i prawe |
| `lacznik_b52`, `lacznik_b53`, `lacznik_b54` | `leftlight_sw:`, `upperlight_sw:`, `rightlight_sw:` | reflektor lewy, środkowy, prawy |
| `lacznik_b57` | `timetablelight_sw:` | oświetlenie rozkładu jazdy |
| `lacznik_b58` | `cablight_sw:` | oświetlenie kabiny |
| `przycisk_b44_470`, `przycisk_b44_660`, `przycisk_b44_buczek` | `hornlow_bt:`, `hornhigh_bt:`, `whistle_bt:` | przycisk syren, czteropozycyjny |
| `przycisk_czuwaka` | `security_reset_bt:` | przycisk czuwaka |
| `przycisk_shp` | `shp_reset_bt:` | przycisk SHP |
| `odluzniacz` | `releaser_bt:` | odluźniacz |
| `swr-wl`, `swr-kanal`, `radiostop` | `radio_sw:`, `radiochannel_sw:`, `radiostop_sw:` | radiotelefon |

Przycisk b44 jest w lokomotywie jednym elementem o czterech pozycjach (syrena 470 Hz, 660+470 Hz, 660 Hz, buczek). Gra
ma trzy osobne wpisy, więc w modelu trzeba go podzielić na trzy klikalne części albo zostawić jedną z nich nieruchomą.

### Przyrządy

Wskazówka obraca się o `wartość × skala + przesunięcie` obrotu (1,0 to pełny obrót). Skale w `.mmd` trzeba policzyć
z podziałki modelu: `skala = kąt pełnego zakresu / 360° / zakres`.

| Submodel | Wpis | Przyrząd | Zakres | Wartość z gry |
| --- | --- | --- | --- | --- |
| `amperomierz_g2` | `hvcurrent1:` | prąd I grupy silników, g2 | 0–1500 A (s. 125) | A |
| `amperomierz_g3` | `hvcurrent2:` | prąd II grupy silników, g3 | 0–1500 A | A |
| `woltomierz_g4` | `hvoltage:` | napięcie prądnicy głównej, g4 | 0–1000 V | V |
| `amperomierz_g92` | `heatingcurrent:` | prąd ogrzewania pociągu, g92 | 0–150 A | A |
| `predkosciomierz` | `tachometer:` | prędkościomierz TELOC | wg modelu | km/h |
| `manometr_cylindrow` | `brakepress:` | cylindry hamulcowe | wg modelu, do 0,6 MPa | MPa |
| `manometr_przewodu` | `pipepress:` | przewód główny | wg modelu | MPa |
| `manometr_zbiornika` | `compressor:` | zbiornik główny | wg modelu | MPa |
| `obrotomierz` | `enrot1m:` | obroty silnika | do 1500 obr/min | obr/s (750 obr/min to 12,5) |
| `temperatura_wody` | `water1temp:` | woda obiegu A | wg modelu | °C |
| `temperatura_oleju` | `oiltemp:` | olej silnika | wg modelu | °C |
| `cisnienie_oleju` | `oilpress:` | ciśnienie oleju | wg modelu | MPa |
| `woltomierz_nn` | `lvoltage:` | napięcie obwodów pomocniczych | wg modelu | V |
| `ClockHhand`, `ClockMhand` | `clock: analog` | zegar, opcjonalny | | |

Pulpit I ma prędkościomierz rejestrujący RT12, pulpit II wskazujący A28 (s. 125): różnią się tylko wyglądem.

### Lampki

Dla wpisu `i-…: nazwa` gra szuka w modelu kabiny submodeli `nazwa_on` (pokazywany, gdy lampka świeci) i `nazwa_off`
(pokazywany, gdy nie świeci; opcjonalny). W tabeli są nazwy z `.mmd`, bez końcówki.

| Nazwa w `.mmd` | Wpis | Lampka z instrukcji (s. 125–126) |
| --- | --- | --- |
| `lampka_h3` | `i-malfunction:` | h3, zadziałanie przekaźnika awarii |
| `lampka_h4` | `i-slippery:` | h4, poślizg zestawów kołowych |
| `lampka_h91` | `i-trainheating:` | h91, czynne ogrzewanie pociągu |
| `lampka_czuwak` | `i-security_aware:` | czuwak |
| `lampka_shp` | `i-security_cabsignal:` | SHP |
| `podswietlenie` | `i-instrumentlight:` | podświetlenie przyrządów |

## Czego gra dziś nie obsłuży

Te elementy są w lokomotywie, ale symulator nie ma dla nich wartości albo polecenia. W modelu zostają nieruchome.

- Amperomierz g1 prądu wzbudzenia silników przy hamowaniu ED nie ma własnego wpisu. Prąd wzbudzenia podczas hamowania
  gra podaje jako `hvcurrent:` (prąd prądnicy głównej), ale przy jeździe ten sam wpis pokazuje prąd trakcyjny prądnicy,
  więc do g1 się nie nadaje bez zmiany w grze. Amperomierze g2 i g3 (`hvcurrent1:`, `hvcurrent2:`) pokazują przy
  hamowaniu prądy oporników.
- Lampki h5 i h6 (doziemienie NN i WN), h8 (zanik wentylacji silników trakcyjnych), h9 (uszkodzenie prostowników),
  h10 (zanik wentylacji oporników hamowania), h11 i h12 (pożar).
- Łączniki b9 (ogrzewanie szyb), b37 (przyciemnianie lampek SHP i czuwaka), b46 (próba żarówek).
- Przełącznik grup silników b22 (I, I+II, II), przełącznik wentylatorów „Lato/Zima" b26, przełącznik „Jazda ciągniona"
  b35.
- Woltomierz prądnicy ogrzewczej w szafie NN ma w grze wpis `heatingvoltage:`; w `.mmd` go nie ma, bo nie stoi na
  pulpicie. Można go dopisać, gdy model szafy będzie go miał.

Dowolny z tych łączników można podpiąć pod `universal0:` … `universal9:`, wtedy da się go kliknąć, ale nic nie zrobi.

## Dźwięki

Wszystkie pliki wskazane w `sp32.mmd` są w danych gry. Są zastępcze:

- silnik, rozruch, turbosprężarka, pompy: z SU45/SU46 (silnik o 1500 obr/min, jak M 820 SR);
- silniki trakcyjne: z ST44; sprężarka 2A320, nastawnik i zawory: z ST43;
- syreny: z SU45, buczek z SM42.

Do nagrania dla SP32, w tej kolejności ważności: silnik na biegu jałowym (750 obr/min) i na kilku prędkościach do
1500 obr/min, rozruch i zatrzymanie, syreny 470 i 660 Hz, wentylatory silników trakcyjnych, nastawnik.

## Sprawdzenie

- `sp32.fiz` czyta parser gry, a testy jednostkowe (`tests/unit/test_sp32.cpp`) sprawdzają nim jazdę, hamowanie,
  ogrzewanie pociągu, chłodzenie i rozruch.
- `sp32.mmd` sprawdzono tylko skryptem: każdy wpis jest znany kodowi gry i każdy plik dźwięku jest w danych gry.
  W grze go nie uruchomiono, bo nie ma modeli.
