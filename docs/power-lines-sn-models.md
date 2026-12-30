# Energetyka SN: modele słupów 15 kV z paczki gry

W danych gry są gotowe modele słupów linii 15 kV: `models/elektryczne/slupy_sn/` (25 plików `.e3d`) z plikami
`scenery/elektryczne/slupy_sn/*.inc` i teksturami `textures/elektryczne/slupy_sn/`. Narzędzie linii energetycznych edytora
(Ctrl+Shift+F7, strona SN) ich nie zna: stawia żerdź E z katalogu `data/powerline_catalog.txt` z jednym poprzecznikiem
`SN-flat`, którego wymiary są oszacowane.

Ten dokument mówi, co jest w tych modelach, co edytor musiałby umieć, żeby z nich korzystać, i co w samej paczce trzeba
by poprawić. Niczego nie zmienia w kodzie ani w danych. Stan paczki: pliki z 28.06.2026, wydanie ze Steama.

Autor modeli i ich licencja nie są nigdzie przy plikach podane.

## Co jest w paczce

Każdy model to jedna siatka na poziom szczegółowości (`slup_lod0` … `slup_lod3`, 2 do 4 poziomów), bez osobnych submodeli
żerdzi, poprzecznika i izolatorów. Poziom gruntu jest w y = 0, część żerdzi pod ziemią jest domodelowana. Tekstury to trzy
atlasy: `slupy_sn_bet_atlas`, `slupy_sn_bet_atlas_2`, `slupy_sn_drew_atlas`.

Pliki `.inc` mają w komentarzu punkty zaczepienia przewodów (wpisy do druty.exe): trzy punkty na stronę, po jednym na
fazę. Kolumna „strony" niżej mówi, ile takich zestawów ma słup.

| Model (`slup_15kv_…`) | Żerdź, układ przewodów | Rola | Strony | Wysokość zaczepień, m | Trójkąty (lod0) |
| --- | --- | --- | --- | --- | --- |
| `bet_+_przel` | beton, trójkątny | przelotowy | 1 | 11,82–13,47 | 4 622 |
| `bet_+_nar` | beton, trójkątny | narożny, rozkraczny | 1 | 10,39–12,23 | 9 056 |
| `bet_+_odciag` | beton, trójkątny | z odciągiem | 1 | 11,46–14,14 | 3 998 |
| `bet_+_odp` | beton, trójkątny | odporowy | 2 | 10,92–12,85 | 6 442 |
| `bet_+_odl` | beton, trójkątny | z odłącznikiem | 2 | 11,39–13,43 | 10 646 |
| `bet_+_odpzej` | beton, trójkątny | odporowy z zejściem do ziemi | 1 | 10,94–12,87 | 7 579 |
| `bet_+_odejscie` | beton, trójkątny | rozkraczny z odejściem | 2 (linia główna, odejście) | 11,40–14,66 | 7 066 |
| `bet_+_odpnar_90_l` | beton, trójkątny | odporowo-narożny 90°, w lewo | 2 | 10,85–14,31 | 11 894 |
| `bet_+_odpnar_90_p` | beton, trójkątny | odporowo-narożny 90°, w prawo | 2 | 10,86–14,32 | 11 894 |
| `bet_+_odpnar_90_p_+_odejscie` | beton, trójkątny | jak wyżej, z wyjściem na wprost | 3 | 10,86–14,32 | 17 016 |
| `bet_lesny` | beton, pionowy | przelotowy leśny | 1 | 11,39–13,86 | 3 562 |
| `bet_t_przel` | beton, płaski | przelotowy | 1 | 12,29 | 4 872 |
| `bet_t_nar` | beton, płaski | narożny | 1 | 12,23 | 7 638 |
| `bet_t_odp` | beton, płaski | odporowy | 2 | zob. „Usterki" | 10 772 |
| `bet_t_odl` | beton, płaski | z odłącznikiem | 2 | 10,58 | 15 280 |
| `bet_t_odpnar` | beton, płaski | odporowo-narożny | 2 | 12,21–12,27 | 12 314 |
| `bet_t_odejscie` | beton, płaski | rozkraczny z odejściem | 2 (linia główna, odejście) | 8,61–10,08 | 11 306 |
| `bet_t_trafo_stsa-20_100` | beton, płaski | stacja słupowa STSa-20/100 | 1 SN + 4 punkty 0,4 kV | 11,69 (SN), 8,34–9,09 (nN) | 18 018 |
| `drew_+_przel` | drewno, trójkątny | przelotowy | 1 | 10,31–12,81 | 3 282 |
| `drew_+_przel_mocny` | drewno, trójkątny | przelotowy mocny | 1 | 10,39–12,15 | 4 340 |
| `drew_i_przel` | drewno, pionowy | przelotowy | 1 | 10,31–13,06 | 3 172 |
| `drew_+_nar` | drewno, trójkątny | narożny, rozkraczny | 1 | 10,23–12,62 | 6 850 |
| `drew_+_odp` | drewno, trójkątny | odporowy | 1 | 10,44–13,38 | 8 572 |
| `drew_+_odp_wask` | drewno, trójkątny | odporowy wąski | 1 | 10,28–13,19 | 8 076 |
| `drew_+_odejscie` | drewno, trójkątny | rozkraczny z odejściem | 2 (linia główna, odejście) | 9,27–12,62 | 12 182 |

### Punkty zaczepienia a siatka

Punkt `a b h` z pliku `.inc` leży w układzie modelu w (−a, h, b). Tak przeliczone punkty wszystkich 25 plików porównano
z wierzchołkami `slup_lod0`: w 24 modelach każdy punkt trafia w siatkę co do centymetra, w `bet_t_odp` nie (niżej).

## Co musiałby umieć edytor

Modeli nie da się złożyć z żerdziami i osprzętem katalogu, bo żerdź, poprzecznik i izolatory to jedna siatka. Da się
je stawiać w całości, jako słup z modelu z listą punktów zaczepienia.

- **Nowy rodzaj wpisu w katalogu**: model, napięcie, rola słupa, oś linii, punkty zaczepienia każdej strony. Katalog
  leżący obok modeli (`models/<zestaw>/powerline_catalog.txt`) czyta dziś tylko wpisy `source` i `luminaire`, a wpis
  `powerpole` scenerii nie ma rodziny dla gotowego modelu.
- **Oś linii osobno dla każdego modelu.** W `bet_t_przel` linia biegnie wzdłuż osi z modelu, w `bet_t_nar` wzdłuż x.
- **Nośność.** Narzędzie sprawdza, czy słup wytrzyma naciąg przęsła, i bierze do tego siłę z katalogu. Modele jej nie
  podają, nie podają też typu ani długości żerdzi. Takie słupy szłyby z oznaczeniem `check=`, dopóki ktoś nie wskaże,
  jakim słupom z albumu odpowiadają.
- **Załom.** Słupy odporowo-narożne mają kąt 90° w siatce; innego załomu nimi nie da się zrobić.
- **Odejścia i stacja trafo** wymagają rozgałęzienia linii i przejścia z SN na nN. Wyjście 0,4 kV stacji to cztery
  osobne przewody, a linia nN narzędzia to wiązka AsXSn zaczepiona w jednym punkcie.

## Usterki w paczce

- `slup_15kv_bet_t_odp.inc`: punkty zaczepienia są takie same jak w `slup_15kv_bet_t_odl.inc` i mijają siatkę modelu
  `bet_t_odp` o 1,3 m.
- `slup_15kv_bet_+_odpnar_90_p_+_odejscie.e3d`: tekstura wpisana jako `textures/elektryczne/slupy_sn/slupy_sn_bet_atlas_2`,
  w pozostałych 24 modelach bez `textures/` na początku. Nie sprawdzono, czy gra ją wczytuje.
- Pliki `.inc` wskazują modele `.t3d`, w paczce są tylko `.e3d`.
- Wpisy do druty.exe w `…_odpnar_90_p_+_odejscie.inc` noszą nazwę pliku `…_odpnar_90_p.inc`, a w pliku stacji trafo
  nazwę z `STSa` wielkimi literami.
- Komentarz w `slup_15kv_bet_+_odciag.inc` opisuje słup narożny rozkraczny (ten sam tekst co w `bet_+_nar`).

## Czego nie sprawdzono

- Modeli nie oglądano w grze ani na renderze. Opis wynika z siatki, nazw plików i komentarzy w `.inc`.
- Wymiarów nie porównano z żadnym albumem linii SN: ani wysokości zaczepień (od 8,6 do 14,7 m nad gruntem), ani rozstawu
  faz (w układzie płaskim przelotowym skrajne fazy 2,3 m od osi).
- Nie sprawdzono, które scenerie paczki używają tych słupów.
