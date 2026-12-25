# Timetable on a phone or a tablet

In the driver mode: menu at the top, "Mode windows" > "Phone / tablet". Opening the window starts a small http server; the
phone, in the same local network, scans the QR code and gets the timetable of the train the player sits in. No application, no
internet. The server only shows: nothing sent to it changes anything in the game.

- Port 7424, or the next free one up to 7433. `remotetimetable.port <number>` in `eu07.ini` asks for another. The window shows
  the port in use.
- The server goes on until the simulator leaves the driver ui or closes, the window closed or not.
- Only peers with private, link-local or loopback IPv4 addresses are answered. Plain http: for a home network.
- Addresses answered: `/` and `/rozklad` (the page), `/api/timetable.json`, `/events`. Everything else is 404.
- A phone browser lets no http page keep the screen on: set a longer screen timeout on the phone.

The code: `application/phoneserver.*` (server), `lanaddresses.*` (addresses), `timetablesnapshot.*` (data),
`phonepage.*` (page), `phonepanel.*` (window), `third_party/qrcodegen` (QR code).

## To check by hand

1. Opening the window gives port 7424; with 7424 taken by another program, 7425, and a line in the log.
2. Android and iPhone (Safari, also "Add to Home Screen"): the page loads, the clock runs, the station moves with the train.
3. `http://<address>:<port>/eu07.ini` answers 404.
4. After quitting the simulator the port is free at once.
5. Linux: the same, with the firewall command the window shows.

## Screens of the cab

The page has two tabs: the timetable and the screens. Each device picks its own screen among those the occupied cab has
(python and script screens with a target), and several devices can watch different ones at once. The QR code of the window
points at the tab, and the screen, chosen in the window. At most 5 images a second, only of the screens somebody watches,
as JPEG. A screen is the whole texture its script draws, which for some vehicles holds more than one display.
View only: touching the picture does nothing yet.

## Language

The window and the page are in the language of the simulator (`lang` in `eu07.ini`). Their texts are in
`lang/phone_<language>.po`, read after `lang/<language>.po`; the file has to be in the `lang` folder of the game. Without it they
show in English. `lang/phone_pl.po` is in this repository.

## Views on the phone

- Live: the station the train makes for is lit up, with a green mark while there is time and a red one past the scheduled
  arrival (or departure, once the train stands there).
- Paper: the timetable flat, black on white, nothing lit up. A timetable with a card shows the card.
