# Timetable on a phone or a tablet

In the driver mode: menu at the top, "Mode windows" > "Phone / tablet". Opening the window starts a small http server; the
phone, in the same local network, scans the QR code and gets the timetable of the train the player sits in. No application, no
internet. The one thing a phone sends to the game is a touch of a screen of the cab.

- Port 7424, or the next free one up to 7433. `remotetimetable.port <number>` in `eu07.ini` asks for another. The window shows
  the port in use. A number which isn't a port gives 7424, and a scenery can't set it.
- The server goes on until the simulator closes, the window closed or not. In the editor it still answers, with the last data,
  and takes no touches.
- Only peers with private, link-local or loopback IPv4 addresses are answered. Plain http: for a home network.
- Addresses answered: `/`, `/rozklad` and `/ekran` (the page), `/events` (the stream of changes), `/screen/<number>.jpg`, `/sound/<number>.wav`,
  `/api/timetable.json` (for other programs, encrypted as the rest) and `POST /touch`. Everything else is 404, without the
  token 403, with another method 405.
- "Keep screen on" (on by default, from the first touch) plays a second of silent black video in a loop: an http page has
  no other way. On an iPhone it may pause music playing on the phone.
- "Full screen": an iPhone gives the whole screen to a video only, so a monitor opens as a live video in the player
  of the phone. For the timetable, add the page to the home screen there.

The code: `application/phoneserver.*` (server), `lanaddresses.*` (addresses), `timetablesnapshot.*` and `timetablecardjson.*` (data),
`screensnapshot.*` and `screenislands.*` (screens), `phonecrypto.*` (encryption), `phonepage.*` (page), `phoneawake.h` (the
video which keeps a phone on), `phonepanel.*` (window), `ref/qrcodegen` (QR code), `ref/tweetnacl` (encryption).

## To check by hand

1. Opening the window gives port 7424; with 7424 taken by another program, 7425, and a line in the log.
2. Android and iPhone (Safari, also "Add to Home Screen"): the page loads, the clock runs, the station moves with the train.
3. `http://<address>:<port>/eu07.ini` answers 403, and 404 with the token added.
4. After quitting the simulator the port is free at once.
5. Linux: the same, with the firewall command the window shows.

## Screens of the cab

The page has two tabs: the timetable and the screens. Each device picks its own screen among those the occupied cab has
(python and script screens with a target), and several devices can watch different ones at once. The QR code of the window
points at the tab, and the screen, chosen in the window. At most 5 images a second, only of the screens somebody watches,
as JPEG. A script may draw several monitors on one texture: the meshes of the cab say which part each shows, and the
phone gets each monitor as a choice of its own. A swipe goes to the next one; a tap beside the picture, or "Full screen", shows
it alone.

A tap on the picture is a click on that place of the screen in the cab: the script gets it in `touches`, as from the mouse. The
control of the cab which lies over the image there (up to 2 cm in front of it), as the buttons of the screens of the Impuls do, is
clicked instead: pressed and let go at once, so one to be held does only what a short press does. A screen which is a control itself,
as the cover of a book, is worked the same way. Controls next to the image aren't on the phone and can't be pressed. In the
player of an iPhone ("Full screen" there) the picture is for viewing only.

The screens of a cab are drawn only while the camera is in it. With the camera outside, the page says so and takes no touches.
In a pause a touch is let go too, and its mark is red.

## The radio of the cab

At the display of a radiotelephone the page has a button "Radio sound". From its touch on, the messages of the radio and the signal
of the radio-stop play on the phone, and are silent on the computer; everything else stays there. What is heard is what the cab
would have: the radio on, its channel, its volume. The lamp of the radio and the texts of the messages stay as they were.

- The computer plays the radio again when the button is switched off, the phone shows something else, its connection is closed
  (one which went out of the network without a word: after about 20 seconds), or the phone can't play a sound.
- Every device with the button on plays, so two of them in a room are heard twice.
- A browser lets a page sound only after a touch, so the button has to be touched after every opening of the page.
- A display is known as one of a radiotelephone by the name of its script: with `koliber`, `pyrylandia` or `radiotelefon` in it.
  A display which shows the radio among other things doesn't have the button.
- A message which is a set of chunks plays on the computer only, as does the
  broadcast receiver (`fmradio`).
- The sounds are sent as wav files (`/sound/<number>.wav`), encrypted as the rest. `&radio=1` in the address of the stream
  is what makes the computer silent: who has the token can do it too.

## Who gets in

- The address of the QR code carries a token, new at every start of the server; without it the answer is 403. An old
  bookmark or home screen icon stops working after a restart: scan the code again. A page left open says so.
- At most 3 devices watch one screen, or the timetable, at once. The next one is told so and gets in when one leaves. One which
  went out of the network without a word gives its place back after about 20 seconds.
- At most 48 streams and 64 connections in all, 12 connections of one address, so that pages and images can always be fetched.
- Whoever sees the QR code gets in: don't show the window on a stream of the game.
- The data, the images and the touches are encrypted (TweetNaCl, XSalsa20-Poly1305) with a key of 32 bytes, new at every start. It
  stands after the `#` of the address of the QR code, which a browser never sends. Who listens to the network sees the
  token and the page, not the timetable or the screens. With the token they can take up the places of the devices, or
  break the stream of one again and again, but neither see nor touch anything.
- A touch carries a secret of the stream of the device and a growing number, both encrypted: one heard on the network can't be
  sent again, and only a device which watches the screen can touch it.
- It does not protect against someone who can change the traffic: the page comes over http and could be swapped for one
  which hands the key over.

## Language

The window and the page are in the language of the simulator (`lang` in `eu07.ini`). Their texts are in
`lang/phone_<language>.po`, read after `lang/<language>.po`; the file has to be in the `lang` folder of the game. Without it they
show in English. `lang/phone_pl.po` is in this repository. "Timetable", "Screen" and "(no timetable)" aren't in it: the game had them
before, in `lang/<language>.po`.

## Views on the phone

- Live: the station the train makes for is lit up, with a green mark while there is time and a red one past the scheduled
  arrival (or departure, once the train stands there).
- Paper: the timetable flat, black on white, nothing lit up. A timetable with a card shows the card.
