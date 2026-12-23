# MaSzyna EU07 multiplayer server

The program that players connect to when they drive on one scenery together, with a web panel for its administrator. It runs on
Windows, Linux and macOS, and doesn't need the game or its data on the same computer.

- [Quick start](#quick-start): a server for yourself in ten minutes
- [Letting other players in](#letting-other-players-in): certificate, ports, firewall
- [Joining from the game](#joining-from-the-game)
- [Settings](#settings)
- [Keeping it running](#keeping-it-running), [updating](#updating), [backup](#backup)
- [When something doesn't work](#when-something-doesnt-work)
- [For developers](#for-developers)

## Quick start

1. **Install Node.js**, the LTS version from <https://nodejs.org> (22.9 or newer). The packages of some Linux distributions are
   older; `node --version` tells which one you have.
2. **Get the server**: the `server` folder of this repository. On GitHub: *Code*, *Download ZIP*, then unpack it.
3. **Open a terminal in the `server` folder.** On Windows open the folder in the Explorer, type `cmd` in its address bar and press
   Enter. (In PowerShell `npm` may be blocked; the Command Prompt has no such problem.)
4. **Install the one library it uses:**

   ```
   npm ci --ignore-scripts
   ```

5. **Make the file with the settings.** Windows:

   ```
   copy server.env.example server.env
   notepad server.env
   ```

   Linux and macOS:

   ```
   cp server.env.example server.env
   chmod 600 server.env
   nano server.env
   ```

   Write a long password of your own after `ADMIN_PASS=` (at least 12 characters) and save the file.
6. **Start it:**

   ```
   npm start
   ```

   It says `[ws] WebSocket multiplayer server listening on ws://127.0.0.1:42400` and
   `[admin] Admin panel listening on http://127.0.0.1:5000`. `Ctrl+C` stops it.
7. **Open the panel** at <http://127.0.0.1:5000>, log in as `admin` with your password and make an account for each player
   (*Utwórz nowe konto gracza*). Players can't register themselves. A player's password has at least 8 characters, an
   administrator's at least 12.
8. **Remove the `ADMIN_PASS=` line** from `server.env`: it was needed only to make the first administrator.

Now the game on the same computer can join: `eu07 -s <scenery>.scn --host 127.0.0.1 --login <login>`.

## Letting other players in

Until you change it, the server can be reached from its own computer only. It refuses to listen to others without encryption, as
the passwords would go through the network readable. Choose one of these ways.

### With a domain name: Caddy gets the certificate (recommended)

You need a domain name (such as `mp.example.org`) that points to the address of your server. [Caddy](https://caddyserver.com) is a
free program that stands in front of the server, and gets and renews a certificate by itself.

1. Leave `WS_HOST` as it is and add to `server.env`:

   ```
   TRUST_PROXY=1
   ```

2. Put this in a file called `Caddyfile`, with your own domain name, and start Caddy with it:

   ```
   mp.example.org {
     reverse_proxy 127.0.0.1:42400
   }
   ```

3. Let the ports 80 and 443 in (see [below](#ports-and-the-firewall)). The port 42400 stays closed.

Players connect to `wss://mp.example.org:443`.

### With a certificate of your own

If you have a certificate for the name of your server, from any authority the players' systems know, put its files in the
folder `certs` and set:

```
WS_HOST=0.0.0.0
TLS_CERT=certs/fullchain.pem
TLS_KEY=certs/privkey.pem
```

`TLS_CERT` holds the certificate followed by those between it and the authority ("full chain"), `TLS_KEY` its private key without
a password, both in the PEM format. Set both or none. The files are read at the start, so restart the server after renewing
them. The panel uses the same certificate (`https://`). Let the port 42400 in. Players connect to `wss://mp.example.org`.

The game checks the certificate and doesn't accept a self-signed one.

### At home, or over a VPN, without a certificate

Only where you trust everybody on the network, or where the VPN does the encrypting (WireGuard, Tailscale and the like):

```
WS_HOST=192.168.1.20
ALLOW_INSECURE_BIND=1
```

with the address your computer has on that network. Players connect to `ws://192.168.1.20` and have to add `--insecure-ws`.
**Never do this over the Internet**: anybody on the way can read the passwords.

### Ports and the firewall

| Port | What for | Who should reach it |
| :--- | :--- | :--- |
| 42400 TCP | the game | the players; nobody but Caddy when you use it |
| 80 and 443 TCP | Caddy | everybody |
| 5000 TCP | the panel | you only: leave it on 127.0.0.1 |

- **Windows**: in PowerShell run as administrator (for Caddy with `-LocalPort 80,443`):

  ```
  New-NetFirewallRule -DisplayName "MaSzyna multiplayer" -Direction Inbound -Protocol TCP -LocalPort 42400 -Action Allow
  ```

- **Linux** with `ufw` (for Caddy `80,443/tcp`): `sudo ufw allow 42400/tcp`
- **A computer at home** also needs the same ports forwarded to it in the settings of the router.

To use the panel from another computer, make a tunnel with SSH and open <http://127.0.0.1:5000> on yours:

```
ssh -L 5000:127.0.0.1:5000 you@mp.example.org
```

### How much of a line it takes

What one player with a train of 10 vehicles does goes to every other player: about 0.65 Mbit/s to each within 3 km, 0.2 Mbit/s
to each further away. So 6 players driving close together take about 20 Mbit/s of the server's upload, and each of them receives about
3 Mbit/s. A room holds 64 players, the server 256 in 50 rooms.

## Joining from the game

```
eu07 -s <scenery>.scn --host wss://mp.example.org:443 --login <login>
```

Everybody who starts the same scenery is in one room. The game asks for the password; it can also be read from a file
(`--pass-file <file>`) or from the variable `EU07_MP_PASS`. Without a port in the address the game takes 42400.

`wss://` works on Windows, Linux and macOS. On Linux the game needs the system's libcurl (package `libcurl4` on Debian and
Ubuntu, `libcurl` on Fedora, `curl` on Arch), which most systems have; macOS has its own. The certificate of the server has to
be one the player's system trusts (for example Let's Encrypt) and made for the name the players connect to. Others are
refused, and nothing turns that off.

## Settings

They are read at the start from `server.env`, or from the environment, which goes first.

| Setting | Without it | What it does |
| :--- | :--- | :--- |
| `ADMIN_PASS` | *(needed for the first start)* | The password of the first administrator, at least 12 characters. Read only while there is no administrator; remove it afterwards. |
| `ADMIN_LOGIN` | `admin` | The login of the first administrator. |
| `WS_HOST` | `127.0.0.1` | The address the game connects to: `127.0.0.1` lets only this computer in, `0.0.0.0` everybody who can reach it. |
| `WS_PORT` | `42400` | The port of the game. |
| `ADMIN_HOST` | `127.0.0.1` | The address of the panel. Better left as it is. |
| `ADMIN_PORT` | `5000` | The port of the panel. |
| `TLS_CERT` | *(none)* | The file with the certificate, for `wss://` and `https://`. |
| `TLS_KEY` | *(none)* | The file with its private key. |
| `ALLOW_INSECURE_BIND` | `0` | `1` lets the server listen beyond this computer without a certificate. |
| `TRUST_PROXY` | `0` | `1` behind a proxy such as Caddy: the address of a player is then the last one in `X-Forwarded-For`. Only when the ports of the server can't be reached around the proxy, or anybody can claim any address. |
| `PLAYER_COLLISIONS` | `0` | `1` makes the trains of different players collide. |

The limits (connections, messages, logins, movement of the trains) are in `src/limits.js`, with the reasons.

## Keeping it running

**Linux** with systemd, as a user of its own that can write to `data` only. With the `server` folder in `/opt/eu07-server`:

```
sudo useradd --system --shell /usr/sbin/nologin eu07mp
sudo chown -R root:eu07mp /opt/eu07-server
sudo chmod 640 /opt/eu07-server/server.env
sudo chown -R eu07mp /opt/eu07-server/data
sudo nano /etc/systemd/system/eu07-server.service
```

The file `eu07-server.service` (`command -v node` tells where your `node` is):

```ini
[Unit]
Description=MaSzyna EU07 multiplayer server
After=network-online.target
Wants=network-online.target

[Service]
User=eu07mp
WorkingDirectory=/opt/eu07-server
ExecStart=/usr/bin/node --env-file-if-exists=server.env src/index.js
Restart=on-failure
RestartSec=5
NoNewPrivileges=true
ProtectSystem=strict
ProtectHome=true
PrivateTmp=true
ReadWritePaths=/opt/eu07-server/data

[Install]
WantedBy=multi-user.target
```

```
sudo systemctl daemon-reload
sudo systemctl enable --now eu07-server
journalctl -u eu07-server -f
```

The last command shows the log.

**Windows**: leave the window with `npm start` open, or make a task in the Task Scheduler that runs at startup, whether a user is
logged on or not, without the highest privileges: program `node.exe`, arguments
`--env-file-if-exists=server.env src/index.js`, start in the `server` folder; in its settings, restart it if it fails.

## Updating

1. Stop the server and make a [backup](#backup).
2. Replace the files of the `server` folder with the new ones, but keep `data`, `server.env` and `certs`. With git: `git pull`.
3. In the `server` folder: `npm ci --ignore-scripts`
4. Start it again.

Update Node.js too, whenever its LTS version gets a new release.

## Backup

Everything worth keeping is in `data` (the accounts of the players and of the administrators), `server.env` and `certs`. Copy them
to a place others can't read: they hold keys and hashes of passwords. The files are written whole, so they can be copied while the server
runs. To go back, stop the server, put them in their places and start it.

Windows (the folder `D:\eu07-backup` is an example):

```
xcopy data D:\eu07-backup\data /E /I /Y
copy server.env D:\eu07-backup
```

Linux:

```
mkdir -p -m 700 ~/eu07-backup
cp -a data server.env ~/eu07-backup/
```

## When something doesn't work

| What it says | What to do |
| :--- | :--- |
| `No admin accounts exist. Set ADMIN_PASS` | Write the password of the first administrator in `server.env` and start it from the `server` folder. |
| `Refusing to bind outside 127.0.0.1` | See [Letting other players in](#letting-other-players-in). |
| `EADDRINUSE` | The port is taken: the server runs already, or another program has it. Choose another `WS_PORT` or `ADMIN_PORT`. |
| `bad option: --env-file-if-exists` | Node.js is too old: 22.9 or newer is needed. |
| `Damaged accounts.json` | Put back the file from the backup. The server doesn't write over a file it can't read. |
| Nobody can connect from outside | The firewall, the port in the router, `WS_HOST`; with Caddy its own log. |
| I forgot the administrator's password | Stop the server, rename `data/admins.json`, set `ADMIN_PASS` again and start it. The accounts of the players stay. |

What the server protects against, what it can't, and how to run it safely: "Security model" in
[`docs/multiplayer-architecture.md`](../docs/multiplayer-architecture.md).

## For developers

`npm test` runs the tests, in under a minute. `test/sessions.test.js` plays whole sessions of honest players (stalled lines, laptops
that sleep, shunting, 64 wagons, a school behind one address) in a simulated time; when it fails after a change of a limit, the
limit is too tight. The files in `data` are described in [`data/DATA_EXAMPLES.md`](data/DATA_EXAMPLES.md).

The load of a full room, on the loopback, isn't a part of `npm test`:

```
node test/load.js --players 64 --vehicles 10 --seconds 30 --km 60
```

These are the values it takes without any options; `--km` is the length of the line the trains are spread over (0: all in one place).
It prints the latency of the states from player to player, and the processor time and memory of the server.
On a laptop with 16 threads, Windows and Node.js 26, with the players on the same machine:

| | 64 players over 60 km | 64 players in one place |
| :--- | :--- | :--- |
| states received by all | 23,000 a second, 94 MiB/s | 74,000 a second, 292 MiB/s |
| latency: median, 95%, longest | 15, 26, 61 ms | 18, 30, 37 ms |
| processor of the server | 32% of a core | 40% of a core |
| memory of the server | 156 MiB, not growing | 131 MiB, not growing |
