# MaSzyna EU07 Multiplayer Server

WebSocket multiplayer relay and admin panel for MaSzyna EU07.

## Requirements

- **Node.js 20+** (tested on Node 20 and 22)

## Installation & Tests

```bash
cd server
npm ci --ignore-scripts
npm test
```

## Configuration

| Variable | Default | Description |
| :--- | :--- | :--- |
| `ADMIN_PASS` | *(required on first start)* | Initial administrator password (min. 12 characters). Used only while there is no administrator; unset it afterwards. |
| `ADMIN_LOGIN` | `admin` | Initial administrator login. |
| `WS_PORT` | `42400` | WebSocket server port. |
| `WS_HOST` | `127.0.0.1` | WebSocket bind address. |
| `ADMIN_PORT` | `5000` | Admin panel HTTP/HTTPS port. |
| `ADMIN_HOST` | `127.0.0.1` | Admin panel bind address. |
| `TLS_CERT` | *(unset)* | Path to PEM certificate for `wss://` and `https://`. |
| `TLS_KEY` | *(unset)* | Path to PEM private key for `wss://` and `https://`. |
| `ALLOW_INSECURE_BIND` | `0` | Set to `1` only if running without TLS behind a trusted TLS reverse proxy. |
| `TRUST_PROXY` | `0` | Set to `1` only behind a reverse proxy that adds the client's address to `X-Forwarded-For`, and with the ports of the server reachable only from it: the limits per address then count by the last entry of that header. |

`TLS_CERT` and `TLS_KEY` go together: with only one of them set the server refuses to start.

Players on Linux and macOS can connect to `wss://` only with a game built with the CMake option `WITH_MULTIPLAYER_OPENSSL=ON`
(off by default, so the packaged builds don't need the system's OpenSSL). On Windows the game always supports `wss://`.
To a `ws://` server on another machine the game connects only with `--insecure-ws`, as the password then goes over the
network readable.

## Running

```bash
ADMIN_PASS='<a long password of your own>' npm start
```

Players don't register: an administrator makes their accounts in the panel. A player's password has at least 8 characters.

The limits (connections, messages, logins, movement of the trains) are in `src/limits.js`. What the server protects against, what
it can't, and how to run it where others can reach it: "Security model" in
[`docs/multiplayer-architecture.md`](../docs/multiplayer-architecture.md).
