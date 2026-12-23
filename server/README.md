# MaSzyna EU07 Multiplayer Server

WebSocket multiplayer relay and admin panel for MaSzyna EU07.

## Requirements

- **Node.js 20+** (tested on Node 20 and 22)

## Installation & Tests

```bash
cd server
npm ci
npm test
```

## Configuration

| Variable | Default | Description |
| :--- | :--- | :--- |
| `ADMIN_PASS` | *(required on first start)* | Initial administrator password (min. 8 characters). |
| `ADMIN_LOGIN` | `admin` | Initial administrator login. |
| `WS_PORT` | `42400` | WebSocket server port. |
| `WS_HOST` | `127.0.0.1` | WebSocket bind address. |
| `ADMIN_PORT` | `5000` | Admin panel HTTP/HTTPS port. |
| `ADMIN_HOST` | `127.0.0.1` | Admin panel bind address. |
| `TLS_CERT` | *(unset)* | Path to PEM certificate for `wss://` and `https://`. |
| `TLS_KEY` | *(unset)* | Path to PEM private key for `wss://` and `https://`. |
| `ALLOW_INSECURE_BIND` | `0` | Set to `1` only if running without TLS behind a trusted TLS reverse proxy. |

`TLS_CERT` and `TLS_KEY` go together: with only one of them set the server refuses to start.

Players on Linux and macOS can connect to `wss://` only with a game built with the CMake option `WITH_MULTIPLAYER_OPENSSL=ON`
(off by default, so the packaged builds don't need the system's OpenSSL). On Windows the game always supports `wss://`.

## Running

```bash
ADMIN_PASS="change-me-strong-password" npm start
```
