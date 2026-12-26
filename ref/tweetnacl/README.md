# TweetNaCl

Public domain. Used by the phone view (`application/phonecrypto.cpp`, `application/phonepage.cpp`) to encrypt what a
phone gets over the LAN with XSalsa20-Poly1305 (`crypto_secretbox`). Kept as downloaded.

| file | from | sha256 |
|---|---|---|
| `tweetnacl.c` | https://tweetnacl.cr.yp.to/20140427/tweetnacl.c | `02e65bc3013ff2168983365e55906bc783c4c7e0a60d8100f17bb303a17175c4` |
| `tweetnacl.h` | https://tweetnacl.cr.yp.to/20140427/tweetnacl.h | `43f29ad721d9927b747b0100ab4160c119e7bb180c7c98a66e4bf79d31244287` |
| `nacl-fast.min.js` | https://github.com/dchest/tweetnacl-js at `e6141a20553498697e9e7d92fbc4517994caff52` | `3ec535c004aeeb225785d8e93fb33bf99f52e399bd7dfc01969b5629baea5131` |

`nacl-fast.min.js` is written into the page at configure time (`naclscript.h` in the build folder).
