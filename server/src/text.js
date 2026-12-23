/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Cutting strings that came from outside to what is safe to pass on, to show and to log.

// Control characters, invisible ones (bidi overrides, zero widths) and the line separators.
const UNSAFE_CHARS = /[\p{Cc}\p{Cf}\p{Zl}\p{Zp}]/gu;

export function hasUnsafeChars(text) {
  return text.search(UNSAFE_CHARS) !== -1;
}

// The longest beginning of the text that takes at most maxBytes in UTF-8. The game counts its limits in bytes.
export function truncateUtf8(text, maxBytes) {
  if (Buffer.byteLength(text) <= maxBytes) return text;
  let bytes = 0;
  let out = '';
  for (const char of text.slice(0, maxBytes)) {
    bytes += Buffer.byteLength(char);
    if (bytes > maxBytes) break;
    out += char;
  }
  return out;
}

// '' when it isn't a string. Lone surrogates are replaced: the game's JSON parser refuses the whole message for one.
export function cleanText(value, maxBytes = 256) {
  if (typeof value !== 'string') return '';
  return truncateUtf8(value.slice(0, maxBytes).toWellFormed().replace(UNSAFE_CHARS, ''), maxBytes);
}

// One line of chat: runs of white space become one space, so that it can't be laid out to look like several lines.
export function cleanChat(value) {
  const line = String(value).slice(0, 2000).toWellFormed().replace(/\s+/g, ' ').replace(UNSAFE_CHARS, '');
  // no more than two marks on a letter: a pile of them covers the lines around
  return truncateUtf8(line.replace(/(\p{M}{2})\p{M}+/gu, '$1').trim(), 300);
}

// One line for the log, so that what came from outside can't make up lines of its own there.
export function logSafe(value, maxBytes = 200) {
  return cleanText(String(value).replace(/\s+/g, ' '), maxBytes);
}
