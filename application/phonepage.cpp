/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/phonepage.h"
#include "application/phoneawake.h"
#include "naclscript.h"

#include <nlohmann/json.hpp>

#include <string>
#include <string_view>

namespace
{

// in pieces, as Visual Studio 2022 takes literals of up to 16380 bytes
std::size_t constexpr longestLiteral{16380};
constexpr std::string_view pageHead{R"page(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<!-- added to the home screen it opens without the bars of the browser, the only full screen an iPhone has -->
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black">
<meta name="apple-mobile-web-app-title" content="MaSzyna">
<title>MaSzyna</title>
<link rel="icon" href="data:,">
<style>
:root { --paper:#fff; --ink:#111; --soft:#666; --line:#ccc; --now:#dfe3ea; --stopped:#ffd8a0; }
body.night { --paper:#16181c; --ink:#ebebe6; --soft:#9a9a95; --line:#3a3d44; --now:#2c323d; --stopped:#5a4320; }
* { box-sizing:border-box; }
body { margin:0; background:var(--paper); color:var(--ink); font:16px system-ui, sans-serif; }
header { position:sticky; top:0; background:var(--paper); border-bottom:1px solid var(--line); z-index:1;
  padding:max(6px, env(safe-area-inset-top)) 10px 6px; }
#top { display:flex; justify-content:space-between; gap:8px; align-items:baseline; }
#train { font-weight:600; }
#clock { font:600 24px ui-monospace, monospace; }
#relation, #offline { color:var(--soft); font-size:14px; }
#offline { color:#c0392b; }
nav { display:flex; flex-wrap:wrap; gap:6px; margin-top:6px; white-space:nowrap; }
button { font:14px system-ui, sans-serif; color:var(--ink); background:transparent; border:1px solid var(--line); border-radius:6px; padding:6px 10px; }
button.on { background:var(--now); }
#status { display:flex; gap:12px; align-items:center; margin-top:8px; }
#gem { width:22px; height:36px; flex:none; clip-path:polygon(50% 0, 100% 50%, 50% 100%, 0 50%); }
.good { background:linear-gradient(135deg, #8dff7a 0 50%, #1f9d2c 50%); }
.bad { background:linear-gradient(135deg, #ff8a7a 0 50%, #c0271b 50%); }
#next { font-weight:600; }
#due { font-size:14px; color:var(--soft); }
.dot { display:inline-block; width:10px; height:10px; border-radius:50%; margin-right:6px; }
[hidden] { display:none !important; }
table { width:100%; border-collapse:collapse; }
th, td { padding:6px 8px; border-bottom:1px solid var(--line); text-align:left; vertical-align:top; }
th { color:var(--soft); font-weight:400; font-size:13px; }
td.num { font-family:ui-monospace, monospace; white-space:nowrap; }
small { color:var(--soft); display:block; }
tr.now { background:var(--now); }
tr.stopped { background:var(--stopped); }
svg { display:block; width:100%; height:auto; background:#fff; margin:0 auto; max-width:900px; }
body.night svg { filter:invert(0.9) hue-rotate(180deg); }
/* as on paper: flat, black on white, ruled, nothing lit up */
body.paper { --paper:#fbfaf4; --ink:#111; --soft:#333; --line:#111; font-family:Georgia, "Times New Roman", serif; }
body.paper table { border:2px solid var(--line); }
body.paper th, body.paper td { border:1px solid var(--line); padding:3px 5px; color:var(--ink); }
body.paper th { text-align:center; font-size:12px; }
body.paper td.num { font-family:inherit; text-align:center; font-size:17px; }
body.paper small { color:var(--soft); font-weight:400; }
body.paper td.stop { font-weight:700; }
body.paper button { border-radius:0; font-family:inherit; }
/* a screen of the cab: one thin strip of choices, the rest is the picture, on black */
body.screen { --paper:#000; --ink:#ebebe6; --soft:#9a9a95; --line:#3a3d44; --now:#2c323d; }
body.screen #relation, body.screen #train { display:none; }
body.screen header { display:flex; flex-wrap:wrap; align-items:center; gap:4px 8px; padding:4px 8px; }
body.screen #top { order:2; margin-left:auto; }
body.screen #clock { font-size:18px; }
body.screen nav, body.screen #pages { margin:0; }
body.screen #screens { order:3; flex-basis:100%; }
#hint { margin:4px 0 0; font-size:13px; color:var(--soft); flex-basis:100%; order:4; }
#screens { display:flex; gap:6px; overflow-x:auto; white-space:nowrap; scrollbar-width:none; }
#screens button { flex:none; }
#screens button::first-letter { text-transform:uppercase; }
#picture { display:block; width:100%; height:calc(100vh - 92px); height:calc(100dvh - 92px); object-fit:contain; touch-action:pan-y; user-select:none; -webkit-user-select:none; -webkit-touch-callout:none; }
/* the picture alone, with a button to bring the rest back */
body.screen.solo header { display:none; }
#back { display:none; position:fixed; z-index:2; top:max(6px, env(safe-area-inset-top)); right:max(6px, env(safe-area-inset-right)); width:36px; height:36px; padding:0; border-radius:50%; background:#0008; color:#fff; opacity:.6; }
body.screen.solo #back { display:block; }
/* where the finger touched: grey on its way, green once the server took it, red when it was refused */
.touch { position:fixed; z-index:2; width:32px; height:32px; margin:-16px 0 0 -16px; border-radius:50%; border:2px solid #fff; background:#fff4; pointer-events:none; }
.touch.taken { background:#1f9d2c99; }
.touch.refused { background:#c0271b99; }
body.screen.solo #picture { position:fixed; inset:0; width:100%; height:100vh; height:100dvh; }
@media (orientation:landscape) and (max-height:600px) {
  body.screen #screens { order:1; flex-basis:auto; flex:1; min-width:0; }
  #picture { height:calc(100vh - 46px); height:calc(100dvh - 46px); }
}
</style>
</head>
<body class="night">
<header>
<div id="top"><span id="train"></span><span id="clock">--:--:--</span></div>
<div id="relation"></div>
<div id="offline" hidden></div>
<div id="status" hidden><div id="gem"></div><div><div id="next"></div><div id="due"></div></div></div>
<nav id="pages"><button id="tabTimetable"></button><button id="tabScreen"></button></nav>
<div id="screens" hidden></div>
<nav><button id="live"></button><button id="paper"></button><button id="night" class="on"></button><button id="follow" class="on"></button><button id="full"></button><button id="awake"></button><button id="radio" hidden></button></nav>
<p id="hint" hidden></p>
</header>
<main id="main"></main>
<button id="back">&#10005;</button>
)page"};

constexpr std::string_view pageScript{R"page(<script>
"use strict";
const svgSpace = "http://www.w3.org/2000/svg";
const byId = id => document.getElementById(id);
const measure = document.createElement("canvas").getContext("2d");
const cardFont = "Georgia, 'Times New Roman', serif";
let data = null, state = { station: 0, mark: "" }, rows = [], band = null, follow = true, shown = 0;
let view = "live", night = true;
let page = "timetable", screen = 0, screens = [], stream = null;
try {
  view = localStorage.getItem("view") === "paper" ? "paper" : "live";
  screen = Number(localStorage.getItem("screen")) || 0;
  page = localStorage.getItem("page") === "screen" ? "screen" : "timetable";
} catch (error) { /* private browsing */ }
// the address of the QR code of the game says what to show
if (location.pathname === "/rozklad") page = "timetable";
if (location.pathname === "/ekran") {
  page = "screen";
  const asked = Number(new URLSearchParams(location.search).get("n"));
  if (asked >= 1) screen = asked - 1;
}

function element(name, text, className) {
  const made = document.createElement(name);
  if (text !== undefined) made.textContent = text;
  if (className) made.className = className;
  return made;
}

function svg(name, attributes) {
  const made = document.createElementNS(svgSpace, name);
  for (const [key, value] of Object.entries(attributes)) made.setAttribute(key, value);
  return made;
}

// the size at which the text is as wide as the card has it
function cardText([, x, y, width, text, bold, color]) {
  measure.font = (bold ? "bold " : "") + "100px " + cardFont;
  const full = measure.measureText(text).width;
  const made = svg("text", { x, y, fill: color, "font-family": cardFont, "font-weight": bold ? "bold" : "normal",
                             "font-size": full > 0 ? 100 * width / full : 0 });
  made.textContent = text;
  return made;
}

function shape(item) {
  switch (item[0]) {
    case "l": return svg("line", { x1: item[1], y1: item[2], x2: item[3], y2: item[4], "stroke-width": item[5], stroke: item[6] });
    case "r": return svg("rect", { x: Math.min(item[1], item[3]), y: Math.min(item[2], item[4]),
                                   width: Math.abs(item[3] - item[1]), height: Math.abs(item[4] - item[2]), fill: item[5] });
    case "p": return svg("polygon", { points: item[1].join(" "), fill: item[2] });
    default: return cardText(item);
  }
}

function drawCard(card) {
  card.pages.forEach((page, number) => {
    const picture = svg("svg", { viewBox: "0 0 " + page.width + " " + page.height });
    if (number === 0 && view === "live") {
      band = svg("rect", { x: 0, y: 0, width: page.width, height: 0, fill: "#d8d8d8" });
      picture.appendChild(band);
    }
    for (const item of page.elements) picture.appendChild(shape(item));
    byId("main").appendChild(picture);
  });
}

function cell(row, text, className) {
  return row.appendChild(element("td", text, className));
}

function drawTable(stations) {
  const table = element("table"), head = element("tr");
  const paper = view === "paper", labels = data.labels;
  const titles = paper ? ["Vmax", labels.station, "", labels.arrival, labels.ride, labels.departure]
                       : [labels.station, labels.arrival, labels.departure, "Vmax"];
  for (const title of titles) head.appendChild(element("th", title));
  table.appendChild(head);
  let speed = null;
  for (const station of stations) {
    const row = element("tr"), vmax = station.vmax > 0 ? String(station.vmax) : "";
    // on paper the speed is written where it changes
    if (paper) { cell(row, station.vmax === speed ? "" : vmax, "num"); speed = station.vmax; }
    const name = cell(row, station.name, paper && station.arrival && station.departure ? "stop" : "");
    name.appendChild(element("small", [station.km > 0 ? station.km.toFixed(2) : "", station.ware].join(" ").trim()));
    if (paper) {
      cell(row, station.tracks === 1 ? "\u2503" : "\u2551", "num");
      cell(row, station.arrival || "|", "num");
      cell(row, station.ride, "num");
      cell(row, station.departure || "|", "num");
    } else {
      cell(row, station.arrival, "num");
      cell(row, station.departure, "num");
      cell(row, vmax, "num");
    }
    table.appendChild(row);
    rows.push(row);
  }
  byId("main").appendChild(table);
}

function remember() {
  try {
    localStorage.setItem("view", view);
    localStorage.setItem("page", page);
    localStorage.setItem("screen", screen);
  } catch (error) { /* private browsing */ }
}

function renderScreen() {
  const labels = data.labels;
  const list = byId("screens");
  list.replaceChildren();
  screens.forEach((name, number) => {
    const button = list.appendChild(element("button", name, number === screen ? "on" : ""));
    button.onclick = () => choosePicture(number);
  });
  byId("main").replaceChildren();
  if (!screens[screen]) {
    byId("main").appendChild(element("p", labels.noscreens));
    return;
  }
  const picture = byId("main").appendChild(element("img"));
  picture.id = "picture";
  if (videoOnly) makeMirror();
  picture.alt = screens[screen];
  // without it a mouse or a pen drags the image away instead of swiping
  picture.draggable = false;
  // the last image stays until the next: a screen where nothing changes sends no other
  if (shownUrl && shownScreen === screen) picture.src = shownUrl;
  // a tap is a click on the screen, a swipe goes to the next one
  let from = null;
  picture.onpointerdown = event => { from = [event.clientX, event.clientY]; };
  picture.onpointercancel = () => { from = null; };
  picture.onpointerup = event => {
    if (!from) return;
    const across = event.clientX - from[0], down = event.clientY - from[1];
    from = null;
    if (Math.abs(across) < 10 && Math.abs(down) < 10) tap(picture, event.clientX, event.clientY);
    else if (Math.abs(across) > 50 && Math.abs(across) > Math.abs(down))
      choosePicture((screen + (across < 0 ? 1 : screens.length - 1)) % screens.length);
  };
  const chosen = byId("screens").children[screen];
  if (chosen) byId("screens").scrollLeft = chosen.offsetLeft - byId("screens").offsetLeft - 40;
}

function choosePicture(number) {
  screen = number;
  remember();
  connect();
  render();
}

// a tap on the image goes to the game; beside it, on the black, it shows the picture alone or brings the rest back
function tap(picture, left, top) {
  const box = picture.getBoundingClientRect();
  const scale = Math.min(box.width / picture.naturalWidth, box.height / picture.naturalHeight);
  const width = picture.naturalWidth * scale, height = picture.naturalHeight * scale;
  const x = (left - box.left - (box.width - width) / 2) / width, y = (top - box.top - (box.height - height) / 2) / height;
  if (x >= 0 && x <= 1 && y >= 0 && y <= 1) touch(x, y, left, top);
  else document.body.classList.toggle("solo");
}

// the secret of the stream, given by the server, and the number of the touch: one heard on the network can't be sent again
let seat = "", touched = 0, sending = Promise.resolve();

function touch(x, y, left, top) {
  const mark = document.body.appendChild(element("div", "", "touch"));
  mark.style.left = left + "px";
  mark.style.top = top + "px";
  const end = taken => {
    mark.classList.add(taken ? "taken" : "refused");
    setTimeout(() => mark.remove(), 400);
  };
  if (!key || !seat || state.outside || state.paused) { end(false); return; }
  const nonce = nacl.randomBytes(24);
  const box = nacl.secretbox(new TextEncoder().encode(JSON.stringify({ seat, n: ++touched, screen, x, y })), nonce, key);
  const message = [...nonce, ...box].map(byte => byte.toString(16).padStart(2, "0")).join("");
  // one after another, in the order of their numbers. one a slow network kept for a second is let go: it would come to the
  // cab long after the finger
  const made = performance.now(), given = new AbortController();
  setTimeout(() => given.abort(), 1000);
  sending = sending.then(() => performance.now() - made < 1000 &&
      fetch("/touch?t=" + token + "&m=" + message, { method: "POST", signal: given.signal }))
    .then(response => end(response && response.ok), () => end(false));
}

)page"};

constexpr std::string_view pageRadio{R"page(
// the radio of the cab: messages and the signal of the radio-stop. played here from the touch of the button on, while the display
// of a radiotelephone is shown; the server is told so with the address of the stream, and the simulator is silent meanwhile
let radio = { screens: [], play: [] }, radioWanted = false, sounding = false, audio = null;
const voices = new Map(), clips = new Map();

const canSound = () => radioWanted && audio !== null && audio.state === "running" && page === "screen" && radio.screens.includes(screen);

function showRadioButton() {
  byId("radio").hidden = page !== "screen" || !radio.screens.includes(screen);
  byId("radio").classList.toggle("on", canSound());
}

// asks for the stream anew when what it was told of the radio doesn't hold any more
function radioChanged() {
  showRadioButton();
  if (canSound() !== sounding) connect();
}

function hush() {
  for (const voice of voices.values()) silence(voice);
  voices.clear();
}

function silence(voice) {
  voice.silent = true;
  voice.sources.forEach(source => source.stop());
}

function recording(number) {
  if (!clips.has(number)) {
    if (clips.size >= 16) clips.clear();
    const made = fetch("/sound/" + number + ".wav?t=" + token).then(response => response.ok ? response.arrayBuffer() : null).then(received => {
      const bytes = received && unseal(new Uint8Array(received));
      if (!bytes) throw new Error("no sound");
      return audio.decodeAudioData(bytes.slice().buffer);
    });
    made.catch(() => clips.delete(number));
    clips.set(number, made);
  }
  return clips.get(number);
}

// the simulator drops a sound when it has ended there, a moment before it ends here. one dropped much earlier was cut: the radio was
// switched off or to another channel
function endedByItself(voice) {
  return !voice.loop && (voice.dropped - voice.began) / 1000 >= voice.length * 0.97 - 0.7;
}

function speak(item, began) {
  const voice = { loop: item.loop, began, sources: [], silent: false, dropped: 0, length: 0, gain: audio.createGain() };
  voice.gain.gain.value = item.volume;
  voice.gain.connect(audio.destination);
  voices.set(item.id, voice);
  Promise.all(item.sounds.map(recording)).then(parts => {
    voice.length = parts.reduce((sum, part) => sum + part.duration, 0);
    if (voice.silent || (voice.dropped && !endedByItself(voice))) return;
    // one just begun is heard from its first word, a little late; one joined on the way from where it is
    let skip = (performance.now() - began) / 1000, when = audio.currentTime + 0.05;
    if (skip < 2) skip = 0;
    parts.forEach((part, index) => {
      const round = item.loop && index === parts.length - 1;
      if (skip >= part.duration && !round) { skip -= part.duration; return; }
      const source = audio.createBufferSource(), from = skip % part.duration;
      source.buffer = part;
      source.loop = round;
      source.connect(voice.gain);
      source.start(when, from);
      voice.sources.push(source);
      when += part.duration - from;
      skip = 0;
    });
  }).catch(() => {
    // what can't be played here is left to the simulator
    if (voice.silent || voice.dropped) return;
    radioWanted = false;
    radioChanged();
  });
}

function showRadio(received) {
  const came = performance.now() - received.age;
  radio = { screens: received.radio.screens || [], play: received.radio.play || [] };
  // every vehicle counts its sounds from 1
  radio.play.forEach(item => { item.id += ":" + item.sounds; });
  showRadioButton();
  // the new stream brings it again
  if (canSound() !== sounding) { connect(); return; }
  if (!sounding) return;
  for (const [id, voice] of voices) {
    if (radio.play.some(item => item.id === id)) continue;
    voice.dropped = performance.now();
    if (voice.sources.length && !endedByItself(voice)) silence(voice);
    voices.delete(id);
  }
  for (const item of radio.play) {
    if (voices.has(item.id)) voices.get(item.id).gain.gain.value = item.volume;
    else speak(item, came - item.played * 1000);
  }
}

// a browser lets a page sound only from a touch on
byId("radio").onclick = () => {
  radioWanted = !canSound();
  if (radioWanted && !audio) {
    // so that the switch of an iPhone which silences the ringing doesn't silence the radio, where the browser has it
    if (navigator.audioSession) navigator.audioSession.type = "playback";
    audio = new (window.AudioContext || window.webkitAudioContext)();
    audio.onstatechange = radioChanged;
  }
  if (radioWanted) audio.resume().then(radioChanged, () => {});
  radioChanged();
};
// a call or another application takes the sound away; it comes back with the next touch
document.addEventListener("click", () => { if (radioWanted && audio && audio.state !== "running") audio.resume().catch(() => {}); });
)page"};

constexpr std::string_view pageLink{R"page(
// one image is loaded at a time: over a slow network a newer one would cancel it, and none would ever show
let loading = false, newest = null;
let shownUrl = "", shownScreen = -1;

function loadNewest() {
  if (loading || !newest || !byId("picture")) return;
  loading = true;
  const wanted = newest;
  newest = null;
  // tried again a few times: a screen where nothing changes sends no other image
  const failed = () => {
    loading = false;
    if (!newest && wanted.id === screen && ++wanted.tries < 5) newest = wanted;
    setTimeout(loadNewest, 500);
  };
  fetch("/screen/" + wanted.id + ".jpg?v=" + wanted.v + "&t=" + token).then(response => response.ok ? response.arrayBuffer() : null).then(received => {
    const bytes = received && unseal(new Uint8Array(received));
    if (!bytes) { failed(); return; }
    const made = URL.createObjectURL(new Blob([bytes], { type: "image/jpeg" }));
    const loaded = new Image();
    loaded.onload = () => {
      loading = false;
      if (wanted.id === screen) showImage(made, wanted.id);
      else URL.revokeObjectURL(made);
      loadNewest();
    };
    loaded.onerror = () => { URL.revokeObjectURL(made); failed(); };
    loaded.src = made;
  }).catch(failed);
}

// on the picture the page has now: it may have been drawn anew while the image was on its way
function showImage(address, number) {
  const before = shownUrl, picture = byId("picture");
  shownUrl = address;
  shownScreen = number;
  if (picture) {
    picture.onload = drawMirror;
    picture.src = address;
  }
  if (before) URL.revokeObjectURL(before);
}

function showFrame(frame) {
  if (frame.id !== screen) return;
  newest = { id: frame.id, v: frame.v, tries: 0 };
  loadNewest();
}

function render() {
  if (!data) return;
  const labels = data.labels, live = view === "live";
  rows = []; band = null; shown = 0;
  byId("main").replaceChildren();
  document.documentElement.lang = labels.lang;
  const screenPage = page === "screen";
  document.body.classList.toggle("screen", screenPage);
  if (!screenPage) document.body.classList.remove("solo");
  document.body.classList.toggle("paper", !screenPage && !live);
  document.body.classList.toggle("night", !screenPage && live && night);
  byId("tabTimetable").textContent = labels.title;
  byId("tabScreen").textContent = labels.screens;
  byId("tabTimetable").classList.toggle("on", !screenPage);
  byId("tabScreen").classList.toggle("on", screenPage);
  byId("screens").hidden = !screenPage;
  byId("full").textContent = labels.fullscreen;
  byId("awake").textContent = labels.awake;
  byId("radio").textContent = labels.radio;
  showRadioButton();
  showNote();
  byId("live").hidden = byId("paper").hidden = screenPage;
  byId("train").textContent = [data.category, data.train === "none" ? "" : data.train].join(" ").trim() || labels.title;
  byId("relation").textContent = data.relation || "";
  for (const name of ["live", "paper", "night", "follow"]) byId(name).textContent = labels[name];
  byId("live").classList.toggle("on", live);
  byId("paper").classList.toggle("on", !live);
  byId("night").hidden = byId("follow").hidden = screenPage || !live;
  if (screenPage) {
    byId("status").hidden = true;
    renderScreen();
    return;
  }
  if (data.card) drawCard(data.card);
  else if (data.stations.length) drawTable(data.stations);
  else byId("main").appendChild(element("p", labels.none));
  showState(state);
}

function showTimetable(received) {
  // the same comes again with every connection: drawn anew, the buttons would go from under the finger
  if (!received.labels || JSON.stringify(received) === JSON.stringify(data)) return;
  data = received;
  render();
}

function showStatus() {
  const station = data.stations[state.station - 1];
  byId("status").hidden = view !== "live" || !station;
  if (byId("status").hidden) return;
  const labels = data.labels;
  byId("next").textContent = (state.mark === "stopped" ? labels.here : labels.next) + ": " + station.name;
  byId("gem").hidden = state.due === undefined;
  byId("gem").className = state.late ? "bad" : "good";
  byId("due").textContent = state.due === undefined ? "" :
    (state.departing ? labels.departure : labels.arrival) + " " + state.due + " \u00b7 " +
    (state.late ? labels.late : labels.ontime) + " " + state.minutes + " " + labels.minutes;
}

function scrollToStation(target) {
  const top = target.getBoundingClientRect().top + window.scrollY;
  window.scrollTo({ top: Math.max(0, top - window.innerHeight * 0.3), behavior: "smooth" });
}

function showState(received) {
  if (received.time === undefined) return;
  state = received;
  byId("clock").textContent = state.time;
  showNote();
  if (!data || page === "screen") return;
  showStatus();
  if (view !== "live") return;
  let target = null;
  rows.forEach((row, index) => {
    const now = index + 1 === state.station;
    row.className = now ? (state.mark || "now") : "";
    const name = row.firstElementChild;
    if (name.firstElementChild && name.firstElementChild.className.startsWith("dot")) name.firstElementChild.remove();
    if (now) {
      target = row;
      if (state.due !== undefined) name.prepend(element("span", "", "dot " + (state.late ? "bad" : "good")));
    }
  });
  if (band) {
    const row = data.card.rows[state.station] || [0, 0];
    band.setAttribute("y", row[0]);
    band.setAttribute("height", Math.max(0, row[1] - row[0]));
    band.setAttribute("fill", state.due === undefined ? "#cfd6e4" : state.late ? "#ffb4ab" : "#b6efb0");
    if (row[1] > row[0]) target = band;
  }
  if (follow && target && state.station !== shown) {
    shown = state.station;
    scrollToStation(target);
  }
}

function choose(chosen) {
  view = chosen;
  remember();
  window.scrollTo(0, 0);
  render();
}

byId("live").onclick = () => choose("live");
byId("paper").onclick = () => choose("paper");
byId("night").onclick = event => { night = !night; event.target.classList.toggle("on", night); render(); };
byId("follow").onclick = event => { follow = event.target.classList.toggle("on"); shown = 0; showState(state); };
// the secret of this run, from the address of the QR code; every request carries it
const token = new URLSearchParams(location.search).get("t") || "";

// the key of this run, after the '#' of the address of the QR code; a browser keeps that part to itself
const keyText = new URLSearchParams(location.hash.slice(1)).get("k") || "";
const key = /^[0-9a-f]{64}$/.test(keyText) ? Uint8Array.from(keyText.match(/../g), pair => parseInt(pair, 16)) : null;

// what the server sealed: 24 bytes of nonce, then the box. null when it isn't for this key
function unseal(sealed) {
  return key && sealed.length > 24 ? nacl.secretbox.open(sealed.subarray(24), sealed.subarray(0, 24), key) : null;
}

// the data of an event of the stream, null when it can't be read
function read(event) {
  const bytes = unseal(Uint8Array.from(atob(event.data), c => c.charCodeAt(0)));
  unread = !bytes;
  if (unread) { showNote(); return null; }
  return JSON.parse(new TextDecoder().decode(bytes));
}

// an iPhone gives the whole screen to a video alone, as for any film. there the monitor looked at is drawn on a canvas
// and played as a live video, kept ready so that the touch of the button can open it at once
const videoOnly = !document.documentElement.requestFullscreen && !document.documentElement.webkitRequestFullscreen &&
  "webkitEnterFullscreen" in HTMLVideoElement.prototype;
let mirror = null;

function drawMirror() {
  const picture = byId("picture");
  if (!mirror || !picture || !picture.naturalWidth) return;
  const canvas = mirror.canvas;
  if (canvas.width !== picture.naturalWidth || canvas.height !== picture.naturalHeight) {
    canvas.width = picture.naturalWidth;
    canvas.height = picture.naturalHeight;
  }
  canvas.getContext("2d").drawImage(picture, 0, 0);
}

function makeMirror() {
  if (mirror) return;
  const canvas = document.createElement("canvas"), video = document.createElement("video");
  canvas.getContext("2d");
  video.muted = true;
  video.setAttribute("playsinline", "");
  // on the page but out of sight: a video which isn't there can't be opened
  video.style.cssText = canvas.style.cssText = "position:fixed; left:0; bottom:0; width:2px; height:2px; opacity:0.01; pointer-events:none";
  document.body.append(canvas, video);
  video.srcObject = canvas.captureStream();
  // leaving the player pauses the video
  video.addEventListener("webkitendfullscreen", () => video.play().catch(() => {}));
  mirror = { canvas, video };
  // a stream has frames only while the canvas is drawn on
  setInterval(drawMirror, 200);
  video.play().catch(() => {});
}

// the bars of the browser stay otherwise; they go when the page is opened from the home screen
byId("full").onclick = () => {
  if (videoOnly && page === "screen" && mirror && byId("picture")) {
    drawMirror();
    mirror.video.play().catch(() => {});
    mirror.video.webkitEnterFullscreen();
    return;
  }
  const root = document.documentElement;
  const enter = root.requestFullscreen || root.webkitRequestFullscreen;
  const leave = document.exitFullscreen || document.webkitExitFullscreen;
  if (document.fullscreenElement || document.webkitFullscreenElement) { leave.call(document); return; }
  if (page === "screen") document.body.classList.add("solo");
  if (enter) enter.call(root);
  else if (!navigator.standalone && data) {
    // shown where it can be read: the picture alone hides it
    document.body.classList.remove("solo");
    byId("hint").textContent = data.labels.install;
    byId("hint").hidden = !byId("hint").hidden;
  }
};

byId("back").onclick = () => {
  document.body.classList.remove("solo");
  const leave = document.exitFullscreen || document.webkitExitFullscreen;
  if (document.fullscreenElement || document.webkitFullscreenElement) leave.call(document);
};

// the screen kept on: the wake lock of the browser where it gives one (https and localhost only), a looping video otherwise.
// either starts only from a touch
let awake = true, lock = null, asking = false, clip = null;
try { awake = localStorage.getItem("awake") !== "no"; } catch (error) { /* private browsing */ }

function keepAwake() {
  byId("awake").classList.toggle("on", awake);
  if (!awake) {
    if (lock) lock.release();
    lock = null;
    if (clip) clip.pause();
    return;
  }
  if (navigator.wakeLock) {
    if (lock || asking) return;
    asking = true;
    navigator.wakeLock.request("screen").then(made => {
      asking = false;
      // switched off meanwhile
      if (!awake) { made.release(); return; }
      lock = made;
      made.addEventListener("release", () => lock = null);
    }).catch(() => { asking = false; });
    return;
  }
  if (!clip) {
    clip = document.createElement("video");
    clip.setAttribute("playsinline", "");
    clip.src = "data:video/mp4;base64," + awakeClip;
    // jumping back before the end: a video which loops by itself may not count
    clip.ontimeupdate = () => { if (clip.currentTime > 0.6) clip.currentTime = Math.random() * 0.2; };
    clip.onended = () => clip.play().catch(() => {});
  }
  clip.play().catch(() => {});
}

byId("awake").onclick = event => {
  event.stopPropagation();
  awake = !awake;
  try { localStorage.setItem("awake", awake ? "yes" : "no"); } catch (error) { /* private browsing */ }
  keepAwake();
};
byId("awake").classList.toggle("on", awake);
document.addEventListener("click", keepAwake);
document.addEventListener("pointerup", keepAwake);

// what stands in the way, the worst first: no key of this run, no room, no connection, screens which stand still
let unread = false, full = "", lost = false;

function showNote() {
  const labels = data ? data.labels : {};
  const note = unread ? scanAgain : full || (lost ? labels.offline : page === "screen" && state.outside ? labels.outside : "") || "";
  byId("offline").textContent = note;
  byId("offline").hidden = !note;
}

// the name of this page, new at every load: coming back it takes the place it had, not another of the three
const me = Array.from(crypto.getRandomValues(new Uint8Array(8)), byte => byte.toString(16).padStart(2, "0")).join("");

// the stream of changes, with the images of the screen being looked at

function connect() {
  if (stream) stream.close();
  full = "";
  seat = "";
  sounding = canSound();
  if (!sounding) hush();
  stream = new EventSource("/events?t=" + token + "&me=" + me + (page === "screen" ? "&screen=" + screen : "") + (sounding ? "&radio=1" : ""));
  stream.addEventListener("radio", event => { const received = read(event); if (received) showRadio(received); });
  // three devices already watch this one: said instead of a lost connection, and asked again after a while
  stream.addEventListener("full", event => { full = read(event) || ""; showNote(); });
  stream.addEventListener("seat", event => { seat = read(event) || ""; });
  stream.addEventListener("timetable", event => { const received = read(event); if (received) showTimetable(received); });
  stream.addEventListener("state", event => {
    const received = read(event);
    if (!received) return;
    full = "";
    lost = false;
    showState(received);
  });
  stream.addEventListener("screens", event => {
    const received = read(event);
    if (!received) return;
    const changed = JSON.stringify(received) !== JSON.stringify(screens);
    screens = received;
    if (changed) shownScreen = -1;
    if (page !== "screen") return;
    // a vehicle with fewer screens than the one before
    if (screens.length && !screens[screen]) choosePicture(0);
    else if (changed) render();
  });
  stream.addEventListener("frame", event => { const received = read(event); if (received) showFrame(received); });
  const opened = stream;
  stream.onerror = () => {
    lost = true;
    // the simulator plays the radio again
    hush();
    showNote();
    if (opened.readyState === EventSource.CLOSED) setTimeout(() => { if (stream === opened) reconnect(); }, 2000);
  };
}

// a browser asks again by itself after a break, but not after an answer other than 200: that of a simulator started anew, to
// which the token of this page means nothing
function reconnect() {
  fetch("/screen/none.jpg?t=" + token).then(response => {
    if (response.status !== 403) { connect(); return; }
    unread = true;
    showNote();
  }, () => connect());
}

function openPage(chosen) {
  page = chosen;
  remember();
  window.scrollTo(0, 0);
  connect();
  render();
}

byId("tabTimetable").onclick = () => openPage("timetable");
byId("tabScreen").onclick = () => openPage("screen");
connect();
</script>
</body>
</html>
)page"};

static_assert(pageHead.size() <= longestLiteral && pageScript.size() <= longestLiteral && pageRadio.size() <= longestLiteral && pageLink.size() <= longestLiteral);

} // namespace

std::string PhonePage(std::string_view const scanAgain)
{
	std::string page{pageHead};
	page += "<script>const awakeClip = \"";
	for (auto const part : awakeClip)
		page += part;
	page += "\";</script>\n<script>";
	for (auto const part : naclScript)
		page += part;
	// a '<' as \u003c, so that no translation can end the script
	auto text{nlohmann::json(scanAgain).dump()};
	auto at{text.find('<')};
	while (at != std::string::npos)
	{
		text.replace(at, 1, "\\u003c");
		at = text.find('<');
	}
	page += "</script>\n<script>const scanAgain = " + text + ";</script>\n";
	page += pageScript;
	page += pageRadio;
	page += pageLink;
	return page;
}
