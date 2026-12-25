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

namespace
{

// in pieces, as a compiler limits the length of one literal
constexpr char const *pageHead{R"page(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-title" content="MaSzyna">
<title>MaSzyna</title>
<link rel="icon" href="data:,">
<style>
:root { --paper:#fff; --ink:#111; --soft:#666; --line:#ccc; --now:#dfe3ea; --stopped:#ffd8a0; --departed:#c4ecc4; }
body.night { --paper:#16181c; --ink:#ebebe6; --soft:#9a9a95; --line:#3a3d44; --now:#2c323d; --stopped:#5a4320; --departed:#23472a; }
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
tr.departed { background:var(--departed); }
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
/* a screen of the cab: nothing but the picture, on black */
body.screen { --paper:#000; --ink:#ebebe6; --soft:#9a9a95; --line:#3a3d44; --now:#2c323d; }
body.screen #relation, body.screen #train { display:none; }
body.screen #top { justify-content:flex-end; }
#picture { display:block; width:100%; max-height:calc(100vh - 130px); object-fit:contain; }
#screens { display:flex; flex-wrap:wrap; gap:6px; margin-top:6px; }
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
<nav><button id="live"></button><button id="paper"></button><button id="night" class="on"></button><button id="follow" class="on"></button><button id="full" hidden></button></nav>
</header>
<main id="main"></main>
)page"};

constexpr char const *pageScript{R"page(<script>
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
    const button = list.appendChild(element("button", (number + 1) + ". " + name, number === screen ? "on" : ""));
    button.onclick = () => { screen = number; remember(); connect(); render(); };
  });
  byId("main").replaceChildren();
  if (!screens[screen]) {
    byId("main").appendChild(element("p", screens.length ? "" : labels.noscreens));
    return;
  }
  const picture = byId("main").appendChild(element("img"));
  picture.id = "picture";
  picture.alt = screens[screen];
  loading = false;
  newest = "";
}

// one image is loaded at a time: over a slow network a newer one would cancel it, and none would ever show
let loading = false, newest = "";

function loadNewest() {
  const picture = byId("picture");
  if (!picture || loading || !newest) return;
  loading = true;
  picture.onload = picture.onerror = () => { loading = false; loadNewest(); };
  picture.src = newest;
  newest = "";
}

function showFrame(frame) {
  if (frame.id !== screen) return;
  newest = "/screen/" + frame.id + ".jpg?v=" + frame.v;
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
  document.body.classList.toggle("paper", !screenPage && !live);
  document.body.classList.toggle("night", !screenPage && live && night);
  byId("tabTimetable").textContent = labels.title;
  byId("tabScreen").textContent = labels.screens;
  byId("tabTimetable").classList.toggle("on", !screenPage);
  byId("tabScreen").classList.toggle("on", screenPage);
  byId("screens").hidden = !screenPage;
  byId("full").textContent = labels.fullscreen;
  byId("offline").textContent = labels.offline;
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
  if (!received.labels) return;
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
if (document.documentElement.requestFullscreen) {
  byId("full").hidden = false;
  byId("full").onclick = () => document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen();
}

// the stream of changes, with the images of the screen being looked at
function connect() {
  if (stream) stream.close();
  stream = new EventSource(page === "screen" ? "/events?screen=" + screen : "/events");
  stream.addEventListener("timetable", event => showTimetable(JSON.parse(event.data)));
  stream.addEventListener("state", event => showState(JSON.parse(event.data)));
  stream.addEventListener("screens", event => {
    const received = JSON.parse(event.data);
    const changed = JSON.stringify(received) !== JSON.stringify(screens);
    screens = received;
    if (changed && page === "screen") render();
  });
  stream.addEventListener("frame", event => showFrame(JSON.parse(event.data)));
  stream.onopen = () => byId("offline").hidden = true;
  stream.onerror = () => byId("offline").hidden = false;
}

function open(chosen) {
  page = chosen;
  remember();
  window.scrollTo(0, 0);
  connect();
  render();
}

byId("tabTimetable").onclick = () => open("timetable");
byId("tabScreen").onclick = () => open("screen");
connect();
</script>
</body>
</html>
)page"};

} // namespace

std::string PhonePage()
{
	return std::string{pageHead} + pageScript;
}
