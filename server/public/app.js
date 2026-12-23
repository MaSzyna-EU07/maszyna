let currentAdmin = null;
let pollTimer = null;
const roomMaps = Object.create(null);
let activeMapScenery = null;

function el(tag, attrs = {}, text = null) {
  const node = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === 'className') node.className = v;
    else node.setAttribute(k, v);
  }
  if (text !== null) node.textContent = text;
  return node;
}

function fmtUptime(sec) {
  const h = Math.floor(sec / 3600);
  const m = Math.floor((sec % 3600) / 60);
  const s = sec % 60;
  if (h > 0) return `${h}h ${m}m ${s}s`;
  if (m > 0) return `${m}m ${s}s`;
  return `${s}s`;
}

function showAlert(elId, msg, isError) {
  const node = document.getElementById(elId);
  node.textContent = msg;
  node.className = 'alert ' + (isError ? 'err' : 'ok');
}

function showLoginView() {
  currentAdmin = null;
  if (pollTimer) {
    clearInterval(pollTimer);
    pollTimer = null;
  }
  document.getElementById('appView').classList.add('hidden');
  document.getElementById('loginView').classList.remove('hidden');
}

function showAppView(admin) {
  currentAdmin = admin;
  document.getElementById('currentAdminLogin').textContent = admin.login;
  document.getElementById('loginView').classList.add('hidden');
  document.getElementById('appView').classList.remove('hidden');
  run(loadStatus);
  run(loadAccounts);
  run(loadAdmins);
  if (!pollTimer) {
    pollTimer = setInterval(loadStatus, 2000);
  }
}

// starts one that isn't waited for: a server that doesn't answer is told of in the console only
function run(load) {
  load().catch((error) => console.warn(error.message));
}

async function apiFetch(url, opts) {
  const res = await fetch(url, opts);
  if (res.status === 401 && url !== '/api/admin/login') {
    showLoginView();
    throw new Error('Unauthorized');
  }
  return res;
}

async function checkAuth() {
  try {
    const res = await fetch('/api/admin/me');
    if (!res.ok) {
      showLoginView();
      return;
    }
    const data = await res.json();
    showAppView(data.admin);
  } catch {
    showLoginView();
  }
}

// A table with these headings and a row for each of the items.
function table(headings, items, makeRow) {
  const head = el('tr');
  for (const heading of headings) head.appendChild(el('th', {}, heading));
  const thead = el('thead');
  thead.appendChild(head);
  const tbody = el('tbody');
  for (const item of items) tbody.appendChild(makeRow(item));
  const node = el('table');
  node.append(thead, tbody);
  return node;
}

// A row of cells: each is a text, or a node.
function row(...cells) {
  const tr = el('tr');
  for (const cell of cells) {
    const td = el('td');
    td.append(cell);
    tr.appendChild(td);
  }
  return tr;
}

function button(className, text, onClick) {
  const node = el('button', { className }, text);
  node.addEventListener('click', onClick);
  return node;
}

function actions(...buttons) {
  const node = el('div', { className: 'actions-row' });
  node.append(...buttons);
  return node;
}

function roleBadge(role) {
  return role === 'dispatcher' ? el('span', { className: 'badge-disp' }, 'Dyżurny') : el('span', { className: 'badge-ok' }, 'Maszynista');
}

const mono = (text) => el('span', { className: 'mono' }, text);

function playerRow(p) {
  return row(
    p.login,
    roleBadge(p.role),
    mono(p.consist || '-'),
    `${p.speedKmh} km/h`,
    mono(p.ip),
    actions(
      button('btn-warn', p.adminStopped ? 'Odblokuj' : 'Zatrzymaj', () => toggleStop(p.id, !p.adminStopped)),
      button('btn-danger', 'Wyrzuć', () => kickPlayer(p.id, p.login))
    )
  );
}

function chatLine({ time, role, login, text }) {
  const line = el('div', { className: 'chat-line' });
  if (time) line.appendChild(el('span', { className: 'chat-time' }, `[${time.slice(11, 19)}]`));
  line.append(`${role === 'dispatcher' ? '[Dyżurny] ' : ''}${login}: ${text}`);
  return line;
}

function roomBox(r) {
  const isMapOpen = activeMapScenery === r.scenery;
  const title = el('div');
  title.append(
    el('span', { className: 'room-title' }, r.scenery),
    ' ',
    el('span', { className: 'muted' }, `Gracze: ${r.playerCount} | Dyżurni: ${r.dispatcherCount}`)
  );
  const header = el('div', { className: 'room-header' });
  header.append(title, button('btn-secondary', isMapOpen ? 'Ukryj mapę' : 'Mapa 2D', () => toggleRoomMap(r.scenery)));

  const box = el('div', { className: 'room-box' });
  box.appendChild(header);
  if (isMapOpen) {
    const canvas = el('canvas', { className: 'map-canvas', width: '900', height: '360' });
    box.appendChild(canvas);
    setupMapCanvas(canvas, r.scenery);
  }
  box.appendChild(table(['Gracz', 'Ranga', 'Skład', 'Prędkość', 'IP', 'Akcje'], r.players, playerRow));
  if (r.chatLog?.length > 0) {
    const chat = el('div', { className: 'chat-log' });
    chat.append(...r.chatLog.slice(-30).map(chatLine));
    box.appendChild(chat);
  }
  return box;
}

function renderRooms(rooms) {
  const container = document.getElementById('roomsContainer');
  if (!rooms || rooms.length === 0) {
    container.replaceChildren(el('p', { className: 'muted' }, 'Brak połączonych graczy.'));
    return;
  }
  container.replaceChildren(...rooms.map(roomBox));
}

async function toggleRoomMap(scenery) {
  activeMapScenery = activeMapScenery === scenery ? null : scenery;
  if (activeMapScenery) {
    const res = await apiFetch(`/api/rooms/${encodeURIComponent(scenery)}/map`);
    const data = await res.json();
    if (data.ok) {
      roomMaps[scenery] = {
        segments: data.segments || [],
        players: data.players || [],
        camX: 0,
        camZ: 0,
        zoom: 0.25,
        dragging: false,
        lastX: 0,
        lastY: 0,
      };
      if (data.players?.[0]?.pos) {
        roomMaps[scenery].camX = data.players[0].pos[0];
        roomMaps[scenery].camZ = data.players[0].pos[2];
      }
    }
  }
  run(loadStatus);
}

function setupMapCanvas(canvas, scenery) {
  const st = roomMaps[scenery];
  if (!st) return;
  const ctx = canvas.getContext('2d');
  const draw = () => {
    ctx.fillStyle = '#050a14';
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    const cx = canvas.width / 2;
    const cy = canvas.height / 2;
    ctx.strokeStyle = '#64748b';
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (const s of st.segments) {
      ctx.moveTo(cx + (s[0] - st.camX) * st.zoom, cy + (s[1] - st.camZ) * st.zoom);
      ctx.lineTo(cx + (s[2] - st.camX) * st.zoom, cy + (s[3] - st.camZ) * st.zoom);
    }
    ctx.stroke();

    for (const p of st.players) {
      if (!p.pos) continue;
      const px = cx + (p.pos[0] - st.camX) * st.zoom;
      const py = cy + (p.pos[2] - st.camZ) * st.zoom;
      ctx.fillStyle = p.role === 'dispatcher' ? '#38bdf8' : '#22c55e';
      ctx.beginPath();
      ctx.arc(px, py, 5, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = '#f8fafc';
      ctx.font = '12px sans-serif';
      ctx.fillText(`${p.login} (${p.speedKmh} km/h)`, px + 8, py + 4);
    }
  };
  draw();
  canvas.onmousedown = (e) => {
    st.dragging = true;
    st.lastX = e.clientX;
    st.lastY = e.clientY;
  };
  window.onmouseup = () => {
    st.dragging = false;
  };
  canvas.onmousemove = (e) => {
    if (!st.dragging) return;
    st.camX -= (e.clientX - st.lastX) / st.zoom;
    st.camZ -= (e.clientY - st.lastY) / st.zoom;
    st.lastX = e.clientX;
    st.lastY = e.clientY;
    draw();
  };
  canvas.onwheel = (e) => {
    e.preventDefault();
    st.zoom = Math.max(0.02, Math.min(5, st.zoom * (e.deltaY < 0 ? 1.15 : 0.87)));
    draw();
  };
}

async function loadStatus() {
  try {
    const res = await apiFetch('/api/status');
    const data = await res.json();
    if (!data.ok) return;
    document.getElementById('wsPort').textContent = data.wsPort;
    document.getElementById('adminPort').textContent = data.adminPort;
    document.getElementById('statPlayers').textContent = data.totalPlayers;
    document.getElementById('statRooms').textContent = data.totalRooms;
    document.getElementById('statAccounts').textContent = data.accountCount;
    document.getElementById('statUptime').textContent = fmtUptime(data.uptimeSeconds);
    renderRooms(data.rooms);
  } catch {
    // handled by apiFetch
  }
}

function accountRow(a) {
  return row(
    a.login,
    mono(a.email),
    roleBadge(a.role),
    el('span', { className: a.muted ? 'badge-muted' : 'badge-ok' }, a.muted ? 'Mute' : 'Aktywny'),
    actions(
      button('btn-secondary', 'Edytuj', () => openEditModal(a)),
      button('btn-danger', 'Usuń', () => deleteAccount(a.id, a.login))
    )
  );
}

function renderAccounts(accounts) {
  const container = document.getElementById('accountsContainer');
  if (!accounts || accounts.length === 0) {
    container.replaceChildren(el('p', { className: 'muted' }, 'Brak zarejestrowanych kont.'));
    return;
  }
  container.replaceChildren(table(['Login', 'E-mail', 'Ranga', 'Status', 'Akcje'], accounts, accountRow));
}

async function loadAccounts() {
  const res = await apiFetch('/api/accounts');
  const data = await res.json();
  if (data.ok) renderAccounts(data.accounts);
}

function adminRow({ id, login, createdAt }) {
  const isOther = currentAdmin && id !== currentAdmin.id;
  return row(
    login,
    mono((createdAt || '').slice(0, 19).replace('T', ' ')),
    isOther ? button('btn-danger', 'Usuń', () => deleteAdmin(id, login)) : el('span', { className: 'muted' }, 'Aktywny')
  );
}

async function loadAdmins() {
  const res = await apiFetch('/api/admins');
  const data = await res.json();
  if (!data.ok) return;
  document.getElementById('adminsContainer').replaceChildren(table(['Login', 'Utworzono', 'Akcje'], data.admins, adminRow));
}

async function toggleStop(id, active) {
  await apiFetch(`/api/players/${encodeURIComponent(id)}/stop`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ active }),
  });
  run(loadStatus);
}

async function kickPlayer(id, login) {
  if (!confirm(`Wyrzucić gracza ${login}?`)) return;
  await apiFetch(`/api/players/${encodeURIComponent(id)}/kick`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ reason: 'Wyrzucony przez administratora.' }),
  });
  run(loadStatus);
}

async function deleteAccount(id, login) {
  if (!confirm(`Usunąć konto ${login}?`)) return;
  await apiFetch(`/api/accounts/${encodeURIComponent(id)}`, { method: 'DELETE' });
  run(loadAccounts);
  run(loadStatus);
}

async function deleteAdmin(id, login) {
  if (!confirm(`Usunąć konto administratora ${login}?`)) return;
  await apiFetch(`/api/admins/${encodeURIComponent(id)}`, { method: 'DELETE' });
  run(loadAdmins);
}

function openEditModal(acc) {
  document.getElementById('editId').value = acc.id;
  document.getElementById('editEmail').value = acc.email;
  document.getElementById('editLogin').value = acc.login;
  document.getElementById('editPassword').value = '';
  document.getElementById('editRole').value = acc.role || 'driver';
  document.getElementById('editMuted').checked = Boolean(acc.muted);
  document.getElementById('editFormAlert').className = 'alert';
  document.getElementById('editModal').classList.remove('hidden');
}

function closeEditModal() {
  document.getElementById('editModal').classList.add('hidden');
}

document.getElementById('closeEditModalBtn').addEventListener('click', closeEditModal);

document.getElementById('loginForm').addEventListener('submit', async (e) => {
  e.preventDefault();
  const login = document.getElementById('adminLogin').value;
  const password = document.getElementById('adminPass').value;
  const res = await fetch('/api/admin/login', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ login, password }),
  });
  const data = await res.json();
  if (!res.ok || !data.ok) {
    showAlert('loginAlert', data.error || 'Błąd logowania', true);
    return;
  }
  showAppView(data.admin);
});

document.getElementById('logoutBtn').addEventListener('click', async () => {
  await fetch('/api/admin/logout', { method: 'POST' });
  showLoginView();
});

document.getElementById('createAccountForm').addEventListener('submit', async (e) => {
  e.preventDefault();
  const res = await apiFetch('/api/accounts', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({
      email: document.getElementById('email').value,
      login: document.getElementById('login').value,
      password: document.getElementById('password').value,
      role: document.getElementById('role').value,
    }),
  });
  const data = await res.json();
  if (!res.ok || !data.ok) {
    showAlert('formAlert', data.error || 'Błąd tworzenia konta', true);
    return;
  }
  showAlert('formAlert', 'Konto zostało utworzone.', false);
  e.target.reset();
  run(loadAccounts);
});

document.getElementById('editAccountForm').addEventListener('submit', async (e) => {
  e.preventDefault();
  const id = document.getElementById('editId').value;
  const payload = {
    email: document.getElementById('editEmail').value,
    login: document.getElementById('editLogin').value,
    role: document.getElementById('editRole').value,
    muted: document.getElementById('editMuted').checked,
  };
  const pass = document.getElementById('editPassword').value;
  if (pass) payload.password = pass;
  const res = await apiFetch(`/api/accounts/${encodeURIComponent(id)}`, {
    method: 'PATCH',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(payload),
  });
  const data = await res.json();
  if (!res.ok || !data.ok) {
    showAlert('editFormAlert', data.error || 'Błąd aktualizacji', true);
    return;
  }
  closeEditModal();
  run(loadAccounts);
});

document.getElementById('createAdminForm').addEventListener('submit', async (e) => {
  e.preventDefault();
  const res = await apiFetch('/api/admins', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({
      login: document.getElementById('newAdminLogin').value,
      password: document.getElementById('newAdminPass').value,
    }),
  });
  const data = await res.json();
  if (!res.ok || !data.ok) {
    showAlert('adminFormAlert', data.error || 'Błąd tworzenia administratora', true);
    return;
  }
  showAlert('adminFormAlert', 'Dodano administratora.', false);
  e.target.reset();
  run(loadAdmins);
});

document.getElementById('changePasswordForm').addEventListener('submit', async (e) => {
  e.preventDefault();
  const res = await apiFetch('/api/admin/password', {
    method: 'PATCH',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({
      currentPassword: document.getElementById('curAdminPass').value,
      newPassword: document.getElementById('nextAdminPass').value,
    }),
  });
  const data = await res.json();
  if (!res.ok || !data.ok) {
    showAlert('changePassAlert', data.error || 'Błąd zmiany hasła', true);
    return;
  }
  showAlert('changePassAlert', 'Hasło zostało zmienione.', false);
  e.target.reset();
});

run(checkAuth);
