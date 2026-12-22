let currentAdmin = null;
let pollTimer = null;
let cachedAccounts = [];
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
  loadStatus();
  loadAccounts();
  loadAdmins();
  loadAssets();
  if (!pollTimer) {
    pollTimer = setInterval(loadStatus, 2000);
  }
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

function renderRooms(rooms) {
  const container = document.getElementById('roomsContainer');
  container.replaceChildren();
  if (!rooms || rooms.length === 0) {
    container.appendChild(el('p', { className: 'muted' }, 'Brak połączonych graczy.'));
    return;
  }

  for (const r of rooms) {
    const box = el('div', { className: 'room-box' });
    const header = el('div', { className: 'room-header' });
    const left = el('div');
    left.appendChild(el('span', { className: 'room-title' }, r.scenery));
    left.appendChild(document.createTextNode(' '));
    left.appendChild(el('span', { className: 'muted' }, `Gracze: ${r.playerCount} | Dyżurni: ${r.dispatcherCount}`));
    header.appendChild(left);

    const mapBtn = el('button', { className: 'btn-secondary' }, activeMapScenery === r.scenery ? 'Ukryj mapę' : 'Mapa 2D');
    mapBtn.addEventListener('click', () => toggleRoomMap(r.scenery));
    header.appendChild(mapBtn);
    box.appendChild(header);

    if (activeMapScenery === r.scenery) {
      const canvas = el('canvas', { className: 'map-canvas', width: '900', height: '360' });
      box.appendChild(canvas);
      setupMapCanvas(canvas, r.scenery);
    }

    const table = el('table');
    const thead = el('thead');
    const hrow = el('tr');
    for (const h of ['Gracz', 'Ranga', 'Skład', 'Prędkość', 'IP', 'Akcje']) {
      hrow.appendChild(el('th', {}, h));
    }
    thead.appendChild(hrow);
    table.appendChild(thead);

    const tbody = el('tbody');
    for (const p of r.players) {
      const tr = el('tr');
      tr.appendChild(el('td', {}, p.login));
      const roleTd = el('td');
      roleTd.appendChild(
        el('span', { className: p.role === 'dispatcher' ? 'badge-disp' : 'badge-ok' }, p.role === 'dispatcher' ? 'Dyżurny' : 'Maszynista')
      );
      tr.appendChild(roleTd);
      tr.appendChild(el('td', { className: 'mono' }, p.consist || '-'));
      tr.appendChild(el('td', {}, `${p.speedKmh} km/h`));
      tr.appendChild(el('td', { className: 'mono' }, p.ip));

      const actTd = el('td');
      const actRow = el('div', { className: 'actions-row' });
      const stopBtn = el('button', { className: 'btn-warn' }, p.adminStopped ? 'Odblokuj' : 'Zatrzymaj');
      stopBtn.addEventListener('click', () => toggleStop(p.id, !p.adminStopped));
      const kickBtn = el('button', { className: 'btn-danger' }, 'Wyrzuć');
      kickBtn.addEventListener('click', () => kickPlayer(p.id, p.login));
      actRow.append(stopBtn, kickBtn);
      actTd.appendChild(actRow);
      tr.appendChild(actTd);
      tbody.appendChild(tr);
    }
    table.appendChild(tbody);
    box.appendChild(table);

    if (r.chatLog && r.chatLog.length > 0) {
      const chatDiv = el('div', { className: 'chat-log' });
      for (const c of r.chatLog.slice(-30)) {
        const line = el('div', { className: 'chat-line' });
        const t = c.time ? c.time.slice(11, 19) : '';
        if (t) line.appendChild(el('span', { className: 'chat-time' }, `[${t}]`));
        const prefix = c.role === 'dispatcher' ? '[Dyżurny] ' : '';
        line.appendChild(document.createTextNode(`${prefix}${c.login}: ${c.text}`));
        chatDiv.appendChild(line);
      }
      box.appendChild(chatDiv);
    }

    container.appendChild(box);
  }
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
      if (data.players && data.players[0]?.pos) {
        roomMaps[scenery].camX = data.players[0].pos[0];
        roomMaps[scenery].camZ = data.players[0].pos[2];
      }
    }
  }
  loadStatus();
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
    ctx.strokeStyle = '#334155';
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

async function loadAssets() {
  try {
    const res = await apiFetch('/api/assets');
    const data = await res.json();
    if (!data.ok) return;
    const container = document.getElementById('assetsContainer');
    container.replaceChildren();

    container.appendChild(el('div', { className: 'muted', style: 'margin-bottom:6px;' }, `Scenerie (${data.sceneries.length}):`));
    const scnList = el('div', { className: 'pill-list' });
    if (data.sceneries.length === 0) {
      scnList.appendChild(el('span', { className: 'muted' }, 'Brak plików .scn w server/scenery/'));
    } else {
      for (const s of data.sceneries) scnList.appendChild(el('span', { className: 'pill' }, s));
    }
    container.appendChild(scnList);

    container.appendChild(el('div', { className: 'muted', style: 'margin-bottom:6px;' }, `Tabor (${data.dynamics.length} folderów):`));
    const dynList = el('div', { className: 'pill-list' });
    if (data.dynamics.length === 0) {
      dynList.appendChild(el('span', { className: 'muted' }, 'Brak taboru w server/dynamic/'));
    } else {
      for (const d of data.dynamics) {
        dynList.appendChild(el('span', { className: 'pill' }, `${d.folder}: ${d.types.join(', ')}`));
      }
    }
    container.appendChild(dynList);
  } catch {
    // ignore
  }
}

function renderAccounts(accounts) {
  cachedAccounts = accounts;
  const container = document.getElementById('accountsContainer');
  container.replaceChildren();
  if (!accounts || accounts.length === 0) {
    container.appendChild(el('p', { className: 'muted' }, 'Brak zarejestrowanych kont.'));
    return;
  }

  const table = el('table');
  const thead = el('thead');
  const hrow = el('tr');
  for (const h of ['Login', 'E-mail', 'Ranga', 'Status', 'Akcje']) {
    hrow.appendChild(el('th', {}, h));
  }
  thead.appendChild(hrow);
  table.appendChild(thead);

  const tbody = el('tbody');
  for (const a of accounts) {
    const tr = el('tr');
    tr.appendChild(el('td', {}, a.login));
    tr.appendChild(el('td', { className: 'mono' }, a.email));
    const roleTd = el('td');
    roleTd.appendChild(
      el('span', { className: a.role === 'dispatcher' ? 'badge-disp' : 'badge-ok' }, a.role === 'dispatcher' ? 'Dyżurny' : 'Maszynista')
    );
    tr.appendChild(roleTd);
    const muteTd = el('td');
    muteTd.appendChild(el('span', { className: a.muted ? 'badge-muted' : 'badge-ok' }, a.muted ? 'Mute' : 'Aktywny'));
    tr.appendChild(muteTd);

    const actTd = el('td');
    const actRow = el('div', { className: 'actions-row' });
    const editBtn = el('button', { className: 'btn-secondary' }, 'Edytuj');
    editBtn.addEventListener('click', () => openEditModal(a));
    const delBtn = el('button', { className: 'btn-danger' }, 'Usuń');
    delBtn.addEventListener('click', () => deleteAccount(a.id, a.login));
    actRow.append(editBtn, delBtn);
    actTd.appendChild(actRow);
    tr.appendChild(actTd);
    tbody.appendChild(tr);
  }
  table.appendChild(tbody);
  container.appendChild(table);
}

async function loadAccounts() {
  const res = await apiFetch('/api/accounts');
  const data = await res.json();
  if (data.ok) renderAccounts(data.accounts);
}

async function loadAdmins() {
  const res = await apiFetch('/api/admins');
  const data = await res.json();
  if (!data.ok) return;
  const container = document.getElementById('adminsContainer');
  container.replaceChildren();
  const table = el('table');
  const thead = el('thead');
  const hrow = el('tr');
  for (const h of ['Login', 'Utworzono', 'Akcje']) hrow.appendChild(el('th', {}, h));
  thead.appendChild(hrow);
  table.appendChild(thead);

  const tbody = el('tbody');
  for (const adm of data.admins) {
    const tr = el('tr');
    tr.appendChild(el('td', {}, adm.login));
    tr.appendChild(el('td', { className: 'mono' }, (adm.createdAt || '').slice(0, 19).replace('T', ' ')));
    const actTd = el('td');
    if (currentAdmin && adm.id !== currentAdmin.id) {
      const delBtn = el('button', { className: 'btn-danger' }, 'Usuń');
      delBtn.addEventListener('click', () => deleteAdmin(adm.id, adm.login));
      actTd.appendChild(delBtn);
    } else {
      actTd.appendChild(el('span', { className: 'muted' }, 'Aktywny'));
    }
    tr.appendChild(actTd);
    tbody.appendChild(tr);
  }
  table.appendChild(tbody);
  container.appendChild(table);
}

async function toggleStop(id, active) {
  await apiFetch(`/api/players/${encodeURIComponent(id)}/stop`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ active }),
  });
  loadStatus();
}

async function kickPlayer(id, login) {
  if (!confirm(`Wyrzucić gracza ${login}?`)) return;
  await apiFetch(`/api/players/${encodeURIComponent(id)}/kick`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ reason: 'Wyrzucony przez administratora.' }),
  });
  loadStatus();
}

async function deleteAccount(id, login) {
  if (!confirm(`Usunąć konto ${login}?`)) return;
  await apiFetch(`/api/accounts/${encodeURIComponent(id)}`, { method: 'DELETE' });
  loadAccounts();
  loadStatus();
}

async function deleteAdmin(id, login) {
  if (!confirm(`Usunąć konto administratora ${login}?`)) return;
  await apiFetch(`/api/admins/${encodeURIComponent(id)}`, { method: 'DELETE' });
  loadAdmins();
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
  loadAccounts();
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
  loadAccounts();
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
  loadAdmins();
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

checkAuth();
