(() => {
  const drones = new Map();
  const detections = [];
  const canvas = document.querySelector('#map');
  const ctx = canvas.getContext('2d');
  const fleetNode = document.querySelector('#fleet');
  const alertsNode = document.querySelector('#alerts');
  const attitudeSelect = document.querySelector('#attitude-drone');
  let manifest = null;
  let socket = null;
  let listDirty = true;
  let reconnectDelay = 500;

  function setConnection(online) {
    document.querySelector('#link-dot').classList.toggle('online', online);
    document.querySelector('#link-status').textContent = online ? 'GCS CONNECTED' : 'RECONNECTING';
  }

  function renderManifest(value) {
    manifest = value;
    document.querySelector('#title').textContent = `${value.mode} / ${value.sector.toUpperCase()} SWARM`;
    document.querySelector('#sector-name').textContent = value.sector.toUpperCase();
    document.querySelector('#mode-badge').textContent = value.mode;
    const host = document.querySelector('#actions');
    host.replaceChildren();
    value.actions.slice(0, 3).forEach((label, index) => {
      const button = document.createElement('button');
      const text = document.createElement('span');
      const key = document.createElement('kbd');
      text.textContent = label;
      key.textContent = `ALT+${index + 1}`;
      button.append(text, key);
      button.addEventListener('click', () => requestAction(index + 1));
      host.append(button);
    });
  }

  async function requestAction(number) {
    try {
      const response = await fetch(`/api/actions/${number}`, { method: 'POST' });
      if (!response.ok) throw new Error(`Action request rejected (${response.status})`);
      const event = await response.json();
      addAlert({ label: `Action requested: ${event.label}`, drone_id: 'GCS', timestamp: event.timestamp });
    } catch (error) {
      addAlert({ label: error.message, drone_id: 'GCS', timestamp: Date.now() / 1000 });
    }
  }

  function addTelemetry(drone) {
    if (!drone || drone.drone_id === undefined) return;
    drones.set(String(drone.drone_id), drone);
    listDirty = true;
  }

  function renderEmergencies() {
    const events = detections.filter(item => item.event_type === 'emergency_burst');
    document.querySelector('#emergency-panel').hidden = events.length === 0;
    const cards = events.slice(0, 3).map(event => {
      const card = document.createElement('article');
      card.className = 'emergency-card';
      const title = document.createElement('strong');
      title.textContent = `D${event.drone_id} · ${event.cause}`;
      const frame = document.createElement('span');
      frame.textContent = `Frame captured [${event.frame}] · relayed by D${event.relay}`;
      const position = document.createElement('span');
      const gps = Array.isArray(event.gps) ? `GPS ${event.gps.slice(0, 2).map(value => Number(value).toFixed(7)).join(', ')}` : 'GPS unavailable';
      const vio = Array.isArray(event.vio_xyz) ? ` · VIO ${event.vio_xyz.map(value => Number(value).toFixed(2)).join(', ')} m` : '';
      position.textContent = `${gps}${vio}`;
      const battery = document.createElement('span');
      battery.textContent = `Battery ${Number(event.battery_pct).toFixed(1)}%`;
      card.append(title, frame, position, battery);
      return card;
    });
    document.querySelector('#emergency-alerts').replaceChildren(...cards);
  }

  function addAlert(event) {
    if (event.event_id && detections.some(item => item.event_id === event.event_id)) return;
    detections.unshift(event);
    if (detections.length > 100) detections.length = 100;
    listDirty = true;
    document.querySelector('#alert-count').textContent = String(detections.filter(item => item.event_type !== 'emergency_burst').length);
    renderEmergencies();
  }

  function consume(message) {
    if (message.type === 'snapshot') {
      renderManifest(message.manifest);
      drones.clear();
      (message.drones || []).forEach(addTelemetry);
      (message.detections || []).reverse().forEach(addAlert);
    } else if (message.type === 'telemetry') {
      addTelemetry(message.drone);
    } else if (message.type === 'telemetry_batch') {
      (message.drones || []).forEach(addTelemetry);
    } else if (message.type === 'detection') {
      addAlert(message.event);
    } else if (message.type === 'action_requested') {
      addAlert({ label: `Action requested: ${message.label}`, drone_id: 'GCS', timestamp: message.timestamp });
    }
  }

  function connect() {
    const scheme = location.protocol === 'https:' ? 'wss:' : 'ws:';
    socket = new WebSocket(`${scheme}//${location.host}/ws`);
    socket.onopen = () => { reconnectDelay = 500; setConnection(true); };
    socket.onmessage = event => {
      try { consume(JSON.parse(event.data)); } catch (error) { console.error('Invalid GCS message', error); }
    };
    socket.onclose = () => {
      setConnection(false);
      window.setTimeout(connect, reconnectDelay);
      reconnectDelay = Math.min(10000, reconnectDelay * 1.7);
    };
    socket.onerror = () => socket.close();
  }

  function resizeCanvas() {
    const ratio = window.devicePixelRatio || 1;
    const rect = canvas.getBoundingClientRect();
    canvas.width = Math.max(1, Math.floor(rect.width * ratio));
    canvas.height = Math.max(1, Math.floor(rect.height * ratio));
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  }

  function drawMap() {
    const rect = canvas.getBoundingClientRect();
    const width = rect.width;
    const height = rect.height;
    ctx.clearRect(0, 0, width, height);
    ctx.strokeStyle = '#152636';
    ctx.lineWidth = 1;
    for (let x = 0; x < width; x += 40) { ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, height); ctx.stroke(); }
    for (let y = 0; y < height; y += 40) { ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(width, y); ctx.stroke(); }
    const values = [...drones.values()];
    if (!values.length) {
      ctx.fillStyle = '#91a6b8';
      ctx.textAlign = 'center';
      ctx.fillText('Waiting for telemetry', width / 2, height / 2);
      return;
    }
    let minX = Math.min(...values.map(d => d.x)), maxX = Math.max(...values.map(d => d.x));
    let minZ = Math.min(...values.map(d => d.z)), maxZ = Math.max(...values.map(d => d.z));
    const padX = Math.max(10, (maxX - minX) * .12), padZ = Math.max(10, (maxZ - minZ) * .12);
    minX -= padX; maxX += padX; minZ -= padZ; maxZ += padZ;
    const px = x => 24 + (x - minX) / Math.max(1, maxX - minX) * (width - 48);
    const py = z => height - 24 - (z - minZ) / Math.max(1, maxZ - minZ) * (height - 48);
    for (const drone of values) {
      const x = px(drone.x), y = py(drone.z);
      const color = drone.battery < 20 ? '#ff6978' : drone.mode === 'LINK_ACTIVE' ? '#67d69d' : '#38d6df';
      ctx.beginPath(); ctx.fillStyle = color; ctx.arc(x, y, 5, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = '#dce8f0'; ctx.font = '10px system-ui'; ctx.textAlign = 'left';
      ctx.fillText(String(drone.drone_id), x + 7, y - 6);
    }
  }

  function renderLists() {
    if (!listDirty) return;
    listDirty = false;
    const rows = [...drones.values()].sort((a, b) => a.drone_id.localeCompare(b.drone_id));
    const previousSelection = attitudeSelect.value;
    attitudeSelect.replaceChildren();
    for (const drone of rows) {
      const option = document.createElement('option');
      option.value = drone.drone_id;
      option.textContent = `D${drone.drone_id}`;
      attitudeSelect.append(option);
    }
    if (rows.some(drone => drone.drone_id === previousSelection)) attitudeSelect.value = previousSelection;
    else if (rows.length) attitudeSelect.value = rows[0].drone_id;
    renderAttitude();
    document.querySelector('#fleet-count').textContent = `${rows.length} aircraft`;
    const linkCount = rows.filter(d => d.mode === 'LINK_ACTIVE').length;
    document.querySelector('#mode-summary').textContent = `${linkCount} LINK ACTIVE · ${rows.length - linkCount} EDGE AUTONOMOUS`;
    const fleetFragment = document.createDocumentFragment();
    for (const drone of rows) {
      const row = document.createElement('div');
      row.className = 'fleet-row';
      const id = document.createElement('span'); id.className = 'id'; id.textContent = `D${drone.drone_id}`;
      const mode = document.createElement('span'); mode.className = 'mode'; mode.textContent = drone.mode;
      const battery = document.createElement('span');
      battery.className = `battery${drone.battery < 20 ? ' low' : drone.battery < 50 ? ' mid' : ''}`;
      battery.textContent = `${Number(drone.battery).toFixed(0)}%`;
      row.append(id, mode, battery); fleetFragment.append(row);
    }
    fleetNode.replaceChildren(fleetFragment);
    const alertFragment = document.createDocumentFragment();
    for (const event of detections.filter(item => item.event_type !== 'emergency_burst').slice(0, 30)) {
      const row = document.createElement('div'); row.className = 'alert-row';
      const label = document.createElement('strong'); label.textContent = event.label || event.kind || event.event_type || 'Detection';
      const meta = document.createElement('span'); meta.className = 'meta';
      const numericTimestamp = Number(event.timestamp);
      const parsedTimestamp = Number.isFinite(numericTimestamp)
        ? (numericTimestamp > 1e12 ? numericTimestamp : numericTimestamp * 1000)
        : Date.parse(event.timestamp);
      const timestamp = Number.isFinite(parsedTimestamp) ? parsedTimestamp : Date.now();
      meta.textContent = `D${event.drone_id || '?'} · ${new Date(timestamp).toLocaleTimeString()}`;
      row.append(label, meta); alertFragment.append(row);
    }
    alertsNode.replaceChildren(alertFragment);
  }

  function renderAttitude() {
    const drone = drones.get(attitudeSelect.value);
    const roll = drone ? Number(drone.roll) || 0 : 0;
    const pitch = drone ? Number(drone.pitch) || 0 : 0;
    const yaw = drone ? Number(drone.yaw) || 0 : 0;
    document.querySelector('#horizon-scene').style.transform =
      `translateY(${pitch * 1.4}px) rotate(${-roll}deg)`;
    document.querySelector('#attitude-readout').textContent =
      `ROLL ${roll.toFixed(1)}° · PITCH ${pitch.toFixed(1)}° · YAW ${yaw.toFixed(1)}°`;
    document.querySelector('#attitude-indicator').setAttribute(
      'aria-label', `Artificial horizon for ${drone ? `D${drone.drone_id}` : 'no aircraft'}: roll ${roll.toFixed(1)} degrees, pitch ${pitch.toFixed(1)} degrees`,
    );
  }

  attitudeSelect.addEventListener('change', renderAttitude);
  window.addEventListener('resize', resizeCanvas);
  window.addEventListener('keydown', event => {
    if (!event.altKey || event.ctrlKey || event.metaKey || !['1', '2', '3'].includes(event.key)) return;
    event.preventDefault();
    document.querySelectorAll('#actions button')[Number(event.key) - 1]?.click();
  });
  resizeCanvas();
  window.setInterval(() => { drawMap(); renderLists(); }, 150);
  fetch('/api/manifest').then(response => response.json()).then(renderManifest).catch(error => console.error(error));
  connect();
})();
