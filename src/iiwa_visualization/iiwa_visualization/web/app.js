/* Клиент интерактивной сцены iiwa_visualization (этап 13).
 * Использует локальный Gzweb SceneManager и мост чтения WebSocket gz-launch.
 * Управление симуляцией и объектами идёт только через /api/v1 этапа 12;
 * команд движения манипулятора из интерфейса нет.
 */
(() => {
  'use strict';

  const Runtime = window.GzwebRuntime;
  if (!Runtime || !Runtime.SceneManager) {
    document.body.innerHTML =
      '<p style="color:#ff6b6b;padding:16px">Не загружен локальный бандл Gzweb SceneManager.</p>';
    return;
  }
  const SceneManager = Runtime.SceneManager;
  const THREE = Runtime.THREE;

  const pageToken = (window.crypto && crypto.randomUUID)
    ? crypto.randomUUID()
    : `page-${Date.now()}-${Math.random()}`;

  const state = {
    page_token: pageToken,
    page_reloads: 1,
    connection: 'connecting',
    gzweb_status: 'disconnected',
    api_connected: false,
    stale: true,
    stale_reason: 'Ожидание первого снимка',
    last_message: 'Инициализация интерфейса…',
    models: {
      names: [],
      table_loaded: false,
      robot_loaded: false,
      patron_loaded: false,
      patron_mesh_found: false,
      table_mesh_count: 0,
      robot_mesh_count: 0,
      mesh_count: 0,
    },
    robot_pose: {
      link7_local: null,
    },
    simulation: {
      paused: false,
      sim_time: 0.0,
      speed_factor: 1.0,
      revision: 0,
      epoch: 0,
      consistent: false,
      stale: true,
      mode: '',
      bridge_state: '',
      world_name: '',
      motion_state: '',
    },
    snapshot_requests: 0,
    last_snapshot_reason: '',
    mutation_count: 0,
    pending_mutations: 0,
    mutations: [],
    last_mutation: null,
    object_protected_attempts: 0,
    cameras: {},
    objects: {},
    selected_object: null,
    preview: null,
    trajectories: [],
    network_log: [],
    errors: [],
    fetches: 0,
    render_triangles: 0,
    render_calls: 0,
    camera: {
      position: [0, 0, 0],
      target: [0, 0, 0],
      distance: 0,
    },
    accepted_updates: 0,
    reconnect_attempts: 0,
  };

  const CONFIG = {
    websocket_path: '/ws/gzweb',
    status_poll_ms: 700,
    trajectory_poll_ms: 2500,
    camera_reconnect_ms: 800,
  };

  const ui = {
    sm: null,
    wsUrl: '',
    readyHandledForSm: false,
    everReady: false,
    reconnectTimer: null,
    smCreatedAt: 0,
    reconnect_attempts: 0,
    snapshotRunning: false,
    snapshotRetryTimer: null,
    telemetryWs: null,
    cameraSockets: {},
    cameraPoseTimer: null,
    cameraStreamsStarted: {},
    selectedTrajectoryId: '',
    selectedByUser: false,
    lastTopTrajectoryId: '',
    trajectorySignature: '',
    trajectoryLoading: false,
    drag: null,
    dragTimer: null,
    stopping: false,
    statusPollBusy: false,
    sceneTickBusy: false,
    protectedNames: [
      'iiwa7', 'base_link', 'link1', 'link2', 'link3', 'link4', 'link5',
      'link6', 'link7', 'patron', 'tcp', 'collaborative_robot_table',
      'ground_plane', 'd455_top', 'sun', 'world',
    ],
  };

  const dom = {
    connection: document.getElementById('connection-status'),
    stale: document.getElementById('stale-indicator'),
    message: document.getElementById('last-message'),
    simTime: document.getElementById('sim-time'),
    simPaused: document.getElementById('sim-paused'),
    simSpeed: document.getElementById('sim-speed'),
    simRevision: document.getElementById('sim-revision'),
    simEpoch: document.getElementById('sim-epoch'),
    simState: document.getElementById('sim-state'),
    renderInfo: document.getElementById('render-info'),
    objectStatus: document.getElementById('object-status'),
    objectsList: document.getElementById('objects-list'),
    cameras: document.getElementById('cameras-container'),
    trajectorySelect: document.getElementById('trajectory-select'),
    trajectorySummary: document.getElementById('trajectory-summary'),
    trajectoryPlot: document.getElementById('trajectory-plot'),
    container: document.getElementById('gz-scene'),
  };

  function cloneState() {
    return JSON.parse(JSON.stringify(state));
  }

  function logNetwork(method, path, status) {
    state.network_log.push({
      method: String(method || 'GET').toUpperCase(),
      path: String(path || ''),
      status: Number(status || 0),
    });
    if (state.network_log.length > 400) {
      state.network_log.splice(0, state.network_log.length - 400);
    }
  }

  function setMessage(text, isError = false) {
    state.last_message = String(text || '');
    if (dom.message) {
      dom.message.textContent = state.last_message;
      dom.message.dataset.error = isError ? 'true' : 'false';
    }
  }

  function recordError(error) {
    const text = String(error && (error.stack || error.message || error));
    state.errors.push(text);
    if (state.errors.length > 50) state.errors.shift();
  }

  function failure(code, message) {
    const text = String(message || 'Операция отклонена');
    return {
      success: false,
      code: String(code || 'ERROR'),
      message: text,
    };
  }

  async function apiFetch(method, path, body, options = {}) {
    const upper = String(method || 'GET').toUpperCase();
    const init = {
      method: upper,
      cache: 'no-store',
      headers: {},
    };
    if (body !== undefined && body !== null) {
      init.headers['Content-Type'] = 'application/json';
      init.body = JSON.stringify(body);
    }
    state.fetches += 1;
    let response;
    try {
      response = await fetch(path, init);
    } catch (error) {
      logNetwork(upper, path, 0);
      state.api_connected = false;
      const wrapped = failure(
        'API_UNAVAILABLE',
        `API /api/v1 недоступен: ${error && error.message ? error.message : error}`,
      );
      if (!options.silent) {
        setMessage(wrapped.message, true);
      }
      throw wrapped;
    }
    let data = null;
    try {
      data = await response.json();
    } catch (_error) {
      data = null;
    }
    logNetwork(upper, path, response.status);
    if (!response.ok || (data && data.success === false)) {
      let code = data && data.error ? data.error.code : '';
      let message = data && data.error ? data.error.message : '';
      if (!code) code = `HTTP_${response.status}`;
      if (!message) message = `Запрос ${path} завершился с HTTP ${response.status}`;
      const error = failure(code, message);
      error.status = response.status;
      if (!options.silent) setMessage(message, true);
      throw error;
    }
    state.api_connected = true;
    return data || {};
  }

  function sceneRoot() {
    try {
      return ui.sm && ui.sm.scene ? ui.sm.scene.scene : null;
    } catch (_error) {
      return null;
    }
  }

  function getSceneCamera() {
    try {
      return ui.sm && ui.sm.scene ? ui.sm.scene.camera : null;
    } catch (_error) {
      return null;
    }
  }

  function getSceneControls() {
    try {
      return ui.sm && ui.sm.scene ? ui.sm.scene.controls : null;
    } catch (_error) {
      return null;
    }
  }

  function getCameraState() {
    const camera = getSceneCamera();
    const controls = getSceneControls();
    if (!camera) return { position: [0, 0, 0], target: [0, 0, 0], distance: 0 };
    const position = [camera.position.x, camera.position.y, camera.position.z];
    const target = controls && controls.target
      ? [controls.target.x, controls.target.y, controls.target.z]
      : [0, 0, 0];
    const distance = Math.sqrt(
      Math.pow(position[0] - target[0], 2) +
      Math.pow(position[1] - target[1], 2) +
      Math.pow(position[2] - target[2], 2),
    );
    return { position, target, distance };
  }

  function countMeshes(root) {
    let count = 0;
    if (!root) return 0;
    root.traverse((node) => {
      if (node && node.isMesh) count += 1;
    });
    return count;
  }

  function updateSceneModels() {
    const root = sceneRoot();
    const names = ui.sm && ui.sm.getModels
      ? ui.sm.getModels().map((item) => String(item.name || ''))
      : [];
    state.models.names = names;
    if (!root) return;
    const table = root.getObjectByName('collaborative_robot_table');
    const robot = root.getObjectByName('iiwa7');
    const tableMeshes = countMeshes(table);
    const robotMeshes = countMeshes(robot);
    const meshCount = countMeshes(root);
    let patronFound = false;
    if (robot) {
      robot.traverse((node) => {
        if (!node) return;
        const lower = String(node.name || '').toLowerCase();
        if (!lower.includes('patron')) return;
        let hasMesh = Boolean(node.isMesh);
        if (!hasMesh) {
          node.traverse((child) => {
            if (child && child.isMesh) hasMesh = true;
          });
        }
        if (hasMesh) patronFound = true;
      });
    }
    state.models.table_mesh_count = tableMeshes;
    state.models.robot_mesh_count = robotMeshes;
    state.models.mesh_count = meshCount;
    state.models.table_loaded = names.includes('collaborative_robot_table') && tableMeshes >= 4;
    state.models.robot_loaded = names.includes('iiwa7') && robotMeshes >= 10;
    state.models.patron_mesh_found = patronFound;
    state.models.patron_loaded = names.includes('iiwa7') && patronFound;

    const link7 = robot ? robot.getObjectByName('link7') : root.getObjectByName('link7');
    if (link7) {
      state.robot_pose.link7_local = {
        position: [link7.position.x, link7.position.y, link7.position.z],
        quaternion: [link7.quaternion.x, link7.quaternion.y, link7.quaternion.z, link7.quaternion.w],
      };
    }
    const renderer = ui.sm && ui.sm.scene ? ui.sm.scene.renderer : null;
    if (renderer && renderer.info && renderer.info.render) {
      state.render_triangles = Number(renderer.info.render.triangles || 0);
      state.render_calls = Number(renderer.info.render.calls || 0);
    }
    state.camera = getCameraState();

    // Отмечаем присутствие управляемых объектов в Three-сцене.
    Object.keys(state.objects).forEach((id) => {
      const obj = state.objects[id];
      const present = Boolean(obj && obj.gazebo_name && root.getObjectByName(obj.gazebo_name));
      if (obj) obj.scene_present = present;
    });
  }

  function updateModelsDom() {
    const mapping = {
      table: state.models.table_loaded,
      robot: state.models.robot_loaded,
      patron: state.models.patron_loaded,
    };
    Object.keys(mapping).forEach((model) => {
      const row = document.querySelector(`[data-model="${model}"]`);
      if (!row) return;
      row.dataset.loaded = mapping[model] ? 'true' : 'false';
      const badge = row.querySelector('.model-state');
      if (badge) badge.textContent = mapping[model] ? 'загружено' : 'загрузка…';
    });
    if (dom.renderInfo) {
      dom.renderInfo.textContent =
        `Рендер: треугольников ${state.render_triangles}, вызовов ${state.render_calls}, мешей ${state.models.mesh_count}`;
    }
  }

  function updateTimeDom() {
    const sim = state.simulation;
    if (dom.simTime) dom.simTime.textContent = `${Number(sim.sim_time || 0).toFixed(3)} с`;
    if (dom.simPaused) dom.simPaused.textContent = sim.paused ? 'да' : 'нет';
    if (dom.simSpeed) dom.simSpeed.textContent = `${Number(sim.speed_factor || 0).toFixed(2)}×`;
    if (dom.simRevision) dom.simRevision.textContent = String(sim.revision ?? 0);
    if (dom.simEpoch) dom.simEpoch.textContent = String(sim.epoch ?? 0);
    if (dom.simState) {
      dom.simState.textContent = sim.motion_state || sim.bridge_state || sim.mode || '—';
    }
  }

  function updateConnectionDom() {
    if (!dom.connection) return;
    let text = 'Связь устанавливается…';
    let dataState = 'connecting';
    if (state.connection === 'connected' && !state.stale) {
      text = 'Связь установлена';
      dataState = 'connected';
    } else if (state.connection === 'connected' && state.stale) {
      text = 'Связь установлена, данные устаревшие';
      dataState = 'connected';
    } else if (state.connection === 'disconnected') {
      text = 'Связь потеряна';
      dataState = 'disconnected';
    } else if (state.connection === 'recovering') {
      text = 'Восстановление связи: запрос нового снимка…';
      dataState = 'recovering';
    } else if (state.connection === 'reconnecting') {
      text = 'Связь потеряна: восстановление связи…';
      dataState = 'reconnecting';
    }
    dom.connection.textContent = text;
    dom.connection.dataset.state = dataState;
    if (dom.stale) {
      const visible = Boolean(state.stale);
      dom.stale.dataset.visible = visible ? 'true' : 'false';
      dom.stale.textContent = visible
        ? `Данные устаревшие: ${state.stale_reason || 'ожидается новый снимок'}`
        : 'Данные актуальны';
    }
  }

  function updateControlsDom() {
    const connected = state.connection === 'connected' && state.api_connected && !state.stale;
    ['btn-pause', 'btn-resume', 'btn-step', 'btn-reset', 'btn-speed'].forEach((id) => {
      const button = document.getElementById(id);
      if (button) button.disabled = !connected;
    });
  }

  function updateObjectsDom() {
    if (!dom.objectsList) return;
    dom.objectsList.innerHTML = '';
    Object.values(state.objects).forEach((item) => {
      const li = document.createElement('li');
      const id = String(item.id || '');
      const status = item.attached
        ? 'захвачен'
        : item.is_static
          ? 'закреплён'
          : 'подвижный';
      const span = document.createElement('span');
      span.textContent = id;
      const badge = document.createElement('b');
      badge.textContent = status;
      if (item.id === state.selected_object) {
        badge.style.color = '#58a6ff';
      } else if (!item.is_static && !item.attached) {
        badge.style.color = '#4ec27a';
      }
      li.appendChild(span);
      li.appendChild(badge);
      li.dataset.draggable = !item.is_static && !item.attached ? 'true' : 'false';
      dom.objectsList.appendChild(li);
    });
    if (dom.objectStatus) {
      if (state.selected_object) {
        const obj = state.objects[state.selected_object];
        dom.objectStatus.textContent = obj
          ? `Выбран объект: ${state.selected_object} (${obj.is_static || obj.attached ? 'закреплён' : 'перемещение разрешено'})`
          : `Выбран объект: ${state.selected_object}`;
        dom.objectStatus.dataset.error = 'false';
      } else {
        dom.objectStatus.textContent = 'Подвижные объекты не выбраны';
        dom.objectStatus.dataset.error = 'false';
      }
    }
  }

  function ensureCameraCard(cameraId, meta = {}) {
    if (!dom.cameras) return null;
    let card = document.querySelector(`[data-camera="${cameraId}"]`);
    if (card) return card;
    card = document.createElement('article');
    card.className = 'camera-card';
    card.dataset.camera = cameraId;
    card.dataset.stale = 'false';
    card.innerHTML = `
      <div class="camera-title"></div>
      <div class="camera-grid">
        <figure class="camera-stream"><figcaption>RGB</figcaption><img data-stream="rgb" alt="RGB ${cameraId}"></figure>
        <figure class="camera-stream"><figcaption>Глубина</figcaption><canvas data-stream="depth" width="160" height="120"></canvas></figure>
        <figure class="camera-stream"><figcaption>Облака точек</figcaption><canvas data-stream="points" width="160" height="120"></canvas></figure>
        <figure class="camera-stream"><figcaption>CameraInfo</figcaption><div data-stream="info" class="muted">ожидание</div></figure>
      </div>
      <div class="camera-details">
        <div data-field="pose">Поза: —</div>
        <div data-field="stamp">Метка: —</div>
        <div data-field="stale"></div>
      </div>
    `;
    const title = card.querySelector('.camera-title');
    if (title) {
      title.textContent = `${cameraId}${meta.description ? ` — ${meta.description}` : ''}`;
    }
    dom.cameras.appendChild(card);
    return card;
  }

  function emptyCameraState(cameraId, meta = {}) {
    return {
      id: cameraId,
      available: Boolean(meta.available),
      enabled: Boolean(meta.enabled),
      points_enabled: Boolean(meta.points_enabled),
      description: String(meta.description || ''),
      rgb: { loaded: false, stamp: 0, width: 0, height: 0, data_url_length: 0 },
      depth: { loaded: false, stamp: 0, width: 0, height: 0, finite: 0, min: 0, max: 0 },
      points: { loaded: false, stamp: 0, count: 0, finite: 0 },
      info: { loaded: false, stamp: 0, width: 0, height: 0, k: [] },
      pose: { loaded: false, position: [], quaternion: [], frame_id: '', stamp: 0 },
    };
  }

  function applyCameraList(data) {
    const cameras = Array.isArray(data.cameras) ? data.cameras : [];
    const seen = new Set();
    cameras.forEach((meta) => {
      const cameraId = String(meta.id || '');
      if (!cameraId) return;
      seen.add(cameraId);
      if (!state.cameras[cameraId]) {
        state.cameras[cameraId] = emptyCameraState(cameraId, meta);
      } else {
        Object.assign(state.cameras[cameraId], {
          available: Boolean(meta.available),
          enabled: Boolean(meta.enabled),
          points_enabled: Boolean(meta.points_enabled),
          description: String(meta.description || ''),
        });
      }
      ensureCameraCard(cameraId, meta);
      startCameraStreams(cameraId);
    });
    Object.keys(state.cameras).forEach((cameraId) => {
      if (!seen.has(cameraId)) {
        stopCameraStreams(cameraId);
        delete state.cameras[cameraId];
        const card = document.querySelector(`[data-camera="${cameraId}"]`);
        if (card) card.remove();
      }
    });
    pollCameraPoses();
  }

  function cameraCardFor(cameraId) {
    return ensureCameraCard(cameraId, state.cameras[cameraId] || {});
  }

  function updateCameraDom(cameraId) {
    const camera = state.cameras[cameraId];
    const card = cameraCardFor(cameraId);
    if (!camera || !card) return;
    card.dataset.stale = state.stale ? 'true' : 'false';
    const title = card.querySelector('.camera-title');
    if (title) {
      title.textContent = `${cameraId}${camera.description ? ` — ${camera.description}` : ''}`;
    }
    const info = card.querySelector('[data-stream="info"]');
    if (info) {
      info.textContent = camera.info.loaded
        ? `${camera.info.width}×${camera.info.height}, K=[${(camera.info.k || []).slice(0, 4).map((v) => Number(v).toFixed(1)).join(', ')}…]`
        : 'CameraInfo: ожидание';
    }
    const pose = card.querySelector('[data-field="pose"]');
    if (pose) {
      pose.textContent = camera.pose.loaded
        ? `Поза (${camera.pose.frame_id || 'world'}): x=${Number(camera.pose.position[0]).toFixed(3)}, y=${Number(camera.pose.position[1]).toFixed(3)}, z=${Number(camera.pose.position[2]).toFixed(3)}`
        : 'Поза: ожидание';
    }
    const stamp = card.querySelector('[data-field="stamp"]');
    if (stamp) {
      stamp.textContent =
        `Метка: RGB ${Number(camera.rgb.stamp || 0).toFixed(2)} с, глубина ${Number(camera.depth.stamp || 0).toFixed(2)} с, точки ${Number(camera.points.stamp || 0).toFixed(2)} с`;
    }
    const stale = card.querySelector('[data-field="stale"]');
    if (stale) {
      stale.innerHTML = state.stale
        ? `<span class="stale-mark">Данные устаревшие: ${state.stale_reason || 'нет связи'}</span>`
        : '';
    }
  }

  function updateCamerasDom() {
    Object.keys(state.cameras).forEach(updateCameraDom);
  }

  function updateTrajectoryDom() {
    if (dom.trajectorySummary) {
      const preview = state.preview;
      if (preview && preview.visible) {
        dom.trajectorySummary.textContent =
          `Предпросмотр плана: ${preview.trajectory_id}, точек ${preview.point_count}, ` +
          `формат ${preview.source_format || 'plan'}, исполнение из интерфейса не выполняется`;
      } else {
        dom.trajectorySummary.textContent = 'Траектория не выбрана';
      }
    }
  }

  function updateUI() {
    updateConnectionDom();
    updateControlsDom();
    updateModelsDom();
    updateTimeDom();
    updateObjectsDom();
    updateCamerasDom();
    updateTrajectoryDom();
  }

  async function requestSnapshot(reason = 'manual') {
    if (state.connection === 'disconnected') {
      return false;
    }
    state.snapshot_requests += 1;
    state.last_snapshot_reason = String(reason || 'manual');
    state.snapshotRunning = true;
    try {
      const status = await apiFetch('GET', '/api/v1/simulation/status', null, { silent: true });
      applySimulation(status);
      const objectsData = await apiFetch('GET', '/api/v1/simulation/objects', null, { silent: true });
      applyObjects(objectsData);
      let camerasData = null;
      try {
        camerasData = await apiFetch('GET', '/api/v1/cameras', null, { silent: true });
      } catch (error) {
        recordError(error);
      }
      if (camerasData) applyCameraList(camerasData);
      state.api_connected = true;
      if (state.gzweb_status === 'ready') {
        state.connection = 'connected';
        state.stale = false;
        state.stale_reason = '';
      }
      setMessage(`Снимок сцены получен (${reason})`);
      updateUI();
      refreshTrajectories(false);
      return true;
    } catch (error) {
      recordError(error);
      state.api_connected = false;
      state.stale = true;
      state.stale_reason = String(error && error.message ? error.message : error);
      setMessage(state.stale_reason, true);
      updateUI();
      scheduleSnapshotRetry();
      return false;
    } finally {
      state.snapshotRunning = false;
    }
  }

  function scheduleSnapshotRetry() {
    if (ui.snapshotRetryTimer) return;
    ui.snapshotRetryTimer = setTimeout(() => {
      ui.snapshotRetryTimer = null;
      if (state.gzweb_status === 'ready' && (state.stale || state.connection !== 'connected')) {
        state.connection = 'recovering';
        updateUI();
        requestSnapshot('recovered');
      }
    }, 1000);
  }

  function applySimulation(data) {
    if (!data || typeof data !== 'object') return;
    const source = data.status && typeof data.status === 'object' ? data.status : data;
    const sim = state.simulation;
    const keys = [
      'paused', 'sim_time', 'speed_factor', 'revision', 'epoch', 'consistent',
      'stale', 'mode', 'bridge_state', 'world_name', 'in_simulation',
    ];
    keys.forEach((key) => {
      if (source[key] !== undefined) sim[key] = source[key];
    });
    if (data.motion && typeof data.motion === 'object') {
      sim.motion_state = String(data.motion.state || sim.motion_state || '');
    }
  }

  function applyObjects(data) {
    const items = Array.isArray(data.objects) ? data.objects : [];
    const next = {};
    items.forEach((item) => {
      if (!item || !item.id) return;
      const id = String(item.id);
      next[id] = {
        ...item,
        id,
        draggable: !item.is_static && !item.attached,
        scene_present: false,
      };
    });
    const root = sceneRoot();
    Object.keys(next).forEach((id) => {
      const obj = next[id];
      obj.scene_present = Boolean(root && obj.gazebo_name && root.getObjectByName(obj.gazebo_name));
    });
    state.objects = next;
    if (state.selected_object && !state.objects[state.selected_object]) {
      state.selected_object = null;
    }
  }

  async function runSimulationAction(action) {
    if (!state.api_connected || state.stale || state.connection !== 'connected') {
      const result = failure(
        'NO_CONNECTION',
        'Связь потеряна: команда не отправлена и не поставлена в очередь',
      );
      setMessage(result.message, true);
      updateUI();
      return result;
    }
    try {
      const body = action === 'step' ? { steps: 1 } : undefined;
      const data = await apiFetch('POST', `/api/v1/simulation/${action}`, body);
      state.mutation_count += 1;
      state.mutations.push({ action: `simulation_${action}`, status: 200 });
      if (state.mutations.length > 200) state.mutations.shift();
      state.pending_mutations = 0;
      applySimulation(data);
      state.last_mutation = {
        action: `simulation_${action}`,
        id: '',
        before_revision: state.simulation.revision,
        after_revision: state.simulation.revision,
        before_epoch: state.simulation.epoch,
        after_epoch: state.simulation.epoch,
        token_confirmed: true,
        consistent: Boolean(state.simulation.consistent),
        message: String(data.message || 'Операция симуляции выполнена'),
      };
      setMessage(state.last_mutation.message);
      if (action === 'reset') {
        await requestSnapshot('reset');
      } else {
        updateUI();
      }
      return { success: true, code: String(data.code || 'OK'), message: state.last_mutation.message };
    } catch (error) {
      recordError(error);
      const result = failure(
        error && error.code ? error.code : 'SIMULATION_ERROR',
        error && error.message ? error.message : 'Операция симуляции отклонена',
      );
      setMessage(result.message, true);
      if (String(result.code).startsWith('STALE_')) {
        await requestSnapshot('stale');
      }
      updateUI();
      return result;
    }
  }

  async function setSimulationSpeed() {
    if (!state.api_connected || state.stale || state.connection !== 'connected') {
      const result = failure(
        'NO_CONNECTION',
        'Связь потеряна: команда скорости не отправлена и не поставлена в очередь',
      );
      setMessage(result.message, true);
      return result;
    }
    const input = document.getElementById('speed-input');
    const value = Number(input ? input.value : NaN);
    if (!Number.isFinite(value) || value <= 0) {
      const result = failure('INVALID_SPEED_FACTOR', 'Скорость должна быть положительным числом');
      setMessage(result.message, true);
      return result;
    }
    try {
      const data = await apiFetch('POST', '/api/v1/simulation/speed', { speed_factor: value });
      state.mutation_count += 1;
      state.mutations.push({ action: 'simulation_speed', status: 200 });
      applySimulation(data);
      state.last_mutation = {
        action: 'simulation_speed',
        id: '',
        before_revision: state.simulation.revision,
        after_revision: state.simulation.revision,
        before_epoch: state.simulation.epoch,
        after_epoch: state.simulation.epoch,
        token_confirmed: true,
        consistent: Boolean(state.simulation.consistent),
        message: String(data.message || 'Скорость симуляции изменена'),
      };
      setMessage(state.last_mutation.message);
      updateUI();
      return { success: true, code: 'OK', message: state.last_mutation.message };
    } catch (error) {
      recordError(error);
      const result = failure(
        error && error.code ? error.code : 'SIMULATION_ERROR',
        error && error.message ? error.message : 'Скорость симуляции отклонена',
      );
      setMessage(result.message, true);
      updateUI();
      return result;
    }
  }

  function baseObject() {
    const root = sceneRoot();
    if (!root) return null;
    return root.getObjectByName('iiwa7') || null;
  }

  function planningToWorld(position) {
    const base = baseObject();
    const vector = new THREE.Vector3(position[0], position[1], position[2]);
    if (base) {
      base.updateMatrixWorld(true);
      const basePos = new THREE.Vector3();
      const baseQuat = new THREE.Quaternion();
      const baseScale = new THREE.Vector3();
      base.matrixWorld.decompose(basePos, baseQuat, baseScale);
      vector.applyQuaternion(baseQuat).add(basePos);
    }
    return vector;
  }

  function worldToPlanning(worldVector) {
    const base = baseObject();
    if (!base) return worldVector.clone();
    base.updateMatrixWorld(true);
    const basePos = new THREE.Vector3();
    const baseQuat = new THREE.Quaternion();
    const baseScale = new THREE.Vector3();
    base.matrixWorld.decompose(basePos, baseQuat, baseScale);
    return worldVector.clone().sub(basePos).applyQuaternion(baseQuat.clone().invert());
  }

  function describeProtected(id) {
    const text = `Объект '${id}' закреплён: перемещение запрещено`;
    return failure('OBJECT_PROTECTED', text);
  }

  async function moveObject(objectId, pose, options = {}) {
    const id = String(objectId || '').trim();
    // Проверка связи до любых проверок: в разрыве мутация не ставится в очередь.
    if (state.connection !== 'connected' || !state.api_connected || state.stale) {
      return failure(
        'NO_CONNECTION',
        'Связь потеряна: перемещение не отправлено и не поставлено в очередь',
      );
    }
    const protectedNames = new Set(ui.protectedNames);
    const protectedPrefixes = ['link', 'camera_', 'd455_', 'collaborative_'];
    const isProtectedId = protectedNames.has(id) ||
      id === 'base' ||
      protectedPrefixes.some((prefix) => id.startsWith(prefix));
    const obj = state.objects[id];
    if (!obj) {
      if (isProtectedId) {
        state.object_protected_attempts += 1;
        const result = describeProtected(id);
        setMessage(result.message, true);
        updateUI();
        return result;
      }
      return failure('OBJECT_NOT_FOUND', `Объект '${id}' не найден в снимке сцены`);
    }
    if (obj.is_static || obj.attached || !obj.draggable) {
      state.object_protected_attempts += 1;
      const result = describeProtected(id);
      setMessage(result.message, true);
      updateUI();
      return result;
    }
    if (!pose || typeof pose !== 'object') {
      return failure('INVALID_POSE', 'Некорректная целевая поза объекта');
    }
    const numeric = ['x', 'y', 'z'];
    for (const key of numeric) {
      if (!Number.isFinite(Number(pose[key]))) {
        return failure('INVALID_POSE', `Координата позы '${key}' должна быть конечным числом`);
      }
    }
    const expectedRevision = options.expected_revision !== undefined
      ? Number(options.expected_revision)
      : Number(state.simulation.revision || 0);
    const expectedEpoch = options.expected_epoch !== undefined
      ? Number(options.expected_epoch)
      : Number(state.simulation.epoch || 0);
    if (!Number.isInteger(expectedRevision) || expectedRevision < 0) {
      return failure('INVALID_REQUEST', 'Ожидаемая ревизия сцены должна быть целым неотрицательным числом');
    }
    if (!Number.isInteger(expectedEpoch) || expectedEpoch < 0) {
      return failure('INVALID_REQUEST', 'Ожидаемая эпоха мира должна быть целым неотрицательным числом');
    }
    if (expectedEpoch && Number(state.simulation.epoch || 0) !== expectedEpoch) {
      const result = failure(
        'STALE_SCENE_EPOCH',
        `Эпоха мира устарела: ожидалась ${expectedEpoch}, текущая ${state.simulation.epoch}. Запрошен новый снимок.`,
      );
      setMessage(result.message, true);
      await requestSnapshot('stale_epoch');
      return result;
    }
    if (expectedRevision && Number(state.simulation.revision || 0) !== expectedRevision) {
      const result = failure(
        'STALE_SCENE_REVISION',
        `Ревизия сцены устарела: ожидалась ${expectedRevision}, текущая ${state.simulation.revision}. Запрошен новый снимок.`,
      );
      setMessage(result.message, true);
      await requestSnapshot('stale_revision');
      return result;
    }
    // Подтверждение токена по свежему снимку до отправки мутации.
    try {
      const preflight = await apiFetch('GET', '/api/v1/simulation/objects', null, { silent: true });
      const preRevision = Number(preflight.revision || 0);
      const preEpoch = Number(preflight.epoch || 0);
      if (expectedEpoch && preEpoch !== expectedEpoch) {
        const result = failure(
          'STALE_SCENE_EPOCH',
          `Эпоха мира устарела перед перемещением: ожидалась ${expectedEpoch}, текущая ${preEpoch}`,
        );
        setMessage(result.message, true);
        await requestSnapshot('stale_epoch');
        return result;
      }
      if (expectedRevision && preRevision !== expectedRevision) {
        const result = failure(
          'STALE_SCENE_REVISION',
          `Ревизия сцены устарела перед перемещением: ожидалась ${expectedRevision}, текущая ${preRevision}`,
        );
        setMessage(result.message, true);
        await requestSnapshot('stale_revision');
        return result;
      }
    } catch (error) {
      return failure(
        error && error.code ? error.code : 'API_UNAVAILABLE',
        error && error.message ? error.message : 'Не удалось подтвердить ревизию сцены',
      );
    }
    const euler = obj.pose && obj.pose.orientation && obj.pose.orientation.euler_rad
      ? obj.pose.orientation.euler_rad
      : { a: 0, b: 0, c: 0 };
    const requestPose = {
      x: Number(pose.x),
      y: Number(pose.y),
      z: Number(pose.z),
      a: pose.a !== undefined ? Number(pose.a) : Number(euler.a || 0),
      b: pose.b !== undefined ? Number(pose.b) : Number(euler.b || 0),
      c: pose.c !== undefined ? Number(pose.c) : Number(euler.c || 0),
    };
    const body = {
      id,
      shape: obj.shape,
      dimensions: obj.dimensions,
      pose: requestPose,
      is_static: false,
      replace: false,
    };
    state.pending_mutations += 1;
    try {
      const response = await apiFetch(
        'PUT',
        `/api/v1/simulation/objects/${encodeURIComponent(id)}`,
        body,
        { silent: true },
      );
      const afterRevision = Number(response.revision ?? 0);
      const afterEpoch = Number(response.epoch ?? 0);
      const tokenOk = (!expectedRevision || afterRevision === expectedRevision + 1) &&
        (!expectedEpoch || afterEpoch === expectedEpoch);
      if (!tokenOk) {
        state.stale = true;
        state.stale_reason = 'Ревизия или эпоха изменились при подтверждении объекта';
        setMessage(state.stale_reason, true);
        await requestSnapshot('token_mismatch');
        return failure(
          'STALE_SCENE_REVISION',
          `Подтверждение ревизии/эпохи не совпало: получено ${afterRevision}/${afterEpoch}`,
        );
      }
      await requestSnapshot('object_move_confirm');
      const confirmed = state.objects[id];
      const targetDistance = confirmed && confirmed.pose && confirmed.pose.position
        ? Math.sqrt(
          Math.pow(Number(confirmed.pose.position.x) - requestPose.x, 2) +
          Math.pow(Number(confirmed.pose.position.y) - requestPose.y, 2) +
          Math.pow(Number(confirmed.pose.position.z) - requestPose.z, 2),
        )
        : Infinity;
      if (!confirmed || targetDistance > 0.02 || confirmed.attached) {
        return failure(
          'CONFIRMATION_FAILED',
          'Новая поза объекта не подтверждена снимком Planning Scene',
        );
      }
      state.mutation_count += 1;
      state.pending_mutations = Math.max(0, state.pending_mutations - 1);
      const message = String(
        response.message || 'Объект перемещён и согласован с Gazebo и Planning Scene',
      );
      state.last_mutation = {
        action: 'object_move',
        id,
        request_pose: requestPose,
        before_revision: expectedRevision,
        after_revision: afterRevision,
        before_epoch: expectedEpoch,
        after_epoch: afterEpoch,
        token_confirmed: true,
        consistent: Boolean(state.simulation.consistent),
        confirmed_pose: confirmed.pose,
        message,
      };
      state.mutations.push({
        action: 'object_move',
        id,
        revision: afterRevision,
        epoch: afterEpoch,
        status: 200,
      });
      if (state.mutations.length > 200) state.mutations.shift();
      setMessage(message);
      updateUI();
      return {
        success: true,
        code: 'OK',
        message,
        revision: afterRevision,
        epoch: afterEpoch,
        token_confirmed: true,
      };
    } catch (error) {
      recordError(error);
      const result = failure(
        error && error.code ? error.code : 'OBJECT_MOVE_FAILED',
        error && error.message ? error.message : 'Не удалось переместить объект',
      );
      setMessage(result.message, true);
      updateUI();
      return result;
    } finally {
      state.pending_mutations = Math.max(0, state.pending_mutations - 1);
    }
  }

  function entityRootName(object3d) {
    if (!object3d) return '';
    let current = object3d;
    const root = sceneRoot();
    while (current && current.parent && current.parent !== root) {
      current = current.parent;
    }
    return current ? String(current.name || '') : '';
  }

  function objectIdForSceneName(name) {
    const found = Object.values(state.objects).find((item) => item.gazebo_name === name);
    return found ? String(found.id) : '';
  }

  function pickAt(clientX, clientY) {
    const root = sceneRoot();
    const camera = getSceneCamera();
    const controls = getSceneControls();
    const sceneObject = ui.sm && ui.sm.scene ? ui.sm.scene : null;
    if (!root || !camera) return null;
    const canvas = root && sceneObject && sceneObject.renderer
      ? sceneObject.renderer.domElement
      : document.querySelector('#gz-scene canvas');
    if (!canvas) return null;
    const rect = canvas.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return null;
    const ndc = {
      x: ((clientX - rect.left) / rect.width) * 2 - 1,
      y: -((clientY - rect.top) / rect.height) * 2 + 1,
    };
    const raycaster = new THREE.Raycaster();
    raycaster.setFromCamera(ndc, camera);
    root.updateMatrixWorld(true);
    const hits = raycaster.intersectObjects(root.children, true);
    for (const hit of hits) {
      if (!hit.object || hit.object.visible === false) continue;
      const topName = entityRootName(hit.object);
      if (!topName || topName === 'grid' || topName === 'sun') continue;
      const objectId = objectIdForSceneName(topName);
      const obj = objectId ? state.objects[objectId] : null;
      const allowed = Boolean(obj && !obj.is_static && !obj.attached);
      return {
        hit,
        topName,
        objectId,
        allowed,
        point: hit.point,
        ndc,
        rect,
        camera,
        controls,
      };
    }
    return null;
  }

  function screenPointForWorld(worldPoint) {
    const camera = getSceneCamera();
    const sceneObject = ui.sm && ui.sm.scene ? ui.sm.scene : null;
    const canvas = sceneObject && sceneObject.renderer
      ? sceneObject.renderer.domElement
      : document.querySelector('#gz-scene canvas');
    if (!camera || !canvas) return null;
    const rect = canvas.getBoundingClientRect();
    const projected = worldPoint.clone().project(camera);
    const x = rect.left + (projected.x + 1) * 0.5 * rect.width;
    const y = rect.top + (1 - (projected.y + 1) * 0.5) * rect.height;
    const visible = projected.z >= -1 && projected.z <= 1 &&
      x >= rect.left && x <= rect.left + rect.width &&
      y >= rect.top && y <= rect.top + rect.height;
    return { x, y, visible, ndc: [projected.x, projected.y, projected.z] };
  }

  function representativeWorldPoint(rootObject) {
    if (!rootObject) return null;
    rootObject.updateMatrixWorld(true);
    const candidates = [];
    rootObject.traverse((node) => {
      if (!node || !node.isMesh || !node.geometry) return;
      if (!node.geometry.boundingBox) node.geometry.computeBoundingBox();
      if (!node.geometry.boundingBox || node.geometry.boundingBox.isEmpty()) return;
      const box = new THREE.Box3().setFromObject(node);
      if (box.isEmpty()) return;
      const center = new THREE.Vector3();
      box.getCenter(center);
      const size = new THREE.Vector3();
      box.getSize(size);
      candidates.push({
        center,
        volume: Math.max(1e-9, size.x * size.y * size.z),
      });
    });
    if (!candidates.length) {
      const position = new THREE.Vector3();
      rootObject.getWorldPosition(position);
      return position;
    }
    candidates.sort((a, b) => b.volume - a.volume);
    return candidates[0].center;
  }

  function projectEntity(name) {
    const root = sceneRoot();
    if (!root || !name) return { x: 0, y: 0, visible: false };
    const object3d = root.getObjectByName(String(name));
    if (!object3d) return { x: 0, y: 0, visible: false };
    const point = representativeWorldPoint(object3d);
    if (!point) return { x: 0, y: 0, visible: false };
    return screenPointForWorld(point) || { x: 0, y: 0, visible: false };
  }

  function projectObject(id) {
    const obj = state.objects[id];
    if (!obj || !obj.gazebo_name) return { x: 0, y: 0, visible: false };
    return projectEntity(obj.gazebo_name);
  }

  function onPointerDownCapture(event) {
    if (event.button !== 0) return;
    if (!event.target || event.target.tagName !== 'CANVAS') return;
    const picked = pickAt(event.clientX, event.clientY);
    if (!picked) return;
    if (picked.allowed) {
      event.preventDefault();
      event.stopPropagation();
      const controls = getSceneControls();
      if (controls) controls.enabled = false;
      const object3d = rootObjectBySceneName(picked.topName);
      if (!object3d) return;
      const worldPos = new THREE.Vector3();
      object3d.getWorldPosition(worldPos);
      const plane = new THREE.Plane(new THREE.Vector3(0, 0, 1), -worldPos.z);
      const raycaster = new THREE.Raycaster();
      const canvasRect = picked.hit.rect || {
        left: 0, top: 0, width: window.innerWidth, height: window.innerHeight,
      };
      raycaster.setFromCamera(picked.ndc, picked.camera);
      const startHit = new THREE.Vector3();
      raycaster.ray.intersectPlane(plane, startHit);
      state.selected_object = picked.objectId;
      state.last_message = `Выбран объект '${picked.objectId}'`;
      setMessage(state.last_message);
      ui.drag = {
        id: picked.objectId,
        sceneName: picked.topName,
        root: object3d,
        originalPosition: object3d.position.clone(),
        plane,
        offset: startHit.clone().sub(worldPos),
        previewWorld: worldPos.clone(),
        startClient: [event.clientX, event.clientY],
        moved: false,
        previousPositionBeforeDrag: worldPos.clone(),
      };
      if (ui.dragTimer) clearInterval(ui.dragTimer);
      ui.dragTimer = setInterval(() => {
        if (ui.drag && ui.drag.root) {
          ui.drag.root.position.copy(ui.drag.previewWorld);
        }
      }, 16);
      updateUI();
    } else {
      state.object_protected_attempts += 1;
      const message = `Объект '${picked.topName}' закреплён: перемещение запрещено`;
      setMessage(message, true);
      updateUI();
    }
  }

  function rootObjectBySceneName(name) {
    const root = sceneRoot();
    if (!root) return null;
    return root.getObjectByName(String(name || '')) || null;
  }

  function onPointerMoveCapture(event) {
    if (!ui.drag) return;
    event.preventDefault();
    event.stopPropagation();
    const drag = ui.drag;
    const camera = getSceneCamera();
    const root = sceneRoot();
    if (!camera || !root) return;
    const sceneObject = ui.sm && ui.sm.scene ? ui.sm.scene : null;
    const canvas = sceneObject && sceneObject.renderer
      ? sceneObject.renderer.domElement
      : document.querySelector('#gz-scene canvas');
    if (!canvas) return;
    const rect = canvas.getBoundingClientRect();
    const ndc = {
      x: ((event.clientX - rect.left) / rect.width) * 2 - 1,
      y: -((event.clientY - rect.top) / rect.height) * 2 + 1,
    };
    const raycaster = new THREE.Raycaster();
    raycaster.setFromCamera(ndc, camera);
    const hitPoint = new THREE.Vector3();
    if (!raycaster.ray.intersectPlane(drag.plane, hitPoint)) return;
    const newWorld = hitPoint.add(drag.offset);
    drag.previewWorld.copy(newWorld);
    drag.root.position.copy(newWorld);
    drag.root.updateMatrixWorld(true);
    const distance = Math.hypot(
      event.clientX - drag.startClient[0],
      event.clientY - drag.startClient[1],
    );
    if (distance >= 2.0) drag.moved = true;
  }

  async function onPointerUpCapture(event) {
    if (!ui.drag) return;
    event.preventDefault();
    event.stopPropagation();
    const drag = ui.drag;
    ui.drag = null;
    if (ui.dragTimer) {
      clearInterval(ui.dragTimer);
      ui.dragTimer = null;
    }
    const controls = getSceneControls();
    if (controls) controls.enabled = true;
    if (!drag.moved) {
      return;
    }
    const planPosition = worldToPlanning(drag.previewWorld);
    const object = state.objects[drag.id];
    if (!object) return;
    const result = await moveObject(
      drag.id,
      {
        x: planPosition.x,
        y: planPosition.y,
        z: planPosition.z,
      },
      {},
    );
    if (!result || !result.success) {
      // Откат локального предпросмотра без повторной отправки мутации.
      drag.root.position.copy(drag.originalPosition);
      drag.root.updateMatrixWorld(true);
      updateUI();
    }
  }

  function createSceneManager() {
    if (ui.sm) {
      try {
        ui.sm.disconnect();
      } catch (_error) {
        // Старый экземпляр мог уже быть отключён сетью.
      }
      ui.sm = null;
    }
    if (!dom.container) return;
    dom.container.innerHTML = '';
    ui.readyHandledForSm = false;
    ui.smCreatedAt = Date.now();
    state.gzweb_status = 'connecting';
    try {
      ui.sm = new SceneManager({
        elementId: 'gz-scene',
        websocketUrl: ui.wsUrl,
      });
    } catch (error) {
      recordError(error);
      state.gzweb_status = 'error';
      scheduleReconnect();
    }
  }

  function resetView() {
    const sceneObject = ui.sm && ui.sm.scene ? ui.sm.scene : null;
    if (!sceneObject || !sceneObject.camera) return false;
    sceneObject.camera.position.set(2.4, -2.6, 1.9);
    if (sceneObject.controls && sceneObject.controls.target) {
      sceneObject.controls.target.set(-0.1, 0.0, 0.95);
      sceneObject.controls.update();
    }
    sceneObject.camera.up.set(0, 0, 1);
    sceneObject.camera.lookAt(new THREE.Vector3(-0.1, 0.0, 0.95));
    sceneObject.camera.updateMatrixWorld(true);
    state.camera = getCameraState();
    return true;
  }

  async function onSceneReady() {
    const recovering = ui.everReady;
    ui.everReady = true;
    state.gzweb_status = 'ready';
    state.connection = recovering ? 'recovering' : 'connecting';
    if (!recovering) {
      state.stale = true;
      state.stale_reason = 'Ожидание первого снимка';
      // Начальный обзор рабочего места: стол, робот и инструмент в кадре.
      resetView();
    }
    updateUI();
    await requestSnapshot(recovering ? 'reconnect' : 'initial');
    if (state.gzweb_status === 'ready' && state.api_connected) {
      state.connection = 'connected';
      state.stale = false;
      state.stale_reason = '';
      setMessage(recovering ? 'Связь восстановлена, снимок обновлён' : 'Сцена готова');
      updateUI();
    }
  }

  function pollScene() {
    if (!ui.sm) return;
    let status = 'disconnected';
    try {
      status = ui.sm.getConnectionStatus ? ui.sm.getConnectionStatus() : 'disconnected';
    } catch (_error) {
      status = 'disconnected';
    }
    state.gzweb_status = status;
    if (status === 'ready') {
      if (!ui.readyHandledForSm) {
        ui.readyHandledForSm = true;
        state.connection = ui.everReady ? 'recovering' : 'connecting';
        updateUI();
        onSceneReady();
      }
      return;
    }
    if (!ui.readyHandledForSm) {
      // Новый экземпляр ещё устанавливает соединение: не перезапускаем его
      // на каждом такте, пока идёт штатное открытие WebSocket.
      if (status === 'error' || Date.now() - ui.smCreatedAt > 5000) {
        scheduleReconnect();
      }
      return;
    }
    // Рабочий экземпляр потерял связь.
    if (status === 'error' || status === 'disconnected') {
      if (state.connection !== 'reconnecting' && state.connection !== 'disconnected') {
        handleConnectionLoss('Связь с Gzweb потеряна');
      } else if (!state.stale) {
        state.stale = true;
        state.stale_reason = 'Связь с Gzweb потеряна';
        updateUI();
      }
    }
  }

  function handleConnectionLoss(reason) {
    state.connection = 'disconnected';
    state.stale = true;
    state.stale_reason = String(reason || 'Связь потеряна');
    state.pending_mutations = 0;
    setMessage(`Связь потеряна: ${state.stale_reason}`, true);
    updateUI();
    scheduleReconnect();
  }

  function scheduleReconnect() {
    if (ui.stopping) return;
    if (state.connection !== 'reconnecting') {
      state.connection = 'reconnecting';
    }
    state.stale = true;
    if (!state.stale_reason) state.stale_reason = 'Связь потеряна';
    updateUI();
    if (ui.reconnectTimer) return;
    ui.reconnectTimer = setTimeout(() => {
      ui.reconnectTimer = null;
      if (ui.stopping) return;
      state.reconnect_attempts += 1;
      createSceneManager();
      connectTelemetry();
      Object.keys(state.cameras).forEach(startCameraStreams);
      updateUI();
    }, 1200);
  }

  function connectTelemetry() {
    if (ui.stopping) return;
    if (ui.telemetryWs) {
      try {
        ui.telemetryWs.onclose = null;
        ui.telemetryWs.close();
      } catch (_error) {
        // Сокет мог быть уже закрыт.
      }
      ui.telemetryWs = null;
    }
    const scheme = window.location.protocol === 'https:' ? 'wss' : 'ws';
    let socket;
    try {
      socket = new WebSocket(`${scheme}://${window.location.host}/api/v1/ws/telemetry`);
    } catch (_error) {
      setTimeout(connectTelemetry, CONFIG.camera_reconnect_ms);
      return;
    }
    ui.telemetryWs = socket;
    socket.onmessage = (event) => {
      try {
        const data = JSON.parse(event.data);
        if (data && data.type === 'telemetry') {
          if (data.simulation && typeof data.simulation === 'object') {
            applySimulation({ status: data.simulation });
          }
          if (data.motion && typeof data.motion === 'object') {
            state.simulation.motion_state = String(data.motion.state || '');
          }
          if (!state.stale) state.api_connected = true;
          updateTimeDom();
          updateConnectionDom();
        }
      } catch (error) {
        recordError(error);
      }
    };
    socket.onclose = () => {
      if (ui.telemetryWs === socket) ui.telemetryWs = null;
      if (!ui.stopping) setTimeout(connectTelemetry, CONFIG.camera_reconnect_ms);
    };
    socket.onerror = () => {
      try {
        socket.close();
      } catch (_error) {
        // Закрытие уже произошло.
      }
    };
  }

  function stopCameraStreams(cameraId) {
    ['rgb', 'depth', 'points', 'info'].forEach((stream) => {
      const key = `${cameraId}/${stream}`;
      const socket = ui.cameraSockets[key];
      if (socket) {
        try {
          socket.onclose = null;
          socket.close();
        } catch (_error) {
          // Сокет уже закрыт.
        }
        delete ui.cameraSockets[key];
      }
    });
    delete ui.cameraStreamsStarted[cameraId];
  }

  function startCameraStreams(cameraId) {
    if (ui.stopping) return;
    const camera = state.cameras[cameraId];
    if (!camera) return;
    if (!camera.enabled) {
      updateCameraDom(cameraId);
      return;
    }
    const streams = ['rgb', 'depth', 'points', 'info'];
    streams.forEach((stream) => {
      if (stream === 'points' && camera.points_enabled === false) return;
      const key = `${cameraId}/${stream}`;
      if (ui.cameraSockets[key]) return;
      const scheme = window.location.protocol === 'https:' ? 'wss' : 'ws';
      let socket;
      try {
        socket = new WebSocket(
          `${scheme}://${window.location.host}/api/v1/ws/cameras/${encodeURIComponent(cameraId)}/${stream}`,
        );
      } catch (_error) {
        setTimeout(() => startCameraStreams(cameraId), CONFIG.camera_reconnect_ms);
        return;
      }
      ui.cameraSockets[key] = socket;
      socket.onmessage = (event) => {
        try {
          const frame = JSON.parse(event.data);
          if (!frame || frame.type !== 'frame') return;
          applyCameraFrame(cameraId, stream, frame);
        } catch (error) {
          recordError(error);
        }
      };
      socket.onclose = () => {
        if (ui.cameraSockets[key] === socket) delete ui.cameraSockets[key];
        const card = document.querySelector(`[data-camera="${cameraId}"]`);
        if (card) card.dataset.stale = 'true';
        if (!ui.stopping && state.cameras[cameraId]) {
          setTimeout(() => startCameraStreams(cameraId), CONFIG.camera_reconnect_ms);
        }
      };
      socket.onerror = () => {
        try {
          socket.close();
        } catch (_error) {
          // Соединение уже закрыто.
        }
      };
    });
  }

  function drawDepthCanvas(cameraId, values, width, height) {
    const card = ensureCameraCard(cameraId, state.cameras[cameraId] || {});
    const canvas = card ? card.querySelector('[data-stream="depth"]') : null;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    const outW = canvas.width;
    const outH = canvas.height;
    const image = ctx.createImageData(outW, outH);
    let finite = 0;
    let minValue = Infinity;
    let maxValue = -Infinity;
    for (let y = 0; y < outH; y += 1) {
      for (let x = 0; x < outW; x += 1) {
        const srcX = Math.floor((x / outW) * width);
        const srcY = Math.floor((y / outH) * height);
        const index = srcY * width + srcX;
        const value = values[index];
        const offset = (y * outW + x) * 4;
        if (Number.isFinite(value) && value > 0) {
          finite += 1;
          minValue = Math.min(minValue, value);
          maxValue = Math.max(maxValue, value);
          const normalized = Math.max(0, Math.min(1, value / 4.0));
          const shade = Math.round(255 * (1.0 - normalized));
          image.data[offset] = shade;
          image.data[offset + 1] = shade;
          image.data[offset + 2] = shade;
          image.data[offset + 3] = 255;
        } else {
          image.data[offset] = 0;
          image.data[offset + 1] = 0;
          image.data[offset + 2] = 0;
          image.data[offset + 3] = 255;
        }
      }
    }
    ctx.putImageData(image, 0, 0);
    return { finite, min: Number.isFinite(minValue) ? minValue : 0, max: Number.isFinite(maxValue) ? maxValue : 0 };
  }

  function drawPointsCanvas(cameraId, values, width, height) {
    const card = ensureCameraCard(cameraId, state.cameras[cameraId] || {});
    const canvas = card ? card.querySelector('[data-stream="points"]') : null;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    const outW = canvas.width;
    const outH = canvas.height;
    ctx.clearRect(0, 0, outW, outH);
    ctx.fillStyle = '#0b0e12';
    ctx.fillRect(0, 0, outW, outH);
    const count = Math.floor(values.length / 3);
    let finite = 0;
    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    for (let i = 0; i < count; i += 1) {
      const x = values[i * 3];
      const y = values[i * 3 + 1];
      if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
      finite += 1;
      minX = Math.min(minX, x);
      maxX = Math.max(maxX, x);
      minY = Math.min(minY, y);
      maxY = Math.max(maxY, y);
    }
    if (finite > 0) {
      const spanX = Math.max(1e-3, maxX - minX);
      const spanY = Math.max(1e-3, maxY - minY);
      const step = Math.max(1, Math.floor(count / 4000));
      for (let i = 0; i < count; i += step) {
        const x = values[i * 3];
        const y = values[i * 3 + 1];
        const z = values[i * 3 + 2];
        if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
        const px = ((x - minX) / spanX) * (outW - 8) + 4;
        const py = (1 - (y - minY) / spanY) * (outH - 8) + 4;
        const shade = Math.max(60, Math.min(255, Math.round((z / 3.0) * 255)));
        ctx.fillStyle = `rgb(${shade}, ${Math.max(80, 255 - shade)}, 200)`;
        ctx.fillRect(px, py, 1, 1);
      }
    }
    return { finite, minX, maxX, minY, maxY };
  }

  function applyCameraFrame(cameraId, stream, frame) {
    const camera = state.cameras[cameraId];
    if (!camera) return;
    if (stream === 'rgb') {
      const card = ensureCameraCard(cameraId, camera);
      const img = card ? card.querySelector('[data-stream="rgb"]') : null;
      if (img && frame.data) {
        const source = `data:image/png;base64,${frame.data}`;
        img.src = source;
        img.dataset.loaded = 'true';
        camera.rgb = {
          loaded: true,
          stamp: Number(frame.stamp || 0),
          width: Number(frame.width || 0),
          height: Number(frame.height || 0),
          data_url_length: source.length,
          frame_id: String(frame.frame_id || ''),
          encoding: String(frame.encoding || ''),
        };
      }
    } else if (stream === 'depth') {
      const bytes = Uint8Array.from(atob(frame.data || ''), (char) => char.charCodeAt(0));
      const values = new Float32Array(bytes.buffer);
      const stats = drawDepthCanvas(cameraId, values, Number(frame.width || 0), Number(frame.height || 0));
      const card = ensureCameraCard(cameraId, camera);
      const canvas = card ? card.querySelector('[data-stream="depth"]') : null;
      if (canvas) canvas.dataset.loaded = 'true';
      camera.depth = {
        loaded: true,
        stamp: Number(frame.stamp || 0),
        width: Number(frame.width || 0),
        height: Number(frame.height || 0),
        finite: stats ? stats.finite : 0,
        min: stats ? stats.min : 0,
        max: stats ? stats.max : 0,
      };
    } else if (stream === 'points') {
      const bytes = Uint8Array.from(atob(frame.data || ''), (char) => char.charCodeAt(0));
      const values = new Float32Array(bytes.buffer);
      const stats = drawPointsCanvas(cameraId, values, Number(frame.width || 0), Number(frame.height || 0));
      const card = ensureCameraCard(cameraId, camera);
      const canvas = card ? card.querySelector('[data-stream="points"]') : null;
      if (canvas) canvas.dataset.loaded = 'true';
      camera.points = {
        loaded: true,
        stamp: Number(frame.stamp || 0),
        count: Math.floor(values.length / 3),
        finite: stats ? stats.finite : 0,
      };
    } else if (stream === 'info') {
      camera.info = {
        loaded: true,
        stamp: Number(frame.stamp || 0),
        width: Number(frame.width || 0),
        height: Number(frame.height || 0),
        frame_id: String(frame.frame_id || ''),
        distortion_model: String(frame.distortion_model || ''),
        k: Array.isArray(frame.k) ? frame.k.map(Number) : [],
        p: Array.isArray(frame.p) ? frame.p.map(Number) : [],
        d: Array.isArray(frame.d) ? frame.d.map(Number) : [],
      };
    }
    updateCameraDom(cameraId);
  }

  async function pollCameraPoses() {
    if (!state.api_connected && state.connection !== 'connected') return;
    const ids = Object.keys(state.cameras);
    for (const cameraId of ids) {
      try {
        const data = await apiFetch(
          'GET',
          `/api/v1/cameras/${encodeURIComponent(cameraId)}/pose?parent_frame=world`,
          null,
          { silent: true },
        );
        const camera = state.cameras[cameraId];
        if (!camera) continue;
        const position = data.position || {};
        const quaternion = (data.orientation && data.orientation.quaternion) || {};
        camera.pose = {
          loaded: true,
          frame_id: String(data.child_frame || data.frame_id || ''),
          parent_frame: String(data.parent_frame || 'world'),
          position: [Number(position.x || 0), Number(position.y || 0), Number(position.z || 0)],
          quaternion: [
            Number(quaternion.x || 0), Number(quaternion.y || 0),
            Number(quaternion.z || 0), Number(quaternion.w || 1),
          ],
          stamp: Number(data.stamp || 0),
        };
        updateCameraDom(cameraId);
      } catch (error) {
        // Ошибка позы не считается мутацией; при потере API помечаем состояние.
        if (String(error && error.code) === 'API_UNAVAILABLE') {
          state.api_connected = false;
        }
      }
    }
  }

  function drawTrajectoryPlot(sampledJoints) {
    const canvas = dom.trajectoryPlot;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    const width = canvas.width;
    const height = canvas.height;
    ctx.clearRect(0, 0, width, height);
    ctx.fillStyle = '#101419';
    ctx.fillRect(0, 0, width, height);
    if (!sampledJoints || sampledJoints.length < 2) {
      ctx.fillStyle = '#9aa6b2';
      ctx.font = '12px sans-serif';
      ctx.fillText('Нет точек для предпросмотра', 12, 24);
      return;
    }
    const colors = ['#58a6ff', '#4ec27a', '#e6b450', '#ff6b6b', '#b18cff', '#45c8d8', '#ff9f6b'];
    for (let joint = 0; joint < 7; joint += 1) {
      let min = Infinity;
      let max = -Infinity;
      sampledJoints.forEach((row) => {
        const value = Number(row[joint] || 0);
        min = Math.min(min, value);
        max = Math.max(max, value);
      });
      const span = Math.max(1e-6, max - min);
      ctx.strokeStyle = colors[joint];
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      sampledJoints.forEach((row, index) => {
        const x = 10 + (index / Math.max(1, sampledJoints.length - 1)) * (width - 20);
        const y = height - 12 - ((Number(row[joint] || 0) - min) / span) * (height - 24);
        if (index === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }
  }

  function removePreviewLine() {
    const root = sceneRoot();
    if (!root) return;
    const old = root.getObjectByName('viewer_plan_preview');
    if (old) {
      root.remove(old);
      if (old.geometry) old.geometry.dispose();
      if (old.material) old.material.dispose();
    }
  }

  async function buildPreviewForTrajectory(trajectoryId) {
    const recordResponse = await apiFetch(
      'GET',
      `/api/v1/trajectories/${encodeURIComponent(trajectoryId)}`,
      null,
      { silent: true },
    );
    const record = recordResponse.trajectory || {};
    const waypoints = Array.isArray(record.waypoints) ? record.waypoints : [];
    if (!waypoints.length) {
      throw failure('TRAJECTORY_EMPTY', 'В выбранной траектории нет точек для предпросмотра');
    }
    const sampleIndices = [];
    const maxSamples = 14;
    if (waypoints.length <= maxSamples) {
      for (let i = 0; i < waypoints.length; i += 1) sampleIndices.push(i);
    } else {
      for (let i = 0; i < maxSamples; i += 1) {
        sampleIndices.push(Math.round((i * (waypoints.length - 1)) / (maxSamples - 1)));
      }
    }
    const uniqueIndices = [...new Set(sampleIndices)];
    const sampledJoints = [];
    const previewWorldPoints = [];
    for (const index of uniqueIndices) {
      const positions = waypoints[index].positions || [];
      if (positions.length < 7) continue;
      const fk = await apiFetch(
        'POST',
        '/api/v1/kinematics/fk',
        { joints: positions.map(Number), link_name: 'tcp', frame_id: 'world' },
        { silent: true },
      );
      sampledJoints.push(positions.map(Number));
      if (fk.position) {
        previewWorldPoints.push(
          planningToWorld([Number(fk.position.x), Number(fk.position.y), Number(fk.position.z)]),
        );
      }
    }
    removePreviewLine();
    let inScene = false;
    const root = sceneRoot();
    if (root && previewWorldPoints.length >= 2 && THREE && THREE.Line) {
      const geometry = new THREE.BufferGeometry().setFromPoints(previewWorldPoints);
      const material = new THREE.LineBasicMaterial({ color: 0xffcc33 });
      const line = new THREE.Line(geometry, material);
      line.name = 'viewer_plan_preview';
      root.add(line);
      inScene = true;
    }
    state.preview = {
      trajectory_id: String(trajectoryId),
      visible: previewWorldPoints.length >= 2,
      point_count: previewWorldPoints.length,
      in_scene: inScene,
      source_format: String(record.source_format || 'plan'),
      waypoint_count: waypoints.length,
      execution_authorized: Boolean(record.execution_authorized),
      motion_executed: false,
      sampled_joints: sampledJoints,
    };
    drawTrajectoryPlot(sampledJoints);
    updateTrajectoryDom();
    return state.preview;
  }

  async function refreshTrajectories(force = false) {
    if (ui.trajectoryLoading) return state.preview;
    ui.trajectoryLoading = true;
    try {
      const data = await apiFetch('GET', '/api/v1/trajectories?limit=20', null, { silent: true });
      const items = Array.isArray(data.trajectories) ? data.trajectories : [];
      state.trajectories = items;
      const signature = items.map((item) => `${item.id}:${item.waypoint_count}:${item.valid}`).join('|');
      const newestId = items.length ? String(items[items.length - 1].id) : '';
      if (newestId !== ui.lastTopTrajectoryId) {
        ui.lastTopTrajectoryId = newestId;
        ui.selectedByUser = false;
      }
      if (newestId && (!ui.selectedByUser || !items.some((item) => String(item.id) === ui.selectedTrajectoryId))) {
        ui.selectedTrajectoryId = newestId;
      }
      if (dom.trajectorySelect) {
        dom.trajectorySelect.innerHTML = '';
        if (!items.length) {
          const option = document.createElement('option');
          option.value = '';
          option.textContent = 'Нет сохранённых траекторий';
          dom.trajectorySelect.appendChild(option);
          ui.selectedTrajectoryId = '';
        } else {
          [...items].reverse().forEach((item) => {
            const option = document.createElement('option');
            option.value = String(item.id);
            option.textContent = `${item.id} (${item.waypoint_count} точек, ${item.source_format || 'plan'})`;
            dom.trajectorySelect.appendChild(option);
          });
          dom.trajectorySelect.value = ui.selectedTrajectoryId || newestId;
        }
      }
      const targetId = ui.selectedTrajectoryId || (items[0] ? String(items[0].id) : '');
      if (targetId) {
        const samePreview = state.preview && state.preview.trajectory_id === targetId;
        if (force || !samePreview || signature !== ui.trajectorySignature) {
          try {
            await buildPreviewForTrajectory(targetId);
          } catch (error) {
            recordError(error);
            setMessage(String(error && error.message ? error.message : error), true);
          }
        }
      } else if (force || state.preview) {
        state.preview = null;
        removePreviewLine();
        drawTrajectoryPlot([]);
        updateTrajectoryDom();
      }
      ui.trajectorySignature = signature;
      return state.preview;
    } catch (error) {
      recordError(error);
      return state.preview;
    } finally {
      ui.trajectoryLoading = false;
    }
  }

  function selectTrajectory(trajectoryId) {
    ui.selectedByUser = true;
    ui.selectedTrajectoryId = String(trajectoryId || '');
    refreshTrajectories(true);
  }

  async function pollStatus() {
    if (ui.statusPollBusy) return;
    ui.statusPollBusy = true;
    try {
      if (state.connection === 'disconnected') return;
      const data = await apiFetch('GET', '/api/v1/simulation/status', null, { silent: true });
      applySimulation(data);
      if (state.connection === 'connected' && state.api_connected) {
        if (state.stale && !state.snapshotRunning) {
          state.stale = false;
          state.stale_reason = '';
        }
      }
      updateTimeDom();
      updateConnectionDom();
    } catch (error) {
      if (String(error && error.code) === 'API_UNAVAILABLE') {
        state.api_connected = false;
        if (!state.stale) {
          state.stale = true;
          state.stale_reason = 'API /api/v1 недоступен';
          updateUI();
        }
      }
    } finally {
      ui.statusPollBusy = false;
    }
  }

  function sceneTick() {
    if (ui.sceneTickBusy) return;
    ui.sceneTickBusy = true;
    try {
      updateSceneModels();
      state.camera = getCameraState();
      updateModelsDom();
      updateObjectsDom();
      updateCameraDomStale();
    } finally {
      ui.sceneTickBusy = false;
    }
  }

  function updateCameraDomStale() {
    Object.keys(state.cameras).forEach((cameraId) => {
      const card = document.querySelector(`[data-camera="${cameraId}"]`);
      if (!card) return;
      card.dataset.stale = state.stale ? 'true' : 'false';
      const stale = card.querySelector('[data-field="stale"]');
      if (stale) {
        stale.innerHTML = state.stale
          ? `<span class="stale-mark">Данные устаревшие: ${state.stale_reason || 'нет связи'}</span>`
          : '';
      }
    });
  }

  function bindControls() {
    const bind = (id, handler) => {
      const element = document.getElementById(id);
      if (element) element.addEventListener('click', handler);
    };
    bind('btn-pause', () => runSimulationAction('pause'));
    bind('btn-resume', () => runSimulationAction('resume'));
    bind('btn-step', () => runSimulationAction('step'));
    bind('btn-reset', () => runSimulationAction('reset'));
    bind('btn-speed', () => setSimulationSpeed());
    bind('btn-snapshot', () => requestSnapshot('manual'));
    bind('btn-refresh-trajectories', () => refreshTrajectories(true));
    bind('btn-reset-view', () => resetView());
    if (dom.trajectorySelect) {
      dom.trajectorySelect.addEventListener('change', () => {
        selectTrajectory(dom.trajectorySelect.value);
      });
    }
    if (dom.container) {
      dom.container.addEventListener('pointerdown', onPointerDownCapture, true);
    }
    window.addEventListener('pointermove', onPointerMoveCapture, true);
    window.addEventListener('pointerup', onPointerUpCapture, true);
  }

  window.__viewer = {
    state,
    getState: cloneState,
    getCameraState,
    requestSnapshot,
    refreshTrajectories: () => refreshTrajectories(true),
    moveObject,
    projectObject,
    projectEntity,
    selectTrajectory,
    resetView,
    simulateDisconnect: () => handleConnectionLoss('Принудительный разрыв для проверки'),
  };

  async function init() {
    try {
      const response = await fetch('/viewer/config.json', { cache: 'no-store' });
      if (response.ok) {
        const config = await response.json();
        CONFIG.websocket_path = config.websocket_path || CONFIG.websocket_path;
        CONFIG.status_poll_ms = Number(config.status_poll_ms || CONFIG.status_poll_ms);
        CONFIG.trajectory_poll_ms = Number(config.trajectory_poll_ms || CONFIG.trajectory_poll_ms);
        CONFIG.camera_reconnect_ms = Number(config.camera_reconnect_ms || CONFIG.camera_reconnect_ms);
      }
    } catch (error) {
      recordError(error);
    }
    const scheme = window.location.protocol === 'https:' ? 'wss' : 'ws';
    ui.wsUrl = `${scheme}://${window.location.host}${CONFIG.websocket_path}`;
    bindControls();
    createSceneManager();
    connectTelemetry();
    setInterval(pollScene, 200);
    setInterval(sceneTick, 250);
    setInterval(pollStatus, Math.max(200, CONFIG.status_poll_ms));
    setInterval(pollCameraPoses, 1500);
    setInterval(() => refreshTrajectories(false), Math.max(500, CONFIG.trajectory_poll_ms));
    updateUI();
  }

  init().catch((error) => {
    recordError(error);
    setMessage(`Ошибка инициализации: ${error}`, true);
  });
})();
