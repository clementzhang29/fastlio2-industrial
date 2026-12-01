(() => {
  "use strict";

  const REFRESH_INTERVAL_MS = 1000;
  const RETRY_INTERVAL_MS = 1800;
  const REQUEST_TIMEOUT_MS = 6000;

  const COMMANDS = {
    "prepare-landing": {
      path: "/api/commands/prepare-landing",
      confirm: "确认向接驳柜发送降落准备请求？",
      pending: "正在请求降落准备...",
    },
    "unload-complete": {
      path: "/api/commands/unload-complete",
      confirm: "确认货物已经释放，并通知接驳柜卸货完成？",
      pending: "正在通知卸货完成...",
    },
    "clear-controls": {
      path: "/api/commands/clear-controls",
      confirm: "确认清除 40001 和 40002 无人机控制位？",
      pending: "正在清除控制位...",
    },
    reconnect: {
      path: "/api/commands/reconnect",
      confirm: "确认重新建立 Modbus TCP 连接？",
      pending: "正在重新连接...",
    },
  };

  const API_STATUS = "/api/status";
  const API_SIMULATOR_REGISTER = "/api/simulator/register";
  const API_SIMULATOR_RESET = "/api/simulator/reset";

  const elements = {
    modeBadge: document.querySelector("#mode-badge"),
    connectionBadge: document.querySelector("#connection-badge"),
    connectionText: document.querySelector("#connection-text"),
    target: document.querySelector("#target-value"),
    unitId: document.querySelector("#unit-id-value"),
    updated: document.querySelector("#updated-value"),
    dataAge: document.querySelector("#data-age-value"),
    refreshState: document.querySelector("#refresh-state"),
    registerBody: document.querySelector("#register-body"),
    simulatorPanel: document.querySelector("#simulator-panel"),
    registerForm: document.querySelector("#register-form"),
    registerAddress: document.querySelector("#register-address"),
    registerValue: document.querySelector("#register-value"),
    simulatorReset: document.querySelector("#simulator-reset"),
    toast: document.querySelector("#result-toast"),
    metrics: {
      40003: document.querySelector("#metric-landing"),
      40004: document.querySelector("#metric-elevator"),
      40010: document.querySelector("#metric-fault"),
      40014: document.querySelector("#metric-ack"),
    },
  };

  let refreshTimer = null;
  let refreshRunning = false;
  let actionRunning = false;
  let toastTimer = null;
  let apiOffline = false;

  async function requestJson(path, options = {}) {
    const controller = new AbortController();
    const timeout = window.setTimeout(() => controller.abort(), REQUEST_TIMEOUT_MS);
    const requestOptions = {
      method: options.method || "GET",
      cache: "no-store",
      credentials: "same-origin",
      headers: { Accept: "application/json", ...(options.headers || {}) },
      signal: controller.signal,
    };
    if (Object.prototype.hasOwnProperty.call(options, "body")) {
      requestOptions.body = JSON.stringify(options.body);
      requestOptions.headers["Content-Type"] = "application/json";
    }

    try {
      const response = await fetch(path, requestOptions);
      let payload;
      try {
        payload = await response.json();
      } catch (error) {
        throw new Error(`服务器返回了无效 JSON（HTTP ${response.status}）`);
      }
      if (!response.ok) {
        throw new Error(payload.error || `请求失败（HTTP ${response.status}）`);
      }
      return payload;
    } finally {
      window.clearTimeout(timeout);
    }
  }

  function setText(element, value, fallback = "--") {
    element.textContent = value === null || value === undefined || value === "" ? fallback : String(value);
  }

  function formatUpdatedAt(value) {
    if (!value) {
      return "--";
    }
    const date = new Date(value);
    return Number.isNaN(date.getTime()) ? value : date.toLocaleString("zh-CN", { hour12: false });
  }

  function formatAge(value) {
    return typeof value === "number" ? `${value.toFixed(1)} 秒` : "--";
  }

  function registerMap(snapshot) {
    return new Map((snapshot.registers || []).map((register) => [register.address, register]));
  }

  function connectionLabel(snapshot) {
    if (snapshot.status === "connected") {
      return "Modbus 已连接";
    }
    if (snapshot.status === "stale") {
      return "数据已过期";
    }
    if (snapshot.status === "disconnected") {
      return "Modbus 已断开";
    }
    return "等待第一帧数据";
  }

  function renderMetric(element, register, options = {}) {
    const valueElement = element.querySelector("strong");
    const value = register ? register.value : null;
    let label = value === null || value === undefined ? "--" : String(value);
    let state = "neutral";

    if (options.binary && value === 0) {
      label = "否 · 0";
    } else if (options.binary && value === 1) {
      label = "是 · 1";
      state = "active";
    } else if (options.fault && typeof value === "number" && value !== 0) {
      state = "danger";
    } else if (typeof value === "number" && value !== 0) {
      state = "active";
    }

    valueElement.textContent = label;
    element.dataset.state = state;
  }

  function valueState(register) {
    if (register.value === null || register.value === undefined || register.value === 0) {
      return "neutral";
    }
    return register.address === 40010 || register.address === 40012 ? "danger" : "active";
  }

  function renderRegisters(registers) {
    const fragment = document.createDocumentFragment();
    for (const register of registers) {
      const row = document.createElement("tr");

      const addressCell = document.createElement("th");
      addressCell.scope = "row";
      addressCell.className = "register-address";
      addressCell.textContent = String(register.address);

      const nameCell = document.createElement("td");
      const label = document.createElement("span");
      label.className = "register-name";
      label.textContent = register.label || register.name || "未命名信号";
      const code = document.createElement("span");
      code.className = "register-code";
      code.textContent = register.name || "--";
      nameCell.append(label, code);

      const directionCell = document.createElement("td");
      const direction = document.createElement("span");
      direction.className = "direction-pill";
      direction.dataset.direction = register.writable_by_uav ? "write" : "read";
      direction.textContent = register.writable_by_uav ? "可写" : "只读";
      directionCell.append(direction);

      const valueCell = document.createElement("td");
      valueCell.className = "register-value";
      const value = document.createElement("span");
      value.className = "value-pill";
      value.dataset.state = valueState(register);
      value.textContent = register.value === null || register.value === undefined ? "--" : String(register.value);
      valueCell.append(value);

      row.append(addressCell, nameCell, directionCell, valueCell);
      fragment.append(row);
    }
    elements.registerBody.replaceChildren(fragment);
  }

  function renderSnapshot(snapshot) {
    elements.modeBadge.textContent = snapshot.mode === "mock" ? "模拟柜模式" : "真实柜模式";
    elements.connectionBadge.dataset.state = snapshot.status || "waiting";
    elements.connectionText.textContent = connectionLabel(snapshot);
    setText(elements.target, snapshot.target);
    setText(elements.unitId, snapshot.unit_id);
    elements.updated.textContent = formatUpdatedAt(snapshot.updated_at);
    elements.dataAge.textContent = formatAge(snapshot.data_age_s);
    elements.refreshState.textContent = snapshot.stale ? "状态数据需关注" : "自动刷新中";

    const registers = Array.isArray(snapshot.registers) ? snapshot.registers : [];
    const byAddress = registerMap(snapshot);
    renderMetric(elements.metrics[40003], byAddress.get(40003), { binary: true });
    renderMetric(elements.metrics[40004], byAddress.get(40004), { binary: true });
    renderMetric(elements.metrics[40010], byAddress.get(40010), { fault: true });
    renderMetric(elements.metrics[40014], byAddress.get(40014));
    renderRegisters(registers);
    elements.simulatorPanel.hidden = snapshot.mode !== "mock";
  }

  function markApiOffline() {
    elements.connectionBadge.dataset.state = "error";
    elements.connectionText.textContent = "Web API 不可达";
    elements.refreshState.textContent = "等待恢复连接";
  }

  function scheduleRefresh(delay) {
    if (refreshTimer !== null) {
      window.clearTimeout(refreshTimer);
    }
    refreshTimer = window.setTimeout(refreshStatus, delay);
  }

  async function refreshStatus() {
    if (refreshRunning || document.hidden) {
      scheduleRefresh(REFRESH_INTERVAL_MS);
      return;
    }
    refreshRunning = true;
    try {
      const snapshot = await requestJson(API_STATUS);
      renderSnapshot(snapshot);
      apiOffline = false;
      scheduleRefresh(REFRESH_INTERVAL_MS);
    } catch (error) {
      markApiOffline();
      if (!apiOffline) {
        showResult(error.message || "状态读取失败。", "error");
      }
      apiOffline = true;
      scheduleRefresh(RETRY_INTERVAL_MS);
    } finally {
      refreshRunning = false;
    }
  }

  function setActionsBusy(busy) {
    actionRunning = busy;
    for (const button of document.querySelectorAll("button")) {
      button.disabled = busy;
    }
    elements.registerForm.setAttribute("aria-busy", String(busy));
  }

  function showResult(message, kind = "success") {
    if (toastTimer !== null) {
      window.clearTimeout(toastTimer);
    }
    elements.toast.textContent = message;
    elements.toast.dataset.kind = kind;
    elements.toast.hidden = false;
    toastTimer = window.setTimeout(() => {
      elements.toast.hidden = true;
    }, 5000);
  }

  async function postAction(path, body, pendingMessage) {
    if (actionRunning) {
      return;
    }
    setActionsBusy(true);
    elements.refreshState.textContent = pendingMessage;
    try {
      const result = await requestJson(path, { method: "POST", body });
      if (result.ok === false) {
        showResult(result.message || "操作未被执行。", "warning");
      } else {
        showResult(result.message || "操作已执行。", "success");
      }
      await refreshStatus();
    } catch (error) {
      showResult(error.message || "操作失败。", "error");
    } finally {
      setActionsBusy(false);
    }
  }

  for (const button of document.querySelectorAll("[data-command]")) {
    button.addEventListener("click", () => {
      const command = COMMANDS[button.dataset.command];
      if (!command || !window.confirm(command.confirm)) {
        return;
      }
      postAction(command.path, {}, command.pending);
    });
  }

  elements.registerForm.addEventListener("submit", (event) => {
    event.preventDefault();
    const address = Number(elements.registerAddress.value);
    const value = Number(elements.registerValue.value);
    if (!Number.isInteger(address) || address < 40001 || address > 40014 || !Number.isInteger(value) || value < 0 || value > 65535) {
      showResult("寄存器地址或数值超出有效范围。", "error");
      return;
    }
    if (!window.confirm(`确认将模拟寄存器 ${address} 设置为 ${value}？`)) {
      return;
    }
    postAction(API_SIMULATOR_REGISTER, { address, value }, `正在写入 ${address}...`);
  });

  for (const button of document.querySelectorAll("[data-register][data-value]")) {
    button.addEventListener("click", () => {
      const address = Number(button.dataset.register);
      const value = Number(button.dataset.value);
      if (!window.confirm(`确认执行模拟场景：${button.textContent.trim()}？`)) {
        return;
      }
      postAction(API_SIMULATOR_REGISTER, { address, value }, "正在应用模拟场景...");
    });
  }

  elements.simulatorReset.addEventListener("click", () => {
    if (!window.confirm("确认将模拟柜全部 14 个寄存器复位为 0？")) {
      return;
    }
    postAction(API_SIMULATOR_RESET, {}, "正在复位模拟柜...");
  });

  document.addEventListener("visibilitychange", () => {
    if (!document.hidden) {
      refreshStatus();
    }
  });

  refreshStatus();
})();
