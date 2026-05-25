const state = {
  status: null,
  busy: false,
};

const $ = (selector) => document.querySelector(selector);

function log(message, kind = "ok") {
  const node = document.createElement("div");
  node.className = `log-entry ${kind}`;
  node.textContent = `${new Date().toLocaleTimeString()}  ${message}`;
  $("#log").prepend(node);
}

async function api(path, payload = null) {
  const options = payload
    ? {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload),
      }
    : {};

  const response = await fetch(path, options);
  const data = await response.json();
  if (!response.ok || !data.ok) {
    throw new Error(data.error || data.result || "Command failed");
  }
  if (data.status) {
    renderStatus(data.status);
  }
  return data;
}

function setBusy(isBusy) {
  state.busy = isBusy;
  document.querySelectorAll("button, input, select").forEach((el) => {
    el.disabled = isBusy;
  });
}

function renderStatus(status) {
  state.status = status;
  const modeBadge = $("#modeBadge");
  modeBadge.textContent = status.dry_run ? "Dry Run" : "Live Arm";
  modeBadge.classList.toggle("live", !status.dry_run);
  $("#portBadge").textContent = `${status.port} · ${status.model}`;
  $("#cameraLink").href = status.camera_url;
  renderJoints(status);
  renderSessions(status.sessions);
}

function renderJoints(status) {
  const root = $("#jointList");
  root.innerHTML = "";

  Object.entries(status.joints).forEach(([joint, cfg]) => {
    const angle = status.angles[joint] ?? cfg.home;
    const row = document.createElement("div");
    row.className = "joint-row";
    row.innerHTML = `
      <div>
        <div class="joint-name">${joint}</div>
        <div class="muted">${cfg.min} to ${cfg.max}</div>
      </div>
      <input class="joint-range" type="range" min="${cfg.min}" max="${cfg.max}" value="${angle}" data-joint="${joint}">
      <div class="angle-pill" id="angle-${joint}">${angle}°</div>
      <button class="step-btn" type="button" data-delta="-5" data-joint="${joint}">-5</button>
      <button class="step-btn" type="button" data-delta="5" data-joint="${joint}">+5</button>
    `;
    root.appendChild(row);
  });

  root.querySelectorAll(".joint-range").forEach((input) => {
    input.addEventListener("input", () => {
      $(`#angle-${input.dataset.joint}`).textContent = `${input.value}°`;
    });
    input.addEventListener("change", async () => {
      await runCommand(
        () => api("/api/move", { joint: input.dataset.joint, angle: Number(input.value) }),
        `${input.dataset.joint} moved to ${input.value}°`
      );
    });
  });

  root.querySelectorAll(".step-btn").forEach((button) => {
    button.addEventListener("click", async () => {
      const joint = button.dataset.joint;
      const delta = Number(button.dataset.delta);
      await runCommand(
        () => api("/api/delta", { joint, delta }),
        `${joint} moved ${delta > 0 ? "+" : ""}${delta}°`
      );
    });
  });
}

function renderSessions(sessions) {
  const root = $("#sessionList");
  root.innerHTML = "";

  if (!sessions.length) {
    root.innerHTML = `<p class="muted">No JSON sessions found.</p>`;
    return;
  }

  sessions.forEach((session) => {
    const row = document.createElement("div");
    row.className = "session-row";
    row.innerHTML = `
      <span class="session-name">${session}</span>
      <button type="button" data-session="${session}">Play</button>
    `;
    root.appendChild(row);
  });

  root.querySelectorAll("button[data-session]").forEach((button) => {
    button.addEventListener("click", async () => {
      const session = button.dataset.session;
      await runCommand(
        () => api("/api/play", { session_file: session, smooth_step: 2, smooth_delay: 0.03, delay: 0.5 }),
        `played ${session}`
      );
    });
  });
}

async function runCommand(action, successMessage) {
  if (state.busy) return;
  setBusy(true);
  try {
    const data = await action();
    log(data.result || successMessage, "ok");
  } catch (error) {
    log(error.message, "error");
  } finally {
    setBusy(false);
  }
}

async function refresh() {
  try {
    const data = await api("/api/status");
    renderStatus(data.status);
  } catch (error) {
    log(error.message, "error");
  }
}

$("#promptForm").addEventListener("submit", async (event) => {
  event.preventDefault();
  const prompt = $("#promptInput").value.trim();
  if (!prompt) return;
  await runCommand(() => api("/api/prompt", { prompt }), `prompt: ${prompt}`);
});

$("#homeBtn").addEventListener("click", async () => {
  await runCommand(() => api("/api/home", {}), "arm moved home");
});

$("#refreshBtn").addEventListener("click", refresh);
$("#clearLogBtn").addEventListener("click", () => {
  $("#log").innerHTML = "";
});

refresh();
