"use strict";

const diagnosticPrefix = "preflight_node: ";
const freshnessMs = 3000;
const heartbeatIntervalMs = 1000;
const replyTopic = "/groundstation/heartbeat";
const heartbeatTopic = "/heartbeat";
const labels = {
  ready: "READY FOR TAKEOFF",
  not_ready: "NOT READY",
  in_flight: "IN FLIGHT",
};
const levels = ["PASS", "WARN", "FAIL", "STALE"];
const noChecks = [];
const statusHeading = document.querySelector("#status");
const statusMessage = document.querySelector("#message");
const details = document.querySelector("#details");
const checksList = document.querySelector("#checks");
const endpoint = document.querySelector("#endpoint");

let url = endpoint.value;
let socket;
let lastHeartbeat;
let lastDiagnostics;
let lastReply;
let latest;
let rendered;

function render(state, message, checks = noChecks) {
  if (rendered?.state !== state) {
    statusHeading.dataset.state = state;
    statusHeading.textContent = labels[state];
  }
  if (rendered?.message !== message) statusMessage.textContent = message;
  if (rendered?.checks !== checks) {
    checksList.replaceChildren(...checks.map((check) => {
      const item = document.createElement("li");
      const label = levels[check.level] ?? "UNKNOWN";
      item.textContent = `${label} ${check.name.slice(diagnosticPrefix.length)}: ${check.message}`;
      return item;
    }));
    details.hidden = checks.length === 0;
  }
  rendered = { state, message, checks };
}

function onMessage(event) {
  let packet;
  try {
    packet = JSON.parse(event.data);
  } catch {
    return;
  }
  if (packet?.op !== "publish") return;
  if (packet.topic === heartbeatTopic) {
    lastHeartbeat = performance.now();
    return;
  }
  if (packet.topic !== "/diagnostics" || !Array.isArray(packet.msg?.status)) return;
  const statuses = packet.msg.status;
  const summary = statuses.find((check) => check?.name === diagnosticPrefix + "readiness");
  if (!summary || typeof summary.message !== "string") return;

  const values = Array.isArray(summary.values) ? summary.values : [];
  const has = (key, value) => values.some((entry) => entry?.key === key && entry.value === value);
  let state = "not_ready";
  let message = summary.message;
  if (has("state", "in_flight")) {
    state = "in_flight";
  } else if (summary.level === 0) {
    if (has("ready", "true")) state = "ready";
    else message = "Readiness not confirmed by drone";
  }
  latest = {
    state,
    message,
    checks: statuses.filter((check) =>
      check !== summary && typeof check?.name === "string" && check.name.startsWith(diagnosticPrefix)
    ),
  };
  lastDiagnostics = performance.now();
}

function connect() {
  lastHeartbeat = lastDiagnostics = lastReply = -Infinity;
  latest = undefined;
  render("not_ready", "Connecting to drone");
  const connection = new WebSocket(url);
  socket = connection;
  connection.addEventListener("open", () => {
    if (socket !== connection) return;
    for (const request of [
      { op: "advertise", topic: replyTopic, type: "std_msgs/msg/Empty" },
      { op: "subscribe", topic: heartbeatTopic, type: "std_msgs/msg/Empty" },
      { op: "subscribe", topic: "/diagnostics", type: "diagnostic_msgs/msg/DiagnosticArray" },
    ]) connection.send(JSON.stringify(request));
  });
  connection.addEventListener("message", (event) => {
    if (socket === connection) onMessage(event);
  });
  connection.addEventListener("close", () => {
    if (socket === connection) render("not_ready", "Drone connection lost");
  });
}

function update() {
  if (socket.readyState !== WebSocket.OPEN) return;
  const now = performance.now();
  if (now - lastHeartbeat >= freshnessMs) {
    render("not_ready", "Waiting for drone heartbeat");
    return;
  }
  if (now - lastReply >= heartbeatIntervalMs) {
    socket.send(JSON.stringify({ op: "publish", topic: replyTopic, msg: {} }));
    lastReply = now;
  }
  if (now - lastDiagnostics >= freshnessMs) {
    render("not_ready", "Diagnostics missing or stale");
    return;
  }
  render(latest.state, latest.message, latest.checks);
}

endpoint.addEventListener("input", () => endpoint.setCustomValidity(""));
document.querySelector("#connection").addEventListener("submit", (event) => {
  event.preventDefault();
  try {
    const target = new URL(endpoint.value);
    if (!["ws:", "wss:"].includes(target.protocol) || target.hash ||
        target.username || target.password) throw new Error("Invalid WebSocket URL");
    url = target.href;
  } catch {
    endpoint.setCustomValidity("Enter a ws:// or wss:// URL without credentials or a fragment.");
    endpoint.reportValidity();
    return;
  }
  socket.close();
  connect();
});

connect();
setInterval(update, 100);
setInterval(() => {
  if (socket.readyState === WebSocket.CLOSED) connect();
}, 2000);
