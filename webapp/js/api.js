export async function apiCall(path, method = "GET", body = null) {
  const opts = { method, headers: {} };
  if (body !== null) {
    opts.headers["Content-Type"] = "application/json";
    opts.body = JSON.stringify(body);
  }
  const res = await fetch(path, opts);
  return res.json();
}

export function showToast(msg, kind = "info") {
  const stack = document.getElementById("toastStack");
  if (!stack) return;
  const el = document.createElement("div");
  el.className = "m3-toast" + (kind === "error" ? " error" : "");
  el.textContent = msg;
  stack.appendChild(el);
  setTimeout(() => el.remove(), 3000);
}

export function connectStream(handlers) {
  const es = new EventSource("/api/stream");
  es.addEventListener("state", (e) => handlers.onState?.(JSON.parse(e.data)));
  es.addEventListener("patch", (e) => handlers.onPatch?.(JSON.parse(e.data)));
  es.addEventListener("raw", (e) => handlers.onRaw?.(JSON.parse(e.data)));
  es.addEventListener("hit", (e) => handlers.onHit?.(JSON.parse(e.data)));
  es.addEventListener("alert", (e) => handlers.onAlert?.(JSON.parse(e.data)));
  es.addEventListener("drop", (e) => handlers.onDrop?.(JSON.parse(e.data)));
  es.addEventListener("wave", (e) => handlers.onWave?.(JSON.parse(e.data)));
  es.addEventListener("reload", () => location.reload());
  return es;
}
