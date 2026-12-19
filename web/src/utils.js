export const degrees = (n) => (n * 180) / Math.PI,
  radians = (n) => (n * Math.PI) / 180;
export async function api(path, data, options = {}) {
  // Only replay read-only geometry requests refused before the worker
  // accepted them. A command or an ambiguous network failure never retries.
  const retry = ["plan", "pose", "ik", "ik-pose", "tool-scene/model"].includes(path);
  const deadline = performance.now() + 20000;
  for (let delay = 80; ; delay = Math.min(delay * 2, 800)) {
    const r = await fetch(
      "/api/" + path,
      { ...options, ...(data === undefined ? {} : {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(data),
      }) },
    );
    const body = await r.json();
    if (r.ok) return body;
    if (!retry || !isPlannerBusy(body.error) || performance.now() >= deadline)
      throw Error(body.error || "Request failed");
    await new Promise(resolve => setTimeout(resolve, delay));
  }
}
export function download(name, value) {
  const url = URL.createObjectURL(
    new Blob([JSON.stringify(value, null, 2)], { type: "application/json" }),
  );
  const a = document.createElement("a");
  a.href = url;
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
// Transient refusals while another planner request (or Studio tab) runs.
export const isPlannerBusy = message => /^(Planner is busy|Planning worker is busy)/.test(message || "");
