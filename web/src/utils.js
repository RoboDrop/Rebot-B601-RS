export const degrees = (n) => (n * 180) / Math.PI,
  radians = (n) => (n * Math.PI) / 180;
export async function api(path, data, options = {}) {
  const r = await fetch(
    "/api/" + path,
    { ...options, ...(data === undefined ? {} : {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(data),
    }) },
  );
  const body = await r.json();
  if (!r.ok) throw Error(body.error || "Request failed");
  return body;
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
