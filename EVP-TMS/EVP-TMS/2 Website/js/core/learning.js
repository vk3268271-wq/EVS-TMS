// learning.js
// Learns signal timing from real traffic counts - the same method as
// learning/train_model.py in the C++ project (least-squares linear regression):
//
//     clearance_seconds = intercept + perVehicle * vehicles + perHeavy * heavyVehicles
//
// CSV columns: date,time,junction,approach,vehicles,heavy_vehicles,clearance_seconds,notes

export const DEFAULT_MODEL = {
  intercept: 0, perVehicle: 2, perHeavy: 0, residualStd: 0, r2: 0, mae: 0, samples: 0,
  learned: false, source: "default rule (2 s per vehicle)",
};

// ------------------------------------------------------------------ CSV
export function parseTrafficCsv(text) {
  const lines = text.replace(/\r/g, "").split("\n").filter((l) => l.trim());
  if (lines.length < 2) return { rows: [], skipped: 0, error: "The file has no data rows." };
  const head = splitCsvLine(lines[0]).map((h) => h.trim().toLowerCase());
  const iv = head.indexOf("vehicles"), ih = head.indexOf("heavy_vehicles"), it = head.indexOf("clearance_seconds");
  if (iv < 0 || it < 0) return { rows: [], skipped: 0, error: "Columns 'vehicles' and 'clearance_seconds' are required." };
  const rows = [];
  let skipped = 0;
  for (const line of lines.slice(1)) {
    const c = splitCsvLine(line);
    const v = Number(c[iv]), h = ih >= 0 && c[ih] !== "" ? Number(c[ih]) : 0, t = Number(c[it]);
    if (![v, h, t].every(Number.isFinite) || v < 0 || h < 0 || h > v || t <= 0 || t > 600) { skipped++; continue; }
    rows.push([v, h, t]);
  }
  return { rows, skipped };
}

function splitCsvLine(line) {
  const out = [];
  let cur = "", quoted = false;
  for (const ch of line) {
    if (ch === '"') quoted = !quoted;
    else if (ch === "," && !quoted) { out.push(cur); cur = ""; }
    else cur += ch;
  }
  out.push(cur);
  return out;
}

// ------------------------------------------------------------------ least squares
function solve(A, y) {
  const n = A[0].length;
  const M = Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => A.reduce((s, r) => s + r[i] * r[j], 0)));
  const rhs = Array.from({ length: n }, (_, i) => A.reduce((s, r, k) => s + r[i] * y[k], 0));
  for (let col = 0; col < n; col++) {
    let piv = col;
    for (let r = col + 1; r < n; r++) if (Math.abs(M[r][col]) > Math.abs(M[piv][col])) piv = r;
    if (Math.abs(M[piv][col]) < 1e-12) return null;   // not enough variety in the data
    [M[col], M[piv]] = [M[piv], M[col]];
    [rhs[col], rhs[piv]] = [rhs[piv], rhs[col]];
    for (let r = 0; r < n; r++) {
      if (r === col) continue;
      const f = M[r][col] / M[col][col];
      for (let c = col; c < n; c++) M[r][c] -= f * M[col][c];
      rhs[r] -= f * rhs[col];
    }
  }
  return rhs.map((v, i) => v / M[i][i]);
}

export function trainModel(rows, source = "uploaded data") {
  if (rows.length < 5) throw new Error("Need at least 5 observations to learn anything useful.");
  const y = rows.map((r) => r[2]);
  let useHeavy = rows.some((r) => r[1] > 0);
  let coef = solve(rows.map((r) => (useHeavy ? [1, r[0], r[1]] : [1, r[0]])), y);
  if (!coef && useHeavy) { useHeavy = false; coef = solve(rows.map((r) => [1, r[0]]), y); }
  if (!coef) throw new Error("The data has too little variety (need different vehicle counts).");
  const [a, b] = coef, c = useHeavy ? coef[2] : 0;
  const res = rows.map((r) => r[2] - (a + b * r[0] + c * r[1]));
  const k = useHeavy ? 3 : 2;
  const residualStd = Math.sqrt(res.reduce((s, e) => s + e * e, 0) / Math.max(1, rows.length - k));
  const mean = y.reduce((s, v) => s + v, 0) / y.length;
  const ssTot = y.reduce((s, v) => s + (v - mean) ** 2, 0);
  const r2 = ssTot > 0 ? 1 - res.reduce((s, e) => s + e * e, 0) / ssTot : 0;
  const mae = res.reduce((s, e) => s + Math.abs(e), 0) / res.length;
  return { intercept: a, perVehicle: b, perHeavy: c, residualStd, r2, mae, samples: rows.length, learned: true, source };
}

export function describeModel(m) {
  if (!m.learned) return `Timing: ${m.source}`;
  const f = (x) => x.toFixed(2);
  return `Learned: clearance = ${f(m.intercept)} + ${f(m.perVehicle)} × vehicles + ${f(m.perHeavy)} × heavy (R² ${f(m.r2)}, ${m.samples} samples)`;
}
