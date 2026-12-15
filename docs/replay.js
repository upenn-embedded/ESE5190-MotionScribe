// Replay the tagged firmware's host trace. Keep the phase guide if data is unavailable.
async function loadCommandTrace() {
  const figure = document.querySelector("#command-trace");
  const response = await fetch("./assets/mit-v1.csv");
  if (!response.ok) throw new Error("Trace unavailable");
  const rows = (await response.text()).trim().split(/\r?\n/).slice(1).map(line => {
    const [name, ...fields] = line.split(",");
    const [frame, time, phase, x, y, z, ...pwm] = fields.map(Number);
    if (name !== "MIT" || pwm.length !== 4 || !fields.every(v => v.trim() && Number.isFinite(+v))) {
      throw new Error("Invalid trace row");
    }
    return {frame, time, phase, x, y, z, pwm};
  });
  const slider = figure.querySelector("input");
  const phases = ["Travel", "Approach", "Draw", "Lift", "Home"];
  if (rows.length !== Number(slider.max) + 1 ||
      rows.some((row, i) => row.frame !== i || !phases[row.phase] || row.time !== i / 50)) {
    throw new Error("Unexpected trace dimensions");
  }
  const lift = rows.findIndex(row => row.phase === 3);
  if (lift < 0) throw new Error("Missing lift");
  const height = row => row.z - 75; // v1.0.0 paper plane in millimeters
  const xTime = i => 540 * i / (rows.length - 1);
  const cursor = figure.querySelector(".height-trace line");
  figure.querySelector(".height-trace path").setAttribute("d", rows.map((row, i) =>
    (i ? "L" : "M") + xTime(i).toFixed(2) + " " + (47 - 1.5 * height(row)).toFixed(2)
  ).join(" "));
  const canvas = figure.querySelector("canvas");
  const ctx = canvas.getContext("2d");
  const play = figure.querySelector("#trace-play");
  const pulses = figure.querySelectorAll(".trace-pulses b");
  const last = rows.length - 1;
  const point = row => [270 + 10 * row.y, 95 - 10 * (row.x - 156)];
  ctx.scale(2, 2);
  ctx.lineCap = ctx.lineJoin = "round";

  function ink(end, color) {
    ctx.beginPath();
    for (let i = 1; i <= end; i++) {
      if (rows[i].phase !== 2) continue;
      if (rows[i - 1].phase !== 2) ctx.moveTo(...point(rows[i - 1]));
      ctx.lineTo(...point(rows[i]));
    }
    ctx.strokeStyle = color;
    ctx.lineWidth = 3;
    ctx.stroke();
  }

  function render(i) {
    const row = rows[i];
    slider.value = i;
    cursor.setAttribute("x1", xTime(i));
    cursor.setAttribute("x2", xTime(i));
    ctx.clearRect(0, 0, 540, 190);
    ink(last, "#c7d8cb");
    ink(i, "#183e32");
    const [x, y] = point(row);
    ctx.beginPath();
    ctx.arc(x, y, 6, 0, Math.PI * 2);
    ctx.fillStyle = "#b04c24";
    ctx.fill();
    ctx.strokeStyle = "#fff";
    ctx.lineWidth = 2;
    ctx.stroke();
    figure.querySelector("#trace-phase").textContent = phases[row.phase];
    figure.querySelector("#trace-time").textContent = row.time.toFixed(2) + " / " + rows[last].time.toFixed(2) + " s";
    figure.querySelector("#trace-height").textContent = "Tip height " + height(row).toFixed(2) + " mm";
    figure.querySelector("#trace-index").textContent = "Frame " + i + " / " + last;
    slider.setAttribute("aria-valuetext", "Frame " + i + ", " + phases[row.phase] + ", " + row.time + " seconds, height " + height(row).toFixed(2) + " mm");
    pulses.forEach((node, j) => { node.textContent = row.pwm[j] + " µs"; });
  }

  let animation;
  function pause() {
    cancelAnimationFrame(animation);
    animation = null;
    play.textContent = Number(slider.value) === last ? "Replay" : "Play";
  }
  play.addEventListener("click", () => {
    if (animation != null) return pause();
    play.textContent = "Pause";
    const start = performance.now() - (Number(slider.value) === last ? 0 : Number(slider.value) * 20);
    function tick() {
      const frame = Math.min(last, Math.floor((performance.now() - start) / 20));
      if (frame !== Number(slider.value)) render(frame);
      if (frame === last) return pause();
      animation = requestAnimationFrame(tick);
    }
    tick();
  });
  slider.addEventListener("input", () => { render(Number(slider.value)); pause(); });
  figure.querySelector("#trace-lift").addEventListener("click", () => {
    render(lift);
    pause();
  });
  document.addEventListener("visibilitychange", () => { if (document.hidden) pause(); });
  render(Number(slider.value));
  document.querySelector(".execution-ladder").hidden = true;
  document.querySelector("#trace-hint").hidden = false;
  figure.hidden = false;
}

loadCommandTrace().catch(error => console.warn("Showing the static motion guide.", error));
