const BIN_COLORS = {
  Small_M3_M4: "#3b82f6",
  Medium_M5_M6: "#22c55e",
  Large_M8_Plus: "#f97316",
};

const map = L.map("garage-map", {
  crs: L.CRS.Simple,
  minZoom: -1,
  maxZoom: 5,
  zoomSnap: 0.25,
});

const planLayer = L.layerGroup().addTo(map);
const trailLayer = L.layerGroup().addTo(map);
const pinLayer = L.layerGroup().addTo(map);

let roverMarker = L.circleMarker([0.35, 0.35], {
  radius: 7,
  color: "#06b6d4",
  fillColor: "#06b6d4",
  fillOpacity: 0.9,
}).addTo(map);

let trailPolyline = L.polyline([], { color: "#06b6d4", weight: 2, opacity: 0.7 }).addTo(trailLayer);

// Leaflet CRS.Simple uses [y, x]
const toLatLng = ([x, y]) => [y, x];

async function loadPlan() {
  const res = await fetch("/api/plan");
  const plan = await res.json();
  planLayer.clearLayers();

  const [minX, minY, maxX, maxY] = plan.bay_bounds;
  const bounds = [[minY, minX], [maxY, maxX]];
  L.rectangle(bounds, { color: "#334155", weight: 2, fill: false }).addTo(planLayer);
  map.fitBounds(bounds, { padding: [20, 20] });

  for (const poly of plan.undercarriage_zones) {
    L.polygon(poly.map(toLatLng), {
      color: "#22c55e",
      weight: 1.5,
      fillColor: "#22c55e",
      fillOpacity: 0.18,
    }).addTo(planLayer);
  }

  for (const poly of plan.hard_obstacles) {
    L.polygon(poly.map(toLatLng), {
      color: "#ef4444",
      weight: 1.5,
      fillColor: "#ef4444",
      fillOpacity: 0.35,
    }).addTo(planLayer);
  }

  if (plan.waypoints.length > 0) {
    L.polyline(plan.waypoints.map(toLatLng), {
      color: "#64748b",
      weight: 1.2,
      dashArray: "4 4",
    }).addTo(planLayer);
  }
}

function updateStateUI(state) {
  document.getElementById("mission-badge").textContent = state.mission_state;
  const p = state.pose;
  document.getElementById("pose-xy").textContent = `${p.x_m.toFixed(2)}, ${p.y_m.toFixed(2)} m`;
  document.getElementById("pose-theta").textContent = `${((p.theta_rad * 180) / Math.PI).toFixed(1)} deg`;
  document.getElementById("pose-sigma").textContent = `${(p.sigma_xy_m * 1000).toFixed(1)} mm`;
  document.getElementById("pose-occ").textContent = p.occluded ? "OCCLUDED (EKF)" : "LOCKED (CCTV)";

  roverMarker.setLatLng([p.y_m, p.x_m]);
  if (state.trail) {
    trailPolyline.setLatLngs(state.trail.map(toLatLng));
  }
}

async function loadEvents() {
  const binFilter = document.getElementById("bin-filter").value;
  const url = binFilter ? `/api/events?size_bin=${encodeURIComponent(binFilter)}` : "/api/events";
  const res = await fetch(url);
  const data = await res.json();

  document.getElementById("event-count").textContent = data.count;
  pinLayer.clearLayers();
  const list = document.getElementById("event-list");
  list.innerHTML = "";

  for (const ev of data.events) {
    const color = BIN_COLORS[ev.size_bin] || "#e2e8f0";
    const marker = L.circleMarker([ev.pickup_y_m, ev.pickup_x_m], {
      radius: 6,
      color,
      fillColor: color,
      fillOpacity: 0.85,
    }).addTo(pinLayer);

    marker.bindPopup(
      `<strong>${ev.fastener_id}</strong><br/>
       Bin: ${ev.size_bin}<br/>
       Class: ${ev.visual_class}<br/>
       Zone: ${ev.zone_label}<br/>
       Pose: (${ev.pickup_x_m.toFixed(2)}, ${ev.pickup_y_m.toFixed(2)}) m`
    );

    const li = document.createElement("li");
    li.className = "event-item";
    li.innerHTML = `
      <div class="top">
        <span style="color:${color}">${ev.fastener_id} (${ev.visual_class})</span>
        <span>${ev.size_bin.split("_")[0]}</span>
      </div>
      <div class="sub">${ev.zone_label} &bull; (${ev.pickup_x_m.toFixed(2)}, ${ev.pickup_y_m.toFixed(2)}) m</div>
    `;
    li.onclick = () => {
      map.setView([ev.pickup_y_m, ev.pickup_x_m], 3);
      marker.openPopup();
    };
    list.appendChild(li);
  }
}

async function sendMission(action) {
  const res = await fetch("/api/mission", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ action }),
  });
  updateStateUI(await res.json());
}

document.getElementById("btn-start").onclick = () => sendMission("start");
document.getElementById("btn-pause").onclick = () => sendMission("pause");
document.getElementById("btn-stop").onclick = () => sendMission("stop");
document.getElementById("bin-filter").onchange = () => loadEvents();
document.getElementById("btn-demo").onclick = async () => {
  const res = await fetch("/api/sim/demo_run", { method: "POST" });
  const data = await res.json();
  updateStateUI(data.state);
  await loadEvents();
};

function connectWebSocket() {
  const proto = location.protocol === "https:" ? "wss" : "ws";
  const ws = new WebSocket(`${proto}://${location.host}/ws/live`);
  ws.onmessage = (evt) => {
    const msg = JSON.parse(evt.data);
    if (msg.type === "state") {
      updateStateUI(msg.data);
    }
  };
  ws.onclose = () => setTimeout(connectWebSocket, 2000);
}

loadPlan();
loadEvents();
connectWebSocket();
