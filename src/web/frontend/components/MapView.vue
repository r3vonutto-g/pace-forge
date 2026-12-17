<script setup lang="ts">
/* 地图面板：Leaflet 命令式。
 *
 * 刷跑表单由 RunPanel 渲染，本组件读写那些输入框（#llLat / #rDist 等），
 * 并通过 window 上的 pace* 函数与刷跑面板互相调用。
 */
import L from 'leaflet';
import 'leaflet/dist/leaflet.css';
import markerIcon from 'leaflet/dist/images/marker-icon.png';
import markerIcon2x from 'leaflet/dist/images/marker-icon-2x.png';
import markerShadow from 'leaflet/dist/images/marker-shadow.png';
import { useDialog } from 'naive-ui';
import { nextTick, onBeforeUnmount, onMounted, ref, watch } from 'vue';
import { api } from '../composables/useConsole';
import { useConsoleSession } from '../composables/useConsoleSession';
import { registerMapInvalidator } from '../composables/useMapControl';
import { useSession } from '../composables/useSession';
import { useViewMode } from '../composables/useViewMode';
import { type CoordPair, coordOf, isPlaceholderCoord } from '../lib/track';
import type {
  BlockersResult,
  Checkpoint,
  Fence,
  FencesResult,
  NetcheckResult,
  PointsResult,
} from '../types/api';

const { entered, sessionId, setAnchor, clearAnchor } = useConsoleSession();
const { mode: viewMode } = useViewMode();
const session = useSession();

L.Icon.Default.mergeOptions({
  iconRetinaUrl: markerIcon2x,
  iconUrl: markerIcon,
  shadowUrl: markerShadow,
});

type DomEl = HTMLElement & { value: string; checked: boolean; disabled: boolean };
const $ = (id: string) => document.getElementById(id) as DomEl;
const tok = (name: string) =>
  getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const esc = (s: unknown) =>
  String(s).replace(
    /[&<>"']/g,
    (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[c] as string,
  );
const busy = (btn: DomEl | null | undefined, on: boolean) => {
  if (!btn) return;
  btn.classList.toggle('busy', on);
  btn.disabled = on;
};
const dialog = useDialog();

/* ---------- 地图状态 ---------- */
// 初始视角是预演，图层开关与它保持一致；之后完全由 viewMode 驱动。
const showTrack = ref(true);
const showRec = ref(false);

let map: L.Map | null = null;
let layer: L.LayerGroup | null = null;
let previewLayer: L.LayerGroup | null = null;
let trackLayer: L.LayerGroup | null = null;
let unregisterMapInvalidator: (() => void) | null = null;
let lastCheckpoints: Checkpoint[] = [];

function ringPoint(p: unknown): CoordPair | null {
  if (!Array.isArray(p)) return null;
  const lat = Number(p[0]);
  const lng = Number(p[1]);
  if (!Number.isFinite(lat) || !Number.isFinite(lng)) return null;
  if (lat < -90 || lat > 90 || lng < -180 || lng > 180) return null;
  return [lat, lng];
}

function fenceRing(f: Fence | null | undefined): CoordPair[] {
  if (!f) return [];
  const raw =
    Array.isArray(f.ringGcj) && f.ringGcj.length ? f.ringGcj : Array.isArray(f.ring) ? f.ring : [];
  const out: CoordPair[] = [];
  for (const p of raw) {
    const ll = ringPoint(p);
    if (ll) out.push(ll);
  }
  return out;
}
function fenceIsGcj(f: Fence | null | undefined): boolean {
  return !!(f && Array.isArray(f.ringGcj) && f.ringGcj.length);
}

function initMap() {
  if (map) return;
  const el = document.getElementById('map');
  if (!el) return;
  map = L.map('map', { zoomControl: true }).setView([34.5, 108.9], 4);

  const roadMap = L.tileLayer(
    'https://webrd0{s}.is.autonavi.com/appmaptile?lang=zh_cn&size=1&scale=1&style=8&x={x}&y={y}&z={z}',
    { subdomains: '1234', maxZoom: 18, attribution: '© 高德地图' },
  );
  const satellite = L.tileLayer(
    'https://webst0{s}.is.autonavi.com/appmaptile?style=6&x={x}&y={y}&z={z}',
    { subdomains: '1234', maxZoom: 18, attribution: '© 高德地图' },
  );
  const satelliteLabel = L.tileLayer(
    'https://webst0{s}.is.autonavi.com/appmaptile?style=8&x={x}&y={y}&z={z}',
    { subdomains: '1234', maxZoom: 18 },
  );
  const satLayer = L.layerGroup([satellite, satelliteLabel]);

  roadMap.addTo(map);
  L.control
    .layers({ 高德路网: roadMap, 高德卫星: satLayer }, undefined, { position: 'topright' })
    .addTo(map);
  layer = L.layerGroup();
  if (showRec.value) layer.addTo(map);
  initDrawing();
  initBlockers();
  initLoc();
}

/* ---------- 围栏与视野 ---------- */
function fenceCenter(f: Fence): CoordPair | null {
  const ring = Array.isArray(f.ring) ? f.ring : [];
  if (!ring.length) return null;
  let la = 0;
  let ln = 0;
  let n = 0;
  for (const p of ring) {
    const a = p[0];
    const b = p[1];
    if (!Number.isFinite(a) || !Number.isFinite(b)) continue;
    la += a;
    ln += b;
    n += 1;
  }
  return n ? [la / n, ln / n] : null;
}

function fillFenceSelect(fences: Fence[]) {
  const sel = $('fenceSel');
  if (!sel) return;
  sel.innerHTML = '<option value="">校区/场地（先查一次）</option>';
  fences.forEach((f, i) => {
    const o = document.createElement('option');
    o.value = String(i);
    const nm = (f.name || '').trim();
    o.textContent = nm
      ? `${i + 1}. ${nm}`
      : `${i + 1}. ${Math.round((f.ring || []).length)} 点多边形`;
    sel.appendChild(o);
  });
  // 只剩一个场地时可以直接显示；多个场地必须重新选，不能按旧索引恢复锚点。
  sel.value = fences.length === 1 ? '0' : '';
  sel.dataset.count = String(fences.length);
  window.__fences = fences;
  if (fences.length > 1) {
    $('llInfo').textContent = `账号下有 ${fences.length} 个校区/场地，可在左上角切换`;
  }
}

/// 切号时把下拉框恢复成未选状态，避免旧选项指向新账号的同名索引。
function resetFenceSelect() {
  const sel = $('fenceSel');
  if (sel) {
    sel.innerHTML = '<option value="">校区/场地（先查一次）</option>';
    sel.value = '';
    sel.dataset.count = '0';
  }
  window.__fences = [];
}

async function fitToAccountArea() {
  const token = session.token();
  try {
    const r = await api.get<FencesResult>('/api/fences');
    if (!session.isCurrent(token)) return;
    const fences = r.fences || [];
    fillFenceSelect(fences);
    if (!fences.length || !map) return;
    const g = L.featureGroup();
    let added = 0;
    for (const f of fences) {
      const ring = fenceRing(f);
      if (ring.length < 3) continue;
      g.addLayer(L.polygon(ring, { opacity: 0, fillOpacity: 0 }));
      added++;
    }
    if (!added) return;
    const b = g.getBounds();
    if (b.isValid()) map.fitBounds(b, { padding: [40, 40] });
  } catch {
    // 没登录或接口异常都走这里，保持全国视图即可。
  }
}

/* ---------- 坐标换算 ---------- */
const COORD_PI = Math.PI;
const COORD_A = 6378245.0;
const COORD_EE = 0.006693421622965943;
const COORD_X_PI = (Math.PI * 3000.0) / 180.0;

function _outOfChina(lat: number, lng: number) {
  return lng < 72.004 || lng > 137.8347 || lat < 0.8293 || lat > 55.8271;
}
function _tLat(x: number, y: number) {
  let r = -100.0 + 2.0 * x + 3.0 * y + 0.2 * y * y + 0.1 * x * y + 0.2 * Math.sqrt(Math.abs(x));
  r += ((20.0 * Math.sin(6.0 * x * COORD_PI) + 20.0 * Math.sin(2.0 * x * COORD_PI)) * 2.0) / 3.0;
  r += ((20.0 * Math.sin(y * COORD_PI) + 40.0 * Math.sin((y / 3.0) * COORD_PI)) * 2.0) / 3.0;
  r +=
    ((160.0 * Math.sin((y / 12.0) * COORD_PI) + 320 * Math.sin((y * COORD_PI) / 30.0)) * 2.0) / 3.0;
  return r;
}
function _tLng(x: number, y: number) {
  let r = 300.0 + x + 2.0 * y + 0.1 * x * x + 0.1 * x * y + 0.1 * Math.sqrt(Math.abs(x));
  r += ((20.0 * Math.sin(6.0 * x * COORD_PI) + 20.0 * Math.sin(2.0 * x * COORD_PI)) * 2.0) / 3.0;
  r += ((20.0 * Math.sin(x * COORD_PI) + 40.0 * Math.sin((x / 3.0) * COORD_PI)) * 2.0) / 3.0;
  r +=
    ((150.0 * Math.sin((x / 12.0) * COORD_PI) + 300.0 * Math.sin((x / 30.0) * COORD_PI)) * 2.0) /
    3.0;
  return r;
}
function wgs84ToGcj02(lat: number, lng: number): CoordPair {
  if (_outOfChina(lat, lng)) return [lat, lng];
  let dLat = _tLat(lng - 105.0, lat - 35.0);
  let dLng = _tLng(lng - 105.0, lat - 35.0);
  const radLat = (lat / 180.0) * COORD_PI;
  let magic = Math.sin(radLat);
  magic = 1 - COORD_EE * magic * magic;
  const sqrtMagic = Math.sqrt(magic);
  dLat = (dLat * 180.0) / (((COORD_A * (1 - COORD_EE)) / (magic * sqrtMagic)) * COORD_PI);
  dLng = (dLng * 180.0) / ((COORD_A / sqrtMagic) * Math.cos(radLat) * COORD_PI);
  return [lat + dLat, lng + dLng];
}
function bd09ToGcj02(lat: number, lng: number): CoordPair {
  const x = lng - 0.0065;
  const y = lat - 0.006;
  const z = Math.sqrt(x * x + y * y) - 0.00002 * Math.sin(y * COORD_X_PI);
  const t = Math.atan2(y, x) - 0.000003 * Math.cos(x * COORD_X_PI);
  return [z * Math.sin(t), z * Math.cos(t)];
}
function toGcj02(lat: number, lng: number, sys: string): CoordPair {
  if (sys === 'bd09') return bd09ToGcj02(lat, lng);
  if (sys === 'wgs84') return wgs84ToGcj02(lat, lng);
  return [lat, lng];
}

/* ---------- 锚点与终点输入 ---------- */
let pickMode = false;
let locMarker: L.Marker | null = null;

function readLocInputs(): { lat: number; lng: number; coord: string } | null {
  const latEl = document.getElementById('llLat') as HTMLInputElement | null;
  const lngEl = document.getElementById('llLng') as HTMLInputElement | null;
  const coordEl = document.getElementById('llCoord') as HTMLSelectElement | null;
  if (!latEl || !lngEl) return null;
  const lat = Number.parseFloat(latEl.value);
  const lng = Number.parseFloat(lngEl.value);
  if (!Number.isFinite(lat) || !Number.isFinite(lng)) return null;
  if (lat < -90 || lat > 90 || lng < -180 || lng > 180) return null;
  if (isPlaceholderCoord(lat) || isPlaceholderCoord(lng)) return null;
  return { lat, lng, coord: coordEl?.value || 'gcj02' };
}

let endPickMode = false;
let endMarker: L.CircleMarker | null = null;

function readEndInputs(): { lat: number; lng: number } | null {
  const latEl = document.getElementById('endLat') as HTMLInputElement | null;
  const lngEl = document.getElementById('endLng') as HTMLInputElement | null;
  if (!latEl || !lngEl) return null;
  const lat = Number.parseFloat(latEl.value);
  const lng = Number.parseFloat(lngEl.value);
  if (!Number.isFinite(lat) || !Number.isFinite(lng)) return null;
  if (lat < -90 || lat > 90 || lng < -180 || lng > 180) return null;
  if (isPlaceholderCoord(lat) || isPlaceholderCoord(lng)) return null;
  return { lat, lng };
}
function locBody(): Record<string, unknown> {
  const v = readLocInputs();
  return v ? { lat: v.lat, lng: v.lng, coord: v.coord } : {};
}
function endBody(): Record<string, unknown> {
  const v = readEndInputs();
  return v ? { endLat: v.lat, endLng: v.lng } : {};
}

function drawEndMarker() {
  if (!map) return;
  if (endMarker) {
    map.removeLayer(endMarker);
    endMarker = null;
  }
  const v = readEndInputs();
  const info = document.getElementById('endInfo');
  if (!v) {
    if (info) info.textContent = '留空时跑完绕回起点';
    return;
  }
  endMarker = L.circleMarker([v.lat, v.lng], {
    radius: 7,
    color: tok('--danger'),
    fillColor: tok('--danger'),
    fillOpacity: 0.85,
    weight: 2,
  })
    .addTo(map)
    .bindTooltip('终点');
  if (info) info.textContent = '终点已设：跑完收在这里';
}

function setEndPickMode(on: boolean) {
  endPickMode = !!on;
  const btn = document.getElementById('endPick');
  if (btn) btn.textContent = endPickMode ? '点地图上的终点…' : '在地图上点终点';
  if (map) map.getContainer().style.cursor = endPickMode || pickMode ? 'crosshair' : '';
  if (endPickMode && drawMode) setDrawMode(false);
  if (endPickMode && pickMode) setPickMode(false);
  if (endPickMode && blockMode) setBlockMode(false);
}

function setPickMode(on: boolean) {
  pickMode = !!on;
  const btn = document.getElementById('llPick');
  if (btn) btn.textContent = pickMode ? '点地图上的位置…' : '在地图上点选';
  if (map) map.getContainer().style.cursor = pickMode ? 'crosshair' : '';
  if (pickMode && drawMode) setDrawMode(false);
  if (pickMode && blockMode) setBlockMode(false);
}

function setPickLocation(lat: number, lng: number, fromMap: boolean) {
  setAnchor(lat, lng, fromMap ? 'gcj02' : null);
  if (map) {
    if (locMarker) map.removeLayer(locMarker);
    locMarker = L.marker([lat, lng], {
      icon: L.divIcon({
        className: 'anchor-icon',
        html: '<div class="anchor-cross"></div><div class="anchor-label">校区中心</div>',
        iconSize: [64, 40],
        iconAnchor: [32, 20],
      }),
      keyboard: false,
    }).addTo(map);
  }
  const info = document.getElementById('llInfo');
  if (info) {
    info.textContent = fromMap ? '已取到地图点（GCJ-02），提交时自动换算' : '';
  }
}

function clearLoc() {
  clearAnchor();
  if (locMarker && map) {
    map.removeLayer(locMarker);
    locMarker = null;
  }
  const info = document.getElementById('llInfo');
  if (info) info.textContent = '已清空，改回用围栏中心';
}

function syncLocToMap() {
  if (!map) return;
  const v = readLocInputs();
  const info = document.getElementById('llInfo');
  if (!v) {
    if (locMarker) {
      map.removeLayer(locMarker);
      locMarker = null;
    }
    if (info) info.textContent = '';
    return;
  }
  try {
    const g = toGcj02(v.lat, v.lng, v.coord);
    if (locMarker) map.removeLayer(locMarker);
    locMarker = L.marker(g, {
      icon: L.divIcon({
        className: 'anchor-icon',
        html: '<div class="anchor-cross"></div><div class="anchor-label">校区中心</div>',
        iconSize: [64, 40],
        iconAnchor: [32, 20],
      }),
      keyboard: false,
    }).addTo(map);
    map.invalidateSize();
    const z = Math.max(map.getZoom() || 15, 15);
    map.setView(g, z);
    if (info) {
      info.textContent =
        v.coord === 'gcj02'
          ? `已定位到 ${g[0].toFixed(5)}, ${g[1].toFixed(5)}`
          : `已定位到 ${g[0].toFixed(5)}, ${g[1].toFixed(5)}（${v.coord.toUpperCase()} 已换算到高德底图）`;
    }
  } catch (e) {
    if (info) info.textContent = `定位失败：${(e as Error).message}`;
  }
}

let locSyncTimer: ReturnType<typeof setTimeout> | undefined;

/* ---------- 查询围栏 + 必到点 ---------- */
async function fetchFencesAndPoints() {
  const info = document.getElementById('llInfo');
  const btn = document.getElementById('llFetch') as DomEl | null;
  const token = session.token();
  if (btn) {
    btn.disabled = true;
    btn.textContent = '查询中…';
  }
  if (info) info.textContent = '正在拉围栏与点位…';
  try {
    const a = readLocInputs();
    const qs = new URLSearchParams();
    if (a) {
      const g = toGcj02(a.lat, a.lng, a.coord);
      qs.set('lat', g[0].toFixed(6));
      qs.set('lng', g[1].toFixed(6));
    }
    const distEl = document.getElementById('rDist') as HTMLInputElement | null;
    if (distEl?.value) qs.set('distance', String(distEl.value));
    const r = await api.get<PointsResult>(`/api/points?${qs.toString()}`);
    if (!session.isCurrent(token)) return;
    const points = (r.points || []).map((p) => ({
      ...p,
      passed: null,
      nearest: null,
    }));
    drawPreview(null, r.fence || null, points);
    const bits: string[] = [];
    bits.push(
      r.fence && fenceRing(r.fence).length >= 3
        ? `围栏「${r.fence.name || r.fence.id}」`
        : '未取到围栏',
    );
    bits.push(`${points.length} 个必到点（灰虚线＝还没跑，不知道过没过）`);
    bits.push('橙十字＝校区中心');
    if (r.anchorFrom) bits.push(`锚点：${r.anchorFrom}`);
    if (info) info.textContent = bits.join(' · ');
    if (!points.length) {
      window.setOut?.(
        '查到了围栏但服务端没下发必到点。这种校区（issue #2 那类）没有点位，只能手绘或让算法按围栏自由规划。',
        true,
      );
    }
  } catch (e) {
    if (session.isCurrent(token) && info) info.textContent = `查询失败：${(e as Error).message}`;
  } finally {
    if (btn) {
      btn.disabled = false;
      btn.textContent = '查围栏/点位';
    }
  }
}

/* ---------- 定位控件 ---------- */
function initLoc() {
  if (!map) return;
  const bound = map as unknown as { __locBound?: boolean };
  if (bound.__locBound) return;
  bound.__locBound = true;

  const on = (id: string, fn: () => void) => {
    const el = document.getElementById(id);
    if (el) el.onclick = fn;
  };
  on('llGo', () => {
    if (!readLocInputs()) {
      const info = document.getElementById('llInfo');
      if (info) info.textContent = '纬度和经度都要填，范围别越界';
      return;
    }
    syncLocToMap();
  });
  on('llPick', () => setPickMode(!pickMode));
  on('endPick', () => setEndPickMode(!endPickMode));
  on('endClear', () => {
    const latEl = document.getElementById('endLat') as HTMLInputElement | null;
    const lngEl = document.getElementById('endLng') as HTMLInputElement | null;
    if (latEl) latEl.value = '';
    if (lngEl) lngEl.value = '';
    drawEndMarker();
  });
  for (const id of ['endLat', 'endLng']) {
    const el = document.getElementById(id);
    if (el) el.onchange = drawEndMarker;
  }
  on('llClear', clearLoc);

  for (const id of ['llLat', 'llLng']) {
    const el = document.getElementById(id);
    if (!el) continue;
    el.oninput = () => {
      const info = document.getElementById('llInfo');
      if (info) info.textContent = '';
      clearTimeout(locSyncTimer);
      locSyncTimer = setTimeout(syncLocToMap, 500);
    };
    el.onkeydown = (ev) => {
      if (ev.key === 'Enter') {
        ev.preventDefault();
        clearTimeout(locSyncTimer);
        const btn = document.getElementById('llGo');
        if (btn) btn.click();
      }
    };
  }
  const coordEl = document.getElementById('llCoord');
  if (coordEl) coordEl.onchange = () => syncLocToMap();

  map.on('click', (ev) => {
    if (endPickMode) {
      const latEl = document.getElementById('endLat') as HTMLInputElement | null;
      const lngEl = document.getElementById('endLng') as HTMLInputElement | null;
      if (latEl) latEl.value = ev.latlng.lat.toFixed(6);
      if (lngEl) lngEl.value = ev.latlng.lng.toFixed(6);
      setEndPickMode(false);
      drawEndMarker();
      return;
    }
    if (!pickMode) return;
    setPickLocation(ev.latlng.lat, ev.latlng.lng, true);
    setPickMode(false);
  });

  const fetchBtn = document.getElementById('llFetch') as DomEl | null;
  if (fetchBtn) fetchBtn.onclick = () => void fetchFencesAndPoints();

  const ncBtn = document.getElementById('netcheckBtn') as DomEl | null;
  if (ncBtn) ncBtn.onclick = () => void runNetcheck();
}

async function runNetcheck() {
  const btn = document.getElementById('netcheckBtn') as DomEl | null;
  const out = document.getElementById('ncOut');
  busy(btn, true);
  if (out) {
    out.style.display = 'block';
    out.textContent = '检测中…（Overpass 每项最多 8 秒，瓦片 6 秒）';
  }
  try {
    const d = await api.get<NetcheckResult>('/api/netcheck');
    const lines = (d.items || []).map(
      (it) => `${it.ok ? '✓' : '✗'} ${it.name}  ${it.ms}ms${it.ok ? '' : `  ${it.detail || ''}`}`,
    );
    lines.push('');
    lines.push(d.hint || '');
    lines.push(`版本 ${d.version || '未知'}`);
    if (out) out.textContent = lines.join('\n');
  } catch (e) {
    if (out) out.textContent = `自检失败：${(e as Error).message}`;
  } finally {
    busy(btn, false);
  }
}

/* ---------- 手绘轨迹 ---------- */
let drawMode = false;
let strokes: CoordPair[][] = [];
let currentStroke: CoordPair[] | null = null;
let drawLayer: L.FeatureGroup | null = null;
let isPointerDown = false;
let eraseMode = false;
let isErasing = false;
const ERASE_RADIUS_M = 12;

function metersBetween(a: CoordPair, b: CoordPair) {
  const R = 6371000;
  const rad = (d: number) => (d * Math.PI) / 180;
  const dLat = rad(b[0] - a[0]);
  const dLng = rad(b[1] - a[1]);
  const x = dLng * Math.cos(rad((a[0] + b[0]) / 2));
  return R * Math.sqrt(x * x + dLat * dLat);
}

function eraseAt(lat: number, lng: number) {
  let touched = false;
  for (let si = strokes.length - 1; si >= 0; si--) {
    const st = strokes[si];
    const pieces: CoordPair[][] = [];
    let seg: CoordPair[] = [];
    for (const q of st) {
      if (metersBetween(q, [lat, lng]) <= ERASE_RADIUS_M) {
        touched = true;
        if (seg.length >= 2) pieces.push(seg);
        seg = [];
      } else {
        seg.push(q);
      }
    }
    if (seg.length >= 2) pieces.push(seg);
    if (!(pieces.length === 1 && pieces[0].length === st.length)) {
      strokes.splice(si, 1, ...pieces);
    }
  }
  if (touched) redrawStrokes();
}

function strokesLength() {
  let m = 0;
  for (const st of strokes) {
    for (let i = 1; i < st.length; i++) m += metersBetween(st[i - 1], st[i]);
  }
  return m;
}

function redrawStrokes() {
  if (!map) return;
  if (drawLayer) map.removeLayer(drawLayer);
  drawLayer = L.featureGroup().addTo(map);
  for (const st of strokes) {
    L.polyline(st, { color: tok('--accent'), weight: 4, opacity: 0.95 }).addTo(drawLayer);
    L.circleMarker(st[0], {
      radius: 5,
      color: tok('--warn'),
      fillColor: tok('--warn'),
      fillOpacity: 0.9,
      weight: 2,
    })
      .addTo(drawLayer)
      .bindTooltip('起点');
  }
  const m = strokesLength();
  let txt = strokes.length ? `${strokes.length} 笔 · ${(m / 1000).toFixed(2)} km` : '还没画';

  if (strokes.length && lastCheckpoints.length) {
    const flat: CoordPair[] = [];
    for (const st of strokes) flat.push(...st);
    let hit = 0;
    const missed: string[] = [];
    for (const c of lastCheckpoints) {
      const ll = coordOf(c);
      if (!ll) {
        missed.push(`#${c.index}`);
        continue;
      }
      let best = Number.POSITIVE_INFINITY;
      for (const q of flat) {
        const d = metersBetween(ll, q);
        if (d < best) best = d;
      }
      if (best < 25) hit++;
      else missed.push(`#${c.index}`);
    }
    txt += ` · 点位 ${hit}/${lastCheckpoints.length}`;
    if (missed.length) txt += `（漏 ${missed.join(',')}）`;
  }
  if (strokes.length) {
    const distEl = document.getElementById('rDist') as HTMLInputElement | null;
    const targetKm = Number.parseFloat(distEl?.value || '');
    const drawnKm = m / 1000;
    if (Number.isFinite(targetKm) && targetKm > 0) {
      const diff = targetKm - drawnKm;
      if (diff > targetKm * 0.1) {
        txt += ` · 目标 ${targetKm.toFixed(2)} km，还差 ${(diff * 1000).toFixed(0)} m`;
      } else if (diff < -targetKm * 0.3) {
        txt += ` · 比目标多 ${(-diff * 1000).toFixed(0)} m（成绩按 ${drawnKm.toFixed(2)} km 算）`;
      } else {
        txt += ` · 目标 ${targetKm.toFixed(2)} km ✓`;
      }
    }
    const flatAll: CoordPair[] = [];
    for (const st of strokes) flatAll.push(...st);
    if (flatAll.length >= 2) {
      const gap = metersBetween(flatAll[0], flatAll[flatAll.length - 1]);
      if (gap > 120) {
        txt += ` · ⚠ 起点和终点差 ${gap.toFixed(0)} m，超过 120 m 不会自动接上，`;
        txt += '提交会被判跳变，建议补一笔接回去';
      }
    }
  }
  const info = document.getElementById('drawInfo');
  if (info) info.textContent = txt;
}

function setDrawMode(on: boolean) {
  drawMode = on;
  if (!map) return;
  if (on) {
    map.dragging.disable();
    map.getContainer().style.cursor = 'crosshair';
    const btn = document.getElementById('drawStart');
    if (btn) btn.textContent = '绘制中…';
  } else {
    map.dragging.enable();
    map.getContainer().style.cursor = '';
    const btn = document.getElementById('drawStart');
    if (btn) btn.textContent = '继续绘制';
  }
}

function clearDrawing() {
  strokes = [];
  currentStroke = null;
  isPointerDown = false;
  redrawStrokes();
}

function useDrawing(): CoordPair[] | null {
  const usable = strokes.filter((s) => s.length >= 2);
  if (!usable.length) {
    dialog.warning({
      title: '先画一条线',
      content: '当前是手绘模式，但地图上还没有轨迹。请先点「开始绘制」画一条线，再生成或提交。',
      positiveText: '知道了',
    });
    return null;
  }
  const merged: CoordPair[] = [];
  for (const st of usable) {
    if (merged.length && metersBetween(merged[merged.length - 1], st[0]) < 30) {
      merged.push(...st.slice(1));
    } else {
      merged.push(...st);
    }
  }
  return merged;
}

/* ---------- 禁区标注 ---------- */
type BlockersState = 'idle' | 'loading' | 'ready' | 'error';

let blockMode = false;
let blockStart: L.LatLng | null = null;
let blockTemp: L.Rectangle | null = null;
let localBlockers: CoordPair[][] = [];
let blockLayer: L.LayerGroup | null = null;
let blockersState: BlockersState = 'idle';
let blockersError = '';

function blockerRectFromBounds(b: L.LatLngBounds): CoordPair[] {
  return [
    [b.getSouth(), b.getWest()],
    [b.getSouth(), b.getEast()],
    [b.getNorth(), b.getEast()],
    [b.getNorth(), b.getWest()],
  ];
}

/// 读取没成功前不许标注或保存：整份替换的写接口会把没读到的旧禁区一起删掉。
function syncBlockControls() {
  const start = document.getElementById('blockStart') as DomEl | null;
  const undo = document.getElementById('blockUndo') as DomEl | null;
  const save = document.getElementById('blockSave') as DomEl | null;
  const retry = document.getElementById('blockRetry') as DomEl | null;
  const ready = blockersState === 'ready';
  if (start) {
    start.disabled = !ready;
    start.textContent = blockMode ? '停止标注' : '标注禁区（画楼）';
  }
  if (undo) undo.disabled = !ready || !localBlockers.length;
  if (save) save.disabled = !ready;
  if (retry) {
    retry.style.display = blockersState === 'error' ? '' : 'none';
    retry.disabled = blockersState === 'loading';
  }
}

function drawBlockers() {
  if (!blockLayer) return;
  blockLayer.clearLayers();
  localBlockers.forEach((poly) => {
    L.polygon(poly, {
      color: tok('--bad'),
      weight: 2,
      dashArray: '5 3',
      fillOpacity: 0.18,
    }).addTo(blockLayer as L.LayerGroup);
  });
  const info = document.getElementById('blockInfo');
  if (info) {
    if (blockersState === 'loading') {
      info.textContent = '正在读取已存禁区…';
    } else if (blockersState === 'error') {
      info.textContent = `读取已存禁区失败，保存已禁用：${blockersError}`;
    } else {
      const n = localBlockers.length;
      info.textContent = blockMode
        ? n
          ? `拖拽继续圈，共 ${n} 块；画完点「保存禁区」`
          : '在地图上按住拖出一个矩形，把楼盖住'
        : n
          ? `已标注 ${n} 块禁区（轨迹会绕开）`
          : '还没标注禁区';
    }
  }
  syncBlockControls();
}

function setBlockMode(v: boolean) {
  if (v && blockersState !== 'ready') return;
  blockMode = v;
  const btn = document.getElementById('blockStart');
  if (btn) btn.textContent = v ? '停止标注' : '标注禁区（画楼）';
  if (map) map.getContainer().style.cursor = v ? 'crosshair' : '';
  if (!v && blockTemp) {
    blockTemp.remove();
    blockTemp = null;
  }
  blockStart = null;
  drawBlockers();
}

async function loadBlockers() {
  if (!map || blockersState === 'loading') return;
  const token = session.token();
  blockersState = 'loading';
  blockersError = '';
  drawBlockers();
  try {
    const r = await api.get<BlockersResult>('/api/blockers');
    if (!session.isCurrent(token)) return;
    localBlockers = (r.polys || []).map((p) => p.map((q) => [q[0], q[1]] as CoordPair));
    // 空列表也是一次成功的读取，不能当成「没读到」。
    blockersState = 'ready';
    drawBlockers();
  } catch (e) {
    if (!session.isCurrent(token)) return;
    blockersError = (e as Error).message;
    blockersState = 'error';
    drawBlockers();
  }
}

function initBlockers() {
  if (!map) return;
  const bound = map as unknown as { __blockBound?: boolean };
  if (bound.__blockBound) return;
  bound.__blockBound = true;
  blockLayer = L.layerGroup().addTo(map);
  const on = (id: string, fn: () => void) => {
    const el = document.getElementById(id);
    if (el) el.onclick = fn;
  };
  on('blockStart', () => setBlockMode(!blockMode));
  on('blockUndo', () => {
    if (blockersState !== 'ready' || !localBlockers.length) return;
    localBlockers.pop();
    drawBlockers();
  });
  on('blockSave', () => void saveBlockers());
  on('blockRetry', () => {
    if (blockersState !== 'loading') void loadBlockers();
  });
  syncBlockControls();
}

async function saveBlockers() {
  const btn = document.getElementById('blockSave') as DomEl | null;
  if (btn?.disabled || blockersState !== 'ready') return;
  // 打卡点回钉会撤销避让；一块盖住打卡点的禁区等于对那个点无效。
  if (lastCheckpoints.length && localBlockers.length) {
    const covered: string[] = [];
    lastCheckpoints.forEach((c, i) => {
      const ll = coordOf(c);
      if (!ll) return;
      if (localBlockers.some((poly) => pointInPoly(poly, ll[0], ll[1]))) {
        const name = (c.pointName || c.name || '').trim();
        covered.push(name ? `#${i + 1} ${name}` : `#${i + 1}`);
      }
    });
    if (covered.length) {
      const ok = await new Promise<boolean>((resolve) => {
        dialog.warning({
          title: '禁区压住了打卡点',
          content: () =>
            `以下打卡点落在要保存的禁区里：\n${covered.join('\n')}\n\n这些点必须经过，而绕行会被打卡点回钉撤销——这几块禁区对它们无效。想真正绕开就把禁区缩小，或挪开不要压住打卡点。\n\n仍然保存？`,
          positiveText: '仍然保存',
          negativeText: '取消',
          onPositiveClick: () => resolve(true),
          onNegativeClick: () => resolve(false),
          onClose: () => resolve(false),
          onEsc: () => resolve(false),
          onMaskClick: () => resolve(false),
        });
      });
      if (!ok) return;
    }
  }
  const token = session.token();
  busy(btn, true);
  try {
    const r = await api.post<BlockersResult>('/api/blockers', { polys: localBlockers });
    if (!session.isCurrent(token)) return;
    const info = document.getElementById('blockInfo');
    if (info) info.textContent = `已保存 ${r.saved} 块禁区，之后的轨迹会绕开`;
    setBlockMode(false);
  } catch (e) {
    if (!session.isCurrent(token)) return;
    const info = document.getElementById('blockInfo');
    if (info) info.textContent = `保存失败：${(e as Error).message}`;
  } finally {
    busy(btn, false);
    syncBlockControls();
  }
}

function pointInPoly(poly: CoordPair[], lat: number, lng: number): boolean {
  if (!Array.isArray(poly) || poly.length < 3) return false;
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const yi = poly[i][0];
    const xi = poly[i][1];
    const yj = poly[j][0];
    const xj = poly[j][1];
    if (yi > lat !== yj > lat && lng < ((xj - xi) * (lat - yi)) / (yj - yi) + xi) {
      inside = !inside;
    }
  }
  return inside;
}

function initDrawing() {
  if (!map) return;
  const m = map;
  const bound = map as unknown as { __drawBound?: boolean };
  if (bound.__drawBound) return;
  bound.__drawBound = true;
  const el = m.getContainer();

  const toLatLng = (ev: PointerEvent) => {
    const r = el.getBoundingClientRect();
    return m.containerPointToLatLng(L.point(ev.clientX - r.left, ev.clientY - r.top));
  };

  el.addEventListener('pointerdown', (ev) => {
    if (blockMode) {
      ev.preventDefault();
      blockStart = toLatLng(ev);
      blockTemp = L.rectangle(L.latLngBounds(blockStart, blockStart), {
        color: '#f85149',
        weight: 2,
        fillOpacity: 0.2,
      }).addTo(m);
      return;
    }
    if (!drawMode) return;
    if (eraseMode) {
      ev.preventDefault();
      isErasing = true;
      try {
        el.setPointerCapture(ev.pointerId);
      } catch {}
      const p = toLatLng(ev);
      eraseAt(p.lat, p.lng);
      return;
    }
    ev.preventDefault();
    isPointerDown = true;
    el.setPointerCapture(ev.pointerId);
    const ll = toLatLng(ev);
    currentStroke = [[ll.lat, ll.lng]];
    strokes.push(currentStroke);
    redrawStrokes();
  });

  el.addEventListener('pointermove', (ev) => {
    if (blockMode && blockStart && blockTemp) {
      blockTemp.setBounds(L.latLngBounds(blockStart, toLatLng(ev)));
      return;
    }
    if (isErasing) {
      ev.preventDefault();
      const p = toLatLng(ev);
      eraseAt(p.lat, p.lng);
      return;
    }
    if (!drawMode || !isPointerDown || !currentStroke) return;
    ev.preventDefault();
    const ll = toLatLng(ev);
    const last = currentStroke[currentStroke.length - 1];
    if (metersBetween(last, [ll.lat, ll.lng]) < 3) return;
    currentStroke.push([ll.lat, ll.lng]);
    redrawStrokes();
  });

  const finish = (ev: PointerEvent) => {
    if (blockMode && blockStart && blockTemp) {
      const b = blockTemp.getBounds();
      blockTemp.remove();
      blockTemp = null;
      blockStart = null;
      const dN = metersBetween([b.getSouth(), b.getWest()], [b.getNorth(), b.getEast()]);
      if (dN >= 8) {
        localBlockers.push(blockerRectFromBounds(b));
        drawBlockers();
      }
      return;
    }
    if (isErasing) {
      isErasing = false;
      try {
        el.releasePointerCapture(ev.pointerId);
      } catch {}
      redrawStrokes();
      return;
    }
    if (!isPointerDown) return;
    isPointerDown = false;
    currentStroke = null;
    try {
      el.releasePointerCapture(ev.pointerId);
    } catch {}
    redrawStrokes();
  };
  el.addEventListener('pointerup', finish);
  el.addEventListener('pointercancel', finish);
  el.addEventListener('pointerleave', finish);

  const on = (id: string, fn: () => void) => {
    const el2 = document.getElementById(id);
    if (el2) el2.onclick = fn;
  };
  on('drawStart', () => setDrawMode(!drawMode));
  on('drawUndo', () => {
    strokes.pop();
    redrawStrokes();
  });
  on('drawErase', () => {
    eraseMode = !eraseMode;
    const btn = document.getElementById('drawErase');
    if (btn) {
      btn.textContent = eraseMode ? '橡皮（开）' : '橡皮';
      btn.style.color = eraseMode ? 'var(--accent)' : '';
      btn.style.borderColor = eraseMode ? 'var(--accent)' : '';
    }
    window.setOut?.(
      eraseMode ? '橡皮已开：按住划过要删的那一段（12m 内）' : '橡皮已关，回到绘制',
      false,
    );
  });
  on('drawClear', clearDrawing);
  on('drawUse', () => {
    const merged = useDrawing();
    if (!merged) return;
    setDrawMode(false);
    const info = document.getElementById('drawInfo');
    if (info) {
      info.textContent = `已采用 ${(strokesLength() / 1000).toFixed(2)} km，点“生成轨迹”或直接提交`;
    }
  });
}

/* ---------- 预览与记录轨迹 ---------- */
function drawPreview(coords: CoordPair[] | null, fence: Fence | null, checkpoints?: Checkpoint[]) {
  if (!map) return;
  // 空点集通常是「这个围栏没有必到点」，沿用上一次查到的点位；切号时由
  // resetSessionView 显式清空，避免旧账号的点位被留下来。
  if (Array.isArray(checkpoints) && checkpoints.length) lastCheckpoints = checkpoints;
  const cps = lastCheckpoints;
  if (previewLayer) {
    map.removeLayer(previewLayer);
    previewLayer = null;
  }

  try {
    const group = L.featureGroup();
    const fring = fenceRing(fence);
    if (fring.length >= 3) {
      const poly = L.polygon(fring, {
        color: tok('--warn'),
        weight: 2,
        fillOpacity: 0.05,
        dashArray: '6 4',
      }).bindPopup(
        `围栏：${esc(fence?.name)}${
          fenceIsGcj(fence)
            ? ''
            : '<br><span style="color:var(--danger)">坐标系未转换，可能整体偏移</span>'
        }`,
      );
      group.addLayer(poly);
    }

    if (trackLayer) {
      map.removeLayer(trackLayer);
      trackLayer = null;
    }
    // 记录视角下只更新缓存，等切回预演再挂图层、调整视野。
    const inPreview = viewMode.value === 'preview';
    const path = coords ?? [];
    if (path.length) {
      trackLayer = L.layerGroup();
      L.polyline(path, { color: tok('--accent'), weight: 4, opacity: 0.9 }).addTo(trackLayer);
      showTrack.value = inPreview;
      if (inPreview) trackLayer.addTo(map);
    }

    if (cps.length) {
      for (const c of cps) {
        const ll = coordOf(c);
        if (!ll) continue;
        const known = c.passed === true || c.passed === false;
        const color =
          c.passed === true ? tok('--ok') : c.passed === false ? tok('--danger') : tok('--dim');
        const state =
          c.passed === true
            ? '✓ 轨迹经过'
            : c.passed === false
              ? `✗ 未经过（最近 ${c.nearest}m）`
              : '未生成轨迹，无法判断是否经过';
        group.addLayer(
          L.circleMarker(ll, {
            radius: 7,
            color,
            fillColor: color,
            fillOpacity: 0.85,
            weight: 2,
            dashArray: known ? undefined : '3 3',
          }).bindPopup(`打卡点 #${c.index}${c.name ? ` ${esc(c.name)}` : ''}<br>${state}`),
        );
      }
    }

    const anchor = readLocInputs();
    if (anchor) {
      const ag = toGcj02(anchor.lat, anchor.lng, anchor.coord);
      group.addLayer(
        L.circleMarker(ag, {
          radius: 9,
          color: tok('--fg'),
          fillColor: tok('--fg'),
          fillOpacity: 0.18,
          weight: 3,
        }).bindPopup(`你指定的中心点（${anchor.coord.toUpperCase()} 数值）`),
      );
    }

    previewLayer = group;
    if (!inPreview) return;
    previewLayer.addTo(map);
    const b = group.getBounds();
    if (b.isValid()) map.fitBounds(b, { padding: [30, 30] });
  } catch (e) {
    // 服务端围栏/点位异常时，旧预览已经摘掉，至少留下可读的错误而不是静默消失。
    if (previewLayer && map) {
      map.removeLayer(previewLayer);
      previewLayer = null;
    }
    if (trackLayer && map) {
      map.removeLayer(trackLayer);
      trackLayer = null;
    }
    window.setOut?.(`预览绘制失败：${(e as Error).message}`, true);
  }
}

function drawRecordTrack(pts: CoordPair[]) {
  if (!map) initMap();
  if (!map || !layer) return;
  // 选中记录就清屏；能不能画线由下面的点位数决定，避免上一条轨迹留在图上。
  layer.clearLayers();
  if (!Array.isArray(pts) || pts.length < 2) return;
  const line = L.polyline(pts, { color: tok('--ok'), weight: 4, opacity: 0.9 }).addTo(layer);
  L.circleMarker(pts[0], { radius: 6, color: tok('--ok'), fillOpacity: 1 }).addTo(layer);
  L.circleMarker(pts[pts.length - 1], { radius: 6, color: tok('--bad'), fillOpacity: 1 }).addTo(
    layer,
  );
  map.fitBounds(line.getBounds(), { padding: [24, 24] });
  map.invalidateSize();
}

/* ---------- 围栏下拉：选中后把锚点挪到该围栏中心 ---------- */
function onFenceChange() {
  const sel = document.getElementById('fenceSel') as HTMLSelectElement | null;
  if (!sel || sel.value === '') return;
  const f = (window.__fences || [])[Number(sel.value)];
  const c = f && fenceCenter(f);
  if (!c) return;
  const [gl, go] = bd09ToGcj02(c[0], c[1]);
  setPickLocation(gl, go, false);
  const coordEl = document.getElementById('llCoord') as HTMLSelectElement | null;
  if (coordEl) coordEl.value = 'gcj02';
  const info = document.getElementById('llInfo');
  if (info) {
    info.textContent = `已切到「${(f?.name || `场地 ${Number(sel.value) + 1}`).trim()}」`;
  }
  if (map && Number.isFinite(gl) && Number.isFinite(go)) {
    map.setView([gl, go], Math.max(map.getZoom(), 16));
  }
}

/* 切号是重置点：手绘、锚点、围栏选项、预览、打卡点与禁区全部属于旧账号，
 * 不清掉就会被当成新账号的数据提交或用于命中统计。 */
function resetSessionView() {
  setDrawMode(false);
  eraseMode = false;
  const eraseBtn = document.getElementById('drawErase');
  if (eraseBtn) {
    eraseBtn.textContent = '橡皮';
    eraseBtn.style.color = '';
    eraseBtn.style.borderColor = '';
  }
  clearDrawing();
  setPickMode(false);
  setEndPickMode(false);
  clearLoc();
  resetFenceSelect();
  if (previewLayer && map) {
    map.removeLayer(previewLayer);
    previewLayer = null;
  }
  if (trackLayer && map) {
    map.removeLayer(trackLayer);
    trackLayer = null;
  }
  if (layer) layer.clearLayers();
  lastCheckpoints = [];
  localBlockers = [];
  blockersState = 'idle';
  blockersError = '';
  setBlockMode(false);
  if (blockLayer) blockLayer.clearLayers();
  const info = document.getElementById('blockInfo');
  if (info) info.textContent = '切换账号后重新读取禁区…';
  syncBlockControls();
}

watch(showRec, (on) => {
  if (!map || !layer) return;
  if (on) layer.addTo(map);
  else map.removeLayer(layer);
});
watch(showTrack, (on) => {
  if (!map || !trackLayer) return;
  if (on) trackLayer.addTo(map);
  else map.removeLayer(trackLayer);
});
/* 两种视角互斥：看记录时只留记录轨迹，看预演时只留预览轨迹。
 * 图层开关已不再暴露到界面，进入哪个视角由这里决定。 */
watch(viewMode, (m) => {
  showRec.value = m === 'record';
  showTrack.value = m === 'preview';
  // 围栏、打卡点与中心点同属预演，看记录时一并让位；切回预演再挂回来。
  if (!map) return;
  if (m === 'record') {
    if (previewLayer) map.removeLayer(previewLayer);
  } else if (previewLayer) {
    previewLayer.addTo(map);
  }
});

/* 地图在登录层后面挂载，容器当时是 display:none。可见后必须让它重新量
 * 尺寸，并按当前账号重取围栏与禁区；Leaflet 会缓存第一次读到的 0×0。 */
watch(
  [entered, sessionId],
  ([visible]) => {
    if (!visible) return;
    void nextTick(() => {
      if (!map) initMap();
      if (!map) return;
      map.invalidateSize();
      void fitToAccountArea();
      void loadBlockers();
    });
  },
  { immediate: true },
);

onMounted(() => {
  window.paceInitDrawing = initDrawing;
  window.paceSetDrawMode = setDrawMode;
  window.paceRedrawStrokes = redrawStrokes;
  window.paceDrawPreview = (coords, fence, checkpoints) =>
    drawPreview((coords as CoordPair[] | null) ?? null, fence, checkpoints);
  window.paceLocBody = locBody;
  window.paceEndBody = endBody;
  window.paceSetPickLocation = setPickLocation;
  window.paceClearLoc = clearLoc;
  window.useDrawing = useDrawing;
  window.drawRecordTrack = drawRecordTrack;
  unregisterMapInvalidator = registerMapInvalidator(() => map?.invalidateSize());
  document.addEventListener('pace:session-reset', resetSessionView);
  const sel = document.getElementById('fenceSel');
  if (sel) sel.onchange = onFenceChange;
});

onBeforeUnmount(() => {
  clearTimeout(locSyncTimer);
  document.removeEventListener('pace:session-reset', resetSessionView);
  unregisterMapInvalidator?.();
  unregisterMapInvalidator = null;
  delete window.paceInitDrawing;
  delete window.paceSetDrawMode;
  delete window.paceRedrawStrokes;
  delete window.paceDrawPreview;
  delete window.paceLocBody;
  delete window.paceEndBody;
  delete window.paceSetPickLocation;
  delete window.paceClearLoc;
  delete window.useDrawing;
  delete window.drawRecordTrack;
  map?.remove();
  map = null;
  layer = null;
  previewLayer = null;
  trackLayer = null;
  drawLayer = null;
  blockLayer = null;
  lastCheckpoints = [];
});
</script>

<template>
  <div class="map-body">
    <div id="map"></div>
  </div>
</template>
