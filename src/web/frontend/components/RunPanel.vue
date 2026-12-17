<script setup lang="ts">
/* 刷跑面板：参数、预演/判定、提交确认。
 *
 * 地图交互（选点、手绘、禁区）由 MapView 负责；这里保留原来的输入框 id，
 * MapView 直接读写它们。提交前确认改用 NDialog，不再用原生 confirm。
 */

import { useDialog } from 'naive-ui';
import { computed, h, onBeforeUnmount, onMounted, ref, watch } from 'vue';
import { api } from '../composables/useConsole';
import { sessionDisplayName, sessionUid } from '../composables/useConsoleSession';
import { invalidateMapSize } from '../composables/useMapControl';
import { useSession } from '../composables/useSession';
import { useViewMode } from '../composables/useViewMode';
import type { CoordPair, PaceItem } from '../lib/track';
import type { Checkpoint, Fence, PlanResult, RunResult, StartAt } from '../types/api';
import PaceChart from './PaceChart.vue';

type RunMode = 'free' | 'draw' | 'stadium' | 'stadium_spatial';
type WhenMode = 'now' | 'at' | 'ago' | 'rand';

const dialog = useDialog();
const session = useSession();
const { setView } = useViewMode();

const distance = ref(2);
const duration = ref(12);
const autoDur = ref(true);
const paceMin = ref(5.5);
const paceMax = ref(6.6);
const runMode = ref(1);
const mode = ref<RunMode>('free');
const lane = ref(1);
const when = ref<WhenMode>('now');
const at = ref('07:30');
const days = ref(0);
const ago = ref(60);
const altMin = ref('');
const altMax = ref('');
const steps = ref<number | null>(null);
const noRoads = ref(false);
const submitting = ref(false);
const planning = ref(false);
const planHtml = ref('');
const chartItems = ref<PaceItem[]>([]);

const esc = (s: unknown) =>
  String(s).replace(
    /[&<>"']/g,
    (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[c] as string,
  );

const scope = () => sessionUid();
const el = (id: string) => document.getElementById(id) as HTMLInputElement | null;

function anchorText() {
  const lat = (el('llLat')?.value || '').trim();
  const lng = (el('llLng')?.value || '').trim();
  return lat && lng ? `${lat}, ${lng}` : '配置锚点';
}

function accountName() {
  return sessionDisplayName() || '—';
}

/* ---------- 时长与配速 ---------- */
function paceRange(): [number, number] {
  const a = Number(paceMin.value);
  const b = Number(paceMax.value);
  const lo = Number.isFinite(a) && a >= 2 && a <= 12 ? a : 5.5;
  const hi = Number.isFinite(b) && b >= 2 && b <= 12 ? b : 6.6;
  return [Math.min(lo, hi), Math.max(lo, hi)];
}

function autoDuration(dist: number): number {
  const [lo, hi] = paceRange();
  const pace = lo + Math.random() * (hi - lo);
  // 落到 1 秒粒度，看起来就是真跑出来的。
  return Math.max(3, Math.round(dist * pace * 60) / 60);
}

function fmtPaceMin(v: number): string {
  if (!(v > 0)) return '—';
  const m = Math.floor(v);
  const sec = Math.round((v - m) * 60);
  return `${m}'${String(sec).padStart(2, '0')}"`;
}

/// 勾了自动就现随机一个并回填输入框，保证界面上的时长就是提交用的时长。
function readDur(dist: number): number {
  if (!autoDur.value) return Number(duration.value) || 0;
  const d = autoDuration(dist);
  duration.value = Number(d.toFixed(2));
  return d;
}

/// 海拔区间：两个框都真的填了、且上界大于下界 1m 以上才发。
/// 不能先 Number() 再判断：`Number('')` 是 0，会把「只填了最高」当成 0~500。
function altBody(): Record<string, unknown> {
  const rawLo = String(altMin.value).trim();
  const rawHi = String(altMax.value).trim();
  if (!rawLo || !rawHi) return {};
  const lo = Number(rawLo);
  const hi = Number(rawHi);
  if (!Number.isFinite(lo) || !Number.isFinite(hi) || hi <= lo + 1) return {};
  return { altMin: lo, altMax: hi };
}

const durHint = ref('');
const whenLabel = computed(
  () => ({ now: '现在', at: '指定时刻', ago: 'N 分钟前', rand: '当天随机' })[when.value],
);
const resultHtml = computed(
  () => planHtml.value || '<div class="hint">生成轨迹或提交后显示结果</div>',
);
watch([autoDur, paceMin, paceMax, distance, duration], () => {
  if (!autoDur.value) {
    durHint.value = '';
  } else {
    const dist = Number(distance.value) || 2;
    const [lo, hi] = paceRange();
    durHint.value = `（${fmtPaceMin(lo)}~${fmtPaceMin(hi)}/km → ${(dist * lo).toFixed(1)}~${(dist * hi).toFixed(1)} 分）`;
  }
  // 手绘的「目标 X km，还差 Y m」要跟着距离/配速变化重算，否则画完再改距离差值不动。
  if (mode.value === 'draw') window.paceRedrawStrokes?.();
});

/* ---------- 路线模式 ---------- */
const modeHint: Record<RunMode, string> = {
  free: '已切到自动规划：算法按围栏和点位算路',
  draw: '已切到手绘：先点「开始绘制」，再在地图上按住拖动画出路线',
  stadium: '已切到操场绕圈：按服务端点位编号生成',
  stadium_spatial:
    '已切到空间顺序：沿操场周围的点位顺序绕圈；需在线预演，成绩可能受点位顺序规则影响',
};

watch(mode, (v) => {
  if (v === 'draw') {
    window.paceInitDrawing?.();
    document.getElementById('map')?.scrollIntoView({ behavior: 'smooth', block: 'center' });
    // 对齐上游：手绘切换要等滚动开始后再让地图按当前容器重排一次。
    requestAnimationFrame(() => invalidateMapSize());
  } else {
    window.paceSetDrawMode?.(false);
  }
  // 切跑法后上一种跑法的结果不再适用；提示同时会清掉旧曲线。
  setOut(modeHint[v]);
});

/* ---------- 确认框 ---------- */
let activeDialogCloser: (() => void) | null = null;

function confirmDialog(title: string, content: string, positiveText: string): Promise<boolean> {
  return new Promise((resolve) => {
    let settled = false;
    const finish = (value: boolean): void => {
      if (settled) return;
      settled = true;
      activeDialogCloser = null;
      resolve(value);
    };
    const dlg = dialog.warning({
      title,
      content: () => h('div', { style: 'white-space: pre-wrap' }, content),
      positiveText,
      negativeText: '取消',
      onPositiveClick: () => finish(true),
      onNegativeClick: () => finish(false),
      onClose: () => finish(false),
      onEsc: () => finish(false),
      onMaskClick: () => finish(false),
    });
    // 创建过程中就被同步确认的测试替身不会再留可关闭的句柄。
    if (settled) return;
    activeDialogCloser = () => {
      dlg.destroy();
      finish(false);
    };
  });
}

/// 账号切换时收起尚未确认的提交/时间对话框，避免把旧账号的参数提交出去。
function closeRunReview(): void {
  activeDialogCloser?.();
}

/* ---------- 起点时间 ---------- */
/// `durMin` 由调用方先算好并贯穿校验、确认框与请求体，避免自动时长现算两次。
async function resolveStartAt(durMin?: number): Promise<StartAt | null> {
  if (when.value === 'now') return null;
  const dur = Math.round(Number(durMin ?? duration.value) * 60) || 720;
  const qs = new URLSearchParams({ mode: when.value, dur: String(dur) });
  if (when.value === 'at') {
    qs.set('hhmm', at.value || '07:30');
    qs.set('days', String(days.value || 0));
  } else if (when.value === 'ago') {
    qs.set('minutes', String(ago.value || 60));
  } else if (when.value === 'rand') {
    qs.set('days', String(days.value || 0));
  }
  const r = await api.get<StartAt>(`/api/starttimes?${qs.toString()}`);
  if (r.clamped) {
    const ok = await confirmDialog(
      '时间需要调整',
      `你选的时间会让结束时刻落在未来。\n\n已自动提前到：${r.startText}\n结束：${r.stopText}\n\n继续？`,
      '继续',
    );
    if (!ok) throw new Error('已取消');
  }
  return r;
}

/* ---------- 结果渲染 ---------- */
/// 只更新预演缓存：请求在途时用户可能切去看记录，响应回来不能把视角抢回去。
function previewMeta(detail: string, badge = ''): void {
  setView('preview', { detail, badge }, false);
}

/// 用户主动发起生成/提交：切到预演视角，旧记录不该和这次动作同时显示。
function previewStart(detail: string): void {
  setView('preview', { detail, badge: '' });
}

/// 与记录详情同一套网格单元：标签在上、值在下。
function cell(label: string, valueHtml: string, cls = ''): string {
  return `<div class="stat"><span>${esc(label)}</span><b${cls ? ` class="${cls}"` : ''}>${valueHtml}</b></div>`;
}

function setOut(text: string, err = false) {
  // 曲线与文字是两条独立状态；结果被替换时必须一起清掉，否则旧的配速曲线
  // 会挂在新的错误或提示下面。
  chartItems.value = [];
  planHtml.value = text ? `<div class="msg ${err ? 'err' : ''}">${esc(text)}</div>` : '';
  if (err) reveal();
}

function reveal() {
  if (!window.matchMedia('(max-width: 1023px)').matches) return;
  document.getElementById('resultPanel')?.scrollIntoView({ behavior: 'smooth', block: 'start' });
}

function buildPlanHtml(r: PlanResult): string {
  const modeTxt =
    {
      free: '自由路线',
      draw: '手绘轨迹',
      stadium: '操场绕圈（点位编号）',
      stadium_spatial: '操场绕圈（空间顺序）',
    }[mode.value] || '自由路线';
  const acTxt =
    r.stepAutocorr != null
      ? `${r.stepAutocorr.toFixed(3)} ${r.stepAutocorr < 0.1 ? '(偏低)' : '(正常)'}`
      : '-';
  const issueHtml = (r.issues || []).length
    ? (r.issues || [])
        .map((t) => {
          const cls = t.includes('致命') ? 'err' : t.includes('警告') ? 'warn' : '';
          return `<div class="msg ${cls}" style="margin-top:4px">${esc(t)}</div>`;
        })
        .join('')
    : '<div class="msg" style="margin-top:6px">自检全部通过</div>';
  const fenceCell = r.fence
    ? cell(
        '围栏',
        `${esc(r.fence.name)}${r.fence.fallback ? `（兜底 ${Math.round(r.fence.distance || 0)}m）` : ''}`,
        r.fence.fallback ? 'warn' : 'ok',
      )
    : cell('围栏', '未取到', 'warn');
  const logs = r.logs || [];
  const joined = logs.join('\n');
  let roadCell = '';
  let roadNote = '';
  if (/\[tiles\] 沿瓦片道路/.test(joined)) {
    roadCell = cell('路网', '按高德瓦片道路', 'ok');
  } else if (/\[roads\] 路网 .*按真实道路规划/.test(joined)) {
    roadCell = cell('路网', '按 OSM 真实道路', 'ok');
  } else {
    const reasons = logs.filter(
      (l) =>
        /^\[(roads|tiles|track)\]/.test(l) &&
        /(失败|没拿到|只有|改走|跳变|不连通|退回|不按)/.test(l),
    );
    const why = reasons.length ? reasons[reasons.length - 1] : '没有路网数据';
    roadCell = cell('路网', '未按路网', 'warn');
    roadNote = `<div class="msg warn">${esc(why)}<br>几何规划只在围栏里铺线，不认道路和楼，轨迹会穿过去。</div>`;
  }
  const spatialNote =
    mode.value === 'stadium_spatial'
      ? '<div class="msg warn">空间顺序可能与服务端点位编号顺序不同；请核对预演地图与结果。</div>'
      : '';
  const coordCount = r.coords?.length || 0;
  const cells: string[] = [
    cell('模式', `${r.online ? '已连服务端' : '本地合成'} · ${esc(modeTxt)}`),
    fenceCell,
  ];
  if (r.checkpointTotal != null) {
    const ok = r.checkpointPassed === r.checkpointTotal;
    cells.push(
      cell('打卡点', `${r.checkpointPassed || 0} / ${r.checkpointTotal} 经过`, ok ? 'ok' : 'err'),
    );
  }
  if (r.policy) {
    cells.push(cell('规则最小里程', `${r.policy.minDistance} m`));
    cells.push(cell('规则有效时长', `${r.policy.validTime} s`));
  }
  cells.push(
    cell('实际里程', `${r.actualLength} m`),
    cell('轨迹点数', `${r.pointCount}`),
    cell(
      '地图',
      coordCount ? `已画 ${coordCount} 点` : '没有轨迹点可画',
      coordCount ? 'ok' : 'warn',
    ),
    cell('时间桶', `${r.bucketCount}`),
    cell('平均步频', `${(r.avgCadence ?? 0).toFixed(1)} 步/分`),
    cell('步数自相关', esc(acTxt)),
  );
  if (r.trackMode) {
    const m =
      {
        stadium: '操场绕圈（点位编号）',
        stadium_spatial: '操场绕圈（空间顺序）',
        route: '围栏路线',
        draw: '手绘轨迹',
      }[r.trackMode] || r.trackMode;
    const warn = r.stadiumFallback;
    cells.push(
      cell(
        '实际路线',
        `${esc(m)}${warn ? '（操场判定失败，已退回路线规划）' : ''}`,
        warn ? 'err' : 'ok',
      ),
    );
  }
  cells.push(roadCell);
  cells.push(cell('自检', esc(r.issueSummary), r.blocked ? 'err' : 'ok'));

  return `
    <div class="detail-grid">${cells.join('')}</div>
    ${spatialNote}
    ${roadNote}
    ${issueHtml}
    ${logs.length ? `<details style="margin-top:8px"><summary style="cursor:pointer;color:var(--dim)">流程日志（${logs.length} 条）</summary><pre class="mono logpre" style="max-height:200px;overflow:auto;white-space:pre-wrap">${esc(logs.join('\n'))}</pre></details>` : ''}
    ${r.note ? `<div class="note">${esc(r.note)}</div>` : ''}`;
}

function buildSubmitHtml(r: RunResult): string {
  const cells = [
    cell('记录 id', esc(r.recordId ?? '—'), 'mono'),
    cell('里程', `${r.distance} m`),
    cell('步数', `${r.steps}`),
    cell('步频', `${(r.cadence || 0).toFixed(1)} 步/分`),
    cell('明细 key', `${r.obsKeys || 0} 个已上传`),
  ];
  return `
    <div class="msg ${r.submitted ? 'ok' : 'warn'} result-headline">${r.submitted ? '✓ 提交成功' : '未提交'}</div>
    <div class="detail-grid">${cells.join('')}</div>
    ${
      (r.logs || []).length
        ? `<details style="margin-top:8px"><summary style="cursor:pointer;color:var(--dim)">流程日志</summary><pre class="mono logpre" style="max-height:240px;overflow:auto;white-space:pre-wrap">${esc((r.logs || []).join('\n'))}</pre></details>`
        : ''
    }`;
}

/// 预演只给几何坐标：等时间采样下用相邻点距离反推瞬时配速。
function paceFromCoords(coords: CoordPair[] | null | undefined, durationSec: number) {
  const path = Array.isArray(coords) ? coords : [];
  const n = path.length;
  if (n < 3 || !(durationSec > 0)) return null;
  const dt = durationSec / (n - 1);
  const items: PaceItem[] = [];
  for (let i = 0; i < n; i++) {
    let v = 0;
    if (i > 0) v = metersBetween(path[i - 1], path[i]) / dt;
    items.push({ totalTime: i * dt, speed: v > 0 ? 1000 / (60 * v) : 0 });
  }
  return items;
}

function metersBetween(a: CoordPair, b: CoordPair) {
  const R = 6371000;
  const rad = (d: number) => (d * Math.PI) / 180;
  const dLat = rad(b[0] - a[0]);
  const dLng = rad(b[1] - a[1]);
  const x = dLng * Math.cos(rad((a[0] + b[0]) / 2));
  return R * Math.sqrt(x * x + dLat * dLat);
}

/* ---------- 预演与提交 ---------- */
let planSeq = 0;

/// 距离/时长先校验再请求补跑时刻：填错时不该先打一次 /api/starttimes。
function validateRunInputs(): { dist: number; dur: number } | null {
  const dist = Number(distance.value);
  if (!(dist > 0)) {
    setOut('距离和时长要填正数', true);
    return null;
  }
  const dur = readDur(dist);
  if (!(dur > 0)) {
    setOut('距离和时长要填正数', true);
    return null;
  }
  return { dist, dur };
}

/// 手绘模式下取当前笔迹；`null` 表示没有可提交的线，调用方必须中断。
function drawingPath(): CoordPair[] | null | undefined {
  if (mode.value !== 'draw') return undefined;
  const m = window.useDrawing?.();
  return m && m.length >= 2 ? m : null;
}

async function plan() {
  if (planning.value) return;
  // 点生成就离开记录视角：旧记录不该和这次预演同时在屏幕上。
  previewStart('生成中…');
  if (!scope()) {
    setOut('先在账号列表点「查看」，选择要生成轨迹的账号', true);
    previewMeta('生成失败');
    return;
  }
  planning.value = true;
  const seq = ++planSeq;
  const token = session.token();
  try {
    const inputs = validateRunInputs();
    if (!inputs) {
      previewMeta('生成失败');
      return;
    }
    const customPath = drawingPath();
    if (customPath === null) {
      previewMeta('生成失败');
      return;
    }
    let st: StartAt | null = null;
    try {
      st = await resolveStartAt(inputs.dur);
    } catch (e) {
      if (!session.isCurrent(token) || seq !== planSeq) return;
      if ((e as Error).message !== '已取消') {
        setOut((e as Error).message, true);
        previewMeta('生成失败');
      } else {
        previewMeta('已取消');
      }
      return;
    }
    const stepsNum = Number(steps.value);

    setOut('生成中…');
    previewMeta('生成中…');
    const r = await api.post<PlanResult>('/api/plan', {
      distance: inputs.dist,
      duration: inputs.dur,
      steps: Number.isFinite(stepsNum) && stepsNum > 0 ? Math.trunc(stepsNum) : 0,
      mode: mode.value,
      lane: Number(lane.value) || 1,
      preferRoads: !noRoads.value,
      sportType: Number(runMode.value) || 1,
      runMode: (Number(runMode.value) || 1) === 1 ? 1 : 2,
      startAtMs: st ? st.startMs : undefined,
      ...(window.paceLocBody?.() || {}),
      ...(window.paceEndBody?.() || {}),
      customPath,
    });
    if (seq !== planSeq || !session.isCurrent(token)) return;
    planHtml.value = buildPlanHtml(r);
    chartItems.value = paceFromCoords(r.coords, (r.duration ?? inputs.dur) * 60) || [];
    window.paceDrawPreview?.(r.coords, r.fence ?? null, r.checkpoints);
    previewMeta(`${inputs.dist} km / ${inputs.dur.toFixed(1)} 分`, '未提交');
    reveal();
  } catch (e) {
    if (seq !== planSeq || !session.isCurrent(token)) return;
    setOut((e as Error).message, true);
    previewMeta('生成失败');
  } finally {
    if (seq === planSeq) planning.value = false;
  }
}

async function run() {
  if (submitting.value) return;
  if (!scope()) {
    setOut('先在账号列表点「查看」，选择要提交的账号', true);
    previewMeta('提交失败');
    return;
  }
  submitting.value = true;
  const token = session.token();
  try {
    const inputs = validateRunInputs();
    if (!inputs) {
      previewMeta('提交失败');
      return;
    }
    const customPath = drawingPath();
    if (customPath === null) return;
    let st: StartAt | null = null;
    try {
      st = await resolveStartAt(inputs.dur);
    } catch (e) {
      if (!session.isCurrent(token)) return;
      if ((e as Error).message !== '已取消') {
        setOut((e as Error).message, true);
        previewMeta('提交失败');
      }
      return;
    }
    const modeNum = Number(runMode.value) || 1;
    const modeName = modeNum === 4 ? '户外跑' : '记分跑';
    const caution =
      mode.value === 'stadium_spatial' ? '空间顺序可能与点位编号顺序不同，记录可能无效。' : '';
    const whenText = st ? `${st.startText} ~ ${st.stopText}` : '现在';
    const accountId = scope();
    const ok = await confirmDialog(
      '确认提交',
      `账号：${accountName()}\n跑法：${modeName}\n目标：${inputs.dist} km / ${inputs.dur.toFixed(1)} 分\n开始：${whenText}\n锚点：${anchorText()}\n${caution ? `${caution}\n` : ''}\n不可撤回 · 10 分钟内不要重复提交`,
      '提交',
    );
    if (!ok || !session.isCurrent(token)) return;

    setOut('提交中，别关页面…');
    previewStart('提交中…');
    const r = await api.post<RunResult>('/api/run', {
      distance: inputs.dist,
      duration: inputs.dur,
      expectUid: accountId || undefined,
      runMode: modeNum === 1 ? 1 : 2,
      sportType: modeNum,
      mode: mode.value,
      lane: Number(lane.value) || 1,
      preferRoads: !noRoads.value,
      ...altBody(),
      startAtMs: st ? st.startMs : undefined,
      ...(window.paceLocBody?.() || {}),
      ...(window.paceEndBody?.() || {}),
      customPath,
    });
    if (!session.isCurrent(token)) return;
    planHtml.value = buildSubmitHtml(r);
    chartItems.value = [];
    previewMeta(
      `${inputs.dist} km / ${inputs.dur.toFixed(1)} 分`,
      r.submitted ? '已提交' : '未提交',
    );
    document.dispatchEvent(new CustomEvent('pace:records-reload'));
    document.dispatchEvent(new CustomEvent('pace:accounts-reload', { detail: { force: true } }));
    reveal();
  } catch (e) {
    if (!session.isCurrent(token)) return;
    planHtml.value = `<div class="msg err">提交失败</div><pre class="mono logpre" style="white-space:pre-wrap;max-height:300px;overflow:auto">${esc((e as Error).message)}</pre>`;
    previewMeta('提交失败');
    reveal();
  } finally {
    submitting.value = false;
  }
}

/// 切号后上一账号的预演结果不能留在中栏，否则与归属栏的「尚未生成」矛盾。
function resetResults(): void {
  setOut('');
}

onMounted(() => {
  window.setOut = setOut;
  window.readDur = readDur;
  window.altBody = altBody;
  window.resolveStartAt = resolveStartAt;
  window.paceCloseRunReview = closeRunReview;
  document.addEventListener('pace:session-reset', resetResults);
});

onBeforeUnmount(() => {
  delete window.setOut;
  delete window.readDur;
  delete window.altBody;
  delete window.resolveStartAt;
  delete window.paceCloseRunReview;
  document.removeEventListener('pace:session-reset', resetResults);
});
</script>

<template>
  <Teleport to="#vue-run">
    <section class="panel form-panel">
      <div class="panel-head">
        <div>
          <h2>刷跑</h2>
          <p>一天一条</p>
        </div>
      </div>

      <div class="form-body">
        <section class="group">
          <div class="group-head"><h3>基础参数</h3></div>
          <div class="fields cols-2">
            <label class="run-field">
              <span>跑法</span>
              <select id="rRunMode" v-model.number="runMode">
                <option :value="1">记分跑</option>
                <option :value="4">户外跑</option>
              </select>
            </label>
            <label class="run-field">
              <span>路线</span>
              <select id="rMode" v-model="mode">
                <option value="free">自动规划</option>
                <option value="draw">手绘轨迹</option>
                <option value="stadium">操场绕圈</option>
                <option value="stadium_spatial">操场绕圈（空间序）</option>
              </select>
            </label>
            <label v-show="mode === 'stadium'" class="run-field">
              <span>道次</span>
              <select id="rLane" v-model.number="lane">
                <option v-for="n in 8" :key="n" :value="n">{{ n }}</option>
              </select>
            </label>
            <label class="run-field">
              <span>距离 <em>km</em></span>
              <input id="rDist" v-model.number="distance" type="number" step="0.1" min="0.5" max="21" />
            </label>
            <div class="run-field">
              <span>时长 <em>分</em></span>
              <span class="input-pair">
                <input
                  id="rDur" v-model.number="duration"
                  type="number"
                  step="0.1"
                  min="3"
                  max="180"
                  :readonly="autoDur"
                  aria-label="时长 分钟"
                />
                <label class="check"><input id="rAutoDur" v-model="autoDur" type="checkbox" /> 自动</label>
              </span>
            </div>
            <div class="run-field">
              <span>配速 <em>分/km</em></span>
              <span class="input-pair">
                <input
                  id="rPaceMin" v-model.number="paceMin"
                  type="number"
                  step="0.1"
                  min="2"
                  max="12"
                  aria-label="配速下限 分每公里"
                />
                <span class="tilde">~</span>
                <input
                  id="rPaceMax" v-model.number="paceMax"
                  type="number"
                  step="0.1"
                  min="2"
                  max="12"
                  aria-label="配速上限 分每公里"
                />
              </span>
            </div>
            <label class="run-field">
              <span>开始时间</span>
              <select id="rWhen" v-model="when">
                <option value="now">现在</option>
                <option value="at">指定时刻</option>
                <option value="ago">N 分钟前</option>
                <option value="rand">当天随机</option>
              </select>
            </label>
            <label v-show="when === 'at'" class="run-field">
              <span>时刻</span>
              <input id="rAt" v-model="at" type="time" />
            </label>
            <label v-show="when === 'at' || when === 'rand'" class="run-field">
              <span>几天前</span>
              <input id="rDays" v-model.number="days" type="number" min="0" max="3" />
            </label>
            <label v-show="when === 'ago'" class="run-field">
              <span>分钟前</span>
              <input id="rAgo" v-model.number="ago" type="number" min="1" max="4320" />
            </label>
          </div>
          <div v-show="mode === 'draw'" class="draw-wrap">
            <p class="hint">在地图上按住拖动画出路线，起点就是开跑位置。画完点「用这条轨迹」。</p>
            <div class="button-row">
              <button id="drawStart" class="ghost small">开始绘制</button>
              <button id="drawUndo" class="ghost small">撤销上一笔</button>
              <button
                id="drawErase"
                class="ghost small"
                title="按住划过要删掉的那一段，只擦局部，不用重画整圈"
              >
                橡皮
              </button>
              <button id="drawClear" class="ghost small">清空</button>
              <button id="drawUse" class="small">用这条轨迹</button>
              <span id="drawInfo" class="hint"></span>
            </div>
          </div>
          <div id="durHint" class="hint">{{ durHint }}</div>
        </section>

        <section class="group">
          <div class="group-head"><h3>起点与围栏</h3></div>
          <div class="fields cols-2">
            <label class="run-field">
              <span>纬度</span>
              <input id="llLat" type="number" step="0.000001" placeholder="留空 = 用围栏" aria-label="纬度" />
            </label>
            <label class="run-field">
              <span>经度</span>
              <input id="llLng" type="number" step="0.000001" placeholder="留空 = 用围栏" aria-label="经度" />
            </label>
            <label class="run-field">
              <span>坐标来源</span>
              <select id="llCoord">
                <option value="gcj02">高德 / 腾讯</option>
                <option value="bd09">百度</option>
                <option value="wgs84">GPS 原始</option>
              </select>
            </label>
            <label class="run-field">
              <span>校区 / 场地</span>
              <select id="fenceSel">
                <option value="">先查一次</option>
              </select>
            </label>
            <div class="run-field field-wide">
              <span>定位</span>
              <div class="button-row">
                <button id="llGo" class="primary small" type="button">定位</button>
                <button id="llPick" class="ghost small" type="button">地图选点</button>
                <button
                  id="llFetch"
                  class="ghost small"
                  type="button"
                  title="只拉围栏和必到点，不生成轨迹"
                >
                  查询点位
                </button>
                <button
                  id="netcheckBtn"
                  class="ghost small"
                  type="button"
                  title="分别探测 Overpass 与高德瓦片，生成慢时用它定位是哪条链路"
                >
                  网络自检
                </button>
                <button id="llClear" class="ghost small" type="button">清空</button>
              </div>
            </div>
            <span id="llInfo" class="hint field-wide"></span>
            <pre id="ncOut" class="mono field-wide" style="display: none"></pre>
          </div>
        </section>

        <details class="group advanced">
          <summary>高级设置</summary>
          <div class="fields cols-2">
            <div class="run-field">
              <span>海拔 <em>m</em></span>
              <span class="input-pair">
                <input id="rAltMin" v-model="altMin" type="number" placeholder="最低" step="1" min="-500" max="9000" />
                <span class="tilde">~</span>
                <input id="rAltMax" v-model="altMax" type="number" placeholder="最高" step="1" min="-500" max="9000" />
              </span>
            </div>
            <label class="run-field">
              <span>步数</span>
              <input
                id="rSteps" v-model="steps"
                type="number"
                step="10"
                min="100"
                placeholder="自动"
                title="留空则按配速区间推算步数"
              />
            </label>
            <label class="run-field field-wide check-line">
              <input id="rNoRoads" v-model="noRoads" type="checkbox" /> 纯几何
            </label>
            <div class="run-field field-wide">
              <span>终点</span>
              <div class="fields cols-2">
                <label class="run-field">
                  <span>终点纬度</span>
                  <input id="endLat" type="number" step="0.000001" placeholder="留空 = 绕回起点" aria-label="终点纬度" />
                </label>
                <label class="run-field">
                  <span>终点经度</span>
                  <input id="endLng" type="number" step="0.000001" placeholder="留空 = 绕回起点" aria-label="终点经度" />
                </label>
              </div>
              <div class="button-row">
                <button class="ghost small" id="endPick">地图选终点</button>
                <button class="ghost small" id="endClear">清除终点</button>
                <span id="endInfo" class="hint">留空时跑完绕回起点</span>
              </div>
            </div>
            <div class="run-field field-wide">
              <span>禁区</span>
              <div class="button-row">
                <button id="blockStart" class="ghost small">标注禁区</button>
                <button id="blockUndo" class="ghost small">撤销上一块</button>
                <button id="blockSave" class="ghost small">保存禁区</button>
                <button id="blockRetry" class="ghost small" style="display: none">重试读取</button>
                <span id="blockInfo" class="hint"></span>
              </div>
            </div>
          </div>
        </details>
      </div>

      <div class="submit-bar">
        <div class="submit-summary">
          <b>{{ Number(distance || 0).toFixed(2) }} km</b><i>·</i>
          <b>{{ autoDur ? `${(Number(distance || 0) * paceRange()[0]).toFixed(1)}~${(Number(distance || 0) * paceRange()[1]).toFixed(1)} 分` : `${Number(duration || 0).toFixed(1)} 分` }}</b>
          <i>·</i><span>配速 {{ fmtPaceMin(paceRange()[0]) }}–{{ fmtPaceMin(paceRange()[1]) }}</span>
          <i>·</i><span>{{ whenLabel }}</span>
        </div>
        <div class="actions">
          <button type="button" :disabled="submitting || planning" @click="plan">生成轨迹</button>
          <button type="button" class="danger" :disabled="submitting || planning" @click="run">提交记录</button>
        </div>
      </div>
    </section>
  </Teleport>

  <Teleport to="#vue-result">
    <div id="planOut" class="planout" v-html="resultHtml"></div>
    <PaceChart v-if="chartItems.length" :items="chartItems" />
  </Teleport>
</template>
