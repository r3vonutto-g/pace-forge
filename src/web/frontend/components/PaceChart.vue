<script setup lang="ts">
/* 配速曲线（ECharts）。与旧 canvas 版保持同一套读数：
 *  - 只画 speed > 0 的点（起步窗口里的 0 不是真配速）
 *  - 4~10 分/公里是学校区间，超出的段标红
 *  - 细节模式把 20' 以上线性压进底部窄带，避免一个极端值把整张图压平
 *  - 全览模式纵轴跟随最大值
 * 统计数字（点数/偏快/偏慢/最慢）写进标题，与旧版一致。
 */

import type { EChartsOption } from 'echarts';
import { LineChart } from 'echarts/charts';
import {
  GridComponent,
  MarkAreaComponent,
  MarkLineComponent,
  TooltipComponent,
} from 'echarts/components';
import { use } from 'echarts/core';
import { CanvasRenderer } from 'echarts/renderers';
import { computed, onBeforeUnmount, onMounted, ref } from 'vue';
import VChart from 'vue-echarts';
import type { PaceItem } from '../lib/track';

use([
  CanvasRenderer,
  LineChart,
  GridComponent,
  MarkAreaComponent,
  MarkLineComponent,
  TooltipComponent,
]);

const props = defineProps<{ items: PaceItem[] }>();

const PACE_FLOOR = 4; // 学校要求的配速区间下限（分/公里）
const PACE_CEIL = 10; // 上限
const PACE_BODY_MAX = 20; // 细节视图主体刻度上限；更高的值进底部压缩带
const COMPRESS_RATE = 0.08; // 20' 以上每多 1' 只占 0.08' 的纵轴

const mode = ref<'detail' | 'full'>('detail');

interface PacePoint {
  t: number;
  raw: number;
}

const points = computed<PacePoint[]>(() => {
  const out: PacePoint[] = [];
  let t0: number | null = null;
  for (const p of props.items) {
    const t = Number(p.totalTime ?? 0);
    if (t0 === null) t0 = t;
    const speed = Number(p.speed);
    if (!Number.isFinite(speed) || speed <= 0) continue;
    out.push({ t: t - t0, raw: speed });
  }
  return out;
});

const stats = computed(() => {
  let fast = 0;
  let slow = 0;
  let maxV = 0;
  for (const p of points.value) {
    if (p.raw < PACE_FLOOR) fast += 1;
    else if (p.raw > PACE_CEIL) slow += 1;
    if (p.raw > maxV) maxV = p.raw;
  }
  const total = points.value.length;
  return { total, fast, slow, inRange: total - fast - slow, maxV };
});

/// 细节模式的纵轴压缩：20' 以上的点压进底部窄带，越慢越靠下。
function scaleY(raw: number) {
  if (mode.value === 'full' || raw <= PACE_BODY_MAX) return raw;
  return PACE_BODY_MAX + (raw - PACE_BODY_MAX) * COMPRESS_RATE;
}

const yMax = computed(() => {
  const maxV = stats.value.maxV;
  if (mode.value === 'full') return Math.max(maxV, PACE_CEIL);
  return maxV > PACE_BODY_MAX ? scaleY(maxV) : PACE_BODY_MAX;
});

const summary = computed(() => {
  const s = stats.value;
  const bits = [`配速（分/公里）· 区间内 ${s.inRange}/${s.total}`];
  if (s.fast) bits.push(`偏快 ${s.fast}`);
  if (s.slow) bits.push(`偏慢 ${s.slow}（最慢 ${s.maxV.toFixed(0)}'）`);
  return bits.join(' · ');
});

/* 主题切换后 CSS 变量变了，重算一次 option；ECharts 的 canvas 不认 var()。 */
const tokenVersion = ref(0);
let observer: MutationObserver | null = null;

function token(name: string, fallback: string) {
  const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  return v || fallback;
}

function toggle() {
  mode.value = mode.value === 'detail' ? 'full' : 'detail';
}

function buildOption(): EChartsOption {
  tokenVersion.value; // 建立依赖：主题变化时重算
  const accent = token('--accent', '#6d7cff');
  const bad = token('--bad', '#fb7185');
  const warn = token('--warn', '#fbbf24');
  const lineSoft = token('--line-soft', '#1a2540');
  const dim = token('--dim', '#95a3c6');
  // 区间底色走主题令牌：换肤时跟着强调色 / 警告色一起变，不再写死旧的蓝色。
  const inBand = token('--accent-dim', 'rgba(109,124,255,.16)');
  const slowBand = token('--warn-bg', 'rgba(251,191,36,.10)');

  const detail = mode.value === 'detail';
  const pts = points.value;
  const yTop = yMax.value;
  const tMax = Math.max(pts[pts.length - 1]?.t ?? 0, 1) / 60;

  // 逐段判色：连续同色的段合成一条 series，超区间的细红线才是要一眼看到的。
  const segments: Array<{ bad: boolean; data: Array<[number, number, number]> }> = [];
  for (let i = 1; i < pts.length; i++) {
    const a = pts[i - 1];
    const b = pts[i];
    const out = a.raw > PACE_CEIL || b.raw > PACE_CEIL || a.raw < PACE_FLOOR || b.raw < PACE_FLOOR;
    let seg = segments[segments.length - 1];
    if (!seg || seg.bad !== out) {
      seg = { bad: out, data: [] };
      segments.push(seg);
    }
    if (!seg.data.length) seg.data.push([a.t / 60, scaleY(a.raw), a.raw]);
    seg.data.push([b.t / 60, scaleY(b.raw), b.raw]);
  }

  const markAreaData: unknown[] = [
    [{ yAxis: PACE_FLOOR, itemStyle: { color: inBand } }, { yAxis: PACE_CEIL }],
  ];
  if (detail && stats.value.maxV > PACE_BODY_MAX) {
    markAreaData.push([{ yAxis: PACE_BODY_MAX, itemStyle: { color: slowBand } }, { yAxis: yTop }]);
  }

  const series = segments.map((seg, index) => ({
    type: 'line' as const,
    showSymbol: false,
    emphasis: { disabled: true },
    lineStyle: { color: seg.bad ? bad : accent, width: seg.bad ? 0.8 : 1.6 },
    itemStyle: { color: seg.bad ? bad : accent },
    data: seg.data,
    ...(index === 0
      ? {
          // ECharts 把 markArea.data 收窄成联合类型，这里的数据形状是合法的
          // 二维区间项，但交叉类型推导过严，用 never 跳过这一处静态检查。
          markArea: { silent: true, data: markAreaData } as never,
          markLine: {
            silent: true,
            symbol: 'none',
            lineStyle: { color: warn, type: 'dashed' as const },
            data: [{ yAxis: PACE_BODY_MAX }],
          },
        }
      : {}),
  }));

  return {
    animation: false,
    grid: { left: 40, right: 10, top: 10, bottom: 20 },
    tooltip: {
      trigger: 'axis',
      axisPointer: { type: 'line' },
      formatter: (params: unknown) => {
        const list = Array.isArray(params) ? params : [params];
        const value = (list[0] as { value?: unknown[] })?.value;
        if (!Array.isArray(value)) return '';
        return `第 ${Number(value[0]).toFixed(1)} 分钟<br/>配速 ${Number(value[2]).toFixed(1)}′/km`;
      },
    },
    xAxis: {
      type: 'value',
      min: 0,
      max: tMax,
      axisLine: { lineStyle: { color: lineSoft } },
      axisTick: { show: false },
      axisLabel: { color: dim, fontSize: 10, formatter: (v: number) => `${Math.round(v)}′` },
      splitLine: { show: false },
    },
    yAxis: {
      type: 'value',
      inverse: true,
      min: 0,
      max: yTop,
      axisLabel: { color: dim, fontSize: 10, formatter: (v: number) => `${Math.round(v)}'` },
      splitLine: { lineStyle: { color: lineSoft } },
    },
    series,
  };
}

const option = computed(buildOption);

onMounted(() => {
  observer = new MutationObserver(() => {
    tokenVersion.value += 1;
  });
  observer.observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });
});

onBeforeUnmount(() => {
  observer?.disconnect();
  observer = null;
});
</script>

<template>
  <div class="pace-chart">
    <div class="pace-chart-hd">
      <span class="pace-summary">{{ summary }}</span>
      <button type="button" class="pace-mode" @click="toggle">
        {{ mode === 'detail' ? '看全览' : '看细节' }}
      </button>
    </div>
    <VChart class="pace-echart" :option="option" autoresize />
  </div>
</template>

<style scoped>
.pace-echart {
  display: block;
  width: 100%;
  height: 160px;
}
</style>
