<script setup lang="ts">
/* 控制台外壳：登录/解锁、顶栏、状态条与各面板的挂载点。
 * 面板仍用 Teleport 填到留出的位置；顺序上 Run 必须先于 Map，地图要绑定
 * 刷跑面板渲染出来的按钮与输入框。 */
import { NDialogProvider } from 'naive-ui';
import { onBeforeUnmount, onMounted } from 'vue';
import AccountPanel from './components/AccountPanel.vue';
import LoginGate from './components/LoginGate.vue';
import MapView from './components/MapView.vue';
import RecordsPanel from './components/RecordsPanel.vue';
import RunPanel from './components/RunPanel.vue';
import SettingsPanel from './components/SettingsPanel.vue';
import StatusStrip from './components/StatusStrip.vue';
import TopBar from './components/TopBar.vue';
import { useConsoleSession } from './composables/useConsoleSession';
import { useViewMode } from './composables/useViewMode';

const { entered, boot, loadVersion, startClock, stopClock } = useConsoleSession();
const { mode, meta, hasRecord, switchTo, resetView } = useViewMode();

/// 切号后旧账号的预演与记录都属于上一个数据范围，归属栏一并复位。
function onSessionReset(): void {
  resetView();
}

onMounted(() => {
  startClock();
  void loadVersion();
  void boot();
  document.addEventListener('pace:session-reset', onSessionReset);
});
onBeforeUnmount(() => {
  stopClock();
  document.removeEventListener('pace:session-reset', onSessionReset);
});
</script>

<template>
  <NDialogProvider>
    <div id="login" v-show="!entered">
      <LoginGate />
    </div>

    <div id="app" v-show="entered">
      <TopBar />
      <StatusStrip />

      <div id="vue-accounts"></div>

      <div id="vue-settings"></div>

      <main class="workspace">
        <div id="vue-run"></div>

        <section id="resultPanel" class="panel result-panel" :class="mode">
          <header class="view-head">
            <div class="view-tabs">
              <button
                type="button"
                class="view-tab"
                :class="{ on: mode === 'preview' }"
                @click="switchTo('preview')"
              >预演</button>
              <button
                type="button"
                class="view-tab"
                :class="{ on: mode === 'record' }"
                :disabled="!hasRecord"
                @click="switchTo('record')"
              >历史记录</button>
            </div>
            <span class="view-detail">{{ meta.detail }}</span>
            <span v-if="meta.badge" class="view-badge">{{ meta.badge }}</span>
          </header>

          <div id="vue-map"></div>
          <div id="vue-result" v-show="mode === 'preview'"></div>
          <div id="detail" class="detail-host" v-show="mode === 'record'"></div>
        </section>

        <div class="col-right">
          <section class="panel records-panel">
            <div class="panel-head">
              <div>
                <h2>跑步记录</h2>
                <p>本学期</p>
              </div>
            </div>
            <div id="vue-records"></div>
          </section>
        </div>
      </main>

      <!-- 项目与上游入口：APK / 桌面窗口里交给系统浏览器打开，不覆盖控制台。 -->
      <footer class="app-links">
        <a href="https://github.com/r3vonutto-g/pace-forge" target="_blank" rel="noopener noreferrer">
          项目主页
        </a>
        <span class="sep">·</span>
        <a href="https://github.com/r3vonutto-g/pace-forge/releases" target="_blank" rel="noopener noreferrer">
          版本发布
        </a>
        <span class="sep">·</span>
        <a href="https://github.com/IRmsk/pace-forge" target="_blank" rel="noopener noreferrer">
          上游项目
        </a>
      </footer>
    </div>

    <Teleport to="#vue-run"><RunPanel /></Teleport>
    <Teleport to="#vue-map"><MapView /></Teleport>
    <Teleport to="#vue-settings"><SettingsPanel /></Teleport>
    <Teleport to="#vue-records"><RecordsPanel /></Teleport>
    <Teleport to="#vue-accounts"><AccountPanel /></Teleport>
  </NDialogProvider>
</template>
