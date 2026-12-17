<script setup lang="ts">
/* 控制台入口：解锁口令、启动失败与版本标记。
 * 首屏从 theme-boot.js 拿到主题，这里的开关只负责手动覆盖。 */
import { nextTick, ref, watch } from 'vue';
import { useConsoleSession } from '../composables/useConsoleSession';
import ThemeToggle from './ThemeToggle.vue';

const { phase, unlockMessage, bootError, versionText, boot } = useConsoleSession();
const token = ref('');
const shown = ref(false);
const busy = ref(false);
const tokenInput = ref<HTMLInputElement | null>(null);

/* 解锁层出现时直接聚焦输入框；浏览器不允许在无用户交互时自动聚焦时，
 * 用户点一下也能输入，不影响流程。 */
watch(phase, (next) => {
  if (next !== 'unlock') return;
  void nextTick(() => tokenInput.value?.focus());
});

async function submit(): Promise<void> {
  const candidate = token.value;
  if (!candidate || busy.value) return;
  token.value = '';
  unlockMessage.value = '';
  busy.value = true;
  try {
    await boot(candidate);
  } finally {
    busy.value = false;
  }
}

function retry(): void {
  void boot();
}
</script>

<template>
  <ThemeToggle class="login-theme" />
  <div class="login-brand">
    <span class="brand-mark brand-mark-lg" aria-hidden="true">
      <svg viewBox="0 0 24 24" aria-hidden="true">
        <path
          d="M4 17c4.5 0 4.5-10 9-10 3 0 3.5 5 7 5"
          fill="none"
          stroke="currentColor"
          stroke-width="2.2"
          stroke-linecap="round"
        />
        <circle cx="4" cy="17" r="2" fill="currentColor" />
        <circle cx="20" cy="12" r="2" fill="currentColor" />
      </svg>
    </span>
  </div>
  <h1>pace-forge</h1>
  <p class="login-tag">跑步轨迹模拟与本地控制台</p>
  <div class="login-chips" aria-hidden="true">
    <span>真机回放引擎</span>
    <span>本地自检</span>
    <span>多账号管理</span>
  </div>
  <form
    v-if="phase === 'unlock'"
    id="consoleUnlock"
    method="post"
    autocomplete="off"
    @submit.prevent="submit"
  >
    <div class="field">
      <label for="consoleToken">控制台口令</label>
      <div class="pw">
        <input
          id="consoleToken"
          ref="tokenInput"
          v-model="token"
          :type="shown ? 'text' : 'password'"
          required
        />
        <button
          type="button"
          class="pw-eye"
          :aria-pressed="shown"
          :aria-label="shown ? '隐藏密码' : '显示密码'"
          :title="shown ? '隐藏密码' : '显示密码'"
          @click="shown = !shown"
        >
          <svg class="pw-eye-on" viewBox="0 0 24 24" aria-hidden="true">
            <path
              d="M12 5C7 5 3 8.3 1.7 11.3a1.8 1.8 0 0 0 0 1.4C3 15.7 7 19 12 19s9-3.3 10.3-6.3a1.8 1.8 0 0 0 0-1.4C21 8.3 17 5 12 5Zm0 11a4 4 0 1 1 0-8 4 4 0 0 1 0 8Z"
            />
          </svg>
          <svg class="pw-eye-off" viewBox="0 0 24 24" aria-hidden="true">
            <path
              d="M12 5C7 5 3 8.3 1.7 11.3a1.8 1.8 0 0 0 0 1.4C3 15.7 7 19 12 19s9-3.3 10.3-6.3a1.8 1.8 0 0 0 0-1.4C21 8.3 17 5 12 5Zm0 11a4 4 0 1 1 0-8 4 4 0 0 1 0 8Z"
            />
            <path
              d="M4 3.6 20.4 20"
              fill="none"
              stroke="currentColor"
              stroke-width="2"
              stroke-linecap="round"
            />
          </svg>
        </button>
      </div>
    </div>
    <button id="consoleUnlockBtn" type="submit" :disabled="busy">解锁控制台</button>
    <div id="consoleMsg" class="msg" role="status">{{ unlockMessage }}</div>
  </form>
  <div v-if="phase === 'error'" id="bootError">
    <p class="sub">控制台没有连上后端。</p>
    <div id="bootErrorText" class="msg err" role="status">{{ bootError }}</div>
    <button id="bootRetry" type="button" @click="retry">重试</button>
  </div>
  <p id="loginTag" class="mark">{{ versionText }}</p>
</template>
