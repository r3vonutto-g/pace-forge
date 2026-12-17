<script setup lang="ts">
/* 顶栏：查学期、刷新、主题、退出当前账号与锁定控制台。
 * 退出账号只结束当前账号的上游会话；控制台本身不退出。 */
import { useDialog } from 'naive-ui';
import { h, onBeforeUnmount, onMounted, ref } from 'vue';
import { useConsoleSession } from '../composables/useConsoleSession';
import ThemeToggle from './ThemeToggle.vue';

const { hasScope, lockVisible, logoutAccount, lockConsole, reloadAll } = useConsoleSession();
const dialog = useDialog();
const logoutBusy = ref(false);
const semesterBusy = ref(false);

async function logout(): Promise<void> {
  if (!hasScope.value || logoutBusy.value) return;
  logoutBusy.value = true;
  try {
    const confirmed = await logoutAccount();
    if (!confirmed) {
      dialog.warning({
        title: '本地已退出',
        content: () =>
          h(
            'div',
            { style: 'white-space: pre-wrap' },
            '服务端没有确认（网络或接口失败）。半小时内别重登，否则可能被锁一小时。',
          ),
        positiveText: '知道了',
      });
    }
  } catch (e) {
    dialog.error({
      title: '退出账号失败',
      content: () => h('div', { style: 'white-space: pre-wrap' }, (e as Error).message),
      positiveText: '知道了',
    });
  } finally {
    logoutBusy.value = false;
  }
}

function querySemester(): void {
  if (semesterBusy.value) return;
  if (!hasScope.value) {
    document.dispatchEvent(
      new CustomEvent('pace:semester-message', {
        detail: { text: '先在账号列表点「查看」，选择要查询的账号', error: true },
      }),
    );
    return;
  }
  semesterBusy.value = true;
  document.dispatchEvent(new CustomEvent('pace:semester-query'));
}

function settleSemester(): void {
  semesterBusy.value = false;
}

onMounted(() => document.addEventListener('pace:semester-settled', settleSemester));
onBeforeUnmount(() => document.removeEventListener('pace:semester-settled', settleSemester));
</script>

<template>
  <header class="topbar">
    <div class="brand">
      <span class="brand-mark" aria-hidden="true">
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
      <div class="brand-text"><b>pace-forge</b><span>本地控制台</span></div>
    </div>
    <div class="top-actions">
      <!-- 窄屏只留图标：四个文字按钮平分一行会把顶栏撑成两块砖。 -->
      <button id="semBtn" class="ghost small" :disabled="semesterBusy" title="查学期" @click="querySemester">
        <svg class="ico" viewBox="0 0 24 24" aria-hidden="true">
          <rect x="3" y="5" width="18" height="16" rx="3" />
          <path d="M8 3v4M16 3v4M3 10h18" />
        </svg>
        <span class="lbl">查学期</span>
      </button>
      <button id="reload" class="ghost small" title="刷新" @click="reloadAll">
        <svg class="ico" viewBox="0 0 24 24" aria-hidden="true">
          <path d="M20 12a8 8 0 1 1-2.34-5.66" />
          <path d="M20 4v5h-5" />
        </svg>
        <span class="lbl">刷新</span>
      </button>
      <ThemeToggle />
      <button
        id="logout"
        class="ghost small"
        title="只退出当前账号，密码和其他账号都保留"
        :disabled="!hasScope || logoutBusy"
        @click="logout"
      >
        <svg class="ico" viewBox="0 0 24 24" aria-hidden="true">
          <path d="M15 4h3a2 2 0 0 1 2 2v12a2 2 0 0 1-2 2h-3" />
          <path d="M10 8l-4 4 4 4M6 12h9" />
        </svg>
        <span class="lbl">{{ logoutBusy ? '退出中…' : '退出账号' }}</span>
      </button>
      <button
        v-if="lockVisible"
        id="lock"
        class="ghost small"
        title="清除本机控制台口令，回到解锁页"
        @click="lockConsole"
      >
        <svg class="ico" viewBox="0 0 24 24" aria-hidden="true">
          <rect x="4" y="10" width="16" height="10" rx="2" />
          <path d="M8 10V7a4 4 0 0 1 8 0v3" />
        </svg>
        <span class="lbl">锁定</span>
      </button>
    </div>
  </header>
</template>
