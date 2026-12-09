<script setup>
import { computed, onBeforeUnmount, onMounted, ref, shallowRef, watch } from 'vue'
import { api, imageBytes, login } from './api'
import { parsePgm } from './map'
import { useLiveMap } from './useLiveMap'
import { useTeleop } from './useTeleop'
import MapCanvas from './components/MapCanvas.vue'

const me = ref(null)
const loginForm = ref({ username: 'admin', password: '' })
const loginError = ref('')
const view = ref('dashboard')
const runtime = shallowRef({ mode: 'UNKNOWN' })
const switching = ref('')
const signingIn = ref(false)
const statusError = ref('')
const maps = ref([])
const routes = ref([])
const users = ref([])
const taskHistory = ref([])
const selectedMapId = ref('')
const useMappingStart = ref(true)
const selectedRouteId = ref(null)
const mapName = ref('')
const savedGrid = shallowRef(null)
const live = useLiveMap(runtime, view, switching)
const { grid: liveGrid, cloud: liveCloud, costmaps: liveCostmaps, pose: livePose, mode: liveMode } = live
const showLocalCostmap = ref(true)
const showGlobalCostmap = ref(false)
const mapMode = ref('view')
const initialYaw = ref(0)
const pendingPose = ref(null)
const task = ref(null)
const busy = ref(false)
const notice = ref('')
const error = ref('')
const routeEditor = ref(false)
const editingRouteId = ref(null)
const draftName = ref('')
const draftPoints = ref([])
const userForm = ref({ username: '', password: '', role: 'USER' })
let timers = []
let session = 0
let stateRequest = 0
let readingState = false
let mapRequest = 0
let editorRequest = 0
let taskRequest = 0
let readingTask = false
let historyRequest = 0

const isAdmin = computed(() => me.value?.role === 'ADMIN')
const selectedMap = computed(() => maps.value.find(map => map.id === selectedMapId.value))
watch(selectedMapId, () => { useMappingStart.value = true })
const selectedRoute = computed(() => routes.value.find(route => route.id === selectedRouteId.value))
const hasStatus = computed(() => runtime.value.mode !== 'UNKNOWN')
const selectedGrid = computed(() => savedGrid.value?.id === selectedMapId.value ? savedGrid.value : null)
const dashboardGrid = computed(() => switching.value || !hasStatus.value ? null : liveMode.value ? liveGrid.value : selectedGrid.value)
const displayedMapId = computed(() => {
  if (view.value === 'routes') return selectedMapId.value
  if (liveMode.value === 'mapping' || switching.value || !hasStatus.value) return null
  return liveMode.value === 'navigation' ? runtime.value.activeMap : selectedMapId.value
})
const visiblePoints = computed(() => {
  if (view.value === 'routes' && routeEditor.value) return draftPoints.value
  return displayedMapId.value && selectedRoute.value?.mapId === displayedMapId.value ? selectedRoute.value.points : []
})
const localizationReady = computed(() => runtime.value.navigationProcessRunning && runtime.value.carReady &&
  runtime.value.ros?.localizationReady === true)
const canSelectPose = computed(() => view.value === 'dashboard' && !switching.value && localizationReady.value &&
  !!selectedMapId.value && selectedMapId.value === runtime.value.activeMap && !!liveGrid.value && !activeTask(task.value))
const canStartRoute = computed(() => canSelectPose.value && runtime.value.navigationRunning && runtime.value.ros?.poseConfirmed &&
  !!livePose.value && selectedRoute.value?.mapId === runtime.value.activeMap)
const canPrepare = computed(() => !!selectedMapId.value && runtime.value.carRunning && !switching.value &&
  !(runtime.value.navigationProcessRunning && !runtime.value.navigationRunning && runtime.value.activeMap === selectedMapId.value))
const modeLabel = computed(() => {
  const state = runtime.value
  if (switching.value) return switching.value
  if (state.mode === 'STARTING' && state.mappingProcessRunning) return '等待 SLAM 就绪'
  if (state.navigationProcessRunning) {
    if (!state.carReady) return '等待整机就绪'
    if (!localizationReady.value) return '等待定位服务'
    if (state.ros.initialPoseStatus === 'pending') return '等待发布建图起点位姿'
    if (!state.ros.poseConfirmed) return state.ros.initialPoseStatus === 'submitted' ? '等待 AMCL 确认位姿' : '等待手动设置初始位姿'
    if (!state.navigationRunning) return '等待 Nav2 就绪'
  }
  return { STOPPED: '未启动', STARTING: '等待整机就绪', READY: '整机运行', MAPPING: '建图中', NAVIGATION: '导航模式' }[state.mode] || '等待运行状态'
})
const teleop = useTeleop(computed(() => isAdmin.value && view.value === 'dashboard' &&
  !busy.value && !switching.value && !!runtime.value.mappingRunning), showError)
const carReadinessText = computed(() => {
  if (!hasStatus.value) return '等待运行状态更新'
  if (runtime.value.carRunning) return '底盘与传感器数据正常'
  if (runtime.value.mode !== 'STARTING') return '等待管理员启动'
  const diagnostics = runtime.value.ros?.carDiagnostics
  if (!diagnostics) return '等待 ROS 节点和传感器数据'
  const waiting = []
  if (diagnostics.missingNodes?.length) waiting.push(`ROS 节点：${diagnostics.missingNodes.join('、')}`)
  if (!diagnostics.wheelOdomReady) waiting.push('底盘里程计：检查 CAN 链路和底盘供电')
  if (!diagnostics.pointCloudReady) waiting.push('激光点云')
  if (diagnostics.scanReady === false) waiting.push('激光扫描 /scan')
  return waiting.length ? `等待 ${waiting.join('；')}` : '等待整机就绪确认'
})
const taskStatusLabel = status => ({ SUBMITTED: '正在提交', RUNNING: '执行中', CANCELING: '正在取消', SUCCEEDED: '全部到达', PARTIAL: '完成（有漏点）', FAILED: '导航失败', CANCELED: '已取消' }[status] || status)
const taskLabel = computed(() => task.value?.phase === 'verifying' ? '确认停稳与到点' : taskStatusLabel(task.value?.status) || '暂无任务')
const taskProgress = computed(() => {
  const item = task.value
  if (!item?.totalPoints) return '任务状态实时更新'
  const progress = `已到 ${item.reachedCount}/${item.totalPoints} 点`
  if (!activeTask(item)) return progress
  return `第 ${item.currentPoint}/${item.totalPoints} 点${item.attempt > 1 ? ' · 重试' : ''} · ${progress}`
})

function activeTask(item) {
  return ['SUBMITTED', 'RUNNING', 'CANCELING'].includes(item?.status)
}

async function loadMaps(preferredId) {
  const current = session
  const list = await api('/api/maps')
  if (current !== session) return
  maps.value = list
  const id = preferredId ?? selectedMapId.value
  selectedMapId.value = list.some(map => map.id === id) ? id : list[0]?.id || ''
  await loadSavedMap()
}

async function loadSavedMap() {
  const request = ++mapRequest
  const map = selectedMap.value
  savedGrid.value = null
  if (!map) return false
  try {
    const bytes = await imageBytes(map.imageUrl)
    if (request !== mapRequest || selectedMapId.value !== map.id) return false
    savedGrid.value = { ...parsePgm(bytes, map), id: map.id }
    return true
  } catch (cause) {
    if (request === mapRequest) showError(cause)
    return false
  }
}

async function loadRoutes() {
  const current = session
  const list = await api('/api/routes')
  if (current !== session) return
  routes.value = list
  if (!list.some(route => route.id === selectedRouteId.value)) selectedRouteId.value = list[0]?.id ?? null
}

async function loadUsers() {
  const current = session
  if (!isAdmin.value) return
  const list = await api('/api/users')
  if (current === session) users.value = list
}

async function loadTaskHistory(restore = false) {
  const request = ++historyRequest
  const history = await api('/api/navigation/tasks', { signal: AbortSignal.timeout(5000) })
  if (request !== historyRequest) return
  taskHistory.value = history
  if (restore && !activeTask(task.value)) task.value = history.find(activeTask) || task.value
}

function clearPose() {
  mapMode.value = 'view'
  pendingPose.value = null
}
watch([live.context, selectedMapId, localizationReady, () => activeTask(task.value)], clearPose, { flush: 'sync' })

async function refreshRuntime(force = false) {
  if (!me.value || (readingState && !force) || (switching.value && !force)) return
  const request = ++stateRequest
  readingState = true
  try {
    const state = await api('/api/runtime', { signal: AbortSignal.timeout(5000) })
    if (request !== stateRequest) return
    runtime.value = state
    statusError.value = ''
    live.refreshGrid()
  } catch (cause) {
    if (request !== stateRequest) return
    runtime.value = { mode: 'UNKNOWN' }
    statusError.value = `运行状态更新失败：${cause.message}`
    if (cause.status === 401) {
      endSession()
      loginError.value = '登录已过期，请重新登录'
    }
  } finally {
    if (request === stateRequest) readingState = false
  }
}

async function refreshTask() {
  if (!me.value || readingTask) return
  const request = ++taskRequest
  const item = task.value
  readingTask = true
  try {
    if (activeTask(item)) {
      const result = await api(`/api/navigation/${item.id}`, { signal: AbortSignal.timeout(5000) })
      if (request !== taskRequest || task.value !== item) return
      task.value = { ...result, id: item.id }
      if (result.status === 'FAILED') showError(new Error([result.message, '导航失败，请人工检查定位、障碍物和底盘状态'].filter(Boolean).join('。')))
    }
    if (view.value === 'tasks') await loadTaskHistory()
  } catch (cause) {
    if (request === taskRequest) showError(cause)
  } finally {
    if (request === taskRequest) readingTask = false
  }
}

function startRefresh() {
  timers.forEach(clearInterval)
  timers = [setInterval(refreshRuntime, 1200), setInterval(refreshTask, 1200),
    setInterval(live.refreshCloud, 250), setInterval(live.refreshCosts, 500)]
  refreshRuntime()
}

async function loadWorkspace() {
  const current = session
  startRefresh()
  const results = await Promise.allSettled([loadMaps(), loadRoutes(), loadTaskHistory(true)])
  const failed = results.find(result => result.status === 'rejected')
  if (current === session && failed) showError(failed.reason)
}

async function signIn() {
  if (signingIn.value) return
  signingIn.value = true
  loginError.value = ''
  try {
    await login(loginForm.value.username, loginForm.value.password)
    me.value = await api('/api/me')
    await loadWorkspace()
  } catch (cause) {
    loginError.value = cause.message
  } finally {
    signingIn.value = false
  }
}

function endSession() {
  session++
  stateRequest++
  mapRequest++
  taskRequest++
  historyRequest++
  editorRequest++
  timers.forEach(clearInterval)
  timers = []
  readingState = readingTask = false
  me.value = null
  runtime.value = { mode: 'UNKNOWN' }
  task.value = savedGrid.value = null
  switching.value = error.value = notice.value = statusError.value = ''
  view.value = 'dashboard'
  maps.value = routes.value = users.value = taskHistory.value = []
  selectedMapId.value = ''
  selectedRouteId.value = null
  routeEditor.value = busy.value = false
  clearPose()
}

async function signOut() {
  try {
    await teleop.stop()
    await api('/api/logout', { method: 'POST' })
    endSession()
  } catch (cause) { showError(cause) }
}

function showError(cause) {
  error.value = cause.message || '操作失败'
  notice.value = ''
}

const transitions = {
  '/api/system/start': ['正在检查 CAN 并启动整机', state => state.carProcessRunning],
  '/api/system/stop': ['正在关闭整机', state => !state.carProcessRunning && !state.mappingProcessRunning && !state.navigationProcessRunning],
  '/api/mapping/start': ['正在启动建图', state => state.mappingProcessRunning && !state.navigationProcessRunning],
  '/api/mapping/stop': ['正在结束建图', state => !state.mappingProcessRunning],
  // Release the controls once the target map process starts. Nav2 activation can require an initial pose.
  '/api/navigation/prepare': ['正在加载导航地图', (state, body) => state.navigationProcessRunning && !state.mappingProcessRunning && state.activeMap === body.mapId],
  '/api/navigation/stop': ['正在退出导航', state => !state.navigationProcessRunning],
}

async function runAction(path, body = {}, method = 'POST') {
  if (busy.value) return
  const current = session
  const transition = transitions[path]
  busy.value = true
  error.value = notice.value = ''
  if (transition) {
    ++stateRequest
    switching.value = transition[0]
  }
  try {
    if (transition) await teleop.stop()
    if (current !== session) return
    const result = await api(path, { method, body: JSON.stringify(body) })
    if (current !== session) return
    if (transition) {
      // Process launch/exit can lag the HTTP acknowledgement. ROS readiness is shown separately.
      const deadline = Date.now() + 12000
      while (current === session) {
        await refreshRuntime(true)
        if (current !== session) return
        if (hasStatus.value && transition[1](runtime.value, body)) break
        if (Date.now() >= deadline) throw new Error('设备已接收请求，尚未确认进程状态，请查看最新运行状态')
        await new Promise(resolve => setTimeout(resolve, 500))
      }
      if (current !== session) return
    }
    notice.value = result?.message || (transition ? '设备进程状态已更新' : '操作已完成')
    return result
  } catch (cause) {
    if (current === session) {
      showError(cause)
      if (transition) await refreshRuntime(true)
    }
  } finally {
    if (current === session) {
      switching.value = ''
      busy.value = false
      if (transition) live.refreshGrid()
    }
  }
}

function selectMap() {
  ++editorRequest
  routeEditor.value = false
  editingRouteId.value = null
  draftName.value = ''
  draftPoints.value = []
  clearPose()
  return loadSavedMap()
}

async function saveMap() {
  const name = mapName.value.trim()
  if (!name) return
  const result = await runAction('/api/maps/save', { name })
  if (result) {
    await loadMaps(result.id).catch(showError)
    mapName.value = ''
  }
}

async function prepareNavigation() {
  if (canPrepare.value) await runAction('/api/navigation/prepare', {
    mapId: selectedMapId.value,
    useMappingStart: !!selectedMap.value?.mappingStartPose && useMappingStart.value,
  })
}

function mapClick(point) {
  if (view.value === 'routes' && routeEditor.value && selectedGrid.value && !busy.value) {
    const last = draftPoints.value.at(-1)
    const yaw = last ? Math.atan2(point.y - last.y, point.x - last.x) : 0
    draftPoints.value.push({ ...point, yaw })
  } else if (mapMode.value === 'pose' && canSelectPose.value) {
    pendingPose.value = { ...point, mapId: selectedMapId.value, context: live.context.value }
  }
}

function moveDraftPoint({ index, point }) {
  if (!routeEditor.value || !selectedGrid.value || busy.value || !draftPoints.value[index]) return
  draftPoints.value[index] = { ...draftPoints.value[index], ...point }
}

function updateDraftPoint(index, field, value) {
  if (!Number.isFinite(value)) return
  draftPoints.value[index][field] = field === 'yaw' ? value * Math.PI / 180 : value
}

function reorderDraftPoint(index, offset) {
  const next = index + offset
  if (next < 0 || next >= draftPoints.value.length) return
  const points = [...draftPoints.value]
  ;[points[index], points[next]] = [points[next], points[index]]
  draftPoints.value = points
}

function removeDraftPoint(index) {
  draftPoints.value.splice(index, 1)
}

async function publishPose() {
  const point = pendingPose.value
  if (!canSelectPose.value || !point || point.mapId !== selectedMapId.value || point.context !== live.context.value || !Number.isFinite(initialYaw.value)) return
  const result = await runAction('/api/robot/initialpose', { mapId: selectedMapId.value, x: point.x, y: point.y, yaw: initialYaw.value * Math.PI / 180 })
  if (result && point.context === live.context.value) {
    clearPose()
    runtime.value = { ...runtime.value, ros: { ...runtime.value.ros, poseConfirmed: false } }
    notice.value = '初始位姿已发布，等待定位更新'
    await refreshRuntime(true)
  }
}

function newRoute() {
  if (!selectedGrid.value || busy.value) return
  ++editorRequest
  routeEditor.value = true
  editingRouteId.value = null
  draftName.value = ''
  draftPoints.value = []
  view.value = 'routes'
}

async function editRoute(route) {
  if (!route || busy.value) return
  selectedRouteId.value = route.id
  selectedMapId.value = route.mapId
  const loading = selectMap()
  const request = editorRequest
  if (!await loading || request !== editorRequest || view.value !== 'routes') return
  routeEditor.value = true
  editingRouteId.value = route.id
  draftName.value = route.name
  draftPoints.value = route.points.map(point => ({ ...point }))
}

async function saveRoute() {
  if (!routeEditor.value || !selectedGrid.value || busy.value) return
  if (!draftName.value.trim() || !draftPoints.value.length) {
    error.value = '填写路线名称并在地图上添加停靠点'
    return
  }
  const body = { name: draftName.value.trim(), mapId: selectedMapId.value, points: draftPoints.value }
  const result = editingRouteId.value == null ? await runAction('/api/routes', body)
    : await runAction(`/api/routes/${editingRouteId.value}`, body, 'PUT')
  if (result) {
    routeEditor.value = false
    await loadRoutes().catch(showError)
    if (result.id) selectedRouteId.value = result.id
  }
}

async function deleteRoute(route) {
  if (!route) return
  busy.value = true
  try {
    await api(`/api/routes/${route.id}`, { method: 'DELETE' })
    notice.value = '路线已删除'
    await loadRoutes()
  } catch (cause) {
    showError(cause)
  } finally {
    busy.value = false
  }
}

async function startRoute() {
  if (!canStartRoute.value) return
  const result = await runAction('/api/navigation/start', { routeId: selectedRoute.value.id })
  if (result) task.value = result
  else if (me.value) await loadTaskHistory(true).catch(showError)
}

async function cancelRoute() {
  const id = task.value?.id
  if (!id || !['RUNNING', 'SUBMITTED'].includes(task.value.status) || busy.value) return
  const result = await runAction(`/api/navigation/${id}/cancel`)
  if (result && task.value?.id === id && activeTask(task.value)) task.value = { ...task.value, status: result.status || 'CANCELING' }
}

async function addUser() {
  busy.value = true
  error.value = ''
  try {
    await api('/api/users', { method: 'POST', body: JSON.stringify(userForm.value) })
    userForm.value = { username: '', password: '', role: 'USER' }
    notice.value = '账号已创建'
    await loadUsers()
  } catch (cause) {
    showError(cause)
  } finally {
    busy.value = false
  }
}

async function saveUser(user) {
  try {
    await api(`/api/users/${user.id}`, {
      method: 'PUT',
      body: JSON.stringify({ role: user.role, enabled: Boolean(user.enabled), password: user.newPassword || '' }),
    })
    user.newPassword = ''
    notice.value = '账号设置已保存'
  } catch (cause) {
    showError(cause)
  }
}

async function openView(next) {
  teleop.stop()
  ++editorRequest
  clearPose()
  view.value = next
  routeEditor.value = false
  error.value = ''
  if (next === 'users') await loadUsers().catch(showError)
  if (next === 'tasks') await loadTaskHistory().catch(showError)
}

onMounted(async () => {
  teleop.listen()
  const current = session
  try {
    const user = await api('/api/me')
    if (current !== session || me.value) return
    me.value = user
    await loadWorkspace()
  } catch (cause) {
    if (current === session && cause.status !== 401) loginError.value = cause.message
  }
})
onBeforeUnmount(() => {
  teleop.dispose()
  endSession()
})
</script>

<template>
  <main v-if="!me" class="login-page">
    <form class="login-card" @submit.prevent="signIn">
      <div class="brand-mark large">R</div>
      <div class="eyebrow">INSPECTION ROBOT</div>
      <h1>巡检机器人控制台</h1>
      <p>登录后管理设备、地图与巡检路线</p>
      <label>账号<input v-model="loginForm.username" autocomplete="username" required /></label>
      <label>密码<input v-model="loginForm.password" type="password" autocomplete="current-password" required /></label>
      <div v-if="loginError" class="form-error">{{ loginError }}</div>
      <button class="primary-button full-button" type="submit" :disabled="signingIn">登录系统 <span>→</span></button>
      <small>初始账号 admin · 密码可在部署时设置</small>
    </form>
  </main>

  <div v-else class="app-shell">
    <aside class="sidebar">
      <div class="sidebar-brand">
        <div class="brand-mark">R</div>
        <div><strong>巡检机器人</strong><small>ROBOT CONSOLE</small></div>
      </div>
      <div class="nav-caption">工作空间</div>
      <button :class="['nav-item', { active: view === 'dashboard' }]" @click="openView('dashboard')"><span class="nav-icon">⌂</span>工作台</button>
      <button :class="['nav-item', { active: view === 'tasks' }]" @click="openView('tasks')"><span class="nav-icon">◷</span>任务记录</button>
      <button :class="['nav-item', { active: view === 'routes' }]" @click="openView('routes')"><span class="nav-icon">⌁</span>路线管理</button>
      <button v-if="isAdmin" :class="['nav-item', { active: view === 'users' }]" @click="openView('users')"><span class="nav-icon">♙</span>账号管理</button>
      <div class="sidebar-bottom">
        <div class="connection-row"><span :class="['connection-dot', runtime.ros?.rosOnline ? 'online' : 'offline']"></span><span>{{ runtime.ros?.rosOnline ? 'ROS 网关在线' : 'ROS 网关离线' }}</span></div>
        <div class="user-card">
          <div class="user-avatar">{{ me.username.slice(0, 1).toUpperCase() }}</div>
          <div class="user-meta"><strong>{{ me.username }}</strong><small>{{ isAdmin ? '管理员' : '路线操作员' }}</small></div>
          <button class="icon-button logout-button" title="退出登录" @click="signOut">↗</button>
        </div>
      </div>
    </aside>

    <section class="main-shell">
      <header class="topbar">
        <div><span class="topbar-kicker">机器人管理系统</span><h2>{{ view === 'dashboard' ? '运行工作台' : view === 'routes' ? '巡检路线' : view === 'tasks' ? '任务记录' : '账号管理' }}</h2></div>
        <div class="topbar-right">
          <span class="live-clock"><i></i> 本地运行</span>
          <div class="topbar-date">{{ new Date().toLocaleDateString('zh-CN', { year: 'numeric', month: 'long', day: 'numeric', weekday: 'short' }) }}</div>
          <div class="top-avatar">{{ me.username.slice(0, 1).toUpperCase() }}</div>
        </div>
      </header>

      <div v-if="notice || error || statusError" class="notice-wrap">
        <div v-if="notice" class="notice success"><span>✓</span>{{ notice }}<button @click="notice = ''">×</button></div>
        <div v-if="statusError" class="notice danger"><span>!</span>{{ statusError }}</div>
        <div v-if="error" class="notice danger"><span>!</span>{{ error }}<button @click="error = ''">×</button></div>
      </div>

      <section v-if="view === 'dashboard'" class="page-content">
        <div class="page-intro">
          <div><div class="eyebrow">CONTROL CENTER</div><h1>设备运行概览</h1><p>查看小车状态，在地图上完成建图、定位和路线导航。</p></div>
          <div :class="['mode-pill', !switching && ['READY', 'MAPPING', 'NAVIGATION'].includes(runtime.mode) ? 'green' : 'muted']"><span></span>{{ modeLabel }}</div>
        </div>

        <div class="stat-grid">
          <article class="stat-card"><div class="stat-icon blue-icon">◉</div><div><small>整机状态</small><strong>{{ !hasStatus ? '状态未知' : runtime.carRunning ? '运行中' : runtime.carProcessRunning ? '等待整机就绪' : '已停止' }}</strong><em>{{ carReadinessText }}</em></div></article>
          <article class="stat-card"><div class="stat-icon violet-icon">⌖</div><div><small>当前地图</small><strong>{{ liveMode === 'mapping' ? 'SLAM 实时地图' : displayedMapId || '未选择' }}</strong><em>{{ dashboardGrid?.ready ? (liveGrid ? '实时地图已接收' : '已加载保存地图') : '等待地图数据' }}</em></div></article>
          <article class="stat-card"><div class="stat-icon green-icon">➤</div><div><small>机器人定位</small><strong>{{ livePose ? (runtime.ros?.poseConfirmed ? '已确认' : '定位中') : '等待定位' }}</strong><em v-if="livePose">X {{ livePose.x.toFixed(2) }} · Y {{ livePose.y.toFixed(2) }} m</em><em v-else>等待定位信息</em></div></article>
          <article class="stat-card"><div class="stat-icon amber-icon">◷</div><div><small>导航任务</small><strong>{{ taskLabel }}</strong><em>{{ taskProgress }}</em></div></article>
        </div>

        <div class="workspace-grid">
          <section class="panel map-panel">
            <div class="panel-heading map-heading">
              <div><div class="eyebrow">LIVE MAP</div><h3>地图与机器人位置</h3></div>
              <div class="map-heading-actions">
                <span v-if="runtime.mappingRunning" class="recording"><i></i>SLAM 建图中</span>
                <select v-model="selectedMapId" class="map-select" aria-label="选择保存地图" :disabled="busy" @change="selectMap"><option value="">选择地图</option><option v-for="map in maps" :key="map.id" :value="map.id">{{ map.name }}</option></select>
              </div>
            </div>
            <div class="map-canvas-wrap"><MapCanvas :grid="dashboardGrid" :source-label="liveGrid ? '实时地图' : '已保存地图'" :pose="livePose" :points="visiblePoints" :cloud="liveGrid ? liveCloud : null" :costmaps="liveCostmaps" :show-local-costmap="!!liveGrid && showLocalCostmap" :show-global-costmap="!!liveGrid && showGlobalCostmap" :mode="canSelectPose ? mapMode : 'view'" @map-click="mapClick" /></div>
            <div class="map-legend">
              <span><i class="legend-robot"></i>机器人位置</span><span><i class="legend-route"></i>路线点位</span><span><i class="legend-cloud"></i>实时雷达点</span>
              <button class="costmap-toggle" :class="{ selected: showLocalCostmap }" :disabled="!liveGrid || !liveCostmaps.local.ready" :title="liveCostmaps.local.status === 'waiting_transform' ? '等待 odom 到 map 的 TF' : '显示机器人周围的局部障碍与膨胀代价'" @click="showLocalCostmap = !showLocalCostmap"><i class="legend-cost-local"></i>局部代价图 · {{ liveGrid && liveCostmaps.local.ready ? '实时' : liveCostmaps.local.status === 'stale' ? '数据过期' : '等待' }}</button>
              <button class="costmap-toggle" :class="{ selected: showGlobalCostmap }" :disabled="!liveGrid || !liveCostmaps.global.ready" title="显示全局路径规划使用的障碍与膨胀代价" @click="showGlobalCostmap = !showGlobalCostmap"><i class="legend-cost-global"></i>全局代价图 · {{ liveGrid && liveCostmaps.global.ready ? '实时' : liveCostmaps.global.status === 'stale' ? '数据过期' : '等待' }}</button>
              <span>{{ liveGrid && liveCloud.ready && liveCloud.matchScore != null ? `栅格匹配 ${Math.round(liveCloud.matchScore * 100)}%` : '栅格匹配等待中' }}</span><span class="map-source">{{ liveGrid ? 'ROS 实时地图' : dashboardGrid ? '已保存地图' : '等待地图' }}</span>
            </div>
          </section>

          <aside class="panel operation-panel">
            <div class="panel-heading"><div><div class="eyebrow">QUICK ACTIONS</div><h3>设备操作</h3></div><span class="panel-more">···</span></div>
            <template v-if="isAdmin">
              <div class="operation-section">
                <div class="section-title"><span class="step-number">01</span><div><strong>整机控制</strong><small>启动传感器与底盘节点</small></div></div>
                <div class="button-row"><button class="primary-button" :disabled="busy || !hasStatus || runtime.carProcessRunning" @click="runAction('/api/system/start')">启动整机</button><button class="secondary-button danger-text" :disabled="busy || !runtime.carProcessRunning" @click="runAction('/api/system/stop')">关闭</button></div>
              </div>
              <div class="operation-section">
                <div class="section-title"><span class="step-number lavender">02</span><div><strong>地图建图</strong><small>启动 SLAM Toolbox 并保存地图</small></div></div>
                <div class="button-row"><button class="secondary-button" :disabled="busy || !runtime.carRunning || runtime.mappingProcessRunning" @click="runAction('/api/mapping/start')">开始建图</button><button class="secondary-button" :disabled="busy || !runtime.mappingProcessRunning" @click="runAction('/api/mapping/stop')">结束建图</button></div>
                <div class="button-row teleop-controls" style="display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin-top:8px">
                  <button class="secondary-button" style="grid-column:2" :disabled="busy || !runtime.mappingRunning" @pointerdown.prevent="teleop.hold($event, 0.15, 0)" @pointerleave="teleop.release" @lostpointercapture="teleop.release">↑ 前进</button>
                  <button class="secondary-button" :disabled="busy || !runtime.mappingRunning" @pointerdown.prevent="teleop.hold($event, 0, 0.5)" @pointerleave="teleop.release" @lostpointercapture="teleop.release">↶ 左转</button>
                  <button class="secondary-button" @click="teleop.stop(true)">■ 停止</button>
                  <button class="secondary-button" :disabled="busy || !runtime.mappingRunning" @pointerdown.prevent="teleop.hold($event, 0, -0.5)" @pointerleave="teleop.release" @lostpointercapture="teleop.release">↷ 右转</button>
                  <button class="secondary-button" style="grid-column:2" :disabled="busy || !runtime.mappingRunning" @pointerdown.prevent="teleop.hold($event, -0.15, 0)" @pointerleave="teleop.release" @lostpointercapture="teleop.release">↓ 后退</button>
                </div>
                <div class="save-map-row"><input v-model="mapName" placeholder="输入新地图名称" /><button class="small-primary" :disabled="busy || !runtime.mappingRunning || !mapName.trim()" @click="saveMap">保存地图</button></div>
              </div>
            </template>
            <div class="operation-section">
              <div class="section-title"><span class="step-number green-step">{{ isAdmin ? '03' : '01' }}</span><div><strong>导航地图</strong><small>选择地图并启动 Nav2</small></div></div>
              <div class="field-label">待加载地图</div>
              <select v-model="selectedMapId" class="wide-select" :disabled="busy" @change="selectMap"><option value="">选择地图</option><option v-for="map in maps" :key="map.id" :value="map.id">{{ map.name }}</option></select>
              <template v-if="selectedMap?.mappingStartPose">
                <label class="mapping-start-option"><input v-model="useMappingStart" type="checkbox" :disabled="busy" /> 使用建图起点作为初始位姿</label>
                <small v-if="useMappingStart">车不在建图起点或朝向不同时，取消勾选，启动后手动定位。</small>
              </template>
              <small v-else-if="selectedMap" class="mapping-start-option">此地图未记录建图起点，启动后手动定位。</small>
              <div class="button-row nav-mode-actions"><button class="primary-button full-button nav-start" :disabled="busy || !canPrepare" @click="prepareNavigation">{{ runtime.navigationProcessRunning && !runtime.navigationRunning && runtime.activeMap === selectedMapId ? '已加载所选地图' : runtime.navigationRunning ? '加载所选地图' : '启动导航模式' }}<span>→</span></button><button class="secondary-button" :disabled="busy || !runtime.navigationProcessRunning" @click="runAction('/api/navigation/stop')">退出导航</button></div>
              <small>{{ runtime.navigationProcessRunning ? `运行地图 ${runtime.activeMap} · ${runtime.navigationRunning ? 'Nav2 已就绪' : '等待 Nav2 激活'}` : runtime.carRunning ? '整机已就绪，可加载导航地图' : '等待整机就绪' }}</small>
            </div>
            <div class="operation-section pose-section">
              <div class="section-title"><span class="step-number amber-step">{{ isAdmin ? '04' : '02' }}</span><div><strong>设置初始位姿</strong><small>在地图上点击机器人当前位置</small></div></div>
              <div class="yaw-row"><label>朝向角</label><div class="number-input"><input v-model.number="initialYaw" type="number" step="5" /><span>°</span></div></div>
              <div class="button-row"><button :class="['secondary-button', { selected: mapMode === 'pose' }]" :disabled="busy || !canSelectPose" @click="mapMode === 'pose' ? clearPose() : mapMode = 'pose'">{{ mapMode === 'pose' ? '退出选点' : '地图选位置' }}</button><button class="secondary-button" :disabled="busy || !pendingPose || !canSelectPose || !Number.isFinite(initialYaw)" @click="publishPose">发布位姿</button></div>
              <small v-if="pendingPose" class="selected-coord">已选 X {{ pendingPose.x.toFixed(2) }} · Y {{ pendingPose.y.toFixed(2) }} m</small>
              <small>{{ liveMode === 'navigation' && selectedMapId !== runtime.activeMap ? `请选择运行地图 ${runtime.activeMap} 后设置位姿` : livePose && runtime.ros?.poseConfirmed ? '定位已确认' : canSelectPose ? '可在地图上选点并发布初始位姿' : '等待定位确认' }}</small>
            </div>
            <div class="operation-section last-section">
              <div class="section-title"><span class="step-number blue-step">{{ isAdmin ? '05' : '03' }}</span><div><strong>巡检路线</strong><small>选择并执行已保存路线</small></div></div>
              <select v-model.number="selectedRouteId" class="wide-select"><option :value="null">选择路线</option><option v-for="route in routes" :key="route.id" :value="route.id">{{ route.name }} · {{ route.mapId }}</option></select>
              <div class="button-row route-actions"><button class="primary-button" :disabled="busy || !canStartRoute" @click="startRoute">开始导航</button><button class="secondary-button danger-text" :disabled="busy || !task?.id || !['RUNNING','SUBMITTED'].includes(task.status)" @click="cancelRoute">取消任务</button></div>
              <p v-if="activeTask(task) && task.missedPoints?.length" class="inline-tip">已跳过点位：{{ task.missedPoints.map(item => item.point).join('、') }}</p>
              <p v-if="task?.message" class="inline-tip">{{ task.message }}</p>
              <p v-if="selectedRoute && selectedRoute.mapId !== selectedMapId" class="inline-tip">该路线使用地图 {{ selectedRoute.mapId }}，请切换到对应地图。</p>
              <p v-else-if="selectedRoute && runtime.navigationRunning && selectedRoute.mapId !== runtime.activeMap" class="inline-tip">请先加载路线地图 {{ selectedRoute.mapId }}，当前运行地图为 {{ runtime.activeMap }}。</p>
            </div>
          </aside>
        </div>
      </section>

      <section v-else-if="view === 'routes'" class="page-content route-page">
        <div class="page-intro"><div><div class="eyebrow">ROUTE LIBRARY</div><h1>巡检路线</h1><p>在地图上添加停靠点，保存后可在工作台执行导航。</p></div><button class="primary-button" :disabled="busy || !selectedGrid" @click="newRoute">＋ 新建路线</button></div>
        <div class="route-layout">
          <section class="panel route-list-panel">
            <div class="panel-heading"><div><div class="eyebrow">SAVED ROUTES</div><h3>路线列表 <span class="count-badge">{{ routes.length }}</span></h3></div></div>
            <button v-for="route in routes" :key="route.id" :class="['route-list-item', { active: selectedRouteId === route.id }]" :disabled="busy" @click="selectedRouteId = route.id; selectedMapId = route.mapId; selectMap()">
              <span class="route-list-icon">⌁</span><span class="route-list-text"><strong>{{ route.name }}</strong><small>{{ route.mapId }} · {{ route.points.length }} 个停靠点</small></span><span class="route-arrow">›</span>
            </button>
            <div v-if="!routes.length" class="list-empty">还没有路线，点击右上方新建。</div>
            <div v-if="selectedRoute" class="route-list-actions"><button class="secondary-button" :disabled="busy" @click="editRoute(selectedRoute)">编辑路线</button><button class="secondary-button danger-text" :disabled="busy" @click="deleteRoute(selectedRoute)">删除</button></div>
          </section>
          <section class="panel route-editor-panel">
            <div class="panel-heading"><div><div class="eyebrow">MAP EDITOR</div><h3>{{ routeEditor ? (editingRouteId ? '编辑路线' : '新建路线') : selectedRoute?.name || '路线预览' }}</h3></div>
              <div class="map-heading-actions"><select v-model="selectedMapId" class="map-select" aria-label="选择保存地图" :disabled="busy" @change="selectMap"><option v-for="map in maps" :key="map.id" :value="map.id">{{ map.name }}</option></select></div>
            </div>
            <div v-if="routeEditor" class="route-edit-toolbar"><input v-model="draftName" placeholder="路线名称" /><span>点击添加，拖动改位置，下方改到点朝向</span><button class="text-button" @click="draftPoints = []">清空点位</button></div>
            <div class="route-map"><MapCanvas :grid="selectedGrid" source-label="已保存地图" :points="visiblePoints" :mode="routeEditor && !busy ? 'route' : 'view'" @map-click="mapClick" @point-move="moveDraftPoint" /></div>
            <div v-if="routeEditor && draftPoints.length" class="route-point-list">
              <div class="route-point-heading"><strong>路线点位</strong><span>可拖动、排序和修改坐标及朝向</span></div>
              <div v-for="(point, index) in draftPoints" :key="index" class="route-point-row">
                <b>{{ index + 1 }}</b>
                <label>X<input type="number" step="0.05" :value="point.x.toFixed(2)" @change="updateDraftPoint(index, 'x', $event.target.valueAsNumber)" /></label>
                <label>Y<input type="number" step="0.05" :value="point.y.toFixed(2)" @change="updateDraftPoint(index, 'y', $event.target.valueAsNumber)" /></label>
                <label>朝向 °<input type="number" step="5" :value="(point.yaw * 180 / Math.PI).toFixed(1)" @change="updateDraftPoint(index, 'yaw', $event.target.valueAsNumber)" /></label>
                <button class="point-order" :disabled="index === 0" title="上移" @click="reorderDraftPoint(index, -1)">↑</button>
                <button class="point-order" :disabled="index === draftPoints.length - 1" title="下移" @click="reorderDraftPoint(index, 1)">↓</button>
                <button class="point-remove" title="删除点位" @click="removeDraftPoint(index)">×</button>
              </div>
            </div>
            <div class="route-footer">
              <div><strong>{{ routeEditor ? draftPoints.length : selectedRoute?.points.length || 0 }}</strong><span>个停靠点</span><small v-if="selectedRoute && !routeEditor">由 {{ selectedRoute.createdBy }} 创建</small></div>
              <div v-if="routeEditor" class="button-row"><button class="secondary-button" @click="routeEditor = false">取消</button><button class="primary-button" :disabled="busy || !selectedGrid" @click="saveRoute">保存路线</button></div>
              <button v-else class="primary-button" :disabled="!selectedRoute" @click="openView('dashboard')">前往工作台执行 <span>→</span></button>
            </div>
          </section>
        </div>
      </section>

      <section v-else-if="view === 'tasks'" class="page-content tasks-page">
        <div class="page-intro"><div><div class="eyebrow">NAVIGATION HISTORY</div><h1>导航任务记录</h1><p>查看最近 50 条路线任务及其 Nav2 结果。</p></div><button class="secondary-button" @click="loadTaskHistory().catch(showError)">刷新记录</button></div>
        <section class="panel users-table-panel">
          <div v-if="!taskHistory.length" class="list-empty">暂无导航记录</div>
          <div v-else class="table-scroll"><table><thead><tr><th>任务</th><th>路线</th><th>地图</th><th>操作人</th><th>结果</th><th>开始时间</th><th>结束时间</th></tr></thead><tbody>
            <tr v-for="item in taskHistory" :key="item.id"><td>#{{ item.id }}</td><td>{{ item.routeName }}</td><td>{{ item.mapId }}</td><td>{{ item.username }}</td><td>{{ taskStatusLabel(item.status) }}<small v-if="item.message" class="task-detail">{{ item.message }}</small></td><td>{{ item.startedAt }}</td><td>{{ item.endedAt || '—' }}</td></tr>
          </tbody></table></div>
        </section>
      </section>

      <section v-else class="page-content users-page">
        <div class="page-intro"><div><div class="eyebrow">USER ACCESS</div><h1>账号管理</h1><p>创建展示人员账号并设置访问角色。</p></div></div>
        <div class="users-layout">
          <section class="panel user-form-panel"><div class="panel-heading"><div><div class="eyebrow">NEW ACCOUNT</div><h3>添加账号</h3></div></div>
            <form class="user-form" @submit.prevent="addUser"><label>登录名<input v-model="userForm.username" required /></label><label>初始密码<input v-model="userForm.password" type="password" required /></label><label>角色<select v-model="userForm.role"><option value="USER">路线操作员</option><option value="ADMIN">管理员</option></select></label><button class="primary-button" :disabled="busy">创建账号</button></form>
          </section>
          <section class="panel users-table-panel"><div class="panel-heading"><div><div class="eyebrow">ACCOUNT LIST</div><h3>系统账号 <span class="count-badge">{{ users.length }}</span></h3></div></div>
            <div class="table-scroll"><table><thead><tr><th>账号</th><th>角色</th><th>状态</th><th>重置密码</th><th>创建时间</th><th></th></tr></thead><tbody><tr v-for="user in users" :key="user.id"><td><div class="table-user"><span class="user-avatar small">{{ user.username.slice(0,1).toUpperCase() }}</span><strong>{{ user.username }}</strong></div></td><td><select v-model="user.role" class="table-select"><option value="USER">路线操作员</option><option value="ADMIN">管理员</option></select></td><td><label class="switch-label"><input v-model="user.enabled" type="checkbox" @change="saveUser(user)" /><span>{{ user.enabled ? '启用' : '停用' }}</span></label></td><td><input v-model="user.newPassword" class="reset-password" type="password" placeholder="留空则不修改" /></td><td>{{ user.createdAt }}</td><td><button class="text-button" @click="saveUser(user)">保存</button></td></tr></tbody></table></div>
          </section>
        </div>
      </section>

      <footer class="app-footer"><span>Inspection Robot Web Console</span><span>ROS 2 Humble <i></i> 本机部署</span></footer>
    </section>
  </div>
</template>
