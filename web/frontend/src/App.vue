<script setup>
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import { api, imageBytes, login } from './api'
import { parsePgm } from './map'
import MapCanvas from './components/MapCanvas.vue'

const me = ref(null)
const loginForm = ref({ username: 'admin', password: '' })
const loginError = ref('')
const view = ref('dashboard')
const runtime = ref({ mode: 'STOPPED' })
const maps = ref([])
const routes = ref([])
const users = ref([])
const taskHistory = ref([])
const selectedMapId = ref('')
const selectedRouteId = ref(null)
const mapName = ref('')
const savedGrid = ref(null)
const liveGrid = ref(null)
const liveCloud = ref({ ready: false, status: 'waiting_cloud', pointCount: 0, points: [] })
const liveCostmaps = ref({ local: { ready: false, status: 'waiting' }, global: { ready: false, status: 'waiting' } })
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
let timer
let cloudTimer
let costmapTimer
let teleopTimer
let mapVersion = -1

const isAdmin = computed(() => me.value?.role === 'ADMIN')
const selectedMap = computed(() => maps.value.find(map => map.id === selectedMapId.value))
const selectedRoute = computed(() => routes.value.find(route => route.id === selectedRouteId.value))
const visibleGrid = computed(() => liveGrid.value || savedGrid.value)
const visiblePoints = computed(() => {
  if (view.value === 'routes' && routeEditor.value) return draftPoints.value
  return selectedRoute.value?.mapId === selectedMapId.value ? selectedRoute.value.points : []
})
const canvasMode = computed(() => view.value === 'routes' && routeEditor.value ? 'route' : mapMode.value)
const modeLabel = computed(() => ({ STOPPED: '未启动', STARTING: '启动中', READY: '整机运行', MAPPING: '建图中', NAVIGATION: '导航模式' }[runtime.value.mode] || '连接中'))
const carReadinessText = computed(() => {
  if (runtime.value.carRunning) return '底盘与传感器数据正常'
  if (runtime.value.mode !== 'STARTING') return '等待管理员启动'
  const diagnostics = runtime.value.ros?.carDiagnostics
  if (!diagnostics) return '等待 ROS 节点和传感器数据'
  const waiting = []
  if (diagnostics.missingNodes?.length) waiting.push(`ROS 节点：${diagnostics.missingNodes.join('、')}`)
  if (!diagnostics.wheelOdomReady) waiting.push('底盘里程计：检查 CAN 链路和底盘供电')
  if (!diagnostics.pointCloudReady) waiting.push('等待激光点云')
  return `等待 ${waiting.join('；')}`
})
const taskLabel = computed(() => ({ SUBMITTED: '正在提交', RUNNING: '执行中', CANCELING: '正在取消', SUCCEEDED: '到达成功', FAILED: '导航失败', CANCELED: '已取消' }[task.value?.status] || '暂无任务'))
const taskStatusLabel = status => ({ SUBMITTED: '正在提交', RUNNING: '执行中', CANCELING: '正在取消', SUCCEEDED: '到达成功', FAILED: '导航失败', CANCELED: '已取消' }[status] || status)

async function loadMaps() {
  maps.value = await api('/api/maps')
  if (!selectedMapId.value && maps.value.length) selectedMapId.value = maps.value[0].id
  if (selectedMapId.value) await loadSavedMap()
}

async function loadSavedMap() {
  const map = selectedMap.value
  if (!map) return
  savedGrid.value = parsePgm(await imageBytes(map.imageUrl), map)
  liveGrid.value = null
  mapVersion = -1
}

async function loadRoutes() {
  routes.value = await api('/api/routes')
  if (!routes.value.some(route => route.id === selectedRouteId.value)) selectedRouteId.value = routes.value[0]?.id ?? null
}

async function loadUsers() {
  if (isAdmin.value) users.value = await api('/api/users')
}

async function loadTaskHistory() {
  taskHistory.value = await api('/api/navigation/tasks')
}

function liveMapActive() {
  return runtime.value.mode === 'MAPPING' ||
    (runtime.value.mode === 'NAVIGATION' && runtime.value.activeMap === selectedMapId.value)
}

async function refresh() {
  if (!me.value) return
  runtime.value = await api('/api/runtime')
  const ros = runtime.value.ros || {}
  if (ros.mapReady && liveMapActive() && ros.mapVersion !== mapVersion) {
    const map = await api('/api/robot/map')
    if (map.ready) {
      liveGrid.value = map
      mapVersion = ros.mapVersion
    }
  } else if (!ros.mapReady || !liveMapActive()) {
    liveGrid.value = null
  }
  if (task.value?.id && !['SUCCEEDED', 'FAILED', 'CANCELED'].includes(task.value.status)) {
    const nextTask = await api(`/api/navigation/${task.value.id}`)
    if (nextTask.status === 'FAILED') error.value = '导航失败，请人工检查定位、障碍物和底盘状态'
    task.value = nextTask
  }
  if (view.value === 'tasks') await loadTaskHistory()
}

async function refreshCloud() {
  if (!me.value || view.value !== 'dashboard') return
  if (!runtime.value.ros?.rosOnline || !liveMapActive()) {
    liveCloud.value = { ready: false, status: 'waiting_cloud', pointCount: 0, points: [] }
    return
  }
  const cloud = await api('/api/robot/cloud')
  const stale = cloud.receivedAt && Date.now() / 1000 - cloud.receivedAt > 1
  liveCloud.value = stale
    ? { ...cloud, ready: false, status: 'stale', points: [] }
    : cloud
}

async function refreshCostmaps() {
  if (!me.value || view.value !== 'dashboard' || !runtime.value.ros?.nav2Ready || !liveMapActive()) {
    liveCostmaps.value = { local: { ready: false, status: 'waiting' }, global: { ready: false, status: 'waiting' } }
    return
  }
  const costmaps = await api('/api/robot/costmaps')
  for (const [name, staleAfter] of [['local', 1.5], ['global', 2.5]]) {
    const layer = costmaps[name]
    if (layer.ready && Date.now() / 1000 - layer.receivedAt > staleAfter) {
      costmaps[name] = { ...layer, ready: false, status: 'stale', data: [] }
    }
  }
  liveCostmaps.value = costmaps
}

function startRefresh() {
  timer = setInterval(() => refresh().catch(showError), 1200)
  cloudTimer = setInterval(() => refreshCloud().catch(() => {
    liveCloud.value = { ready: false, status: 'offline', pointCount: 0, points: [] }
  }), 250)
  costmapTimer = setInterval(() => refreshCostmaps().catch(() => {
    liveCostmaps.value = { local: { ready: false, status: 'offline' }, global: { ready: false, status: 'offline' } }
  }), 500)
}

async function loadWorkspace() {
  const [, , history] = await Promise.all([loadMaps(), loadRoutes(), api('/api/navigation/tasks')])
  task.value = history.find(item => ['SUBMITTED', 'RUNNING', 'CANCELING'].includes(item.status)) || null
  await refresh()
}

async function signIn() {
  loginError.value = ''
  try {
    await login(loginForm.value.username, loginForm.value.password)
    me.value = await api('/api/me')
    await loadWorkspace()
    startRefresh()
  } catch (cause) {
    loginError.value = cause.message
  }
}

async function signOut() {
  stopTeleop()
  await api('/api/logout', { method: 'POST' })
  clearInterval(timer)
  clearInterval(cloudTimer)
  clearInterval(costmapTimer)
  me.value = null
  task.value = null
  liveGrid.value = null
  liveCloud.value = { ready: false, status: 'waiting_cloud', pointCount: 0, points: [] }
  liveCostmaps.value = { local: { ready: false, status: 'waiting' }, global: { ready: false, status: 'waiting' } }
}

function showError(cause) {
  error.value = cause.message || '操作失败'
  notice.value = ''
}

async function runAction(path, body = {}) {
  busy.value = true
  error.value = ''
  notice.value = ''
  try {
    const result = await api(path, { method: 'POST', body: JSON.stringify(body) })
    notice.value = result?.message || '操作已完成'
    await refresh().catch(() => {})
    return result
  } catch (cause) {
    showError(cause)
  } finally {
    busy.value = false
  }
}

async function selectMap() {
  if (routeEditor.value) {
    routeEditor.value = false
    editingRouteId.value = null
    draftName.value = ''
    draftPoints.value = []
  }
  liveGrid.value = null
  pendingPose.value = null
  try {
    await loadSavedMap()
  } catch (cause) {
    showError(cause)
  }
}

async function saveMap() {
  const name = mapName.value.trim()
  if (!name) return
  const result = await runAction('/api/maps/save', { name })
  if (result) {
    await loadMaps()
    selectedMapId.value = result.id
    await loadSavedMap()
    mapName.value = ''
  }
}

async function prepareNavigation() {
  if (!selectedMapId.value || !runtime.value.ros?.carReady) return
  pendingPose.value = null
  await runAction('/api/navigation/prepare', { mapId: selectedMapId.value })
}

function sendTeleop(linearX, angularZ) {
  api('/api/robot/cmd_vel', {
    method: 'POST',
    body: JSON.stringify({ linearX, angularZ }),
  }).catch(showError)
}

function holdTeleop(linearX, angularZ) {
  stopTeleop()
  sendTeleop(linearX, angularZ)
  teleopTimer = setInterval(() => sendTeleop(linearX, angularZ), 200)
}

function stopTeleop() {
  if (!teleopTimer) return
  clearInterval(teleopTimer)
  teleopTimer = null
  api('/api/robot/cmd_vel', {
    method: 'POST',
    body: JSON.stringify({ linearX: 0, angularZ: 0 }),
  }).catch(() => {})
}

function mapClick(point) {
  if (view.value === 'routes' && routeEditor.value) {
    const last = draftPoints.value.at(-1)
    const yaw = last ? Math.atan2(point.y - last.y, point.x - last.x) : 0
    if (last) last.yaw = yaw
    draftPoints.value.push({ ...point, yaw })
    return
  }
  if (mapMode.value === 'pose') pendingPose.value = { ...point, yaw: Number(initialYaw.value) * Math.PI / 180 }
}

function moveDraftPoint({ index, point }) {
  draftPoints.value[index] = { ...draftPoints.value[index], ...point }
}

function updateDraftPoint(index, field, value) {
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
  if (!pendingPose.value) return
  const result = await runAction('/api/robot/initialpose', pendingPose.value)
  if (result) {
    mapMode.value = 'view'
    pendingPose.value = null
    notice.value = '初始位姿已发布，等待定位更新'
  }
}

function newRoute() {
  routeEditor.value = true
  editingRouteId.value = null
  draftName.value = ''
  draftPoints.value = []
  view.value = 'routes'
}

async function editRoute(route) {
  if (!route) return
  selectedRouteId.value = route.id
  selectedMapId.value = route.mapId
  await selectMap()
  routeEditor.value = true
  editingRouteId.value = route.id
  draftName.value = route.name
  draftPoints.value = route.points.map(point => ({ ...point }))
}

async function saveRoute() {
  if (!draftName.value.trim() || !draftPoints.value.length) {
    error.value = '填写路线名称并在地图上添加停靠点'
    return
  }
  const body = { name: draftName.value.trim(), mapId: selectedMapId.value, points: draftPoints.value }
  const result = await runAction(editingRouteId.value ? `/api/routes/${editingRouteId.value}` : '/api/routes', body)
  if (result) {
    routeEditor.value = false
    await loadRoutes()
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
  const ros = runtime.value.ros || {}
  if (!selectedRoute.value || !ros.carReady || !ros.nav2Ready || !ros.poseConfirmed ||
      selectedRoute.value.mapId !== selectedMapId.value) return
  const result = await runAction('/api/navigation/start', { routeId: selectedRoute.value.id })
  if (result) task.value = { id: result.id, status: result.status }
}

async function cancelRoute() {
  if (!task.value?.id) return
  await runAction(`/api/navigation/${task.value.id}/cancel`)
  task.value.status = 'CANCELING'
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
  stopTeleop()
  view.value = next
  routeEditor.value = false
  mapMode.value = 'view'
  error.value = ''
  if (next === 'users') await loadUsers()
  if (next === 'tasks') await loadTaskHistory()
}

onMounted(async () => {
  try {
    me.value = await api('/api/me')
    await loadWorkspace()
    startRefresh()
  } catch {
    me.value = null
  }
})
onBeforeUnmount(() => {
  clearInterval(timer)
  clearInterval(cloudTimer)
  clearInterval(costmapTimer)
  stopTeleop()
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
      <button class="primary-button full-button" type="submit">登录系统 <span>→</span></button>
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

      <div v-if="notice || error" class="notice-wrap">
        <div v-if="notice" class="notice success"><span>✓</span>{{ notice }}<button @click="notice = ''">×</button></div>
        <div v-if="error" class="notice danger"><span>!</span>{{ error }}<button @click="error = ''">×</button></div>
      </div>

      <section v-if="view === 'dashboard'" class="page-content">
        <div class="page-intro">
          <div><div class="eyebrow">CONTROL CENTER</div><h1>设备运行概览</h1><p>查看小车状态，在地图上完成建图、定位和路线导航。</p></div>
          <div :class="['mode-pill', runtime.mode === 'STOPPED' ? 'muted' : 'green']"><span></span>{{ modeLabel }}</div>
        </div>

        <div class="stat-grid">
          <article class="stat-card"><div class="stat-icon blue-icon">◉</div><div><small>整机状态</small><strong>{{ runtime.carRunning ? '运行中' : runtime.mode === 'STARTING' ? '启动中' : '已停止' }}</strong><em>{{ carReadinessText }}</em></div></article>
          <article class="stat-card"><div class="stat-icon violet-icon">⌖</div><div><small>当前地图</small><strong>{{ runtime.activeMap || selectedMap?.name || '未选择' }}</strong><em>{{ runtime.ros?.mapReady ? '地图数据正常' : '等待地图数据' }}</em></div></article>
          <article class="stat-card"><div class="stat-icon green-icon">➤</div><div><small>机器人定位</small><strong>{{ runtime.ros?.poseConfirmed ? '已确认' : runtime.ros?.poseReady ? '定位中' : '未定位' }}</strong><em v-if="runtime.ros?.pose">X {{ runtime.ros.pose.x.toFixed(2) }} · Y {{ runtime.ros.pose.y.toFixed(2) }} m</em><em v-else>等待定位信息</em></div></article>
          <article class="stat-card"><div class="stat-icon amber-icon">◷</div><div><small>导航任务</small><strong>{{ taskLabel }}</strong><em>{{ task?.status === 'RUNNING' ? `剩余 ${Number(runtime.ros?.navigation?.distanceRemaining || 0).toFixed(1)} m` : '任务状态实时更新' }}</em></div></article>
        </div>

        <div class="workspace-grid">
          <section class="panel map-panel">
            <div class="panel-heading map-heading">
              <div><div class="eyebrow">LIVE MAP</div><h3>地图与机器人位置</h3></div>
              <div class="map-heading-actions">
                <span v-if="runtime.mappingRunning" class="recording"><i></i>SLAM 建图中</span>
                <select v-model="selectedMapId" class="map-select" @change="selectMap"><option value="">选择地图</option><option v-for="map in maps" :key="map.id" :value="map.id">{{ map.name }}</option></select>
              </div>
            </div>
            <div class="map-canvas-wrap"><MapCanvas :grid="visibleGrid" :pose="runtime.ros?.pose" :points="visiblePoints" :cloud="liveCloud" :costmaps="liveCostmaps" :show-local-costmap="showLocalCostmap" :show-global-costmap="showGlobalCostmap" :mode="canvasMode" @map-click="mapClick" /></div>
            <div class="map-legend">
              <span><i class="legend-robot"></i>机器人位置</span><span><i class="legend-route"></i>路线点位</span><span><i class="legend-cloud"></i>实时雷达点</span>
              <button class="costmap-toggle" :class="{ selected: showLocalCostmap }" :disabled="!liveCostmaps.local.ready" :title="liveCostmaps.local.status === 'waiting_transform' ? '等待 odom 到 map 的 TF' : '显示机器人周围的局部障碍与膨胀代价'" @click="showLocalCostmap = !showLocalCostmap"><i class="legend-cost-local"></i>局部代价图 · {{ liveCostmaps.local.ready ? '实时' : liveCostmaps.local.status === 'stale' ? '数据过期' : '等待' }}</button>
              <button class="costmap-toggle" :class="{ selected: showGlobalCostmap }" :disabled="!liveCostmaps.global.ready" title="显示全局路径规划使用的障碍与膨胀代价" @click="showGlobalCostmap = !showGlobalCostmap"><i class="legend-cost-global"></i>全局代价图 · {{ liveCostmaps.global.ready ? '实时' : liveCostmaps.global.status === 'stale' ? '数据过期' : '等待' }}</button>
              <span>{{ liveCloud.ready && liveCloud.matchScore != null ? `栅格匹配 ${Math.round(liveCloud.matchScore * 100)}%` : '栅格匹配等待中' }}</span><span class="map-source">{{ liveGrid ? 'ROS 实时地图' : selectedMap ? '已保存地图' : '等待地图' }}</span>
            </div>
          </section>

          <aside class="panel operation-panel">
            <div class="panel-heading"><div><div class="eyebrow">QUICK ACTIONS</div><h3>设备操作</h3></div><span class="panel-more">···</span></div>
            <template v-if="isAdmin">
              <div class="operation-section">
                <div class="section-title"><span class="step-number">01</span><div><strong>整机控制</strong><small>启动传感器与底盘节点</small></div></div>
                <div class="button-row"><button class="primary-button" :disabled="busy || runtime.carProcessRunning" @click="runAction('/api/system/start')">启动整机</button><button class="secondary-button danger-text" :disabled="busy || !runtime.carProcessRunning" @click="runAction('/api/system/stop')">关闭</button></div>
              </div>
              <div class="operation-section">
                <div class="section-title"><span class="step-number lavender">02</span><div><strong>地图建图</strong><small>启动 SLAM Toolbox 并保存地图</small></div></div>
                <div class="button-row"><button class="secondary-button" :disabled="busy || !runtime.carRunning || runtime.mappingProcessRunning" @click="runAction('/api/mapping/start')">开始建图</button><button class="secondary-button" :disabled="busy || !runtime.mappingProcessRunning" @click="runAction('/api/mapping/stop')">结束建图</button></div>
                <div class="button-row" style="display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin-top:8px">
                  <button class="secondary-button" style="grid-column:2" :disabled="busy || !runtime.mappingRunning" @pointerdown.prevent="holdTeleop(0.15, 0)" @pointerup="stopTeleop" @pointerleave="stopTeleop" @pointercancel="stopTeleop">↑ 前进</button>
                  <button class="secondary-button" :disabled="busy || !runtime.mappingRunning" @pointerdown.prevent="holdTeleop(0, 0.5)" @pointerup="stopTeleop" @pointerleave="stopTeleop" @pointercancel="stopTeleop">↶ 左转</button>
                  <button class="secondary-button" :disabled="busy || !runtime.mappingRunning" @click="stopTeleop">■ 停止</button>
                  <button class="secondary-button" :disabled="busy || !runtime.mappingRunning" @pointerdown.prevent="holdTeleop(0, -0.5)" @pointerup="stopTeleop" @pointerleave="stopTeleop" @pointercancel="stopTeleop">↷ 右转</button>
                  <button class="secondary-button" style="grid-column:2" :disabled="busy || !runtime.mappingRunning" @pointerdown.prevent="holdTeleop(-0.15, 0)" @pointerup="stopTeleop" @pointerleave="stopTeleop" @pointercancel="stopTeleop">↓ 后退</button>
                </div>
                <div class="save-map-row"><input v-model="mapName" placeholder="输入新地图名称" /><button class="small-primary" :disabled="busy || !runtime.mappingRunning" @click="saveMap">保存地图</button></div>
              </div>
            </template>
            <div class="operation-section">
              <div class="section-title"><span class="step-number green-step">{{ isAdmin ? '03' : '01' }}</span><div><strong>导航地图</strong><small>选择地图并启动 Nav2</small></div></div>
              <div class="field-label">当前地图</div>
              <select v-model="selectedMapId" class="wide-select" @change="selectMap"><option value="">选择地图</option><option v-for="map in maps" :key="map.id" :value="map.id">{{ map.name }}</option></select>
              <div class="button-row nav-mode-actions"><button class="primary-button full-button nav-start" :disabled="busy || !selectedMapId || !runtime.ros?.carReady" @click="prepareNavigation">{{ runtime.navigationRunning ? '重新加载当前地图' : '启动导航模式' }}<span>→</span></button><button class="secondary-button" :disabled="busy || !runtime.navigationProcessRunning" @click="runAction('/api/navigation/stop')">退出导航</button></div>
              <small>{{ runtime.ros?.carReady ? (runtime.ros?.nav2Ready ? '底盘与 Nav2 已就绪' : '等待 Nav2 就绪') : '等待底盘就绪' }}</small>
            </div>
            <div class="operation-section pose-section">
              <div class="section-title"><span class="step-number amber-step">{{ isAdmin ? '04' : '02' }}</span><div><strong>设置初始位姿</strong><small>在地图上点击机器人当前位置</small></div></div>
              <div class="yaw-row"><label>朝向角</label><div class="number-input"><input v-model.number="initialYaw" type="number" step="5" /><span>°</span></div></div>
              <div class="button-row"><button :class="['secondary-button', { selected: mapMode === 'pose' }]" :disabled="!visibleGrid?.ready" @click="mapMode = mapMode === 'pose' ? 'view' : 'pose'">{{ mapMode === 'pose' ? '退出选点' : '地图选位置' }}</button><button class="secondary-button" :disabled="busy || !pendingPose || !runtime.ros?.nav2Ready" @click="publishPose">发布位姿</button></div>
              <small v-if="pendingPose" class="selected-coord">已选 X {{ pendingPose.x.toFixed(2) }} · Y {{ pendingPose.y.toFixed(2) }} m</small>
              <small>{{ runtime.ros?.poseConfirmed ? '定位已确认' : '等待定位确认' }}</small>
            </div>
            <div class="operation-section last-section">
              <div class="section-title"><span class="step-number blue-step">{{ isAdmin ? '05' : '03' }}</span><div><strong>巡检路线</strong><small>选择并执行已保存路线</small></div></div>
              <select v-model.number="selectedRouteId" class="wide-select"><option :value="null">选择路线</option><option v-for="route in routes" :key="route.id" :value="route.id">{{ route.name }} · {{ route.mapId }}</option></select>
              <div class="button-row route-actions"><button class="primary-button" :disabled="busy || !selectedRoute || !runtime.navigationRunning || !runtime.ros?.carReady || !runtime.ros?.nav2Ready || !runtime.ros?.poseConfirmed || selectedRoute?.mapId !== selectedMapId || ['RUNNING','SUBMITTED','CANCELING'].includes(task?.status)" @click="startRoute">开始导航</button><button class="secondary-button danger-text" :disabled="busy || !task?.id || !['RUNNING','SUBMITTED','CANCELING'].includes(task.status)" @click="cancelRoute">取消任务</button></div>
              <p v-if="selectedRoute && selectedRoute.mapId !== selectedMapId" class="inline-tip">该路线使用地图 {{ selectedRoute.mapId }}，请切换到对应地图。</p>
            </div>
          </aside>
        </div>
      </section>

      <section v-else-if="view === 'routes'" class="page-content route-page">
        <div class="page-intro"><div><div class="eyebrow">ROUTE LIBRARY</div><h1>巡检路线</h1><p>在地图上添加停靠点，保存后可在工作台执行导航。</p></div><button class="primary-button" @click="newRoute">＋ 新建路线</button></div>
        <div class="route-layout">
          <section class="panel route-list-panel">
            <div class="panel-heading"><div><div class="eyebrow">SAVED ROUTES</div><h3>路线列表 <span class="count-badge">{{ routes.length }}</span></h3></div></div>
            <button v-for="route in routes" :key="route.id" :class="['route-list-item', { active: selectedRouteId === route.id }]" @click="selectedRouteId = route.id; selectedMapId = route.mapId; selectMap()">
              <span class="route-list-icon">⌁</span><span class="route-list-text"><strong>{{ route.name }}</strong><small>{{ route.mapId }} · {{ route.points.length }} 个停靠点</small></span><span class="route-arrow">›</span>
            </button>
            <div v-if="!routes.length" class="list-empty">还没有路线，点击右上方新建。</div>
            <div v-if="selectedRoute" class="route-list-actions"><button class="secondary-button" @click="editRoute(selectedRoute)">编辑路线</button><button class="secondary-button danger-text" @click="deleteRoute(selectedRoute)">删除</button></div>
          </section>
          <section class="panel route-editor-panel">
            <div class="panel-heading"><div><div class="eyebrow">MAP EDITOR</div><h3>{{ routeEditor ? (editingRouteId ? '编辑路线' : '新建路线') : selectedRoute?.name || '路线预览' }}</h3></div>
              <div class="map-heading-actions"><select v-model="selectedMapId" class="map-select" @change="selectMap"><option v-for="map in maps" :key="map.id" :value="map.id">{{ map.name }}</option></select></div>
            </div>
            <div v-if="routeEditor" class="route-edit-toolbar"><input v-model="draftName" placeholder="路线名称" /><span>点击添加，拖动点位微调</span><button class="text-button" @click="draftPoints = []">清空点位</button></div>
            <div class="route-map"><MapCanvas :grid="visibleGrid" :pose="runtime.ros?.pose" :points="visiblePoints" :mode="canvasMode" @map-click="mapClick" @point-move="moveDraftPoint" /></div>
            <div v-if="routeEditor && draftPoints.length" class="route-point-list">
              <div class="route-point-heading"><strong>路线点位</strong><span>可拖动、排序和修改坐标及朝向</span></div>
              <div v-for="(point, index) in draftPoints" :key="index" class="route-point-row">
                <b>{{ index + 1 }}</b>
                <label>X<input type="number" step="0.05" :value="point.x.toFixed(2)" @change="updateDraftPoint(index, 'x', Number($event.target.value))" /></label>
                <label>Y<input type="number" step="0.05" :value="point.y.toFixed(2)" @change="updateDraftPoint(index, 'y', Number($event.target.value))" /></label>
                <label>朝向 °<input type="number" step="5" :value="(point.yaw * 180 / Math.PI).toFixed(1)" @change="updateDraftPoint(index, 'yaw', Number($event.target.value))" /></label>
                <button class="point-order" :disabled="index === 0" title="上移" @click="reorderDraftPoint(index, -1)">↑</button>
                <button class="point-order" :disabled="index === draftPoints.length - 1" title="下移" @click="reorderDraftPoint(index, 1)">↓</button>
                <button class="point-remove" title="删除点位" @click="removeDraftPoint(index)">×</button>
              </div>
            </div>
            <div class="route-footer">
              <div><strong>{{ routeEditor ? draftPoints.length : selectedRoute?.points.length || 0 }}</strong><span>个停靠点</span><small v-if="selectedRoute && !routeEditor">由 {{ selectedRoute.createdBy }} 创建</small></div>
              <div v-if="routeEditor" class="button-row"><button class="secondary-button" @click="routeEditor = false">取消</button><button class="primary-button" :disabled="busy" @click="saveRoute">保存路线</button></div>
              <button v-else class="primary-button" :disabled="!selectedRoute" @click="view = 'dashboard'">前往工作台执行 <span>→</span></button>
            </div>
          </section>
        </div>
      </section>

      <section v-else-if="view === 'tasks'" class="page-content tasks-page">
        <div class="page-intro"><div><div class="eyebrow">NAVIGATION HISTORY</div><h1>导航任务记录</h1><p>查看最近 50 条路线任务及其 Nav2 结果。</p></div><button class="secondary-button" @click="loadTaskHistory">刷新记录</button></div>
        <section class="panel users-table-panel">
          <div v-if="!taskHistory.length" class="list-empty">暂无导航记录</div>
          <div v-else class="table-scroll"><table><thead><tr><th>任务</th><th>路线</th><th>地图</th><th>操作人</th><th>结果</th><th>开始时间</th><th>结束时间</th></tr></thead><tbody>
            <tr v-for="item in taskHistory" :key="item.id"><td>#{{ item.id }}</td><td>{{ item.routeName }}</td><td>{{ item.mapId }}</td><td>{{ item.username }}</td><td>{{ taskStatusLabel(item.status) }}</td><td>{{ item.startedAt }}</td><td>{{ item.endedAt || '—' }}</td></tr>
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
