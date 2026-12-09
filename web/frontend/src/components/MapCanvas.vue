<script setup>
import { onBeforeUnmount, onMounted, ref, watch } from 'vue'

const props = defineProps({
  grid: Object,
  sourceLabel: { type: String, default: '地图' },
  pose: Object,
  points: { type: Array, default: () => [] },
  cloud: { type: Object, default: null },
  costmaps: { type: Object, default: () => ({}) },
  showLocalCostmap: { type: Boolean, default: false },
  showGlobalCostmap: { type: Boolean, default: false },
  mode: { type: String, default: 'view' },
})
const emit = defineEmits(['map-click', 'point-move'])
const canvas = ref(null)
const host = ref(null)
let observer
let bounds = { scale: 1, x: 0, y: 0, width: 0, height: 0 }
let draggingPoint = -1
let ignoreClick = false

function worldToCanvas(point) {
  const origin = props.grid.origin || { x: 0, y: 0, yaw: 0 }
  const dx = point.x - origin.x
  const dy = point.y - origin.y
  const yaw = origin.yaw || 0
  const gx = Math.cos(yaw) * dx + Math.sin(yaw) * dy
  const gy = -Math.sin(yaw) * dx + Math.cos(yaw) * dy
  return {
    x: bounds.x + gx / props.grid.resolution * bounds.scale,
    y: bounds.y + (props.grid.height - gy / props.grid.resolution) * bounds.scale,
  }
}

function drawCostmap(ctx, costmap, global = false) {
  if (!costmap?.ready || !costmap.data?.length) return
  const pixels = document.createElement('canvas')
  pixels.width = costmap.width
  pixels.height = costmap.height
  const pixelContext = pixels.getContext('2d')
  const image = pixelContext.createImageData(costmap.width, costmap.height)
  for (let row = 0; row < costmap.height; row++) {
    for (let col = 0; col < costmap.width; col++) {
      const value = costmap.data[(costmap.height - row - 1) * costmap.width + col]
      if (value <= 0) continue
      const index = (row * costmap.width + col) * 4
      image.data[index] = global ? (value >= 99 ? 101 : 154) : (value >= 99 ? 239 : 255)
      image.data[index + 1] = global ? (value >= 99 ? 70 : 133) : (value >= 99 ? 68 : 157)
      image.data[index + 2] = global ? (value >= 99 ? 220 : 230) : (value >= 99 ? 76 : 62)
      image.data[index + 3] = value >= 99 ? 225 : Math.round(45 + value * 1.15)
    }
  }
  pixelContext.putImageData(image, 0, 0)

  const origin = costmap.origin
  const yaw = origin.yaw || 0
  const topLeft = worldToCanvas({
    x: origin.x - Math.sin(yaw) * costmap.height * costmap.resolution,
    y: origin.y + Math.cos(yaw) * costmap.height * costmap.resolution,
  })
  const scale = costmap.resolution / props.grid.resolution * bounds.scale
  ctx.save()
  ctx.translate(topLeft.x, topLeft.y)
  ctx.rotate(-(yaw - (props.grid.origin?.yaw || 0)))
  ctx.imageSmoothingEnabled = false
  ctx.drawImage(pixels, 0, 0, costmap.width * scale, costmap.height * scale)
  ctx.restore()
}

function draw() {
  if (!canvas.value || !host.value) return
  const el = canvas.value
  const width = Math.max(1, host.value.clientWidth)
  const height = Math.max(1, host.value.clientHeight)
  el.width = width * devicePixelRatio
  el.height = height * devicePixelRatio
  el.style.width = `${width}px`
  el.style.height = `${height}px`
  const ctx = el.getContext('2d')
  ctx.scale(devicePixelRatio, devicePixelRatio)
  ctx.fillStyle = '#202632'
  ctx.fillRect(0, 0, width, height)
  if (!props.grid?.ready) return

  const grid = props.grid
  const scale = Math.min(width / grid.width, height / grid.height)
  const mapWidth = grid.width * scale
  const mapHeight = grid.height * scale
  const x = (width - mapWidth) / 2
  const y = (height - mapHeight) / 2
  bounds = { scale, x, y, width, height }

  const pixels = document.createElement('canvas')
  pixels.width = grid.width
  pixels.height = grid.height
  const pixelContext = pixels.getContext('2d')
  const image = pixelContext.createImageData(grid.width, grid.height)
  for (let row = 0; row < grid.height; row++) {
    for (let col = 0; col < grid.width; col++) {
      const value = grid.data[(grid.height - row - 1) * grid.width + col]
      const color = value < 0 ? [58, 67, 81] : value > 50 ? [31, 39, 52] : [244, 247, 251]
      const index = (row * grid.width + col) * 4
      image.data[index] = color[0]
      image.data[index + 1] = color[1]
      image.data[index + 2] = color[2]
      image.data[index + 3] = 255
    }
  }
  pixelContext.putImageData(image, 0, 0)
  ctx.imageSmoothingEnabled = false
  ctx.drawImage(pixels, x, y, mapWidth, mapHeight)
  ctx.imageSmoothingEnabled = true

  ctx.save()
  ctx.beginPath()
  ctx.rect(x, y, mapWidth, mapHeight)
  ctx.clip()
  if (props.showGlobalCostmap) drawCostmap(ctx, props.costmaps.global, true)
  if (props.showLocalCostmap) drawCostmap(ctx, props.costmaps.local)
  ctx.restore()

  if (props.cloud?.ready && props.cloud.points.length) {
    ctx.save()
    ctx.beginPath()
    ctx.rect(x, y, mapWidth, mapHeight)
    ctx.clip()
    ctx.fillStyle = '#ff7a45'
    ctx.shadowColor = '#ff7a45aa'
    ctx.shadowBlur = 4
    ctx.beginPath()
    props.cloud.points.forEach(point => {
      const p = worldToCanvas({ x: point[0], y: point[1] })
      ctx.moveTo(p.x + 2.1, p.y)
      ctx.arc(p.x, p.y, 2.1, 0, Math.PI * 2)
    })
    ctx.fill()
    ctx.restore()
  }

  if (props.points.length) {
    ctx.beginPath()
    props.points.forEach((point, index) => {
      const p = worldToCanvas(point)
      if (index === 0) ctx.moveTo(p.x, p.y)
      else ctx.lineTo(p.x, p.y)
    })
    ctx.setLineDash([7, 5])
    ctx.lineWidth = 2.5
    ctx.strokeStyle = '#3979ed'
    ctx.stroke()
    ctx.setLineDash([])
    props.points.forEach(point => {
      const p = worldToCanvas(point)
      ctx.save()
      ctx.translate(p.x, p.y)
      ctx.rotate(-((point.yaw ?? 0) - (grid.origin?.yaw || 0)))
      ctx.beginPath()
      ctx.moveTo(8, -2)
      ctx.lineTo(19, -2)
      ctx.lineTo(19, -6)
      ctx.lineTo(29, 0)
      ctx.lineTo(19, 6)
      ctx.lineTo(19, 2)
      ctx.lineTo(8, 2)
      ctx.closePath()
      ctx.lineJoin = 'round'
      ctx.strokeStyle = '#ffffff'
      ctx.lineWidth = 2
      ctx.fillStyle = '#8a3bd0'
      ctx.stroke()
      ctx.fill()
      ctx.restore()
    })
    props.points.forEach((point, index) => {
      const p = worldToCanvas(point)
      ctx.beginPath()
      ctx.arc(p.x, p.y, 7, 0, Math.PI * 2)
      ctx.fillStyle = '#3979ed'
      ctx.fill()
      ctx.lineWidth = 2
      ctx.strokeStyle = '#ffffff'
      ctx.stroke()
      ctx.fillStyle = '#ffffff'
      ctx.font = '600 10px sans-serif'
      ctx.textAlign = 'center'
      ctx.textBaseline = 'middle'
      ctx.fillText(String(index + 1), p.x, p.y)
    })
  }

  if (props.pose) {
    const p = worldToCanvas(props.pose)
    ctx.save()
    ctx.translate(p.x, p.y)
    ctx.rotate(-(props.pose.yaw - (grid.origin?.yaw || 0)))
    ctx.beginPath()
    ctx.moveTo(13, 0)
    ctx.lineTo(-9, -8)
    ctx.lineTo(-6, 0)
    ctx.lineTo(-9, 8)
    ctx.closePath()
    ctx.fillStyle = '#167c68'
    ctx.strokeStyle = '#ffffff'
    ctx.lineWidth = 2
    ctx.fill()
    ctx.stroke()
    ctx.restore()
  }
}

function canvasToWorld(event) {
  const rect = canvas.value.getBoundingClientRect()
  const px = event.clientX - rect.left
  const py = event.clientY - rect.top
  const col = (px - bounds.x) / bounds.scale
  const row = (py - bounds.y) / bounds.scale
  if (col < 0 || col >= props.grid.width || row <= 0 || row > props.grid.height) return null
  const gx = col * props.grid.resolution
  const gy = (props.grid.height - row) * props.grid.resolution
  const origin = props.grid.origin || { x: 0, y: 0, yaw: 0 }
  const yaw = origin.yaw || 0
  return {
    x: origin.x + Math.cos(yaw) * gx - Math.sin(yaw) * gy,
    y: origin.y + Math.sin(yaw) * gx + Math.cos(yaw) * gy,
  }
}

function startPointDrag(event) {
  if (props.mode !== 'route' || !props.grid?.ready) return
  const rect = canvas.value.getBoundingClientRect()
  const x = event.clientX - rect.left
  const y = event.clientY - rect.top
  draggingPoint = props.points.findLastIndex(point => {
    const marker = worldToCanvas(point)
    return Math.hypot(marker.x - x, marker.y - y) < 13
  })
  if (draggingPoint >= 0) {
    canvas.value.setPointerCapture(event.pointerId)
    event.preventDefault()
  }
}

function dragPoint(event) {
  if (draggingPoint < 0 || props.mode !== 'route' || !props.grid?.ready) return
  const point = canvasToWorld(event)
  if (point) emit('point-move', { index: draggingPoint, point })
}

function endPointDrag() {
  if (draggingPoint < 0) return
  draggingPoint = -1
  ignoreClick = true
  setTimeout(() => { ignoreClick = false }, 0)
}

function clickMap(event) {
  if (ignoreClick) return
  if (!props.grid?.ready || props.mode === 'view') return
  const point = canvasToWorld(event)
  if (point) emit('map-click', point)
}

onMounted(() => {
  observer = new ResizeObserver(draw)
  observer.observe(host.value)
  draw()
})
onBeforeUnmount(() => observer?.disconnect())
watch(() => [props.grid, props.pose, props.mode, props.cloud, props.costmaps,
  props.showLocalCostmap, props.showGlobalCostmap], draw)
watch(() => props.points, draw, { deep: true })
</script>

<template>
  <div ref="host" class="map-host" :class="{ 'map-editing': mode !== 'view' }">
    <canvas ref="canvas" @pointerdown="startPointDrag" @pointermove="dragPoint" @pointerup="endPointDrag" @pointercancel="endPointDrag" @click="clickMap" />
    <div v-if="!grid?.ready" class="map-empty">
      <div class="empty-mark">⌖</div>
      <strong>等待地图数据</strong>
      <span>启动建图或选择地图后，地图会显示在这里</span>
    </div>
    <div v-if="grid?.ready" class="map-hud map-hud-top">
      <span class="map-tag"><i></i> {{ mode === 'view' ? sourceLabel : mode === 'route' ? '路线编辑' : '初始定位' }}</span>
      <span v-if="cloud" :class="['cloud-status', cloud.ready ? 'matched' : 'waiting']"><i></i>{{ cloud.ready ? `MAP 配准 · ${cloud.pointCount} 点` : cloud.status === 'waiting_transform' ? '等待 TF 配准' : cloud.status === 'stale' ? '点云信号中断' : cloud.status === 'offline' ? '点云网关离线' : '等待雷达点云' }}</span>
      <span class="map-frame-tag">MAP FRAME</span>
    </div>
    <div v-if="grid?.ready" class="map-hud map-hud-bottom">
      <span>{{ grid.width }} × {{ grid.height }} px</span>
      <span>{{ Number(grid.resolution).toFixed(3) }} m / px</span>
      <span v-if="points.length" class="heading-legend"><b>➜</b> 紫色箭头：到点朝向</span>
      <span v-if="cloud?.ready">{{ cloud.sourceFrame }} → map</span>
      <span v-if="pose">X {{ pose.x.toFixed(2) }} · Y {{ pose.y.toFixed(2) }} m</span>
    </div>
  </div>
</template>
