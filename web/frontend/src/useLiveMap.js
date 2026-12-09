import { computed, shallowRef, watch } from 'vue'
import { api } from './api'

const emptyLayer = (status = 'waiting') => ({ ready: false, status })
const emptyCosts = (status) => ({ local: emptyLayer(status), global: emptyLayer(status) })

function fresh(layer, seconds) {
  return layer?.ready && Date.now() / 1000 - layer.receivedAt <= seconds
}

// mapEpoch identifies a coordinate frame. mapVersion only orders grids within that frame.
export function useLiveMap(runtime, view, switching) {
  const grid = shallowRef(null)
  const cloud = shallowRef(emptyLayer())
  const costmaps = shallowRef(emptyCosts())
  const mode = computed(() => {
    const state = runtime.value
    if (state.mappingProcessRunning || state.mode === 'MAPPING') return 'mapping'
    if (state.navigationProcessRunning || state.mode === 'NAVIGATION') return 'navigation'
    return null
  })
  const epoch = computed(() => runtime.value.ros?.mapEpoch ?? runtime.value.mapEpoch)
  const version = computed(() => runtime.value.ros?.mapVersion ?? runtime.value.mapVersion)
  const context = computed(() => {
    const state = runtime.value
    if (view.value !== 'dashboard' || switching.value || !mode.value || !state.ros?.rosOnline || !state.ros.mapReady) return null
    if (epoch.value == null || version.value == null || (mode.value === 'navigation' && !state.activeMap)) return null
    return JSON.stringify([mode.value, state.activeMap, epoch.value])
  })
  let generation = 0
  function clearOverlays() {
    cloud.value = emptyLayer()
    costmaps.value = emptyCosts()
  }
  function clearGrid() {
    grid.value = null
    clearOverlays()
  }
  watch(context, () => {
    generation++
    clearGrid()
  }, { flush: 'sync' })
  watch(version, (next, previous) => {
    if (grid.value && (grid.value.mapVersion < next || next < previous)) {
      generation++
      clearGrid()
    }
  }, { flush: 'sync' })

  // A response can cross a page/mode change even if the user returns to the same map.
  function reader(path, apply, failed) {
    let pendingGeneration
    return async () => {
      if (!context.value || pendingGeneration === generation) return
      const request = generation
      pendingGeneration = request
      try {
        const data = await api(path, { signal: AbortSignal.timeout(5000) })
        if (request === generation) apply(data)
      } catch {
        if (request === generation) failed()
      } finally {
        if (pendingGeneration === request) pendingGeneration = undefined
      }
    }
  }

  function sameEpoch(layer, envelope) {
    return (layer?.mapEpoch ?? envelope?.mapEpoch) === epoch.value
  }
  function onDisplayedGrid(layer, envelope) {
    if (!grid.value || !sameEpoch(layer, envelope)) return false
    const layerVersion = layer?.mapVersion ?? envelope?.mapVersion
    return layerVersion === grid.value.mapVersion
  }
  const readGrid = reader('/api/robot/map', data => {
    if (!data.ready || !sameEpoch(data) || data.mapVersion == null || data.mapVersion < version.value) {
      clearGrid()
      return
    }
    if (grid.value?.mapVersion !== data.mapVersion) clearOverlays()
    grid.value = data
  }, clearGrid)
  const readCloud = reader('/api/robot/cloud', data => {
    cloud.value = onDisplayedGrid(data) && (!data.ready || fresh(data, 1)) ? data : emptyLayer('stale')
  }, () => { cloud.value = emptyLayer('offline') })
  const readCosts = reader('/api/robot/costmaps', data => {
    const layers = emptyCosts()
    if (runtime.value.navigationRunning) {
      for (const [name, seconds] of [['local', 1.5], ['global', 2.5]]) {
        const layer = data[name]
        if (layer && onDisplayedGrid(layer, data)) layers[name] = !layer.ready || fresh(layer, seconds) ? layer : emptyLayer('stale')
      }
    }
    costmaps.value = layers
  }, () => { costmaps.value = emptyCosts('offline') })

  function refreshGrid() {
    if (!grid.value || grid.value.mapVersion < version.value) return readGrid()
  }
  function refreshCloud() {
    if (cloud.value.ready && !fresh(cloud.value, 1)) cloud.value = emptyLayer('stale')
    if (grid.value) return readCloud()
  }
  function refreshCosts() {
    if (!grid.value || !runtime.value.navigationRunning) {
      if (costmaps.value.local.ready || costmaps.value.global.ready) costmaps.value = emptyCosts()
      return
    }
    for (const [name, seconds] of [['local', 1.5], ['global', 2.5]]) {
      if (costmaps.value[name].ready && !fresh(costmaps.value[name], seconds)) {
        costmaps.value = { ...costmaps.value, [name]: emptyLayer('stale') }
      }
    }
    return readCosts()
  }
  const pose = computed(() => {
    const ros = runtime.value.ros
    const expectedSource = mode.value === 'navigation' ? '/amcl_pose' : '/pose'
    return grid.value && ros?.poseReady && ros.pose?.source === expectedSource && sameEpoch(ros.pose, ros) ? ros.pose : null
  })
  return { mode, context, grid, cloud, costmaps, pose, refreshGrid, refreshCloud, refreshCosts }
}
