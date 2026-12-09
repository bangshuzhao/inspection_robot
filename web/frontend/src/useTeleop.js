import { watch } from 'vue'
import { api } from './api'

export function useTeleop(enabled, showError) {
  let pointerId = null
  let holdNumber = 0
  let timer
  let lastRequest = Promise.resolve()
  let queued = 0

  function send(linearX, angularZ, stillHeld) {
    queued++
    lastRequest = lastRequest.then(async () => {
      if (stillHeld && !stillHeld()) return
      try {
        await api('/api/robot/cmd_vel', { method: 'POST', body: JSON.stringify({ linearX, angularZ }) })
      } catch (cause) {
        showError(cause)
        if (stillHeld?.()) stop()
      }
    }).finally(() => { queued-- })
    return lastRequest
  }

  function stop(force = false) {
    if (pointerId === null && !force) return lastRequest
    clearInterval(timer)
    pointerId = null
    return send(0, 0)
  }
  function hold(event, linearX, angularZ) {
    if (!enabled.value || pointerId !== null || event.button !== 0) return
    const currentHold = ++holdNumber
    pointerId = event.pointerId
    event.currentTarget.setPointerCapture(pointerId)
    const tick = () => {
      if (!queued) send(linearX, angularZ, () => pointerId !== null && holdNumber === currentHold && enabled.value)
    }
    tick()
    timer = setInterval(tick, 200)
  }
  function release(event) {
    if (event.pointerId === pointerId) stop()
  }
  function blur() { stop() }
  function visibility() { if (document.hidden) stop() }
  function listen() {
    window.addEventListener('pointerup', release, true)
    window.addEventListener('pointercancel', release, true)
    window.addEventListener('blur', blur)
    window.addEventListener('pagehide', blur)
    document.addEventListener('visibilitychange', visibility)
  }
  function dispose() {
    stop()
    window.removeEventListener('pointerup', release, true)
    window.removeEventListener('pointercancel', release, true)
    window.removeEventListener('blur', blur)
    window.removeEventListener('pagehide', blur)
    document.removeEventListener('visibilitychange', visibility)
  }
  watch(enabled, ok => { if (!ok) stop() }, { flush: 'sync' })
  return { hold, release, stop, listen, dispose }
}
