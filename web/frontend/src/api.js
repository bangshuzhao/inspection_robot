let csrfToken = ''

async function readCsrf() {
  const response = await fetch('/api/csrf')
  const data = await response.json()
  csrfToken = data.token
}

export async function api(path, options = {}) {
  const method = options.method || 'GET'
  const headers = { ...(options.headers || {}) }
  if (options.body && !(options.body instanceof FormData)) headers['Content-Type'] = 'application/json'
  if (method !== 'GET' && method !== 'HEAD') {
    if (!csrfToken) await readCsrf()
    headers['X-XSRF-TOKEN'] = csrfToken
  }
  const response = await fetch(path, {
    ...options,
    method,
    headers,
    credentials: 'same-origin',
  })
  if (!response.ok) {
    const error = await response.json().catch(() => ({ message: '请求失败' }))
    const cause = new Error(error.message || error.detail || `请求失败（HTTP ${response.status}）`)
    cause.status = response.status
    throw cause
  }
  if (response.status === 204) return null
  return response.json()
}

export async function login(username, password) {
  await readCsrf()
  const body = new URLSearchParams({ username, password })
  const response = await fetch('/api/login', {
    method: 'POST',
    credentials: 'same-origin',
    headers: { 'Content-Type': 'application/x-www-form-urlencoded', 'X-XSRF-TOKEN': csrfToken },
    body,
  })
  if (!response.ok) throw new Error('账号或密码不正确')
  const user = await response.json()
  await readCsrf()
  return user
}

export async function imageBytes(path) {
  const response = await fetch(path, { credentials: 'same-origin' })
  if (!response.ok) throw new Error('地图图片读取失败')
  return response.arrayBuffer()
}
