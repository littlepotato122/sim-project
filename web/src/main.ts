import { createApp } from 'vue'
import { createPinia } from 'pinia'
import 'cesium/Build/Cesium/Widgets/widgets.css'
import './style.css'
import App from './App.vue'

;(window as unknown as { CESIUM_BASE_URL: string }).CESIUM_BASE_URL = '/cesium/'

const app = createApp(App)
app.use(createPinia())
app.mount('#app')
