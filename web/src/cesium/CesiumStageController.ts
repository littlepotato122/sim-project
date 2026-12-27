import * as Cesium from 'cesium'
import type { EntityPoseSample, MapMeta, TelemetryFrame, VisualPrimitive } from '../services/api'

interface LiveEntityVisual {
  entity: Cesium.Entity
  trailPositions: Cesium.Cartesian3[]
  trailEntity: Cesium.Entity
  role: string
  faction: string
  glbAsset: string
}

/**
 * Strictly non-reactive CesiumJS controller class.
 * Never wrap instances of this class or Cesium.Viewer in Vue reactive()/ref()!
 * Use a plain module variable or shallowRef/markRaw in Vue components.
 */
export class CesiumStageController {
  private viewer: Cesium.Viewer
  private originLla = { lat_deg: 31.205, lon_deg: 103.582, alt_m: 0 }
  private currentBaseAlt = 400
  private enuMatrix: Cesium.Matrix4 = Cesium.Matrix4.IDENTITY
  private terrainPrimitive: Cesium.Model | null = null
  private buildingEntities: Cesium.Entity[] = []
  private liveEntities = new Map<number, LiveEntityVisual>()
  private visualEntities: Cesium.Entity[] = []
  private replayDataSource: Cesium.CzmlDataSource | null = null
  private onlineLayer: Cesium.ImageryLayer | null = null
  private offlineLayer: Cesium.ImageryLayer | null = null
  private cameraMode: 'GLOBAL' | 'FOLLOW_DEFENDER' | 'FOLLOW_UAV' | 'FOLLOW_MISSILE' = 'GLOBAL'
  private detailLevel: 'FULL' | 'FAST' = 'FULL'
  private clickHandler: Cesium.ScreenSpaceEventHandler
  private onMapPickCb: ((enu: [number, number, number], lla: { lat_deg: number; lon_deg: number; alt_m: number }) => void) | null = null
  private lastCameraFollowId = 0

  constructor(container: HTMLElement) {
    // Offline-safe base grid provider so zero Ion token or network call is required on startup
    const offlineCanvas = document.createElement('canvas')
    offlineCanvas.width = 256
    offlineCanvas.height = 256
    const ctx = offlineCanvas.getContext('2d')!
    ctx.fillStyle = '#0e1726'
    ctx.fillRect(0, 0, 256, 256)
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.14)'
    ctx.lineWidth = 1
    for (let i = 0; i <= 256; i += 32) {
      ctx.beginPath(); ctx.moveTo(i, 0); ctx.lineTo(i, 256); ctx.stroke()
      ctx.beginPath(); ctx.moveTo(0, i); ctx.lineTo(256, i); ctx.stroke()
    }
    const offlineProvider = new Cesium.SingleTileImageryProvider({
      url: offlineCanvas.toDataURL('image/png'),
      tileWidth: 256,
      tileHeight: 256,
    })

    this.viewer = new Cesium.Viewer(container, {
      animation: true,
      timeline: true,
      baseLayerPicker: false,
      geocoder: false,
      homeButton: false,
      sceneModePicker: false,
      navigationHelpButton: false,
      fullscreenButton: false,
      infoBox: false,
      selectionIndicator: false,
      baseLayer: new Cesium.ImageryLayer(offlineProvider),
      shouldAnimate: true,
      contextOptions: {
        webgl: {
          alpha: false,
          antialias: true,
          preserveDrawingBuffer: true,
        },
      },
    })
    this.offlineLayer = this.viewer.imageryLayers.get(0)

    this.viewer.scene.globe.baseColor = Cesium.Color.fromCssColorString('#0c1524')
    this.viewer.scene.skyAtmosphere!.show = true
    this.viewer.scene.globe.enableLighting = false
    this.viewer.scene.globe.depthTestAgainstTerrain = false
    // Disable shadows & heavy post-process for smooth software/GPU rendering
    this.viewer.shadows = false

    // Hide default animation/timeline unless in CZML replay
    this.setReplayChromeVisible(false)

    // Interactive map picking for Scenario Editor
    this.clickHandler = new Cesium.ScreenSpaceEventHandler(this.viewer.scene.canvas)
    this.clickHandler.setInputAction((movement: Cesium.ScreenSpaceEventHandler.PositionedEvent) => {
      if (!this.onMapPickCb) return
      let cartesian: Cesium.Cartesian3 | undefined = this.viewer.scene.pickPosition(movement.position)
      if (!Cesium.defined(cartesian)) {
        cartesian = this.viewer.camera.pickEllipsoid(movement.position, this.viewer.scene.globe.ellipsoid)
      }
      if (!Cesium.defined(cartesian)) return
      const enu = this.ecefToEnu(cartesian)
      const carto = Cesium.Cartographic.fromCartesian(cartesian)
      this.onMapPickCb(enu, {
        lat_deg: Cesium.Math.toDegrees(carto.latitude),
        lon_deg: Cesium.Math.toDegrees(carto.longitude),
        alt_m: carto.height,
      })
    }, Cesium.ScreenSpaceEventType.LEFT_CLICK)
  }

  setOnMapPick(
    cb: ((enu: [number, number, number], lla: { lat_deg: number; lon_deg: number; alt_m: number }) => void) | null
  ) {
    this.onMapPickCb = cb
  }

  setReplayChromeVisible(visible: boolean) {
    const anim = this.viewer.animation?.container as HTMLElement | undefined
    const tl = this.viewer.timeline?.container as HTMLElement | undefined
    if (anim) anim.style.display = visible ? 'block' : 'none'
    if (tl) tl.style.display = visible ? 'block' : 'none'
  }

  setOnlineImagery(enabled: boolean) {
    if (enabled) {
      if (!this.onlineLayer) {
        const provider = new Cesium.UrlTemplateImageryProvider({
          url: 'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
          maximumLevel: 18,
        })
        this.onlineLayer = this.viewer.imageryLayers.addImageryProvider(provider)
      }
      this.onlineLayer.show = true
      if (this.offlineLayer) this.offlineLayer.show = false
    } else {
      if (this.onlineLayer) this.onlineLayer.show = false
      if (this.offlineLayer) this.offlineLayer.show = true
    }
  }

  setDetailLevel(level: 'FULL' | 'FAST') {
    this.detailLevel = level
    if (level === 'FAST') {
      this.clearVisualPrimitives()
    }
  }

  setCameraMode(mode: 'GLOBAL' | 'FOLLOW_DEFENDER' | 'FOLLOW_UAV' | 'FOLLOW_MISSILE') {
    this.cameraMode = mode
    if (mode === 'GLOBAL') {
      this.viewer.trackedEntity = undefined
      this.lastCameraFollowId = 0
      this.flyToGlobalOverview()
    }
  }

  private enuToEcef(enu: [number, number, number]): Cesium.Cartesian3 {
    return Cesium.Matrix4.multiplyByPoint(
      this.enuMatrix,
      new Cesium.Cartesian3(enu[0], enu[1], enu[2]),
      new Cesium.Cartesian3()
    )
  }

  private ecefToEnu(ecef: Cesium.Cartesian3): [number, number, number] {
    const inv = Cesium.Matrix4.inverse(this.enuMatrix, new Cesium.Matrix4())
    const p = Cesium.Matrix4.multiplyByPoint(inv, ecef, new Cesium.Cartesian3())
    return [Number(p.x.toFixed(1)), Number(p.y.toFixed(1)), Number(p.z.toFixed(1))]
  }

  async loadMap(mapMeta: MapMeta) {
    this.originLla = { ...mapMeta.origin_lla }
    this.currentBaseAlt = mapMeta.base_alt_m ?? 400
    const originEcef = Cesium.Cartesian3.fromDegrees(
      mapMeta.origin_lla.lon_deg,
      mapMeta.origin_lla.lat_deg,
      mapMeta.origin_lla.alt_m
    )
    this.enuMatrix = Cesium.Transforms.eastNorthUpToFixedFrame(originEcef)

    // Clear previous terrain & buildings
    if (this.terrainPrimitive) {
      this.viewer.scene.primitives.remove(this.terrainPrimitive)
      this.terrainPrimitive = null
    }
    for (const be of this.buildingEntities) this.viewer.entities.remove(be)
    this.buildingEntities = []

    // Load exact local DEM-generated textured terrain GLB anchored at ENU origin
    // (authored in glTF standard +Y up / +Z forward: (y_enu, z_enu, x_enu) -> ENU (x_enu, y_enu, z_enu))
    if (mapMeta.terrain_glb) {
      try {
        const model = await Cesium.Model.fromGltfAsync({
          url: `/assets/maps/${mapMeta.terrain_glb}`,
          modelMatrix: this.enuMatrix,
          upAxis: Cesium.Axis.Y,
          forwardAxis: Cesium.Axis.Z,
          allowPicking: true,
        })
        this.terrainPrimitive = this.viewer.scene.primitives.add(model)
      } catch (err) {
        console.warn('Terrain GLB load failed, falling back to globe:', err)
      }
    }

    // Render 3D buildings from identical scenario footprints used by C++ BuildingBvh
    if (mapMeta.buildings && mapMeta.buildings.length > 0) {
      const originAlt = mapMeta.origin_lla.alt_m ?? 0
      for (const b of mapMeta.buildings) {
        const positions = b.polygon_enu.map((pt) => this.enuToEcef([pt[0], pt[1], b.base_z]))
        const ent = this.viewer.entities.add({
          name: b.name || b.id,
          polygon: {
            hierarchy: new Cesium.PolygonHierarchy(positions),
            height: originAlt + b.base_z,
            extrudedHeight: originAlt + b.roof_z,
            material: Cesium.Color.fromCssColorString('#334155').withAlpha(0.92),
            outline: true,
            outlineColor: Cesium.Color.fromCssColorString('#38bdf8').withAlpha(0.55),
          },
          label: {
            text: b.name || b.id,
            font: '11px sans-serif',
            fillColor: Cesium.Color.fromCssColorString('#cbd5e1'),
            showBackground: true,
            backgroundColor: Cesium.Color.fromCssColorString('#0f172a').withAlpha(0.65),
            distanceDisplayCondition: new Cesium.DistanceDisplayCondition(0, 1200),
            pixelOffset: new Cesium.Cartesian2(0, -10),
          },
        })
        // Place building label at centroid roof
        const cx = b.polygon_enu.reduce((s, p) => s + p[0], 0) / b.polygon_enu.length
        const cy = b.polygon_enu.reduce((s, p) => s + p[1], 0) / b.polygon_enu.length
        ent.position = new Cesium.ConstantPositionProperty(this.enuToEcef([cx, cy, b.roof_z + 3]))
        this.buildingEntities.push(ent)
      }
    }

    this.flyToGlobalOverview(this.currentBaseAlt)
  }

  flyToGlobalOverview(baseAlt?: number) {
    const alt = baseAlt ?? this.currentBaseAlt
    const target = this.enuToEcef([80, 40, alt + 40])
    const camPos = this.enuToEcef([-520, -680, alt + 520])
    const dir = Cesium.Cartesian3.normalize(
      Cesium.Cartesian3.subtract(target, camPos, new Cesium.Cartesian3()),
      new Cesium.Cartesian3()
    )
    const localUp = Cesium.Cartesian3.normalize(
      Cesium.Matrix4.multiplyByPointAsVector(
        this.enuMatrix,
        Cesium.Cartesian3.UNIT_Z,
        new Cesium.Cartesian3()
      ),
      new Cesium.Cartesian3()
    )
    const right = Cesium.Cartesian3.normalize(
      Cesium.Cartesian3.cross(dir, localUp, new Cesium.Cartesian3()),
      new Cesium.Cartesian3()
    )
    const upVec = Cesium.Cartesian3.normalize(
      Cesium.Cartesian3.cross(right, dir, new Cesium.Cartesian3()),
      new Cesium.Cartesian3()
    )
    this.viewer.camera.flyTo({
      destination: camPos,
      orientation: {
        direction: dir,
        up: upVec,
      },
      duration: 0.7,
    })
  }

  clearLiveEntities() {
    this.viewer.trackedEntity = undefined
    this.lastCameraFollowId = 0
    for (const item of this.liveEntities.values()) {
      this.viewer.entities.remove(item.entity)
      this.viewer.entities.remove(item.trailEntity)
    }
    this.liveEntities.clear()
    this.clearVisualPrimitives()
  }

  clearVisualPrimitives() {
    for (const ve of this.visualEntities) {
      this.viewer.entities.remove(ve)
    }
    this.visualEntities = []
  }

  exitReplay() {
    if (this.replayDataSource) {
      this.viewer.dataSources.remove(this.replayDataSource, true)
      this.replayDataSource = null
    }
    this.setReplayChromeVisible(false)
    this.viewer.trackedEntity = undefined
  }

  async loadCzmlReplay(czml: any[]) {
    this.clearLiveEntities()
    this.exitReplay()
    this.replayDataSource = await Cesium.CzmlDataSource.load(czml)
    await this.viewer.dataSources.add(this.replayDataSource)
    this.setReplayChromeVisible(true)
    this.viewer.clock.shouldAnimate = true
    this.viewer.clock.multiplier = 1.0
    if (this.replayDataSource.entities.values.length > 0) {
      await this.viewer.zoomTo(this.replayDataSource)
    }
  }

  applyTelemetryFrame(frame: TelemetryFrame) {
    const activeIds = new Set<number>()
    const showFull = this.detailLevel === 'FULL' && frame.detail_level === 'FULL'

    for (const pose of frame.entities) {
      activeIds.add(pose.id)
      const posEcef = Cesium.Cartesian3.fromDegrees(pose.lon_deg, pose.lat_deg, pose.alt_m)
      let rec = this.liveEntities.get(pose.id)

      if (!rec) {
        const colorHex =
          pose.faction === 'red' ? '#f43f5e' : pose.role === 'missile' ? '#facc15' : '#38bdf8'
        const color = Cesium.Color.fromCssColorString(colorHex)
        const trailPositions: Cesium.Cartesian3[] = [posEcef]
        const trailEntity = this.viewer.entities.add({
          polyline: {
            positions: new Cesium.CallbackProperty(() => trailPositions, false),
            width: pose.role === 'missile' ? 3.2 : 2.2,
            material:
              pose.role === 'missile'
                ? new Cesium.PolylineGlowMaterialProperty({ glowPower: 0.25, color })
                : color.withAlpha(0.8),
          },
        })

        const entityOpts: Cesium.Entity.ConstructorOptions = {
          name: pose.name,
          position: posEcef,
          point: {
            pixelSize: pose.role === 'missile' ? 7 : 9,
            color,
            outlineColor: Cesium.Color.WHITE,
            outlineWidth: 1.5,
          },
          label: {
            text: `${pose.name}`,
            font: '12px sans-serif',
            fillColor: Cesium.Color.WHITE,
            outlineColor: Cesium.Color.fromCssColorString('#0f172a'),
            outlineWidth: 3,
            style: Cesium.LabelStyle.FILL_AND_OUTLINE,
            pixelOffset: new Cesium.Cartesian2(0, -30),
            showBackground: true,
            backgroundColor: Cesium.Color.fromCssColorString('#0f172a').withAlpha(0.72),
          },
        }
        if (pose.glb_asset) {
          entityOpts.model = {
            uri: `/assets/models/${pose.glb_asset}`,
            scale: pose.mesh_axis_fix?.scale ?? 2.0,
            minimumPixelSize: pose.mesh_axis_fix?.min_pixel_size ?? 48,
            maximumScale: 40,
          }
        }
        const entity = this.viewer.entities.add(entityOpts)
        rec = {
          entity,
          trailPositions,
          trailEntity,
          role: pose.role,
          faction: pose.faction,
          glbAsset: pose.glb_asset || '',
        }
        this.liveEntities.set(pose.id, rec)
      }

      // Position & attitude (applying single-point .glb axis fix only at render boundary)
      rec.entity.position = new Cesium.ConstantPositionProperty(posEcef)
      const hpr = new Cesium.HeadingPitchRoll(
        Cesium.Math.toRadians(pose.heading_deg + (pose.mesh_axis_fix?.heading_offset_deg ?? 0) - 90.0),
        Cesium.Math.toRadians(pose.pitch_deg + (pose.mesh_axis_fix?.pitch_offset_deg ?? 0)),
        Cesium.Math.toRadians(pose.roll_deg + (pose.mesh_axis_fix?.roll_offset_deg ?? 0))
      )
      rec.entity.orientation = new Cesium.ConstantProperty(
        Cesium.Transforms.headingPitchRollQuaternion(posEcef, hpr)
      )

      if (rec.entity.model) {
        rec.entity.model.show = new Cesium.ConstantProperty(pose.alive || pose.role !== 'missile')
        if (pose.damage_level === 'L3_CATASTROPHIC_KILL') {
          rec.entity.model.color = new Cesium.ConstantProperty(Cesium.Color.fromCssColorString('#ef4444').withAlpha(0.75))
        }
      }

      // Label status
      if (rec.entity.label) {
        const tag = pose.alive ? pose.state_tag : pose.damage_level
        rec.entity.label.text = new Cesium.ConstantProperty(
          showFull
            ? `${pose.name} [${pose.damage_level}]\n${pose.speed_mps.toFixed(0)} m/s | ${tag}`
            : `${pose.name} [${pose.damage_level}]`
        )
      }

      // Append trail point (capped for steady memory)
      const last = rec.trailPositions[rec.trailPositions.length - 1]
      if (!last || Cesium.Cartesian3.distance(last, posEcef) > (pose.role === 'missile' ? 1.5 : 3.0)) {
        rec.trailPositions.push(posEcef)
        const cap = showFull ? 600 : 120
        if (rec.trailPositions.length > cap) rec.trailPositions.shift()
      }
      rec.trailEntity.show = true
    }

    // Hide despawned missiles while keeping their trail visible
    for (const [id, rec] of this.liveEntities.entries()) {
      if (!activeIds.has(id) && rec.entity.model) {
        rec.entity.model.show = new Cesium.ConstantProperty(false)
      }
    }

    // Visual primitives strictly gated by FULL mode
    this.clearVisualPrimitives()
    if (showFull && frame.visuals) {
      for (const v of frame.visuals) {
        this.renderVisualPrimitive(v)
      }
    }

    // Camera follow target management
    this.updateCameraFollow(frame.entities)
  }

  private renderVisualPrimitive(v: VisualPrimitive) {
    const color = Cesium.Color.fromCssColorString(v.color_hex || '#00e5ff')
    const o = this.enuToEcef(v.origin_enu)
    const t = this.enuToEcef(v.target_enu)

    if (v.kind === 'LASER_BEAM' || v.kind === 'EO_LOCK') {
      const ent = this.viewer.entities.add({
        polyline: {
          positions: [o, t],
          width: v.kind === 'LASER_BEAM' ? 4.0 : 1.5,
          material:
            v.kind === 'LASER_BEAM'
              ? new Cesium.PolylineGlowMaterialProperty({ glowPower: 0.35, color })
              : new Cesium.PolylineDashMaterialProperty({ color: color.withAlpha(0.75), dashLength: 12 }),
        },
      })
      this.visualEntities.push(ent)
    } else if (v.kind === 'RADAR_CONE') {
      const azRad = Cesium.Math.toRadians(v.azimuth_deg)
      const halfRad = Cesium.Math.toRadians(v.half_angle_deg)
      const r = Math.min(v.radius_m, 950)
      const pts: Cesium.Cartesian3[] = [o]
      for (let i = -4; i <= 4; ++i) {
        const a = azRad + (i / 4) * halfRad
        pts.push(this.enuToEcef([v.origin_enu[0] + r * Math.sin(a), v.origin_enu[1] + r * Math.cos(a), v.origin_enu[2] + 65]))
      }
      pts.push(o)
      const ent = this.viewer.entities.add({
        polygon: {
          hierarchy: new Cesium.PolygonHierarchy(pts),
          perPositionHeight: true,
          material: color.withAlpha(0.14),
          outline: true,
          outlineColor: color.withAlpha(0.42),
        },
      })
      this.visualEntities.push(ent)
    } else if (v.kind === 'RF_RING') {
      const ent = this.viewer.entities.add({
        position: o,
        ellipse: {
          semiMajorAxis: Math.min(v.radius_m, 750),
          semiMinorAxis: Math.min(v.radius_m, 750),
          height: this.originLla.alt_m + v.origin_enu[2],
          material: color.withAlpha(0.08),
          outline: true,
          outlineColor: color.withAlpha(0.5),
        },
      })
      this.visualEntities.push(ent)
    }
  }

  private updateCameraFollow(entities: EntityPoseSample[]) {
    if (this.cameraMode === 'GLOBAL') return
    let candidate: EntityPoseSample | undefined
    if (this.cameraMode === 'FOLLOW_MISSILE') {
      candidate = entities.find((e) => e.role === 'missile' && e.alive)
    } else if (this.cameraMode === 'FOLLOW_UAV') {
      candidate = entities.find((e) => e.role === 'uav' && e.faction === 'red')
    } else if (this.cameraMode === 'FOLLOW_DEFENDER') {
      candidate = entities.find((e) => e.role === 'platform')
    }
    if (!candidate || candidate.id === this.lastCameraFollowId) return
    const rec = this.liveEntities.get(candidate.id)
    if (rec) {
      this.viewer.trackedEntity = rec.entity
      this.lastCameraFollowId = candidate.id
    }
  }

  destroy() {
    this.clickHandler.destroy()
    this.clearLiveEntities()
    this.exitReplay()
    this.viewer.destroy()
  }
}
