/* Offline 3D geographic twin of New York I-95.
 * Shares exact origin, ENU projection, building footprints, and overlay defaults with viewport3d.js and anti_drone/geography.py.
 */
(function () {
  'use strict';

  const ORIGIN = [-73.9385, 40.8472]; // Default [lon, lat] (NY I-95); dynamically synced per world
  const METERS_PER_DEGREE = 111319.490793;
  const WORLD_URLS = {
    ny_i95: '/assets/ny-i95-world.json',
  };

  function formatLatLon(lat, lon) {
    const ns = lat >= 0 ? 'N' : 'S';
    const ew = lon >= 0 ? 'E' : 'W';
    return `${Math.abs(lat).toFixed(5)}° ${ns} · ${Math.abs(lon).toFixed(5)}° ${ew}`;
  }

  const collection = (features) => ({ type: 'FeatureCollection', features });
  const feature = (geometry, properties = {}) => ({ type: 'Feature', geometry, properties });

  class GeographicMap3D {
    constructor() {
      this.map = null;
      this.ready = false;
      this.loading = false;
      this.state = null;
      this.world = null;
      this.worldId = 'ny_i95';
      this._worldReqSeq = 0;
      this.lastUpdate = 0;
      this.origin = [...ORIGIN];
      this.follow = true;
      this.viewMode = '2d';
      this.streetMap = false;
      this.recentTrail = true;
      this.droneMarker = null;

      // Natural geographic presentation: all diagnostic/tactical overlays OFF by default.
      this.overlays = {
        trails: false,
        geofence: false,
        route: false,
        reported: false,
      };

      // Interactive start-location picker state
      this.startPickMode = false;
      this._onStartPick = null;
      this.startMarker = null;
      this._pendingFocus = null;
      this._trainingKey = '';
      this._lastBackendStartKey = '';
      this._lastSessionStarted = undefined;
      this._followBound = false;
    }

    toGeographic(x, y) {
      const cosLat = Math.cos((this.origin[1] * Math.PI) / 180);
      return [
        this.origin[0] + x / (METERS_PER_DEGREE * cosLat),
        this.origin[1] + y / METERS_PER_DEGREE,
      ];
    }

    position(x, y) {
      return this.toGeographic(x, y);
    }

    toLocal(lon, lat) {
      const cosLat = Math.cos((this.origin[1] * Math.PI) / 180);
      return {
        x: (lon - this.origin[0]) * METERS_PER_DEGREE * cosLat,
        y: (lat - this.origin[1]) * METERS_PER_DEGREE,
      };
    }

    polygon(points, properties = {}) {
      return feature(
        { type: 'Polygon', coordinates: [points.map((p) => this.toGeographic(p[0], p[1]))] },
        properties
      );
    }

    async open() {
      if (this.map) {
        this.map.resize();
        return;
      }
      if (this.loading) return;
      const container = document.getElementById('geographic-map3d');
      if (!container) return;

      this.loading = true;
      const status = document.getElementById('map3d-status');
      if (status) status.hidden = false;

      try {
        const worldUrl = WORLD_URLS[this.worldId] || WORLD_URLS.ny_i95;
        const [lib, response] = await Promise.all([
          import('/vendor/maplibre-gl.mjs'),
          fetch(worldUrl),
        ]);
        if (!response.ok) throw Error('World data unavailable');
        this.lib = lib;
        this.world = await response.json();
        if (Array.isArray(this.world.origin) && this.world.origin.length >= 2) {
          this.origin = [Number(this.world.origin[0]), Number(this.world.origin[1])];
        }

        this.map = new lib.Map({
          container: 'geographic-map3d',
          style: {
            version: 8,
            sources: {},
            layers: [{ id: 'ground', type: 'background', paint: { 'background-color': '#e4e8df' } }],
            light: { anchor: 'viewport', color: '#fff8e7', intensity: 0.48, position: [1.5, 195, 42] },
          },
          center: this.world?.training_site?.center ? this.toGeographic(...this.world.training_site.center) : this.origin,
          zoom: 16.7,
          pitch: 0,
          bearing: 0,
          maxZoom: 20,
          minZoom: 13.5,
          attributionControl: false,
          canvasContextAttributes: { antialias: true },
        });

        this.map.addControl(new lib.NavigationControl({ visualizePitch: true, showCompass: false }), 'top-right');
        this.map.addControl(new lib.ScaleControl({ unit: 'metric', maxWidth: 75 }), 'bottom-left');

        this.map.on('load', () => {
          this.addWorld();
          this.ready = true;
          this.setViewMode('2d');
          this._bindMiniMapControls();
          if (status) status.hidden = true;
          this._applyPickCursor();
          this._refreshStartPin();
          if (this._pendingFocus) {
            const { center, zoom } = this._pendingFocus;
            this._pendingFocus = null;
            this.map.jumpTo({ center, zoom });
          }
          this.update(this.state, true);
        });

        this.map.on('error', (event) => {
          if (this.streetMap && event.sourceId === 'aeris-streets') {
            this.setStreetMap(false);
            this._mapMessage('Street map unavailable. Offline tracking is active.');
            return;
          }
          if (status) {
            status.hidden = false;
            status.textContent = 'The tracking map is unavailable. Flight controls and telemetry remain available.';
          }
        });

        this.map.on('dragstart', () => {
          this.follow = false;
          this.syncFollowButton();
        });

        this.map.on('click', (e) => {
          if (!this.startPickMode || !e || !e.lngLat) return;
          const lon = Number(e.lngLat.lng);
          const lat = Number(e.lngLat.lat);
          const { x, y } = this.toLocal(lon, lat);
          const picked = { x, y, lon, lat };
          this.setStartMarker(picked);
          if (this._onStartPick) {
            this._onStartPick(picked);
          }
        });

        // Subtle building clearance hint while picking a launch point (no visual clutter)
        this.map.on('mousemove', (e) => {
          if (!this.ready || !this.map) return;
          const canvas = this.map.getCanvas();
          if (!this.startPickMode) {
            if (canvas.title) canvas.title = '';
            return;
          }
          const hits = this.map.queryRenderedFeatures(e.point, { layers: ['city', 'city-flat', 'training'] });
          if (hits && hits.length > 0) {
            const h = Number(hits[0].properties?.height || 0);
            const name = hits[0].properties?.name || 'Building';
            const minAlt = Math.ceil(h + 2.5);
            canvas.title = h > 0
              ? `${name} (~${h.toFixed(1)} m) — set altitude ≥ ${minAlt} m or pick open airspace`
              : `${name} — click to place launch point`;
          } else if (canvas.title) {
            canvas.title = '';
          }
        });

        if (!this._followBound) {
          this._followBound = true;
          document.getElementById('map-follow')?.addEventListener('click', () => {
            this.follow = !this.follow;
            this.syncFollowButton();
            this.update(this.state, true);
          });
        }

        new ResizeObserver(() => this.map?.resize()).observe(container);
      } catch (error) {
        if (status) status.textContent = 'The tracking map could not start. ' + error.message;
        this.map?.remove();
        this.map = null;
      } finally {
        this.loading = false;
      }
    }

    syncFollowButton() {
      const b = document.getElementById('map-follow');
      if (b) {
        b.setAttribute('aria-pressed', String(this.follow));
        b.textContent = this.follow ? 'Following UAV' : 'Follow UAV';
      }
    }

    _mapMessage(message) {
      const label = document.getElementById('map-source-note');
      if (label) label.textContent = message;
    }

    _bindMiniMapControls() {
      document.getElementById('map-view-2d')?.addEventListener('click', () => this.setViewMode('2d'));
      document.getElementById('map-view-3d')?.addEventListener('click', () => this.setViewMode('3d'));
      document.getElementById('map-streets')?.addEventListener('change', (event) => this.setStreetMap(event.target.checked));
      document.getElementById('map-recent-trail')?.addEventListener('change', (event) => {
        this.recentTrail = event.target.checked;
        this.update(this.state, true);
      });
      document.getElementById('map-expand')?.addEventListener('click', () => this.setExpanded(!this.expanded));
      document.addEventListener('keydown', (event) => {
        if (event.key === 'Escape' && this.expanded) this.setExpanded(false);
      });
    }

    setExpanded(expanded) {
      this.expanded = Boolean(expanded);
      document.querySelector('.tracking-card')?.classList.toggle('map-expanded', this.expanded);
      const button = document.getElementById('map-expand');
      if (button) {
        button.setAttribute('aria-expanded', String(this.expanded));
        button.textContent = this.expanded ? 'Close map' : 'Expand';
      }
      this.map?.resize();
    }

    setViewMode(mode) {
      if (!['2d', '3d'].includes(mode)) return;
      this.viewMode = mode;
      if (!this.map || !this.ready) return;
      const flat = mode === '2d';
      this.map.jumpTo({ pitch: flat ? 0 : 54, bearing: flat ? 0 : 62 });
      if (flat) {
        this.map.dragRotate.disable();
        this.map.touchZoomRotate.disableRotation();
      } else {
        this.map.dragRotate.enable();
        this.map.touchZoomRotate.enableRotation();
      }
      for (const value of ['2d', '3d']) {
        const button = document.getElementById('map-view-' + value);
        button?.setAttribute('aria-pressed', String(mode === value));
        button?.classList.toggle('active', mode === value);
      }
      this._syncBaseLayers();
      this.update(this.state, true);
    }

    setStreetMap(enabled) {
      if (!this.ready || !this.map) return;
      this.streetMap = Boolean(enabled);
      if (this.streetMap && !this.map.getSource('aeris-streets')) {
        // Only normal visible-map tile requests, on explicit opt-in. No prefetch
        // or offline tile downloads; browser HTTP caching remains untouched.
        this.map.addSource('aeris-streets', {
          type: 'raster', tileSize: 256, maxzoom: 19,
          tiles: ['https://tile.openstreetmap.org/{z}/{x}/{y}.png'],
          attribution: '© OpenStreetMap contributors',
        });
        this.map.addLayer({ id: 'aeris-streets', type: 'raster', source: 'aeris-streets' }, 'parks');
      }
      const checkbox = document.getElementById('map-streets');
      if (checkbox) checkbox.checked = this.streetMap;
      const attribution = document.getElementById('map-street-attribution');
      if (attribution) attribution.hidden = !this.streetMap;
      this._syncBaseLayers();
      this._mapMessage(this.streetMap
        ? 'OpenStreetMap · online geographic context. Scene alignment is approximate.'
        : 'Offline scene map · same simulated position as the 3D view.');
    }

    _syncBaseLayers() {
      if (!this.map) return;
      const visibility = (id, visible) => {
        if (this.map.getLayer(id)) this.map.setLayoutProperty(id, 'visibility', visible ? 'visible' : 'none');
      };
      for (const id of ['parks', 'water', 'roads-edge', 'roads']) visibility(id, !this.streetMap);
      visibility('aeris-streets', this.streetMap);
      visibility('city-flat', this.viewMode === '2d' && !this.streetMap);
      visibility('city', this.viewMode === '3d');
      visibility('facility-plan', this.viewMode === '2d');
      visibility('training', this.viewMode === '3d');
      visibility('aeris-drone', this.viewMode === '3d');
    }

    addSource(name, features) {
      this.map.addSource(name, { type: 'geojson', data: collection(features) });
    }

    _buildWorldFeatures(w) {
      const parks = (w.landuse || []).map((p) => this.polygon(p.polygon));
      const water = (w.water || []).map((p) => this.polygon(p.polygon));
      const roads = (w.roads || []).map((r) =>
        feature(
          { type: 'LineString', coordinates: r.points.map((p) => this.toGeographic(p[0], p[1])) },
          { width: r.width || 6 }
        )
      );
      const colorForBuilding = (b) => {
        if (b.height_source === 'training') return '#b2bfad';
        if (b.kind === 'refinery') return '#9b7659';
        if (b.kind === 'bridge') return '#93a6b4';
        if (b.kind === 'tower') return '#8796a6';
        if (b.kind === 'apartments') return '#c7beb0';
        if (b.kind === 'garages') return '#b5bcc1';
        return '#caccc0';
      };
      const city = (w.buildings || []).map((b) =>
        this.polygon(b.polygon, {
          height: Number(b.height) || 6,
          base_z: Number(b.base_z) || 0,
          name: b.name || 'Building',
          kind: b.kind || 'building',
          color: colorForBuilding(b),
        })
      );
      return { parks, water, roads, city };
    }

    async setWorld(worldId) {
      if (!WORLD_URLS[worldId] || worldId === this.worldId) return;
      this.worldId = worldId;
      this.origin = [...ORIGIN];
      this.startMarker = null;
      this._trainingKey = '';
      this._lastBackendStartKey = '';
      const reqId = ++this._worldReqSeq;
      if (!this.map || !this.ready) return;
      try {
        const resp = await fetch(WORLD_URLS[worldId]);
        if (!resp.ok || reqId !== this._worldReqSeq) return;
        const w = await resp.json();
        this.world = w;
        if (Array.isArray(w.origin) && w.origin.length >= 2) {
          this.origin = [Number(w.origin[0]), Number(w.origin[1])];
        }
        const feats = this._buildWorldFeatures(w);
        const boundary = w.training_site?.parcel_outline;
        this.map.getSource('refinery-parcel')?.setData(collection(boundary ? [this.polygon(boundary)] : []));
        this.map.getSource('parks')?.setData(collection(feats.parks));
        this.map.getSource('water')?.setData(collection(feats.water));
        this.map.getSource('roads')?.setData(collection(feats.roads));
        this.map.getSource('city')?.setData(collection(feats.city));
        this.map.getSource('training')?.setData(collection([]));
        this.map.getSource('aeris-start-pin')?.setData(collection([]));
        const flat = this.viewMode === '2d';
        this.map.jumpTo({
          center: this.world?.training_site?.center ? this.toGeographic(...this.world.training_site.center) : this.origin,
          zoom: worldId === 'ny_i95' ? 15.6 : 16.2,
          pitch: flat ? 0 : 54,
          bearing: flat ? 0 : (worldId === 'ny_i95' ? 62 : -24),
        });
        this.update(this.state, true);
      } catch (_) {
        /* keep current map source on transient error */
      }
    }

    addWorld() {
      const map = this.map;
      const feats = this._buildWorldFeatures(this.world || {});

      this.addSource('parks', feats.parks);
      map.addLayer({ id: 'parks', type: 'fill', source: 'parks', paint: { 'fill-color': '#cfe0c3', 'fill-opacity': 0.84 } });

      this.addSource('water', feats.water);
      map.addLayer({ id: 'water', type: 'fill', source: 'water', paint: { 'fill-color': '#8fbcc6' } });

      this.addSource('roads', feats.roads);
      map.addLayer({
        id: 'roads-edge',
        type: 'line',
        source: 'roads',
        paint: { 'line-color': '#c6c5b8', 'line-width': ['interpolate', ['linear'], ['zoom'], 14, 1, 18, 16] },
      });
      map.addLayer({
        id: 'roads',
        type: 'line',
        source: 'roads',
        paint: { 'line-color': '#f7f6ec', 'line-width': ['interpolate', ['linear'], ['zoom'], 14, 0.5, 18, 12] },
      });

      this.addSource('city', feats.city);
      map.addLayer({ id: 'city-flat', type: 'fill', source: 'city',
        paint: { 'fill-color': ['get', 'color'], 'fill-opacity': 0.75, 'fill-outline-color': '#8fa099' } });
      map.addLayer({
        id: 'city',
        type: 'fill-extrusion',
        source: 'city',
        paint: {
          'fill-extrusion-color': ['get', 'color'],
          'fill-extrusion-base': ['coalesce', ['get', 'base_z'], 0],
          'fill-extrusion-height': ['get', 'height'],
          'fill-extrusion-opacity': 1,
          'fill-extrusion-vertical-gradient': true,
        },
      });

      const boundary = this.world?.training_site?.parcel_outline;
      this.addSource('refinery-parcel', boundary ? [this.polygon(boundary)] : []);
      map.addLayer({id: 'refinery-edge', type: 'line', source: 'refinery-parcel',
        paint: {'line-color': '#9c6018', 'line-width': 2}});
      this.addSource('training', []);
      map.addLayer({ id: 'facility-plan', source: 'city', type: 'fill',
        filter: ['==', ['get', 'kind'], 'refinery'],
        paint: { 'fill-color': '#b68758', 'fill-outline-color': '#663f26' } });
      map.addLayer({
        id: 'training',
        type: 'fill-extrusion',
        source: 'training',
        paint: {
          'fill-extrusion-color': '#b9c4b6',
          'fill-extrusion-height': ['get', 'height'],
          'fill-extrusion-opacity': 1,
          'fill-extrusion-vertical-gradient': true,
        },
      });

      // Overlay sources start completely empty (OFF by default)
      for (const name of ['site', 'route', 'trail', 'recent-trail', 'drone', 'reported', 'start-pin']) {
        this.addSource('aeris-' + name, []);
      }

      map.addLayer({
        id: 'aeris-site',
        type: 'fill',
        source: 'aeris-site',
        paint: { 'fill-color': '#d39384', 'fill-opacity': 0.18 },
      });
      map.addLayer({
        id: 'aeris-site-outline',
        type: 'line',
        source: 'aeris-site',
        paint: { 'line-color': '#c0796d', 'line-width': 1.5, 'line-dasharray': [3, 2] },
      });
      map.addLayer({
        id: 'aeris-route',
        type: 'line',
        source: 'aeris-route',
        paint: { 'line-color': '#5d7e86', 'line-width': 2, 'line-dasharray': [2, 3] },
      });
      map.addLayer({
        id: 'aeris-trail',
        type: 'line',
        source: 'aeris-trail',
        paint: { 'line-color': '#2b7a5e', 'line-width': 2.8 },
      });
      map.addLayer({ id: 'aeris-recent-trail', type: 'line', source: 'aeris-recent-trail',
        paint: { 'line-color': '#0f766e', 'line-width': 2.5, 'line-opacity': 0.7 } });

      // Clean launch start pin (emerald halo + crisp emerald ring + white core)
      map.addLayer({
        id: 'aeris-start-pin-halo',
        type: 'circle',
        source: 'aeris-start-pin',
        paint: {
          'circle-color': '#10b981',
          'circle-radius': 14,
          'circle-opacity': 0.22,
        },
      });
      map.addLayer({
        id: 'aeris-start-pin-ring',
        type: 'circle',
        source: 'aeris-start-pin',
        paint: {
          'circle-color': '#059669',
          'circle-radius': 7.5,
          'circle-stroke-color': '#ffffff',
          'circle-stroke-width': 2.5,
        },
      });
      map.addLayer({
        id: 'aeris-start-pin-core',
        type: 'circle',
        source: 'aeris-start-pin',
        paint: {
          'circle-color': '#ffffff',
          'circle-radius': 2.6,
        },
      });

      map.addLayer({
        id: 'aeris-drone',
        type: 'fill-extrusion',
        source: 'aeris-drone',
        paint: {
          'fill-extrusion-color': '#1f5c48',
          'fill-extrusion-base': ['get', 'base'],
          'fill-extrusion-height': ['get', 'top'],
        },
      });
      map.addLayer({
        id: 'aeris-reported',
        type: 'circle',
        source: 'aeris-reported',
        paint: {
          'circle-color': '#d28d79',
          'circle-radius': 4.5,
          'circle-stroke-color': '#ffffff',
          'circle-stroke-width': 1.2,
        },
      });
    }

    _applyPickCursor() {
      if (!this.map) return;
      const canvas = this.map.getCanvas();
      if (!canvas) return;
      canvas.style.cursor = this.startPickMode ? 'crosshair' : '';
      if (!this.startPickMode && canvas.title) {
        canvas.title = '';
      }
    }

    setStartPickMode(enabled, onPick = null) {
      this.startPickMode = Boolean(enabled);
      this._onStartPick = typeof onPick === 'function' ? onPick : null;
      const hint = document.getElementById('map-pick-hint');
      if (hint) hint.hidden = !this.startPickMode;
      this._applyPickCursor();
    }

    setStartMarker(pos) {
      let next = null;
      if (pos && Number.isFinite(Number(pos.lon)) && Number.isFinite(Number(pos.lat))) {
        const lon = Number(pos.lon);
        const lat = Number(pos.lat);
        const local = (Number.isFinite(Number(pos.x)) && Number.isFinite(Number(pos.y)))
          ? { x: Number(pos.x), y: Number(pos.y) }
          : this.toLocal(lon, lat);
        next = { x: local.x, y: local.y, lon, lat };
      } else if (pos && Number.isFinite(Number(pos.x)) && Number.isFinite(Number(pos.y))) {
        const x = Number(pos.x);
        const y = Number(pos.y);
        const [lon, lat] = this.toGeographic(x, y);
        next = { x, y, lon, lat };
      }

      if (next === null && this.startMarker === null) return;
      if (
        next &&
        this.startMarker &&
        Math.abs(this.startMarker.x - next.x) < 1e-3 &&
        Math.abs(this.startMarker.y - next.y) < 1e-3
      ) {
        return;
      }

      this.startMarker = next;
      this._refreshStartPin();
      this._updateCoordinateReadout();
    }

    focusLocation(x, y, zoom = 16.8) {
      if (!Number.isFinite(Number(x)) || !Number.isFinite(Number(y))) return;
      const center = this.toGeographic(Number(x), Number(y));
      const targetZoom = Number.isFinite(Number(zoom)) ? Number(zoom) : 16.8;
      if (!this.map || !this.ready) {
        this._pendingFocus = { center, zoom: targetZoom };
        return;
      }
      const navOpts = this.viewMode === '2d'
        ? { center, zoom: targetZoom, pitch: 0, bearing: 0 }
        : { center, zoom: targetZoom };
      if (typeof this.map.flyTo === 'function') {
        this.map.flyTo({ ...navOpts, duration: 650, essential: true });
      } else {
        this.map.jumpTo(navOpts);
      }
    }

    setOverlays(partial = {}) {
      if (!partial || typeof partial !== 'object') return;
      for (const key of ['trails', 'geofence', 'route', 'reported']) {
        if (typeof partial[key] === 'boolean') {
          this.overlays[key] = partial[key];
        }
      }
      this._refreshOverlaySources();
    }

    _refreshStartPin() {
      if (!this.ready || !this.map) return;
      const src = this.map.getSource('aeris-start-pin');
      if (!src) return;
      const flying = Boolean(this.state && this.state.session_started === true);
      if (flying || !this.startMarker) {
        src.setData(collection([]));
        return;
      }
      src.setData(
        collection([feature({ type: 'Point', coordinates: [this.startMarker.lon, this.startMarker.lat] })])
      );
    }

    _refreshOverlaySources() {
      if (!this.ready || !this.map) return;
      const state = this.state;
      const s = state?.config?.site;
      const l = state?.latest;

      // Protected zone / geofence overlay (OFF by default)
      const siteSrc = this.map.getSource('aeris-site');
      if (siteSrc) {
        if (this.overlays.geofence && s) {
          const half = s.protected_half_size;
          const [cx, cy] = s.target_waypoint || [0, 0];
          siteSrc.setData(
            collection([
              this.polygon([
                [cx-half, cy-half],
                [cx+half, cy-half],
                [cx+half, cy+half],
                [cx-half, cy+half],
                [cx-half, cy-half],
              ]),
            ])
          );
        } else {
          siteSrc.setData(collection([]));
        }
      }

      // Planned route overlay (OFF by default)
      const routeSrc = this.map.getSource('aeris-route');
      if (routeSrc) {
        if (this.overlays.route && s) {
          const originPt = state.start_location
            ? [state.start_location.x, state.start_location.y]
            : [s.default_start[0], s.default_start[1]];
          const route = [originPt, ...(state.waypoints || []).map((wp) => [wp.x, wp.y])].map((pt) =>
            this.toGeographic(pt[0], pt[1])
          );
          routeSrc.setData(collection(route.length > 1 ? [feature({ type: 'LineString', coordinates: route })] : []));
        } else {
          routeSrc.setData(collection([]));
        }
      }

      // Movement trail overlay (OFF by default)
      const trailSrc = this.map.getSource('aeris-trail');
      if (trailSrc) {
        if (this.overlays.trails) {
          const trail = (state?.history?.telemetry || []).map((t) =>
            this.toGeographic(t.p_reference.x, t.p_reference.y)
          );
          trailSrc.setData(collection(trail.length > 1 ? [feature({ type: 'LineString', coordinates: trail })] : []));
        } else {
          trailSrc.setData(collection([]));
        }
      }

      // Reported/spoofed position marker (OFF by default)
      const reportedSrc = this.map.getSource('aeris-reported');
      if (reportedSrc) {
        if (this.overlays.reported && l && l.e_k > 2 && l.p_reported) {
          reportedSrc.setData(
            collection([
              feature({ type: 'Point', coordinates: this.toGeographic(l.p_reported.x, l.p_reported.y) }),
            ])
          );
        } else {
          reportedSrc.setData(collection([]));
        }
      }
    }

    _updateCoordinateReadout() {
      const label = document.getElementById('tracking-coordinates');
      if (!label) return;
      const state = this.state;
      const awaitingStart = Boolean(state && state.session_started === false);

      if (awaitingStart) {
        if (this.startMarker) {
          label.textContent = formatLatLon(this.startMarker.lat, this.startMarker.lon);
        } else if (state.start_location_selected && state.start_location) {
          const pos = this.toGeographic(state.start_location.x, state.start_location.y);
          label.textContent = formatLatLon(pos[1], pos[0]);
        } else {
          label.textContent = 'Click map to set launch point';
        }
        return;
      }

      const p = state?.latest?.p_reference;
      if (p) {
        const pos = this.toGeographic(p.x, p.y);
        label.textContent = formatLatLon(pos[1], pos[0]);
      } else if (this.startMarker) {
        label.textContent = formatLatLon(this.startMarker.lat, this.startMarker.lon);
      }
    }

    update(state, force = false) {
      const prevStarted = this._lastSessionStarted;
      const nowStarted = state ? state.session_started : undefined;
      this.state = state;
      this._lastSessionStarted = nowStarted;

      if (!this.ready || !state) return;
      if (!force && performance.now() - this.lastUpdate < 130) return;
      this.lastUpdate = performance.now();

      const s = state.config?.site;
      const l = state.latest;

      // Sync training-site buildings whenever state.config.site.buildings changes
      if (s) {
        const buildings = s.buildings || [];
        const key = JSON.stringify(buildings.map((b) => [b.name, b.x_min, b.x_max, b.y_min, b.y_max, b.height]));
        if (key !== this._trainingKey) {
          this._trainingKey = key;
          this.map.getSource('training')?.setData(
            collection(
              buildings.map((b) =>
                this.polygon(
                  [
                    [b.x_min, b.y_min],
                    [b.x_max, b.y_min],
                    [b.x_max, b.y_max],
                    [b.x_min, b.y_max],
                    [b.x_min, b.y_min],
                  ],
                  { height: b.height, name: b.name || 'Training building' }
                )
              )
            )
          );
        }
      }

      // Sync start marker cleanly with backend start_location without clobbering optimistic clicks
      const awaitingStart = state.session_started === false;
      if (awaitingStart) {
        const sl = state.start_location;
        const backendKey =
          state.start_location_selected && sl && Number.isFinite(Number(sl.x)) && Number.isFinite(Number(sl.y))
            ? `${Number(sl.x).toFixed(2)},${Number(sl.y).toFixed(2)}`
            : 'none';
        if (backendKey !== this._lastBackendStartKey) {
          this._lastBackendStartKey = backendKey;
          if (backendKey !== 'none') {
            this.setStartMarker({ x: Number(sl.x), y: Number(sl.y) });
          } else {
            this.setStartMarker(null);
          }
        }
      } else if (prevStarted === false && nowStarted === true) {
        this._lastBackendStartKey = '';
      }

      this._refreshStartPin();
      this._refreshOverlaySources();

      // Hide drone extrusion while awaiting start with no start location chosen
      const hideDrone = awaitingStart && !state.start_location_selected;
      const droneSrc = this.map.getSource('aeris-drone');
      if (droneSrc) {
        if (hideDrone || !l) {
          droneSrc.setData(collection([]));
        } else {
          droneSrc.setData(collection(this.droneGeometry(l)));
        }
      }

      this._updateLiveMarker(l, hideDrone || !l);
      const recent = this.map.getSource('aeris-recent-trail');
      if (recent) {
        const points = this.recentTrail && !awaitingStart
          ? (state.history?.telemetry || []).slice(-120).map(t => this.toGeographic(t.p_reference.x, t.p_reference.y))
          : [];
        recent.setData(collection(points.length > 1 ? [feature({ type: 'LineString', coordinates: points })] : []));
      }

      // Follow live UAV during flight (do not fight map panning / focusLocation while picking start)
      if (!awaitingStart && l && l.p_reference && this.follow) {
        const pos = this.toGeographic(l.p_reference.x, l.p_reference.y);
        this.map.jumpTo({ center: pos });
      }

      this._updateCoordinateReadout();
    }

    _updateLiveMarker(latest, hidden) {
      const p = latest?.p_reference;
      hidden = hidden || !p;
      const show = !hidden && p && this.viewMode === '2d';
      if (!this.droneMarker && show && this.lib) {
        const element = document.createElement('div');
        element.className = 'minimap-drone';
        element.innerHTML = '<svg width="26" height="30" viewBox="0 0 26 30" aria-hidden="true"><path d="M13 2 L24 27 L13 21 L2 27 Z" fill="currentColor" stroke="white" stroke-width="2" stroke-linejoin="round"/></svg>';
        element.setAttribute('role', 'img');
        this.droneMarker = new this.lib.Marker({ element, rotationAlignment: 'map', anchor: 'center' });
      }
      if (this.droneMarker) {
        if (show) {
          const position = this.toGeographic(p.x, p.y);
          const yaw = Number(latest.attitude?.yaw_deg || 0);
          // Simulation yaw is counter-clockwise from east; map bearings are
          // clockwise from north. This conversion keeps the arrow physically aligned.
          const heading = ((90 - yaw) % 360 + 360) % 360;
          this.droneMarker.setLngLat(position).setRotation(heading);
          if (!this._markerShown) this.droneMarker.addTo(this.map);
          this._markerShown = true;
          const element = this.droneMarker.getElement();
          element.dataset.lon = position[0];
          element.dataset.lat = position[1];
          element.dataset.heading = heading;
          element.setAttribute('aria-label', `Simulated drone: ${formatLatLon(position[1], position[0])}, heading ${heading.toFixed(0)} degrees`);
        } else if (this._markerShown) {
          this.droneMarker.remove();
          this._markerShown = false;
        }
      }
      const speed = latest?.velocity
        ? Math.hypot(latest.velocity.x, latest.velocity.y, latest.velocity.z) : null;
      const update = (id, value) => { const element = document.getElementById(id); if (element) element.textContent = value; };
      update('minimap-altitude', hidden ? '—' : `${Number(p.z).toFixed(1)} m`);
      update('minimap-speed', hidden || speed === null ? '—' : `${speed.toFixed(1)} m/s`);
      update('minimap-heading', hidden ? '—' : `${(((90 - Number(latest.attitude?.yaw_deg || 0)) % 360 + 360) % 360).toFixed(0)}°`);
    }

    droneGeometry(latest) {
      const p = latest.p_reference;
      const yaw = ((latest.attitude?.yaw_deg || 0) * Math.PI) / 180;
      const scale = 3.4;
      const coordinate = (x, y) =>
        this.toGeographic(
          p.x + scale * (x * Math.cos(yaw) - y * Math.sin(yaw)),
          p.y + scale * (x * Math.sin(yaw) + y * Math.cos(yaw))
        );
      const poly = (points) =>
        feature(
          { type: 'Polygon', coordinates: [points.map((pt) => coordinate(pt[0], pt[1]))] },
          { base: Math.max(0, p.z), top: Math.max(0, p.z) + 1.5 }
        );
      const shapes = [poly([[-1, -0.25], [1, -0.25], [1, 0.25], [-1, 0.25], [-1, -0.25]])];
      for (const [x, y] of [[0.8, 0.8], [0.8, -0.8], [-0.8, -0.8], [-0.8, 0.8]]) {
        shapes.push(
          poly(
            Array.from({ length: 17 }, (_, i) => [
              x + 0.55 * Math.cos((i * Math.PI) / 8),
              y + 0.55 * Math.sin((i * Math.PI) / 8),
            ])
          )
        );
      }
      return shapes;
    }
  }

  GeographicMap3D.ORIGIN = ORIGIN;
  GeographicMap3D.METERS_PER_DEGREE = METERS_PER_DEGREE;
  window.GeographicMap3D = GeographicMap3D;
})();
