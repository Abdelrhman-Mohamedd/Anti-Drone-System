/* Offline 3D geographic twin of Port Said.
 * Shares exact origin, ENU projection, building footprints, and overlay defaults with viewport3d.js and anti_drone/geography.py.
 */
(function () {
  'use strict';

  const ORIGIN = [32.302, 31.265]; // [lon, lat] matching anti_drone/geography.py
  const METERS_PER_DEGREE = 111319.490793;

  const collection = (features) => ({ type: 'FeatureCollection', features });
  const feature = (geometry, properties = {}) => ({ type: 'Feature', geometry, properties });

  class GeographicMap3D {
    constructor() {
      this.map = null;
      this.ready = false;
      this.loading = false;
      this.state = null;
      this.world = null;
      this.lastUpdate = 0;
      this.origin = [...ORIGIN];
      this.follow = true;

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
        const [lib, response] = await Promise.all([
          import('/vendor/maplibre-gl.mjs'),
          fetch('/assets/port-said-world.json'),
        ]);
        if (!response.ok) throw Error('World data unavailable');
        this.world = await response.json();
        if (Array.isArray(this.world.origin) && this.world.origin.length >= 2) {
          this.origin = [Number(this.world.origin[0]), Number(this.world.origin[1])];
        }

        this.map = new lib.Map({
          container: 'geographic-map3d',
          style: {
            version: 8,
            sources: {},
            layers: [{ id: 'ground', type: 'background', paint: { 'background-color': '#e9ece2' } }],
            light: { anchor: 'viewport', color: '#fff8e7', intensity: 0.48, position: [1.5, 195, 42] },
          },
          center: this.origin,
          zoom: 16.2,
          pitch: 52,
          bearing: -24,
          maxZoom: 20,
          minZoom: 14,
          attributionControl: false,
          canvasContextAttributes: { antialias: true },
        });

        this.map.addControl(new lib.NavigationControl({ visualizePitch: true, showCompass: false }), 'top-right');
        this.map.addControl(new lib.ScaleControl({ unit: 'metric', maxWidth: 75 }), 'bottom-left');

        this.map.on('load', () => {
          this.addWorld();
          this.ready = true;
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

        this.map.on('error', () => {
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
          const hits = this.map.queryRenderedFeatures(e.point, { layers: ['city', 'training'] });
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

    addSource(name, features) {
      this.map.addSource(name, { type: 'geojson', data: collection(features) });
    }

    addWorld() {
      const map = this.map;
      const w = this.world;

      this.addSource('parks', (w.landuse || []).map((p) => this.polygon(p.polygon)));
      map.addLayer({ id: 'parks', type: 'fill', source: 'parks', paint: { 'fill-color': '#d4e2c9', 'fill-opacity': 0.82 } });

      this.addSource('water', (w.water || []).map((p) => this.polygon(p.polygon)));
      map.addLayer({ id: 'water', type: 'fill', source: 'water', paint: { 'fill-color': '#a8cfd1' } });

      this.addSource(
        'roads',
        (w.roads || []).map((r) =>
          feature(
            { type: 'LineString', coordinates: r.points.map((p) => this.toGeographic(p[0], p[1])) },
            { width: r.width || 6 }
          )
        )
      );
      map.addLayer({
        id: 'roads-edge',
        type: 'line',
        source: 'roads',
        paint: { 'line-color': '#cecdbe', 'line-width': ['interpolate', ['linear'], ['zoom'], 14, 1, 18, 16] },
      });
      map.addLayer({
        id: 'roads',
        type: 'line',
        source: 'roads',
        paint: { 'line-color': '#faf9ee', 'line-width': ['interpolate', ['linear'], ['zoom'], 14, 0.5, 18, 12] },
      });

      this.addSource(
        'city',
        (w.buildings || []).map((b) =>
          this.polygon(b.polygon, {
            height: b.height,
            name: b.name || 'Building',
            color: b.height_source === 'training' ? '#b2bfad' : '#caccc0',
          })
        )
      );
      map.addLayer({
        id: 'city',
        type: 'fill-extrusion',
        source: 'city',
        paint: {
          'fill-extrusion-color': ['get', 'color'],
          'fill-extrusion-height': ['get', 'height'],
          'fill-extrusion-opacity': 1,
          'fill-extrusion-vertical-gradient': true,
        },
      });

      this.addSource('training', []);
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
      for (const name of ['site', 'route', 'trail', 'drone', 'reported', 'start-pin']) {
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
      if (typeof this.map.flyTo === 'function') {
        this.map.flyTo({ center, zoom: targetZoom, duration: 650, essential: true });
      } else {
        this.map.jumpTo({ center, zoom: targetZoom });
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
          siteSrc.setData(
            collection([
              this.polygon([
                [-half, -half],
                [half, -half],
                [half, half],
                [-half, half],
                [-half, -half],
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
          label.textContent = `${this.startMarker.lat.toFixed(5)}° N · ${this.startMarker.lon.toFixed(5)}° E`;
        } else if (state.start_location_selected && state.start_location) {
          const pos = this.toGeographic(state.start_location.x, state.start_location.y);
          label.textContent = `${pos[1].toFixed(5)}° N · ${pos[0].toFixed(5)}° E`;
        } else {
          label.textContent = 'Click map to set launch point';
        }
        return;
      }

      const p = state?.latest?.p_reference;
      if (p) {
        const pos = this.toGeographic(p.x, p.y);
        label.textContent = `${pos[1].toFixed(5)}° N · ${pos[0].toFixed(5)}° E`;
      } else if (this.startMarker) {
        label.textContent = `${this.startMarker.lat.toFixed(5)}° N · ${this.startMarker.lon.toFixed(5)}° E`;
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

      // Follow live UAV during flight (do not fight map panning / focusLocation while picking start)
      if (!awaitingStart && l && l.p_reference && this.follow) {
        const pos = this.toGeographic(l.p_reference.x, l.p_reference.y);
        this.map.jumpTo({ center: pos });
      }

      this._updateCoordinateReadout();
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
