// Federwiege: Anschwingen per Totmann-Taste.
//
// Solange die Taste gehalten wird, schickt die Karte alle 300 ms ein
// Lebenszeichen an die Wiege (MQTT, wiege/pump/set). Die Wiege pumpt nur,
// solange diese Zeichen ankommen, und hoert spaetestens 1 s nach dem letzten
// auf. Die Karte selbst kann die Wiege also nie "an" lassen: loslassen,
// wegwischen, App in den Hintergrund, Bildschirm aus, Verbindung weg — in
// jedem Fall kommt nichts mehr an, und die Wiege stoppt.
//
// Installation: Datei nach /config/www/ kopieren, als Dashboard-Ressource
// (JavaScript-Modul) /local/federwiege-anschwingen-card.js eintragen.
// Karte:  type: custom:federwiege-anschwingen-card

const DEFAULTS = {
  status_entity: "sensor.federwiege_anschwingen",
  hub_entity: "sensor.ist_amplitude",
  topic: "wiege/pump/set",
  interval_ms: 300,
  // Eigene Obergrenze der Karte, knapp ueber der der Firmware (60 s).
  max_hold_ms: 65000,
};

class FederwiegeAnschwingenCard extends HTMLElement {
  setConfig(config) {
    // HA ruft setConfig auch auf einer bestehenden Karte erneut auf (Editor,
    // Neuladen der Konfiguration). Ein laufendes Senden muss dann enden, sonst
    // liefe sein Intervall verwaist weiter.
    if (this._active) this._stop();
    this._config = { ...DEFAULTS, ...(config || {}) };
    this._active = false;
    if (!this.shadowRoot) this._build();
    if (this.isConnected) this._attach();   // falls HA erst einhaengt, dann konfiguriert
  }

  set hass(hass) {
    this._hass = hass;
    // Verbindung zu HA weg: aufhoeren. Sonst puffert die Bibliothek die Aufrufe
    // und schickt sie nach dem Wiederverbinden auf einen Schlag nach —
    // womoeglich laengst nach dem Loslassen.
    if (hass && hass.connected === false) this._stop();
    this._render();
  }

  // Sieht aus und verhaelt sich im Raster wie eine normale Kachel (tile):
  // halbe Breite, eine Zeile, Symbol links, Name und Zustand daneben. Die ganze
  // Kachel ist die Taste.
  getCardSize() { return 1; }
  getGridOptions() { return { columns: 6, rows: 1, min_columns: 6, min_rows: 1 }; }

  _build() {
    const root = this.attachShadow({ mode: "open" });
    root.innerHTML = `
      <style>
        :host { --tile-color: var(--primary-color); }
        ha-card { height: 100%; overflow: hidden; }
        button {
          all: unset; box-sizing: border-box; width: 100%; height: 100%; min-height: 56px;
          display: flex; align-items: center; gap: 10px; padding: 10px; cursor: pointer;
          touch-action: none; user-select: none; -webkit-user-select: none; -webkit-touch-callout: none;
          -webkit-tap-highlight-color: transparent;
        }
        button:focus-visible { outline: 2px solid var(--tile-color); outline-offset: -2px; border-radius: var(--ha-card-border-radius, 12px); }
        .icon {
          flex: none; width: 36px; height: 36px; border-radius: 50%;
          display: flex; align-items: center; justify-content: center;
          color: var(--tile-color); position: relative;
        }
        .icon::before {
          content: ""; position: absolute; inset: 0; border-radius: 50%;
          background: var(--tile-color); opacity: .2; transition: opacity 120ms;
        }
        .icon ha-icon { position: relative; --mdc-icon-size: 24px; }
        button.active .icon { color: var(--text-primary-color, #fff); }
        button.active .icon::before { opacity: 1; }
        .info { min-width: 0; display: flex; flex-direction: column; }
        .name { font-size: 14px; font-weight: 500; line-height: 20px; color: var(--primary-text-color);
                white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
        .state { font-size: 12px; line-height: 16px; color: var(--primary-text-color); opacity: .7;
                 white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
      </style>
      <ha-card>
        <button id="btn" type="button" title="Halten: die Wiege pumpt nur, solange du hältst (nur in der Schlafwache). Ab 3 cm übernimmt der Regler.">
          <span class="icon"><ha-icon icon="mdi:hand-wave"></ha-icon></span>
          <span class="info">
            <span class="name">Anschwingen</span>
            <span class="state" id="st">–</span>
          </span>
        </button>
      </ha-card>`;
    const btn = root.getElementById("btn");
    const start = (e) => { if (e) e.preventDefault(); this._start(); };
    const stop = () => this._stop();
    btn.addEventListener("pointerdown", (e) => {
      if (e.pointerType === "mouse" && e.button !== 0) return;
      try { btn.setPointerCapture(e.pointerId); } catch (_) {}
      start(e);
    });
    ["pointerup", "pointercancel", "lostpointercapture", "blur"].forEach((ev) => btn.addEventListener(ev, stop));
    btn.addEventListener("contextmenu", (e) => e.preventDefault());
    btn.addEventListener("keydown", (e) => {
      if ((e.key === " " || e.key === "Enter") && !e.repeat) start(e);
    });
    btn.addEventListener("keyup", (e) => { if (e.key === " " || e.key === "Enter") stop(); });
    this._onHide = () => { if (document.visibilityState !== "visible") this._stop(); };
    this._onBlur = () => this._stop();
  }

  // Rueckfallebene: jedes Loslassen irgendwo im Fenster beendet das Senden,
  // auch wenn die Maus neben der Taste losgelassen wird und das Festhalten
  // des Zeigers (setPointerCapture) nicht geklappt hat.
  static get _STOP_EVENTS() { return ["pointerup", "pointercancel", "mouseup", "touchend", "blur", "pagehide"]; }

  _attach() {
    if (this._listening || !this._onBlur) return;   // vor setConfig: noch nichts aufgebaut
    this._listening = true;
    document.addEventListener("visibilitychange", this._onHide);
    FederwiegeAnschwingenCard._STOP_EVENTS.forEach((ev) => window.addEventListener(ev, this._onBlur));
  }

  _detach() {
    if (!this._listening) return;
    this._listening = false;
    document.removeEventListener("visibilitychange", this._onHide);
    FederwiegeAnschwingenCard._STOP_EVENTS.forEach((ev) => window.removeEventListener(ev, this._onBlur));
  }

  connectedCallback() { this._attach(); }

  disconnectedCallback() {
    this._stop();
    this._detach();
  }

  _send() {
    if (!this._hass || this._hass.connected === false) { this._stop(); return; }
    // Fehler (keine Verbindung) bewusst schlucken: dann kommt eben kein
    // Lebenszeichen an, und die Wiege stoppt von selbst.
    Promise.resolve(this._hass.callService("mqtt", "publish", {
      topic: this._config.topic, payload: "1", retain: false,
    })).catch(() => {});
  }

  _start() {
    if (this._active) return;
    this._active = true;
    this._send();
    this._timer = setInterval(() => this._send(), this._config.interval_ms);
    this._limit = setTimeout(() => this._stop(), this._config.max_hold_ms);
    this._render();
  }

  _stop() {
    if (!this._active) return;
    this._active = false;
    clearInterval(this._timer);
    clearTimeout(this._limit);
    this._timer = this._limit = null;
    this._render();
  }

  _render() {
    if (!this.shadowRoot || !this._config) return;
    const r = this.shadowRoot;
    const st = this._hass && this._hass.states[this._config.status_entity];
    const hub = this._hass && this._hass.states[this._config.hub_entity];
    const h = hub ? parseFloat(hub.state) : NaN;
    const state = st ? st.state : "nicht verfügbar";
    const hubText = isNaN(h) ? "" : " · " + h.toFixed(1).replace(".", ",") + " cm";
    r.getElementById("st").textContent = (this._active && state === "bereit" ? "halten …" : state) + hubText;
    r.getElementById("btn").classList.toggle("active", this._active);
  }
}
customElements.define("federwiege-anschwingen-card", FederwiegeAnschwingenCard);
window.customCards = window.customCards || [];
window.customCards.push({
  type: "federwiege-anschwingen-card",
  name: "Federwiege Anschwingen",
  description: "Totmann-Taste: pumpt die Wiege aus dem Stillstand an, solange sie gehalten wird.",
});
