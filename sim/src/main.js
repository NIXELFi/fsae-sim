// Game bootstrap and main loop.

import { SDM26, CAD_EYE_AHEAD_OF_CG_M } from "./vehicle/params.js";
import { TIRE_INFO } from "./vehicle/tire.js";
import { ControlsPanel } from "./game/controlsPanel.js";
import { loadSite, coursePlacement } from "./render/sitemesh.js";
import { loadCarModel, loadWheelModel, loadBodyModel, loadSteeringWheelModel, loadDashModel, setCadExperiment } from "./render/glbcar.js";
// EXPERIMENT (exp/hd-cockpit): ?cadcar=car_hd0.glb / ?cadsw=... pick another
// file out of data/ for A/B'ing a full-resolution CAD car.
const cadUrl = (key, dflt) => {
  const v = new URLSearchParams(location.search).get(key);
  return v && /^[\w.-]+\.glb$/.test(v) ? `./data/${v}` : dflt;
};
const EXPQ = new URLSearchParams(location.search);
// Per-vertex materials are always read (harmless unless the renderer's HD
// look uses them). ?cadidx=1 reads a ?cadcar= override indexed.
setCadExperiment({ materials: true });
/** A query override of an HD-look switch: "1" forces on, "0" off, else `dflt`. */
const lookFlag = (key, dflt) => (EXPQ.get(key) === "1" ? 1 : EXPQ.get(key) === "0" ? 0 : dflt);
import { AudioPanel } from "./game/audioPanel.js";
import { Powertrain, loadTorqueCurve } from "./vehicle/powertrain.js";
import { BicycleModel } from "./vehicle/bicycle.js";
import { loadTrack, TRACKS, trackSpec, isTrackId, generatedTrack, skidpad, accel } from "./track/track.js";
import { generatedTrackId, parseGeneratedId, randomSeed, normaliseSeed, describeGenerated, EVENTS as GEN_EVENTS } from "./track/generate.js";
import { loadVenue, siteVenue } from "./track/venue.js";
import { Renderer } from "./render/renderer.js";
import { GpuHold } from "./render/gpuHold.js";
import { PRESET_ORDER,loadGraphicsChoice, saveGraphicsChoice, probeGpuName, resolvePreset } from "./render/quality.js";
import { Input } from "./game/input.js";
import { Hud } from "./game/hud.js";
import { EngineAudio } from "./game/audio.js";
import { Timing, fmt, sectorVerdict, penalisedSector, conePenaltyFor, FSAE_OFF_COURSE_PENALTY_S } from "./game/timing.js";
import { planReplayLaunch, buildSectorSync, ghostClockAt, sectorLaunchOptions } from "./game/sectorSync.js";
import { keyLabel, buttonLabel, buttonSlot, ACTIONS, ACTION_GROUPS, SETUP_ITEM_ACTIONS } from "./game/controlBindings.js";
import { loadEtc, saveEtc } from "./vehicle/etcMap.js";
import { EtcEditor } from "./game/etcEditor.js";
import { isDesktop, installDesktopBehaviour, rigNative, launchOptions, onLaunchOptions, onWindowClose, closeAppWindow, toggleFullscreen, restoreFullscreen, appVersion, readSetupFile, saveSetupFile, onFileDrop } from "./game/desktop.js";
import { ForceFeedback } from "./game/forceFeedback.js";
import { NativeCar } from "./vehicle/nativeCar.js";
import { renderSpecSheet, renderQuickSetup, syncEditors } from "./game/specSheet.js";
import { PARAM_DEFAULTS, readParam, writeParam } from "./vehicle/paramMeta.js";
import { serializeSetup, parseSetup, applySetup, setupFilename, diffSetup, modelChanges, timeCounts, carSnapshot, lapSetup, SETUP_PATHS, SETUP_DEFAULTS, SETUP_EXT, SETUP_MIME } from "./vehicle/setupFile.js";
import { SetupAdjuster, ADJUSTABLE_PATHS, formatSetupValue } from "./vehicle/setupAdjust.js";
import { applySlot, nextSlot, markEdited, saveSlot, loadSlots } from "./game/setupSlots.js";
import { renderSetupCard, syncSetupCard } from "./game/setupCard.js";
import { drawCourseIcon } from "./game/coursePlan.js";
import { Recorder, datumFor } from "./game/recorder.js";

/** Below this many samples the driver never really started, so a dropped
 *  run is not worth mentioning -- they pressed restart on the line. */
const SAMPLE_HZ_FLOOR = 100;
/** Car appearance, per machine: "cad" (the default) or "classic". */
function storedVisualCar() {
  try { return localStorage.getItem("fsae.visualCar") === "classic" ? "classic" : "cad"; } catch { return "cad"; }
}
// Rows between mid-lap checkpoints of a run to disk: ~10 s at 100 Hz.
const CHECKPOINT_ROWS = 1000;

/** How often the car's dash panel is repainted. 30 Hz: a real dash updates
 *  about this fast and nobody can read one that changes quicker. */
const DASH_REFRESH_MS = 1000 / 30;
/**
 * How far ahead of the native snapshot the car is DRAWN, seconds, on top of
 * the snapshot's measured age: about one frame, which is when the frame
 * being built now actually reaches the screen. See `drawnPose`.
 */
const DRAW_LEAD_S = 0.007;
/** ...and the most the drawn pose is ever extrapolated by. Past this the
 *  snapshot is simply stale (an IPC stall) and guessing further would only
 *  overshoot. */
const DRAW_AGE_MAX_S = 0.020;

/**
 * Seconds between the autocross finish line and the end-of-run card.
 *
 * The car is still doing 60 km/h when the clock stops. Long enough to brake
 * and read the time off the dash, short enough that nobody is waiting.
 */
const FINISH_ROLLOUT_S = 2.0;
import { DeltaTimer, referenceFromRun, referenceLapOf } from "./game/delta.js";
import { newRunId, saveRun, checkpointRun, runsDirectory, listRuns, loadRun, parseTelemetry } from "./game/runStore.js";
import { Replay } from "./game/replay.js";
import { ReplayPanel, ghostGap } from "./game/replayPanel.js";
import { openExportDialog, exportReplayVideo } from "./game/videoExport.js";

// Chassis footprint used for cone strikes, and the wheel hub positions, both
// derived from the LIVE geometry. Hardcoding them meant stretching the
// wheelbase moved the physics but not the car you see or the box that knocks
// cones over.
import { bodyBoxFor, hubsFor } from "./render/carmesh.js";
import { clutchLever } from "./vehicle/clutchLever.js";

/** Geometry that changes the drawn car; a change here forces a mesh rebuild. */
const GEOMETRY_PATHS = ["wheelbaseM", "weightDistFront", "trackFrontM", "trackRearM"];

/**
 * Stamped into every recorded run. A lap time only means something next to the
 * build it was set on -- the differential, the torque curve and the steering
 * rack have all moved under the same courses -- so the log says which one.
 *
 * Which is worth nothing if it says the wrong one, and it did: this was a
 * hardcoded "1.0.0" while the app shipped 0.2.0 and then 0.3.0, so every run
 * ever recorded claims a version that has never existed. Now it asks the
 * shell what it actually is at boot, and the literal below is only the
 * browser fallback -- checked against package.json and tauri.conf.json by
 * `tools/validate.js`, so it cannot drift again either.
 */
export let SIM_VERSION = "1.0.0";

/** Ask the shell what build this is; browsers keep the fallback. */
async function resolveSimVersion() {
  const v = await appVersion();
  if (typeof v === "string" && v) SIM_VERSION = v;
}

// `rigid` means the camera is bolted to the chassis, so the cockpit stays
// still relative to the driver's head and the world rolls instead. Chase is
// deliberately not rigid.
// What an imported wheel is scaled to match.
const GEO_FOR_WHEEL = { tireRadius: SDM26.tireRadiusM, rimRadius: 0.127 };
// What an imported body is placed against. The axle stations come from the
// vehicle parameters; bodywork alone cannot say where they are.
const GEO_FOR_BODY = {
  frontAxle: 0.788, rearAxle: -0.742, tireRadius: SDM26.tireRadiusM,
};

// Vertical field of view, degrees.
//
// These used to be enormous -- the cockpit sat at 78 deg vertical, which on a
// 21:9 screen is about 125 deg horizontal. Everything looked far away and the
// edges of the frame were visibly stretched, which is the single biggest
// reason the picture read as a game rather than a car.
//
// The geometrically honest number is the one that makes the image subtend the
// same angle as the real scene: vFov = 2 * atan(screen_height / 2 / distance).
// A 29 in ultrawide (284 mm tall) at 65 cm is 25 deg; a 34 in at 70 cm is
// 28 deg. Nobody drives a single screen that tight -- with no head tracking
// you lose the peripheral view you need to place a cone -- so the cockpit is
// set at 50, roughly where Assetto Corsa's default sits, and the eye-height
// and FOV are both adjustable. Set it to the formula above for a true 1:1.
const CAMERAS = [
  // `live` means the eye point is read from the parameters every frame rather
  // than captured here, so the eye-height slider actually moves the camera.
  // A shade of down-pitch: a driver sits low and looks at the road, and the
  // horizon on real onboards sits above centre frame, not on it.
  // The in-car views never roll with the body and the head never moves side
  // to side (2026-09-23, from driving it: roll tilting the world and the head
  // sliding with lateral g read as the camera wobbling, not the car). That is
  // not an option -- the lean and eye-lead code is gone. Pitch and the
  // fore-aft head slide under braking stay.
  { name: "Cockpit", live: true, pitch: -0.04, fov: 50, rigid: true },
  // Above the nose skin, not in it: the CAD body's centreline top is 0.59 m
  // at 1.10 m ahead of the CG and still 0.55 at 1.35, so the old 1.35 / 0.46
  // put the camera ~0.1 m inside the bodywork (a black frame). From here the
  // nose tip sits at the bottom edge and nothing is inside the 0.12 m near
  // plane; the classic car is lower still.
  { name: "Nose", ahead: 1.1, height: 0.72, pitch: -0.05, fov: 55, rigid: true },
  // Closer, lower and narrower than it was: at 58 deg from 4.6 m the car was
  // a toy in the middle of the frame. This fills it the way a broadcast
  // chase does and still keeps the next two gates in view.
  { name: "Chase", ahead: -4.2, height: 1.35, pitch: -0.10, fov: 42, rigid: false },
  // Circles the car rather than following it. The only view that shows the car
  // from anywhere but directly behind, which is what you need to judge the
  // bodywork -- or to check that an imported CAD model is the right shape and
  // the right way round.
  { name: "Walkaround", orbit: true, radius: 3.6, height: 1.05, focusHeight: 0.42,
    fov: 45, rigid: false },
];
const WALKAROUND = CAMERAS[3];

class Game {
  constructor(dom) {
    this.dom = dom;
    // Graphics preset: resolved before the context exists, because MSAA is
    // fixed when it is made. "Auto" goes by the GPU's name; see quality.js.
    this.gpuName = probeGpuName();
    this.graphicsChoice = loadGraphicsChoice();
    this.renderer = new Renderer(dom.gl, resolvePreset(this.graphicsChoice, this.gpuName));
    this.syncCarLook();
    // Pads the GPU frame out so a laptop card holds its clocks; see gpuHold.js.
    // Desktop only by default: in a browser tab the page shares the GPU with
    // everything else and should not be the one keeping it awake.
    this.gpuHold = new GpuHold(this.renderer.gl);
    this.gpuHold.enabled = this.gpuHold.supported && loadGpuHold();
    this.hud = new Hud(dom.hud);
    this.input = new Input();
    this.audio = new EngineAudio();

    // The rig. In the desktop shell the vehicle model, the wheel and the
    // force feedback run natively at 1 kHz; `rigState` is what it reports.
    // In a browser the JS model runs here and the mixer below only feeds
    // the live display in the settings panel.
    this.ffb = new ForceFeedback();
    this.rigState = { running: false, ffbSupported: false, wheelPresent: false, wheelName: "", wheelError: "" };
    this.useNative = false;
    this.rigReady = rigNative.available()
      ? rigNative.start().then((st) => {
          this.rigState = st;
          this.useNative = !!st.running;
          this.controlsPanel?.render();
        })
      : Promise.resolve();

    // Walkaround camera state. Free rather than a fixed orbit: looking at a
    // car means choosing the angle, and the interesting ones -- low at a
    // wheel, down on the floor, level with a wing -- are not on any one circle.
    this.orbitAngle = Math.PI * 0.75;
    this.orbitRadius = 3.6;
    this.orbitHeight = 1.05;
    this.orbitFocus = 0.42;
    this.orbitAuto = true;
    /** What the launch screen covers, as fractions of the window. */
    this.menuInset = { left: 0, right: 0, bottom: 0 };
    this.menuShift = null;
    this.wireWalkaround(dom);

    // Controls settings. Mounted here rather than in the boot sequence so the
    // panel and the Input instance share a lifetime -- the panel reads live
    // axis values straight off it, which is the only reliable way to find out
    // which axis a wheel's brake pedal is actually on.
    const controlsRoot = document.getElementById("controls");
    if (controlsRoot) {
      this.controlsPanel = new ControlsPanel(controlsRoot, this.input, () => {
        this.car.steeringServo = this.input.steeringServo();
        this.syncFfb();
        updateSession();
        renderCheatsheet();
      }, this);
      // Re-render when plugging a device in changes the detected profile.
      this.input.onProfileChange = () => {
        this.controlsPanel.render(); this.syncFfb(); updateSession(); renderCheatsheet();
      };
    }

    const audioRoot = document.getElementById("audioLevels");
    if (audioRoot) this.audioPanel = new AudioPanel(audioRoot, this.audio);

    this.powertrain = null;
    this.car = null;
    this.track = null;
    this.timing = null;

    // Pedal map. Persisted, so a driver's map survives a reload.
    this.etc = loadEtc();
    this.pedal = 0;         // raw accelerator position
    this.plate = 0;         // throttle plate after the ETC map
    this.brakeApplied = 0;  // brake after ABS intervention
    this.etcEditor = new EtcEditor(dom.etcOverlay, {
      getMap: () => this.etc,
      onChange: (map) => { saveEtc(map); dom.etcSummary.innerHTML = etcSummary(map); this.syncFfb(); updateSession(); },
      getLive: () => ({ pedal: this.pedal, plate: this.plate }),
      // Escape closes the editor AND reaches the input layer as a pause
      // edge on the same frame; swallow that one so Done and Escape agree.
      onClose: () => { this.setPaused(false); this.swallowPauseEdge = true; },
    });

    // Live setup adjustment from the d-pad. Writes into the same params object
    // the physics holds, so changes land on the next substep.
    this.setup = new SetupAdjuster(SDM26);
    /** Is the staging setup card on screen? See `syncStagingCard`. */
    this.stagingUp = false;
    /** Does this run's time count? See `refreshTimeCounts`. */
    this.runCounts = timeCounts();
    /** Was any lap of this run driven on a modified car? See `refreshTimeCounts`. */
    this.runTainted = false;
    this.clock = 0;

    this.paused = false;
    /**
     * The end-of-run card is up (autocross only -- see `onRunFinished`).
     *
     * Separate from `paused` because the two look different and offer
     * different things: pause is "I stepped away", finish is "that was the
     * run, here is what it scored". Both stop the car, so `paused` is set as
     * well and this only decides which card is on screen.
     */
    this.finished = false;
    /** Game clock at which the finish card appears; null when not rolling out. */
    this.finishAt = null;
    /** The scored entry the card is reporting. */
    this.finishRun = null;
    /** The save started at the line; resolves to the run id the card can replay. */
    this.finishSave = null;
    this.finishRunId = null;
    /** The sector splits the finished lap was scored on, and the bests it
     *  was driven against. Both captured by the lap hook. */
    this.finishSectors = [];
    this.finishBestBefore = [];
    this.lapSectors = null;
    this.prevBestSectors = null;
    this.bestSectorsBefore = null;
    /** Why nothing was written, when nothing was. */
    this.notSavedNote = null;
    /** Which end-of-run card is on screen; see `showFinishMenu`. */
    this._finishToken = 0;
    // The last camera the driver used, remembered: the one setting that
    // reset on every launch, along with fullscreen.
    this.cameraIndex = loadCameraIndex();
    this.assists = { traction: false, abs: false, autoShift: false };
    this.ggTrail = [];
    this.camRoll = 0;
    this.camPitch = 0;
    /**
     * The chase camera's heading and its rate: a critically damped follower
     * on the car's heading, biased toward the velocity vector once moving.
     * So the car yaws inside the frame under oversteer, and the camera
     * swings round after it -- what a camera on a boom would do, and the
     * only way slip angle can be seen from behind.
     */
    this.chaseYaw = null;
    this.chaseYawRate = 0;
    /** A knock through the camera on a cone strike, decaying. */
    this.hitKick = 0;
    // The driver's head, relative to the chassis: the fore-and-aft slide under
    // braking and acceleration only. Nothing moves it side to side.
    this.headLong = 0;
    this.bumpPhase = 0;
    this.spinFront = 0;   // integrated wheel angle, for the visible rims
    this.spinRear = 0;
    this.lastConeSound = 0;

    // ---- run recording --------------------------------------------------
    // Every drive is logged unless the launcher asked for it not to be. The
    // recorder is created by `restart()`, so a run is exactly one drive from
    // the line to whatever ended it, and `recorderContext` is allocated once
    // and mutated in place -- it is written 100 times a second and a fresh
    // object per sample would be the only garbage this loop makes.
    this.recorder = null;
    // Live delta to a reference lap. Created with the course, because its
    // table is indexed by distance round that course.
    this.deltaTimer = null;
    /** Set when a launcher opened this window with `--replay`: closing the
     *  replay closes the window instead of returning to the launch screen. */
    this.launchedForReplay = false;
    this.recorder = null;
    this.replay = null;      // a Replay while watching a recorded run
    this.ghost = null;       // a second Replay drawn alongside it
    // Where a launcher pointed the replay (`enterReplay`'s `focus`), the
    // ghost lap it named, and the sector sync built from them. All null for
    // a replay opened without `--replay-lap` / `--ghost-lap` / `--sector`.
    this.replayFocus = null;
    this.ghostLapChoice = null;
    this.sectorSync = null;
    this.replayPanel = null;
    this.recording = true;
    this.driverName = "";
    /** The launcher's account id for the driver, when there was a launcher. */
    this.driverId = null;
    this.sessionLabel = "";
    /** Set when a launcher supplied this session's run settings, so the UI can
     *  say so rather than look like the rig's own settings changed. */
    this.launchedBy = null;
    this.lastSavedRun = null;
    this.saveError = null;
    /**
     * A run that ended without being filed, as a persistent red HUD chip.
     * The one-shot message could never carry it: a restart ends the run and
     * then resets the timing, which wiped the "NOT SAVED" toast on the very
     * frame it was said. Cleared when the next run leaves the line.
     */
    this.notSaved = null;
    this._ctx = { assists: this.assists, t: null, car: null };

    this.input.onPadChange = (connected, id) => {
      dom.padStatus.textContent = connected ? shortPadName(id) : /keyboard/i.test(dom.sControls?.textContent ?? "") ? "" : "Not detected";
      dom.padStatus.classList.toggle("ok", connected);
    };
  }

  /**
   * Mouse and wheel control for the walkaround camera.
   *
   * Bound to the canvas rather than the window so the HUD panels and the
   * settings sliders keep working normally, and only while that camera is
   * selected so a stray drag never moves a driving view.
   */
  wireWalkaround(dom) {
    const canvas = dom.gl.canvas ?? dom.gl;
    // The launch screen shows the walkaround behind its panels, so the drag
    // and wheel work there too.
    const active = () => CAMERAS[this.cameraIndex]?.orbit || !dom.menu.hidden;

    let dragging = false;
    let lastX = 0;
    let lastY = 0;

    canvas.addEventListener("pointerdown", (e) => {
      if (!active()) return;
      dragging = true;
      this.orbitAuto = false;   // taking hold stops the automatic turn
      lastX = e.clientX;
      lastY = e.clientY;
      canvas.setPointerCapture?.(e.pointerId);
    });
    canvas.addEventListener("pointerup", (e) => {
      dragging = false;
      canvas.releasePointerCapture?.(e.pointerId);
    });
    canvas.addEventListener("pointerleave", () => { dragging = false; });
    canvas.addEventListener("pointermove", (e) => {
      if (!dragging || !active()) return;
      this.orbitAngle -= (e.clientX - lastX) * 0.006;
      // Height, not pitch: the camera always looks at the car, so raising the
      // eye is what "look down at it" means here.
      this.orbitHeight = Math.min(3.5, Math.max(0.06,
        this.orbitHeight + (e.clientY - lastY) * 0.006));
      lastX = e.clientX;
      lastY = e.clientY;
    });

    canvas.addEventListener("wheel", (e) => {
      if (!active()) return;
      e.preventDefault();
      // Multiplicative, so it zooms at the same apparent rate close up and far
      // away. Floor at 1.2 m: closer than that and the near plane clips the car.
      this.orbitRadius = Math.min(14, Math.max(1.2,
        this.orbitRadius * Math.exp(e.deltaY * 0.0012)));
    }, { passive: false });

    canvas.addEventListener("dblclick", () => {
      if (!active()) return;
      this.orbitAuto = !this.orbitAuto;
      this.timing?.say(this.orbitAuto ? "WALKAROUND: AUTO" : "WALKAROUND: FREE", 1.2, "status");
    });
  }

  async load(trackId) {
    // Loading a course abandons whatever was being driven on the last one.
    this.endRun("track-changed");
    const spec = trackSpec(trackId) ?? TRACKS[0];
    this.trackId = spec.id;
    performance.mark("load:start");
    // The venue's data, the wheel, the dash and the livery download alongside
    // the car and the course, not one after another once the course is up.
    if (this.site === undefined) this.sitePromise ??= loadSite();
    if (this.cadSteer === undefined) this.cadSteerP ??= loadSteeringWheelModel(cadUrl("cadsw", "./data/steering-wheel.glb"));
    if (this.cadDash === undefined) this.cadDashP ??= loadDashModel("./data/dash.glb");
    if (this.livery === undefined) this.liveryP ??= fetch("./data/livery.png", { cache: "no-cache" }).then(async (res) => {
      // The desktop asset server answers a missing file with the index page,
      // so check it really is an image.
      if (res.ok && (res.headers.get("content-type") ?? "").startsWith("image/")) {
        return createImageBitmap(await res.blob(), { premultiplyAlpha: "none", colorSpaceConversion: "none" });
      }
      return null;
    }).catch((e) => { console.warn(`data/livery.png could not be read: ${e?.message ?? e}`); return null; });
    const [curve, track, cadCar, cadWheel, cadBody] = await Promise.all([
      loadTorqueCurve(),
      spec.kind === "venue" ? loadVenue(spec.url)
        : spec.kind === "site" ? (this.site !== undefined ? Promise.resolve(this.site) : (this.sitePromise ??= loadSite())).then((s) => {
          if (this.site === undefined) this.site = s?.error ? null : s;
          return siteVenue(this.site);
        })
        // A procedural course is built here and now from its seed; there is
        // no file. It takes tens of milliseconds for an autocross and up to
        // half a second for an endurance lap that was hard to close.
        : spec.kind === "generated" ? Promise.resolve().then(() => generatedTrack(spec.id))
        : spec.kind === "skidpad" ? Promise.resolve().then(() => skidpad())
        : spec.kind === "accel" ? Promise.resolve().then(() => accel())
        : loadTrack(spec.url),
      // Optional CAD bodywork. Absent is the normal case, not an error, so
      // this resolves to null rather than rejecting and taking the load with
      // it.
      this.cadCar !== undefined ? Promise.resolve(this.cadCar) : this.loadCadCar(),
      // A wheel on its own, which is a much easier thing to supply than a
      // whole car and is four of the biggest objects on screen.
      this.cadWheel !== undefined
        ? Promise.resolve(this.cadWheel)
        : loadWheelModel("./data/wheel.glb", GEO_FOR_WHEEL),
      // Bodywork on its own -- what a CFD assembly usually is, and what an STL
      // round trip leaves you with.
      this.cadBody !== undefined
        ? Promise.resolve(this.cadBody)
        : loadBodyModel("./data/body.glb", GEO_FOR_BODY,
                        { offsetM: this.bodyOffsetM ?? 0 }),
    ]);
    await this.rigReady;
    this.powertrain = new Powertrain(SDM26, curve);
    this.car = this.useNative
      ? new NativeCar(SDM26, this.powertrain)
      : new BicycleModel(SDM26, this.powertrain);
    // Natively the gearbox lives in the rig: shift requests, canShift and
    // the rest must go through the car's proxy, which also mirrors the
    // JS instance's state for the HUD and audio. Pointing `powertrain` at
    // the JS object here meant every gear change was written into a state
    // the next snapshot overwrote -- the car never shifted.
    if (this.useNative) this.powertrain = this.car.pt;
    this.track = track;
    if (this.useNative) {
      this.car.pushParams();
      this.car.pushBoundary(track);
      this.syncFfb();
    }
    this.timing = new Timing(track);
    this.timing.onCue = (kind) => this.audio.cue(kind);
    // A new course means a new reference: a time-at-distance table for the
    // autocross means nothing on the endurance loop.
    this.deltaTimer = new DeltaTimer(track.length);
    this.chasingRunId = null;
    performance.mark("load:assets");
    await this.attachSite(track, spec.id);
    performance.mark("load:site");
    if (this.useNative) this.car.pushSurface?.(track, track.surface);
    this.renderer.setTrack(track);
    performance.mark("load:track");

    // Remembered across track changes so the file is fetched once.
    this.cadCar = cadCar ?? null;
    this.syncCarLook();
    if (this.cadCar?.error) {
      this.cadStatus = `data/car.glb could not be read: ${this.cadCar.error}`;
      console.warn(this.cadStatus);
      this.cadCar = null;
    } else if (this.cadCar) {
      const st = this.cadCar.stats;
      this.cadStatus = st.problems.length
        ? `CAD model loaded with problems: ${st.problems.join("; ")}`
        : `CAD model: ${st.triangles.toLocaleString()} triangles, ` +
          `${st.materials} materials (${st.generator})`;
      console.info(this.cadStatus);
    } else {
      this.cadStatus = "No data/car.glb -- drawing the procedural body.";
    }
    // The team's own steering wheel, on whatever body is drawn. Fetched once.
    if (this.cadSteer === undefined) {
      this.cadSteer = await this.cadSteerP;
      if (this.cadSteer?.error) {
        console.warn(`data/steering-wheel.glb could not be read: ${this.cadSteer.error}`);
        this.cadSteer = null;
      } else if (this.cadSteer) {
        console.info(`CAD steering wheel: ${this.cadSteer.stats.triangles.toLocaleString()} triangles`);
      }
    }

    // And the real dash case (the AiM Strada), around the live screen.
    if (this.cadDash === undefined) {
      this.cadDash = await this.cadDashP;
      if (this.cadDash?.error) {
        console.warn(`data/dash.glb could not be read: ${this.cadDash.error}`);
        this.cadDash = null;
      } else if (this.cadDash) {
        console.info(`CAD dash: ${this.cadDash.stats.triangles.toLocaleString()} triangles`);
      }
    }
    // A livery for the CAD car's bodywork, if one is there: data/livery.png,
    // painted on the UV map the CAD pipeline lays out (tools/cad/README.md).
    // Transparent where the carbon should show. Optional, like the rest.
    if (this.livery === undefined) {
      this.livery = (await this.liveryP) ?? null;
      if (this.livery) console.info(`livery: ${this.livery.width} x ${this.livery.height}`);
    }
    this.renderer.useLivery(this.livery);
    // Whichever look the driver picked (Car tab -> Car appearance).
    performance.mark("load:parts");
    this.applyVisualCar();
    performance.mark("load:car");
    this.cadWheel = cadWheel ?? null;
    if (this.cadWheel?.error) {
      this.wheelStatus = `data/wheel.glb could not be read: ${this.cadWheel.error}`;
      console.warn(this.wheelStatus);
      this.cadWheel = null;
    } else if (this.cadWheel && !this.cadCar) {
      // A whole-car model already brings its own wheels; only use a separate
      // wheel when the body is procedural.
      this.renderer.useWheelModel(this.cadWheel);
      const w = this.cadWheel.stats;
      this.wheelStatus = `CAD wheel: ${w.triangles.toLocaleString()} triangles ` +
        `(${w.tyreTriangles.toLocaleString()} tyre + ${w.rimTriangles.toLocaleString()} rim)`;
      console.info(this.wheelStatus, w.notes);
    } else {
      this.wheelStatus = "";
    }

    this.cadBody = cadBody ?? null;
    if (this.cadBody?.error) {
      this.bodyStatus = `data/body.glb could not be read: ${this.cadBody.error}`;
      console.warn(this.bodyStatus);
      this.cadBody = null;
    } else if (this.cadBody && !this.cadCar) {
      // Trim on the measured wheel bays, set by eye against the model.
      //
      // The bay detection finds the narrowest station in each half of the car,
      // and on this body that lands ahead of the real axle at both ends -- by
      // 200 mm at the front and 100 mm at the rear. The bays are not symmetric
      // about the axle: bodywork is cut away further ahead of a wheel than
      // behind it, to clear the tyre as it steers and to let air out, so the
      // narrowest point sits forward of the hub. The bias differs front to
      // rear because only the front wheels steer.
      //
      // Kept as a named trim rather than folded into the detector: it is a
      // correction someone made by looking, and it should stay visible as one.
      const trim = this.wheelTrimM ?? { front: -0.200, rear: -0.100 };
      const axles = this.cadBody.axles && {
        front: this.cadBody.axles.front + trim.front,
        rear: this.cadBody.axles.rear + trim.rear,
      };
      this.renderer.useBodyModel(this.cadBody.body, axles, {
        front: SDM26.trackFrontM,
        rear: SDM26.trackRearM,
        tireRadius: SDM26.tireRadiusM,
      });
      const s = this.cadBody.stats;
      this.bodyStatus = `CAD body: ${s.triangles.toLocaleString()} triangles, ` +
        `${s.lengthM.toFixed(2)} m long` +
        (s.wheelbaseM
          ? `, wheel bays ${s.wheelbaseM.toFixed(3)} m apart ` +
            `(parameters say ${(SDM26.wheelbaseM).toFixed(3)})`
          : "");
      console.info(this.bodyStatus, s.notes);
      if (s.problems.length) console.warn("body model:", s.problems);
    } else {
      this.bodyStatus = "";
    }

    const cadNote = document.getElementById("cadNote");
    if (cadNote) {
      cadNote.textContent = [this.cadStatus, this.bodyStatus, this.wheelStatus]
        .filter(Boolean).join("  /  ");
    }

    this.restart();
    return { track, curve };
  }

  restart() {
    // Whatever was being driven is over; bank it before the car moves.
    this.endRun("restarted");
    this.hideFinishMenu();
    // The delta's reference rolls on lap completion whether or not anything
    // is being recorded, so its hook is installed here rather than with the
    // recorder's -- a driver with logging off still gets a delta.
    this.installLapHooks();
    const p = this.track.startPose();
    this.car.respawn(p.x, p.y, p.psi, 0);
    this.track.resetCones();
    // A restart is "try again": the reference the driver is chasing stays.
    this.timing.reset({ keepBest: true });
    // A fresh run gets a fresh verdict: put the car back to as-shipped and
    // the next run counts again, however many what-ifs came before it.
    this.runCounts = timeCounts();
    this.runTainted = false;
    this.refreshTimeCounts();
    // A restart is a new lap, not a new session: the reference the driver is
    // chasing survives, exactly as their best time does.
    this.deltaTimer?.reset();
    this.ggTrail.length = 0;
    this.clock = 0;
    this.started = true;
    this.beginRun();
  }

  /**
   * Route lap completions to everything that cares: the run recorder, and the
   * delta timer's reference lap.
   *
   * One listener, because `Timing.onLap` is a single slot and the recorder is
   * only sometimes there.
   */
  installLapHooks() {
    if (!this.timing) return;
    this.timing.onLap = (entry, sectors, sectorCones) => {
      // What this lap was driven on: the model (its board) and the setup
      // (shown beside the time). Stamped before the recorder files it.
      entry.vehicleModel = this.drivenModel();
      entry.setup = lapSetup(readParam);
      this.recorder?.recordLap(entry, sectors, sectorCones);
      // From the first completed lap on, the run is kept on disk as it is
      // driven: a crash now costs seconds, not the drive.
      this.checkpointRun(true);
      // The lap that just closed was scored on the verdict it was driven
      // under. The NEXT lap starts fresh: a car put back to legal counts from
      // here on (the latch in `refreshTimeCounts` is per lap).
      this.runCounts = timeCounts();
      this.lapModel = this.drivenModel();
      this.timing.countsForRecords = this.runCounts !== false;
      // Kept for the end-of-run card, and it has to be taken HERE: this hook
      // is the last moment the splits exist. `completeLap` clears them for
      // the next lap before it returns, so reading them back in
      // `onRunFinished` -- which runs after `Timing.update` has returned --
      // found an empty array every time.
      this.lapSectors = sectors.slice();
      this.lapSectorCones = (sectorCones ?? []).slice();
      // ...and the bests as they stood BEFORE this lap folded into them, so
      // a sector can be compared against something other than itself.
      this.prevBestSectors = this.bestSectorsBefore ?? [];
      this.bestSectorsBefore = this.timing.bestSectors.slice();
      // RAW, not the scored total: a cone is a penalty, not a slower lap, and
      // a driver chasing a reference is chasing the driving. And whether the
      // lap counted, because the delta does not read `Timing.best` and would
      // otherwise take a cut lap as the thing to beat.
      const took = this.deltaTimer?.completeLap(entry.raw, { valid: entry.valid !== false });
      if (took) {
        this.timing.say(`REFERENCE  ${fmt(entry.raw)}`, 2);
        // The log has to say what the delta beside it was measured against,
        // and that changes mid-run the moment a quicker lap takes over.
        this.recorder?.setReference(this.deltaTimer.describeReference());
      }
    };
  }

  /** Open a recorder for the drive that is about to start. */
  beginRun() {
    if (!this.recording || !this.track) { this.recorder = null; return; }
    const trackId = this.trackId ?? "autocross";
    this.recorder = new Recorder({
      runId: newRunId(trackId),
      track: trackId,
      trackName: this.track.name,
      trackKind: this.track.kind ?? "course",
      trackLengthM: this.track.length,
      trackClosed: !!this.track.closed,
      trackSectors: Array.from(this.track.sectors ?? []),
      trackSource: this.track.source ?? this.track.provenance ?? null,
      datum: datumFor(trackId),
      driver: this.driverName || "Unknown",
      // Who Helios says this is. Absent when the simulator was opened
      // directly, which is exactly the distinction the leaderboard needs:
      // a name typed into a text box is not an identity.
      driverId: this.driverId || null,
      session: this.sessionLabel || null,
      profile: this.input.settings?.activeId ?? this.input.profile?.id ?? null,
      profileName: this.input.profile?.label ?? this.input.profile?.name ?? null,
      device: this.rigState.wheelName || this.input.nativeName || null,
      physics: this.car?.native ? "native-1khz" : "javascript",
      assists: { ...this.assists },
      setup: snapshotSetup(),
      // EVERY number in the model, not just the ones with a slider. `setup`
      // is the sliders (and is what a .hset carries); this is the car. A run
      // driven on a build with the grip or the gear ratios edited is
      // otherwise indistinguishable from an honest one in its own log.
      car: carSnapshot(),
      // ...and the torque curve is a data file, so it is fingerprinted
      // rather than copied: two runs that disagree here were not driven on
      // the same engine, whatever their parameters say.
      engine: engineFingerprint(this.powertrain),
      // Whether this run's times are times. False once anything outside the
      // run-to-run setup list was off as-shipped during it -- mass, power,
      // grip -- with the offending parameters named so a reader does not
      // have to diff two setups to find out why.
      ...this.runHeader(),
      etc: this.etc?.points ? JSON.parse(JSON.stringify(this.etc.points)) : null,
      simVersion: SIM_VERSION,
      // Whatever the delta is already chasing -- a lap Helios loaded, or the
      // best of the session so far. The lap hook only reports a reference
      // that CHANGES, so without this a run that never beat its reference
      // said it had none.
      reference: this.deltaTimer?.describeReference() ?? null,
    });
  }

  /**
   * Append the rows logged since the last checkpoint to the run on disk, and
   * with `withManifest` (a lap just completed) rewrite its manifest too. Only
   * once a lap exists -- a run with no lap is not saved at all -- and in
   * slices of ~10 s of rows between laps, so no single write builds a big
   * string on the frame. Writes are chained so they land in order.
   */
  checkpointRun(withManifest) {
    const rec = this.recorder;
    if (!isDesktop || !rec || rec.finished || rec.laps.length === 0) return;
    const from = rec.checkpointed ?? 0;
    if (!withManifest && rec.samples - from < CHECKPOINT_ROWS) return;
    const to = rec.samples;
    const csv = rec.csvRows(from, to, from === 0);
    rec.checkpointed = to;
    const manifest = withManifest ? { ...rec.toManifest(), finishedReason: "interrupted" } : null;
    const runId = rec.meta.runId;
    const fresh = from === 0;
    rec.checkpointChain = (rec.checkpointChain ?? Promise.resolve())
      .then(() => checkpointRun(runId, csv, fresh, manifest))
      .catch((err) => console.warn("run checkpoint failed", err));
  }

  /**
   * Close the current recording and write it out. Safe to call at any time
   * and from anywhere -- a second call is a no-op, and a run too short to
   * mean anything is dropped rather than filed.
   */
  endRun(reason = "ended") {
    const rec = this.recorder;
    this.recorder = null;
    // The lap hook stays: the delta timer needs it even with nothing being
    // recorded, and `installLapHooks` reads `this.recorder` at call time.
    if (!rec || rec.finished) return null;
    rec.finish(reason);
    if (!rec.worthSaving) {
      // Out loud. A run vanishing without explanation is how a driver ends up
      // wondering whether the archive is broken; "no lap completed" is a thing
      // they can do something about.
      if (rec.samples > SAMPLE_HZ_FLOOR) {
        this.notSaved = `NOT SAVED: ${rec.notSavedReason.toUpperCase()}`;
        this.timing?.say(`NOT SAVED  ${rec.notSavedReason.toUpperCase()}`, 3, "alert");
      }
      return null;
    }
    const runId = rec.meta.runId;
    const manifest = rec.toManifest();
    const csv = rec.toCsv();
    // Fire and forget: the driver is already on to the next thing, and a
    // failed write must not take the game down with it. After any checkpoint
    // still in flight, so the final files are the last ones written.
    const p = (rec.checkpointChain ?? Promise.resolve())
      .then(() => saveRun(runId, manifest, csv))
      .then((res) => {
        this.lastSavedRun = { ...res, stats: manifest.stats, track: manifest.trackName };
        this.saveError = null;
        this.noteDriverRun?.(manifest.driver, Date.now());
        updateSession();
        refreshRuns();
        return res;
      })
      .catch((err) => {
        console.error("could not save the run", err);
        this.saveError = String(err?.message ?? err);
        this.notSaved = "NOT SAVED: WRITE FAILED";
        updateSession();
        return null;
      });
    this.pendingSave = p;
    return p;
  }

  /**
   * Start or stop the native force feedback to match the active profile. The
   * shell only opens the wheel when a wheel profile with FFB enabled is
   * active, so a pad user never has DirectInput grabbing a device they do not
   * have.
   */
  syncFfb() {
    if (!this.useNative || !this.car?.native) return;
    this.car.pushControls(this.input.profile, this.etc?.points);
    // The command is queued for the rig thread; status read now is the old
    // state, so read again once it has had a tick or two to act on it.
    const refresh = () => rigNative.status().then((st) => { this.rigState = st; this.controlsPanel?.updateStatus(); });
    refresh();
    clearTimeout(this._statusTimer);
    this._statusTimer = setTimeout(refresh, 400);
  }

  /** After any vehicle parameter edit: the rig holds its own copy. */
  pushParams() {
    if (this.car?.native) this.car.pushParams();
    // Every way the car can change -- a slider, a slot (menu, staging card or
    // Numpad5), an imported .hset, a launch -- pushes here, so the time-counts
    // latch is checked here and none of them can skip it.
    this.refreshTimeCounts();
  }

  /**
   * The car's LOOK: the team's CAD (car, steering wheel, dash, the
   * suspension rig) or the classic procedural car. Renderer only -- nothing
   * the physics, timing, cones, force feedback or the run log reads depends
   * on it (tools/test_visual_car.mjs drives the same inputs under both and
   * compares). A rig preference, kept per machine; not a setup parameter.
   */
  /**
   * The team car for the current graphics preset: High draws the
   * full-resolution car (data/car-hd.glb, every fastener, 1.26M triangles)
   * with the shipped car.glb casting its shadows; Medium and Low draw
   * car.glb as it always was. No car-hd.glb (a build without it) falls back
   * to car.glb on High too. `?cadcar=` overrides the file for experiments.
   */
  async loadCadCar() {
    const override = EXPQ.get("cadcar") ? cadUrl("cadcar", null) : null;
    const wantHd = !override && !!this.renderer?.quality?.hdCar;
    let car = null;
    // The HD car and the shipped car (whose body casts the HD car's
    // shadows) load together, not one after the other.
    const lowP = loadCarModel("./data/car.glb", { indexed: true });
    if (override) car = await loadCarModel(override, { indexed: EXPQ.get("cadidx") === "1" });
    else if (wantHd) car = await loadCarModel("./data/car-hd.glb", { indexed: true });
    if (car && !car.error && (override || wantHd)) {
      car.hd = true;
      // The shipped car's body only casts the HD car's shadows: not worth
      // holding the start for. It joins when it has loaded (until then the
      // HD body casts them itself).
      lowP.then((low) => {
        if (!low || low.error) return;
        car.shadowBody = low.body;
        car.shadowRig = new Map([
          ...(low.rig?.parts ?? []).map((p) => [`rig:${p.corner}:${p.role}`, p.mesh]),
          ...(low.controls ?? []).map((c) => [`ctl:${c.name}`, c.mesh]),
        ]);
        if (this.cadCar === car) this.renderer.attachShadowParts?.(car);
      });
      return car;
    }
    return lowP;
  }

  /**
   * The real venue around a course (render/sitemesh.js), where there is one:
   * on Medium and High; Low keeps the generic lot, and ?site=0 forces it.
   * Loaded once; drawing only.
   */
  async attachSite(track, id) {
    delete track.site;
    delete track.surface;
    if (!["autocross", "endurance", "skidpad", "accel", "mis"].includes(id)) return;
    if (this.site === undefined) {
      this.site = await (this.sitePromise ??= loadSite());
      if (this.site?.error) { console.warn("MIS site:", this.site.error); this.site = null; }
    }
    const place = coursePlacement(this.site, id);
    if (!place) return;
    // The surfaces are physics (grass is slippery) and go on every preset;
    // the scenery is drawing and goes on Medium and High.
    track.surface = { site: this.site, place, trackId: id };
    // Free roam IS the site (its frame is the site's), so it is always drawn;
    // Low draws it without buildings and trees.
    if (track.freeRoam) track.site = { ...track.surface, lite: this.renderer?.quality?.id === "low" };
    else if (EXPQ.get("site") !== "0" && this.renderer?.quality?.id !== "low") track.site = track.surface;
  }

  /** The preset changed: bring the venue in or take it away with Low. */
  async refreshSiteForQuality() {
    const t = this.track;
    if (!t || (t.kind === "venue" && !t.freeRoam)) return;
    const had = t.site ? (t.site.lite ? "lite" : "full") : "none";
    await this.attachSite(t, this.trackId);
    if (had !== (t.site ? (t.site.lite ? "lite" : "full") : "none")) this.renderer.setTrack(t);
  }

  /** Carbon, metals, cockpit culling and light shadows go with the HD car. */
  syncCarLook() {
    const r = this.renderer;
    if (!r) return;
    const hd = this.cadCar?.hd ? 1 : 0;
    r.exp = { carbon: lookFlag("carbon", hd), pbr: lookFlag("pbr", hd), pvs: lookFlag("pvs", hd), shadowLod: lookFlag("shadowlod", hd) };
  }

  /** The preset changed: swap the car if High's HD car came or went. */
  async refreshCadCarForQuality() {
    if (this.cadCar === undefined || EXPQ.get("cadcar")) return;
    const wantHd = !!this.renderer?.quality?.hdCar;
    if (!!this.cadCar?.hd === wantHd) return;
    const car = await this.loadCadCar();
    this.cadCar = car && !car.error ? car : null;
    this.syncCarLook();
    this.applyVisualCar();
  }

  applyVisualCar() {
    const r = this.renderer;
    if (!r) return;
    const cad = (this.visualCar ?? storedVisualCar()) !== "classic";
    r.steerOverride = cad ? this.cadSteer?.mesh ?? null : null;
    r.dashOverride = cad ? this.cadDash?.mesh ?? null : null;
    r.useCarModel(cad && this.cadCar ? this.cadCar : null);
  }

  /**
   * The driver's controls as drawn on the CAD car: the two pedals from the
   * driver's own inputs, the hand clutch from the clutch's slip
   * (vehicle/clutchLever.js). Live from this frame's input; in a replay from
   * the log (engine.aps, brake.driver_load, and the speeds). Drawing only.
   */
  fillPedals(p) {
    const r = this.replay;
    let clutch;
    if (r) {
      p.throttle = r.value("engine.aps") / 100;
      p.brake = r.value("brake.driver_load") / 100;
      // Runs before 2026-09-18 have no wheel speeds: take the rear wheels
      // from the road speed instead (no wheelspin, but no phantom clutch).
      const wheels = r.tel.byId.has("drivetrain.wheel_speed_rl")
        ? (r.value("drivetrain.wheel_speed_rl") + r.value("drivetrain.wheel_speed_rr")) / 2
        : (r.value("gps.speed") / (2 * Math.PI * SDM26.tireRadiusM)) * 60;
      clutch = clutchLever(r.value("engine.rpm"), wheels,
        r.valueAt("engine.gear"), r.value("gps.speed"), r.valueAt("sim.launch_held") > 0.5);
    } else {
      const pt = this.powertrain, car = this.car;
      p.throttle = this.driving ? this.pedal ?? 0 : 0;
      p.brake = this.driving ? this.brakeIn ?? 0 : 0;
      const wR = ((car.wRL ?? car.wR ?? 0) + (car.wRR ?? car.wR ?? 0)) / 2;
      clutch = clutchLever(pt.engineRpm, (wR * 60) / (2 * Math.PI), pt.gear + 1, car.speed,
        !!this.input.state?.launch);
    }
    if (!Number.isFinite(clutch)) clutch = 0;
    if (!Number.isFinite(p.clutch)) p.clutch = 0;
    // A hand, not a switch: at most full travel in 0.12 s either way.
    const dt = Math.min(this.lastDt ?? 1 / 60, 0.05);
    const step = dt / 0.12;
    p.clutch += Math.max(-step, Math.min(step, clutch - p.clutch));
  }

  /** The model actually driving: the browser build only has the bicycle. */
  drivenModel() {
    return this.car?.native ? (SDM26.vehicleModel ?? 2) : 2;
  }

  /**
   * What the run's header says about the car. Taken at restart and taken
   * again every time the car changes before the green, so a car fixed (or
   * broken) on the staging card is the car the run says it was.
   */
  runHeader() {
    return {
      counted: timeCounts() !== false && !this.runTainted,
      vehicleModel: this.drivenModel(),
      setup: snapshotSetup(),
      car: carSnapshot(),
      modelChanges: modelChanges().map((d) => ({
        path: d.path, label: d.label, unit: d.unit, from: d.from, to: d.to,
      })),
    };
  }

  /**
   * The time the CAR drove since last frame, for the lap clock: the physics
   * clock (`simTimeS`, the rig's fixed-step time on the desktop), not the
   * frame's wall time. The frame dt is capped at 50 ms while the rig keeps
   * driving through a stall of up to 250 ms, so a hitch used to take up to
   * ~0.2 s off a lap. A clock that went backwards (a respawn resets it to
   * 0) or jumped implausibly is re-based and counts nothing this frame.
   */
  timingDt(frameDt) {
    const t = this.car?.simTimeS;
    if (typeof t !== "number" || !Number.isFinite(t)) return frameDt;
    const prev = this._timingSimT;
    this._timingSimT = t;
    if (prev == null) return frameDt;
    const d = t - prev;
    return d >= 0 && d < 1 ? d : 0;
  }

  /** Put the car back on the centreline where it left the course. */
  recover() {
    const loc = this.track.locate(this.car.X, this.car.Y, this.car.psi);
    const back = this.track.closed
      ? (loc.index - 6 + this.track.center.length) % this.track.center.length
      : Math.max(0, loc.index - 6);
    const p = this.track.poseAt(back);
    this.car.respawn(p.x, p.y, p.psi, 0);
    // The jump must not read as a pass through any slalom gate.
    this.track.resetGates?.();
    this.audio.reset();
    this.timing.say("RECOVERED", 1.5);
  }

  pose() {
    return { x: this.car.X, y: this.car.Y, psi: this.car.psi };
  }

  /**
   * The car's hub layout and chassis footprint from the live parameters,
   * recomputed only when one of the five numbers they depend on changes:
   * both used to be rebuilt every frame (`hubsFor` is five objects) for a
   * geometry that only moves when the driver edits the spec sheet or nudges
   * the track width in the setup adjuster.
   */
  carGeometry() {
    const p = SDM26;
    const g = this._geom;
    if (g && g.wheelbaseM === p.wheelbaseM && g.weightDistFront === p.weightDistFront &&
        g.tireRadiusM === p.tireRadiusM && g.trackFrontM === p.trackFrontM &&
        g.trackRearM === p.trackRearM) {
      return g;
    }
    return (this._geom = {
      wheelbaseM: p.wheelbaseM, weightDistFront: p.weightDistFront, tireRadiusM: p.tireRadiusM,
      trackFrontM: p.trackFrontM, trackRearM: p.trackRearM,
      hubs: hubsFor(p), box: bodyBoxFor(p),
    });
  }

  /**
   * Where to DRAW the car this frame.
   *
   * The JS model is stepped to the frame's own timestamp, so its pose is the
   * one to draw. The native car is different: its snapshot was copied out of
   * the rig at an arbitrary phase of the 1 kHz loop and reached the page a
   * frame ago, so drawing it as-is puts a random 0.5-2 ms of sample-time
   * jitter into every frame -- 30% of a frame's motion at 25 m/s, and the
   * visible micro-stutter on close cones and the stall lines at 144 Hz.
   * Here the pose is dead-reckoned forward by the snapshot's measured age
   * plus one frame, with the body velocities and yaw rate it carries. Over
   * ~10 ms at 1.5 g the extrapolation error is well under a millimetre; the
   * jitter it removes is centimetres. Clamped, so a stalled IPC (a save on
   * the main thread, say) just holds the last pose rather than sailing on.
   *
   * ONLY the drawn pose. Timing, cones, the recorder and the telemetry all
   * read the raw snapshot, which is what the rig actually computed. Nothing
   * is extrapolated while paused, replaying, on the menu, while the rig is
   * being held, or before a fresh snapshot has arrived after a respawn.
   */
  drawnPose() {
    const c = this.car;
    const d = this._drawn ??= { x: 0, y: 0, psi: 0 };
    d.x = c.X; d.y = c.Y; d.psi = c.psi;
    if (!c.native || this.paused || this.replay || c.held || !(c.appliedAt > 0) ||
        !this.dom.menu.hidden) {
      return d;
    }
    const age = Math.min(DRAW_AGE_MAX_S,
      Math.max(0, (performance.now() - c.appliedAt) / 1000) + DRAW_LEAD_S);
    const cs = Math.cos(c.psi), sn = Math.sin(c.psi);
    d.x += (c.u * cs - c.v * sn) * age;
    d.y += (c.u * sn + c.v * cs) * age;
    d.psi += c.r * age;
    return d;
  }

  /**
   * Is the wheel's force feedback expected and not happening? Polled from
   * the shell every ~2 s while driving (desktop only), so a base that drops
   * out mid-run -- a Pit House click stealing it, a USB hiccup -- says so on
   * the HUD instead of just going limp. Null when all is well or when there
   * is nothing to expect (a pad, FFB switched off, a browser).
   */
  pollRigHealth() {
    if (!isDesktop || !this.useNative) { this.rigAlert = null; return; }
    const prof = this.input.profile;
    if (prof.kind !== "wheel" || !prof.forceFeedback?.enabled) { this.rigAlert = null; return; }
    const now = performance.now();
    if (!this._rigPollAt || now - this._rigPollAt > 2000) {
      this._rigPollAt = now;
      rigNative.status().then((st) => {
        this.rigState = st;
        const why = !st.running ? "rig stopped"
          : !st.ffbSupported ? "not supported here"
          : !st.wheelPresent ? (st.wheelError || "no wheel")
          : st.ffbActive === false ? (st.wheelError || "effect not running")
          : null;
        this.rigAlert = why ? `FFB OFF: ${String(why).slice(0, 60).toUpperCase()}` : null;
      }).catch(() => {});
    }
  }

  update(dt) {
    this.lastDt = dt;
    // Before any of the early returns below: pausing, opening the throttle-map
    // editor and going home all have to take the staging card away with them.
    this.syncStagingCard();
    // The sampler is ticked at the END of this frame, but the timing, the cone
    // strikes and the shifts all happen before that and all want stamping with
    // the time the frame lands on. Tell the recorder how far ahead the rest of
    // the frame is about to get.
    if (this.recorder) this.recorder.frameDt = dt;
    this.syncNativeInput();
    const inp = this.input.poll();

    // Hand the control profile's steering dynamics to the vehicle model, and
    // tell the input layer what the car's steering actually is so a wheel can
    // be mapped through the real ratio rather than an assumed one.
    this.input.carLockDeg = SDM26.maxSteerDeg;
    this.input.carSteeringRatio = SDM26.steeringRatio;
    // The measured rack: its table and where it stops at the rim.
    this.input.carSteering = SDM26.steering;
    this.input.carRimHalfDeg = SDM26.steering.rimLockDeg;
    // For the keyboard's speed-sensitive lock: last frame's speed is fine.
    this.input.carSpeed = this.car.speed;
    this.input.carYawRateDegS = this.car.telemetry.yawRateDegS;
    this.input.driving = this.driving;
    this.input.carWheelbaseM = SDM26.wheelbaseM;
    this.input.carPeakSlipDeg = TIRE_INFO.peakSlipAngleDeg;
    this.car.steeringServo = this.input.steeringServo();

    // The pedal map is applied here, once, before anything else looks at
    // "throttle": everything downstream -- traction control, the engine, the
    // audio -- is dealing with plate position, not pedal position.
    this.pedal = inp.throttle;
    this.brakeIn = inp.brake;
    this.plate = this.etc.evaluate(inp.throttle);

    // The map editor is modal, and it needs the live pedal above to keep
    // feeding its marker, so it returns after the read and before the rest.
    if (this.etcEditor.isOpen) { this.holdNative(); return; }

    if (this.input.edges.mapEditor) { this.openEtcEditor(); return; }
    if (this.input.edges.home) { this.goHome(); return; }
    if (this.input.edges.hudDensity) {
      const d = this.hud.cycleDensity();
      this.timing?.say(`OVERLAY  ${d.toUpperCase()}`, 1.5, "status");
    }
    if (this.input.edges.dashMode) {
      const m = this.hud.cycleDashMode();
      this.dom.dashMode && (this.dom.dashMode.value = m);
      this.timing?.say(`DASH  ${m.toUpperCase()}`, 1.5, "status");
    }
    // Losing the pointer lock has already paused for this press of Esc.
    const sameEsc = performance.now() - (this.lockLostAt ?? -1e9) < 250;
    if (this.input.edges.pause && !this.swallowPauseEdge && !sameEsc) this.setPaused(!this.paused);
    this.swallowPauseEdge = false;
    // The pause overlay offers a restart, so it has to work from there.
    if (this.input.edges.restart) { this.restart(); this.setPaused(false); }
    // The cards are navigable from the pad; see `padNav` in boot.
    if (this.paused) { this.padNav?.(); this.holdNative(); return; }

    this.clock += dt;

    // ---- d-pad setup changes: left/right pick, up/down move ----
    const e = this.input.edges;
    if (e.setupPrev) this.announceSetup(this.setup.select(-1));
    if (e.setupNext) this.announceSetup(this.setup.select(1));
    if (e.setupUp || e.setupDown) {
      this.setupChanged(this.setup.nudge(e.setupUp ? 1 : -1, this.input.setupHoldScale, this.clock));
    }
    // Back to where the session started: `SetupAdjuster` kept the baseline,
    // so this is the one way out of ten minutes of fiddling that does not
    // mean reading the HUD deltas and undoing each one by hand.
    if (e.setupReset) {
      this.setup.resetAll();
      this.timing?.say("SETUP  BASELINE", 1.6, "status");
      this.pushParams();
      this.recorder?.event("setup", { item: "ALL", value: 0, unit: "baseline" });
      this.onSetupChanged?.();
    }
    if (e.setupSwitchSlot) this.switchSetupSlot();
    // Direct bindings: BBAL up, RSD down, ... straight to the item.
    for (const a of SETUP_ITEM_ACTIONS) {
      if (!e[a.id]) continue;
      const item = this.setup.nudgeId(a.setupItem, a.dir, this.input.setupHoldScale, this.clock);
      if (item) this.setupChanged(item);
    }

    if (this.input.edges.camera) {
      this.cameraIndex = (this.cameraIndex + 1) % CAMERAS.length;
      saveCameraIndex(this.cameraIndex);
      this.audio.setCamera(CAMERAS[this.cameraIndex].name);
      this.timing.say(CAMERAS[this.cameraIndex].name.toUpperCase(), 1.2, "status");
    }
    if (this.input.edges.traction) {
      this.assists.traction = !this.assists.traction;
      this.dom.tcToggle.checked = this.assists.traction;
      updateSession();
      this.timing.say(`TRACTION CONTROL ${this.assists.traction ? "ON" : "OFF"}`, 1.5, "status");
    }
    if (this.input.edges.reset) this.recover();

    const pt = this.powertrain;
    const tel = this.car.telemetry;

    // ---- gearbox ----
    if (this.assists.autoShift) {
      if (pt.canShift()) {
        if (pt.engineRpm > pt.optimalUpshiftRpm()) pt.requestUpshift();
        else if (pt.gear > 0 && pt.engineRpm < 5200 && pt.downshiftSafe(this.car.wR)) {
          pt.requestDownshift();
        }
      }
    } else {
      if (this.input.edges.upshift) pt.requestUpshift();
      if (this.input.edges.downshift) {
        // Refuse a downshift that would bounce the engine off the limiter.
        if (pt.downshiftSafe(this.car.wR)) pt.requestDownshift();
        else this.timing.say("MONEY SHIFT BLOCKED", 1.2, "alert");
      }
    }
    if (this.car.native && this.car.moneyShiftBlocked) this.timing.say("MONEY SHIFT BLOCKED", 1.2, "alert");

    // ---- driver aids ----
    // Natively the rig applies them every millisecond; here only in the
    // browser build, once a frame.
    let throttle = this.plate;
    let brake = inp.brake;
    if (this.car.native) {
      this.car.frame.traction = this.assists.traction;
      this.car.frame.abs = this.assists.abs;
      this.car.frame.autoShift = this.assists.autoShift;
      this.car.frame.ffbEnabled = this.input.profile.forceFeedback?.enabled !== false;
      this.car.frame.offTrack = !!this.loc && !this.loc.onTrack && this.car.speed > 2;
      this.car.frame.rimDeg = this.input.rim.deg;
      this.car.frame.halfLockDeg = this.input.rim.halfLockDeg;
      this.car.frame.launch = !!inp.launch;
    } else {
      // Browser build: the JS powertrain holds the launch state directly.
      this.powertrain.setLaunch(!!inp.launch);
    }
    if (!this.car.native && this.assists.traction) {
      const over = tel.kappaR - 0.13;
      if (over > 0) throttle = Math.max(0.1, throttle * (1 - Math.min(0.9, over * 6)));
    }
    if (!this.car.native && this.assists.abs) {
      // Release when a wheel is deep into lockup (large negative slip ratio).
      const lockF = -tel.kappaF - 0.16;
      const lockR = -tel.kappaR - 0.16;
      const worst = Math.max(lockF, lockR);
      if (worst > 0) brake = Math.max(0.15, brake * (1 - Math.min(0.85, worst * 5)));
    }

    this.brakeApplied = brake;

    // ---- physics ----
    this.car.step(dt, { steer: inp.steer, throttle, brake });
    if (this.car.native) {
      // What the rig actually applied, after its own aids and pedals.
      throttle = this.car.applied.throttle;
      brake = this.car.applied.brake;
      this.plate = throttle;
      this.brakeApplied = brake;
    }

    // A venue is bounded by a barrier rather than scored on cones: hold the
    // car inside the foot of the banking before anything reads its position.
    // The rig applies the same barrier every millisecond itself.
    if (this.track.constrain && !this.car.native) this.track.constrain(this.car);

    // ---- course state ----
    const loc = this.track.locate(this.car.X, this.car.Y, this.car.psi);
    // Swept between this frame's pose and the last one, so a long frame --
    // a webview stall while the 1 kHz rig kept driving -- cannot carry the
    // car through a cone it never touched at either end. Steps of 0.25 m,
    // well under a cone's 0.31 m diameter; a jump of more than 20 m is a
    // respawn, not travel, and is not swept. Cones already down never
    // count twice, so the extra checks cost nothing when nothing is hit.
    const pose = this.pose();
    const box = this.carGeometry().box;
    let hits = 0;
    const prev = this._strikePose;
    if (prev) {
      const dist = Math.hypot(pose.x - prev.x, pose.y - prev.y);
      if (dist > 0.25 && dist < 20) {
        const n = Math.ceil(dist / 0.25);
        let dpsi = pose.psi - prev.psi;
        dpsi = Math.atan2(Math.sin(dpsi), Math.cos(dpsi));
        for (let k = 1; k < n; k++) {
          const f = k / n;
          hits += this.track.strikeCones(
            { x: prev.x + (pose.x - prev.x) * f, y: prev.y + (pose.y - prev.y) * f, psi: prev.psi + dpsi * f }, box);
        }
      }
    }
    hits += this.track.strikeCones(pose, box);
    this._strikePose = { x: pose.x, y: pose.y, psi: pose.psi };
    // Slalom gates: a cone passed on the wrong side is an off course the
    // width test cannot see. Judged every frame the run is live.
    const missedGates = this.track.checkGates ? this.track.checkGates(this.pose()) : [];
    const wasStaged = this.timing.state === "staged";
    const wasRunning = this.timing.state === "running";
    this.timing.update(this.timingDt(dt), loc, this.car.speed, hits, missedGates);
    for (const slalom of missedGates) {
      this.recorder?.event("missed-gate", {
        lap: this.timing.lap, slalom, x: round3(this.car.X), y: round3(this.car.Y), s: round3(loc.s),
      });
    }
    // Autocross ends at the finish line. The card is arranged in
    // `onRunFinished`; the run itself is banked at the bottom of this frame,
    // after the log has taken the finishing step. A closed course never
    // reaches this.
    const justFinished = wasRunning && this.timing.state === "finished";
    if (justFinished) this.onRunFinished();
    if (this.finishAt != null && this.clock >= this.finishAt) this.showFinishMenu();
    // The green flag IS the line crossing, and it is the only one the recorder
    // cannot infer for itself.
    if (wasStaged && this.timing.state === "running") this.recorder?.markLine();
    this.loc = loc;
    // The delta wants distance round the course and time into THIS lap, and
    // only once the lap is actually running -- staged on the line, every
    // sample would land in the first bin and read as an enormous loss.
    if (this.timing.state === "running") {
      this.deltaTimer?.update(loc.s, this.timing.lapTime);
    }

    if (hits > 0) {
      this.audio.coneHit();
      this.hitKick = 1;
      this.input.rumble(0.7, 0.4, 130);
      if (this.car.native) this.car.frame.coneHits += hits;
    }

    // ---- force feedback ----
    // Natively the rig mixes and drives the wheel itself; its last mix is
    // shown in the settings panel. In a browser the mix is computed here so
    // a pad user can still see what a wheel would feel.
    if (this.car.native) {
      this.ffb.last = this.car.ffb;
    } else {
      this.ffb.update(dt, this.input.profile.forceFeedback, tel, this.input.rim, {
        spin: Math.max(0, tel.kappaR - 0.2) * 2.5,
        lock: Math.max(0, -Math.min(tel.kappaF, tel.kappaR) - 0.2) * 2.5,
        offTrack: !loc.onTrack && this.car.speed > 2,
        coneHit: hits,
      });
    }

    // Rumble for the things a driver feels: wheelspin, lockup, running wide.
    const spin = Math.max(0, tel.kappaR - 0.2);
    const lock = Math.max(0, -Math.min(tel.kappaF, tel.kappaR) - 0.2);
    const rough = loc.onTrack ? 0 : 0.35;
    const buzz = Math.min(1, spin * 0.8 + lock * 0.8 + rough);
    if (buzz > 0.06 && performance.now() - this.lastConeSound > 90) {
      this.lastConeSound = performance.now();
      this.input.rumble(buzz * 0.3, buzz * 0.65, 100);
    }

    // ---- audio ----
    this.audio.update(this.liveAudioState(throttle, tel, loc), dt);

    // ---- wheel rotation, so the rims visibly turn and spin ----
    // Wrapped to keep the angle small; at 25 m/s these turn 125 rad/s and the
    // float would lose precision within a few minutes of running.
    const TAU = Math.PI * 2;
    this.spinFront = (this.spinFront + this.car.wF * dt) % TAU;
    this.spinRear = (this.spinRear + this.car.wR * dt) % TAU;

    // ---- chassis attitude, smoothed so it reads as body motion not jitter ----
    // Signs: positive ay is a LEFT turn, and a car leans onto its outside
    // (right) springs, so roll is +ay. Braking is negative ax and the nose
    // dives, so pitch is +ax. Both were inverted before the cockpit existed,
    // which nothing on screen could show.
    const k = Math.min(1, dt * 9);
    this.camRoll += (((tel.ayG * SDM26.rollGradientDegG) * Math.PI) / 180 - this.camRoll) * k;
    this.camPitch += (((tel.axG * SDM26.pitchGradientDegG) * Math.PI) / 180 - this.camPitch) * k;
    // ---- rough ground (the 4-wheel model on grass) ----
    // What the bumps do to the body is the model's heave, roll and pitch
    // less their slow part (the cornering and braking attitude above is
    // already drawn from the gradients), faded in only while a wheel is on
    // rough ground so the course looks exactly as it did. The wheels carry
    // their own travel over the lumps.
    {
      const bt = this._bump ??= { h: 0, r: 0, p: 0, on: 0, z: 0, roll: 0, pitch: 0, wz: [0, 0, 0, 0] };
      const road = tel.roadMm, wz = tel.wheelZMm;
      const rough = Array.isArray(road) && (road.some((z) => z !== 0) || (wz ?? []).some((z) => z !== 0));
      bt.on += ((rough ? 1 : 0) - bt.on) * Math.min(1, dt * 3);
      const H = tel.heaveMm ?? 0, R = tel.rollDeg ?? 0, P = tel.pitchDeg ?? 0;
      const lk = Math.min(1, dt * 2.5);
      bt.h += (H - bt.h) * lk; bt.r += (R - bt.r) * lk; bt.p += (P - bt.p) * lk;
      bt.z = (-(H - bt.h) / 1000) * bt.on;
      bt.roll = ((R - bt.r) * Math.PI / 180) * bt.on;
      bt.pitch = ((P - bt.p) * Math.PI / 180) * bt.on;
      for (let i = 0; i < 4; i++) bt.wz[i] = Array.isArray(wz) ? wz[i] / 1000 : 0;
    }
    // ---- the driver's head: fore-and-aft only ----
    // Slower than the chassis attitude above: a body on a six-point belt
    // arrives late and settles late. Braking is negative ax and throws the
    // body forward, +x. No sideways lean and no eye-lead into corners.
    const hk = Math.min(1, dt * 6);
    this.headLong += (-tel.axG * SDM26.headLongMPerG - this.headLong) * hk;
    this.bumpPhase += dt * (2 + this.car.speed * 0.55);

    // ---- g-g trail ----
    this.ggTrail.push({ ax: tel.axG, ay: tel.ayG });
    if (this.ggTrail.length > 110) this.ggTrail.shift();

    // ---- the log ----
    // Last, so every channel is the settled value for this step rather than
    // whatever it held halfway through it.
    if (this.recorder) {
      this.recorder.tick(dt, this.recorderContext(dt, inp, throttle, brake, loc, hits), { last: justFinished });
      this.checkpointRun(false);
      // An autocross run ends at the finish line. Bank it HERE, after the
      // tick, and not in `onRunFinished` where it used to be: `endRun` nulls
      // the recorder, so ending the run up there meant the finishing step was
      // never logged -- the beacon `recordLap` had just raised for the line
      // never reached a row, and every autocross file had a lap with a start
      // and no end. The driver has no reason to press anything at the flag,
      // and the run that made the time is the one worth keeping, so it still
      // goes to disk on the frame it finished.
      if (this.timing.state === "finished") {
        const rec = this.recorder;
        this.notSavedNote = rec.worthSaving ? null : rec.notSavedReason;
        this.finishSave = this.endRun("finished");
      }
    }
  }

  /**
   * What the sound is generated from, this frame.
   *
   * Indicated torque, not net: the sound model solves its heat release to
   * reproduce this much combustion work, and an engine idling at zero NET
   * torque is still burning fuel and still audible. The plate, not the
   * pedal: at idle the pedal is at rest and the plate is at 14%.
   *
   * On the rig the Rust model reports its own indicated torque, already
   * zeroed on the limiter and the shift cut. The JS proxy's `indicatedTorque`
   * reads `limiterCut` off a JS engine step that never runs natively, so on a
   * wheel the audio used to hear full combustion at 14,500 rpm.
   *
   * The limiter itself is passed as a flag with the torque the engine WOULD
   * be making: the model gates its cylinders at the stutter rate, which is
   * what an ignition cut sounds like. Zero torque through a 15 ms level slew
   * was a soft flutter.
   */
  liveAudioState(throttle, tel, loc) {
    const pt = this.powertrain;
    const rpm = pt.engineRpm;
    const shifting = pt.shiftTimer > 0;
    const plate = this.car.native ? pt.plate : pt.platePosition(rpm, throttle);
    let torque = this.car.native ? pt.indicatedTorqueNm : pt.indicatedTorque(rpm, throttle);
    // The rig reports its limiter -- the main one and launch control's. A
    // rig too old to say falls back to the signature, which only ever knew
    // the main limiter.
    const cut = this.car.native
      ? (typeof pt.limiterCut === "boolean"
        ? !shifting && pt.limiterCut
        : (!shifting && plate > 0.3 && torque <= 0 && rpm > SDM26.revLimitRpm - 300))
      : !!pt.limiterCut;
    if (cut) torque = plate * (pt.wotTorque(rpm) + pt.motoringTorque(rpm));
    const lock = Math.max(0, -Math.min(tel.kappaF, tel.kappaR) - 0.2) * 2.5;
    return {
      rpm,
      throttle,
      torqueNm: shifting ? 0 : torque,
      throttlePlate: shifting ? 0 : plate,
      limiter: cut,
      gear: pt.gear,
      speed: this.car.speed,
      slip: Math.max(tel.utilF, tel.utilR),
      wheelspin: Math.max(0, tel.kappaR - 0.15),
      lock: Math.min(1, lock),
      offTrack: !!loc && !loc.onTrack && this.car.speed > 2,
      shifting,
      // Per axle, for the tyre and drivetrain voices.
      utilF: tel.utilF, utilR: tel.utilR,
      kappaF: tel.kappaF, kappaR: tel.kappaR,
      slipFDeg: tel.slipF, slipRDeg: tel.slipR,
      driveForceN: tel.driveForceN,
    };
  }

  /**
   * The same, read out of a recorded run. A replay used to be silent, and
   * the log has everything the sound needs: rpm, plate, gear, speed, the
   * slip ratios and the axle utilisations.
   */
  replayAudioState() {
    const r = this.replay;
    const pt = this.powertrain;
    const rpm = r.value("engine.rpm");
    const plate = r.value("engine.tps") / 100;
    const shifting = r.valueAt("sim.shifting") > 0.5;
    const cut = rpm >= SDM26.revLimitRpm - 150 && plate > 0.3;
    const torque = plate * (pt.wotTorque(rpm) + pt.motoringTorque(rpm));
    const kF = r.value("sim.kappa_front");
    const kR = r.value("sim.kappa_rear");
    const speed = r.value("drivetrain.vehicle_speed") / 3.6;
    return {
      rpm,
      throttle: r.value("engine.aps") / 100,
      torqueNm: shifting ? 0 : torque,
      throttlePlate: shifting ? 0 : plate,
      limiter: cut,
      gear: Math.round(r.valueAt("engine.gear")) - 1,
      speed,
      slip: Math.max(r.value("sim.util_front"), r.value("sim.util_rear")),
      wheelspin: Math.max(0, kR - 0.15),
      lock: Math.min(1, Math.max(0, -Math.min(kF, kR) - 0.2) * 2.5),
      offTrack: r.valueAt("sim.on_track") < 0.5 && speed > 2,
      shifting,
      utilF: r.value("sim.util_front"), utilR: r.value("sim.util_rear"),
      kappaF: kF, kappaR: kR,
      slipFDeg: r.value("sim.slip_front_deg"), slipRDeg: r.value("sim.slip_rear_deg"),
      driveForceN: r.value("sim.drive_force_n"),
    };
  }

  /**
   * Everything the recorder's columns read, in one object that is allocated
   * once and rewritten in place. At 100 Hz a fresh object per sample is the
   * only garbage the driving loop would produce.
   */
  recorderContext(dt, inp, throttle, brake, loc, hits) {
    const c = this._ctx;
    const tel = this.car.telemetry;
    const pt = this.powertrain;
    const tm = this.timing;
    c.t = tel;
    c.car = this.car;
    c.speed = this.car.speed;
    c.rpm = pt.engineRpm;
    // Gear is 0-based internally and 1-based to a driver, which is also what
    // the car's real logger writes.
    c.gear = pt.gear + 1;
    c.gearRatio = typeof pt.ratio === "function" ? pt.ratio() : 0;
    c.pedal = this.pedal;
    c.plate = throttle;
    c.brake = brake;
    c.brakeBiasFront = SDM26.brakeBiasFront;
    c.roadWheelDeg = tel.steerDeg ?? (this.car.delta * 180) / Math.PI;
    c.steerInput = inp.steer;
    // What steered, observed rather than declared; the recorder totals it and
    // the leaderboards are separated by it. See `Input.steerSource`.
    c.steerSource = this.input.steerSource;
    c.ffbCommand = this.ffb.last?.command ?? 0;
    c.ffbClipped = !!this.ffb.last?.clipped;
    // Logged as the name drivers see: 1, 2 or 2.1.
    c.ffbModel = { 2: 2, 3: 2.1 }[this.input.profile?.forceFeedback?.model] ?? 1;
    // The JS model runs two rear wheels through the differential; the native
    // rig reports the axle mean.
    c.wRL = this.car.wRL ?? this.car.wR;
    c.wRR = this.car.wRR ?? this.car.wR;
    c.spinFront = this.spinFront;
    c.spinRear = this.spinRear;
    c.s = loc.s ?? 0;
    c.lateral = loc.lateral ?? 0;
    c.headingErrorDeg = ((loc.headingErrorRad ?? 0) * 180) / Math.PI;
    c.curvature = loc.curvature ?? 0;
    c.onTrack = !!loc.onTrack;
    c.lap = tm.lap;
    c.lapTime = tm.lapTime;
    c.sector = tm.sectorIndex + 1;
    c.cones = tm.cones;
    c.offCourse = tm.offCourse;
    c.penaltyS = tm.penaltyS;
    // The delta the HUD is showing this instant, not a reconstruction.
    const dt2 = this.deltaTimer;
    c.deltaValid = !!(dt2 && dt2.hasReference && dt2.deltaValid);
    c.deltaS = c.deltaValid ? dt2.delta : 0;
    c.assists = this.assists;
    // An excursion is one event, logged where it started, not one per frame.
    if (!c.onTrack && c.speed > 2 && !this._wasOff) {
      this._wasOff = true;
      this.recorder.event("off-course", {
        lap: tm.lap, x: round3(this.car.X), y: round3(this.car.Y), s: round3(c.s),
        lateral: round3(c.lateral),
      });
    } else if (c.onTrack && this._wasOff) {
      this._wasOff = false;
    }
    if (c.gear !== this._lastGear) {
      if (this._lastGear != null) {
        this.recorder.event("shift", { from: this._lastGear, to: c.gear, rpm: Math.round(c.rpm), s: round3(c.s) });
      }
      this._lastGear = c.gear;
    }
    c.launch = !!inp.launch;
    c.clutchSlipRpm = pt.clutchSlipRpm ?? 0;
    c.shifting = (pt.shiftTimer ?? 0) > 0;
    if (hits > 0) {
      this.recorder.event("cone", {
        lap: tm.lap, n: hits, x: round3(this.car.X), y: round3(this.car.Y), s: round3(c.s),
      });
    }
    return c;
  }

  render() {
    // Behind the launch screen the walkaround orbits the car, whatever view
    // the driver last had; the driving camera comes back with the run.
    const cam = this.dom.menu.hidden ? CAMERAS[this.cameraIndex] : WALKAROUND;
    const tel = this.car.telemetry;
    // Surface texture through the seat: tiny, speed-scaled, and it does a lot
    // for the sense of motion two feet off the deck.
    const vib = SDM26.vibrationScale;
    const bump = (Math.sin(this.bumpPhase * 6.1) * 0.0035 * Math.min(1, this.car.speed / 12) +
                  Math.sin(this.bumpPhase * 11.3) * 0.0018 * Math.min(1, this.car.speed / 18)) * vib;

    // Blur the rims in once the wheels turn fast enough for five spokes to
    // alias at 60 Hz (roughly 5 m/s and up).
    const wheelRate = Math.max(Math.abs(this.car.wF), Math.abs(this.car.wR));
    const rimFade = Math.max(0, Math.min(0.85, (wheelRate - 22) / 70));

    // The walkaround camera turns on its own, and stops while the car is
    // moving -- orbiting a car that is driving away is nauseating.
    if (cam.orbit) {
      const dt = this.lastDt ?? 1 / 60;
      const w = this.input.walkaround;
      if (w && (w.turn || w.rise || w.zoom)) {
        this.orbitAuto = false;
        this.orbitAngle += w.turn * 1.4 * dt;
        this.orbitHeight = Math.min(3.5, Math.max(0.06, this.orbitHeight + w.rise * 1.1 * dt));
        this.orbitRadius = Math.min(14, Math.max(1.2, this.orbitRadius * Math.exp(-w.zoom * 1.2 * dt)));
      } else if (this.orbitAuto && this.car.speed < 0.5) {
        this.orbitAngle += (this.dom.menu.hidden ? 0.22 : 0.07) * dt;
      }
    }

    // The chase heading follower. Target: the heading, pulled part way to
    // the velocity vector once there is one. Critically damped so it never
    // rings; snapped when the car has been moved rather than driven.
    {
      const dt = Math.min(this.lastDt ?? 1 / 60, 0.05);
      const beta = this.car.speed > 3 ? Math.atan2(this.car.v, this.car.u) : 0;
      const target = this.car.psi + beta * 0.6;
      if (this.chaseYaw == null || Math.abs(wrapAngle(target - this.chaseYaw)) > 1.2) {
        this.chaseYaw = target;
        this.chaseYawRate = 0;
      } else {
        const w = 5.5;   // rad/s: settles in about half a second
        const err = wrapAngle(target - this.chaseYaw);
        this.chaseYawRate += (w * w * err - 2 * w * this.chaseYawRate) * dt;
        this.chaseYaw += this.chaseYawRate * dt;
      }
      this.hitKick *= Math.exp(-dt * 11);
    }

    this.renderer.fovDeg = cam.fov;
    // One scene-state object, filled in place each frame: the renderer only
    // reads it during `draw`, and the nested literals were a few dozen
    // allocations a frame for nothing.
    const drawn = this.drawnPose();
    const scene = this._scene ??= {
      car: { x: 0, y: 0, psi: 0, rollRad: 0, pitchRad: 0, cgHeight: 0 },
      view: {
        ahead: 0, height: 0, lateral: 0, yawOffset: 0, pitchOffset: 0, rigid: false, orbit: false,
        yaw: 0, radius: 0, focusHeight: 0, orbitAngle: 0,
      },
      hubs: null,
      wheels: { steerRad: 0, steerRatio: 0, spinFront: 0, spinRear: 0, rimFade: 0 },
      ghost: null, skid: null, heaveM: 0, fovBoost: 0,
    };
    const sc = scene.car;
    sc.x = drawn.x;
    sc.y = drawn.y;
    sc.psi = drawn.psi;
    const bt = this._bump;
    sc.rollRad = this.camRoll + (bt?.roll ?? 0);
    sc.pitchRad = this.camPitch + (bt?.pitch ?? 0);
    sc.bumpZ = bt?.z ?? 0;
    sc.cgHeight = SDM26.cgHeightM;
    const sv = scene.view;
    // Head motion rides on the cockpit and nose views, which are bolted to
    // the chassis. The chase and walkaround cameras are not in the car.
    // The team's CAD car seats the driver against its own head restraint.
    const eyeX = this.renderer?.carModel?.cockpit ? CAD_EYE_AHEAD_OF_CG_M : SDM26.eyeAheadOfCgM;
    sv.ahead = (cam.live ? eyeX : cam.ahead) + (cam.rigid ? this.headLong : 0);
    sv.height = cam.orbit ? (this.orbitHeight ?? cam.height)
      : cam.live ? SDM26.eyeHeightM : cam.height;
    sv.lateral = 0;
    sv.yawOffset = 0;
    sv.pitchOffset = cam.pitch;
    sv.rigid = cam.rigid;
    // The cockpit camera sits inside the helmet; the driver is for the
    // other cameras and the replay ghost.
    scene.hideDriver = !!cam.live;
    sv.orbit = cam.orbit;
    sv.yaw = this.chaseYaw ?? drawn.psi;
    // Live, so the walkaround can be moved while looking at the car --
    // which is the entire point of having it.
    sv.radius = this.orbitRadius ?? cam.radius;
    // Far enough back that the whole car fits beside the panels.
    if (!this.dom.menu.hidden) {
      const free = (1 - this.menuInset.left - this.menuInset.right) * innerWidth / Math.max(1, innerHeight);
      sv.radius *= Math.min(2.6, Math.max(1.15, 1.62 / Math.max(0.4, free)));
    }
    sv.focusHeight = this.orbitFocus ?? cam.focusHeight;
    sv.orbitAngle = this.orbitAngle;
    // Behind the launch screen the picture slides over, so the car stands in
    // the middle of what the panels leave free.
    sv.hideGate = !this.dom.menu.hidden;
    if (this.dom.menu.hidden) { this.menuShift = null; sv.shiftX = 0; sv.shiftY = 0; }
    else {
      const m = this.menuShift ??= { x: this.menuInset.left - this.menuInset.right, y: this.menuInset.bottom };
      const k = 1 - Math.exp(-(this.lastDt ?? 1 / 60) * 9);
      m.x += (this.menuInset.left - this.menuInset.right - m.x) * k; m.y += (this.menuInset.bottom - m.y) * k;
      sv.shiftX = m.x; sv.shiftY = m.y;
    }
    scene.hubs = this.carGeometry().hubs;
    const sw = scene.wheels;
    sw.steerRad = this.car.delta;
    sw.steerRatio = SDM26.steeringRatio;
    sw.spinFront = this.spinFront;
    sw.spinRear = this.spinRear;
    sw.rimFade = rimFade;
    sw.zM = this._bump?.wz ?? null;
    this.fillPedals(scene.pedals ??= { throttle: 0, brake: 0, clutch: 0 });
    scene.ghost = this.ghost ? this.ghostPose() : null;
    scene.skid = this.skidIntensity(tel);
    // A cone through the nose is felt as well as heard: a short drop that
    // rides on the surface texture.
    scene.heaveM = bump - Math.abs(tel.axG) * (SDM26.heaveMmG / 1000) * 0.5 * vib - 0.012 * this.hitKick;
    // A little FOV with speed helps the sense of motion; a lot of it is a
    // game trope that undoes the honest framing above, so this is 4 deg at
    // 25 m/s rather than the 10 it used to reach.
    scene.fovBoost = cam.orbit ? 0 : Math.min(4, this.car.speed * 0.16);
    // The clock hold spans the whole frame so it can measure what the frame
    // already costs and pad only the rest. Off behind the launch screen: the
    // walkaround does not need 144 Hz and the fans do not need to know.
    const hold = this.gpuHold.enabled && this.dom.menu.hidden;
    if (hold) this.gpuHold.begin();
    this.renderer.draw(scene);
    if (hold) this.gpuHold.end();

    // No HUD over the launch screen: the scene is the backdrop there. Nor
    // over a replay -- the replay overlay is a better instrument panel than
    // the driving HUD, and two sets of lap times on one screen is one too many.
    if (!this.dom.menu.hidden || this.replay) { this.hud.clear(); return; }

    const t = this.timing;
    const last = t.laps.length ? t.laps[t.laps.length - 1] : null;
    // The chip stays until the driver is away on the next run.
    if (this.notSaved && t.state === "running" && !this.paused) this.notSaved = null;
    if (!this.paused) this.pollRigHealth();
    // Which dash the driver is actually looking at.
    //
    // From the cockpit the real one is on the scuttle in front of them, and a
    // second copy pasted over the screen is exactly the clutter this module
    // has been trying to get rid of. From every other camera the real one is a
    // postage stamp or behind them, so the overlay is the only dash there is.
    const inCockpit = CAMERAS[this.cameraIndex]?.name === "Cockpit";
    this.hud.overlayDash = !inCockpit;

    this.hud.draw({
      track: this.track,
      trackName: this.track.name,
      closed: this.track.closed,
      rpm: this.powertrain.engineRpm,
      revLimit: SDM26.revLimitRpm,
      shiftRpm: this.powertrain.optimalUpshiftRpm(),
      peakTorqueRpm: this.powertrain.peakTorque.rpm,
      peakPowerRpm: this.powertrain.peakPower.rpm,
      gear: this.powertrain.gear + 1,
      shifting: this.powertrain.shiftTimer > 0,
      speedKph: this.car.speed * 3.6,
      pedal: this.pedal,
      plate: this.plate,
      brake: this.brakeApplied,
      etcName: this.etc.name,
      setup: this.setup.state(this.clock),
      // Say it while it is happening, not in the run file afterwards.
      counted: this.runCounts !== false,
      // After the flag the big clock shows the run that just finished, not 0.
      lapTimeText: fmt(t.state === "staged" ? 0 : t.state === "finished" && last ? last.total : t.lapTime),
      lastLapText: last ? fmt(last.total) : "--.---",
      bestLapText: t.best ? fmt(t.best.total) : "--.---",
      lap: t.lap,
      progressPct: Math.round(((this.loc?.s ?? 0) / this.track.length) * 100),
      cones: t.cones,
      offCourse: t.offCourse,
      penaltyS: t.penaltyS,
      carX: drawn.x,
      carY: drawn.y,
      carPsi: drawn.psi,
      axG: tel.axG,
      ayG: tel.ayG,
      ggTrail: this.ggTrail,
      balance: tel.balance,
      delta: this.deltaTimer?.state() ?? null,
      message: t.message,
      messageLevel: t.messageLevel,
      // Persistent, unlike the message: from the excursion to the flag.
      lapInvalid: t.state === "running" && t.lapInvalid,
      notSaved: this.notSaved,
      rigAlert: this.rigAlert ?? null,
      paused: this.paused,
      tractionControl: this.assists.traction,
      sectors: this.liveSectors(),
    });

    // And the same layout onto the car's own panel.
    this.paintDash(this.hud.lastState);
  }

  /**
   * Repaint the car's dash panel, at the panel's own rate.
   *
   * Throttled rather than drawn every frame: it is a 768x394 canvas plus a
   * texture upload, nobody can read a dash changing faster than this, and at
   * 144 fps the difference is most of a millisecond a frame.
   */
  paintDash(state) {
    if (!state) return;
    const now = performance.now();
    if (now - (this._dashPainted ?? -1e9) < DASH_REFRESH_MS) return;
    this._dashPainted = now;
    // `chrome: false`: on the car the case, its bezel and its buttons are
    // geometry, so the texture is the DISPLAY only.
    this.renderer.updateDashPanel(
      (ctx, x, y, w, h) => this.hud.drawDash(ctx, x, y, w, h, state, { chrome: false }),
    );
  }

  /**
   * How hard each tyre is sliding, 0..1, for the skid marks: [FL, FR, RL, RR].
   *
   * Past about 92% of the axle's grip the tyre is scrubbing; a locked wheel
   * or a spinning one is sliding outright. The two wheels of an axle share
   * a number, because the model reports grip per axle.
   */
  skidIntensity(tel) {
    const sk = this._skid ?? (this._skid = [0, 0, 0, 0]);
    if (this.car.speed < 1.5) { sk[0] = sk[1] = sk[2] = sk[3] = 0; return sk; }
    // Only a tyre genuinely past its peak marks the road: a car cornering
    // hard but within its grip leaves nothing, which is what a slick on
    // warm asphalt does. The first cut at 92% painted every corner black.
    const lockF = Math.max(0, -(tel.kappaF ?? 0) - 0.30) * 2.0;
    const lockR = Math.max(0, -(tel.kappaR ?? 0) - 0.30) * 2.0;
    const spinR = Math.max(0, (tel.kappaR ?? 0) - 0.30) * 2.0;
    const scrubF = Math.max(0, (tel.utilF ?? 0) - 0.985) / 0.03;
    const scrubR = Math.max(0, (tel.utilR ?? 0) - 0.985) / 0.03;
    // Fronts mark less: they carry less load and scrub at a lower angle.
    const f = Math.min(1, Math.max(lockF, scrubF)) * 0.6;
    const r = Math.min(1, Math.max(lockR, spinR, scrubR));
    sk[0] = f; sk[1] = f; sk[2] = r; sk[3] = r;
    return sk;
  }

  /**
   * What the dash's sector strip shows for the lap under way.
   *
   * Every time on it is SCORED -- split plus 2 s a cone in that sector --
   * because the bests it is coloured against are (`Timing.foldSectorBests`).
   * A raw split beside a penalised best would read green for a sector the
   * board is about to rank behind the clean one. The running sector gets its
   * cones too, the same way `provisionalTotal` carries the lap's.
   */
  liveSectors() {
    const t = this.timing;
    const bounds = this.track?.sectors?.length ?? 0;
    if (!t || bounds === 0) return null;
    const running = t.state === "running";
    // Reused: this runs every frame, and the dash is not worth a fresh array
    // sixty times a second.
    const splits = this._liveSplits ?? (this._liveSplits = []);
    splits.length = 0;
    for (let i = 0; i < t.sectorSplits.length; i++) {
      splits.push(penalisedSector(t.sectorSplits[i], t.sectorCones[i], t.conePenaltyS));
    }
    return {
      count: bounds + 1,
      splits,
      best: t.bestSectors,
      index: t.sectorIndex,
      running,
      elapsed: running
        ? penalisedSector(t.lapTime - t.sectorStart, t.sectorCones[t.sectorIndex], t.conePenaltyS)
        : 0,
    };
  }

  /** The same, read out of a recorded run: the lap's splits so far. */
  replaySectors() {
    const r = this.replay;
    const bounds = this.track?.sectors?.length ?? 0;
    if (!r || bounds === 0) return null;
    const lap = r.lapAt();
    const sectorNow = Math.max(0, Math.round(r.valueAt("sim.sector")) - 1);
    const done = lap?.sectors ?? [];
    const cones = lap?.sectorCones ?? [];
    const splits = [];
    // Scored, as the live strip is, against bests that are scored too (a
    // v4 run's `stats.bestSectors`). A run from before `sectorCones` existed
    // has neither, and its raw splits against its raw bests are at least
    // consistent with each other.
    for (let i = 0; i < bounds + 1; i++) {
      splits.push(i < sectorNow && done[i] != null ? penalisedSector(done[i], cones[i], conePenaltyFor(this.track)) : null);
    }
    // Against the run's own best sectors, which is what the driver was seeing.
    const best = r.manifest?.stats?.bestSectors ?? [];
    const tIntoLap = lap ? r.t - (lap.startedAtS ?? 0) : 0;
    // From the RAW splits: this is where on the clock the current sector
    // began, and the cones are not time the car spent driving.
    let startOfSector = 0;
    for (let i = 0; i < sectorNow; i++) startOfSector += done[i] ?? 0;
    return {
      count: bounds + 1, splits, best, index: sectorNow, running: !!lap,
      elapsed: Math.max(0, tIntoLap - startOfSector),
    };
  }

  /**
   * The dash as it read at this instant of a recorded run.
   *
   * A replay clears the HUD -- the replay panel is the interface -- so without
   * this the car's own dash sits frozen on whatever the last live session left
   * on it, which is worse than blank: it is a plausible set of numbers
   * belonging to a different drive. Everything here is read out of the log,
   * including the delta the driver was actually looking at.
   */
  replayDashState() {
    const r = this.replay;
    if (!r) return null;
    const lap = r.lapAt();
    const deltaValid = r.value("sim.delta_valid") > 0.5;
    return {
      trackName: this.track?.name ?? "",
      rpm: r.value("engine.rpm"),
      revLimit: SDM26.revLimitRpm,
      shiftRpm: this.powertrain?.optimalUpshiftRpm?.() ?? SDM26.revLimitRpm * 0.9,
      peakTorqueRpm: this.powertrain?.peakTorque?.rpm ?? 0,
      peakPowerRpm: this.powertrain?.peakPower?.rpm ?? 0,
      gear: Math.round(r.valueAt("engine.gear")),
      shifting: r.valueAt("sim.shifting") > 0.5,
      speedKph: r.value("drivetrain.vehicle_speed"),
      brake: r.value("brake.driver_load") / 100,
      ayG: r.value("imu.lat_g"),
      lap: Math.round(r.valueAt("sim.lap")),
      lapTimeText: fmt(r.value("sim.lap_time_s")),
      lastLapText: lap ? fmt(lap.total) : "--.---",
      bestLapText: r.bestLap ? fmt(r.bestLap.total) : "--.---",
      cones: Math.round(r.valueAt("sim.cones_lap")),
      offCourse: Math.round(r.valueAt("sim.off_course_lap")),
      penaltyS: r.value("sim.penalty_s"),
      tractionControl: r.valueAt("sim.traction_control") > 0.5,
      // The live delta, exactly as logged -- see `sim.delta_valid`.
      delta: { hasReference: deltaValid, delta: deltaValid ? r.value("sim.delta_s") : null },
      sectors: this.replaySectors(),
    };
  }

  /**
   * Whether this lap's time means anything, kept current.
   *
   * Once the car has been off the setup list at any point while a lap is
   * being DRIVEN, that lap is done for: changing mass back mid-lap does not
   * un-drive the part of it that was driven light. So it latches false for
   * the rest of the lap.
   *
   * But only while the clock is running. Before the green (staged, or after a
   * restart) nothing has been driven yet, so putting the car back to legal
   * clears it at once -- it used to stay "NOT COUNTED" until the lap was
   * reset. And each new lap starts on the current verdict (see the lap hook).
   * `runTainted` remembers, for the run's manifest, that some lap was driven
   * modified.
   */
  refreshTimeCounts() {
    const now = timeCounts();
    const running = this.timing?.state === "running";
    const model = this.drivenModel();
    if (!running) {
      this.runCounts = now;
      this.lapModel = model;
      // Nothing driven yet: the header follows the car to the green.
      const rec = this.recorder;
      if (rec && !rec.finished && rec.laps.length === 0) Object.assign(rec.meta, this.runHeader());
    } else if (!now || (this.lapModel != null && model !== this.lapModel)) {
      // Illegal, or the model swapped under a lap: half a lap on each model
      // is a time for neither board.
      this.runCounts = false;
      this.runTainted = true;
    }
    if (this.timing) this.timing.countsForRecords = this.runCounts !== false;
    return this.runCounts !== false;
  }

  /**
   * Flip to the other saved setup, A to B or back. The whole point is
   * back-to-back runs: change nothing else, drive the same lap twice.
   */
  switchSetupSlot() {
    const to = nextSlot();
    if (!to) {
      this.timing?.say("NO SAVED SETUP", 1.6, "alert");
      return null;
    }
    const n = applySlot(to, SDM26);
    this.timing?.say(`SETUP  ${to}`, 1.8, "status");
    this.pushParams();
    this.recorder?.event("setup", { item: `SLOT ${to}`, value: n ?? 0, unit: "params" });
    this.onSetupChanged?.({ slotOnly: true });
    return to;
  }

  /** After any setup nudge, from the menu or a direct binding. */
  setupChanged(item) {
    this.announceSetup(item);
    this.pushParams();
    // A setup change mid-run is part of the run. Without this the manifest
    // carries the values the run STARTED with and quietly disagrees with the
    // telemetry from the moment the driver touches the d-pad -- which is
    // exactly when somebody will be trying to work out what changed.
    this.recorder?.event("setup", {
      item: item.short, value: round3(item.get()), unit: item.unit,
    });
    this.refreshTimeCounts();
    // The car no longer matches the slot it came from, whichever that was.
    markEdited();
    // The car keeps what you set, run to run, and the setup sheet shows it.
    this.onSetupChanged?.();
  }

  announceSetup(item) {
    this.timing.say(`${item.short} ${formatSetupValue(item.get(), item)}`, 1.6, "status");
  }

  openEtcEditor() {
    this.setPaused(true);
    this.dom.pauseMenu.hidden = true;
    this.etcEditor.open();
  }

  /** Back to the home screen, with the run left paused behind it. */
  goHome() {
    // The run is still resumable, but it is also finished as far as the log
    // is concerned: a driver who walks away must still find their telemetry.
    // Resuming opens a fresh recording rather than reopening this one.
    this.endRun("left-the-run");
    this.hideFinishMenu();
    this.setPaused(true);
    this.dom.pauseMenu.hidden = true;
    this.dom.menu.hidden = false;
    this.audio.setEnabled(false);
    // Whatever was changed from the wheel during the run is what the launch
    // screen must now be showing.
    this.onHome?.();
    // The run is still there -- offer to go back to it rather than bin it.
    this.dom.startBtn.textContent = "Resume run";
    this.dom.restartBtn.hidden = false;
  }

  /**
   * Watch a recorded run.
   *
   * The course is loaded first, because a replay is only meaningful against
   * the geometry it was set on -- and because the renderer needs the track it
   * is about to draw the car around. Any live run is banked before the switch.
   *
   * `focus` is a launcher pointing at one place in the run -- Helios opening
   * a team sector record -- already validated (`sectorLaunchOptions`):
   *   replayLap  open on this lap (`laps[].lap`)
   *   sector     ...at this sector of it, with the ghost synchronised at the
   *              sector entry (see sectorSync.js)
   *   ghostLap   compare against this lap of the ghost, not its best
   * All null is the replay exactly as it always opened.
   */
  async enterReplay(runId, ghostId = null, focus = {}) {
    this.endRun("replay-opened");
    this.hideFinishMenu();
    const { manifest, telemetry } = await loadRun(runId);
    if (manifest.track && manifest.track !== this.trackId) {
      selectTrackInMenu(this.dom, manifest.track);
      await this.load(manifest.track);
      this.onCourseShown?.(this.track);
    }
    const replay = new Replay(manifest, parseTelemetry(telemetry));
    if (!replay.rows) throw new Error("that run has no telemetry in it");
    replay.runId = runId;

    this.exitReplay({ keepMenu: true });
    this.replay = replay;
    // Nothing is being driven, so nothing should be recorded, the rig must
    // not be holding the car against a model that is no longer stepping, and
    // the cones should show the state the run left them in rather than the
    // last live drive's.
    this.recorder = null;
    this.track.resetCones();
    this.holdNative();

    this.dom.menu.hidden = true;
    this.dom.pauseMenu.hidden = true;
    this.dom.replayOverlay.hidden = false;
    this.cameraIndex = 2; // chase: a replay is watched, not driven
    // The engine plays from the log. `start` is a no-op once the context
    // exists; from a launcher there was no gesture and it resumes on the
    // first key or button.
    this.audio.start();
    this.audio.reset();
    this.audio.setEnabled(this.dom.audioToggle?.checked ?? true);
    this.audio.setCamera(CAMERAS[this.cameraIndex].name);
    this.syncPointer();

    this.replayPanel = new ReplayPanel(this.dom.replayOverlay, replay, {
      onExit: () => { this.exitReplay(); },
      onCamera: () => {
        this.cameraIndex = (this.cameraIndex + 1) % CAMERAS.length;
        this.audio.setCamera(CAMERAS[this.cameraIndex].name);
        this.replayPanel?.setCameraName(CAMERAS[this.cameraIndex].name);
      },
      onGhost: (id) => { if (id) void this.loadGhost(id); else this.clearGhost(); },
      onExport: () => {
        this.replay?.pause();
        void openExportDialog(this);
      },
    });
    this.replayPanel.setCameraName(CAMERAS[this.cameraIndex].name);

    // Where a targeted launch lands. Decided before the ghost loads, because
    // the ghost's synchronisation is built against the lap chosen here.
    //
    // It lands PAUSED, SECTOR_LEAD_IN_S before the sector entry. A launch
    // from Helios takes a few seconds to bring the window up and load the
    // course, and a replay that started playing on its own would have run
    // through a second and a half of lead-in -- the whole approach to the
    // sector -- before the driver had even found the window. Paused, the
    // first thing they see is the car about to arrive, both cars lined up,
    // and pressing space is the start of the comparison. A lap without a
    // sector lands paused on the lap's start for the same reason.
    const plan = planReplayLaunch(replay.laps, focus);
    this.replayFocus = {
      lap: plan.lap,
      sector: plan.entryS != null ? focus.sector : null,
      ghostLap: focus.ghostLap ?? null,
      ghostRunId: ghostId,
      note: plan.note,
    };
    this.sectorSync = null;
    if (plan.seekS != null) {
      replay.seek(plan.seekS);
      replay.pause();
    }
    if (ghostId) await this.loadGhost(ghostId);
    else this.rebuildSectorSync();
    this.applyReplayFrame();
    // The other runs on this course, for the ghost picker. Not awaited: the
    // replay is already playing and the list can arrive when it arrives.
    const panel = this.replayPanel;
    listRuns(60).then((runs) => {
      if (this.replayPanel !== panel) return;
      panel.setGhostChoices(runs
        .filter((r) => r.runId !== runId && (r.manifest.track ?? null) === (this.trackId ?? null))
        .map((r) => ({ runId: r.runId, label: runLabel(r.runId, r.manifest) })));
    }).catch(() => {});
    return replay;
  }

  /** Take the ghost out of the scene. */
  clearGhost() {
    this.ghost = null;
    this.replayPanel?.setGhost(null);
    this.rebuildSectorSync();
  }

  /**
   * The lap of the ghost to compare against, and why not the one asked for.
   *
   * `--ghost-lap` names a lap of the run passed as `--ghost`, so it only
   * applies to THAT run: a ghost picked afterwards from the panel is compared
   * on its best lap as it always was. A lap number the ghost does not have
   * falls back to its best too, and says so.
   *
   * @returns {{ lap: object|null, note: string|null }}  `lap` null means the
   *          default (the ghost's best)
   */
  chosenGhostLap() {
    const g = this.ghost;
    const f = this.replayFocus;
    if (!g || !f || f.ghostLap == null || g.runId !== f.ghostRunId) return { lap: null, note: null };
    const lap = g.laps.find((l) => l.lap === f.ghostLap) ?? null;
    return lap ? { lap, note: null } : { lap: null, note: `ghost has no lap ${f.ghostLap}, using its best` };
  }

  /**
   * (Re)build sector mode against whatever ghost is loaded now: on entering
   * the replay, and whenever the ghost changes, since the sync is a pairing
   * of one watched lap with one ghost lap.
   */
  rebuildSectorSync() {
    const f = this.replayFocus;
    const { lap: picked, note: ghostNote } = this.chosenGhostLap();
    const g = this.ghost;
    const ghostLap = g ? (picked ?? g.bestLap ?? g.laps[0] ?? null) : null;
    this.ghostLapChoice = picked;
    if (g) this.replayPanel?.setGhost(g, { lap: picked });
    if (!f?.lap || f.sector == null) {
      this.sectorSync = null;
      this.replayPanel?.setSectorSync(null, f?.note ?? ghostNote ?? null);
      return;
    }
    this.sectorSync = buildSectorSync(f.lap, ghostLap, f.sector);
    // An unusable ghost lap -- no time for this sector -- still leaves a
    // sector replay worth watching: the ghost goes back to lap-start sync
    // and the banner says why.
    const note = this.sectorSync.error ? "ghost synced at lap start" : ghostNote;
    this.replayPanel?.setSectorSync(this.sectorSync, note);
  }

  /**
   * Load the delta's reference lap from a recorded run.
   *
   * Takes the run's best lap, because that is the one worth chasing, and
   * refuses a run set on a different course -- a time-at-distance table means
   * nothing anywhere but the course it was driven on.
   */
  async loadReference(runId) {
    try {
      const { manifest, telemetry } = await loadRun(runId);
      if (manifest.track && this.trackId && manifest.track !== this.trackId) {
        throw new Error(`that run is on ${manifest.trackName ?? manifest.track}, not this course`);
      }
      const best = referenceLapOf(manifest.laps);
      if (!best) throw new Error("that run has no valid lap to chase");
      const tel = parseTelemetry(telemetry);
      const table = referenceFromRun(tel, best, this.track.length);
      if (!table) throw new Error("that lap does not cover the course");
      const label = manifest.driver ? `${manifest.driver}` : "reference";
      this.deltaTimer?.loadReference(table, best.raw, label);
      this.recorder?.setReference(this.deltaTimer?.describeReference());
      this.timing?.say(`REFERENCE  ${label} ${fmt(best.raw)}`, 3);
      return true;
    } catch (err) {
      console.error("could not load the reference lap", err);
      this.timing?.say("REFERENCE LAP NOT LOADED", 3, "alert");
      return false;
    }
  }

  /** Put a second recorded run in the scene beside the one being watched. */
  async loadGhost(runId) {
    try {
      const { manifest, telemetry } = await loadRun(runId);
      // A ghost from another course is not a ghost, it is a car driving through
      // the scenery: the pose channels are in that course's own frame. Helios's
      // picker only offers same-course runs, but `--ghost` on the command line
      // and the browser dev loop do not go through it.
      if (manifest.track && this.trackId && manifest.track !== this.trackId) {
        throw new Error(`that run is on ${manifest.trackName ?? manifest.track}, not this course`);
      }
      const g = new Replay(manifest, parseTelemetry(telemetry));
      if (!g.rows) throw new Error("the ghost run has no telemetry");
      g.runId = runId;
      this.ghost = g;
      // Names the ghost on the panel, with the lap it is compared on.
      this.rebuildSectorSync();
    } catch (err) {
      console.error("could not load the ghost", err);
      this.ghost = null;
      this.replayPanel?.setGhost(null);
      this.rebuildSectorSync();
      this.timing?.say("GHOST NOT LOADED", 2.5, "alert");
    }
  }

  /**
   * Close the replay.
   *
   * Where "close" goes depends on how the window got here. Opened from the
   * sim's own Runs tab, it goes back to the launch screen. But when HELIOS
   * launched it with `--replay`, this window exists only to watch that one run
   * -- the user came from the Runs table in another app, and dropping them on
   * a launch screen they never asked for means closing a second window to get
   * back to where they were. So that case closes the window, which puts Helios
   * back in front.
   */
  exitReplay({ keepMenu = false } = {}) {
    if (!this.replay && !this.replayPanel) return;
    if (!keepMenu && this.launchedForReplay) {
      this.closeWindow();
      return;
    }
    this.replay = null;
    this.ghost = null;
    this.replayFocus = null;
    this.sectorSync = null;
    this.ghostLapChoice = null;
    this.replayPanel?.destroy();
    this.replayPanel = null;
    this.dom.replayOverlay.hidden = true;
    // Quiet until a drive starts it again (`enterSim` re-enables it).
    this.audio.setEnabled(false);
    if (!keepMenu) {
      this.dom.menu.hidden = false;
      this.started = false;
      this.dom.startBtn.textContent = "Start engine";
      this.dom.restartBtn.hidden = true;
      this.hud.clear();
      refreshRuns();
    }
  }

  /**
   * Ask the shell to close. Falls back to leaving the replay on screen in a
   * browser, where there is no window to close and `window.close()` on a page
   * the script did not open is a no-op.
   */
  closeWindow() {
    if (!isDesktop) {
      this.exitReplay({ keepMenu: true });
      this.dom.menu.hidden = false;
      this.started = false;
      return;
    }
    closeAppWindow();
  }

  /** True while a recorded run is on screen. */
  get replaying() { return !!this.replay; }

  /** The camera the replay is being watched from, by name. */
  cameraName() { return CAMERAS[this.cameraIndex].name; }

  /**
   * One replay frame: advance the playback clock, then write the sampled
   * state into exactly the fields the renderer and the HUD already read. That
   * is the whole trick -- nothing downstream knows it is watching a recording.
   */
  replayFrame(dt) {
    const r = this.replay;
    if (!r) return;
    r.advance(dt);
    this.applyReplayFrame();
    this.replayPanel?.paint(dt);
    // Paused or scrubbing, the engine holds its breath rather than droning
    // at whatever the frozen frame says.
    this.audio.setRunning(r.playing && !document.hidden);
    if (r.playing) this.audio.update(this.replayAudioState(), dt * (r.rate ?? 1));
  }

  applyReplayFrame() {
    const r = this.replay;
    if (!r) return;
    const s = r.readSample();
    const car = this.car;
    car.X = s.x;
    car.Y = s.y;
    car.psi = s.yawRad;
    car.delta = s.steerRad;
    car.u = r.value("sim.vel_long");
    car.v = r.value("sim.vel_lat");
    car.wF = (r.value("drivetrain.wheel_speed_fl") * Math.PI * 2) / 60;
    // The JS model's `wR` is a getter over the two rear wheel states (the
    // differential lives between them), so it has to be written through those;
    // the native car has a plain `wR`.
    const wRL = (r.value("drivetrain.wheel_speed_rl") * Math.PI * 2) / 60;
    const wRR = (r.value("drivetrain.wheel_speed_rr") * Math.PI * 2) / 60;
    if ("wRL" in car) { car.wRL = wRL; car.wRR = wRR; } else { car.wR = (wRL + wRR) / 2; }
    this.spinFront = s.spinFront;
    this.spinRear = s.spinRear;
    this.camRoll = s.rollRad;
    this.camPitch = s.pitchRad;
    // The head is a filter on lateral and longitudinal g, and the log has
    // both: recompute rather than record it, so a change to how the driver's
    // head moves shows up in old runs too.
    const ay = r.value("imu.lat_g");
    const ax = r.value("imu.long_g");
    this.headLong = -ax * SDM26.headLongMPerG;
    this.bumpPhase += (this.lastDt ?? 1 / 60) * (2 + Math.abs(car.u) * 0.55);
    // The car's own dash, from the log rather than from a live session that
    // ended twenty minutes ago.
    this.paintDash(this.replayDashState());

    // The telemetry the HUD reads. Only what it draws is filled in; the rest
    // of the object keeps whatever the last live run left, which nothing on
    // screen looks at during a replay.
    const tel = car.telemetry;
    tel.axG = ax;
    tel.ayG = ay;
    tel.balance = r.value("sim.balance");
    tel.yawRateDegS = r.value("imu.yaw_rate");
    tel.bodySlipDeg = r.value("sim.body_slip_deg");
    tel.utilF = r.value("sim.util_front");
    tel.utilR = r.value("sim.util_rear");
    // For the skid marks, which a replay lays down exactly as a drive does.
    tel.kappaF = r.value("sim.kappa_front");
    tel.kappaR = r.value("sim.kappa_rear");

    this.pedal = r.value("engine.aps") / 100;
    this.plate = r.value("engine.tps") / 100;
    this.brakeApplied = r.value("brake.driver_load") / 100;

    // The g-g trail is the last couple of seconds of the run being watched,
    // rebuilt on a seek so scrubbing backwards does not leave a stale smear.
    this.ggTrail.length = 0;
    for (let k = 24; k >= 0; k--) {
      const tt = r.t - k * 0.08;
      if (tt < 0) continue;
      this.ggTrail.push({ ax: r.value("imu.long_g", tt), ay: r.value("imu.lat_g", tt) });
    }
  }

  /**
   * The ghost's pose for the renderer.
   *
   * Placed by TIME into the lap, not by distance. Distance is the right axis
   * for the gap NUMBER -- "how long had each car taken to get here" is the
   * only comparison that survives two different lines -- but it is the wrong
   * one for the car you can see: it pins the ghost alongside you all lap and
   * the only thing a driver learns is that both cars went the same way round.
   * On the clock the ghost pulls away where it was quicker and falls back
   * where it was not, which is the whole reason to draw it.
   */
  ghostPose() {
    const g = this.ghost;
    const r = this.replay;
    if (!g || !r) return null;
    // Sector mode: both cars cross the sector boundary at the same instant,
    // so what the ghost does from there is what happened inside the sector
    // and not what the sectors before it were worth. Only inside the sync
    // window; everywhere else it is placed from the lap start as below.
    const synced = ghostClockAt(this.sectorSync, r.t);
    if (synced != null) return this.ghostPoseAt(g, synced);
    const mine = r.lapAt();
    // The lap a launcher named (`--ghost-lap`), else the best as always.
    const theirs = this.ghostLapChoice ?? g.bestLap ?? g.laps[0];
    // `lapAt` is null in two places, and the absolute replay clock is wrong in
    // both. During STAGING -- however long the driver sat waiting for green --
    // it put the ghost that many seconds into its own lap, so it drove off
    // while the watched car stood still and then snapped back on the flag. In
    // the one-frame gap BETWEEN laps it jumped to the whole elapsed time of
    // the run, which runs past the ghost's duration and made the ghost vanish
    // for a frame at every lap boundary.
    //
    // Before the first lap the honest answer is "the ghost has not started
    // either"; between laps it is "carry on from where the last lap left off".
    let into;
    if (mine) into = r.t - (mine.startedAtS ?? 0);
    else if (r.laps.length && r.t < (r.laps[0].startedAtS ?? 0)) into = 0;
    else into = this._lastGhostInto ?? 0;
    this._lastGhostInto = into;
    const t = theirs ? (theirs.startedAtS ?? 0) + into : into;
    return this.ghostPoseAt(g, t);
  }

  /** The ghost drawn at its own run time `t`. */
  ghostPoseAt(g, t) {
    if (t > g.duration + 0.5) return null;   // the ghost's run has ended
    g.seek(Math.min(t, g.duration));
    const gs = g.readSample();
    // Drawn even on top of the live car: it is translucent now, and two laps
    // by one driver overlap for most of a lap. Hiding it inside a car's
    // length was most of why "the ghost does not work".
    return {
      x: gs.x, y: gs.y, psi: gs.yawRad,
      rollRad: gs.rollRad, pitchRad: gs.pitchRad,
      steerRad: gs.steerRad, spinFront: gs.spinFront, spinRear: gs.spinRear,
      cgHeight: SDM26.cgHeightM,
      color: [0.24, 0.62, 0.95], tint: 0.8,
    };
  }

  /**
   * The car has crossed the autocross finish line.
   *
   * Two things happen, in this order and a couple of seconds apart:
   *
   *   1. The run is banked on THIS frame, at the bottom of `update` once the
   *      log has taken the finishing step. The timed run ended at the line,
   *      so the log ends at the line too -- whatever the car does rolling to
   *      a stop is not part of it, and a driver who then quits out must
   *      still find their telemetry.
   *   2. The card comes up after a short roll-out. Freezing the car the
   *      instant the nose crosses is how you lose the only moment the driver
   *      wanted -- seeing FINISH and their time while still braking. Two
   *      seconds is enough to read it and not enough to get bored.
   */
  onRunFinished() {
    this.finishRun = this.timing.laps[this.timing.laps.length - 1] ?? null;
    // Captured by the lap hook a moment ago; see `installLapHooks`.
    this.finishSectors = this.lapSectors ?? [];
    this.finishSectorCones = this.lapSectorCones ?? [];
    this.finishBestBefore = this.prevBestSectors ?? [];
    // The save itself -- `finishSave`, `notSavedNote` -- is set at the end of
    // `update`, once the log has its finishing row. Nothing reads either
    // before the card comes up, two seconds from now.
    this.finishSave = null;
    this.notSavedNote = null;
    this.finishAt = this.clock + FINISH_ROLLOUT_S;
  }

  /** The end-of-run card: the score, and every way out of the run. */
  showFinishMenu() {
    this.finishAt = null;
    if (this.finished) return;
    this.finished = true;
    // Which card this is. The save below lands asynchronously, and `finished`
    // alone is true of ANY card -- so a slow write (the runs directory can be
    // a network share) could land while the NEXT run's card was up and point
    // Watch at the previous run.
    const token = ++this._finishToken;
    const d = this.dom;
    const entry = this.finishRun;
    d.finishHead.textContent =
      `${this.track?.name ?? ""}${this.driverName ? `, ${this.driverName}` : ""}`;

    // The score, laid out the way the scoring sheet is: what you drove, what
    // it cost, what it counts as.
    const rows = [];
    const row = (k, v, cls = "") => rows.push(
      `<span class="k${cls ? " " + cls : ""}">${k}</span><span class="v">${v}</span>`,
    );
    if (entry) {
      const pen = conePenaltyFor(this.track);
      if (entry.right != null) {
        // The skidpad: two timed laps, averaged (D.10.4.1).
        row("Right (timed)", fmt(entry.right));
        row("Left (timed)", fmt(entry.left));
        row("Average", fmt(entry.raw));
      } else {
        row("Raw time", fmt(entry.raw));
      }
      if (entry.cones > 0) {
        rows.push('<span class="k">Cones</span>');
        rows.push(`<span class="v pen">${entry.cones} x ${pen.toFixed(3)} = +${(entry.cones * pen).toFixed(3)}</span>`);
      }
      if (entry.off > 0) {
        rows.push('<span class="k">Off course</span>');
        rows.push(`<span class="v pen">${entry.off}</span>`);
      }
      rows.push('<span class="rule"></span>');
      if (entry.valid === false) {
        // No time, and say why rather than showing a number that does not
        // count. The figure the rulebook would have given is worth knowing.
        rows.push('<span class="k total">Scored</span>');
        if (this.track?.scoring?.kind === "skidpad") {
          // No +20 s on the skidpad: an off course, or the wrong laps, is a
          // DNF under the rulebook too (D.10.3.2, D.10.3.3).
          rows.push(`<span class="v total pen">DNF, ${entry.off > 0 ? "off course" : "timed laps not run"}</span>`);
        } else if (this.track?.scoring?.kind === "accel") {
          // Nor on accel: an off course there is a DNF (D.9.3), not +20 s.
          rows.push('<span class="v total pen">DNF, off course</span>');
        } else {
          rows.push('<span class="v total pen">No time, off course</span>');
          const fsae = entry.raw + entry.cones * pen
            + entry.off * FSAE_OFF_COURSE_PENALTY_S;
          rows.push('<span class="k">Under FSAE +20s</span>');
          rows.push(`<span class="v">${fmt(fsae)}</span>`);
        }
      } else {
        rows.push('<span class="k total">Scored</span>');
        rows.push(`<span class="v total">${fmt(entry.total)}</span>`);
      }

      // The sectors this run was scored on, against the best each has ever
      // been driven. For a team working out where a lap went, this is the
      // most useful thing on the screen -- and it was being computed and then
      // thrown away the moment the card appeared.
      const splits = this.finishSectors ?? [];
      if (splits.length > 1) {
        rows.push('<span class="rule"></span>');
        for (let i = 0; i < splits.length; i++) {
          const v = splits[i];
          if (v == null) {
            rows.push(`<span class="k">S${i + 1}</span><span class="v">--.---</span>`);
            continue;
          }
          // Against the best as it stood BEFORE this lap: a sector that just
          // set the best is its own reference and would always read +0.000.
          // And "best" only on a lap that counted -- see `sectorVerdict`.
          // Scored, cones included, because the bests are: the time shown is
          // the one the sector competes with, and the cones say why.
          const hit = this.finishSectorCones?.[i] ?? 0;
          const scored = penalisedSector(v, hit, pen);
          const verdict = sectorVerdict(scored, this.finishBestBefore[i], entry.valid !== false);
          let tag;
          if (verdict.best) tag = '<span class="v" style="color:var(--gold)">Best</span>';
          else if (verdict.delta == null) tag = '<span class="v"></span>';
          else if (verdict.delta > 0) tag = `<span class="v pen">+${verdict.delta.toFixed(3)}</span>`;
          else tag = `<span class="v">${verdict.delta.toFixed(3)}</span>`;
          const coneNote = hit > 0 ? `  (${hit} cone${hit === 1 ? "" : "s"})` : "";
          rows.push(`<span class="k">S${i + 1}  ${fmt(scored)}${coneNote}</span>${tag}`);
        }
      }
      const best = this.timing.best;
      if (best && best !== entry) {
        row("Best this session", fmt(best.total));
      }
    } else {
      row("Result", "not scored");
    }
    d.finishStats.innerHTML = rows.join("");
    this._offerReplay(token, !!entry);

    d.finishMenu.hidden = false;
    this.setPaused(true);
    // So Enter and Space do the obvious thing, and Tab walks the card.
    d.finishAgain.focus();
  }

  hideFinishMenu() {
    this.finishAt = null;
    if (!this.finished) return;
    this.finished = false;
    this.finishRunId = null;
    this.dom.finishMenu.hidden = true;
    // A session card borrows this DOM; put it back for the next finish.
    document.getElementById("finishTitle").textContent = "Run complete";
    document.getElementById("finishRoll").hidden = false;
  }

  /**
   * End a lapped session and show its lap table.
   *
   * Autocross ends itself at the line and gets a card. Endurance and the
   * venue never end, so a driver who was done had only Home: no lap table,
   * no theoretical best, no offer to watch it back. This is the same card
   * with the session's laps on it, and the run is banked exactly as an
   * autocross run is.
   */
  endSession() {
    if (!this.timing || !this.track?.closed) return;
    const t = this.timing;
    const laps = t.laps.slice();
    const best = t.best;
    const bestSectors = t.bestSectors.slice();
    const rec = this.recorder;
    this.notSavedNote = rec && !rec.worthSaving ? rec.notSavedReason : null;
    this.finishSave = this.endRun("ended");
    this.dom.pauseMenu.hidden = true;
    this.finishAt = null;
    if (this.finished) return;
    this.finished = true;
    const token = ++this._finishToken;
    const d = this.dom;
    document.getElementById("finishTitle").textContent = "Session over";
    d.finishHead.textContent =
      `${this.track?.name ?? ""}${this.driverName ? `, ${this.driverName}` : ""}` +
      `, ${laps.length} lap${laps.length === 1 ? "" : "s"}`;
    const rows = [];
    for (const lap of laps) {
      const tag = lap.valid === false ? '<span class="v pen">off course</span>'
        : lap === best ? '<span class="v" style="color:var(--gold)">Best</span>'
        : lap.cones > 0 ? `<span class="v pen">${lap.cones} cone${lap.cones === 1 ? "" : "s"}</span>`
        : '<span class="v"></span>';
      rows.push(`<span class="k">L${lap.lap}  ${fmt(lap.total)}</span>${tag}`);
    }
    if (laps.length) rows.push('<span class="rule"></span>');
    if (best) {
      rows.push('<span class="k total">Best</span>');
      rows.push(`<span class="v total">${fmt(best.total)}</span>`);
    } else {
      rows.push('<span class="k total">Best</span>');
      rows.push('<span class="v total pen">No valid lap</span>');
    }
    const sectors = this.track.sectors?.length ? this.track.sectors.length + 1 : 0;
    if (sectors && bestSectors.length === sectors && bestSectors.every((v) => v != null)) {
      const theo = bestSectors.reduce((a, b) => a + b, 0);
      rows.push('<span class="k">Theoretical</span>');
      rows.push(`<span class="v">${fmt(theo)}</span>`);
      rows.push(`<span class="k">Best sectors</span><span class="v">${bestSectors.map(fmt).join("  ")}</span>`);
    }
    d.finishStats.innerHTML = rows.join("");
    // "Keep driving" makes no sense once the run is banked: the drive would
    // be unrecorded until the next restart.
    document.getElementById("finishRoll").hidden = true;
    this._offerReplay(token, laps.length > 0);
    d.finishMenu.hidden = false;
    this.setPaused(true);
    d.finishAgain.focus();
  }

  /**
   * Show "Watch the replay" once the run is actually on disk, and only when
   * there was something worth saving -- a lap that was never written cannot
   * be watched, and a button that errors is worse than no button.
   */
  _offerReplay(token, hadLap) {
    const d = this.dom;
    d.finishWatch.hidden = true;
    const save = this.finishSave;
    if (save) {
      save.then((res) => {
        if (res?.runId && this._finishToken === token) {
          this.finishRunId = res.runId;
          d.finishWatch.hidden = false;
        }
      }).catch(() => { /* the save already reported itself */ });
    } else if (hadLap) {
      // There was a lap but nothing was written. Say so on the card rather
      // than leaving a button quietly missing.
      d.finishStats.insertAdjacentHTML("beforeend",
        `<span class="k">Replay</span><span class="v">${this.notSavedNote ?? "not saved"}</span>`);
    }
  }

  /**
   * Hand the rig's latest reading of the wheel to the input layer.
   *
   * This used to live inside `update`, which only runs while somebody is
   * DRIVING -- and the settings panel is on the home screen, where it does
   * not. On a desktop rig the wheel is acquired natively, so the Gamepad API
   * cannot see it at all and `Input.pad()` has nothing but this to go on.
   * The result was a bindings panel that could not see the wheel: the axis
   * monitor read "(no device)", sweeping a pedal detected nothing, and
   * clicking a device cell waited for a button press that could never
   * arrive. Every control on a wheel was unbindable, which is the one place
   * rebinding actually matters -- a wheel's mapping is never standard.
   *
   * Worse when the driver HAD driven and come back: `nativeDevice` then held
   * a frozen snapshot from the last frame of the run, so the monitor showed
   * plausible unchanging numbers rather than an honest "nothing here".
   */
  syncNativeInput() {
    if (!this.car?.native) return;
    this.input.nativeDevice = this.car.device;
    if (this.rigState.wheelName) this.input.nativeName = this.rigState.wheelName;
    // Everything the rig is reading, base first. What the settings panel uses
    // to tell a driver their pedals are on a device of their own.
    this.input.nativeDeviceNames = this.rigState.deviceNames ?? [];
  }

  /** Keep the rig informed while nothing is being driven. */
  holdNative() {
    if (!this.car?.native) return;
    this.car.hold();
    // The panel is live while the game is not, so the device reading has to
    // keep coming even though nothing is being driven.
    this.syncNativeInput();
  }

  /**
   * Write the driver's actual bindings into the cards' key chips.
   *
   * The chips used to be typed into the HTML, which was fine while the keys
   * were fixed and became a lie the moment they were rebindable: a card that
   * says "Esc" to somebody who moved pause to a paddle is worse than a card
   * with no hint at all. `data-key` on a chip names the action; the rest is
   * whatever that action is bound to now.
   */
  syncMenuKeys() {
    const prof = this.input?.profile ?? {};
    const K = prof.keys ?? {};
    for (const el of document.querySelectorAll("[data-key]")) {
      const codes = K[el.dataset.key] ?? [];
      // Only the first: the chip is a reminder, not the binding table. The
      // device's button beside it, when the driver is on one -- a card that
      // only names keys is no use to somebody holding a pad.
      const parts = [];
      // `data-key-label` names the key the CARD answers to when it is not
      // the action's own (the finish card's Enter for "Run it again").
      if (el.dataset.keyLabel) parts.push(el.dataset.keyLabel);
      else if (codes.length) parts.push(keyLabel(codes[0]));
      const dev = deviceButtonName(prof, el.dataset.key);
      if (dev) parts.push(dev);
      el.textContent = parts.join(" / ");
    }

    // The pad hints, from what the menu navigation actually reads (input.js
    // `menu`): the d-pad slots move, launch accepts, reset backs out, the
    // shift paddles switch tabs and pause starts the engine.
    const dev = (slot) => deviceButtonName(prof, slot);
    const up = dev("dpadUp"), down = dev("dpadDown");
    const family = (a, b) => {
      const m = /^(D-pad|Hat(?: \d+)?|Dev \d+ Hat(?: \d+)?)\b/.exec(a);
      return m && b.startsWith(m[1]) ? m[1] : a && b ? `${a}/${b}` : "";
    };
    const move = family(up, down) || "D-pad";
    const accept = dev("launch") || "A";
    const back = dev("reset") || "B";
    const start = dev("pause") || "Menu";
    const prev = dev("downshift"), next = dev("upshift");
    const tabsHint = prev && next ? `${prev}/${next} switch tabs` : "bumpers switch tabs";
    const hints = {
      pause: `${move} moves, ${accept} selects, ${back} resumes`,
      finish: `${move} moves, ${accept} selects, ${back} keeps driving`,
      menu: `On the device: ${start} starts the engine, ${tabsHint}, ${move} moves, ${accept} selects.`,
    };
    for (const el of document.querySelectorAll("[data-pad-hint]")) {
      el.textContent = hints[el.dataset.padHint] ?? el.textContent;
    }
    const menuHint = document.getElementById("menuKeysHint");
    if (menuHint) {
      const esc = (t) => String(t).replace(/[&<>]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;" }[c]));
      const either = (action) => {
        const k = K[action]?.[0] ? keyLabel(K[action][0]) : "";
        const d = dev(action);
        return [d, k].filter(Boolean).map((x) => `<kbd>${esc(x)}</kbd>`).join(" or ") || "<kbd>-</kbd>";
      };
      menuHint.innerHTML = `${either("pause")} pauses, ${either("home")} comes back here`;
    }
  }

  setPaused(on) {
    if (!on && this.paused) this.resumedAt = performance.now();
    this.paused = on;
    if (on) this.syncMenuKeys();
    // Leaving the pause also leaves the finish card: Esc means "back to the
    // car" from either of them, and the run is over either way.
    if (!on) this.hideFinishMenu();
    this.dom.pauseMenu.hidden = !on || this.finished;
    if (!this.dom.pauseMenu.hidden) {
      // The card's settings rows show the live values; see boot.
      this.refreshPauseCard?.();
      // Focus lands on Resume so Enter and the pad's A do the obvious thing.
      document.getElementById("pauseResume")?.focus();
    }
    // A paused engine is silent, not frozen at the last operating point.
    this.audio.setRunning(!on);
    this.input.driving = this.driving;
    this.syncPointer();
  }

  /**
   * Mouse steering wants the pointer captured while driving (movementX keeps
   * coming at the window edge, and the cursor is out of the way) and
   * released the moment a menu is up.
   */
  syncPointer() {
    // The staging card is a mouse target, so the pointer stays free while it
    // is up. Without this a mouse-steering driver can see the card and not
    // click it, which is worse than not showing it at all.
    const want = this.driving && !this.stagingUp && !!this.input.profile.mouse?.enabled;
    const locked = document.pointerLockElement === this.dom.gl;
    try {
      if (want && !locked) this.dom.gl.requestPointerLock?.()?.catch?.(() => { /* too soon after Esc: a click takes it again */ });
      else if (!want && locked) document.exitPointerLock?.();
    } catch { /* not available (some webviews); movementX still works unlocked */ }
    this.dom.gl.style.cursor = want ? "none" : "";
  }

  /**
   * The staging card: up from the moment a run is armed until the car rolls
   * and the flag goes green, and up again on the next restart.
   *
   * This is where the card matters most, and for an autostart driver
   * (`--autostart`, or Helios launching the rig straight into a run) it is
   * the ONLY place a setup is ever shown -- they never see the launch screen.
   * Toggled on change rather than every frame: `hidden` is a style write and
   * this runs at 60 Hz.
   */
  syncStagingCard() {
    const el = this.dom.stagingSetup;
    if (!el) return;
    const show = !!(this.started && this.dom.menu.hidden && !this.paused && !this.replay
      && !this.etcEditor?.isOpen && this.timing?.state === "staged");
    if (show === this.stagingUp) return;
    this.stagingUp = show;
    el.hidden = !show;
    if (show) {
      this.onStagingShown?.();
    } else {
      // Green: hand the keyboard back to the car. A number field still
      // focused would swallow the throttle.
      const active = document.activeElement;
      if (active && el.contains(active)) active.blur();
    }
    this.syncPointer();
  }

  /** True while the driver is actually in the run (not menu, pause, editor). */
  get driving() {
    if (this.replay) return false;
    return this.started && this.dom.menu.hidden && !this.paused && !this.etcEditor.isOpen;
  }
}

// ------------------------------------------------------------------- boot ---

const dom = {
  gl: document.getElementById("scene"),
  hud: document.getElementById("hud"),
  menu: document.getElementById("menu"),
  startBtn: document.getElementById("start"),
  trackSel: document.getElementById("track"),
  seedRow: document.getElementById("seedRow"),
  seed: document.getElementById("seed"),
  seedNew: document.getElementById("seedNew"),
  courseNote: document.getElementById("courseNote"),
  tcToggle: document.getElementById("tc"),
  absToggle: document.getElementById("abs"),
  autoToggle: document.getElementById("auto"),
  audioToggle: document.getElementById("sound"),
  dashMode: document.getElementById("dashMode"),
  padStatus: document.getElementById("padStatus"),
  pauseMenu: document.getElementById("pauseMenu"),
  loadNote: document.getElementById("loadNote"),
  specs: document.getElementById("specs"),
  etcOverlay: document.getElementById("etcOverlay"),
  replayOverlay: document.getElementById("replayOverlay"),
  etcSummary: document.getElementById("etcSummary"),
  etcBtn: document.getElementById("etcBtn"),
  vehicle: document.getElementById("vehicle"),
  quickSetup: document.getElementById("quickSetup"),
  setupNow: document.getElementById("setupNow"),
  stagingSetup: document.getElementById("stagingSetup"),
  stagingSetupCard: document.getElementById("stagingSetupCard"),
  resetParams: document.getElementById("resetParams"),
  paramNote: document.getElementById("paramNote"),
  exportSetup: document.getElementById("exportSetup"),
  importSetup: document.getElementById("importSetup"),
  setupFile: document.getElementById("setupFile"),
  setupExport: document.getElementById("setupExport"),
  setupName: document.getElementById("setupName"),
  setupNotes: document.getElementById("setupNotes"),
  setupExportGo: document.getElementById("setupExportGo"),
  setupExportCancel: document.getElementById("setupExportCancel"),
  setupExportNote: document.getElementById("setupExportNote"),
  setupCard: document.getElementById("setupCard"),
  dropOverlay: document.getElementById("dropOverlay"),
  toast: document.getElementById("toast"),
  restartBtn: document.getElementById("restartBtn"),
  finishMenu: document.getElementById("finishMenu"),
  finishHead: document.getElementById("finishHead"),
  finishStats: document.getElementById("finishStats"),
  finishAgain: document.getElementById("finishAgain"),
  finishWatch: document.getElementById("finishWatch"),
  coursePlan: document.getElementById("coursePlan"),
  sCourse: document.getElementById("sCourse"),
  sCar: document.getElementById("sCar"),
  sAids: document.getElementById("sAids"),
  sEtc: document.getElementById("sEtc"),
  sControls: document.getElementById("sControls"),
  carBadge: document.getElementById("carBadge"),
  paramBadge: document.getElementById("paramBadge"),
  driverName: document.getElementById("driverName"),
  sessionName: document.getElementById("sessionName"),
  recordToggle: document.getElementById("recordToggle"),
  runsDir: document.getElementById("runsDir"),
  runsList: document.getElementById("runsList"),
  runsBadge: document.getElementById("runsBadge"),
  sDriver: document.getElementById("sDriver"),
  sRecording: document.getElementById("sRecording"),
};

// ---- the camera, remembered between launches ----------------------------
const CAMERA_KEY = "fsae-sim.camera";
function saveCameraIndex(i) {
  try { localStorage.setItem(CAMERA_KEY, String(i)); } catch { /* ignore */ }
}
function loadCameraIndex() {
  try {
    const i = Number(localStorage.getItem(CAMERA_KEY));
    // The walkaround is not a driving view; it comes back as the cockpit.
    return Number.isInteger(i) && i >= 0 && i < CAMERAS.length && !CAMERAS[i].orbit ? i : 0;
  } catch { return 0; }
}

// ---- who is driving, remembered between launches ------------------------
const DRIVER_KEY = "fsae-sim.driver";
const SESSION_KEY = "fsae-sim.session";
const RECORD_KEY = "fsae-sim.record";
const GPU_HOLD_KEY = "fsae-sim.gpuHold";
/** GPU clock hold: on by default on the desktop build, off in a browser. */
function saveGpuHold(on) {
  try { localStorage.setItem(GPU_HOLD_KEY, on ? "1" : "0"); } catch { /* ignore */ }
}
function loadGpuHold() {
  try {
    const v = localStorage.getItem(GPU_HOLD_KEY);
    return v == null ? isDesktop : v !== "0";
  } catch { return isDesktop; }
}

export function saveDriver(name) {
  try { localStorage.setItem(DRIVER_KEY, name); } catch { /* ignore */ }
}
function loadDriver() {
  try { return localStorage.getItem(DRIVER_KEY) ?? ""; } catch { return ""; }
}

/**
 * Who has driven this rig lately: `[{ name, at }]`, newest first, `at` the
 * epoch ms of the last run filed under that name. Kept locally (a run saved
 * here adds to it) and merged with the names in the run archive at boot, so
 * a shared rig can offer "who are you?" as a pick list instead of a text box
 * nobody on a wheel can type into.
 */
const RECENT_DRIVERS_KEY = "fsae-sim.recentDrivers";
const RECENT_DRIVERS_MAX = 8;
function loadRecentDrivers() {
  try {
    const v = JSON.parse(localStorage.getItem(RECENT_DRIVERS_KEY) ?? "[]");
    return Array.isArray(v) ? v.filter((d) => d && typeof d.name === "string" && Number.isFinite(d.at)) : [];
  } catch { return []; }
}
/** Merge `{name, at}` rows into the list: one row per name (case-blind), latest time wins. */
function mergeRecentDrivers(list, rows) {
  const byKey = new Map(list.map((d) => [d.name.toLowerCase(), { ...d }]));
  for (const r of rows) {
    const name = String(r.name ?? "").trim().slice(0, 64);
    if (!name || name.toLowerCase() === "unknown" || !Number.isFinite(r.at)) continue;
    const k = name.toLowerCase();
    const cur = byKey.get(k);
    if (!cur || r.at > cur.at) byKey.set(k, { name, at: r.at });
  }
  return [...byKey.values()].sort((a, b) => b.at - a.at).slice(0, RECENT_DRIVERS_MAX);
}
function saveRecentDrivers(list) {
  try { localStorage.setItem(RECENT_DRIVERS_KEY, JSON.stringify(list)); } catch { /* ignore */ }
}
/** "5 min ago", "3 h ago", "2 days ago". */
function agoText(ms) {
  const m = Math.max(0, ms) / 60000;
  if (m < 60) return `${Math.max(1, Math.round(m))} min ago`;
  const h = m / 60;
  if (h < 48) return `${Math.round(h)} h ago`;
  return `${Math.round(h / 24)} days ago`;
}
function saveSessionLabel(label) {
  try { localStorage.setItem(SESSION_KEY, label); } catch { /* ignore */ }
}
function loadSessionLabel() {
  try { return localStorage.getItem(SESSION_KEY) ?? ""; } catch { return ""; }
}
function saveRecordPref(on) {
  try { localStorage.setItem(RECORD_KEY, on ? "1" : "0"); } catch { /* ignore */ }
}
function loadRecordPref() {
  try { return localStorage.getItem(RECORD_KEY) !== "0"; } catch { return true; }
}

/** Tell the camera how much of the window the launch screen covers. */
function layoutMenu() {
  if (!game || dom.menu.hidden) return;
  // The bar is the stage's top edge, the sidebar and inspector its sides.
  const bar = document.querySelector(".topbar").getBoundingClientRect();
  game.menuInset.left = Math.max(0, bar.left / innerWidth);
  game.menuInset.right = Math.max(0, 1 - bar.right / innerWidth);
  game.menuInset.bottom = -bar.bottom / innerHeight;
}

/**
 * The course list. Drawn from the hidden select, which stays the state: the
 * launcher, the archive and the gamepad all still set and read that.
 */
function renderCourses() {
  const host = document.getElementById("courses");
  if (!host) return;
  host.innerHTML = "";
  for (const o of dom.trackSel.options) {
    const b = document.createElement("button");
    b.type = "button"; b.className = "course"; b.dataset.course = o.value;
    b.setAttribute("role", "radio");
    b.innerHTML = `<canvas aria-hidden="true"></canvas><b>${escHtml(o.textContent)}</b>`;
    b.addEventListener("click", () => {
      if (dom.trackSel.value === o.value && game?.track) return;
      dom.trackSel.value = o.value;
      dom.trackSel.dispatchEvent(new Event("change", { bubbles: true }));
    });
    b.addEventListener("keydown", (e) => {
      const next = e.key === "ArrowDown" ? b.nextElementSibling : e.key === "ArrowUp" ? b.previousElementSibling : null;
      if (next) { e.preventDefault(); next.focus(); }
    });
    host.appendChild(b);
  }
  syncCourses();
}
function syncCourses() {
  for (const b of document.querySelectorAll("#courses .course")) {
    b.setAttribute("aria-checked", b.dataset.course === dom.trackSel.value ? "true" : "false");
  }
  const o = dom.trackSel.selectedOptions[0];
  document.getElementById("courseTitle").textContent = o?.textContent ?? "";
  document.getElementById("courseSub").textContent = o?.dataset.sub ?? "";
}
/** The little maps: the fixed courses once, a random one when it is loaded. */
async function drawCourseIcons() {
  const put = (id, t) => { const c = document.querySelector(`#courses [data-course="${id}"] canvas`); if (c && t) drawCourseIcon(c, t); };
  put("skidpad", skidpad()); put("accel", accel());
  for (const t of TRACKS) if (t.url) await loadTrack(t.url).then((x) => put(t.id, x)).catch(() => {});
  await loadVenue("./data/venue-mis.json").then((x) => put("mis", x)).catch(() => {});
}

/** Tabs on the launch screen. Every pane stays in the DOM; only one shows. */
function wireTabs() {
  const tabs = [...document.querySelectorAll(".tab")];
  const panes = [...document.querySelectorAll(".pane")];
  const show = (name) => {
    for (const t of tabs) t.setAttribute("aria-selected", t.dataset.pane === name ? "true" : "false");
    for (const p of panes) p.classList.toggle("active", p.dataset.pane === name);
    layoutMenu();
  };
  for (const t of tabs) t.addEventListener("click", () => show(t.dataset.pane));
  /** The next tab along, for the bumpers and the arrow keys. */
  const step = (dir) => {
    const i = tabs.findIndex((t) => t.getAttribute("aria-selected") === "true");
    show(tabs[(Math.max(0, i) + dir + tabs.length) % tabs.length].dataset.pane);
  };
  // Left/right on a focused tab, the way a tablist is expected to work.
  for (const t of tabs) {
    t.addEventListener("keydown", (e) => {
      const dir = { ArrowRight: 1, ArrowDown: 1, ArrowLeft: -1, ArrowUp: -1 }[e.key];
      if (dir) {
        e.preventDefault();
        step(dir);
        tabs.find((x) => x.getAttribute("aria-selected") === "true")?.focus();
      }
    });
  }
  return { show, step };
}

/**
 * The session card: what the run will be, in one glance, beside Start.
 * Called after anything that changes it -- course load, an aid toggle, a
 * parameter edit, a control-profile change.
 */
/** Set at boot: the physics switches follow the parameter, whoever moved it. */
let refreshModelSwitches = () => {};

function updateSession() {
  if (!game) return;
  refreshModelSwitches();
  const esc = (v) => String(v).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));

  const t = game.track;
  if (t && dom.sCourse) {
    const detail = t.kind === "venue"
      ? `${(t.length / 1000).toFixed(2)} km oval, free roam`
      : `${t.length.toFixed(0)} m, ${t.cones.length} cones${t.closed ? ", lapped" : ", single run"}`;
    dom.sCourse.innerHTML = `<b>${esc(t.name)}</b><small>${esc(detail)}</small>`;
  }

  let changed = 0;
  for (const path of Object.keys(PARAM_DEFAULTS)) {
    // The physics model has its own switch; it is not a change to the car.
    if (path !== "vehicleModel" && Math.abs(readParam(path) - PARAM_DEFAULTS[path]) > 1e-12) changed++;
  }
  const pt = game.powertrain;
  const engine = pt ? `${pt.peakPower.powerKW.toFixed(0)} kW at ${pt.peakPower.rpm} rpm` : "";
  const illegal = modelChanges();
  dom.sCar.innerHTML = `<b>${changed ? `${changed} change${changed === 1 ? "" : "s"}` : "Standard"}</b><small>` +
    `${illegal.length ? `<span class="uncounted" title="${esc(illegal.map((c) => c.label).join(", "))}">times will not count</span>` : esc(engine)}</small>`;
  if (dom.paramBadge) dom.paramBadge.textContent = changed ? String(changed) : "";

  const aids = [];
  if (dom.tcToggle.checked) aids.push("Traction");
  if (dom.absToggle.checked) aids.push("ABS");
  if (dom.autoToggle.checked) aids.push("Auto shift");
  dom.sAids.innerHTML = aids.length
    ? `<b>${esc(aids.join(", "))}</b>`
    : `<b>None</b>`;
  if (dom.carBadge) dom.carBadge.textContent = aids.length ? String(aids.length) : "";

  if (game.etc && dom.sEtc) {
    const d = game.etc.describe();
    const name = game.etc.name === "custom" ? "Custom" : game.etc.name[0].toUpperCase() + game.etc.name.slice(1);
    dom.sEtc.innerHTML = `<b>${esc(name)}</b><small>${d.plateAtFullPedal}% at full pedal</small>`;
  }

  const profile = game.input?.settings?.active?.();
  if (profile) dom.sControls.innerHTML = `<b>${esc(profile.label.replace(/^Controller - /, ""))}</b>`;

  // What the live delta is measured against, and the archive's best on this
  // course when it is nothing yet -- the number worth chasing.
  const ref = game.deltaTimer?.describeReference();
  const sRef = document.getElementById("sReference");
  if (sRef) {
    const pb = bestOnCourse.get(game.trackId);
    sRef.innerHTML = ref
      ? `<b>${esc(ref.label ?? "reference")}</b><small class="mono">${fmt(ref.lapS)}</small>`
      : pb
        ? `<b>${fmt(pb.best)}</b><small>${esc(pb.driver)}</small>`
        : `<b>None yet</b>`;
  }

  if (dom.sDriver) {
    const from = game.launchedBy ? `<small class="changed">From Helios</small>` : "";
    // The name box lives in this row; only the notes under it are rebuilt.
    const notes = dom.sDriver.querySelector(".driver-notes");
    if (notes) {
      notes.innerHTML = (game.sessionLabel ? `<small>${esc(game.sessionLabel)}</small>` : "") + from +
        (game.driverName || !game.recording ? "" : `<small class="changed">Add a name to keep your times</small>`);
    }
    game.syncDriverUi?.();
  }
  // Recording is only worth a line here when it has gone wrong.
  if (dom.sRecording) {
    dom.sRecording.closest(".fact").hidden = !game.saveError;
    dom.sRecording.innerHTML = game.saveError ? `<b class="uncounted">${esc(game.saveError)}</b>` : "";
  }
}

/**
 * What the standard gamepad mapping calls its buttons, for the ones a
 * profile's own `labels` table does not name. Only used when the active
 * profile is a pad: on a wheel base index 12 is whatever the manufacturer
 * put there.
 */
const PAD_BUTTON_NAMES = {
  6: "LT", 7: "RT", 8: "View", 9: "Menu", 10: "L3", 11: "R3",
  12: "D-pad up", 13: "D-pad down", 14: "D-pad left", 15: "D-pad right",
};

/** What the active device calls the button an action is on, or "" if none. */
function deviceButtonName(prof, slot) {
  if (!prof || !(prof.kind === "gamepad" || prof.kind === "wheel")) return "";
  const idx = prof.buttons?.[slot];
  if (typeof idx !== "number" || idx < 0) return "";
  return prof.labels?.[slot]
    ?? (prof.kind === "gamepad" ? PAD_BUTTON_NAMES[idx] : null)
    ?? buttonLabel(idx, prof.labels, slot);
}

/**
 * The key reference on the Controls tab, built from the bindings table and
 * whatever the active profile has each control on right now.
 *
 * It used to be typed into the HTML, which was fine while the keys were
 * fixed and became a lie the moment they were rebindable -- and it had
 * drifted anyway: it named `P` for pause and never mentioned the overlay,
 * dash, launch or setup keys at all. The one table `Input` reads is the one
 * table this prints.
 */
function renderCheatsheet() {
  // Same trigger as the cards' chips and pad hints: a profile or a binding
  // changed.
  game?.syncMenuKeys?.();
  const host = document.getElementById("cheatsheet");
  if (!host || !game) return;
  const prof = game.input?.profile ?? {};
  const K = prof.keys ?? {};
  const B = prof.buttons ?? {};
  const onDevice = prof.kind === "gamepad" || prof.kind === "wheel";
  const kbd = (s) => `<kbd>${escHtml(s)}</kbd>`;
  // One span for the chips: each row is a two-column grid, and loose <kbd>s
  // would each take a cell of their own.
  const row = (chips, what) =>
    `<div><span class="k">${chips.length ? chips.join("") : '<span class="off">unbound</span>'}</span><span>${escHtml(what)}</span></div>`;

  let html = "";
  for (const group of ACTION_GROUPS) {
    html += `<h4>${escHtml(group)}</h4>`;
    for (const a of ACTIONS) {
      if (a.group !== group) continue;
      const chips = (K[a.id] ?? []).slice(0, 2).map(keyLabel).filter(Boolean).map(kbd);
      if (onDevice && !a.keysOnly) {
        const name = deviceButtonName(prof, buttonSlot(a));
        if (name) chips.push(kbd(name));
      }
      // The axes a device steers and pedals with are in the calibration
      // section above; here they only need naming.
      if (onDevice && (a.id === "steerLeft" || a.id === "steerRight")) chips.push(kbd(prof.kind === "wheel" ? "Rim" : "Left stick"));
      if (onDevice && a.id === "throttle") chips.push(kbd(prof.kind === "wheel" ? "Pedal" : "RT"));
      if (onDevice && a.id === "brake") chips.push(kbd(prof.kind === "wheel" ? "Pedal" : "LT"));
      html += row(chips, a.hold ? `${a.label} (hold)` : a.label);
    }
  }

  // Not rebindable, and not in the table: the walkaround camera's nudges are
  // the keyboard's copy of what the mouse does, and the replay transport is
  // its own little instrument.
  html += "<h4>Walkaround camera</h4>";
  html += row([kbd("Drag")], "orbit; the mouse wheel zooms; double-click toggles auto-orbit");
  html += row([kbd(", ."), kbd("G F"), kbd("' ;")], "orbit, raise, zoom");
  html += "<h4>Replay</h4>";
  html += row([kbd("Space")], "play / pause");
  html += row([kbd("← →")], "back / forward 1 s; with Shift, 0.1 s");
  html += row([kbd(", .")], "one sample back / forward (10 ms)");
  html += row([kbd("↑ ↓")], "faster / slower");
  html += row([kbd("Home"), kbd("End")], "start / end of the run");
  html += row([kbd("L")], "jump to the best lap");
  html += row([kbd("C"), kbd("T")], "camera, traces");
  html += row([kbd("Tab"), kbd("Esc")], "hide the overlay, close the replay");
  html += "<h4>Window</h4>";
  html += row([kbd("F11")], "fullscreen");
  host.innerHTML = html;
}

const PARAM_KEY = "fsae-sim.params";

/** Persist only what differs from as-shipped, so defaults can move later. */
function saveParams() {
  try {
    const diff = {};
    for (const path of Object.keys(PARAM_DEFAULTS)) {
      const v = readParam(path);
      if (Math.abs(v - PARAM_DEFAULTS[path]) > 1e-12) diff[path] = v;
    }
    localStorage.setItem(PARAM_KEY, JSON.stringify(diff));
  } catch { /* ignore */ }
}

function loadParams() {
  try {
    const raw = localStorage.getItem(PARAM_KEY);
    if (!raw) return 0;
    const diff = JSON.parse(raw);
    let n = 0;
    for (const [path, v] of Object.entries(diff)) {
      if (path in PARAM_DEFAULTS && Number.isFinite(v)) { writeParam(path, v); n++; }
    }
    return n;
  } catch { return 0; }
}

// ---- toast: a short line at the bottom of the launch screen ---------------
let toastTimer = 0;
function toast(text, { error = false, ms = 2800, action = null } = {}) {
  const el = dom.toast;
  if (!el) return;
  el.textContent = text;
  // An optional button (Undo): the toast takes the pointer only while it has one.
  el.classList.toggle("has-action", !!action);
  if (action) {
    const b = document.createElement("button");
    b.type = "button";
    b.className = "secondary toast-action";
    b.textContent = action.label;
    b.addEventListener("click", () => {
      el.classList.remove("show", "has-action");
      clearTimeout(toastTimer);
      action.run();
    });
    el.append(" ", b);
  }
  el.classList.toggle("error", error);
  el.classList.add("show");
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => el.classList.remove("show", "has-action"), ms);
}

function downloadText(name, text, mime) {
  try {
    const url = URL.createObjectURL(new Blob([text], { type: mime }));
    const a = document.createElement("a");
    a.href = url;
    a.download = name;
    a.click();
    setTimeout(() => URL.revokeObjectURL(url), 10000);
  } catch (err) {
    console.warn("could not download", name, err);
  }
}

// ---- setup files: export, import, drag-and-drop, double-click -------------
//
// The file itself is `src/vehicle/setupFile.js`. This is the surface: the
// Setup toolbar on the Vehicle tab, the summary card an import opens, the
// drop target the whole window is, and the `--setup` launch option.
//
// An import never applies silently. The card shows what would change against
// as-shipped and waits for Apply, because the next thing that happens is a
// run recorded against these numbers.

function wireSetupFiles(tabs, onParamChange) {
  const esc = (v) => String(v).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));

  let pending = null;   // {meta, values, warnings} waiting on Apply

  const isoDay = () => new Date().toISOString().slice(0, 10);
  const defaultName = () => {
    const who = (game?.driverName || "").trim();
    const where = game?.track?.name || game?.trackId || "";
    return [who, where, isoDay()].filter(Boolean).join(" ");
  };

  // ---- export -----------------------------------------------------------
  const closeExport = () => { dom.setupExport.hidden = true; dom.setupExportNote.textContent = ""; };
  dom.exportSetup.addEventListener("click", () => {
    hideCard();
    dom.setupExport.hidden = false;
    if (!dom.setupName.value.trim()) dom.setupName.value = defaultName();
    dom.setupName.focus();
    dom.setupName.select();
  });
  dom.setupExportCancel.addEventListener("click", closeExport);
  dom.setupName.addEventListener("keydown", (e) => {
    if (e.key === "Enter") { e.preventDefault(); dom.setupExportGo.click(); }
    if (e.key === "Escape") closeExport();
  });
  dom.setupExportGo.addEventListener("click", async () => {
    const name = dom.setupName.value.trim() || defaultName();
    const text = serializeSetup({
      name,
      author: game?.driverName || "",
      notes: dom.setupNotes.value,
      track: game?.trackId ?? null,
      simVersion: SIM_VERSION,
    });
    const file = setupFilename(name);
    if (isDesktop) {
      try {
        const saved = await saveSetupFile(file, text);
        if (saved?.path) {
          dom.setupExportNote.textContent = `Saved ${saved.path}`;
          toast(`Setup '${name}' saved to ${saved.path}`, { ms: 5000 });
          return;
        }
      } catch (err) {
        console.warn("native setup save failed, downloading instead", err);
      }
    }
    downloadText(file, text, SETUP_MIME);
    dom.setupExportNote.textContent = `Downloaded ${file}`;
    toast(`Setup '${name}' exported as ${file}`);
  });

  // ---- import: file picker, drag-and-drop, launch option ----------------
  dom.importSetup.addEventListener("click", () => { dom.setupFile.value = ""; dom.setupFile.click(); });
  dom.setupFile.addEventListener("change", () => {
    const f = dom.setupFile.files?.[0];
    if (f) openFile(f);
  });

  async function openFile(file) {
    try {
      openText(await file.text(), file.name);
    } catch (err) {
      toast(`Could not read ${file.name}: ${err.message ?? err}`, { error: true });
    }
  }

  /** Parse setup text and show the card (or say why not). */
  function openText(text, sourceName = "") {
    let parsed;
    try {
      parsed = parseSetup(text);
    } catch (err) {
      const what = sourceName ? `${sourceName}: ` : "";
      toast(`${what}${err.message ?? err}`, { error: true, ms: 5000 });
      return false;
    }
    showCard(parsed, sourceName);
    return true;
  }

  /** A path from `--setup`, a double-click, or a native drop. */
  async function openPath(path) {
    if (!path) return false;
    const name = String(path).split(/[\\/]/).pop();
    try {
      const text = isDesktop
        ? await readSetupFile(String(path))
        : await fetch(String(path)).then((r) => { if (!r.ok) throw new Error(`${r.status} ${r.statusText}`); return r.text(); });
      return openText(text, name);
    } catch (err) {
      toast(`Could not open ${name}: ${err.message ?? err}`, { error: true, ms: 5000 });
      return false;
    }
  }

  // The whole window is a drop target, in the browser via the DOM and on the
  // desktop via Tauri's own events (see desktop.js). Depth-counted so the
  // overlay does not flicker as the drag crosses child elements.
  let dragDepth = 0;
  const showOverlay = (on) => {
    dom.dropOverlay.classList.toggle("show", on);
    if (!on) dragDepth = 0;
  };
  const looksLikeSetup = (name) => String(name ?? "").toLowerCase().endsWith(SETUP_EXT);
  const hasFiles = (e) => [...(e.dataTransfer?.types ?? [])].includes("Files");
  document.addEventListener("dragenter", (e) => {
    if (!hasFiles(e)) return;
    e.preventDefault();
    if (dragDepth++ === 0) showOverlay(true);
  });
  document.addEventListener("dragover", (e) => {
    if (!hasFiles(e)) return;
    e.preventDefault();
    e.dataTransfer.dropEffect = "copy";
  });
  document.addEventListener("dragleave", (e) => {
    if (!hasFiles(e)) return;
    if (--dragDepth <= 0) showOverlay(false);
  });
  document.addEventListener("drop", (e) => {
    if (!hasFiles(e)) return;
    e.preventDefault();
    showOverlay(false);
    const files = [...(e.dataTransfer?.files ?? [])];
    const file = files.find((f) => looksLikeSetup(f.name)) ?? files[0];
    if (file) openFile(file);
  });
  onFileDrop({
    enter: () => showOverlay(true),
    leave: () => showOverlay(false),
    drop: (paths) => {
      showOverlay(false);
      const path = paths.find(looksLikeSetup);
      if (path) openPath(path);
      else if (paths.length) toast(`Not a setup file: ${String(paths[0]).split(/[\\/]/).pop()}`, { error: true });
    },
  });

  // ---- the summary card ---------------------------------------------------
  function hideCard() {
    pending = null;
    dom.setupCard.hidden = true;
    dom.setupCard.innerHTML = "";
  }

  function showCard(parsed, sourceName) {
    pending = parsed;
    closeExport();
    const { meta, values, warnings } = parsed;
    const changes = diffSetup(values);
    const when = meta.created ? new Date(meta.created) : null;
    const whenText = when && !Number.isNaN(when.getTime())
      ? when.toLocaleString(undefined, { dateStyle: "medium", timeStyle: "short" })
      : (meta.created || "");
    const trackName = meta.track ? (trackSpec(meta.track)?.label ?? meta.track) : "";
    const metaBits = [
      meta.author ? `by ${meta.author}` : "",
      whenText,
      trackName,
      meta.simVersion ? `sim ${meta.simVersion}` : "",
      sourceName,
    ].filter(Boolean).map(esc).join("  &middot;  ");

    const rows = changes.map((c) => `
      <tr>
        <td>${esc(c.label)}</td>
        <td class="v">${esc(c.fromText)}<span>${esc(c.unit)}</span></td>
        <td class="arrow">&rarr;</td>
        <td class="v to">${esc(c.toText)}<span>${esc(c.unit)}</span></td>
      </tr>`).join("");

    dom.setupCard.innerHTML = `
      <div class="head">${markSvg}
        <div>
          <h4>${esc(meta.name)}</h4>
          <div class="meta">${metaBits}</div>
        </div>
      </div>
      ${meta.notes ? `<p class="notes">${esc(meta.notes)}</p>` : ""}
      ${warnings.length ? `<ul class="warn-list">${warnings.map((w) => `<li>${esc(w)}</li>`).join("")}</ul>` : ""}
      ${changes.length
        ? `<table class="changes"><tbody>${rows}</tbody></table>
           <p class="same">${changes.length} parameter${changes.length === 1 ? "" : "s"} differ${changes.length === 1 ? "s" : ""} from as-shipped; the other ${Object.keys(values).length - changes.length} match.</p>`
        : `<p class="same">Every parameter in this setup is at its as-shipped value.</p>`}
      <div class="actions">
        <button class="primary" id="setupApply">Apply</button>
        <button class="secondary" id="setupCancel">Cancel</button>
        <span class="note">Apply writes ${Object.keys(values).length} parameters into the car and remembers them like any slider change.</span>
      </div>`;
    dom.setupCard.hidden = false;
    dom.setupCard.querySelector("#setupApply").addEventListener("click", applyPending);
    dom.setupCard.querySelector("#setupCancel").addEventListener("click", hideCard);
    tabs.show("vehicle");
    dom.setupCard.scrollIntoView?.({ block: "nearest" });
  }

  function applyPending() {
    if (!pending) return;
    const { meta, values } = pending;
    const n = applySetup(values);
    saveParams();
    renderSpecSheet(dom.vehicle, onParamChange);
    syncEditors(dom.quickSetup);
    syncSetupCard(dom.setupNow);
    markEdited();
    game?.pushParams();
    game?.renderer.rebuildCar(SDM26);
    updateSession();
    dom.paramNote.textContent = `Setup '${meta.name}' loaded: ${n} parameters.`;
    hideCard();
    toast(`Setup '${meta.name}' loaded`);
  }

  return { openPath, openText, openFile };
}

function etcSummary(map) {
  const d = map.describe();
  const name = map.name === "custom" ? "Custom" : map.name[0].toUpperCase() + map.name.slice(1);
  return `<b>${name}</b>, ${d.points} points. Initial gain ${d.initialGain.toFixed(2)} ` +
         `(${d.character}), ${d.plateAtFullPedal}% plate at full pedal.`;
}

let game;
/**
 * Redraw every setup surface after something wrote the parameters from
 * outside the usual handlers -- a run's setup loaded from the Runs tab. Set
 * in boot, where the surfaces are.
 */
let refreshSetupSurfaces = () => {};
/** `boot`'s course loader, for the Runs tab's Chase. */
let loadCourseFromSelect = async () => false;

// ---- the course selector -------------------------------------------------
//
// The <select> holds the fixed courses by id and two generated entries,
// `gen-ax` and `gen-en`, whose actual course id is completed by the seed
// box: `gen-ax-K7Q2`. Everything that reads or sets the selection goes
// through these, so a run manifest, a `--track` flag or a replay naming a
// generated course lands on the right entry with its seed filled in.

const GEN_CHOICE = { autocross: "gen-ax", endurance: "gen-en" };
const isGeneratedChoice = (v) => v === GEN_CHOICE.autocross || v === GEN_CHOICE.endurance;

/** The course id the menu currently names. */
function selectedTrackId(dom) {
  const v = dom.trackSel.value;
  if (!isGeneratedChoice(v)) return v;
  const event = v === GEN_CHOICE.autocross ? "autocross" : "endurance";
  return generatedTrackId(event, dom.seed?.value ?? "");
}

/** Point the menu at a course id, seed and all. Unknown ids are ignored. */
function selectTrackInMenu(dom, id) {
  const g = parseGeneratedId(id);
  if (g) {
    dom.trackSel.value = GEN_CHOICE[g.event];
    if (dom.seed) dom.seed.value = g.seed;
  } else if (trackSpec(id)) {
    dom.trackSel.value = id;
  }
  syncSeedRow(dom);
}

/** The last course picked in the menu, per machine. Not written by launches. */
const TRACK_KEY = "fsae-sim.track";
function saveLastTrack(id) {
  try { localStorage.setItem(TRACK_KEY, id); } catch { /* ignore */ }
}
function loadLastTrack() {
  try { return localStorage.getItem(TRACK_KEY) ?? ""; } catch { return ""; }
}

function syncSeedRow(dom) {
  if (dom.seedRow) dom.seedRow.hidden = !isGeneratedChoice(dom.trackSel.value);
}

async function boot() {
  installDesktopBehaviour();
  if (isDesktop) {
    document.body.classList.add("desktop");
    restoreFullscreen();
  }
  // Before anything can open a recorder, so no run is stamped with the
  // fallback when the shell could have said.
  await resolveSimVersion();
  const tabs = wireTabs();

  // Restore saved overrides BEFORE the sheet renders, so the sliders come up
  // showing what the car is actually running. PARAM_DEFAULTS was captured at
  // import time, so it still holds the as-shipped values for the reset button.
  const restored = loadParams();
  const onParamChange = (path) => {
    saveParams();
    game?.refreshTimeCounts();
    game?.pushParams();
    if (GEOMETRY_PATHS.includes(path)) game?.renderer.rebuildCar(SDM26);
    updateSession();
  };
  // Two surfaces over the same parameters: the full sheet, and the Car tab's
  // run-to-run block. Each keeps the other in step.
  // Four surfaces over the same parameters: the full sheet, the Car tab's
  // run-to-run block, the launch card, and the wheel. Every one of them keeps
  // the other three in step, and none of them redraws another mid-edit.
  const syncAllSetup = (except) => {
    if (except !== dom.vehicle) syncEditors(dom.vehicle);
    if (except !== dom.quickSetup) syncEditors(dom.quickSetup);
    if (except !== dom.setupNow) syncSetupCard(dom.setupNow);
    if (except !== dom.stagingSetupCard) syncSetupCard(dom.stagingSetupCard);
  };
  const onSheetChange = (path) => {
    if (path === "eyeHeightM") return onEye(dom.vehicle);
    onParamChange(path); markEdited(); syncAllSetup(dom.vehicle);
  };
  const onQuickChange = (path) => { onParamChange(path); markEdited(); syncAllSetup(dom.quickSetup); };
  const onCardChange = (path) => {
    if (path === "eyeHeightM") return onEye(dom.setupNow);
    onParamChange(path); markEdited(); syncAllSetup(dom.setupNow);
  };
  // The eye is the driver, not the car: saved, and the helmet follows it,
  // but it is not a setup edit.
  const onEye = (except) => { saveParams(); game?.renderer.rebuildCar(SDM26); syncAllSetup(except); };
  const onStagingChange = (path) => {
    if (path === "eyeHeightM") return onEye(dom.stagingSetupCard);
    onParamChange(path); markEdited(); syncAllSetup(dom.stagingSetupCard);
  };
  // Which physics drives the car, on the launch screen and the Physics tab.
  const MODEL_NOTES = {
    2: "The proven model, and the main leaderboard.",
    3: "Body roll and four separate wheels. Its own leaderboard.",
  };
  const modelSwitches = () => document.querySelectorAll("[data-model-switch]");
  const syncModelSwitches = () => {
    const current = isDesktop ? (readParam("vehicleModel") ?? 2) : 2;
    for (const root of modelSwitches()) {
      for (const b of root.querySelectorAll("[data-model-pick]")) {
        const v = Number(b.dataset.modelPick);
        b.setAttribute("aria-pressed", v === current ? "true" : "false");
        b.disabled = v === 3 && !isDesktop;
      }
      const note = root.querySelector("[data-model-note]");
      if (note) note.textContent = isDesktop ? MODEL_NOTES[current] : "4-wheel only runs in the app, not in a browser.";
    }
  };
  const wireModelSwitches = () => {
    for (const root of modelSwitches()) {
      root.innerHTML = `<span class="seg" role="group" aria-label="Physics model">
        <button type="button" data-model-pick="2">Bicycle</button><button type="button" data-model-pick="3">4-wheel beta</button></span>
        <small data-model-note></small>`;
      for (const b of root.querySelectorAll("[data-model-pick]")) {
        b.addEventListener("click", () => {
          writeParam("vehicleModel", Number(b.dataset.modelPick));
          onParamChange("vehicleModel"); markEdited(); syncAllSetup(null);
          // Not half a lap on each: a switch starts the run again.
          if (game?.hasDriven) game.restart();
          updateSession();
        });
      }
    }
    syncModelSwitches();
  };
  refreshModelSwitches = syncModelSwitches;
  // Car appearance (Car tab): the look only, per machine, the CAD by default.
  // Two switches over one choice: this select, and the LOOK row on the
  // staging card. Either keeps the other in step.
  const visualSel = document.getElementById("visualCar");
  const setVisualCar = (look) => {
    const v = look === "classic" ? "classic" : "cad";
    try { localStorage.setItem("fsae.visualCar", v); } catch {}
    if (visualSel) visualSel.value = v;
    if (game) { game.visualCar = v; game.applyVisualCar(); }
    syncSetupCard(dom.stagingSetupCard);
  };
  if (visualSel) {
    visualSel.value = storedVisualCar();
    visualSel.addEventListener("change", () => setVisualCar(visualSel.value));
  }
  renderSpecSheet(dom.vehicle, onSheetChange);
  renderQuickSetup(dom.quickSetup, onQuickChange);
  /**
   * The slot buttons, shared by the launch card and the staging card: the
   * same three actions, and whichever card was clicked gets the note.
   */
  const onSlot = (card) => (action, id) => {
    if (action === "save") {
      saveSlot(id);
      syncAllSetup(null);
      syncSetupCard(card, `Slot ${id} holds the car as it is now.`);
      return;
    }
    if (action === "load") {
      const n = applySlot(id, SDM26);
      if (n == null) return;
      saveParams();
      game?.pushParams();
      game?.renderer.rebuildCar(SDM26);
      syncAllSetup(null);
      syncSetupCard(card, `Slot ${id} loaded: ${n} parameters.`);
      updateSession();
      return;
    }
    // Baseline: where the car was when this session started, which is what
    // the in-car button and the HUD's deltas both mean by it.
    game?.setup?.resetAll();
    markEdited();
    saveParams();
    game?.pushParams();
    syncAllSetup(null);
    syncSetupCard(card, "Back to this session's baseline.");
    updateSession();
  };
  refreshSetupSurfaces = () => {
    saveParams();
    game?.refreshTimeCounts();
    game?.pushParams();
    game?.renderer?.rebuildCar(SDM26);
    syncAllSetup(null);
    updateSession();
  };
  renderSetupCard(dom.setupNow, { onChange: onCardChange, onSlot: onSlot(dom.setupNow) });
  wireModelSwitches();
  // The staging card, and only it, carries the vehicle-model switch: the
  // last look before the green is where a driver picks what they are about
  // to drive. Desktop only -- the browser build has just the bicycle.
  renderSetupCard(dom.stagingSetupCard, { onChange: onStagingChange, onSlot: onSlot(dom.stagingSetupCard), model: isDesktop, onLook: setVisualCar });
  if (restored) dom.paramNote.textContent = `${restored} parameter${restored === 1 ? "" : "s"} restored from your last session.`;

  // Every parameter back to as-shipped is a lot to lose to one stray click:
  // the first click arms it (the button says so for 4 s), the second does it,
  // and an Undo on the toast puts every value back for 8 s after.
  const RESET_LABEL = dom.resetParams.textContent;
  let resetArmed = 0;
  const applyParams = (values) => {
    for (const [path, v] of Object.entries(values)) writeParam(path, v);
    saveParams();
    renderSpecSheet(dom.vehicle, onSheetChange);
    syncEditors(dom.quickSetup);
    syncSetupCard(dom.setupNow);
    markEdited();
    game?.pushParams();
    game?.renderer.rebuildCar(SDM26);
    updateSession();
  };
  dom.resetParams.addEventListener("click", () => {
    if (!resetArmed) {
      dom.resetParams.textContent = "Click again to reset every parameter";
      dom.resetParams.classList.add("danger-armed");
      resetArmed = setTimeout(() => {
        resetArmed = 0;
        dom.resetParams.textContent = RESET_LABEL;
        dom.resetParams.classList.remove("danger-armed");
      }, 4000);
      return;
    }
    clearTimeout(resetArmed);
    resetArmed = 0;
    dom.resetParams.textContent = RESET_LABEL;
    dom.resetParams.classList.remove("danger-armed");
    const before = {};
    for (const path of Object.keys(PARAM_DEFAULTS)) before[path] = readParam(path);
    applyParams(PARAM_DEFAULTS);
    dom.paramNote.textContent = "All parameters back to as-shipped.";
    toast("All parameters back to as-shipped.", {
      ms: 8000,
      action: { label: "Undo", run: () => { applyParams(before); dom.paramNote.textContent = "Reset undone."; } },
    });
  });
  const setupUi = wireSetupFiles(tabs, onSheetChange);

  try {
    game = new Game(dom);
    // A wheel nudge is remembered like a slider change, and the sheet is
    // redrawn to match. Debounced: a held button repeats every 70 ms, and
    // the sheet is a few hundred rows nobody is looking at mid-run.
    let sheetTimer = 0;
    // Redrawn every time it appears: a run may be armed minutes after the
    // last look at the launch screen.
    game.onStagingShown = () => syncSetupCard(dom.stagingSetupCard, "");
    game.onHome = () => refreshSetupSurfaces();
    game.onSetupChanged = () => {
      clearTimeout(sheetTimer);
      sheetTimer = setTimeout(() => {
        saveParams();
        syncAllSetup(null);
        updateSession();
      }, 400);
    };
  } catch (err) {
    dom.loadNote.textContent = String(err.message ?? err);
    dom.loadNote.classList.add("error");
    return;
  }

  // The course the driver last picked comes back -- unless a launcher (URL
  // `?track=` / `--track`, or a replay to open) is choosing it this time.
  {
    const q = new URLSearchParams(location.search);
    const shell = isDesktop ? await launchOptions() : null;
    const launched = q.get("track") || q.get("replay") || shell?.track || shell?.replay;
    const saved = loadLastTrack();
    if (!launched && saved && isTrackId(saved)) selectTrackInMenu(dom, saved);
  }

  dom.startBtn.disabled = true;
  dom.loadNote.textContent = "Loading the course";
  renderCourses();
  { const v = document.getElementById("menuVersion"); if (v) v.textContent = `Version ${SIM_VERSION}`; }
  let track, curve;
  try {
    ({ track, curve } = await game.load(selectedTrackId(dom)));
  } catch (err) {
    // A missing data file used to hang here with the button greyed out and
    // nothing said. Say what is missing; the course selector retries.
    console.error(err);
    dom.loadNote.textContent = `Could not load the course or engine data: ${err.message ?? err}`;
    dom.loadNote.classList.add("error");
    return;
  }
  dom.loadNote.classList.remove("error");

  const showCourse = (track) => {
    // A generated course says what it is made of and what it was built to,
    // because nobody has seen it before -- that is the point of it.
    const gen = track.generated;
    const genRows = gen ? `
      <div><b>${escHtml(describeGenerated(gen))}</b></div>
      <div><span>About ${fmt(gen.estimate.timeS)} a ${track.closed ? "lap" : "run"}. Type the same seed on another rig for the same course.</span></div>` : "";
    dom.specs.innerHTML = genRows;
    if (dom.courseNote) {
      dom.courseNote.textContent = (track.kind === "venue" ? ""
        : track.scoring?.kind === "skidpad" ? "Score is the average of the second lap each way. A cone adds 0.125 s. Leaving the course is a DNF."
        : track.scoring?.kind === "accel" ? "A cone adds 2 s. Leaving the course is a DNF."
        : `A cone adds 2 s. Leaving the course voids the ${track.closed ? "lap" : "run"}.`);
    }
    if (gen) { const c = document.querySelector(`#courses [data-course="${dom.trackSel.value}"] canvas`); if (c) drawCourseIcon(c, track); }
    // A fresh course is met from the front quarter, wherever the grid points.
    if (dom.menu && !dom.menu.hidden) { game.orbitAngle = -game.car.psi - 0.7; game.orbitAuto = true; }
    syncCourses(); layoutMenu(); updateSession();
  };
  renderCourses();
  game.onCourseShown = showCourse;
  showCourse(track);
  void drawCourseIcons();

  dom.loadNote.textContent = "";
  dom.startBtn.disabled = false;

  let loadSeq = 0;
  const loadCourse = async () => {
    const seq = ++loadSeq;
    dom.startBtn.disabled = true;
    dom.loadNote.textContent = "Loading the course";
    dom.loadNote.classList.remove("error");
    try {
      const loaded = await game.load(selectedTrackId(dom));
      if (seq !== loadSeq) return; // a later change won
      showCourse(loaded.track);
      dom.loadNote.textContent = "";
    } catch (err) {
      if (seq !== loadSeq) return;
      console.error(err);
      dom.loadNote.textContent = `Could not load that course: ${err.message ?? err}`;
      dom.loadNote.classList.add("error");
      return false;
    }
    dom.startBtn.disabled = false;
    return true;
  };
  // The seed box only means something for a generated course; the selector
  // shows and hides it, and either a new seed or a new selection reloads.
  // The driver's own pick is remembered (see loadLastTrack at boot).
  const pickCourse = () => { saveLastTrack(selectedTrackId(dom)); return loadCourse(); };
  const seedChanged = () => {
    const clean = normaliseSeed(dom.seed.value);
    if (!clean) dom.seed.value = randomSeed();
    else if (clean !== dom.seed.value) dom.seed.value = clean;
    pickCourse();
  };
  dom.trackSel.addEventListener("change", () => {
    syncSeedRow(dom); syncCourses();
    if (isGeneratedChoice(dom.trackSel.value) && !normaliseSeed(dom.seed.value)) dom.seed.value = randomSeed();
    pickCourse();
  });
  dom.seed?.addEventListener("change", seedChanged);
  dom.seed?.addEventListener("keydown", (e) => { if (e.key === "Enter") { e.preventDefault(); dom.seed.blur(); } });
  dom.seedNew?.addEventListener("click", () => { dom.seed.value = randomSeed(); pickCourse(); });
  syncSeedRow(dom);
  loadCourseFromSelect = loadCourse;

  // Losing the window (alt-tab, minimise, another app grabbing focus) pauses
  // the run: keyboard state is already cleared on blur, but the rig would
  // keep the last throttle and the engine would hold its note.
  const holdOnLeave = () => { if (game.driving) game.setPaused(true); game.holdNative(); };
  window.addEventListener("blur", holdOnLeave);
  document.addEventListener("visibilitychange", () => { if (document.hidden) holdOnLeave(); });
  // Closing the window banks whatever was being driven: a driver who alt-F4s
  // out of a good lap should still find it in Helios. That means holding the
  // close until the write has actually landed, which is what
  // `onWindowClose` is for -- `beforeunload` starts the IPC and returns, and
  // the webview then tears down underneath it.
  onWindowClose(async () => {
    game.endRun("window-closed");
    if (rigNative.available()) await rigNative.stop().catch(() => {});
    await Promise.resolve(game.pendingSave).catch(() => {});
  });
  // A reload is not a close request, and in a browser there is no close
  // request at all. Best effort in both: the rig gets told to let go of the
  // wheel before the new page grabs it, and a run in progress is at least
  // attempted.
  window.addEventListener("beforeunload", () => {
    game.endRun("window-closed");
    if (rigNative.available()) rigNative.stop();
  });
  window.addEventListener("resize", () => { layoutMenu(); });

  // Launch-screen zoom and the in-drive card scale, from the window size.
  // See the `--menu-zoom` / `--ui` rules in index.html.
  const applyUiScale = () => {
    const w = innerWidth, h = innerHeight;
    const byHeight = Math.max(1, h / 900);
    const byWidth = w >= 3400 ? 2 : w >= 2400 ? 1.45 : 1;
    const root = document.documentElement.style;
    root.setProperty("--menu-zoom", String(Math.min(byWidth, byHeight)));
    root.setProperty("--ui", String(Math.min(1.9, byHeight)));
  };
  applyUiScale();
  window.addEventListener("resize", applyUiScale);
  // Each summary row opens the place that changes it.
  for (const b of document.querySelectorAll("[data-go]")) b.addEventListener("click", () => tabs.show(b.dataset.go));

  const sync = () => {
    game.assists.traction = dom.tcToggle.checked;
    game.assists.abs = dom.absToggle.checked;
    game.assists.autoShift = dom.autoToggle.checked;
    game.audio.setEnabled(dom.audioToggle.checked);
    updateSession();
  };
  // A control profile can ask for driver aids on by default -- the keyboard
  // does, because its pedals are switches. Applied once at boot from whatever
  // profile is active; the toggles stay the driver's after that.
  {
    const d = game.input.profile?.assistDefaults;
    if (d) {
      if (d.traction != null) dom.tcToggle.checked = d.traction;
      if (d.abs != null) dom.absToggle.checked = d.abs;
    }
  }
  for (const el of [dom.tcToggle, dom.absToggle, dom.autoToggle, dom.audioToggle]) {
    el.addEventListener("change", sync);
  }

  game.renderer.rebuildCar(SDM26);
  dom.etcSummary.innerHTML = etcSummary(game.etc);
  updateSession();
  renderCheatsheet();
  dom.etcBtn.addEventListener("click", () => game.etcEditor.open());

  // ---- the Runs tab -----------------------------------------------------
  game.driverName = loadDriver();
  game.sessionLabel = loadSessionLabel();
  game.recording = loadRecordPref();
  // Two boxes for one name: the Runs tab's, and one beside Start, because
  // the first run of every session was filed as "Unknown" by a driver who
  // never opened the last tab.
  const nameBoxes = [dom.driverName, document.getElementById("sDriverInput")].filter(Boolean);
  for (const box of nameBoxes) {
    box.value = game.driverName;
    box.addEventListener("input", () => {
      if (game.driverLocked) { box.value = game.driverName; return; }
      game.driverName = box.value.trim().slice(0, 64);
      for (const other of nameBoxes) if (other !== box) other.value = box.value;
      // Typing here IS the rig's own setting, so this one sticks -- and it
      // takes the run back from the launcher, identity included: a name typed
      // into a box is not the person Helios signed in.
      saveDriver(game.driverName);
      game.driverId = null;
      game.launchedBy = null;
      updateSession();
    });
  }
  // ---- who is driving, on a shared rig ----
  game.recentDrivers = loadRecentDrivers();
  const recentSel = document.getElementById("sDriverRecent");
  const setDriver = (name) => {
    if (game.driverLocked) return;
    game.driverName = String(name).trim().slice(0, 64);
    for (const box of nameBoxes) box.value = game.driverName;
    saveDriver(game.driverName);
    game.driverId = null;
    game.launchedBy = null;
    updateSession();
  };
  const syncDriverUi = () => {
    if (recentSel) {
      const opts = [`<option value="">${game.recentDrivers.length ? "Recent drivers..." : "No recent drivers"}</option>`]
        .concat(game.recentDrivers.map((d) =>
          `<option value="${escHtml(d.name)}"${d.name === game.driverName ? " selected" : ""}>${escHtml(d.name)} (${agoText(Date.now() - d.at)})</option>`));
      recentSel.innerHTML = opts.join("");
      recentSel.hidden = !game.recentDrivers.length || !!game.driverLocked;
    }
    const who = game.driverName || "No name yet";
    for (const el of document.querySelectorAll("[data-driving-as]")) {
      el.innerHTML = `Driver <b>${escHtml(who)}</b>`;
      el.classList.toggle("unnamed", !game.driverName);
    }
  };
  game.syncDriverUi = syncDriverUi;
  // Opened from Helios by someone signed in: the name is theirs, not a field.
  game.lockDriver = (on) => {
    game.driverLocked = on;
    for (const box of nameBoxes) {
      box.value = game.driverName;
      box.readOnly = on;
      box.tabIndex = on ? -1 : 0;
      box.title = on ? "Your Helios name. Sign in as someone else in Helios to change it." : "";
    }
    if (recentSel) recentSel.disabled = on;
    syncDriverUi();
  };
  recentSel?.addEventListener("change", () => {
    if (recentSel.value) setDriver(recentSel.value);
    syncDriverUi();
  });
  game.noteDriverRun = (name, at) => {
    game.recentDrivers = mergeRecentDrivers(game.recentDrivers, [{ name, at }]);
    saveRecentDrivers(game.recentDrivers);
    syncDriverUi();
  };
  // The archive knows who drove here before this browser profile did.
  listRuns(60).then((runs) => {
    const rows = runs.map((r) => ({ name: r.manifest?.driver, at: Date.parse(r.manifest?.endedAt ?? r.manifest?.startedAt ?? "") }));
    game.recentDrivers = mergeRecentDrivers(game.recentDrivers, rows);
    saveRecentDrivers(game.recentDrivers);
    syncDriverUi();
  }).catch(() => {});
  for (const box of nameBoxes) box.addEventListener("input", syncDriverUi);
  syncDriverUi();

  if (dom.sessionName) {
    dom.sessionName.value = game.sessionLabel;
    dom.sessionName.addEventListener("input", () => {
      game.sessionLabel = dom.sessionName.value.trim().slice(0, 96);
      saveSessionLabel(game.sessionLabel);
      updateSession();
    });
  }
  if (dom.recordToggle) {
    dom.recordToggle.checked = game.recording;
    dom.recordToggle.addEventListener("change", () => {
      game.recording = dom.recordToggle.checked;
      saveRecordPref(game.recording);
      updateSession();
    });
  }
  document.getElementById("runsFilter")?.addEventListener("change", () => refreshRuns());
  runsDirectory().then((d) => { if (dom.runsDir) dom.runsDir.textContent = d; })
    .catch(() => { if (dom.runsDir) dom.runsDir.textContent = "unavailable"; });
  refreshRuns();

  const enterSim = (fresh) => {
    game.hasDriven = true;
    game.exitReplay({ keepMenu: true });
    // Before the recording opens, so the manifest carries the aids the driver
    // is actually about to drive with.
    sync();
    game.audio.start();
    game.audio.setCamera(CAMERAS[game.cameraIndex].name);
    dom.menu.hidden = true;
    dom.restartBtn.hidden = false;
    dom.startBtn.textContent = "Resume run";
    if (fresh) {
      game.restart();
    } else if (!game.recorder || game.recorder.samples === 0) {
      // `load()` places the car by calling restart(), which opens a recording
      // -- at boot, before the driver has typed their name, chosen a control
      // profile or touched the driver aids. The Start button then resumes
      // rather than restarts (the car is already on the line), so without
      // this the FIRST run of every session is filed as "Unknown" with the
      // app's boot-time settings. A recording that has not sampled anything
      // has nothing to lose, so it is simply re-opened here.
      game.beginRun();
    }
    game.setPaused(false);
    // The keypress that got here is still DOWN.
    //
    // Escape on the home screen starts the run synchronously inside the
    // keydown handler, and `Input` has already put "Escape" into `keys`. The
    // next frame is the first one to run `update()`, so it sees the key as a
    // fresh edge and pauses the run the driver just entered. Same swallow the
    // throttle-map editor uses on the way out (see `openEtcEditor`).
    game.swallowPauseEdge = true;
    dom.gl.focus();
  };

  // Which dash the driver wants. Remembered per machine by the HUD itself, so
  // the select just reflects and sets it.
  if (dom.dashMode) {
    dom.dashMode.value = game.hud.dashMode;
    dom.dashMode.addEventListener("change", () => {
      game.hud.setDashMode(dom.dashMode.value);
      dom.gl.focus();
    });
  }

  dom.startBtn.addEventListener("click", () => enterSim(!game.started));
  dom.restartBtn.addEventListener("click", () => enterSim(true));

  // ---- pad navigation ------------------------------------------------------
  //
  // Everything on the home screen, on the cards and in the replay is
  // reachable from the device: the d-pad (or hat) moves, A selects, B backs
  // out, the shift paddles switch tabs and Menu starts the engine. Focus is
  // the cursor, so the same elements the mouse clicks are what the pad
  // drives, and nothing here is a second copy of a menu. A driver on the rig
  // should never have to reach for a mouse.
  const focusables = (root) => [...root.querySelectorAll("button, input, select")]
    .filter((el) => !el.disabled && !el.hidden && !el.closest("[hidden]") &&
                    el.offsetParent !== null &&
                    // The tab strip is the bumpers' job; up/down goes to content.
                    !el.classList.contains("tab") &&
                    // Taken out of the tab order on purpose (the setup card's
                    // -/+ buttons): left/right on the field does their job.
                    el.tabIndex >= 0 &&
                    // Nothing on a pad can type into a text field.
                    !(el.tagName === "INPUT" && el.type === "text"));
  const moveFocus = (list, dir) => {
    if (!list.length) return;
    const cur = list.indexOf(document.activeElement);
    const next = cur < 0 ? (dir > 0 ? 0 : list.length - 1) : (cur + dir + list.length) % list.length;
    list[next].focus();
    list[next].scrollIntoView?.({ block: "nearest" });
  };
  const nudgeSelect = (el, dir) => {
    const n = el.options.length;
    if (!n) return;
    el.selectedIndex = (el.selectedIndex + dir + n) % n;
    el.dispatchEvent(new Event("change", { bubbles: true }));
  };
  const nudgeRange = (el, dir) => {
    const lo = Number(el.min), hi = Number(el.max);
    const step = Number(el.step) || (hi - lo) / 100;
    el.value = String(Math.min(hi, Math.max(lo, Number(el.value) + dir * step)));
    el.dispatchEvent(new Event("input", { bubbles: true }));
    el.dispatchEvent(new Event("change", { bubbles: true }));
  };
  // A number field steps by its own `step`, clamped, then goes through the
  // same "change" the keyboard would -- the setup card snaps and writes it.
  const nudgeNumber = (el, dir) => {
    const step = Number(el.step) || 1;
    const lo = el.min === "" ? -Infinity : Number(el.min);
    const hi = el.max === "" ? Infinity : Number(el.max);
    const dp = Math.max(0, Math.ceil(-Math.log10(step)));
    const v = Math.min(hi, Math.max(lo, (Number(el.value) || 0) + dir * step));
    el.value = v.toFixed(dp);
    el.dispatchEvent(new Event("change", { bubbles: true }));
  };
  // A row of buttons side by side (slot Load/Save + Baseline, the MODEL and
  // LOOK switches): left/right walks along it rather than changing tab.
  const ROW_GROUPS = ".setup-now-slots, .sn-model";
  const moveInRow = (el, dir) => {
    const row = el.closest(ROW_GROUPS);
    if (!row) return false;
    const list = focusables(row);
    const i = list.indexOf(el);
    const next = list[i + dir];
    if (next) next.focus();
    return true;
  };
  const padNav = () => {
    const M = game.input.menu;
    if (!M) return;
    let any = false;
    for (const k in M) if (M[k]) { any = true; break; }
    if (!any) return;
    // From here on focus is the cursor and has to be visible.
    document.body.classList.add("pad-nav");
    const el = document.activeElement;

    if (game.replaying) {
      const r = game.replay;
      if (M.accept) r.toggle();
      if (M.left) r.nudge(-1);
      if (M.right) r.nudge(1);
      if (M.up) r.setRate(r.rate * 2);
      if (M.down) r.setRate(r.rate / 2);
      if (M.prevTab) r.nudge(-5);
      if (M.nextTab) r.nudge(5);
      if (M.back) { game.exitReplay(); return; }
      game.applyReplayFrame();
      game.replayPanel?.paint(0, true);
      return;
    }

    if (!dom.menu.hidden) {
      if (M.start) { if (!dom.startBtn.disabled) enterSim(!game.started); return; }
      if (M.back && game.started) { enterSim(false); return; }
      if (M.nextTab || M.prevTab) { tabs.step(M.nextTab ? 1 : -1); return; }
      const list = focusables(dom.menu);
      if (M.up) moveFocus(list, -1);
      if (M.down) moveFocus(list, 1);
      if (M.left || M.right) {
        const dir = M.right ? 1 : -1;
        if (el?.tagName === "SELECT") nudgeSelect(el, dir);
        else if (el?.tagName === "INPUT" && el.type === "range") nudgeRange(el, dir);
        else if (el?.tagName === "INPUT" && el.type === "number") nudgeNumber(el, dir);
        else if (el && moveInRow(el, dir)) { /* moved along the row */ }
        else tabs.step(dir);
      }
      if (M.accept && el && list.includes(el)) {
        if (el.tagName === "SELECT") nudgeSelect(el, 1);
        else if (!(el.tagName === "INPUT" && el.type === "range")) el.click();
      }
      return;
    }

    if (game.paused) {
      const card = game.finished ? dom.finishMenu : dom.pauseMenu;
      const list = focusables(card);
      if (M.up) moveFocus(list, -1);
      if (M.down) moveFocus(list, 1);
      if ((M.left || M.right) && el?.tagName === "INPUT" && el.type === "range") nudgeRange(el, M.right ? 1 : -1);
      if ((M.left || M.right) && el?.tagName === "INPUT" && el.type === "number") nudgeNumber(el, M.right ? 1 : -1);
      if (M.accept) (list.includes(el) ? el : list[0])?.click();
      // B is "back to the car" from either card, exactly as Esc is.
      if (M.back) { game.setPaused(false); dom.gl.focus(); }
    }
  };
  game.padNav = padNav;

  // The pause menu. The keys still work (input.js); these are the same
  // actions for a mouse.
  document.getElementById("pauseResume").addEventListener("click", () => { game.setPaused(false); dom.gl.focus(); });
  document.getElementById("pauseRestart").addEventListener("click", () => { game.restart(); game.setPaused(false); dom.gl.focus(); });
  document.getElementById("pauseHome").addEventListener("click", () => game.goHome());
  const quitToShell = () => {
    const w = window.__TAURI__?.window;
    const win = w?.getCurrentWindow?.() ?? w?.getCurrent?.();
    win?.close?.();
  };
  const quitBtn = document.getElementById("pauseQuit");
  if (isDesktop) {
    quitBtn.hidden = false;
    quitBtn.addEventListener("click", quitToShell);
  }

  // The settings a driver stops to change, on the card, so changing them
  // does not mean going Home and ending the recording.
  const DASH_LABELS = { auto: "Car, overlay outside", overlay: "Overlay", car: "Car only" };
  const pauseEl = (id) => document.getElementById(id);
  const refreshPauseCard = () => {
    const set = (id, v) => { const b = pauseEl(id)?.querySelector("b"); if (b) b.textContent = v; };
    set("pauseCamera", CAMERAS[game.cameraIndex]?.name ?? "");
    set("pauseDensity", game.hud.density.replace(/^./, (c) => c.toUpperCase()));
    set("pauseDash", DASH_LABELS[game.hud.dashMode] ?? game.hud.dashMode);
    set("pauseTc", game.assists.traction ? "On" : "Off");
    set("pauseGpuHold", !game.gpuHold.supported ? "Not available" : game.gpuHold.enabled ? "On" : "Off");
    const q = game.renderer.quality;
    set("pauseGraphics", game.graphicsChoice === "auto" ? `Auto (${q.label})` : q.label);
    const note = pauseEl("pauseGraphicsNote");
    if (note) {
      note.textContent = q.msaa !== game.renderer.msaa
        ? `antialiasing ${q.msaa ? "on" : "off"} from next start`
        : `${Math.round(q.scale * 100)}% resolution`;
    }
    const vol = pauseEl("pauseVolume");
    if (vol) {
      vol.value = String(game.audio.mix.master);
      vol.parentElement.querySelector("b").textContent = `${Math.round(game.audio.mix.master * 100)}%`;
    }
    const end = pauseEl("pauseEnd");
    if (end) end.hidden = !(game.track?.closed && game.timing?.laps?.length);
  };
  game.refreshPauseCard = refreshPauseCard;
  pauseEl("pauseCamera").addEventListener("click", () => {
    game.cameraIndex = (game.cameraIndex + 1) % CAMERAS.length;
    saveCameraIndex(game.cameraIndex);
    game.audio.setCamera(CAMERAS[game.cameraIndex].name);
    refreshPauseCard();
  });
  pauseEl("pauseDensity").addEventListener("click", () => { game.hud.cycleDensity(); refreshPauseCard(); });
  pauseEl("pauseDash").addEventListener("click", () => {
    const m = game.hud.cycleDashMode();
    if (dom.dashMode) dom.dashMode.value = m;
    refreshPauseCard();
  });
  pauseEl("pauseTc").addEventListener("click", () => {
    dom.tcToggle.checked = !dom.tcToggle.checked;
    sync();
    refreshPauseCard();
  });
  pauseEl("pauseGpuHold")?.addEventListener("click", () => {
    if (!game.gpuHold.supported) return;
    game.gpuHold.enabled = !game.gpuHold.enabled;
    saveGpuHold(game.gpuHold.enabled);
    refreshPauseCard();
  });
  pauseEl("pauseGraphics")?.addEventListener("click", () => {
    const i = PRESET_ORDER.indexOf(game.graphicsChoice);
    game.graphicsChoice = PRESET_ORDER[(i + 1) % PRESET_ORDER.length];
    saveGraphicsChoice(game.graphicsChoice);
    game.renderer.setQuality(resolvePreset(game.graphicsChoice, game.gpuName));
    void game.refreshCadCarForQuality();
    void game.refreshSiteForQuality();
    refreshPauseCard();
  });
  pauseEl("pauseVolume").addEventListener("input", () => {
    game.audio.setVolume("master", pauseEl("pauseVolume").value);
    game.audioPanel?.render?.();
    refreshPauseCard();
  });
  pauseEl("pauseEnd").addEventListener("click", () => game.endSession());

  // ---- the end-of-run card ----
  // Every item is also a key, and both go through the same handlers so the
  // mouse and the keyboard can never drift apart.
  const finishQuit = document.getElementById("finishQuit");
  const finish = {
    again: () => { game.restart(); game.setPaused(false); dom.gl.focus(); },
    // `openReplay`, not `enterReplay`: it is the wrapper that reports a run
    // that will not load. Going straight to `enterReplay` left a frozen car,
    // no card, and an unhandled rejection in the console.
    watch: () => { if (game.finishRunId) void openReplay(game.finishRunId); },
    roll: () => { game.setPaused(false); dom.gl.focus(); },
    home: () => game.goHome(),
    quit: quitToShell,
  };
  dom.finishAgain.addEventListener("click", finish.again);
  dom.finishWatch.addEventListener("click", finish.watch);
  document.getElementById("finishRoll").addEventListener("click", finish.roll);
  document.getElementById("finishHome").addEventListener("click", finish.home);
  if (isDesktop) {
    finishQuit.hidden = false;
    finishQuit.addEventListener("click", finish.quit);
  }
  // Registered before the replay and menu handlers below and it stops the
  // event, so nothing else acts on a press aimed at this card. Backspace, H
  // and Esc are deliberately NOT here: they are the game's own keys and
  // already do exactly these things through `input.js`.
  addEventListener("keydown", (e) => {
    if (!game?.finished) return;
    if (/^(INPUT|TEXTAREA|SELECT)$/.test(e.target?.tagName ?? "")) return;
    // Enter is here as well as being the focused button's own default: click
    // the scene behind the card (the canvas takes focus) and the button no
    // longer has it, while the card still says Enter.
    const act = e.code === "Enter" || e.code === "NumpadEnter" ? finish.again
      : e.code === "KeyW" ? (game.finishRunId ? finish.watch : null)
      : e.code === "KeyQ" ? (isDesktop ? finish.quit : null)
      : null;
    if (!act) return;
    e.preventDefault();
    e.stopPropagation();
    act();
  }, true);
  // ---- replay transport keys ----
  // Registered ahead of the menu's Esc handler and it returns early, so the
  // two never both act on one press.
  addEventListener("keydown", (e) => {
    if (!game?.replaying) return;
    if (/^(INPUT|TEXTAREA|SELECT)$/.test(e.target?.tagName ?? "")) return;
    const r = game.replay;
    const shift = e.shiftKey;
    switch (e.code) {
      case "Space": e.preventDefault(); r.toggle(); break;
      case "ArrowLeft": e.preventDefault(); r.nudge(shift ? -0.1 : -1); break;
      case "ArrowRight": e.preventDefault(); r.nudge(shift ? 0.1 : 1); break;
      // One log sample either way: a snap oversteer moment is three or four
      // of them, and a tenth of a second skipped straight over it.
      case "Comma": e.preventDefault(); r.pause(); r.nudge(-0.01); break;
      case "Period": e.preventDefault(); r.pause(); r.nudge(0.01); break;
      case "ArrowUp": e.preventDefault(); r.setRate(r.rate * 2); break;
      case "ArrowDown": e.preventDefault(); r.setRate(r.rate / 2); break;
      case "Home": e.preventDefault(); r.seek(0); break;
      case "End": e.preventDefault(); r.seek(r.duration); break;
      case "KeyC":
        game.cameraIndex = (game.cameraIndex + 1) % CAMERAS.length;
        game.audio.setCamera(CAMERAS[game.cameraIndex].name);
        game.replayPanel?.setCameraName(CAMERAS[game.cameraIndex].name);
        break;
      case "KeyL": if (r.bestLap) r.seekLap(r.bestLap.lap); break;
      case "KeyT": e.preventDefault(); game.replayPanel?.toggleTraces(); break;
      case "Tab": e.preventDefault(); game.replayPanel?.toggleBare(); break;
      case "Escape": e.preventDefault(); game.exitReplay(); break;
      default: return;
    }
    game.applyReplayFrame();
    game.replayPanel?.paint(0, true);
  }, true);

  // Esc on the home screen with a run behind it goes back to the run, the
  // way Esc from the run comes here.
  addEventListener("keydown", (e) => {
    // `game.started` is true from boot (loading a course places the car), so
    // "a run behind it" means the driver has actually been in the car.
    if (e.code === "Escape" && !game.replaying && !dom.menu.hidden && game.started && game.hasDriven && !game.etcEditor.isOpen &&
        !/^(INPUT|TEXTAREA|SELECT)$/.test(e.target?.tagName ?? "")) {
      enterSim(false);
    }
  });
  // Clicking the scene while driving re-captures the pointer after the
  // browser released it (Esc under pointer lock releases it silently).
  dom.gl.addEventListener("click", () => game.syncPointer());
  document.addEventListener("pointerlockchange", () => {
    // Under pointer lock the browser consumes Esc to release the lock and
    // the page never sees the key. So a lock that goes away while we are
    // driving is the driver pressing Esc: open the menu.
    if (document.pointerLockElement !== dom.gl && game.driving && game.input.profile.mouse?.enabled) {
      game.input.keys.delete("Escape");
      // Esc resumed a moment ago and is still down: that press is not a pause.
      if (performance.now() - (game.resumedAt ?? -1e9) < 500) return;
      game.lockLostAt = performance.now();
      game.setPaused(true);
    }
  });

  // ---- launch requests: `?track=mis&profile=wheel&autostart=1` in a browser,
  // `fsae-sim --track mis --profile wheel --autostart` on the desktop, and the
  // same again if a running app is launched a second time (Helios, a shortcut).
  const onOff = (v) => (v == null ? undefined : /^(1|on|true|yes)$/i.test(String(v)) ? true : /^(0|off|false|no)$/i.test(String(v)) ? false : undefined);
  const applyLaunch = async (o) => {
    if (!o) return;
    // A launch that asked for something this build does not have says so,
    // instead of quietly putting the driver on Autocross with their defaults.
    const ignored = [];
    if (o.track && !isTrackId(o.track)) ignored.push(`no course called "${o.track}"`);
    if (o.profile && !game.input.settings.ids().includes(o.profile)) ignored.push(`no control profile "${o.profile}"`);
    if (Array.isArray(o.unknown) && o.unknown.length) ignored.push(`unknown ${o.unknown.join(" ")}`);
    if (ignored.length) toast(`Launch: ${ignored.join("; ")}. Using the menu's choice instead.`, { error: true, ms: 6000 });
    if (o.track && isTrackId(o.track) && trackSpec(o.track).id !== selectedTrackId(dom)) {
      selectTrackInMenu(dom, o.track);
      if (!(await loadCourse())) return;
    }
    // ---- what a launcher may decide, and what it may not --------------
    //
    // Helios owns the RUN: who is driving, on which course, with which aids,
    // and whether it is logged. The simulator owns the RIG: the control
    // profile's mapping and force feedback, the pedal calibration, the
    // throttle map, the vehicle parameters, the camera. See docs/SETTINGS.md.
    //
    // So everything below is applied to this session and NOT written to the
    // rig's own saved settings. That is not a detail: `setProfile` pins the
    // profile and switches off device auto-detection, and saving the driver
    // name left the next person at the rig filing runs under somebody else's
    // name.
    if (o.profile && game.input.settings.ids().includes(o.profile)) {
      game.input.useProfileForSession(o.profile);
    }
    // Which car model drives this session (Helios's "Launch 4-wheel"). For
    // the session, like the rest of a launch; the rig's saved choice stands.
    if (o.vehicleModel === 2 || o.vehicleModel === 3) {
      writeParam("vehicleModel", o.vehicleModel);
      game.pushParams?.();
      game.refreshTimeCounts?.();
    }
    if (o.driver) game.driverName = String(o.driver).slice(0, 64);
    if (o.driverId) game.driverId = String(o.driverId).slice(0, 64);
    if (o.driver) game.lockDriver?.(!!o.driverId);
    if (o.session) game.sessionLabel = String(o.session).slice(0, 96);
    if (o.noRecord != null) game.recording = !o.noRecord;
    // Logging on/off alone (a dev URL with ?norecord=1) is not a launcher
    // deciding who is driving, so it does not mark the session as launched.
    if (o.driver || o.session || o.profile || o.track) {
      game.launchedBy = "launcher";
    }
    if (o.traction != null) dom.tcToggle.checked = o.traction;
    if (o.abs != null) dom.absToggle.checked = o.abs;
    if (o.autoShift != null) dom.autoToggle.checked = o.autoShift;
    if (o.fullscreen) toggleFullscreen();
    updateSession();
    // A setup file on the command line -- `--setup x.hset`, or the bare path
    // a double-click passes -- opens the import card; the driver still
    // presses Apply. In a browser `?setup=` is a URL to fetch.
    if (o.setup) await setupUi.openPath(o.setup);
    // A launcher can open straight into a recorded run instead of a drive.
    // That is how Helios's "Watch replay" works: it starts (or re-focuses)
    // the sim with the run it wants on the command line.
    if (o.replay) {
      // Remember that this window exists to watch a run. Closing the replay
      // then closes the window rather than dropping the user on a launch
      // screen they never asked for -- they came from Helios's Runs table and
      // that is where "Close" should put them back.
      game.launchedForReplay = true;
      // `--replay-lap`, `--ghost-lap`, `--sector`: where in the run to open.
      // Each is validated on its own and a bad one is dropped rather than
      // failing the launch -- see sectorSync.js for the contract.
      await openReplay(o.replay, o.ghost ?? null, sectorLaunchOptions(o));
      return;
    }
    // A lap to chase, loaded before the drive starts so the delta is live
    // from the first corner rather than from lap two.
    if (o.reference) await game.loadReference(o.reference);
    // An autostart from a launcher is not a user gesture; the audio context
    // may open suspended and resumes on the first key or button.
    if (o.autostart) enterSim(true);
  };
  const fromQuery = () => {
    const q = new URLSearchParams(location.search);
    if (![...q.keys()].length) return null;
    return {
      track: q.get("track"), profile: q.get("profile"),
      vehicleModel: ({ bicycle: 2, "2": 2, "4wheel": 3, "4-wheel": 3, "3": 3 })[String(q.get("model") ?? "").toLowerCase()],
      traction: onOff(q.get("tc")), abs: onOff(q.get("abs")), autoShift: onOff(q.get("auto")),
      driver: q.get("driver"), driverId: q.get("driverId"), session: q.get("session"),
      noRecord: onOff(q.get("record")) === false ? true : onOff(q.get("norecord")),
      replay: q.get("replay"), ghost: q.get("ghost"), reference: q.get("reference"),
      // The same names the desktop shell serialises (`replayLap` ...), and the
      // command line's own spelling, so a link can be copied from either.
      replayLap: q.get("replayLap") ?? q.get("replay-lap"),
      ghostLap: q.get("ghostLap") ?? q.get("ghost-lap"),
      sector: q.get("sector"),
      setup: q.get("setup"),
      autostart: onOff(q.get("autostart")) === true, fullscreen: onOff(q.get("fullscreen")) === true,
    };
  };
  await applyLaunch({ ...(fromQuery() ?? {}), ...((isDesktop && (await launchOptions())) || {}) });
  onLaunchOptions((o) => { applyLaunch(o); });

  // Debug handle: lets you poke at the model from the console, e.g.
  //   __sim.car.telemetry, __sim.powertrain.wotTorque(9000)
  window.__sim = game;
  window.__exportReplayVideo = (opts) => exportReplayVideo(game, opts);

  let last = performance.now();
  let frameErrors = 0;
  const frame = (now) => {
    const dt = Math.min((now - last) / 1000, 0.05);
    last = now;
    try {
      // A video export owns the replay clock and the renderer; it draws its
      // own frames (videoExport.js). The loop just keeps ticking.
      if (game.exporting) { requestAnimationFrame(frame); return; }
      if (game.replaying) {
        // A replay steps the playback clock, not the physics. The rig is held
        // so the wheel stays quiet and the native model does not run away
        // while nothing is feeding it.
        game.input.driving = false;
        game.input.poll();
        game.holdNative();
        padNav();
        game.replayFrame(dt);
      } else if (!dom.menu.hidden) {
        // Still poll so the pad-connected badge is live in the menu -- and
        // so the pad can drive the menu.
        game.input.driving = false;
        game.input.poll();
        game.holdNative();
        padNav();
      } else {
        game.update(dt);
      }
      game.render();
    } catch (err) {
      // A throw here used to end the loop: a frozen frame with no message.
      // Report the first one loudly, then keep going; the rig's watchdog and
      // the pause both rely on this loop running.
      if (frameErrors++ === 0) {
        console.error("frame error", err);
        dom.loadNote.textContent = `Something went wrong in the game loop: ${err.message ?? err}`;
        dom.loadNote.classList.add("error");
        // The load note lives on the home screen, which is hidden while
        // driving -- the one time this matters. Say it where it is seen.
        toast(`Something went wrong in the game loop: ${err.message ?? err}`, { error: true, ms: 12000 });
      }
      if (frameErrors > 300) return; // hopeless; stop burning the CPU
    }
    requestAnimationFrame(frame);
  };
  requestAnimationFrame(frame);
}

/** The quickest scored lap in the archive, per course: { best, driver, runId }. */
/** The Helios setup mark, for any card that shows a setup. */
const markSvg = '<svg class="hset-mark" aria-hidden="true"><use href="#hset-mark-sym"/></svg>';

const bestOnCourse = new Map();
/** The last listing, so a run's setup can be diffed against another one. */
let lastRuns = [];

/** One line naming a run, for pickers. */
function runLabel(runId, m) {
  const st = m.stats ?? {};
  const when = m.startedAt ? new Date(m.startedAt) : null;
  const whenText = when && !isNaN(when) ? when.toLocaleString(undefined,
    { month: "short", day: "numeric", hour: "2-digit", minute: "2-digit" }) : runId;
  return `${m.driver || "Unknown"} ${st.bestLapS != null ? fmt(st.bestLapS) : "--.---"} ${whenText}`;
}

/**
 * Redraw the recorded-runs list on the launch screen.
 *
 * Deliberately reads the manifests rather than keeping a cached index: a run
 * directory shared with Helios can gain runs from another machine, and a list
 * that quietly went stale would be worse than one that costs a directory read.
 */
async function refreshRuns() {
  const host = dom.runsList;
  if (!host) return;
  let runs = [];
  try {
    runs = await listRuns(60);
  } catch (err) {
    host.innerHTML = `<p class="note error">Could not read recorded runs: ${escHtml(String(err?.message ?? err))}</p>`;
    return;
  }
  // The archive best per course, for the session card.
  bestOnCourse.clear();
  lastRuns = runs;
  for (const { runId, manifest: m } of runs) {
    const best = m.stats?.bestLapS;
    if (best == null || !m.track) continue;
    // A time set on a car that was not the car is not the number to chase.
    // `counted` is absent on runs recorded before this existed; those were
    // all driven on an unmodified model, so absent means counted.
    if (m.counted === false) continue;
    const cur = bestOnCourse.get(m.track);
    if (!cur || best < cur.best) bestOnCourse.set(m.track, { best, driver: m.driver || "Unknown", runId });
  }
  updateSession();

  // This course by default: a time on the endurance loop says nothing about
  // the autocross, and a shared archive fills up fast.
  const filter = document.getElementById("runsFilter")?.value ?? "course";
  const shown = filter === "all" ? runs : runs.filter((r) => (r.manifest.track ?? null) === (game?.trackId ?? null));

  if (dom.runsBadge) dom.runsBadge.textContent = runs.length ? String(runs.length) : "";
  if (!runs.length) {
    host.innerHTML = `<p class="note">${isDesktop
      ? "Nothing recorded yet. Drive a run and it appears here."
      : "In a browser a finished run downloads instead of being filed. Drop it into Helios."}</p>`;
    return;
  }
  if (!shown.length) {
    host.innerHTML = `<p class="note">Nothing on this course yet; ${runs.length} run${runs.length === 1 ? "" : "s"} on others.</p>`;
    return;
  }
  host.innerHTML = "";
  const chasing = game?.deltaTimer?.describeReference()?.source === "loaded" ? game.chasingRunId : null;
  for (const { runId, manifest: m } of shown) {
    const st = m.stats ?? {};
    const best = st.bestLapS;
    const row = document.createElement("div");
    row.className = "run-row";
    row.title = runId;
    const when = m.startedAt ? new Date(m.startedAt) : null;
    const whenText = when && !isNaN(when) ? when.toLocaleString(undefined,
      { month: "short", day: "numeric", hour: "2-digit", minute: "2-digit" }) : runId;
    row.innerHTML =
      `<div class="who"><b>${escHtml(m.driver || "Unknown")}</b> &middot; ${escHtml(m.trackName || m.track || "?")}</div>` +
      `<div class="right"><span class="time">${best != null ? fmt(best) : "--.---"}</span>` +
      `<button class="secondary" data-setup="${escHtml(runId)}" title="What this run was driven on">Setup</button>` +
      `<button class="secondary" data-replay="${escHtml(runId)}">Replay</button>` +
      (referenceLapOf(m.laps)
        ? `<button class="secondary" data-chase="${escHtml(runId)}" title="Put this run's best lap on the live delta"${chasing === runId ? ' disabled' : ''}>${chasing === runId ? "Chasing" : "Chase"}</button>`
        : "") +
      `</div>` +
      `<div class="meta">${escHtml(whenText)} &middot; ${st.laps ?? 0} lap${st.laps === 1 ? "" : "s"}` +
      ` &middot; ${(st.durationS ?? 0).toFixed(1)} s` +
      ` &middot; ${st.totalCones ?? 0} cone${st.totalCones === 1 ? "" : "s"}` +
      `${st.peakLatG ? ` &middot; ${st.peakLatG.toFixed(2)} g peak` : ""}` +
      `${m.session ? ` &middot; ${escHtml(m.session)}` : ""}</div>` +
      `<div class="meta">${runSetupLine(m)}</div>`;
    host.appendChild(row);
  }
  host.querySelectorAll("button[data-setup]").forEach((b) => {
    b.addEventListener("click", () => showRunSetup(b.dataset.setup));
  });
  host.querySelectorAll("button[data-replay]").forEach((b) => {
    b.addEventListener("click", () => openReplay(b.dataset.replay));
  });
  host.querySelectorAll("button[data-chase]").forEach((b) => {
    b.addEventListener("click", () => chaseRun(b.dataset.chase));
  });
}

/**
 * The one-line setup summary under a run: what it was driven on, whether the
 * setup moved during it, and whether the times count at all.
 *
 * Every run has carried its full setup since the recorder existed, and until
 * now nothing ever read it back -- so two runs a second apart looked
 * identical in the list even when one of them was on a different brake bias.
 */
function runSetupLine(m) {
  const bits = [];
  if (m.counted === false) {
    const why = (m.modelChanges ?? []).map((c) => c.label).filter(Boolean);
    bits.push(`<span class="uncounted" title="${escHtml(why.join(", "))}">time not counted` +
      `${why.length ? `: ${escHtml(why.slice(0, 2).join(", "))}${why.length > 2 ? "..." : ""}` : ""}</span>`);
  }
  const changes = m.setup ? diffSetup(m.setup) : [];
  bits.push(changes.length
    ? `setup: ${changes.slice(0, 3).map((c) => `${escHtml(c.label.replace(/,.*$/, ""))} ${escHtml(c.toText)}${escHtml(c.unit)}`).join(", ")}` +
      `${changes.length > 3 ? ` +${changes.length - 3} more` : ""}`
    : "setup: as-shipped");
  // A change made mid-run means the laps before it and the laps after it were
  // driven on different cars, which is worth knowing before comparing them.
  if ((m.events ?? []).some((e) => e.kind === "setup")) {
    bits.push(`<span class="changed">setup changed mid-run</span>`);
  }
  return bits.join(" &middot; ");
}

/**
 * Show what a run was driven on, diffed against whatever you pick: as-shipped,
 * the car as it is now, or another run. "Load this setup" puts it in the car.
 *
 * This is the question a test day actually asks -- that run was three tenths
 * quicker, what was different about it? -- and the data to answer it has been
 * in every manifest all along.
 */
async function showRunSetup(runId, againstId = "shipped") {
  if (!runId) return;
  let m;
  try {
    ({ manifest: m } = await loadRun(runId));
  } catch (err) {
    toast(`Could not read that run: ${err?.message ?? err}`, { error: true });
    return;
  }
  const values = m.setup ?? {};
  const others = lastRuns.filter((r) => r.runId !== runId).slice(0, 25);
  const against = againstId === "now"
    ? Object.fromEntries(SETUP_PATHS.map((p) => [p, readParam(p)]))
    : againstId === "shipped"
      ? SETUP_DEFAULTS
      : (others.find((r) => r.runId === againstId)?.manifest?.setup ?? SETUP_DEFAULTS);
  const changes = diffSetup(values, against);
  const when = m.startedAt ? new Date(m.startedAt) : null;
  const whenText = when && !Number.isNaN(when.getTime())
    ? when.toLocaleString(undefined, { dateStyle: "medium", timeStyle: "short" }) : runId;
  const best = m.stats?.bestLapS;
  const label = (id) => {
    const r = others.find((x) => x.runId === id);
    const b = r?.manifest?.stats?.bestLapS;
    const d = r?.manifest?.startedAt ? new Date(r.manifest.startedAt) : null;
    return `${r?.manifest?.driver || "Unknown"} ${b != null ? fmt(b) : "--.---"}` +
      `${d && !Number.isNaN(d.getTime()) ? ` (${d.toLocaleString(undefined, { month: "short", day: "numeric", hour: "2-digit", minute: "2-digit" })})` : ""}`;
  };

  dom.setupCard.innerHTML = `
    <div class="head">${markSvg}
      <div>
        <h4>${escHtml(m.driver || "Unknown")} &middot; ${best != null ? fmt(best) : "no lap"}</h4>
        <div class="meta">${escHtml(whenText)} &middot; ${escHtml(m.trackName || m.track || "?")}` +
          `${m.session ? ` &middot; ${escHtml(m.session)}` : ""}` +
          `${m.counted === false ? ` &middot; <span class="uncounted">time not counted</span>` : ""}</div>
      </div>
    </div>
    <div class="compare-row">
      <label class="field" for="setupAgainst">Compared with</label>
      <select id="setupAgainst">
        <option value="shipped"${againstId === "shipped" ? " selected" : ""}>as-shipped SDM26</option>
        <option value="now"${againstId === "now" ? " selected" : ""}>the car as it is now</option>
        ${others.map((r) => `<option value="${escHtml(r.runId)}"${againstId === r.runId ? " selected" : ""}>${escHtml(label(r.runId))}</option>`).join("")}
      </select>
    </div>
    ${changes.length
      ? `<table class="changes"><tbody>${changes.map((c) => `
          <tr>
            <td>${escHtml(c.label)}</td>
            <td class="v">${escHtml(c.fromText)}<span>${escHtml(c.unit)}</span></td>
            <td class="arrow">&rarr;</td>
            <td class="v to">${escHtml(c.toText)}<span>${escHtml(c.unit)}</span></td>
          </tr>`).join("")}</tbody></table>
         <p class="same">${changes.length} parameter${changes.length === 1 ? "" : "s"} differ${changes.length === 1 ? "s" : ""}.</p>`
      : `<p class="same">Identical setups. Whatever the difference was, it was not the car.</p>`}
    <div class="actions">
      <button class="primary" id="runSetupApply">Load this setup</button>
      <button class="secondary" id="runSetupClose">Close</button>
      <span class="note">Writes ${Object.keys(values).length} parameters into the car and remembers them like any slider change.</span>
    </div>`;
  dom.setupCard.hidden = false;
  dom.setupCard.querySelector("#setupAgainst").addEventListener("change", (e) => {
    showRunSetup(runId, e.target.value);
  });
  dom.setupCard.querySelector("#runSetupClose").addEventListener("click", () => {
    dom.setupCard.hidden = true;
    dom.setupCard.innerHTML = "";
  });
  dom.setupCard.querySelector("#runSetupApply").addEventListener("click", () => {
    const n = applySetup(values);
    refreshSetupSurfaces();
    dom.setupCard.hidden = true;
    dom.setupCard.innerHTML = "";
    toast(`Loaded that run's setup: ${n} parameters.`);
  });
  document.querySelector('.tab[data-pane="vehicle"]')?.click();
  dom.setupCard.scrollIntoView?.({ block: "nearest" });
}

/**
 * Put a recorded run's best lap on the live delta, switching course first if
 * it was set somewhere else. Until now this existed only as the launcher's
 * `--reference` flag, so a driver at the rig had no way to chase a teammate.
 */
async function chaseRun(runId) {
  if (!game || !runId) return;
  try {
    dom.loadNote.classList.remove("error");
    const { manifest } = await loadRun(runId);
    if (manifest.track && manifest.track !== game.trackId && isTrackId(manifest.track)) {
      selectTrackInMenu(dom, manifest.track);
      if (!(await loadCourseFromSelect())) return;
    }
    const ok = await game.loadReference(runId);
    if (ok) {
      // Which run, so the list can say "Chasing" on the right row.
      game.chasingRunId = runId;
      dom.loadNote.textContent = "";
    } else {
      dom.loadNote.textContent = "That run has no lap on this course to chase.";
      dom.loadNote.classList.add("error");
    }
    updateSession();
    refreshRuns();
  } catch (err) {
    console.error("could not chase that run", err);
    dom.loadNote.textContent = `Could not load that run: ${err?.message ?? err}`;
    dom.loadNote.classList.add("error");
  }
}

/**
 * Open a replay, reporting anywhere it can fail. Called from the Runs tab, a
 * `--replay` launch, and the `replay=` query string in the browser build.
 */
async function openReplay(runId, ghostId = null, focus = {}) {
  if (!game || !runId) return;
  try {
    dom.loadNote.classList.remove("error");
    dom.loadNote.textContent = "Loading run...";
    await game.enterReplay(runId, ghostId, focus);
    dom.loadNote.textContent = "";
  } catch (err) {
    console.error("could not open the replay", err);
    game.exitReplay();
    dom.loadNote.textContent = `Could not open that run: ${err?.message ?? err}`;
    dom.loadNote.classList.add("error");
  }
}

function escHtml(v) {
  return String(v).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
}

/**
 * A short, stable fingerprint of the engine's torque curve.
 *
 * `data/sdm26-torque.json` is a file on disk, outside everything the
 * parameter snapshot can see. Hashing it into each run does not stop anyone
 * editing it -- nothing running on the driver's own machine can -- but it
 * makes an edited curve VISIBLE: two runs claiming the same car and the same
 * sim version with different engine hashes did not use the same engine.
 * FNV-1a, because this needs to be comparable, not cryptographic.
 */
function engineFingerprint(pt) {
  if (!pt?.points?.length) return null;
  const text = JSON.stringify(pt.points) + "|" + (pt.displacement ?? "");
  let h = 0x811c9dc5;
  for (let i = 0; i < text.length; i++) {
    h ^= text.charCodeAt(i);
    h = Math.imul(h, 0x01000193) >>> 0;
  }
  return {
    name: pt.sourceName ?? null,
    points: pt.points.length,
    peakTorqueNm: round3(pt.peakTorque?.torqueNm ?? 0),
    peakTorqueRpm: pt.peakTorque?.rpm ?? null,
    hash: h.toString(16).padStart(8, "0"),
  };
}

function round3(v) {
  return Number.isFinite(v) ? Math.round(v * 1000) / 1000 : 0;
}

/** Into (-pi, pi]. */
function wrapAngle(a) {
  while (a > Math.PI) a -= 2 * Math.PI;
  while (a <= -Math.PI) a += 2 * Math.PI;
  return a;
}

/**
 * The live vehicle parameters, as the run was driven with them.
 *
 * The spec sheet and the d-pad setup adjuster both write straight into the
 * shared SDM26 object, so a run's times are only interpretable next to the
 * numbers that were in force. `PARAM_DEFAULTS` is the same list the setup UI
 * exposes, which is exactly the set a driver can have moved.
 */
function snapshotSetup() {
  const out = {};
  for (const path of Object.keys(PARAM_DEFAULTS)) {
    try {
      const v = readParam(path);
      if (typeof v === "number" && Number.isFinite(v)) out[path] = v;
    } catch { /* a parameter this build no longer has */ }
  }
  // Everything the driver can change from inside the car -- the likeliest
  // values to differ between two runs, and the worst to be missing from the
  // record. All on the sheet today; this keeps a future wheel-only item in.
  for (const path of ADJUSTABLE_PATHS) {
    const v = readParam(path);
    if (typeof v === "number" && Number.isFinite(v)) out[path] = v;
  }
  return out;
}

function shortPadName(id) {
  const m = /^([^(]+)/.exec(id || "");
  return (m ? m[1] : id).trim().slice(0, 28) || "connected";
}

boot();
