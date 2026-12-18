"use strict";
// Regenerates the browser-simulator golden values used by the gtests.
//
// Runs the algorithm core of LQRxSWERVE.html (constants .. stepLqrRobot, plus
// updateDAREGains) headless in Node.js, with no DOM, and prints the reference numbers:
// DARE gains, trajectory sizes and lengths, and closed-loop run metrics for every preset
// track and heading mode (single runs, closed-track loops, open-track loops).
//
// usage: node run_browser.js <path/to/LQRxSWERVE.html> [json_out_file]

const fileSys = require("fs");

const htmlPath = process.argv[2];
if (!htmlPath) {
  console.error(
    "usage: node run_browser.js <path/to/LQRxSWERVE.html> [json_out_file]",
  );
  process.exit(2);
}
const html = fileSys.readFileSync(htmlPath, "utf8");

function sliceBetween(startMarker, endMarker) {
  const startIdx = html.indexOf(startMarker);
  const endIdx = html.indexOf(endMarker);
  if (startIdx < 0 || endIdx < 0 || endIdx <= startIdx) {
    throw new Error(`markers not found: "${startMarker}" .. "${endMarker}"`);
  }
  return html.slice(startIdx, endIdx);
}

const core =
  sliceBetween("  const DT = 0.02;", "  function stepPidRobot() {") +
  "\n" +
  sliceBetween(
    "  function updateDAREGains() {",
    "  function applyDisturbanceImpulse() {",
  );

// Browser names are kept in the driver: state.*, the functions of the HTML, p0, h0, v0x, v0y, w0.
const driver = `
  const DEFAULTS = JSON.parse(JSON.stringify(state.params));

  // Same initial conditions as resetSimulation() in the HTML, without the DOM.
  function resetRun(trackType, runMode, headingMode) {
    state.trackType = trackType;
    state.runMode = runMode;
    state.headingMode = headingMode;
    const preset = getPresetTrack(trackType);
    const built =
      buildReferenceTrajectory(preset.wps, state.params, state.runMode, preset.isClosed);
    state.traj = built.traj;
    state.totalS = Math.max(0.1, built.totalS);
    state.isClosed = built.isClosed;
    const p0 = state.traj[0];
    const periodicLoop = state.isClosed && (state.runMode === 'loop');
    const h0 = getDesiredHeadingState(p0, state.totalS, state.headingMode, periodicLoop);
    const v0x = state.runMode === 'loop' ? p0.vRef * Math.cos(p0.yaw) : 0;
    const v0y = state.runMode === 'loop' ? p0.vRef * Math.sin(p0.yaw) : 0;
    const w0 = state.runMode === 'loop' ? h0.omegaRef : 0;
    state.lqr = makeSwerveRobot(p0.x, p0.y, h0.theta, v0x, v0y, w0);
    state.simTime = 0.0;
    updateDAREGains();
  }

  function runScenario(trackType, runMode, headingMode, maxTime, overrides) {
    state.params = Object.assign(JSON.parse(JSON.stringify(DEFAULTS)), overrides || {});
    resetRun(trackType, runMode, headingMode);
    const periodicLoop = state.isClosed && (state.runMode === 'loop');
    let headSq = 0, headPeak = 0, headN = 0, laps = 0, prevS = state.lqr.sProj;
    while (state.simTime < maxTime - 1e-9) {
      stepLqrRobot();
      if (state.lqr.sProj < prevS - 0.5 * state.totalS) laps += 1;
      prevS = state.lqr.sProj;
      state.simTime += DT;
      const robot = state.lqr;
      const refPoint = sampleByS(state.traj, robot.sProj, periodicLoop);
      const heading =
        getDesiredHeadingState(refPoint, state.totalS, state.headingMode, periodicLoop);
      const headErr = Math.abs(wrapAngle(robot.theta - heading.theta));
      headSq += headErr * headErr; headN += 1; headPeak = Math.max(headPeak, headErr);
      if (state.runMode === 'single' && robot.finished) break;
    }
    const robot = state.lqr;
    return {
      track: trackType, runMode, headingMode,
      finished: robot.finished, finishTime: robot.finishTime, samples: robot.samples,
      rmse: Math.sqrt(robot.sumEySq / Math.max(1, robot.samples)),
      peakEy: robot.peakEy, overshoot: robot.goalOvershoot, finalStopMm: robot.finalStopError,
      headRms: Math.sqrt(headSq / Math.max(1, headN)), headPeak, laps,
      finalX: robot.x, finalY: robot.y, finalTheta: robot.theta
    };
  }

  function buildTraj(trackType, runMode) {
    state.params = JSON.parse(JSON.stringify(DEFAULTS));
    const preset = getPresetTrack(trackType);
    return buildReferenceTrajectory(preset.wps, state.params, runMode, preset.isClosed);
  }

  return { runScenario, buildTraj, solveDoubleIntegratorDARE, DT };
`;

const browser = new Function(core + driver)();
const tracks = ["scurve", "corner90", "slalom", "sprint", "circuit", "figure8"];
const headings = ["tangent", "crab", "spin"];
const results = {
  dare: {},
  trajectories: [],
  single: [],
  variants: [],
  closedLoop: [],
  openLoop: [],
};

results.dare.translation = browser.solveDoubleIntegratorDARE(
  browser.DT,
  18.0,
  4.0,
  1.0,
);
results.dare.yaw = browser.solveDoubleIntegratorDARE(
  browser.DT,
  12.0,
  2.6,
  1.0,
);
for (const track of tracks) {
  const built = browser.buildTraj(track, "single");
  results.trajectories.push({
    track,
    samples: built.traj.length,
    totalS: built.totalS,
  });
  for (const heading of headings) {
    results.single.push(browser.runScenario(track, "single", heading, 60.0));
  }
}
for (const [variant, overrides] of [
  ["noFeedforward", { useFeedforward: false }],
  ["trapezoid", { profile: "trap" }],
  ["noZeroOvershoot", { zeroOvershoot: false }],
]) {
  const metrics = browser.runScenario(
    "scurve",
    "single",
    "tangent",
    60.0,
    overrides,
  );
  results.variants.push(Object.assign(metrics, { variant }));
}
for (const track of ["circuit", "figure8"]) {
  for (const heading of headings) {
    results.closedLoop.push(browser.runScenario(track, "loop", heading, 40.0));
  }
}
for (const track of ["scurve", "corner90", "slalom", "sprint"]) {
  results.openLoop.push(browser.runScenario(track, "loop", "tangent", 30.0));
}

if (process.argv[3])
  fileSys.writeFileSync(process.argv[3], JSON.stringify(results, null, 2));

const precise = (value) =>
  value === null || value === undefined ? "-" : Number(value).toPrecision(17);
console.log(
  "DARE translation (dt=0.02, q=[18, 4], r=1):",
  JSON.stringify(results.dare.translation),
);
console.log(
  "DARE yaw         (dt=0.02, q=[12, 2.6], r=1):",
  JSON.stringify(results.dare.yaw),
);
for (const traj of results.trajectories) {
  console.log(
    `trajectory ${traj.track}: samples=${traj.samples} totalS=${precise(traj.totalS)}`,
  );
}
for (const result of [...results.single, ...results.variants]) {
  console.log(
    `single ${result.track}/${result.headingMode}` +
      `${result.variant ? "/" + result.variant : ""}: finished=${result.finished} ` +
      `finishTime=${precise(result.finishTime)} samples=${result.samples} ` +
      `rmse=${precise(result.rmse)} peakEy=${precise(result.peakEy)} ` +
      `overshoot=${precise(result.overshoot)} finalStopMm=${precise(result.finalStopMm)} ` +
      `headRms=${precise(result.headRms)}`,
  );
}
for (const result of [...results.closedLoop, ...results.openLoop]) {
  console.log(
    `loop ${result.track}/${result.headingMode}: laps=${result.laps} ` +
      `rmse=${precise(result.rmse)} peakEy=${precise(result.peakEy)} ` +
      `final=(${precise(result.finalX)}, ${precise(result.finalY)})`,
  );
}
